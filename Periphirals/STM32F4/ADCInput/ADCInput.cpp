/* Copyright (C) 2026- Thomas Jespersen, TKJ Electronics. All rights reserved.
 *
 * This program is free software: you can redistribute it and/or modify it
 * under the terms of the MIT License
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the MIT License for further details.
 *
 * Contact information
 * ------------------------------------------
 * Thomas Jespersen, TKJ Electronics
 * Web      :  http://www.tkjelectronics.dk
 * e-mail   :  thomasj@tkjelectronics.dk
 * ------------------------------------------
 */

#include "ADCInput.hpp"

#ifdef STM32F4_ADCINPUT_USE_DEBUG
#include <Debug/Debug.h>
#else
#define ERROR(msg) while(1) { __asm("bkpt #0"); }; // break on error and halt if debugging
#endif

// Reading of the internal reference at VDDA = 3.3 V and 30 degrees C, programmed by ST (DS8626, "Embedded reference
// voltage")
static constexpr uint32_t VREFINT_CAL_ADDRESS = 0x1FFF7A2A;
static constexpr float    VREFINT_CAL_VDDA    = 3.3f;
static constexpr float    FULL_SCALE          = 4095.0f;

ADCInput* ADCInput::object = 0;

ADCInput::ADCInput(const channel_t* channels, uint32_t count)
    : _handle()
    , _dma()
    , _count(count + 1)
    , _samples()
{
    if (object || !channels || count == 0 || count > MAX_CHANNELS) {
        ERROR("ADC1 already in use or wrong number of channels");
        return;
    }
    object = this;

    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    _handle.Instance                   = ADC1;
    _handle.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4; // 21 MHz (maximum 36 MHz)
    _handle.Init.Resolution            = ADC_RESOLUTION_12B;
    _handle.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    _handle.Init.ScanConvMode          = ENABLE;
    _handle.Init.EOCSelection          = ADC_EOC_SEQ_CONV;
    _handle.Init.ContinuousConvMode    = ENABLE;
    _handle.Init.NbrOfConversion       = _count;
    _handle.Init.DiscontinuousConvMode = DISABLE;
    _handle.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    _handle.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    _handle.Init.DMAContinuousRequests = ENABLE;
    if (HAL_ADC_Init(&_handle) != HAL_OK) {
        ERROR("Could not initialize ADC");
        return;
    }

    ADC_ChannelConfTypeDef config = {};
    config.SamplingTime           = ADC_SAMPLETIME_480CYCLES; // 23 us: enough for a high-impedance divider with a
                                                              // capacitor, and more than the 10 us VREFINT needs
    for (uint32_t i = 0; i < _count; i++) {
        if (i < count) {
            GPIO_InitTypeDef GPIO_InitStruct = {};
            GPIO_InitStruct.Pin              = channels[i].pin;
            GPIO_InitStruct.Mode             = GPIO_MODE_ANALOG;
            GPIO_InitStruct.Pull             = GPIO_NOPULL;
            HAL_GPIO_Init(channels[i].port, &GPIO_InitStruct);
            config.Channel = channels[i].channel;
        } else {
            config.Channel = ADC_CHANNEL_VREFINT;
        }
        config.Rank = i + 1;
        if (HAL_ADC_ConfigChannel(&_handle, &config) != HAL_OK) {
            ERROR("Could not configure ADC channel");
            return;
        }
    }

    // RM0090 table "DMA2 request mapping": ADC1 is stream 0 or 4, channel 0
    _dma.Instance                 = DMA2_Stream4;
    _dma.Init.Channel             = DMA_CHANNEL_0;
    _dma.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    _dma.Init.PeriphInc           = DMA_PINC_DISABLE;
    _dma.Init.MemInc              = DMA_MINC_ENABLE;
    _dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    _dma.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    _dma.Init.Mode                = DMA_CIRCULAR;
    _dma.Init.Priority            = DMA_PRIORITY_LOW;
    _dma.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&_dma) != HAL_OK) {
        ERROR("Could not initialize ADC DMA");
        return;
    }
    __HAL_LINKDMA(&_handle, DMA_Handle, _dma);

    Start();
}

ADCInput::~ADCInput()
{
    if (object != this)
        return;
    HAL_ADC_Stop_DMA(&_handle);
    HAL_DMA_DeInit(&_dma);
    __HAL_RCC_ADC1_CLK_DISABLE();
    object = 0;
}

void ADCInput::Start()
{
    // The HAL enables the DMA and overrun interrupts in the peripherals, but they stay off in the NVIC
    if (HAL_ADC_Start_DMA(&_handle, const_cast<uint32_t*>(reinterpret_cast<volatile uint32_t*>(_samples)),
                          _count * AVERAGING) != HAL_OK) {
        ERROR("Could not start ADC");
    }
}

void ADCInput::RestartIfStopped()
{
    // After an overrun the ADC sends no more DMA requests until it is started again (RM0090, ADC overrun)
    if (ADC1->SR & ADC_SR_OVR) {
        HAL_ADC_Stop_DMA(&_handle);
        __HAL_ADC_CLEAR_FLAG(&_handle, ADC_FLAG_OVR);
        Start();
    }
}

bool ADCInput::IsReady() const
{
    return _samples[_count * AVERAGING - 1] != 0; // the last sample is the internal reference, which is never zero
}

float ADCInput::GetAverage(uint32_t rank) const
{
    uint32_t sum = 0;
    for (uint32_t i = 0; i < AVERAGING; i++)
        sum += _samples[i * _count + rank];
    return static_cast<float>(sum) / static_cast<float>(AVERAGING);
}

float ADCInput::GetSupplyVoltage()
{
    RestartIfStopped();
    const float reference = GetAverage(_count - 1);
    if (reference < 1.0f)
        return 0.0f;
    const uint16_t calibration = *reinterpret_cast<const volatile uint16_t*>(VREFINT_CAL_ADDRESS);
    return VREFINT_CAL_VDDA * static_cast<float>(calibration) / reference;
}

float ADCInput::GetVoltage(uint32_t index)
{
    if (index + 1 >= _count)
        return 0.0f;
    return GetSupplyVoltage() * GetAverage(index) / FULL_SCALE;
}
