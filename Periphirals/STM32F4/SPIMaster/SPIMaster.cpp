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

#include "SPIMaster.hpp"

#include <Priorities.h>

#ifdef STM32F4_SPIMASTER_USE_DEBUG
#include <Debug/Debug.h>
#else
#define ERROR(msg) while(1) { __asm("bkpt #0"); }; // break on error and halt if debugging
#endif

// RM0090 table "DMA1 request mapping": SPI2_RX is stream 3 channel 0, SPI2_TX is stream 4 channel 0
#define RX_STREAM DMA1_Stream3
#define TX_STREAM DMA1_Stream4
static constexpr uint32_t RX_FLAGS =
  DMA_LIFCR_CTCIF3 | DMA_LIFCR_CHTIF3 | DMA_LIFCR_CTEIF3 | DMA_LIFCR_CDMEIF3 | DMA_LIFCR_CFEIF3;
static constexpr uint32_t TX_FLAGS =
  DMA_HIFCR_CTCIF4 | DMA_HIFCR_CHTIF4 | DMA_HIFCR_CTEIF4 | DMA_HIFCR_CDMEIF4 | DMA_HIFCR_CFEIF4;

SPIMaster* SPIMaster::object = 0;

// Necessary to export for compiler to generate code to be called by interrupt vector
extern "C" void DMA1_Stream3_IRQHandler(void);

static void Select(const SPIMaster::pin_t& chipSelect)
{
    chipSelect.port->BSRR = chipSelect.pin << 16;
}

static void Deselect(const SPIMaster::pin_t& chipSelect)
{
    chipSelect.port->BSRR = chipSelect.pin;
}

SPIMaster::SPIMaster(const pins_t& pins, uint32_t maxFrequency, mode_t mode)
    : _pins(pins)
    , _frequency(0)
    , _busy(false)
    , _chipSelect{0, 0}
    , _handler(0)
    , _parameter(0)
{
    if (object) {
        ERROR("SPI2 already in use");
        return;
    }

    // SCK = PCLK1 / 2^(BR + 1)
    uint32_t divider = 0;
    while (divider < 7 && (HAL_RCC_GetPCLK1Freq() >> (divider + 1)) > maxFrequency)
        divider++;
    _frequency = HAL_RCC_GetPCLK1Freq() >> (divider + 1);
    if (_frequency > maxFrequency) {
        ERROR("SPI2 can not run that slowly");
        return;
    }
    object = this;

    __HAL_RCC_SPI2_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {};
    GPIO_InitStruct.Mode             = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed            = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate        = GPIO_AF5_SPI2;
    GPIO_InitStruct.Pull             = (mode & SPI_CR1_CPOL) ? GPIO_PULLUP : GPIO_PULLDOWN; // idle level of the clock
    GPIO_InitStruct.Pin              = _pins.sck.pin;
    HAL_GPIO_Init(_pins.sck.port, &GPIO_InitStruct);
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Pin  = _pins.mosi.pin;
    HAL_GPIO_Init(_pins.mosi.port, &GPIO_InitStruct);
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Pin  = _pins.miso.pin;
    HAL_GPIO_Init(_pins.miso.port, &GPIO_InitStruct);

    SPI2->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | (divider << SPI_CR1_BR_Pos) | static_cast<uint32_t>(mode);
    SPI2->CR2 = 0;
    SPI2->CR1 |= SPI_CR1_SPE;

    HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, SPI_INTERRUPT_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
}

SPIMaster::~SPIMaster()
{
    if (object != this)
        return;
    HAL_NVIC_DisableIRQ(DMA1_Stream3_IRQn);
    RX_STREAM->CR = 0;
    TX_STREAM->CR = 0;
    if (_busy)
        Deselect(_chipSelect);
    __HAL_RCC_SPI2_FORCE_RESET();
    __HAL_RCC_SPI2_RELEASE_RESET();
    __HAL_RCC_SPI2_CLK_DISABLE();
    HAL_GPIO_DeInit(_pins.sck.port, _pins.sck.pin);
    HAL_GPIO_DeInit(_pins.miso.port, _pins.miso.pin);
    HAL_GPIO_DeInit(_pins.mosi.port, _pins.mosi.pin);
    object = 0;
}

void SPIMaster::ConfigureChipSelect(const pin_t& chipSelect)
{
    // The port clock has to run before the output level can be set; HAL_GPIO_Init() does not enable it
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    Deselect(chipSelect);
    GPIO_InitTypeDef GPIO_InitStruct = {};
    GPIO_InitStruct.Pin              = chipSelect.pin;
    GPIO_InitStruct.Mode             = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull             = GPIO_NOPULL;
    GPIO_InitStruct.Speed            = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(chipSelect.port, &GPIO_InitStruct);
}

bool SPIMaster::TransferAsync(const pin_t& chipSelect, const uint8_t* transmit, uint8_t* receive, uint16_t length,
                              void (*handler)(void* param, bool success), void* parameter)
{
    if (object != this || !transmit || !receive || length == 0)
        return false;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool busy = _busy;
    _busy           = true;
    __set_PRIMASK(primask);
    if (busy)
        return false;

    _chipSelect = chipSelect;
    _handler    = handler;
    _parameter  = parameter;

    // Empty the receiver, so that the first byte that the DMA takes belongs to this transfer
    (void)SPI2->DR;
    (void)SPI2->SR;

    DMA1->LIFCR     = RX_FLAGS;
    DMA1->HIFCR     = TX_FLAGS;
    RX_STREAM->PAR  = reinterpret_cast<uint32_t>(&SPI2->DR);
    RX_STREAM->M0AR = reinterpret_cast<uint32_t>(receive);
    RX_STREAM->NDTR = length;
    RX_STREAM->FCR  = 0;
    TX_STREAM->PAR  = reinterpret_cast<uint32_t>(&SPI2->DR);
    TX_STREAM->M0AR = reinterpret_cast<uint32_t>(transmit);
    TX_STREAM->NDTR = length;
    TX_STREAM->FCR  = 0;
    // The receive stream gets the higher priority, so that the receiver can not overrun
    RX_STREAM->CR = DMA_SxCR_PL_1 | DMA_SxCR_MINC | DMA_SxCR_TCIE | DMA_SxCR_TEIE;
    TX_STREAM->CR = DMA_SxCR_PL_0 | DMA_SxCR_MINC | DMA_SxCR_DIR_0;

    Select(chipSelect);
    RX_STREAM->CR |= DMA_SxCR_EN;
    TX_STREAM->CR |= DMA_SxCR_EN;
    SPI2->CR2 = SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
    return true;
}

void SPIMaster::InterruptHandler()
{
    const uint32_t flags = DMA1->LISR;
    if (!(flags & (DMA_LISR_TCIF3 | DMA_LISR_TEIF3)))
        return;

    // All bytes have been received, so the last clock edge has passed and the bus is idle
    const bool success = (flags & DMA_LISR_TEIF3) == 0;
    SPI2->CR2          = 0;
    RX_STREAM->CR      = 0;
    TX_STREAM->CR      = 0;
    while ((RX_STREAM->CR & DMA_SxCR_EN) || (TX_STREAM->CR & DMA_SxCR_EN)) {} // at most one DMA access
    DMA1->LIFCR = RX_FLAGS;
    DMA1->HIFCR = TX_FLAGS;
    Deselect(_chipSelect);

    // Free the bus first, so that the handler can start the next transfer
    void (*handler)(void* param, bool success) = _handler;
    void* parameter                            = _parameter;
    _busy                                      = false;
    if (handler)
        handler(parameter, success);
}

bool SPIMaster::Transfer(const pin_t& chipSelect, const uint8_t* transmit, uint8_t* receive, uint16_t length)
{
    if (object != this || _busy || !transmit || !receive)
        return false;
    _busy = true;

    (void)SPI2->DR;
    (void)SPI2->SR;
    Select(chipSelect);
    bool success = true;
    for (uint16_t i = 0; i < length && success; i++) {
        SPI2->DR         = transmit[i];
        uint32_t timeout = 100000; // far more than one byte at the slowest clock (1536 core cycles x 8 bits)
        while (!(SPI2->SR & SPI_SR_RXNE) && --timeout) {}
        success    = timeout != 0;
        receive[i] = static_cast<uint8_t>(SPI2->DR);
    }
    Deselect(chipSelect);
    _busy = false;
    return success;
}

void DMA1_Stream3_IRQHandler(void)
{
    if (SPIMaster::object)
        SPIMaster::object->InterruptHandler();
}
