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

#pragma once

#include <stm32f4xx_hal.h>

/* Slow analogue inputs (battery voltage) on ADC1. The ADC converts all channels and the internal reference
 * continuously, and DMA2 stream 4 stores the results in a circular buffer, so reading a value costs no waiting and no
 * interrupts. GetVoltage() averages the last samples and corrects for the real supply voltage with the factory
 * calibration of the internal reference.
 *
 * Not called ADC, because the CMSIS header of the STM32F4 defines a macro with that name.
 */
class ADCInput
{
public:
    static constexpr uint32_t MAX_CHANNELS = 4;
    static constexpr uint32_t AVERAGING    = 16; // samples per channel

    typedef struct channel_t {
        GPIO_TypeDef* port;
        uint32_t      pin;
        uint32_t      channel; // ADC_CHANNEL_x that belongs to the pin
    } channel_t;

    ADCInput(const channel_t* channels, uint32_t count);
    ~ADCInput();
    ADCInput(const ADCInput&) = delete;
    ADCInput& operator=(const ADCInput&) = delete;

    float GetVoltage(uint32_t index);   // at the pin, in volt
    float GetSupplyVoltage();           // VDDA in volt
    bool  IsReady() const;              // false until the buffer has been filled once after start-up

private:
    void  Start();
    void  RestartIfStopped();
    float GetAverage(uint32_t rank) const; // in ADC counts

    ADC_HandleTypeDef _handle;
    DMA_HandleTypeDef _dma;
    uint32_t          _count; // conversions per sequence: the channels and then the internal reference
    volatile uint16_t _samples[(MAX_CHANNELS + 1) * AVERAGING];

    static ADCInput* object;
};
