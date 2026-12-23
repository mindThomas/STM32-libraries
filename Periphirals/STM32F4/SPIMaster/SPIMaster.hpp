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

/* SPI master on SPI2 with DMA (DMA1 stream 3 receive, stream 4 transmit), for sensors such as an IMU.
 *
 * The chip select is given per transfer, so one bus can serve several devices (the BMI088 has one for the
 * accelerometer and one for the gyroscope). TransferAsync() returns at once and calls the handler from the DMA
 * interrupt; Transfer() polls and is meant for configuring a device at start-up.
 */
class SPIMaster
{
public:
    typedef enum mode_t
    {
        MODE0 = 0,                       // CPOL = 0, CPHA = 0
        MODE1 = SPI_CR1_CPHA,            // CPOL = 0, CPHA = 1
        MODE2 = SPI_CR1_CPOL,            // CPOL = 1, CPHA = 0
        MODE3 = SPI_CR1_CPOL | SPI_CR1_CPHA // CPOL = 1, CPHA = 1
    } mode_t;

    typedef struct pin_t {
        GPIO_TypeDef* port;
        uint32_t      pin;
    } pin_t;

    typedef struct pins_t {
        pin_t sck;
        pin_t miso;
        pin_t mosi;
    } pins_t;

    SPIMaster(const pins_t& pins, uint32_t maxFrequency, mode_t mode); // picks the fastest clock <= maxFrequency
    ~SPIMaster();
    SPIMaster(const SPIMaster&) = delete;
    SPIMaster& operator=(const SPIMaster&) = delete;

    static void ConfigureChipSelect(const pin_t& chipSelect); // output, high (not selected)

    // Full duplex: length bytes are sent and received at the same time. The buffers must stay valid until the handler
    // is called and must be in normal RAM (the DMA can not reach the CCM RAM). Returns false if a transfer is running.
    bool TransferAsync(const pin_t& chipSelect, const uint8_t* transmit, uint8_t* receive, uint16_t length,
                       void (*handler)(void* param, bool success), void* parameter = 0);
    bool Transfer(const pin_t& chipSelect, const uint8_t* transmit, uint8_t* receive, uint16_t length);

    bool     IsBusy() const { return _busy; }
    uint32_t GetFrequency() const { return _frequency; }

    void InterruptHandler();

    static SPIMaster* object;

private:
    const pins_t _pins;
    uint32_t     _frequency;
    volatile bool _busy;
    pin_t        _chipSelect;
    void (*_handler)(void* param, bool success);
    void* _parameter;
};
