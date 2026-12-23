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

/* Non-blocking UART on USART2 with DMA (DMA1 stream 5 receive, stream 6 transmit), for debug output.
 *
 * Unlike the older UART class this one never waits and does not use the heap: Write() copies the data to a static
 * ring buffer that the DMA empties, and refuses the data if there is no room. Reception runs in the background into a
 * circular buffer; Read() returns what has arrived and must be called often enough to keep up.
 */
class UARTDMA
{
public:
    static constexpr uint32_t TX_BUFFER_SIZE = 1024;
    static constexpr uint32_t RX_BUFFER_SIZE = 256;

    typedef struct pins_t {
        GPIO_TypeDef* txPort;
        uint32_t      txPin;
        GPIO_TypeDef* rxPort;
        uint32_t      rxPin;
    } pins_t;

    UARTDMA(const pins_t& pins, uint32_t baud);
    ~UARTDMA();
    UARTDMA(const UARTDMA&) = delete;
    UARTDMA& operator=(const UARTDMA&) = delete;

    bool     Write(const void* data, uint32_t length); // all or nothing
    bool     Write(const char* text);
    uint32_t Read(uint8_t* buffer, uint32_t maxLength);
    uint32_t GetDropped() const { return _dropped; } // bytes refused by Write()

    void InterruptHandler();

    static UARTDMA* object;

private:
    void StartTransfer(); // with interrupts disabled

    const pins_t      _pins;
    uint8_t           _txBuffer[TX_BUFFER_SIZE];
    uint8_t           _rxBuffer[RX_BUFFER_SIZE];
    volatile uint32_t _txTail;     // first byte that has not been sent
    volatile uint32_t _txCount;    // bytes in the buffer, including the ones being sent
    volatile uint32_t _txTransfer; // bytes being sent by the DMA
    uint32_t          _rxTail;
    uint32_t          _dropped;
};
