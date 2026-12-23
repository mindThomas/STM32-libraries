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

/* SPI slave on SPI3 with DMA (DMA1 stream 0 receive, stream 7 transmit) for fixed-length, full-duplex frames.
 *
 * The master selects the slave, clocks exactly frameLength bytes in both directions and deselects it. The rising edge
 * of the chip select ends the frame: the handler gets the received bytes, and the slave is armed again with a clean
 * shift register, so a frame of the wrong length never shifts the ones after it.
 *
 * What is sent: fill the buffer from GetTransmitBuffer() and call CommitTransmitBuffer(). If the slave is not selected
 * at that moment the next frame already carries the new data; otherwise the one after it does. Without a new commit the
 * last frame is sent again, so the frame should have a sequence number and a checksum.
 */
class SPISlave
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
        pin_t nss; // hardware chip select, also used as external interrupt
    } pins_t;

    // Two buffers of at least frameLength bytes for each direction, in normal RAM (the DMA can not reach the CCM RAM)
    typedef struct buffers_t {
        uint8_t* receive[2];
        uint8_t* transmit[2];
    } buffers_t;

    typedef struct statistics_t {
        uint32_t frames;       // frames with the right length
        uint32_t wrongLength;  // too few or too many bytes: dropped
        uint32_t interrupted;  // the master started while the slave was being armed: the frame is probably damaged
    } statistics_t;

    SPISlave(const pins_t& pins, const buffers_t& buffers, uint16_t frameLength, mode_t mode = MODE0);
    ~SPISlave();
    SPISlave(const SPISlave&) = delete;
    SPISlave& operator=(const SPISlave&) = delete;

    // Called from the chip select interrupt. The data stays valid until the next frame has been received.
    void RegisterCallback(void (*handler)(void* param, const uint8_t* data, uint16_t length), void* parameter = 0);
    void Start();

    uint8_t* GetTransmitBuffer(); // 0 while a committed buffer still waits for the current frame to end
    void     CommitTransmitBuffer();

    statistics_t GetStatistics() const;

private:
    void        Arm();
    void        ChipSelectReleased();
    bool        IsSelected() const { return (_pins.nss.port->IDR & _pins.nss.pin) == 0; }
    static void ChipSelectInterrupt(void* param);

    const pins_t    _pins;
    const buffers_t _buffers;
    const uint16_t  _frameLength;
    const mode_t    _mode;
    uint8_t         _receiveIndex;  // receive buffer in use by the DMA
    uint8_t         _transmitIndex; // transmit buffer in use by the DMA
    volatile bool   _transmitPending;
    bool            _started;
    void (*_handler)(void* param, const uint8_t* data, uint16_t length);
    void*        _parameter;
    statistics_t _statistics;

    static SPISlave* object;
};
