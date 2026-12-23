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

#include "SPISlave.hpp"

#include <IO/IO.hpp>
#include <Priorities.h>

#ifdef STM32F4_SPISLAVE_USE_DEBUG
#include <Debug/Debug.h>
#else
#define ERROR(msg) while(1) { __asm("bkpt #0"); }; // break on error and halt if debugging
#endif

// RM0090 table "DMA1 request mapping": SPI3_RX is stream 0 channel 0, SPI3_TX is stream 7 channel 0 (stream 5, the
// other choice for SPI3_TX, is the only one for USART2_RX)
#define RX_STREAM DMA1_Stream0
#define TX_STREAM DMA1_Stream7
static constexpr uint32_t RX_FLAGS =
  DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CFEIF0;
static constexpr uint32_t TX_FLAGS =
  DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7 | DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CFEIF7;

SPISlave* SPISlave::object = 0;

SPISlave::SPISlave(const pins_t& pins, const buffers_t& buffers, uint16_t frameLength, mode_t mode)
    : _pins(pins)
    , _buffers(buffers)
    , _frameLength(frameLength)
    , _mode(mode)
    , _receiveIndex(0)
    , _transmitIndex(0)
    , _transmitPending(false)
    , _started(false)
    , _handler(0)
    , _parameter(0)
    , _statistics{0, 0, 0}
{
    if (object || frameLength == 0) {
        ERROR("SPI3 already in use or no frame length");
        return;
    }
    object = this;

    __HAL_RCC_SPI3_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {};
    GPIO_InitStruct.Mode             = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed            = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate        = GPIO_AF6_SPI3;
    GPIO_InitStruct.Pull             = (mode & SPI_CR1_CPOL) ? GPIO_PULLUP : GPIO_PULLDOWN; // idle level of the clock
    GPIO_InitStruct.Pin              = _pins.sck.pin;
    HAL_GPIO_Init(_pins.sck.port, &GPIO_InitStruct);
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Pin  = _pins.miso.pin;
    HAL_GPIO_Init(_pins.miso.port, &GPIO_InitStruct);
    GPIO_InitStruct.Pin = _pins.mosi.pin;
    HAL_GPIO_Init(_pins.mosi.port, &GPIO_InitStruct);
    GPIO_InitStruct.Pull = GPIO_PULLUP; // not selected while the master is off or resetting
    GPIO_InitStruct.Pin  = _pins.nss.pin;
    HAL_GPIO_Init(_pins.nss.port, &GPIO_InitStruct);
}

SPISlave::~SPISlave()
{
    if (object != this)
        return;
    IO::DeregisterLineInterrupt(_pins.nss.pin);
    RX_STREAM->CR = 0;
    TX_STREAM->CR = 0;
    __HAL_RCC_SPI3_FORCE_RESET();
    __HAL_RCC_SPI3_RELEASE_RESET();
    __HAL_RCC_SPI3_CLK_DISABLE();
    HAL_GPIO_DeInit(_pins.sck.port, _pins.sck.pin);
    HAL_GPIO_DeInit(_pins.miso.port, _pins.miso.pin);
    HAL_GPIO_DeInit(_pins.mosi.port, _pins.mosi.pin);
    HAL_GPIO_DeInit(_pins.nss.port, _pins.nss.pin);
    object = 0;
}

void SPISlave::RegisterCallback(void (*handler)(void* param, const uint8_t* data, uint16_t length), void* parameter)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    _handler   = handler;
    _parameter = parameter;
    __set_PRIMASK(primask);
}

void SPISlave::Start()
{
    if (object != this || _started)
        return;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    _started = true;
    Arm();
    __set_PRIMASK(primask);
    if (!IO::RegisterLineInterrupt(_pins.nss.port, _pins.nss.pin, IO::INTERRUPT_RISING, ChipSelectInterrupt, this,
                                   SPI_INTERRUPT_PRIORITY)) {
        ERROR("Interrupt line of the chip select pin already in use");
    }
}

// Get ready for a new frame. Must run with interrupts disabled or from the chip select interrupt.
void SPISlave::Arm()
{
    RX_STREAM->CR = 0;
    TX_STREAM->CR = 0;
    while ((RX_STREAM->CR & DMA_SxCR_EN) || (TX_STREAM->CR & DMA_SxCR_EN)) {} // at most one DMA access
    DMA1->LIFCR = RX_FLAGS;
    DMA1->HIFCR = TX_FLAGS;

    // Only a peripheral reset empties the transmit buffer, which the DMA has already filled for the previous frame. It
    // also clears the bit counter and a BSY flag that hangs (errata ES0182, "BSY flag may stay high at the end of a data
    // transfer in slave mode").
    __HAL_RCC_SPI3_FORCE_RESET();
    __HAL_RCC_SPI3_RELEASE_RESET();

    if (_transmitPending) {
        _transmitIndex ^= 1;
        _transmitPending = false;
    }

    RX_STREAM->PAR  = reinterpret_cast<uint32_t>(&SPI3->DR);
    RX_STREAM->M0AR = reinterpret_cast<uint32_t>(_buffers.receive[_receiveIndex]);
    RX_STREAM->NDTR = _frameLength;
    RX_STREAM->FCR  = 0;
    TX_STREAM->PAR  = reinterpret_cast<uint32_t>(&SPI3->DR);
    TX_STREAM->M0AR = reinterpret_cast<uint32_t>(_buffers.transmit[_transmitIndex]);
    TX_STREAM->NDTR = _frameLength;
    TX_STREAM->FCR  = 0;
    RX_STREAM->CR   = DMA_SxCR_PL | DMA_SxCR_MINC;
    TX_STREAM->CR   = DMA_SxCR_PL | DMA_SxCR_MINC | DMA_SxCR_DIR_0;
    RX_STREAM->CR |= DMA_SxCR_EN;
    TX_STREAM->CR |= DMA_SxCR_EN;

    SPI3->CR1 = static_cast<uint32_t>(_mode); // slave, 8 bits, MSB first, hardware NSS
    SPI3->CR2 = SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
    SPI3->CR1 = static_cast<uint32_t>(_mode) | SPI_CR1_SPE;
}

void SPISlave::ChipSelectReleased()
{
    // Give the DMA time to fetch the last byte. It normally has, long before this interrupt starts.
    for (uint32_t i = 0; i < 16 && RX_STREAM->NDTR != 0 && (SPI3->SR & SPI_SR_RXNE); i++) {}

    const uint32_t missing = RX_STREAM->NDTR;
    const bool     tooMany = missing == 0 && (SPI3->SR & (SPI_SR_RXNE | SPI_SR_OVR)) != 0;
    const uint8_t  index   = _receiveIndex;
    const bool     valid   = missing == 0 && !tooMany;

    if (valid) {
        _statistics.frames++;
        _receiveIndex ^= 1; // keep the received data until the next frame is complete
    } else if (missing != _frameLength) {
        _statistics.wrongLength++;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Arm();
    if (IsSelected())
        _statistics.interrupted++;
    __set_PRIMASK(primask);

    if (valid && _handler)
        _handler(_parameter, _buffers.receive[index], _frameLength);
}

void SPISlave::ChipSelectInterrupt(void* param)
{
    static_cast<SPISlave*>(param)->ChipSelectReleased();
}

uint8_t* SPISlave::GetTransmitBuffer()
{
    // A pending buffer can be taken by the interrupt at any time, so it must not be written to any more
    return _transmitPending ? 0 : _buffers.transmit[_transmitIndex ^ 1];
}

void SPISlave::CommitTransmitBuffer()
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    _transmitPending = true;
    // Arm again only if nothing has been received since the last time: a frame that has just ended is still waiting for
    // its chip select interrupt, which will take the new buffer
    if (_started && !IsSelected() && RX_STREAM->NDTR == _frameLength) {
        Arm();
        if (IsSelected())
            _statistics.interrupted++;
    }
    __set_PRIMASK(primask);
}

SPISlave::statistics_t SPISlave::GetStatistics() const
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const statistics_t statistics = _statistics;
    __set_PRIMASK(primask);
    return statistics;
}
