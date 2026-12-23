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

#include "UARTDMA.hpp"

#include <Priorities.h>
#include <string.h> // for memcpy, strlen

#ifdef STM32F4_UARTDMA_USE_DEBUG
#include <Debug/Debug.h>
#else
#define ERROR(msg) while(1) { __asm("bkpt #0"); }; // break on error and halt if debugging
#endif

// RM0090 table "DMA1 request mapping": USART2_RX is stream 5 channel 4, USART2_TX is stream 6 channel 4
#define RX_STREAM DMA1_Stream5
#define TX_STREAM DMA1_Stream6
static constexpr uint32_t CHANNEL_4 = 4u << DMA_SxCR_CHSEL_Pos;
static constexpr uint32_t RX_FLAGS =
  DMA_HIFCR_CTCIF5 | DMA_HIFCR_CHTIF5 | DMA_HIFCR_CTEIF5 | DMA_HIFCR_CDMEIF5 | DMA_HIFCR_CFEIF5;
static constexpr uint32_t TX_FLAGS =
  DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 | DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CFEIF6;

UARTDMA* UARTDMA::object = 0;

// Necessary to export for compiler to generate code to be called by interrupt vector
extern "C" void DMA1_Stream6_IRQHandler(void);

UARTDMA::UARTDMA(const pins_t& pins, uint32_t baud)
    : _pins(pins)
    , _txTail(0)
    , _txCount(0)
    , _txTransfer(0)
    , _rxTail(0)
    , _dropped(0)
{
    if (object || baud == 0) {
        ERROR("USART2 already in use or no baud rate");
        return;
    }
    object = this;

    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {};
    GPIO_InitStruct.Mode             = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed            = GPIO_SPEED_FREQ_MEDIUM;
    GPIO_InitStruct.Alternate        = GPIO_AF7_USART2;
    GPIO_InitStruct.Pull             = GPIO_PULLUP;
    GPIO_InitStruct.Pin              = _pins.txPin;
    HAL_GPIO_Init(_pins.txPort, &GPIO_InitStruct);
    GPIO_InitStruct.Pin = _pins.rxPin;
    HAL_GPIO_Init(_pins.rxPort, &GPIO_InitStruct);

    // With 16 times oversampling BRR holds the divider in 1/16, which is simply PCLK1 / baud
    USART2->BRR = (HAL_RCC_GetPCLK1Freq() + baud / 2) / baud;
    USART2->CR2 = 0;
    USART2->CR3 = USART_CR3_DMAR | USART_CR3_DMAT;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE; // 8N1

    DMA1->HIFCR     = RX_FLAGS | TX_FLAGS;
    RX_STREAM->PAR  = reinterpret_cast<uint32_t>(&USART2->DR);
    RX_STREAM->M0AR = reinterpret_cast<uint32_t>(_rxBuffer);
    RX_STREAM->NDTR = RX_BUFFER_SIZE;
    RX_STREAM->FCR  = 0;
    RX_STREAM->CR   = CHANNEL_4 | DMA_SxCR_MINC | DMA_SxCR_CIRC;
    RX_STREAM->CR |= DMA_SxCR_EN;

    HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, UART_INTERRUPT_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
}

UARTDMA::~UARTDMA()
{
    if (object != this)
        return;
    HAL_NVIC_DisableIRQ(DMA1_Stream6_IRQn);
    RX_STREAM->CR = 0;
    TX_STREAM->CR = 0;
    while ((RX_STREAM->CR & DMA_SxCR_EN) || (TX_STREAM->CR & DMA_SxCR_EN)) {} // the buffers go away with the object
    USART2->CR1 = 0;
    __HAL_RCC_USART2_CLK_DISABLE();
    HAL_GPIO_DeInit(_pins.txPort, _pins.txPin);
    HAL_GPIO_DeInit(_pins.rxPort, _pins.rxPin);
    object = 0;
}

bool UARTDMA::Write(const void* data, uint32_t length)
{
    if (object != this || !data)
        return false;
    if (length == 0)
        return true;

    // The copy runs with interrupts disabled, so that Write() can be called from interrupts too. Keep messages short.
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool fits = length <= TX_BUFFER_SIZE - _txCount;
    if (fits) {
        const uint32_t head  = (_txTail + _txCount) % TX_BUFFER_SIZE;
        const uint32_t first = length < TX_BUFFER_SIZE - head ? length : TX_BUFFER_SIZE - head;
        memcpy(&_txBuffer[head], data, first);
        memcpy(_txBuffer, static_cast<const uint8_t*>(data) + first, length - first);
        _txCount = _txCount + length;
        if (_txTransfer == 0)
            StartTransfer();
    } else {
        _dropped += length;
    }
    __set_PRIMASK(primask);
    return fits;
}

bool UARTDMA::Write(const char* text)
{
    return text && Write(text, strlen(text));
}

void UARTDMA::StartTransfer()
{
    const uint32_t tail  = _txTail;
    const uint32_t count = _txCount;
    _txTransfer          = count < TX_BUFFER_SIZE - tail ? count : TX_BUFFER_SIZE - tail; // up to the end of the buffer

    DMA1->HIFCR     = TX_FLAGS;
    TX_STREAM->PAR  = reinterpret_cast<uint32_t>(&USART2->DR);
    TX_STREAM->M0AR = reinterpret_cast<uint32_t>(&_txBuffer[tail]);
    TX_STREAM->NDTR = _txTransfer;
    TX_STREAM->FCR  = 0;
    TX_STREAM->CR   = CHANNEL_4 | DMA_SxCR_MINC | DMA_SxCR_DIR_0 | DMA_SxCR_TCIE | DMA_SxCR_TEIE;
    TX_STREAM->CR |= DMA_SxCR_EN;
}

void UARTDMA::InterruptHandler()
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (DMA1->HISR & (DMA_HISR_TCIF6 | DMA_HISR_TEIF6)) {
        TX_STREAM->CR = 0;
        while (TX_STREAM->CR & DMA_SxCR_EN) {} // the stream has already stopped
        DMA1->HIFCR = TX_FLAGS;
        _txTail     = (_txTail + _txTransfer) % TX_BUFFER_SIZE;
        _txCount    = _txCount - _txTransfer;
        _txTransfer = 0;
        if (_txCount > 0)
            StartTransfer();
    }
    __set_PRIMASK(primask);
}

uint32_t UARTDMA::Read(uint8_t* buffer, uint32_t maxLength)
{
    if (object != this || !buffer)
        return 0;
    const uint32_t head  = (RX_BUFFER_SIZE - RX_STREAM->NDTR) % RX_BUFFER_SIZE;
    uint32_t       count = 0;
    while (_rxTail != head && count < maxLength) {
        buffer[count++] = _rxBuffer[_rxTail];
        _rxTail         = (_rxTail + 1) % RX_BUFFER_SIZE;
    }
    return count;
}

void DMA1_Stream6_IRQHandler(void)
{
    if (UARTDMA::object)
        UARTDMA::object->InterruptHandler();
}
