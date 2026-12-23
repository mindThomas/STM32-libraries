/* Copyright (C) 2018-2019 Thomas Jespersen, TKJ Electronics. All rights reserved.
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

#include <Priorities.h>
#include <IO/IO.hpp>

#ifdef STM32F4_IO_USE_DEBUG
#include <Debug/Debug.h>
#else
#define ERROR(msg) while(1) { __asm("bkpt #0"); }; // break on error and halt if debugging
#endif

IO*                 IO::interruptObjects[16] = {0};
IO::line_callback_t IO::lineCallbacks[16]    = {};

// Necessary to export for compiler to generate code to be called by interrupt vector
extern "C" void EXTI0_IRQHandler(void);
extern "C" void EXTI1_IRQHandler(void);
extern "C" void EXTI2_IRQHandler(void);
extern "C" void EXTI3_IRQHandler(void);
extern "C" void EXTI4_IRQHandler(void);
extern "C" void EXTI9_5_IRQHandler(void);
extern "C" void EXTI15_10_IRQHandler(void);

// Configure as output
IO::IO(GPIO_TypeDef* GPIOx, uint32_t GPIO_Pin)
    : _InterruptCallback(0)
    , _InterruptCallbackParams(0)
    ,
#ifdef USE_FREERTOS
    _InterruptSemaphore(0)
    ,
#endif
    _GPIO(GPIOx)
    , _pin(GPIO_Pin)
    , _isInput(false)
    , _pull()
{
    ConfigurePin(GPIOx, GPIO_Pin, false, false, PULL_NONE);
}

// Configure as input
IO::IO(GPIO_TypeDef* GPIOx, uint32_t GPIO_Pin, pull_t pull)
    : _InterruptCallback(0)
    , _InterruptCallbackParams(0)
    ,
#ifdef USE_FREERTOS
    _InterruptSemaphore(0)
    ,
#endif
    _GPIO(GPIOx)
    , _pin(GPIO_Pin)
    , _isInput(true)
    , _pull()
{
    ConfigurePin(GPIOx, GPIO_Pin, true, false, pull);
}

IO::~IO()
{
    if (!_GPIO)
        return;
    HAL_GPIO_DeInit(_GPIO, _pin);

    // Calculate pin index by extracting bit index from GPIO_PIN
    uint16_t pinIndex;
    uint16_t tmp = _pin;
    for (pinIndex = -1; tmp != 0; pinIndex++)
        tmp = tmp >> 1;

    if (interruptObjects[pinIndex]) { // interrupt was configured - so disable it
        interruptObjects[pinIndex] = 0;

        DisableLineIRQ(pinIndex);
    }
}

void IO::ConfigurePin(GPIO_TypeDef* GPIOx, uint32_t GPIO_Pin, bool isInput, bool isOpenDrain, pull_t pull)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // GPIO Ports Clock Enable
    if (GPIOx == GPIOA)
        __HAL_RCC_GPIOA_CLK_ENABLE();
#ifdef GPIOB
    else if (GPIOx == GPIOB)
        __HAL_RCC_GPIOB_CLK_ENABLE();
#endif
#ifdef GPIOC
    else if (GPIOx == GPIOC)
        __HAL_RCC_GPIOC_CLK_ENABLE();
#endif
#ifdef GPIOD
    else if (GPIOx == GPIOD)
        __HAL_RCC_GPIOD_CLK_ENABLE();
#endif
#ifdef GPIOE
    else if (GPIOx == GPIOE)
        __HAL_RCC_GPIOE_CLK_ENABLE();
#endif
#ifdef GPIOF
    else if (GPIOx == GPIOF)
        __HAL_RCC_GPIOF_CLK_ENABLE();
#endif
#ifdef GPIOG
    else if (GPIOx == GPIOG)
        __HAL_RCC_GPIOG_CLK_ENABLE();
#endif
    else {
        _GPIO = 0;
        return;
    }

    // Configure GPIO pin Output Level
    HAL_GPIO_WritePin(GPIOx, GPIO_Pin, GPIO_PIN_RESET);

    // Configure pin as output or input
    _isInput     = isInput;
    _isOpenDrain = isOpenDrain;
    if (isInput)
        GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    else if (isOpenDrain)
        GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    else
        GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;

    _pull = pull;
    if (pull == PULL_NONE)
        GPIO_InitStruct.Pull = GPIO_NOPULL;
    else if (pull == PULL_UP)
        GPIO_InitStruct.Pull = GPIO_PULLUP;
    else if (pull == PULL_DOWN)
        GPIO_InitStruct.Pull = GPIO_PULLDOWN;

    // Configure GPIO
    GPIO_InitStruct.Pin   = GPIO_Pin;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOx, &GPIO_InitStruct);
}

void IO::ChangeToInput(pull_t pull)
{
    ConfigurePin(_GPIO, _pin, true, false, _pull);
}

void IO::ChangeToOutput(bool state)
{
    ConfigurePin(_GPIO, _pin, false, false, PULL_NONE);
    Set(state);
}

void IO::ChangeToOpenDrain(bool state)
{
    ConfigurePin(_GPIO, _pin, false, true, PULL_NONE);
    Set(state);
}

#ifdef USE_FREERTOS
void IO::RegisterInterrupt(interrupt_trigger_t trigger, SemaphoreHandle_t semaphore)
{
    if (!_GPIO || !_isInput)
        return;

    _InterruptSemaphore = semaphore;
    ConfigureInterrupt(trigger);
}
#endif

void IO::RegisterInterrupt(interrupt_trigger_t trigger, void (*InterruptCallback)(void* params), void* callbackParams)
{
    if (!_GPIO || !_isInput)
        return;

    _InterruptCallback       = InterruptCallback;
    _InterruptCallbackParams = callbackParams;
    ConfigureInterrupt(trigger);
}

void IO::DeregisterInterrupt()
{
#ifdef USE_FREERTOS
    if (!_GPIO || !_isInput || (!_InterruptSemaphore && !_InterruptCallback))
        return; // no interrupt configured
    _InterruptSemaphore = 0;
#else
    if (!_GPIO || !_isInput || !_InterruptCallback)
        return; // no interrupt configured
#endif
    _InterruptCallback       = 0;
    _InterruptCallbackParams = 0;
    DisableInterrupt();
}

void IO::ConfigureInterrupt(interrupt_trigger_t trigger)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    if (!_GPIO || !_isInput)
        return;

    // Calculate pin index by extracting bit index from GPIO_PIN
    uint16_t pinIndex;
    uint16_t tmp = _pin;
    for (pinIndex = -1; tmp != 0; pinIndex++)
        tmp = tmp >> 1;

    if (interruptObjects[pinIndex] != 0 || lineCallbacks[pinIndex].callback) {
        ERROR("Interrupt vector already used for this pin");
        return;
    }

    interruptObjects[pinIndex] = this;

    // Reconfigure pin to enable interrupt triggering
    GPIO_InitStruct.Pin   = _pin;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    if (trigger == INTERRUPT_RISING)
        GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
    else if (trigger == INTERRUPT_FALLING)
        GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    else if (trigger == INTERRUPT_BOTH)
        GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;

    if (_pull == PULL_NONE)
        GPIO_InitStruct.Pull = GPIO_NOPULL;
    else if (_pull == PULL_UP)
        GPIO_InitStruct.Pull = GPIO_PULLUP;
    else if (_pull == PULL_DOWN)
        GPIO_InitStruct.Pull = GPIO_PULLDOWN;

    HAL_GPIO_Init(_GPIO, &GPIO_InitStruct);

    EnableLineIRQ(pinIndex, IO_INTERRUPT_PRIORITY);
}

void IO::DisableInterrupt()
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    if (!_GPIO || !_isInput)
        return;

    // Calculate pin index by extracting bit index from GPIO_PIN
    uint16_t pinIndex;
    uint16_t tmp = _pin;
    for (pinIndex = -1; tmp != 0; pinIndex++)
        tmp = tmp >> 1;

    interruptObjects[pinIndex] = 0;

    // Reconfigure pin to just input (disable interrupt)
    GPIO_InitStruct.Pin   = _pin;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;

    if (_pull == PULL_NONE)
        GPIO_InitStruct.Pull = GPIO_NOPULL;
    else if (_pull == PULL_UP)
        GPIO_InitStruct.Pull = GPIO_PULLUP;
    else if (_pull == PULL_DOWN)
        GPIO_InitStruct.Pull = GPIO_PULLDOWN;

    HAL_GPIO_Init(_GPIO, &GPIO_InitStruct);
}

void IO::Set(bool state)
{
    if (!_GPIO || _isInput)
        return;
    if (state)
        _GPIO->BSRR = _pin;
    else
        _GPIO->BSRR = (uint32_t)_pin << 16U;
}

void IO::High()
{
    if (!_GPIO || _isInput)
        return;
    _GPIO->BSRR = _pin;
}

void IO::Low()
{
    if (!_GPIO || _isInput)
        return;
    _GPIO->BSRR = (uint32_t)_pin << 16U;
}

void IO::Toggle()
{
    if (!_GPIO || _isInput)
        return;
    _GPIO->ODR ^= _pin;
}

bool IO::Read()
{
    if (!_GPIO || !_isInput)
        return false;
    if ((_GPIO->IDR & _pin) != (uint32_t)GPIO_PIN_RESET)
        return true;
    else
        return false;
}

void IO::InterruptHandler(IO* io)
{
    if (!io)
        return;

#ifdef USE_FREERTOS
    if (io->_InterruptSemaphore) {
        portBASE_TYPE xHigherPriorityTaskWoken = pdFALSE;
        // xSemaphoreGiveFromISR( timer->callbackSemaphore, &xHigherPriorityTaskWoken );
        xQueueSendFromISR(io->_InterruptSemaphore, NULL, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
#endif

    if (io->_InterruptCallback)
        io->_InterruptCallback(io->_InterruptCallbackParams);

    /*if (timer->callbackTaskHandle)
        xTaskResumeFromISR(timer->callbackTaskHandle);*/
}

IRQn_Type IO::GetLineIRQ(uint32_t line)
{
    if (line <= 4)
        return static_cast<IRQn_Type>(EXTI0_IRQn + line); // EXTI0-4 have consecutive vectors
    return line <= 9 ? EXTI9_5_IRQn : EXTI15_10_IRQn;
}

void IO::EnableLineIRQ(uint32_t line, uint32_t priority)
{
    const IRQn_Type irq = GetLineIRQ(line);
    if (NVIC_GetEnableIRQ(irq) && NVIC_GetPriority(irq) < priority)
        return; // another line of the group needs the higher priority
    HAL_NVIC_SetPriority(irq, priority, 0);
    HAL_NVIC_EnableIRQ(irq);
}

void IO::DisableLineIRQ(uint32_t line)
{
    const IRQn_Type irq = GetLineIRQ(line);
    for (uint32_t i = 0; i < 16; i++) {
        if (GetLineIRQ(i) == irq && (interruptObjects[i] || lineCallbacks[i].callback))
            return;
    }
    HAL_NVIC_DisableIRQ(irq);
}

bool IO::RegisterLineInterrupt(GPIO_TypeDef* GPIOx, uint32_t GPIO_Pin, interrupt_trigger_t trigger,
                               void (*InterruptCallback)(void* params), void* callbackParams, uint32_t priority)
{
    if (!GPIOx || !InterruptCallback || GPIO_Pin == 0 || GPIO_Pin > GPIO_PIN_15)
        return false;
    const uint32_t line = 31 - __CLZ(GPIO_Pin);
    if (interruptObjects[line] || lineCallbacks[line].callback)
        return false; // line already in use, possibly by the same pin number of another port

    lineCallbacks[line].params   = callbackParams;
    lineCallbacks[line].callback = InterruptCallback;

    // Not through HAL_GPIO_Init(), which would turn the pin into a plain input
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    const uint32_t shift = 4 * (line % 4);
    MODIFY_REG(SYSCFG->EXTICR[line / 4], 0xFUL << shift, static_cast<uint32_t>(GPIO_GET_INDEX(GPIOx)) << shift);
    if (trigger == INTERRUPT_FALLING)
        CLEAR_BIT(EXTI->RTSR, GPIO_Pin);
    else
        SET_BIT(EXTI->RTSR, GPIO_Pin);
    if (trigger == INTERRUPT_RISING)
        CLEAR_BIT(EXTI->FTSR, GPIO_Pin);
    else
        SET_BIT(EXTI->FTSR, GPIO_Pin);
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_Pin);
    SET_BIT(EXTI->IMR, GPIO_Pin);

    EnableLineIRQ(line, priority);
    return true;
}

void IO::DeregisterLineInterrupt(uint32_t GPIO_Pin)
{
    if (GPIO_Pin == 0 || GPIO_Pin > GPIO_PIN_15)
        return;
    const uint32_t line = 31 - __CLZ(GPIO_Pin);
    if (!lineCallbacks[line].callback)
        return;
    CLEAR_BIT(EXTI->IMR, GPIO_Pin);
    lineCallbacks[line] = line_callback_t{};
    DisableLineIRQ(line);
}

void IO::LineInterruptHandler(uint32_t line)
{
    const uint32_t pin = 1UL << line;
    if (__HAL_GPIO_EXTI_GET_IT(pin) == 0)
        return;
    __HAL_GPIO_EXTI_CLEAR_IT(pin);
    if (lineCallbacks[line].callback)
        lineCallbacks[line].callback(lineCallbacks[line].params);
    else
        InterruptHandler(interruptObjects[line]);
}

void EXTI0_IRQHandler(void)
{
    IO::LineInterruptHandler(0);
}

void EXTI1_IRQHandler(void)
{
    IO::LineInterruptHandler(1);
}

void EXTI2_IRQHandler(void)
{
    IO::LineInterruptHandler(2);
}

void EXTI3_IRQHandler(void)
{
    IO::LineInterruptHandler(3);
}

void EXTI4_IRQHandler(void)
{
    IO::LineInterruptHandler(4);
}

void EXTI9_5_IRQHandler(void)
{
    for (uint32_t line = 5; line <= 9; line++)
        IO::LineInterruptHandler(line);
}

void EXTI15_10_IRQHandler(void)
{
    for (uint32_t line = 10; line <= 15; line++)
        IO::LineInterruptHandler(line);
}
