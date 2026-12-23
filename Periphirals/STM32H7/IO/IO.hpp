/* Copyright (C) 2018- Thomas Jespersen, TKJ Electronics. All rights reserved.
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

#include <stm32h7xx_hal.h>

#ifdef USE_FREERTOS_CMSIS
#include "cmsis_os.h"
#elif defined(USE_FREERTOS)
#include "FreeRTOS.h"
#include "semphr.h"
#endif

class IO
{
public:
    typedef enum interrupt_trigger_t
    {
        TRIGGER_RISING = 0,
        TRIGGER_FALLING,
        TRIGGER_BOTH,
        // The same names as the STM32F4 class, where newer HAL versions define TRIGGER_RISING as a macro
        INTERRUPT_RISING = TRIGGER_RISING,
        INTERRUPT_FALLING = TRIGGER_FALLING,
        INTERRUPT_BOTH = TRIGGER_BOTH
    } interrupt_trigger_t;

    typedef enum pull_t
    {
        PULL_NONE = 0,
        PULL_UP,
        PULL_DOWN,
    } pull_t;

public:
    IO(GPIO_TypeDef* GPIOx, uint32_t GPIO_Pin);              // configure as output
    IO(GPIO_TypeDef* GPIOx, uint32_t GPIO_Pin, pull_t pull); // configure as input
    ~IO();

#ifdef USE_FREERTOS
    void RegisterInterrupt(interrupt_trigger_t trigger, SemaphoreHandle_t semaphore);
#endif

    void RegisterInterrupt(interrupt_trigger_t trigger, void (*InterruptCallback)(void* params), void* callbackParams);
    void DeregisterInterrupt();

    void Set(bool state);
    bool Read();
    void High();
    void Low();
    void Toggle();

    void ChangeToInput(pull_t pull);
    void ChangeToOutput(bool state = false);
    void ChangeToOpenDrain(bool state = false);

private:
    void ConfigurePin(GPIO_TypeDef* GPIOx, uint32_t GPIO_Pin, bool isInput, bool isOpenDrain, pull_t pull);

public:
    void (*_InterruptCallback)(void* params);
    void* _InterruptCallbackParams;
#ifdef USE_FREERTOS
    SemaphoreHandle_t _InterruptSemaphore;
#endif

    static IO* interruptObjects[16]; // we only have 16 interrupt lines

private:
    GPIO_TypeDef* _GPIO;
    uint32_t      _pin;
    bool          _isInput;
    bool          _isOpenDrain;
    pull_t        _pull;

private:
    void ConfigureInterrupt(interrupt_trigger_t level);
    void DisableInterrupt();

public:
    static void InterruptHandler(IO* io);
};