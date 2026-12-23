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

#include "CycleTimer.hpp"

#include <Priorities.h>

#ifdef STM32F4_CYCLETIMER_USE_DEBUG
#include <Debug/Debug.h>
#else
#define ERROR(msg) while(1) { __asm("bkpt #0"); }; // break on error and halt if debugging
#endif

static constexpr uint32_t TICK_FREQUENCY = 1000000;

CycleTimer* CycleTimer::object = 0;

// Necessary to export for compiler to generate code to be called by interrupt vector
extern "C" void TIM5_IRQHandler(void);

CycleTimer::CycleTimer()
    : _period(0)
    , _due(0)
    , _handler(0)
    , _parameter(0)
    , _missedCycles(0)
{
    if (object) {
        ERROR("Cycle timer already in use");
        return;
    }

    // The timer clock is PCLK1 if the APB1 prescaler is 1, otherwise 2 x PCLK1 (RM0090, RCC clock tree)
    uint32_t clock = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1)
        clock *= 2;
    if (clock % TICK_FREQUENCY != 0) {
        ERROR("Timer clock is not a multiple of 1 MHz");
        return;
    }

    object = this;
    __HAL_RCC_TIM5_CLK_ENABLE();
    TIM5->CR1  = 0;
    TIM5->DIER = 0;
    TIM5->PSC  = clock / TICK_FREQUENCY - 1;
    TIM5->ARR  = 0xFFFFFFFF;
    TIM5->EGR  = TIM_EGR_UG; // load the prescaler
    TIM5->SR   = 0;
    TIM5->CR1  = TIM_CR1_CEN;

    HAL_NVIC_SetPriority(TIM5_IRQn, CYCLE_TIMER_INTERRUPT_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(TIM5_IRQn);
}

CycleTimer::~CycleTimer()
{
    if (object != this)
        return;
    HAL_NVIC_DisableIRQ(TIM5_IRQn);
    TIM5->CR1  = 0;
    TIM5->DIER = 0;
    __HAL_RCC_TIM5_CLK_DISABLE();
    object = 0;
}

bool CycleTimer::Start(uint32_t periodMicros, void (*handler)(void* param, uint32_t dueMicros), void* parameter)
{
    if (object != this || !handler || periodMicros < 10)
        return false;

    Stop();
    _period     = periodMicros;
    _handler    = handler;
    _parameter  = parameter;
    _due        = Micros() + periodMicros;
    TIM5->CCR1  = _due;
    TIM5->SR    = ~TIM_SR_CC1IF;
    TIM5->DIER |= TIM_DIER_CC1IE;
    return true;
}

void CycleTimer::Stop()
{
    TIM5->DIER &= ~TIM_DIER_CC1IE;
    TIM5->SR    = ~TIM_SR_CC1IF;
}

void CycleTimer::InterruptHandler()
{
    if (!(TIM5->SR & TIM_SR_CC1IF) || !(TIM5->DIER & TIM_DIER_CC1IE))
        return;
    TIM5->SR = ~TIM_SR_CC1IF;

    const uint32_t due = _due;
    _due += _period;
    TIM5->CCR1 = _due;
    // If the next compare value has already passed, the counter would only match it again after 71 minutes
    while (static_cast<int32_t>(_due - Micros()) <= 1) {
        _due += _period;
        TIM5->CCR1 = _due;
        _missedCycles = _missedCycles + 1;
    }

    _handler(_parameter, due);
}

void TIM5_IRQHandler(void)
{
    if (CycleTimer::object)
        CycleTimer::object->InterruptHandler();
    else
        TIM5->SR = 0;
}
