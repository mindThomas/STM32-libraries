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

/* Free-running 1 MHz clock with 32 bits (wraps after 71.6 minutes) plus a periodic interrupt, both on TIM5.
 *
 * The periodic interrupt is a compare on the free-running counter, not a counter reset, so timestamps from Micros()
 * and the cycle share one time base and the period does not drift. Compare timestamps with unsigned subtraction:
 * (uint32_t)(now - then).
 *
 * Can not be linked together with the Encoder class, which owns the TIM5 interrupt too.
 */
class CycleTimer
{
public:
    CycleTimer(); // starts the clock
    ~CycleTimer();
    CycleTimer(const CycleTimer&) = delete;
    CycleTimer& operator=(const CycleTimer&) = delete;

    static uint32_t Micros() { return TIM5->CNT; }

    // Call the handler from the timer interrupt every periodMicros. The argument is the time the cycle was due.
    bool Start(uint32_t periodMicros, void (*handler)(void* param, uint32_t dueMicros), void* parameter = 0);
    void Stop();

    uint32_t GetMissedCycles() const { return _missedCycles; } // periods skipped because the interrupt came too late

    void InterruptHandler();

    static CycleTimer* object; // TIM5 is a single resource

private:
    uint32_t _period;
    uint32_t _due;
    void (*_handler)(void* param, uint32_t dueMicros);
    void*             _parameter;
    volatile uint32_t _missedCycles;
};
