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

#include <cstdint>

// bxCAN bit timing and filter register calculation. No HAL dependency, so it is tested on the host
// (tests/host) and can be checked at compile time with static_assert.

struct CANBitTiming {
    uint16_t prescaler; // 1..1024
    uint8_t  bs1;       // 1..16 time quanta (propagation segment + phase segment 1)
    uint8_t  bs2;       // 1..8 time quanta (phase segment 2)
    uint8_t  sjw;       // 1..4 time quanta
    bool     valid;

    // One bit is 1 (sync) + bs1 + bs2 time quanta, and is sampled between bs1 and bs2 (RM0090, bxCAN bit timing)
    constexpr uint32_t Quanta() const { return 1u + bs1 + bs2; }
    constexpr uint32_t Bitrate(uint32_t clock) const { return clock / (prescaler * Quanta()); }
    constexpr uint32_t SamplePoint() const { return 1000u * (1u + bs1) / Quanta(); } // in 1/1000 of a bit

    // CiA recommendation, the same rule as the Linux kernel uses when no sample point is given
    static constexpr uint32_t DefaultSamplePoint(uint32_t bitrate)
    {
        return bitrate > 800000u ? 750u : (bitrate > 500000u ? 800u : 875u);
    }

    // Find the timing that hits the bitrate exactly and lies closest to the wanted sample point.
    // Solutions with more time quanta per bit win a tie. valid is false if the bitrate can not be made exactly.
    static constexpr CANBitTiming Calculate(uint32_t clock, uint32_t bitrate, uint32_t samplePoint = 0)
    {
        CANBitTiming best{0, 0, 0, 0, false};
        if (bitrate == 0)
            return best;
        if (samplePoint == 0)
            samplePoint = DefaultSamplePoint(bitrate);

        uint32_t bestError = 1001;
        for (uint32_t quanta = 25; quanta >= 8; quanta--) {
            if (clock % (bitrate * quanta) != 0)
                continue;
            const uint32_t prescaler = clock / (bitrate * quanta);
            if (prescaler < 1 || prescaler > 1024)
                continue;
            for (uint32_t bs2 = 1; bs2 <= 8; bs2++) {
                const uint32_t bs1 = quanta - 1 - bs2;
                if (bs1 < 1 || bs1 > 16)
                    continue;
                const uint32_t point = 1000u * (1u + bs1) / quanta;
                const uint32_t error = point > samplePoint ? point - samplePoint : samplePoint - point;
                if (error < bestError) {
                    const uint32_t sjw = bs2 / 2 < 1 ? 1 : (bs2 / 2 > 4 ? 4 : bs2 / 2);
                    bestError = error;
                    best      = CANBitTiming{static_cast<uint16_t>(prescaler), static_cast<uint8_t>(bs1),
                                        static_cast<uint8_t>(bs2), static_cast<uint8_t>(sjw), true};
                }
            }
        }
        return best;
    }
};

// One 32-bit identifier/mask filter bank (RM0090, "Filter bank scale configuration - register organization"):
// STID in bits 31:21, EXID in 20:3, IDE in bit 2, RTR in bit 1. A mask bit of 1 means "must match".
struct CANFilter {
    uint32_t id;
    uint32_t mask;

    // Accept standard (11-bit) data frames whose ID matches in the bits that are set in the mask. Extended and remote
    // frames are rejected. StandardData(0, 0) accepts every standard data frame.
    static constexpr CANFilter StandardData(uint16_t id, uint16_t mask)
    {
        constexpr uint32_t IDE = 1u << 2;
        constexpr uint32_t RTR = 1u << 1;
        return CANFilter{static_cast<uint32_t>(id & 0x7FF) << 21, (static_cast<uint32_t>(mask & 0x7FF) << 21) | IDE | RTR};
    }
};
