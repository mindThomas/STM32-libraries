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

#include <CANBus/CANBitTiming.hpp>
#include <cstdio>
#include <cstdlib>

static int failures = 0;

#define CHECK(condition)                                                                                               \
    do {                                                                                                               \
        if (!(condition)) {                                                                                            \
            printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #condition);                                             \
            failures++;                                                                                                \
        }                                                                                                              \
    } while (0)

// The bridge: APB1 at 42 MHz, 1 Mbit/s
static_assert(CANBitTiming::Calculate(42000000, 1000000).valid);
static_assert(CANBitTiming::Calculate(42000000, 1000000).Bitrate(42000000) == 1000000);

static void TestKnownTimings()
{
    // 42 MHz / 2 / 21 = 1 Mbit/s, sampled at 16/21 = 76.1 %: worked out by hand
    const CANBitTiming f407 = CANBitTiming::Calculate(42000000, 1000000);
    CHECK(f407.prescaler == 2 && f407.bs1 == 15 && f407.bs2 == 5 && f407.sjw == 2);
    CHECK(f407.SamplePoint() == 761);

    // 45 MHz (STM32F446 at 180 MHz): 15 time quanta with prescaler 3, or 9 with prescaler 5
    const CANBitTiming f446 = CANBitTiming::Calculate(45000000, 1000000);
    CHECK(f446.valid && f446.Bitrate(45000000) == 1000000);

    const CANBitTiming slow = CANBitTiming::Calculate(42000000, 500000);
    CHECK(slow.valid && slow.Bitrate(42000000) == 500000);
    CHECK(slow.SamplePoint() >= 850 && slow.SamplePoint() <= 900); // default 87.5 %
}

static void TestImpossibleTimings()
{
    CHECK(!CANBitTiming::Calculate(42000000, 0).valid);
    CHECK(!CANBitTiming::Calculate(42000000, 1100000).valid); // not a divisor
    CHECK(!CANBitTiming::Calculate(16000000, 3000000).valid);
    CHECK(!CANBitTiming::Calculate(4000000, 1000000).valid);  // fewer than 8 time quanta
}

// Compare with a search over every register value
static void TestAgainstBruteForce()
{
    const uint32_t clocks[]   = {8000000, 16000000, 36000000, 42000000, 45000000};
    const uint32_t bitrates[] = {1000000, 800000, 500000, 250000, 125000, 100000};
    for (uint32_t clock : clocks) {
        for (uint32_t bitrate : bitrates) {
            const uint32_t target    = CANBitTiming::DefaultSamplePoint(bitrate);
            uint32_t       bestError = 1001;
            for (uint32_t prescaler = 1; prescaler <= 1024; prescaler++)
                for (uint32_t bs1 = 1; bs1 <= 16; bs1++)
                    for (uint32_t bs2 = 1; bs2 <= 8; bs2++) {
                        const uint32_t quanta = 1 + bs1 + bs2;
                        if (quanta < 8 || static_cast<uint64_t>(prescaler) * quanta * bitrate != clock)
                            continue;
                        const uint32_t point = 1000 * (1 + bs1) / quanta;
                        const uint32_t error = point > target ? point - target : target - point;
                        if (error < bestError)
                            bestError = error;
                    }

            const CANBitTiming timing = CANBitTiming::Calculate(clock, bitrate);
            CHECK(timing.valid == (bestError <= 1000));
            if (!timing.valid)
                continue;
            CHECK(timing.prescaler >= 1 && timing.prescaler <= 1024);
            CHECK(timing.bs1 >= 1 && timing.bs1 <= 16 && timing.bs2 >= 1 && timing.bs2 <= 8);
            CHECK(timing.sjw >= 1 && timing.sjw <= 4 && timing.sjw <= timing.bs2);
            CHECK(timing.Bitrate(clock) == bitrate);
            const uint32_t point = timing.SamplePoint();
            CHECK((point > target ? point - target : target - point) == bestError);
        }
    }
}

// What the hardware does with a received frame: compare STID[31:21] EXID[20:3] IDE[2] RTR[1] under the mask
static bool Accepts(const CANFilter& filter, uint32_t stid, uint32_t exid, bool ide, bool rtr)
{
    const uint32_t frame = (stid << 21) | (exid << 3) | (ide ? 4u : 0u) | (rtr ? 2u : 0u);
    return ((frame ^ filter.id) & filter.mask) == 0;
}

static void TestFilters()
{
    const CANFilter all = CANFilter::StandardData(0, 0);
    const CANFilter one = CANFilter::StandardData(0x123, 0x7FF);
    for (uint32_t id = 0; id <= 0x7FF; id++) {
        CHECK(Accepts(all, id, 0, false, false));
        CHECK(!Accepts(all, id, 0, false, true));      // remote frame
        CHECK(!Accepts(all, id, 0x2AAAA, true, false)); // extended frame
        CHECK(Accepts(one, id, 0, false, false) == (id == 0x123));
    }
    // Identifiers 0x10-0x1F
    const CANFilter range = CANFilter::StandardData(0x010, 0x7F0);
    CHECK(Accepts(range, 0x010, 0, false, false) && Accepts(range, 0x01F, 0, false, false));
    CHECK(!Accepts(range, 0x00F, 0, false, false) && !Accepts(range, 0x020, 0, false, false));
}

int main()
{
    TestKnownTimings();
    TestImpossibleTimings();
    TestAgainstBruteForce();
    TestFilters();
    printf("%s\n", failures ? "FAILED" : "all CAN tests passed");
    return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
