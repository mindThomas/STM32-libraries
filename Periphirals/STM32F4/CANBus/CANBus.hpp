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

#include "CANBitTiming.hpp"

/* bxCAN driver for CAN1 and CAN2 with the same interface as the STM32G4 (FDCAN) class: package_t, Transmit(),
 * registerCallback() and unregisterCallback(). Differences from the G4 class:
 *   - the port, pins and configuration are given to the constructor, and both buses can be used at once;
 *   - no RTOS and no heap: Transmit() never blocks (frames that do not fit in the three mailboxes wait in a static
 *     queue that the transmit interrupt empties in order), and callbacks run in the receive interrupt;
 *   - classic CAN frames with 11-bit identifiers only.
 * Create the objects after HAL_Init() and the clock setup, not as global objects.
 */
class CANBus
{
public:
    static constexpr uint32_t TX_QUEUE_LENGTH = 16;
    static constexpr uint32_t MAX_CALLBACKS   = 16;

    typedef enum port_t
    {
        PORT_CAN1 = 0,
        PORT_CAN2,
        PORT_COUNT
    } port_t;

    typedef enum bus_mode_t
    {
        MODE_NORMAL = 0,
        MODE_LOOPBACK,       // frames also go out on the TX pin; the RX pin is ignored
        MODE_SILENT_LOOPBACK // self test without touching the bus or needing a transceiver
    } bus_mode_t;

    typedef struct pins_t {
        GPIO_TypeDef* rxPort;
        uint32_t      rxPin;
        GPIO_TypeDef* txPort;
        uint32_t      txPin;
    } pins_t;

    typedef struct config_t {
        uint32_t   bitrate            = 1000000;
        uint32_t   samplePoint        = 0; // in 1/1000 of a bit, 0 = default for the bitrate
        bus_mode_t mode               = MODE_NORMAL;
        bool       autoRetransmission = true;
    } config_t;

    typedef struct package_t {
        uint32_t Timestamp;
        uint16_t ID;
        uint8_t  DataLength;
        uint8_t  Data[8];
    } package_t;

    typedef struct callback_t {
        void (*handler)(void* param, const package_t&){0};
        void* param{0};
    } callback_t;

    typedef struct statistics_t {
        uint32_t transmitted;  // frames sent (acknowledged, or looped back)
        uint32_t received;     // frames taken out of the receive FIFO
        uint32_t txDropped;    // Transmit() calls refused because the queue was full
        uint32_t txFailed;     // frames given up on: error or lost arbitration without retransmission, or flushed
        uint32_t rxOverrun;    // receive FIFO overruns
        uint32_t busOff;       // times the bus-off state was entered
    } statistics_t;

public:
    CANBus(port_t port, const pins_t& pins, const config_t& config);
    ~CANBus();
    CANBus(const CANBus&) = delete;
    CANBus& operator=(const CANBus&) = delete;

    bool Transmit(uint32_t ID, const uint8_t* Payload, uint8_t payloadLength);
    void Flush(); // drop everything that has not been sent yet

    // Handler for one identifier. Called from the receive interrupt.
    bool registerCallback(uint16_t ID, void (*handler)(void* param, const package_t& package), void* parameter = 0);
    bool unregisterCallback(uint16_t ID);
    // Handler for all identifiers that have no handler of their own
    void registerDefaultCallback(void (*handler)(void* param, const package_t& package), void* parameter = 0);

    bool         IsRunning() const; // false if the controller could not synchronise with the bus
    bool         IsBusOff() const;
    uint8_t      GetTransmitErrorCounter() const;
    uint8_t      GetReceiveErrorCounter() const;
    statistics_t GetStatistics() const;
    CANBitTiming GetBitTiming() const { return _timing; }

    // Clock for package_t::Timestamp, for example CycleTimer::Micros. HAL_GetTick (milliseconds) if not set.
    static void SetTimestampSource(uint32_t (*source)());

public:
    typedef struct hardware_resource_t {
        bool              inUse;
        bool              running;
        CAN_HandleTypeDef handle;
        package_t         txQueue[TX_QUEUE_LENGTH];
        uint32_t          txQueueHead; // next to send
        uint32_t          txQueueCount;
        callback_t        callbacks[MAX_CALLBACKS];
        uint16_t          callbackIDs[MAX_CALLBACKS];
        callback_t        defaultCallback;
        statistics_t      statistics;
    } hardware_resource_t;

    static hardware_resource_t resources[PORT_COUNT];

    // Called by the interrupt handlers
    static void TransmitInterrupt(port_t port);
    static void ReceiveInterrupt(port_t port);
    static void StatusInterrupt(port_t port);

private:
    void        InitPeripheral(const pins_t& pins);
    void        ConfigurePeripheral(const config_t& config);
    static bool SendToMailbox(hardware_resource_t& can, const package_t& package);
    static void SendFromQueue(hardware_resource_t& can);

    static uint32_t (*_timestamp)();

    const port_t         _port;
    const pins_t         _pins;
    hardware_resource_t& _hRes;
    CANBitTiming         _timing;
};
