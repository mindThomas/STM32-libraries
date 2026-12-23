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

#include "CANBus.hpp"

#include <Priorities.h>
#include <string.h> // for memset, memcpy

#ifdef STM32F4_CANBUS_USE_DEBUG
#include <Debug/Debug.h>
#else
#define ERROR(msg) while(1) { __asm("bkpt #0"); }; // break on error and halt if debugging
#endif

// CAN2 shares the filter banks of CAN1: 0-13 belong to CAN1, 14-27 to CAN2
static constexpr uint32_t CAN2_FIRST_FILTER_BANK = 14;

CANBus::hardware_resource_t CANBus::resources[CANBus::PORT_COUNT] = {};
uint32_t (*CANBus::_timestamp)()                                  = HAL_GetTick;

namespace {
struct irqs_t {
    IRQn_Type tx, rx0, sce;
};
constexpr irqs_t IRQS[CANBus::PORT_COUNT] = {{CAN1_TX_IRQn, CAN1_RX0_IRQn, CAN1_SCE_IRQn},
                                             {CAN2_TX_IRQn, CAN2_RX0_IRQn, CAN2_SCE_IRQn}};

class CriticalSection
{
public:
    CriticalSection()
        : _primask(__get_PRIMASK())
    {
        __disable_irq();
    }
    ~CriticalSection() { __set_PRIMASK(_primask); }

private:
    const uint32_t _primask;
};
} // namespace

// Necessary to export for compiler to generate code to be called by interrupt vector
extern "C" void CAN1_TX_IRQHandler(void);
extern "C" void CAN1_RX0_IRQHandler(void);
extern "C" void CAN1_SCE_IRQHandler(void);
extern "C" void CAN2_TX_IRQHandler(void);
extern "C" void CAN2_RX0_IRQHandler(void);
extern "C" void CAN2_SCE_IRQHandler(void);

CANBus::CANBus(port_t port, const pins_t& pins, const config_t& config)
    : _port(port)
    , _pins(pins)
    , _hRes(resources[port])
    , _timing{0, 0, 0, 0, false}
{
    if (_hRes.inUse) {
        ERROR("CAN port already in use");
        return;
    }
    memset(static_cast<void*>(&_hRes), 0, sizeof(_hRes));
    _hRes.inUse           = true;
    _hRes.handle.Instance = (port == PORT_CAN1) ? CAN1 : CAN2;

    InitPeripheral(pins);
    ConfigurePeripheral(config);
}

CANBus::~CANBus()
{
    HAL_NVIC_DisableIRQ(IRQS[_port].tx);
    HAL_NVIC_DisableIRQ(IRQS[_port].rx0);
    HAL_NVIC_DisableIRQ(IRQS[_port].sce);
    HAL_CAN_Stop(&_hRes.handle);
    HAL_GPIO_DeInit(_pins.rxPort, _pins.rxPin);
    HAL_GPIO_DeInit(_pins.txPort, _pins.txPin);
    // The clock of CAN1 stays on, since CAN2 depends on it for the filters
    if (_port == PORT_CAN2)
        __HAL_RCC_CAN2_CLK_DISABLE();
    _hRes.running = false;
    _hRes.inUse   = false;
}

void CANBus::InitPeripheral(const pins_t& pins)
{
    __HAL_RCC_CAN1_CLK_ENABLE(); // also for CAN2: the filter banks belong to CAN1
    if (_port == PORT_CAN2)
        __HAL_RCC_CAN2_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {};
    GPIO_InitStruct.Mode             = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed            = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate        = GPIO_AF9_CAN1; // AF9 for CAN1 and CAN2 on all pins

    GPIO_InitStruct.Pin  = pins.rxPin;
    GPIO_InitStruct.Pull = GPIO_PULLUP; // recessive if no transceiver is connected
    HAL_GPIO_Init(pins.rxPort, &GPIO_InitStruct);

    GPIO_InitStruct.Pin  = pins.txPin;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(pins.txPort, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(IRQS[_port].tx, CAN_INTERRUPT_PRIORITY, 0);
    HAL_NVIC_SetPriority(IRQS[_port].rx0, CAN_INTERRUPT_PRIORITY, 0);
    HAL_NVIC_SetPriority(IRQS[_port].sce, CAN_INTERRUPT_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(IRQS[_port].tx);
    HAL_NVIC_EnableIRQ(IRQS[_port].rx0);
    HAL_NVIC_EnableIRQ(IRQS[_port].sce);
}

void CANBus::ConfigurePeripheral(const config_t& config)
{
    _timing = CANBitTiming::Calculate(HAL_RCC_GetPCLK1Freq(), config.bitrate, config.samplePoint);
    if (!_timing.valid) {
        ERROR("CAN bitrate can not be made from the APB1 clock");
        return;
    }

    CAN_InitTypeDef& init     = _hRes.handle.Init;
    init.Prescaler            = _timing.prescaler;
    init.TimeSeg1             = static_cast<uint32_t>(_timing.bs1 - 1) << CAN_BTR_TS1_Pos;
    init.TimeSeg2             = static_cast<uint32_t>(_timing.bs2 - 1) << CAN_BTR_TS2_Pos;
    init.SyncJumpWidth        = static_cast<uint32_t>(_timing.sjw - 1) << CAN_BTR_SJW_Pos;
    init.TimeTriggeredMode    = DISABLE;
    init.AutoBusOff           = ENABLE; // recover from bus-off after 128 x 11 recessive bits
    init.AutoWakeUp           = DISABLE;
    init.AutoRetransmission   = config.autoRetransmission ? ENABLE : DISABLE;
    init.ReceiveFifoLocked    = DISABLE; // on overrun the newest frame replaces the last one
    init.TransmitFifoPriority = ENABLE;  // send in the order of the requests, not by identifier
    switch (config.mode) {
        case MODE_LOOPBACK:
            init.Mode = CAN_MODE_LOOPBACK;
            break;
        case MODE_SILENT_LOOPBACK:
            init.Mode = CAN_MODE_SILENT_LOOPBACK;
            break;
        default:
            init.Mode = CAN_MODE_NORMAL;
            break;
    }
    if (HAL_CAN_Init(&_hRes.handle) != HAL_OK) {
        ERROR("Could not initialize CAN");
        return;
    }

    constexpr CANFilter filter = CANFilter::StandardData(0, 0); // all standard data frames
    CAN_FilterTypeDef   sFilterConfig;
    sFilterConfig.FilterIdHigh         = filter.id >> 16;
    sFilterConfig.FilterIdLow          = filter.id & 0xFFFF;
    sFilterConfig.FilterMaskIdHigh     = filter.mask >> 16;
    sFilterConfig.FilterMaskIdLow      = filter.mask & 0xFFFF;
    sFilterConfig.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    sFilterConfig.FilterBank           = (_port == PORT_CAN1) ? 0 : CAN2_FIRST_FILTER_BANK;
    sFilterConfig.FilterMode           = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale          = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterActivation     = CAN_FILTER_ENABLE;
    sFilterConfig.SlaveStartFilterBank = CAN2_FIRST_FILTER_BANK;
    if (HAL_CAN_ConfigFilter(&_hRes.handle, &sFilterConfig) != HAL_OK) {
        ERROR("Could not configure CAN filter");
        return;
    }

    // Fails if the RX pin is held dominant (no 11 recessive bits). That is a wiring fault and not a reason to halt.
    _hRes.running = HAL_CAN_Start(&_hRes.handle) == HAL_OK;

    if (HAL_CAN_ActivateNotification(&_hRes.handle, CAN_IT_TX_MAILBOX_EMPTY | CAN_IT_RX_FIFO0_MSG_PENDING |
                                                      CAN_IT_RX_FIFO0_OVERRUN | CAN_IT_BUSOFF | CAN_IT_ERROR) != HAL_OK)
        _hRes.running = false;
}

bool CANBus::Transmit(uint32_t ID, const uint8_t* Payload, uint8_t payloadLength)
{
    if (ID > 0x7FF || payloadLength > 8 || (payloadLength > 0 && !Payload))
        return false;

    package_t package  = {};
    package.ID         = static_cast<uint16_t>(ID);
    package.DataLength = payloadLength;
    if (payloadLength > 0)
        memcpy(package.Data, Payload, payloadLength);

    CriticalSection lock;
    if (!_hRes.running)
        return false;
    if (_hRes.txQueueCount == 0 && SendToMailbox(_hRes, package))
        return true;
    if (_hRes.txQueueCount == TX_QUEUE_LENGTH) {
        _hRes.statistics.txDropped++;
        return false;
    }
    _hRes.txQueue[(_hRes.txQueueHead + _hRes.txQueueCount) % TX_QUEUE_LENGTH] = package;
    _hRes.txQueueCount++;
    return true;
}

void CANBus::Flush()
{
    CriticalSection lock;
    _hRes.statistics.txFailed += _hRes.txQueueCount;
    _hRes.txQueueCount = 0;
    if (_hRes.running) // the mailboxes report back through the transmit interrupt
        HAL_CAN_AbortTxRequest(&_hRes.handle, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
}

bool CANBus::SendToMailbox(hardware_resource_t& can, const package_t& package)
{
    if (HAL_CAN_GetTxMailboxesFreeLevel(&can.handle) == 0)
        return false;

    CAN_TxHeaderTypeDef header = {};
    header.StdId               = package.ID;
    header.IDE                 = CAN_ID_STD;
    header.RTR                 = CAN_RTR_DATA;
    header.DLC                 = package.DataLength;
    header.TransmitGlobalTime  = DISABLE;
    uint32_t mailbox;
    return HAL_CAN_AddTxMessage(&can.handle, &header, package.Data, &mailbox) == HAL_OK;
}

void CANBus::SendFromQueue(hardware_resource_t& can)
{
    while (can.txQueueCount > 0 && SendToMailbox(can, can.txQueue[can.txQueueHead])) {
        can.txQueueHead = (can.txQueueHead + 1) % TX_QUEUE_LENGTH;
        can.txQueueCount--;
    }
}

bool CANBus::registerCallback(uint16_t ID, void (*handler)(void* param, const package_t& package), void* parameter)
{
    if (!handler)
        return false;

    CriticalSection lock;
    int             slot = -1;
    for (uint32_t i = 0; i < MAX_CALLBACKS; i++) {
        if (!_hRes.callbacks[i].handler) {
            if (slot < 0)
                slot = static_cast<int>(i);
        } else if (_hRes.callbackIDs[i] == ID) {
            return false; // already registered - never overwrite an existing callback
        }
    }
    if (slot < 0)
        return false; // no room for more callbacks

    _hRes.callbackIDs[slot]       = ID;
    _hRes.callbacks[slot].param   = parameter;
    _hRes.callbacks[slot].handler = handler;
    return true;
}

bool CANBus::unregisterCallback(uint16_t ID)
{
    CriticalSection lock;
    for (uint32_t i = 0; i < MAX_CALLBACKS; i++) {
        if (_hRes.callbacks[i].handler && _hRes.callbackIDs[i] == ID) {
            _hRes.callbacks[i] = callback_t{};
            return true;
        }
    }
    return false; // not registered
}

void CANBus::registerDefaultCallback(void (*handler)(void* param, const package_t& package), void* parameter)
{
    CriticalSection lock;
    _hRes.defaultCallback.param   = parameter;
    _hRes.defaultCallback.handler = handler;
}

bool CANBus::IsRunning() const
{
    return _hRes.running;
}

bool CANBus::IsBusOff() const
{
    return (_hRes.handle.Instance->ESR & CAN_ESR_BOFF) != 0;
}

uint8_t CANBus::GetTransmitErrorCounter() const
{
    return static_cast<uint8_t>((_hRes.handle.Instance->ESR & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos);
}

uint8_t CANBus::GetReceiveErrorCounter() const
{
    return static_cast<uint8_t>((_hRes.handle.Instance->ESR & CAN_ESR_REC) >> CAN_ESR_REC_Pos);
}

CANBus::statistics_t CANBus::GetStatistics() const
{
    CriticalSection lock;
    return _hRes.statistics;
}

void CANBus::SetTimestampSource(uint32_t (*source)())
{
    _timestamp = source ? source : HAL_GetTick;
}

void CANBus::TransmitInterrupt(port_t port)
{
    hardware_resource_t& can = resources[port];
    CAN_TypeDef*         reg = can.handle.Instance;

    // Handled here rather than by HAL_CAN_IRQHandler(), which reports each mailbox through a separate callback
    constexpr uint32_t DONE[3] = {CAN_TSR_RQCP0, CAN_TSR_RQCP1, CAN_TSR_RQCP2};
    constexpr uint32_t OK[3]   = {CAN_TSR_TXOK0, CAN_TSR_TXOK1, CAN_TSR_TXOK2};
    const uint32_t     status  = reg->TSR;
    uint32_t           clear   = 0;
    for (uint32_t i = 0; i < 3; i++) {
        if (status & DONE[i]) {
            clear |= DONE[i]; // write 1 to clear, this also clears TXOK, ALST and TERR
            if (status & OK[i])
                can.statistics.transmitted++;
            else
                can.statistics.txFailed++;
        }
    }
    reg->TSR = clear;

    CriticalSection lock; // Transmit() can be called from an interrupt with a higher priority
    SendFromQueue(can);
}

void CANBus::ReceiveInterrupt(port_t port)
{
    hardware_resource_t& can = resources[port];
    CAN_TypeDef*         reg = can.handle.Instance;

    if (reg->RF0R & CAN_RF0R_FOVR0) {
        reg->RF0R = CAN_RF0R_FOVR0; // write 1 to clear
        can.statistics.rxOverrun++;
    }

    while (HAL_CAN_GetRxFifoFillLevel(&can.handle, CAN_RX_FIFO0) > 0) {
        CAN_RxHeaderTypeDef header;
        package_t           package;
        if (HAL_CAN_GetRxMessage(&can.handle, CAN_RX_FIFO0, &header, package.Data) != HAL_OK)
            break;
        while (reg->RF0R & CAN_RF0R_RFOM0) {} // the fill level is valid once the frame is released (a few cycles)
        package.Timestamp  = _timestamp();
        package.ID         = static_cast<uint16_t>(header.StdId);
        package.DataLength = static_cast<uint8_t>(header.DLC);
        can.statistics.received++;

        callback_t callback = can.defaultCallback;
        for (uint32_t i = 0; i < MAX_CALLBACKS; i++) {
            if (can.callbacks[i].handler && can.callbackIDs[i] == package.ID) {
                callback = can.callbacks[i];
                break;
            }
        }
        if (callback.handler)
            callback.handler(callback.param, package);
    }
}

void CANBus::StatusInterrupt(port_t port)
{
    hardware_resource_t& can = resources[port];
    if (can.handle.Instance->ESR & CAN_ESR_BOFF)
        can.statistics.busOff++; // recovery is automatic (AutoBusOff)
    can.handle.Instance->MSR = CAN_MSR_ERRI; // write 1 to clear
}

void CAN1_TX_IRQHandler(void)
{
    CANBus::TransmitInterrupt(CANBus::PORT_CAN1);
}

void CAN1_RX0_IRQHandler(void)
{
    CANBus::ReceiveInterrupt(CANBus::PORT_CAN1);
}

void CAN1_SCE_IRQHandler(void)
{
    CANBus::StatusInterrupt(CANBus::PORT_CAN1);
}

void CAN2_TX_IRQHandler(void)
{
    CANBus::TransmitInterrupt(CANBus::PORT_CAN2);
}

void CAN2_RX0_IRQHandler(void)
{
    CANBus::ReceiveInterrupt(CANBus::PORT_CAN2);
}

void CAN2_SCE_IRQHandler(void)
{
    CANBus::StatusInterrupt(CANBus::PORT_CAN2);
}
