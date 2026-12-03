#include "MOTOR_ZLAC8015D.h"
#include "bsp_can.h"
#include "bsp_systick.h"

#define SDO_TIMEOUT_US 40000u
#define STATE_TIMEOUT_US 150000u

#define CONTROLWORD 0x6040u
#define STATUSWORD 0x6041u
#define FAULT_CODE 0x603Fu
#define MODE_COMMAND 0x6060u
#define MODE_DISPLAY 0x6061u
#define ACTUAL_VELOCITY 0x606Cu
#define TARGET_VELOCITY 0x60FFu
#define MAX_VELOCITY 0x2008u
#define AXIS_CONTROL_MODE 0x200Fu
#define VELOCITY_RESOLUTION 0x2026u

#define STATUS_STATE_MASK 0x006Fu
#define STATUS_OPERATION_ENABLED 0x0027u
#define STATUS_ALARM_OR_ESTOP 0x8080u
#define STATUS_OPERATION_BIT 0x0004u
#define STATUS_FAULT_BIT 0x0008u

static bool ExchangeSdo(uint8_t node, uint16_t index, uint8_t subindex, uint8_t command,
                        uint32_t value, uint8_t expected_reply, uint32_t *reply)
{
    CanTxMsg request = {0};
    CanRxMsg response;
    uint32_t started;
    uint8_t mailbox;
    uint8_t pending = CAN_MessagePending(CAN1, CAN_FIFO0);

    /* The bench owns this FIFO. Discard replies left by an earlier request. */
    while (pending > 0u) {
        CAN_Receive(CAN1, CAN_FIFO0, &response);
        --pending;
    }

    request.StdId = 0x600u + node;
    request.IDE = CAN_ID_STD;
    request.RTR = CAN_RTR_DATA;
    request.DLC = 8u;
    request.Data[0] = command;
    request.Data[1] = (uint8_t)index;
    request.Data[2] = (uint8_t)(index >> 8);
    request.Data[3] = subindex;
    request.Data[4] = (uint8_t)value;
    request.Data[5] = (uint8_t)(value >> 8);
    request.Data[6] = (uint8_t)(value >> 16);
    request.Data[7] = (uint8_t)(value >> 24);

    started = micros();
    mailbox = CAN_Transmit(CAN1, &request);
    if (mailbox == CAN_TxStatus_NoMailBox) {
        return false;
    }

    do {
        if (CAN_TransmitStatus(CAN1, mailbox) == CAN_TxStatus_Failed) {
            break;
        }
        if (CAN_MessagePending(CAN1, CAN_FIFO0) == 0u) {
            continue;
        }
        CAN_Receive(CAN1, CAN_FIFO0, &response);
        if (response.IDE != CAN_ID_STD || response.RTR != CAN_RTR_DATA ||
            response.DLC != 8u || response.StdId != 0x580u + node ||
            response.Data[1] != request.Data[1] ||
            response.Data[2] != request.Data[2] || response.Data[3] != subindex) {
            continue;
        }
        if (response.Data[0] != expected_reply) {
            return false;
        }
        if (reply != 0) {
            *reply = (uint32_t)response.Data[4] |
                     (uint32_t)response.Data[5] << 8 |
                     (uint32_t)response.Data[6] << 16 |
                     (uint32_t)response.Data[7] << 24;
        }
        return true;
    } while ((uint32_t)(micros() - started) < SDO_TIMEOUT_US);

    /* A late retransmission must not apply a motion command after timeout. */
    CAN_CancelTransmit(CAN1, mailbox);
    return false;
}

static bool WriteObject(uint8_t node, uint16_t index, uint8_t subindex, uint8_t size,
                        uint32_t value)
{
    uint8_t command = (uint8_t)(0x23u | ((4u - size) << 2));
    return ExchangeSdo(node, index, subindex, command, value, 0x60u, 0);
}

static bool ReadObject(uint8_t node, uint16_t index, uint8_t subindex, uint8_t size,
                       uint32_t *value)
{
    uint32_t reply;
    uint8_t response = (uint8_t)(0x43u | ((4u - size) << 2));

    if (!ExchangeSdo(node, index, subindex, 0x40u, 0u, response, &reply)) {
        return false;
    }
    *value = reply & (UINT32_MAX >> ((4u - size) * 8u));
    return true;
}

static uint32_t StatusMask(uint8_t axes, uint16_t bits)
{
    uint32_t mask = 0u;

    if ((axes & ZLAC8015D_LEFT) != 0u) {
        mask = bits;
    }
    if ((axes & ZLAC8015D_RIGHT) != 0u) {
        mask |= (uint32_t)bits << 16;
    }
    return mask;
}

bool ZLAC8015D_ReadStatus(uint8_t node, uint32_t *status)
{
    return ReadObject(node, STATUSWORD, 0u, 4u, status);
}

bool ZLAC8015D_ReadFault(uint8_t node, uint32_t *fault)
{
    return ReadObject(node, FAULT_CODE, 0u, 4u, fault);
}

bool ZLAC8015D_ReadSpeed(uint8_t node, ZLAC8015D_Axis axis, int32_t *tenths_rpm)
{
    uint32_t value;

    if (!ReadObject(node, ACTUAL_VELOCITY, (uint8_t)axis, 4u, &value)) {
        return false;
    }
    *tenths_rpm = (int32_t)value;
    return true;
}

bool ZLAC8015D_AreEnabled(uint8_t node, uint8_t axes)
{
    uint32_t status;
    return ZLAC8015D_ReadStatus(node, &status) &&
           (status & StatusMask(axes, STATUS_STATE_MASK | STATUS_ALARM_OR_ESTOP))
               == StatusMask(axes, STATUS_OPERATION_ENABLED);
}

bool ZLAC8015D_SetVelocity(uint8_t node, ZLAC8015D_Axis axis, int32_t velocity_units)
{
    return WriteObject(node, TARGET_VELOCITY, (uint8_t)axis, 4u, (uint32_t)velocity_units);
}

static bool WaitForState(uint8_t node, uint8_t axes, uint16_t expected)
{
    uint32_t started = micros();
    uint32_t status;

    do {
        if (!ZLAC8015D_ReadStatus(node, &status)) {
            return false;
        }
        if ((status & StatusMask(axes, STATUS_ALARM_OR_ESTOP | STATUS_FAULT_BIT)) != 0u) {
            return false;
        }
        if ((status & StatusMask(axes, STATUS_STATE_MASK)) == StatusMask(axes, expected)) {
            return true;
        }
    } while ((uint32_t)(micros() - started) < STATE_TIMEOUT_US);
    return false;
}

ZLAC8015D_EnableResult ZLAC8015D_EnableVelocity(uint8_t node, uint8_t axes,
                                              uint16_t requested_rpm,
                                              uint16_t *units_per_rpm)
{
    uint32_t status;
    uint32_t fault;
    uint32_t resolution;
    uint32_t mode;
    uint32_t maximum_rpm;
    uint16_t unsafe = STATUS_ALARM_OR_ESTOP | STATUS_OPERATION_BIT | STATUS_FAULT_BIT;

    if (!ZLAC8015D_ReadStatus(node, &status) || !ZLAC8015D_ReadFault(node, &fault) ||
        fault != 0u || (status & StatusMask(ZLAC8015D_LEFT | ZLAC8015D_RIGHT, unsafe)) != 0u ||
        !ReadObject(node, MAX_VELOCITY, 0u, 2u, &maximum_rpm) ||
        !ReadObject(node, VELOCITY_RESOLUTION, 5u, 2u, &resolution) ||
        resolution < 1u || resolution > 10u) {
        return ZLAC8015D_NOT_ENABLED;
    }
    if (requested_rpm > maximum_rpm) {
        return ZLAC8015D_SPEED_LIMIT;
    }
    if (!WriteObject(node, AXIS_CONTROL_MODE, 0u, 2u, 0u) ||
        !ReadObject(node, AXIS_CONTROL_MODE, 0u, 2u, &mode) || mode != 0u ||
        !WriteObject(node, MODE_COMMAND, 0u, 1u, 3u) ||
        !ReadObject(node, MODE_DISPLAY, 0u, 1u, &mode) || mode != 3u ||
        !ZLAC8015D_SetVelocity(node, ZLAC8015D_LEFT, 0) ||
        !ZLAC8015D_SetVelocity(node, ZLAC8015D_RIGHT, 0)) {
        return ZLAC8015D_NOT_ENABLED;
    }

    if (!WriteObject(node, CONTROLWORD, 0u, 2u, 0x06u) ||
        !WaitForState(node, axes, 0x0021u) ||
        !WriteObject(node, CONTROLWORD, 0u, 2u, 0x07u) ||
        !WaitForState(node, axes, 0x0023u) ||
        !WriteObject(node, CONTROLWORD, 0u, 2u, 0x0Fu) ||
        !WaitForState(node, axes, STATUS_OPERATION_ENABLED)) {
        return ZLAC8015D_ENABLE_UNCONFIRMED;
    }

    *units_per_rpm = (uint16_t)resolution;
    return ZLAC8015D_ENABLED;
}

bool ZLAC8015D_RequestStop(uint8_t node)
{
    return WriteObject(node, CONTROLWORD, 0u, 2u, 0x06u);
}

bool ZLAC8015D_ConfirmStopped(uint8_t node)
{
    uint32_t started = micros();
    uint32_t status;
    do {
        if (!ZLAC8015D_ReadStatus(node, &status)) {
            return false;
        }
        if ((status & StatusMask(ZLAC8015D_LEFT | ZLAC8015D_RIGHT, STATUS_OPERATION_BIT)) == 0u) {
            return true;
        }
    } while ((uint32_t)(micros() - started) < STATE_TIMEOUT_US);
    return false;
}
