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
#define ACTUAL_CURRENT 0x6077u
#define TARGET_VELOCITY 0x60FFu
#define MAX_VELOCITY 0x2008u
#define AXIS_CONTROL_MODE 0x200Fu
#define VELOCITY_RESOLUTION 0x2026u
#define PARAMETER_AUTOSAVE 0x2010u
#define VELOCITY_RPDO_COMM 0x1403u
#define VELOCITY_RPDO_MAP 0x1603u
#define VELOCITY_RPDO_BASE 0x500u

#define STATUS_STATE_MASK 0x006Fu
#define STATUS_OPERATION_ENABLED 0x0027u
#define STATUS_ALARM_OR_ESTOP 0x8080u
#define STATUS_OPERATION_BIT 0x0004u
#define STATUS_FAULT_BIT 0x0008u

typedef struct {
    ZLAC8015D_SdoResult result;
    uint32_t started;
    uint32_t value;
    uint32_t mask;
    uint16_t index;
    uint8_t node;
    uint8_t subindex;
    uint8_t expected_reply;
    uint8_t mailbox;
    uint8_t transmit_status;
} SdoTransfer;

static volatile SdoTransfer sdo;

typedef struct {
    ZLAC8015D_SdoResult result;
    uint32_t started;
    uint8_t mailbox[2];
    uint8_t transmit_status[2];
} VelocityBatch;

static VelocityBatch velocity_batch;
static uint8_t velocity_pdo_nodes;

/* Capture completion before CAN_Transmit can reuse a freed hardware mailbox. */
static void RetireTransmittedMailboxes(void)
{
    unsigned int node;

    if (sdo.result == ZLAC8015D_SDO_BUSY &&
        sdo.transmit_status == CAN_TxStatus_Pending) {
        sdo.transmit_status = CAN_TransmitStatus(CAN1, sdo.mailbox);
    }
    if (velocity_batch.result == ZLAC8015D_SDO_BUSY) {
        for (node = 0u; node < 2u; ++node) {
            if (velocity_batch.mailbox[node] != CAN_TxStatus_NoMailBox &&
                velocity_batch.transmit_status[node] == CAN_TxStatus_Pending) {
                velocity_batch.transmit_status[node] =
                    CAN_TransmitStatus(CAN1, velocity_batch.mailbox[node]);
            }
        }
    }
}

void ZLAC8015D_CancelVelocityBatch(void)
{
    unsigned int node;

    RetireTransmittedMailboxes();
    if (velocity_batch.result == ZLAC8015D_SDO_BUSY) {
        for (node = 0u; node < 2u; ++node) {
            if (velocity_batch.mailbox[node] != CAN_TxStatus_NoMailBox &&
                velocity_batch.transmit_status[node] == CAN_TxStatus_Pending) {
                CAN_CancelTransmit(CAN1, velocity_batch.mailbox[node]);
            }
        }
    }
    velocity_batch.result = ZLAC8015D_SDO_IDLE;
}

bool ZLAC8015D_BeginVelocityBatch(const int32_t velocity[4])
{
    CanTxMsg request = {0};
    unsigned int node, axis;
    uint32_t value;

    if (velocity_pdo_nodes != 3u || velocity_batch.result != ZLAC8015D_SDO_IDLE) return false;
    request.IDE = CAN_ID_STD;
    request.RTR = CAN_RTR_DATA;
    request.DLC = 8u;
    velocity_batch.started = micros();
    velocity_batch.mailbox[0] = velocity_batch.mailbox[1] = CAN_TxStatus_NoMailBox;
    velocity_batch.transmit_status[0] = velocity_batch.transmit_status[1] = CAN_TxStatus_Pending;
    velocity_batch.result = ZLAC8015D_SDO_BUSY;
    for (node = 0u; node < 2u; ++node) {
        request.StdId = VELOCITY_RPDO_BASE + node + 1u;
        for (axis = 0u; axis < 2u; ++axis) {
            value = (uint32_t)velocity[node * 2u + axis];
            request.Data[axis * 4u] = (uint8_t)value;
            request.Data[axis * 4u + 1u] = (uint8_t)(value >> 8);
            request.Data[axis * 4u + 2u] = (uint8_t)(value >> 16);
            request.Data[axis * 4u + 3u] = (uint8_t)(value >> 24);
        }
        RetireTransmittedMailboxes();
        velocity_batch.mailbox[node] = CAN_Transmit(CAN1, &request);
        if (velocity_batch.mailbox[node] == CAN_TxStatus_NoMailBox) {
            ZLAC8015D_CancelVelocityBatch();
            if (node == 0u) return false;
            /* A partial submission must be reported as a failed batch. */
            velocity_batch.result = ZLAC8015D_SDO_FAILED;
            return true;
        }
    }
    return true;
}

ZLAC8015D_SdoResult ZLAC8015D_PollVelocityBatch(void)
{
    unsigned int node;
    bool complete = true;

    RetireTransmittedMailboxes();
    if (velocity_batch.result == ZLAC8015D_SDO_BUSY) {
        for (node = 0u; node < 2u; ++node) {
            if (velocity_batch.transmit_status[node] == CAN_TxStatus_Failed) {
                ZLAC8015D_CancelVelocityBatch();
                return ZLAC8015D_SDO_FAILED;
            }
            if (velocity_batch.transmit_status[node] != CAN_TxStatus_Ok) complete = false;
        }
        if (complete) {
            velocity_batch.result = ZLAC8015D_SDO_IDLE;
            return ZLAC8015D_SDO_DONE;
        }
        if ((uint32_t)(micros() - velocity_batch.started) >= SDO_TIMEOUT_US) {
            ZLAC8015D_CancelVelocityBatch();
            return ZLAC8015D_SDO_FAILED;
        }
        return ZLAC8015D_SDO_BUSY;
    }
    if (velocity_batch.result == ZLAC8015D_SDO_FAILED) {
        velocity_batch.result = ZLAC8015D_SDO_IDLE;
        return ZLAC8015D_SDO_FAILED;
    }
    return ZLAC8015D_SDO_IDLE;
}

static void DiscardSdoReplies(void)
{
    CanRxMsg response;
    uint8_t pending = CAN_MessagePending(CAN1, CAN_FIFO0);

    while (pending-- != 0u) {
        CAN_Receive(CAN1, CAN_FIFO0, &response);
    }
}

void ZLAC8015D_CancelSdo(void)
{
    uint32_t interrupt_mask = __get_PRIMASK();

    __disable_irq();
    RetireTransmittedMailboxes();
    if (sdo.result == ZLAC8015D_SDO_BUSY &&
        sdo.transmit_status == CAN_TxStatus_Pending) {
        CAN_CancelTransmit(CAN1, sdo.mailbox);
    }
    sdo.result = ZLAC8015D_SDO_IDLE;
    DiscardSdoReplies();
    __set_PRIMASK(interrupt_mask);
}

static bool BeginSdo(uint8_t node, uint16_t index, uint8_t subindex, uint8_t command,
                     uint32_t value, uint8_t expected_reply, uint32_t mask)
{
    CanTxMsg request = {0};
    uint32_t interrupt_mask;
    uint8_t mailbox;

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

    interrupt_mask = __get_PRIMASK();
    __disable_irq();
    if (sdo.result != ZLAC8015D_SDO_IDLE) {
        __set_PRIMASK(interrupt_mask);
        return false;
    }
    RetireTransmittedMailboxes();
    DiscardSdoReplies();
    sdo.node = node;
    sdo.index = index;
    sdo.subindex = subindex;
    sdo.expected_reply = expected_reply;
    sdo.mask = mask;
    sdo.started = micros();
    sdo.transmit_status = CAN_TxStatus_Pending;
    sdo.result = ZLAC8015D_SDO_BUSY;
    mailbox = CAN_Transmit(CAN1, &request);
    sdo.mailbox = mailbox;
    if (mailbox == CAN_TxStatus_NoMailBox) {
        sdo.result = ZLAC8015D_SDO_IDLE;
    }
    __set_PRIMASK(interrupt_mask);
    return mailbox != CAN_TxStatus_NoMailBox;
}

bool ZLAC8015D_BeginRead(uint8_t node, uint16_t index, uint8_t subindex, uint8_t size)
{
    uint8_t response;

    if (size == 0u || size > 4u) return false;
    response = (uint8_t)(0x43u | ((4u - size) * 4u));
    return BeginSdo(node, index, subindex, 0x40u, 0u, response,
                    UINT32_MAX >> ((4u - size) * 8u));
}

bool ZLAC8015D_BeginWrite(uint8_t node, uint16_t index, uint8_t subindex,
                         uint8_t size, uint32_t value)
{
    uint8_t command;

    if (size == 0u || size > 4u) return false;
    command = (uint8_t)(0x23u | ((4u - size) * 4u));
    return BeginSdo(node, index, subindex, command, value, 0x60u, UINT32_MAX);
}

void ZLAC8015D_CanRxIRQ(void)
{
    CanRxMsg response;
    uint8_t pending = CAN_MessagePending(CAN1, CAN_FIFO0);

    while (pending-- != 0u) {
        CAN_Receive(CAN1, CAN_FIFO0, &response);
        if (sdo.result != ZLAC8015D_SDO_BUSY ||
            response.IDE != CAN_ID_STD || response.RTR != CAN_RTR_DATA ||
            response.DLC != 8u || response.StdId != 0x580u + sdo.node ||
            response.Data[1] != (uint8_t)sdo.index ||
            response.Data[2] != (uint8_t)(sdo.index >> 8) ||
            response.Data[3] != sdo.subindex) {
            continue;
        }
        if (response.Data[0] != sdo.expected_reply ||
            (uint32_t)(micros() - sdo.started) >= SDO_TIMEOUT_US) {
            sdo.result = ZLAC8015D_SDO_FAILED;
            continue;
        }
        sdo.value = ((uint32_t)response.Data[4] |
                     (uint32_t)response.Data[5] << 8 |
                     (uint32_t)response.Data[6] << 16 |
                     (uint32_t)response.Data[7] << 24) & sdo.mask;
        sdo.result = ZLAC8015D_SDO_DONE;
    }
}

ZLAC8015D_SdoResult ZLAC8015D_PollSdo(uint32_t *value)
{
    ZLAC8015D_SdoResult result;
    uint32_t interrupt_mask = __get_PRIMASK();

    __disable_irq();
    RetireTransmittedMailboxes();
    if (sdo.result == ZLAC8015D_SDO_BUSY &&
        (sdo.transmit_status == CAN_TxStatus_Failed ||
         (uint32_t)(micros() - sdo.started) >= SDO_TIMEOUT_US)) {
        if (sdo.transmit_status == CAN_TxStatus_Pending) {
            CAN_CancelTransmit(CAN1, sdo.mailbox);
        }
        sdo.result = ZLAC8015D_SDO_FAILED;
    }
    result = sdo.result;
    if (result == ZLAC8015D_SDO_DONE || result == ZLAC8015D_SDO_FAILED) {
        if (result == ZLAC8015D_SDO_DONE && value != 0) *value = sdo.value;
        sdo.result = ZLAC8015D_SDO_IDLE;
    }
    __set_PRIMASK(interrupt_mask);
    return result;
}

/* Startup, JOG and radio callers retain the synchronous API. Running web
 * control uses BeginRead/BeginWrite and PollSdo directly. */
static bool ExchangeSdo(uint8_t node, uint16_t index, uint8_t subindex, uint8_t command,
                        uint32_t value, uint8_t expected_reply, uint32_t *reply)
{
    ZLAC8015D_SdoResult result;
    uint32_t interrupt_mask;

    ZLAC8015D_CancelVelocityBatch();
    ZLAC8015D_CancelSdo();
    if (!BeginSdo(node, index, subindex, command, value, expected_reply, UINT32_MAX)) {
        return false;
    }
    do {
        /* Also support callers that configured CAN with polling reception. */
        interrupt_mask = __get_PRIMASK();
        __disable_irq();
        ZLAC8015D_CanRxIRQ();
        __set_PRIMASK(interrupt_mask);
        result = ZLAC8015D_PollSdo(reply);
    } while (result == ZLAC8015D_SDO_BUSY);
    return result == ZLAC8015D_SDO_DONE;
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

static bool SendNmt(uint8_t node, uint8_t command)
{
    CanTxMsg request = {0};
    uint32_t started = micros();
    uint8_t mailbox, status;

    request.StdId = 0u;
    request.IDE = CAN_ID_STD;
    request.RTR = CAN_RTR_DATA;
    request.DLC = 2u;
    request.Data[0] = command;
    request.Data[1] = node;
    RetireTransmittedMailboxes();
    mailbox = CAN_Transmit(CAN1, &request);
    if (mailbox == CAN_TxStatus_NoMailBox) return false;
    do {
        status = CAN_TransmitStatus(CAN1, mailbox);
        if (status == CAN_TxStatus_Ok) return true;
        if (status == CAN_TxStatus_Failed) break;
    } while ((uint32_t)(micros() - started) < SDO_TIMEOUT_US);
    CAN_CancelTransmit(CAN1, mailbox);
    return false;
}

bool ZLAC8015D_ConfigureVelocityPdo(uint8_t node)
{
    uint32_t value;
    uint8_t bit;

    if (node < 1u || node > 2u) return false;
    bit = (uint8_t)(1u << (node - 1u));
    velocity_pdo_nodes &= (uint8_t)~bit;
    ZLAC8015D_CancelVelocityBatch();
    ZLAC8015D_CancelSdo();

    /* Runtime mappings stay in RAM. Writing autosave=1 can persist parameters. */
    if (!ReadObject(node, PARAMETER_AUTOSAVE, 0u, 2u, &value)) return false;
    if (value != 0u && !WriteObject(node, PARAMETER_AUTOSAVE, 0u, 2u, 0u)) return false;
    if (!ReadObject(node, PARAMETER_AUTOSAVE, 0u, 2u, &value) || value != 0u) return false;
    /* The documented COB-ID is read-only. Pre-operational mode pauses RPDO
     * consumption while its two mapping entries are configured. */
    if (!SendNmt(node, 0x80u) ||
        !ReadObject(node, VELOCITY_RPDO_COMM, 1u, 4u, &value) ||
        value != VELOCITY_RPDO_BASE + node ||
        !WriteObject(node, VELOCITY_RPDO_MAP, 0u, 1u, 0u) ||
        !WriteObject(node, VELOCITY_RPDO_MAP, 1u, 4u, 0x60FF0120u) ||
        !WriteObject(node, VELOCITY_RPDO_MAP, 2u, 4u, 0x60FF0220u) ||
        !WriteObject(node, VELOCITY_RPDO_COMM, 2u, 1u, 254u) ||
        !WriteObject(node, VELOCITY_RPDO_MAP, 0u, 1u, 2u)) {
        return false;
    }
    if (!ReadObject(node, VELOCITY_RPDO_MAP, 0u, 1u, &value) || value != 2u ||
        !ReadObject(node, VELOCITY_RPDO_MAP, 1u, 4u, &value) || value != 0x60FF0120u ||
        !ReadObject(node, VELOCITY_RPDO_MAP, 2u, 4u, &value) || value != 0x60FF0220u ||
        !ReadObject(node, VELOCITY_RPDO_COMM, 2u, 1u, &value) || value != 254u ||
        !SendNmt(node, 0x01u)) {
        return false;
    }
    velocity_pdo_nodes |= bit;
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

bool ZLAC8015D_ReadMaxRPM(uint8_t node, uint32_t *maximum_rpm)
{
    return ReadObject(node, MAX_VELOCITY, 0u, 2u, maximum_rpm);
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

bool ZLAC8015D_ReadCurrent(uint8_t node, ZLAC8015D_Axis axis, int16_t *tenths_amps)
{
    uint32_t value;

    if (!ReadObject(node, ACTUAL_CURRENT, (uint8_t)axis, 2u, &value)) {
        return false;
    }
    *tenths_amps = (int16_t)value;
    return true;
}

bool ZLAC8015D_StatusIsEnabled(uint32_t status, uint8_t axes)
{
    return (status & StatusMask(axes, STATUS_STATE_MASK | STATUS_ALARM_OR_ESTOP))
               == StatusMask(axes, STATUS_OPERATION_ENABLED);
}

bool ZLAC8015D_AreEnabled(uint8_t node, uint8_t axes)
{
    uint32_t status;
    return ZLAC8015D_ReadStatus(node, &status) &&
           ZLAC8015D_StatusIsEnabled(status, axes);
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

/* ZLAC8015D V4: both S-curve profile times are U32 milliseconds. */
#define VELOCITY_ACCEL_TIME_MS 500u
#define VELOCITY_DECEL_TIME_MS 250u

static bool SetVelocityProfileTimes(uint8_t node)
{
    uint8_t axis;

    for (axis = ZLAC8015D_LEFT; axis <= ZLAC8015D_RIGHT; ++axis) {
        if (!WriteObject(node, 0x6083u, axis, 4u, VELOCITY_ACCEL_TIME_MS) ||
            !WriteObject(node, 0x6084u, axis, 4u, VELOCITY_DECEL_TIME_MS)) {
            return false;
        }
    }
    return true;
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
        !ZLAC8015D_ReadMaxRPM(node, &maximum_rpm) ||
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
        !SetVelocityProfileTimes(node) ||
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
