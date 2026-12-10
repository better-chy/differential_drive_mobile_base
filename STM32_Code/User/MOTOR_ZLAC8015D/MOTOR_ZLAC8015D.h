#ifndef MOTOR_ZLAC8015D_H
#define MOTOR_ZLAC8015D_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    ZLAC8015D_LEFT = 1,
    ZLAC8015D_RIGHT = 2
} ZLAC8015D_Axis;

typedef enum {
    ZLAC8015D_NOT_ENABLED,
    ZLAC8015D_SPEED_LIMIT,
    ZLAC8015D_ENABLED,
    ZLAC8015D_ENABLE_UNCONFIRMED
} ZLAC8015D_EnableResult;

typedef enum {
    ZLAC8015D_SDO_IDLE,
    ZLAC8015D_SDO_BUSY,
    ZLAC8015D_SDO_DONE,
    ZLAC8015D_SDO_FAILED
} ZLAC8015D_SdoResult;

/* One transaction at a time. Poll consumes DONE/FAILED and returns to IDLE.
 * Synchronous APIs cancel an outstanding transaction before taking the bus. */
bool ZLAC8015D_BeginRead(uint8_t node, uint16_t index, uint8_t subindex, uint8_t size);
bool ZLAC8015D_BeginWrite(uint8_t node, uint16_t index, uint8_t subindex,
                         uint8_t size, uint32_t value);
ZLAC8015D_SdoResult ZLAC8015D_PollSdo(uint32_t *value);
void ZLAC8015D_CancelSdo(void);
void ZLAC8015D_CanRxIRQ(void);

/* Configure at zero speed. RPDO3 carries both axes as signed 32-bit units.
 * The batch enqueues two node frames together and completes when both are sent.
 * A second-mailbox failure is consumed as FAILED by PollVelocityBatch. */
bool ZLAC8015D_ConfigureVelocityPdo(uint8_t node);
bool ZLAC8015D_BeginVelocityBatch(const int32_t velocity[4]);
ZLAC8015D_SdoResult ZLAC8015D_PollVelocityBatch(void);
void ZLAC8015D_CancelVelocityBatch(void);

bool ZLAC8015D_ReadStatus(uint8_t node, uint32_t *status);
bool ZLAC8015D_ReadFault(uint8_t node, uint32_t *fault);
bool ZLAC8015D_ReadMaxRPM(uint8_t node, uint32_t *maximum_rpm);
bool ZLAC8015D_ReadSpeed(uint8_t node, ZLAC8015D_Axis axis, int32_t *tenths_rpm);
bool ZLAC8015D_ReadCurrent(uint8_t node, ZLAC8015D_Axis axis, int16_t *tenths_amps);
/* The axes argument is a mask of ZLAC8015D_LEFT and ZLAC8015D_RIGHT. */
bool ZLAC8015D_StatusIsEnabled(uint32_t status, uint8_t axes);
bool ZLAC8015D_AreEnabled(uint8_t node, uint8_t axes);
ZLAC8015D_EnableResult ZLAC8015D_EnableVelocity(uint8_t node, uint8_t axes,
                                              uint16_t requested_rpm,
                                              uint16_t *units_per_rpm);
bool ZLAC8015D_SetVelocity(uint8_t node, ZLAC8015D_Axis axis, int32_t velocity_units);
bool ZLAC8015D_RequestStop(uint8_t node);
bool ZLAC8015D_ConfirmStopped(uint8_t node);

#endif
