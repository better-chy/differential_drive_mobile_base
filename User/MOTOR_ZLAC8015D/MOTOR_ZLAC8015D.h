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

bool ZLAC8015D_ReadStatus(uint8_t node, uint32_t *status);
bool ZLAC8015D_ReadFault(uint8_t node, uint32_t *fault);
bool ZLAC8015D_ReadSpeed(uint8_t node, ZLAC8015D_Axis axis, int32_t *tenths_rpm);
/* The axes argument is a mask of ZLAC8015D_LEFT and ZLAC8015D_RIGHT. */
bool ZLAC8015D_AreEnabled(uint8_t node, uint8_t axes);
ZLAC8015D_EnableResult ZLAC8015D_EnableVelocity(uint8_t node, uint8_t axes,
                                              uint16_t requested_rpm,
                                              uint16_t *units_per_rpm);
bool ZLAC8015D_SetVelocity(uint8_t node, ZLAC8015D_Axis axis, int32_t velocity_units);
bool ZLAC8015D_RequestStop(uint8_t node);
bool ZLAC8015D_ConfirmStopped(uint8_t node);

#endif
