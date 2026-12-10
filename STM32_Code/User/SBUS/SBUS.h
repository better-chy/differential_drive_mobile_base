#ifndef SBUS_H
#define SBUS_H

#include <stdbool.h>

#define SBUS_CHANNEL_COUNT 5u

void SBUS_InitReceiver(void);
bool SBUS_ReadChannels(unsigned int channel[SBUS_CHANNEL_COUNT]);
void SBUS_RxIRQ(void);
void SBUS_RunDiagnostic(void);

#endif
