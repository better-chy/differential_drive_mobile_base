#ifndef JY901P_H
#define JY901P_H

#include <stdint.h>

typedef enum {
    JY901P_OK,
    JY901P_NO_ACK,
    JY901P_BUS_BUSY,
    JY901P_TIMEOUT,
    JY901P_BUS_ERROR
} JY901P_Result;

typedef struct {
    int16_t mag_raw[3];  /* HX, HY, HZ in register counts */
    int16_t accel_raw[3];
    int16_t gyro_raw[3];  /* X, Y, Z */
    int16_t angle_raw[3]; /* Roll, pitch, yaw. Scale: 180 degrees / 32768. */
    uint32_t timestamp_us;
} JY901P_Sample;

/* Initialize the board's microsecond timer before reading samples. */
void JY901P_Init(void);

/* Update the sample only when the complete register read succeeds. */
JY901P_Result JY901P_ReadSample(JY901P_Sample *sample);

/* Read the Z-axis gyro register independently. Scale: 2000 degrees/s / 32768. */
JY901P_Result JY901P_ReadGyroZ(int16_t *raw_z, uint32_t *timestamp_us);

#endif
