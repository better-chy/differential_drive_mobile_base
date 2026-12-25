/*
* ??1 ??????
* ??2 ??
* ??3 485??
* ??4 ??5 ??
* ??6 ???????? printf() ??
*/
#include "ZLAC8015D_Console.h"
#include "JY901P/JY901P.h"
#include "MOTOR_ZLAC8015D.h"
#include "bsp_can.h"
#include "bsp_systick.h"
#include "bsp_uart.h"
#ifdef SBUS_CHASSIS_CONTROL
#include "SBUS/SBUS.h"
#endif

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DRIVE_COUNT 2u
#define WHEELS_PER_DRIVE 2u
#define WHEEL_COUNT (DRIVE_COUNT * WHEELS_PER_DRIVE)
#define ALL_DRIVES ((1u << DRIVE_COUNT) - 1u)
#define US_PER_SECOND 1000000u
#define US_PER_MILLISECOND 1000u
#define MILLI_PER_UNIT 1000u
#define MAX_JOG_MILLI_RPM (1000u * MILLI_PER_UNIT)
#define MAX_JOG_DURATION_MS ((UINT32_MAX / US_PER_SECOND) * MILLI_PER_UNIT)
#define MAX_CHASSIS_RPM 300u
#define MOV_ACTIONS "FWD|REV|LEFT|RIGHT"
#define CHASSIS_KEEPALIVE_US 500000u
#define TENTHS_PER_RPM 10
#define WEB_RELEASE_US 320000u
#define WEB_RELEASE_STEP_US 20000u
#define WEB_ZERO_HOLD_LIMIT_US 1200000u
#define GYRO_POLL_US 10000u
#define GYRO_TIMEOUT_US 300000u
#define TURN_FEEDFORWARD_PERCENT 80
#define BOTH_AXES (ZLAC8015D_LEFT | ZLAC8015D_RIGHT)
#define STATUS_INTERVAL_US 100000u
#define CAN_BITRATE 500000u
#define CAN2_COMMAND_ID 0x310u
#define CAN2_STATUS_ID 0x311u
#define CAN2_MAX_TENTHS_RPM 1740
/* Telemetry uplink for the ROS 2 driver. See docs/API_SPEC.md appendix A.2. */
#define CAN2_WHEEL_SPEED_ID 0x312u
#define CAN2_WHEEL_CURRENT_ID 0x313u
#define CAN2_IMU_ANGLE_ID 0x314u
#define CAN2_IMU_GYRO_ID 0x315u
#define CAN2_IMU_ACCEL_ID 0x316u
#define CAN2_IMU_INTERVAL_US 50000u
#define CONSOLE_UART UART4  /* NIMTE board H2, PC10 TX and PC11 RX. */
#define RX_BUFFER_SIZE 128u
#define RX_ERRORS (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)
#define TOKEN_SEPARATOR " \t"

#ifdef SBUS_CHASSIS_CONTROL
#define RADIO_MIN 174   
#define RADIO_CENTER 992
#define RADIO_MAX 1811
#define RADIO_DEAD_ZONE 24
#define RADIO_SCALE 1000
#define RADIO_BASE_RPM 20u
#define RADIO_MAX_RPM 200u
#define RADIO_UPDATE_US 50000u
#define RADIO_RAMP_RPM_PER_SECOND 300u
#endif

typedef enum {
    CHASSIS_IDLE,
    CHASSIS_SERIAL,
    CHASSIS_WEB,
    CHASSIS_WEB_RELEASING,
    CHASSIS_RADIO,
    CHASSIS_CAN2
} ChassisSource;

enum { CAN2_STOP, CAN2_ARM, CAN2_SPEED };
enum { CAN2_STOPPED, CAN2_READY, CAN2_BUSY, CAN2_REJECTED, CAN2_FAULT };

typedef struct {
    int32_t milli_rpm;
    uint32_t duration_us;
} JogRequest;

typedef struct {
    uint32_t started;
    uint32_t duration_us;
} WheelRun;

/* Map CAN nodes 1 and 2 to target indices (left = 0, right = 1). */
static const uint8_t chassis_side_by_drive[DRIVE_COUNT] = { 0u, 1u };

/* Verify each forward sign with JOG. */
static const int8_t forward_sign[WHEEL_COUNT] = { -1, -1, +1, +1 }; /* 1L, 1R, 2L, 2R */

static const struct {
    const char *name;
    int8_t left;
    int8_t right;
} chassis_actions[] = {
    { "FWD",    2,  2 },
    { "REV",   -2, -2 },
    { "LEFT",   2, -2 },
    { "RIGHT", -2,  2 }
};

static volatile uint8_t rx_buffer[RX_BUFFER_SIZE];
static volatile uint8_t rx_head;
static volatile uint8_t rx_tail;
static volatile bool rx_lost;
static WheelRun running[WHEEL_COUNT];
static uint8_t active_drives;
static uint8_t stop_unconfirmed;
static int32_t web_wheel_command[WHEEL_COUNT];
static int32_t web_release_from[WHEEL_COUNT];
static uint32_t web_release_started;
static uint32_t web_release_updated;
static uint32_t last_check;
static ChassisSource chassis_source;
static uint16_t can2_session;
static uint8_t can2_sequence;
static bool can2_telemetry;
static uint32_t can2_imu_updated;
static int16_t can2_speed_tenths[WHEEL_COUNT];
static int16_t can2_current_tenths[WHEEL_COUNT];
static uint8_t can2_speed_mask, can2_current_mask;
static uint16_t chassis_units_per_rpm[DRIVE_COUNT];
static uint32_t last_keepalive;
static uint32_t chassis_max_rpm[DRIVE_COUNT];
static bool imu_stream;
static bool imu_with_mag;
static uint32_t imu_lease_us, imu_sample_us;
static uint32_t gyro_sample_us, gyro_polled_us;
static bool gyro_available;
static bool web_turn_active;
static int32_t web_desired[WHEEL_COUNT];
static uint8_t web_write_pending;
static int32_t web_reply_rpm[DRIVE_COUNT];
static bool web_reply_pending, web_reply_turn;
static uint8_t web_reply_wait;
static int32_t web_speed[WHEEL_COUNT];
static uint32_t web_speed_updated[WHEEL_COUNT];
static uint8_t web_release_speed_pending;

typedef enum {
    WEB_CAN_NONE, WEB_CAN_STATUS, WEB_CAN_CURRENT, WEB_CAN_SPEED
} WebCanOperation;
static WebCanOperation web_can_operation;
static unsigned int web_can_wheel;
static bool web_velocity_pending;
static int32_t web_batch_velocity[WHEEL_COUNT];
static uint32_t web_command_id, web_can_command_id;
static unsigned int web_read_step, web_status_drive;
static uint8_t web_current_valid, web_speed_valid;
static int16_t web_current[WHEEL_COUNT];
static uint32_t web_read_updated, web_status_updated;
static bool web_status_next;

static void ResetWebCan(void);
static void QueueWebTargets(const int32_t target[DRIVE_COUNT]);
static void ServiceFastGyro(void);

#ifdef SBUS_CHASSIS_CONTROL
/* Require a neutral frame after an interrupted motion. */
static bool radio_requires_neutral;
static uint32_t radio_last_update;
static int32_t radio_last_target[DRIVE_COUNT];
#endif

void ZLAC8015D_ConsoleRxIRQ(void)
{
    uint32_t status = CONSOLE_UART->SR;
    uint8_t byte;
    uint8_t next;

    if ((status & (USART_SR_RXNE | RX_ERRORS)) == 0u) {
        return;
    }
    /* Reading SR followed by DR clears RXNE and the USART receive errors. */
    byte = (uint8_t)CONSOLE_UART->DR;
    next = (rx_head + 1u) % RX_BUFFER_SIZE;
    if ((status & RX_ERRORS) != 0u || next == rx_tail) {
        rx_lost = true;
        return;
    }
    rx_buffer[rx_head] = byte;
    rx_head = next;
}

static bool TakeInputError(void)
{
    bool lost;

    __disable_irq();
    lost = rx_lost;
    if (lost) {
        rx_tail = rx_head;
        rx_lost = false;
    }
    __enable_irq();
    return lost;
}

static bool HasPendingCommand(void)
{
    uint8_t head = rx_head;
    uint8_t tail = rx_tail;

    while (tail != head) {
        if (rx_buffer[tail] != '\r' && rx_buffer[tail] != '\n') {
            return true;
        }
        tail = (tail + 1u) % RX_BUFFER_SIZE;
    }
    return rx_lost;
}

static uint8_t DriveBit(unsigned int drive)
{
    return (uint8_t)(1u << drive);
}

static ZLAC8015D_Axis WheelAxis(unsigned int wheel)
{
    return wheel % WHEELS_PER_DRIVE == 0u ? ZLAC8015D_LEFT : ZLAC8015D_RIGHT;
}

static char AxisLetter(ZLAC8015D_Axis axis)
{
    return axis == ZLAC8015D_LEFT ? 'L' : 'R';
}

static void PrintStatus(uint8_t node)
{
    char message[100];
    uint32_t status;
    uint32_t fault;
    int32_t left_speed;
    int32_t right_speed;
    uint8_t release_pending = web_release_speed_pending;

    ResetWebCan();
    web_release_speed_pending = release_pending;
    if (!ZLAC8015D_ReadStatus(node, &status) || !ZLAC8015D_ReadFault(node, &fault)) {
        snprintf(message, sizeof(message), "STA N%u: CAN status read failed.\r\n", (unsigned)node);
        UART_send_string(CONSOLE_UART, message);
        return;
    }

    snprintf(message, sizeof(message), "STA N%u: 6041=0x%08lX 603F=0x%08lX\r\n",
             (unsigned)node, (unsigned long)status, (unsigned long)fault);
    UART_send_string(CONSOLE_UART, message);

    if (ZLAC8015D_ReadSpeed(node, ZLAC8015D_LEFT, &left_speed) &&
        ZLAC8015D_ReadSpeed(node, ZLAC8015D_RIGHT, &right_speed)) {
        snprintf(message, sizeof(message), "N%u speed (0.1 RPM): L=%ld R=%ld\r\n",
                 (unsigned)node, (long)left_speed, (long)right_speed);
    } else {
        snprintf(message, sizeof(message), "N%u: speed read failed.\r\n", (unsigned)node);
    }
    UART_send_string(CONSOLE_UART, message);
}

static void PrintAccelerationTimes(void)
{
    uint8_t node;
    uint8_t axis;
    char message[80];

    if (active_drives != 0u || stop_unconfirmed != 0u || chassis_source != CHASSIS_IDLE) {
        UART_send_string(CONSOLE_UART, "BUSY: send ACC after motion and confirmed stop.\r\n");
        return;
    }
    for (node = 1u; node <= DRIVE_COUNT; ++node) {
        for (axis = ZLAC8015D_LEFT; axis <= ZLAC8015D_RIGHT; ++axis) {
            uint32_t milliseconds = 0u;
            ZLAC8015D_SdoResult result;

            if (!ZLAC8015D_BeginRead(node, 0x6083u, axis, 4u)) {
                UART_send_string(CONSOLE_UART, "BUSY ACC: CAN transaction pending.\r\n");
                return;
            }
            do {
                result = ZLAC8015D_PollSdo(&milliseconds);
            } while (result == ZLAC8015D_SDO_BUSY);

            if (result == ZLAC8015D_SDO_DONE) {
                snprintf(message, sizeof(message), "ACC N%u%c: %lu ms\r\n",
                         (unsigned)node, AxisLetter((ZLAC8015D_Axis)axis),
                         (unsigned long)milliseconds);
            } else {
                snprintf(message, sizeof(message), "ERR ACC N%u%c: read failed.\r\n",
                         (unsigned)node, AxisLetter((ZLAC8015D_Axis)axis));
            }
            UART_send_string(CONSOLE_UART, message);
        }
    }
}

static uint8_t RunningAxes(unsigned int drive)
{
    unsigned int first = drive * WHEELS_PER_DRIVE;
    uint8_t axes = 0u;

    if (running[first].duration_us != 0u) {
        axes |= ZLAC8015D_LEFT;
    }
    if (running[first + 1u].duration_us != 0u) {
        axes |= ZLAC8015D_RIGHT;
    }
    return axes;
}

static bool StopDrives(uint8_t drives)
{
    uint8_t tracked = active_drives | stop_unconfirmed;
    uint8_t failed = 0u;
    bool web = chassis_source == CHASSIS_WEB || chassis_source == CHASSIS_WEB_RELEASING;
    bool can2 = chassis_source == CHASSIS_CAN2;
    unsigned int drive;
    char message[96];

    ResetWebCan();
    web_turn_active = false;
    if (drives != 0u) {
        chassis_source = CHASSIS_IDLE;
        can2_session = 0u;
    }
#ifdef SBUS_CHASSIS_CONTROL
    radio_requires_neutral = true;
#endif
    /* Send stop requests to all involved drives before waiting for state changes. */
    for (drive = 0u; drive < DRIVE_COUNT; ++drive) {
        uint8_t bit = DriveBit(drive);

        if ((drives & bit) == 0u) {
            continue;
        }
        if (web || can2) {
            uint8_t node = (uint8_t)(drive + 1u);
            bool left_zero = ZLAC8015D_SetVelocity(node, ZLAC8015D_LEFT, 0);
            bool right_zero = ZLAC8015D_SetVelocity(node, ZLAC8015D_RIGHT, 0);

            if (left_zero && right_zero) {
                /* Web release has already stopped the wheels before shutdown. */
                if (web) tracked &= (uint8_t)~bit;
            } else {
                snprintf(message, sizeof(message), "BRAKE N%u ZERO_WRITE\r\n", (unsigned)node);
                UART_send_string(CONSOLE_UART, message);
            }
        }
        if (!ZLAC8015D_RequestStop((uint8_t)(drive + 1u))) {
            failed |= bit;
            snprintf(message, sizeof(message), "BRAKE N%u SHUTDOWN_WRITE\r\n", drive + 1u);
            UART_send_string(CONSOLE_UART, message);
        }
        running[drive * WHEELS_PER_DRIVE].duration_us = 0u;
        running[drive * WHEELS_PER_DRIVE + 1u].duration_us = 0u;
    }
    for (drive = 0u; drive < DRIVE_COUNT; ++drive) {
        uint8_t bit = DriveBit(drive);

        if ((drives & bit) != 0u && (failed & bit) == 0u &&
            !ZLAC8015D_ConfirmStopped((uint8_t)(drive + 1u))) {
            failed |= bit;
            snprintf(message, sizeof(message), "BRAKE N%u SHUTDOWN_STATE\r\n", drive + 1u);
            UART_send_string(CONSOLE_UART, message);
        }
    }
    active_drives &= (uint8_t)~drives;
    stop_unconfirmed &= (uint8_t)~drives;
    stop_unconfirmed |= failed & tracked;

    for (drive = 0u; drive < DRIVE_COUNT; ++drive) {
        uint8_t bit = DriveBit(drive);

        if ((drives & bit) == 0u) {
            continue;
        }
        if ((failed & bit) != 0u) {
            snprintf(message, sizeof(message), "STP N%u unconfirmed.\r\n", drive + 1u);
        } else {
            snprintf(message, sizeof(message), "STP N%u confirmed.\r\n", drive + 1u);
        }
        UART_send_string(CONSOLE_UART, message);
    }
    if (stop_unconfirmed != 0u) {
        UART_send_string(CONSOLE_UART, "Use the external emergency stop. Motion locked until STP is confirmed.\r\n");
    }
    return failed == 0u;
}

/* Brake only toward zero, including when the encoder is already slower than the target. */
static int32_t BrakeTarget(int32_t target, int32_t measured)
{
    if (target > 0 && measured > 0) return target < measured ? target : measured;
    if (target < 0 && measured < 0) return target > measured ? target : measured;
    return 0;
}

static void StartWebRelease(bool ease)
{
    uint32_t now = micros();
    uint8_t uncertain = 0u;

    if (web_velocity_pending) {
        /* Either RPDO may have reached its drive before the batch completes. */
        memcpy(web_wheel_command, web_batch_velocity, sizeof(web_wheel_command));
        uncertain = (uint8_t)((1u << WHEEL_COUNT) - 1u);
    }
    ResetWebCan();

    chassis_source = CHASSIS_WEB_RELEASING;
    web_turn_active = false;
    web_reply_pending = false;
    web_write_pending = uncertain;
    web_release_speed_pending = (uint8_t)((1u << WHEEL_COUNT) - 1u);
    web_speed_valid = 0u;
    memset(web_speed_updated, 0, sizeof(web_speed_updated));
    memcpy(web_desired, web_wheel_command, sizeof(web_desired));
    web_release_started = ease ? now : now - WEB_RELEASE_US;
    web_release_updated = now - WEB_RELEASE_STEP_US;
    memset(web_release_from, 0, sizeof(web_release_from));
}

/* Advance one step and return to the serial command loop. A new DRV takes over
 * the already enabled drives during both the ramp and the zero-speed hold. */
static void ServiceWebRelease(void)
{
    uint32_t now = micros();
    uint32_t elapsed = now - web_release_started;
    int32_t progress, remaining;
    bool moving = false;
    unsigned int wheel;

    if (web_release_speed_pending && elapsed < WEB_RELEASE_US) return;
    if (now - web_release_updated < WEB_RELEASE_STEP_US) return;
    web_release_updated = now;
    progress = elapsed >= WEB_RELEASE_US ? 1000 : (int32_t)(elapsed * 1000u / WEB_RELEASE_US);
    remaining = 1000 - progress * progress / 1000 * (3000 - 2 * progress) / 1000;
    for (wheel = 0u; wheel < WHEEL_COUNT; ++wheel) {
        unsigned int drive = wheel / WHEELS_PER_DRIVE;
        int32_t previous = web_desired[wheel];
        bool fresh = web_speed_updated[wheel] != 0u &&
                     (uint32_t)(now - web_speed_updated[wheel]) < 200000u;
        int32_t measured = fresh ? web_speed[wheel] : 0;
        int32_t available, next;
        uint8_t bit = (uint8_t)(1u << wheel);

        if (!fresh || measured != 0) moving = true;
        measured = (int32_t)((int64_t)measured * chassis_units_per_rpm[drive] / TENTHS_PER_RPM);
        available = BrakeTarget(previous, measured);
        if (web_release_from[wheel] == 0) web_release_from[wheel] = available;
        next = BrakeTarget(web_release_from[wheel] * remaining / 1000, available);
        web_desired[wheel] = next;
        if (next != web_wheel_command[wheel]) web_write_pending |= bit;
    }
    if (elapsed >= WEB_RELEASE_US && !web_write_pending && !web_velocity_pending &&
        (!moving || elapsed >= WEB_RELEASE_US + WEB_ZERO_HOLD_LIMIT_US)) {
        StopDrives(active_drives);
    }
}

static bool ReadPositiveThousandths(const char *token, uint32_t maximum, uint32_t *value)
{
    char *end;
    unsigned long whole;
    uint32_t scaled;

    if (token == NULL || !isdigit((unsigned char)*token)) {
        return false;
    }
    whole = strtoul(token, &end, 10);
    if (whole > maximum / MILLI_PER_UNIT) {
        return false;
    }
    scaled = (uint32_t)whole * MILLI_PER_UNIT;
    if (*end == '.') {
        uint32_t place = MILLI_PER_UNIT / 10u;

        ++end;
        if (!isdigit((unsigned char)*end)) {
            return false;
        }
        while (place != 0u && isdigit((unsigned char)*end)) {
            scaled += (uint32_t)(*end++ - '0') * place;
            place /= 10u;
        }
    }
    if (*end != '\0' || scaled == 0u || scaled > maximum) {
        return false;
    }
    *value = scaled;
    return true;
}

static void FormatThousandths(char *text, size_t size, uint32_t value)
{
    unsigned long whole = (unsigned long)(value / MILLI_PER_UNIT);
    unsigned long fraction = (unsigned long)(value % MILLI_PER_UNIT);

    if (fraction == 0u) {
        snprintf(text, size, "%lu", whole);
    } else {
        char *end;

        snprintf(text, size, "%lu.%03lu", whole, fraction);
        end = text + strlen(text) - 1u;
        while (*end == '0') {
            *end-- = '\0';
        }
    }
}

static bool ParseJog(JogRequest request[WHEEL_COUNT])
{
    const char *id;
    bool has_wheel = false;

    while ((id = strtok(NULL, TOKEN_SEPARATOR)) != NULL) {
        const char *rpm_text = strtok(NULL, TOKEN_SEPARATOR);
        const char *time_text = strtok(NULL, TOKEN_SEPARATOR);
        unsigned int wheel;
        bool reverse;
        uint32_t milli_rpm;
        uint32_t duration_ms;

        if ((id[0] != '1' && id[0] != '2') || (id[1] != 'L' && id[1] != 'R') ||
            id[2] != '\0' || rpm_text == NULL) {
            return false;
        }
        reverse = *rpm_text == '-';
        if (reverse || *rpm_text == '+') {
            ++rpm_text;
        }
        if (!ReadPositiveThousandths(rpm_text, MAX_JOG_MILLI_RPM, &milli_rpm) ||
            !ReadPositiveThousandths(time_text, MAX_JOG_DURATION_MS, &duration_ms)) {
            return false;
        }
        wheel = (unsigned int)(id[0] - '1') * WHEELS_PER_DRIVE;
        if (id[1] == 'R') {
            ++wheel;
        }
        if (request[wheel].duration_us != 0u) {
            return false;
        }
        request[wheel].milli_rpm = reverse ? -(int32_t)milli_rpm : (int32_t)milli_rpm;
        request[wheel].duration_us = duration_ms * US_PER_MILLISECOND;
        has_wheel = true;
    }
    return has_wheel;
}

static bool EnableDrive(unsigned int drive, uint8_t axes, uint16_t greatest_rpm,
                        uint16_t *units_per_rpm)
{
    ZLAC8015D_EnableResult result;
    char message[88];

    ResetWebCan();
    result = ZLAC8015D_EnableVelocity((uint8_t)(drive + 1u), axes, greatest_rpm, units_per_rpm);
    if (result == ZLAC8015D_ENABLED || result == ZLAC8015D_ENABLE_UNCONFIRMED) {
        active_drives |= DriveBit(drive);
    }
    if (result == ZLAC8015D_ENABLED &&
        ZLAC8015D_ReadMaxRPM((uint8_t)(drive + 1u), &chassis_max_rpm[drive])) {
        return true;
    }
    StopDrives(active_drives);
    if (result == ZLAC8015D_SPEED_LIMIT) {
        snprintf(message, sizeof(message), "ERR N%u: RPM exceeds configured maximum.\r\n",
                 drive + 1u);
    } else {
        snprintf(message, sizeof(message), "ERR N%u: drive not ready or enable failed. Send STA.\r\n",
                 drive + 1u);
    }
    UART_send_string(CONSOLE_UART, message);
    return false;
}

static bool PrepareJogDrive(unsigned int drive, const JogRequest request[WHEEL_COUNT],
                            uint16_t *units_per_rpm)
{
    unsigned int first = drive * WHEELS_PER_DRIVE;
    unsigned int wheel;
    uint8_t axes = 0u;
    uint16_t greatest_rpm = 0u;

    for (wheel = first; wheel < first + WHEELS_PER_DRIVE; ++wheel) {
        if (request[wheel].duration_us != 0u) {
            uint32_t milli_rpm = (uint32_t)labs((long)request[wheel].milli_rpm);
            uint16_t rpm = (uint16_t)((milli_rpm + MILLI_PER_UNIT - 1u) / MILLI_PER_UNIT);

            axes |= WheelAxis(wheel);
            if (rpm > greatest_rpm) {
                greatest_rpm = rpm;
            }
        }
    }
    return axes == 0u || EnableDrive(drive, axes, greatest_rpm, units_per_rpm);
}

static bool PrepareMotionStart(void)
{
    if (chassis_source == CHASSIS_WEB_RELEASING) {
        StopDrives(active_drives);
    }
    if (stop_unconfirmed != 0u) {
        UART_send_string(CONSOLE_UART, "ERR: STOP unconfirmed. Send STP.\r\n");
        return false;
    }
    if (active_drives != 0u) {
        UART_send_string(CONSOLE_UART, "BUSY: motion running. Send STP to stop.\r\n");
        return false;
    }
    return true;
}

static void StartJog(const JogRequest request[WHEEL_COUNT])
{
    uint16_t units_per_rpm[DRIVE_COUNT];
    int32_t target[WHEEL_COUNT];
    unsigned int drive;
    unsigned int wheel;
    char message[72];

    if (!PrepareMotionStart()) {
        return;
    }
    for (drive = 0u; drive < DRIVE_COUNT; ++drive) {
        if (HasPendingCommand()) {
            StopDrives(active_drives);
            UART_send_string(CONSOLE_UART, "JOG cancelled: additional serial input pending.\r\n");
            return;
        }
        if (!PrepareJogDrive(drive, request, &units_per_rpm[drive])) {
            return;
        }
    }
    /* Check every requested speed against its drive's resolution before starting motion. */
    for (wheel = 0u; wheel < WHEEL_COUNT; ++wheel) {
        int32_t scaled;

        if (request[wheel].duration_us == 0u) {
            continue;
        }
        scaled = request[wheel].milli_rpm * units_per_rpm[wheel / WHEELS_PER_DRIVE];
        if (scaled % (int32_t)MILLI_PER_UNIT != 0) {
            StopDrives(active_drives);
            snprintf(message, sizeof(message), "ERR %u%c: RPM not supported by drive resolution.\r\n",
                     wheel / WHEELS_PER_DRIVE + 1u, AxisLetter(WheelAxis(wheel)));
            UART_send_string(CONSOLE_UART, message);
            return;
        }
        target[wheel] = scaled / (int32_t)MILLI_PER_UNIT;
    }
    for (wheel = 0u; wheel < WHEEL_COUNT; ++wheel) {
        uint8_t node = (uint8_t)(wheel / WHEELS_PER_DRIVE + 1u);
        ZLAC8015D_Axis axis = WheelAxis(wheel);

        if (request[wheel].duration_us == 0u) {
            continue;
        }
        if (HasPendingCommand()) {
            StopDrives(active_drives);
            UART_send_string(CONSOLE_UART, "JOG cancelled: additional serial input pending.\r\n");
            return;
        }
        running[wheel].started = micros();
        running[wheel].duration_us = request[wheel].duration_us;
        if (!ZLAC8015D_SetVelocity(node, axis, target[wheel])) {
            StopDrives(active_drives);
            snprintf(message, sizeof(message), "ERR %u%c: speed write unconfirmed.\r\n",
                     (unsigned)node, AxisLetter(axis));
            UART_send_string(CONSOLE_UART, message);
            return;
        }
    }
    last_check = micros();
    for (wheel = 0u; wheel < WHEEL_COUNT; ++wheel) {
        if (request[wheel].duration_us != 0u) {
            char speed[12];
            char seconds[12];

            FormatThousandths(speed, sizeof(speed), (uint32_t)labs((long)request[wheel].milli_rpm));
            FormatThousandths(seconds, sizeof(seconds), request[wheel].duration_us / US_PER_MILLISECOND);
            snprintf(message, sizeof(message), "JOG %u%c %s%s RPM %s s\r\n",
                     wheel / WHEELS_PER_DRIVE + 1u, AxisLetter(WheelAxis(wheel)),
                     request[wheel].milli_rpm < 0 ? "-" : "", speed, seconds);
            UART_send_string(CONSOLE_UART, message);
        }
    }
}

static void CheckDriveStatus(void)
{
    uint32_t now = micros();
    unsigned int drive;
    char message[64];

    if ((uint32_t)(now - last_check) < STATUS_INTERVAL_US) {
        return;
    }
    last_check = now;
    ResetWebCan();
    for (drive = 0u; drive < DRIVE_COUNT; ++drive) {
        uint8_t axes = chassis_source != CHASSIS_IDLE ? BOTH_AXES : RunningAxes(drive);

        if ((active_drives & DriveBit(drive)) != 0u &&
            !ZLAC8015D_AreEnabled((uint8_t)(drive + 1u), axes)) {
            StopDrives(active_drives);
            snprintf(message, sizeof(message), "ERR N%u: drive status lost or unsafe.\r\n",
                     drive + 1u);
            UART_send_string(CONSOLE_UART, message);
            return;
        }
    }
}

static void ServiceJog(void)
{
    uint8_t finished_drives = 0u;
    unsigned int wheel;
    char message[64];

    if (active_drives == 0u) {
        return;
    }
    for (wheel = 0u; wheel < WHEEL_COUNT; ++wheel) {
        uint8_t node = (uint8_t)(wheel / WHEELS_PER_DRIVE + 1u);
        ZLAC8015D_Axis axis = WheelAxis(wheel);
        WheelRun *run = &running[wheel];

        if (run->duration_us == 0u || (uint32_t)(micros() - run->started) < run->duration_us) {
            continue;
        }
        /* Each axis has its own target. The drive-wide stop would also stop its partner. */
        if (!ZLAC8015D_SetVelocity(node, axis, 0)) {
            StopDrives(active_drives);
            snprintf(message, sizeof(message), "ERR %u%c: zero speed write unconfirmed.\r\n",
                     (unsigned)node, AxisLetter(axis));
            UART_send_string(CONSOLE_UART, message);
            return;
        }
        run->duration_us = 0u;
        if (RunningAxes(node - 1u) == 0u) {
            finished_drives |= DriveBit(node - 1u);
        }
        snprintf(message, sizeof(message), "DONE %u%c target=0\r\n",
                 (unsigned)node, AxisLetter(axis));
        UART_send_string(CONSOLE_UART, message);
    }
    if (finished_drives != 0u && !StopDrives(finished_drives)) {
        StopDrives(active_drives);
        return;
    }

    CheckDriveStatus();
}

#ifdef SBUS_CHASSIS_CONTROL
typedef enum {
    RADIO_INPUT_VALID,
    RADIO_INPUT_LOST,
    RADIO_INPUT_OUT_OF_RANGE
} RadioInput;

static int32_t RadioAxis(unsigned int channel)
{
    int32_t delta = (int32_t)channel - RADIO_CENTER;

    if (delta > RADIO_DEAD_ZONE) {
        return (delta - RADIO_DEAD_ZONE) * RADIO_SCALE /
               (RADIO_MAX - RADIO_CENTER - RADIO_DEAD_ZONE);
    }
    if (delta < -RADIO_DEAD_ZONE) {
        return (delta + RADIO_DEAD_ZONE) * RADIO_SCALE /
               (RADIO_CENTER - RADIO_MIN - RADIO_DEAD_ZONE);
    }
    return 0;
}

static RadioInput ReadRadioTargets(int32_t target[DRIVE_COUNT])
{
    unsigned int channels[SBUS_CHANNEL_COUNT];
    int32_t turn;
    int32_t throttle;
    int32_t limit;
    int32_t peak;

    if (!SBUS_ReadChannels(channels)) {
        return RADIO_INPUT_LOST;
    }
    if (channels[0] < RADIO_MIN - 24 || channels[0] > RADIO_MAX + 24 ||
        channels[1] < RADIO_MIN - 24 || channels[1] > RADIO_MAX + 24 ||
        channels[2] < RADIO_MIN - 24 || channels[2] > RADIO_MAX + 24) {
        return RADIO_INPUT_OUT_OF_RANGE;
    }
    turn = -RadioAxis(channels[0]);
    throttle = RadioAxis(channels[1]);
    if (channels[2] < RADIO_MIN) {
        channels[2] = RADIO_MIN;
    } else if (channels[2] > RADIO_MAX) {
        channels[2] = RADIO_MAX;
    }
    limit = RADIO_BASE_RPM * TENTHS_PER_RPM +
            (int32_t)((channels[2] - RADIO_MIN) *
                      ((RADIO_MAX_RPM - RADIO_BASE_RPM) * TENTHS_PER_RPM) /
                      (RADIO_MAX - RADIO_MIN));
    target[0] = throttle + turn;
    target[1] = throttle - turn;
    peak = (int32_t)(labs((long)throttle) + labs((long)turn));
    if (peak < RADIO_SCALE) {
        peak = RADIO_SCALE;
    }
    target[0] = target[0] * limit / peak;
    target[1] = target[1] * limit / peak;
    return RADIO_INPUT_VALID;
}

static bool RadioMoving(const int32_t target[DRIVE_COUNT])
{
    return target[0] != 0 || target[1] != 0;
}

static void RampRadioTargets(int32_t target[DRIVE_COUNT])
{
    const int32_t max_step = (int32_t)(RADIO_RAMP_RPM_PER_SECOND * TENTHS_PER_RPM *
                                      RADIO_UPDATE_US / US_PER_SECOND);
    const int32_t stopped[DRIVE_COUNT] = {0};
    const int32_t *current = chassis_source == CHASSIS_RADIO ? radio_last_target : stopped;
    int32_t delta[DRIVE_COUNT];
    int32_t peak = 0;
    unsigned int side;

    for (side = 0u; side < DRIVE_COUNT; ++side) {
        int32_t distance;

        /* Ramp through zero before changing the direction of either side. */
        if ((current[side] > 0 && target[side] < 0) ||
            (current[side] < 0 && target[side] > 0)) {
            target[side] = 0;
        }
        delta[side] = target[side] - current[side];
        distance = (int32_t)labs((long)delta[side]);
        if (distance > peak) {
            peak = distance;
        }
    }
    /* Scale both changes by the same factor to preserve their proportion. */
    if (peak > max_step) {
        for (side = 0u; side < DRIVE_COUNT; ++side) {
            target[side] = current[side] + delta[side] * max_step / peak;
        }
    }
}

static void StopRadioMotion(RadioInput input)
{
    bool stopped = StopDrives(active_drives);

    if (stopped && input != RADIO_INPUT_OUT_OF_RANGE) {
        radio_requires_neutral = false;
    }
    if (input == RADIO_INPUT_LOST) {
        UART_send_string(CONSOLE_UART, "RC STOP: signal lost.\r\n");
    } else if (input == RADIO_INPUT_OUT_OF_RANGE) {
        UART_send_string(CONSOLE_UART, "RC STOP: channels out of range.\r\n");
    } else {
        UART_send_string(CONSOLE_UART, "RC STOP: neutral.\r\n");
    }
}

static bool CheckRadioMotion(int32_t target[DRIVE_COUNT])
{
    RadioInput input = ReadRadioTargets(target);

    if (input == RADIO_INPUT_VALID && (chassis_source == CHASSIS_RADIO || RadioMoving(target))) {
        return true;
    }
    StopRadioMotion(input);
    return false;
}
#endif

static bool ChassisWriteCancelled(ChassisSource source)
{
#ifdef SBUS_CHASSIS_CONTROL
    if (source == CHASSIS_RADIO) {
        int32_t target[DRIVE_COUNT];

        if (chassis_source == CHASSIS_IDLE && HasPendingCommand()) {
            StopDrives(active_drives);
            UART_send_string(CONSOLE_UART, "RC STOP: pending serial input.\r\n");
            return true;
        }
        return !CheckRadioMotion(target);
    }
#endif
    if ((source != CHASSIS_SERIAL && source != CHASSIS_CAN2) || !HasPendingCommand()) {
        return false;
    }
    StopDrives(active_drives);
    UART_send_string(CONSOLE_UART, source == CHASSIS_CAN2 ?
                     "CAN2 start cancelled: additional serial input pending.\r\n" :
                     "ERR MOV: cancelled by pending serial input.\r\n");
    return true;
}

static bool WriteChassisTargets(ChassisSource source, const int32_t target[DRIVE_COUNT])
{
    unsigned int wheel;
    char message[80];

    for (wheel = 0u; wheel < WHEEL_COUNT; ++wheel) {
        unsigned int drive = wheel / WHEELS_PER_DRIVE;
        ZLAC8015D_Axis axis = WheelAxis(wheel);
        int32_t velocity = target[chassis_side_by_drive[drive]] * forward_sign[wheel] *
                           chassis_units_per_rpm[drive] / TENTHS_PER_RPM;

        if (ChassisWriteCancelled(source)) {
            return false;
        }
        if (!ZLAC8015D_SetVelocity((uint8_t)(drive + 1u), axis, velocity)) {
            StopDrives(active_drives);
            snprintf(message, sizeof(message), "ERR %s %u%c: speed write unconfirmed.\r\n",
                     source == CHASSIS_RADIO ? "RC" : "MOV",
                     drive + 1u, AxisLetter(axis));
            UART_send_string(CONSOLE_UART, message);
            return false;
        }
        if (source == CHASSIS_WEB) web_wheel_command[wheel] = velocity;
    }
    return !ChassisWriteCancelled(source);
}

static bool StartChassis(ChassisSource source, int32_t target[DRIVE_COUNT], uint16_t radio_limit)
{
    unsigned int drive;

    if (!PrepareMotionStart()) {
        return false;
    }
    for (drive = 0u; drive < DRIVE_COUNT; ++drive) {
        int32_t side_target = target[chassis_side_by_drive[drive]];
        uint16_t limit = source == CHASSIS_RADIO ? radio_limit :
                         (uint16_t)(labs((long)side_target) / TENTHS_PER_RPM);

        if ((source == CHASSIS_WEB || source == CHASSIS_CAN2) &&
            !ZLAC8015D_ConfigureVelocityPdo((uint8_t)(drive + 1u))) {
            StopDrives(active_drives);
            UART_send_string(CONSOLE_UART, "ERR DRV: velocity PDO configuration failed.\r\n");
            return false;
        }
        if (ChassisWriteCancelled(source) ||
            !EnableDrive(drive, BOTH_AXES, limit, &chassis_units_per_rpm[drive])) {
            return false;
        }
    }
#ifdef SBUS_CHASSIS_CONTROL
    if (source == CHASSIS_RADIO) {
        if (!CheckRadioMotion(target)) {
            return false;
        }
        RampRadioTargets(target);
    }
#endif
    if (source == CHASSIS_WEB || source == CHASSIS_CAN2) {
        memset(web_wheel_command, 0, sizeof(web_wheel_command));
        memset(web_desired, 0, sizeof(web_desired));
    } else if (!WriteChassisTargets(source, target)) {
        return false;
    }
    last_keepalive = micros();
    last_check = last_keepalive;
    chassis_source = source;
    return true;
}

static void HandleMove(void)
{
    const char *action = strtok(NULL, TOKEN_SEPARATOR);
    const char *speed = strtok(NULL, TOKEN_SEPARATOR);
    uint32_t milli_rpm;
    unsigned int i;

    if (action != NULL && strtok(NULL, TOKEN_SEPARATOR) == NULL &&
        ReadPositiveThousandths(speed, MAX_CHASSIS_RPM * MILLI_PER_UNIT, &milli_rpm) &&
        milli_rpm % MILLI_PER_UNIT == 0u) {
        int32_t rpm = (int32_t)(milli_rpm / MILLI_PER_UNIT);

        for (i = 0u; i < sizeof(chassis_actions) / sizeof(chassis_actions[0]); ++i) {
            if (strcmp(action, chassis_actions[i].name) == 0) {
                int32_t target[DRIVE_COUNT] = {
                    (rpm * chassis_actions[i].left / 2) * TENTHS_PER_RPM,
                    (rpm * chassis_actions[i].right / 2) * TENTHS_PER_RPM
                };

                if (StartChassis(CHASSIS_SERIAL, target, 0u)) {
                    char message[80];

                    snprintf(message, sizeof(message), "MOV OK %s L=%ld R=%ld RPM\r\n", action,
                             (long)(target[0] / TENTHS_PER_RPM), (long)(target[1] / TENTHS_PER_RPM));
                    UART_send_string(CONSOLE_UART, message);
                }
                return;
            }
        }
    }
    UART_send_string(CONSOLE_UART, "ERR MOV: use MOV " MOV_ACTIONS " <1..300 RPM>.\r\n");
}

static void ServiceChassis(void)
{
    if ((uint32_t)(micros() - last_keepalive) >= CHASSIS_KEEPALIVE_US) {
        if (chassis_source == CHASSIS_WEB) {
            StartWebRelease(false);
        } else {
            StopDrives(active_drives);
        }
        UART_send_string(CONSOLE_UART, "ERR MOV: keepalive timeout.\r\n");
    } else if (chassis_source != CHASSIS_WEB) {
        CheckDriveStatus();
    }
}

static bool ReadDriveRPM(const char *text, int32_t *rpm)
{
    char *end;
    long value;

    if (text == NULL) {
        return false;
    }
    value = strtol(text, &end, 10);
    if (end == text || *end != '\0' ||
        value < -(long)MAX_CHASSIS_RPM || value > (long)MAX_CHASSIS_RPM) {
        return false;
    }
    *rpm = (int32_t)value;
    return true;
}

static void HandleDrive(bool turn)
{
    int32_t rpm[DRIVE_COUNT], target[DRIVE_COUNT];
    unsigned int drive;
    char message[88];

    if (chassis_source == CHASSIS_CAN2) {
        UART_send_string(CONSOLE_UART, "BUSY: CAN2 control active.\r\n");
        return;
    }
    if (!ReadDriveRPM(strtok(NULL, TOKEN_SEPARATOR), &rpm[0]) ||
        !ReadDriveRPM(strtok(NULL, TOKEN_SEPARATOR), &rpm[1])) {
        UART_send_string(CONSOLE_UART, "ERR DRV: invalid left/right RPM.\r\n");
        return;
    }
    if (turn) {
        const char *rate_text = strtok(NULL, TOKEN_SEPARATOR);
        char *end;
        long rate;

        if (rate_text == NULL) {
            UART_send_string(CONSOLE_UART, "ERR TRN: use TRN <left RPM> <right RPM> <0.1 deg/s>.\r\n");
            return;
        }
        rate = strtol(rate_text, &end, 10);
        if (end == rate_text || *end != '\0' || rate < -900 || rate > 900 ||
            rpm[0] != -rpm[1] || ((rpm[0] == 0) != (rate == 0)) ||
            (rpm[0] > 0 && rate < 0) || (rpm[0] < 0 && rate > 0)) {
            UART_send_string(CONSOLE_UART, "ERR TRN: wheel direction and yaw target must agree.\r\n");
            return;
        }
    }
    if (strtok(NULL, TOKEN_SEPARATOR) != NULL) {
        UART_send_string(CONSOLE_UART, "ERR DRV: too many arguments.\r\n");
        return;
    }
    target[0] = rpm[0] * TENTHS_PER_RPM;
    target[1] = rpm[1] * TENTHS_PER_RPM;
    if (turn) {
        if (!imu_stream) JY901P_Init();
        imu_stream = true;
        imu_lease_us = micros();
        gyro_polled_us = micros() - GYRO_POLL_US;
        ServiceFastGyro();
        if (!gyro_available || (uint32_t)(micros() - gyro_sample_us) >= GYRO_TIMEOUT_US) {
            UART_send_string(CONSOLE_UART, "ERR TRN: gyro unavailable.\r\n");
            return;
        }
    }
    if (chassis_source == CHASSIS_WEB || chassis_source == CHASSIS_WEB_RELEASING ||
        chassis_source == CHASSIS_SERIAL) {
        if (chassis_source != CHASSIS_WEB_RELEASING &&
            (uint32_t)(micros() - last_keepalive) >= CHASSIS_KEEPALIVE_US) {
            ServiceChassis();
            return;
        }
        for (drive = 0u; drive < DRIVE_COUNT; ++drive) {
            if ((uint32_t)labs((long)rpm[chassis_side_by_drive[drive]]) > chassis_max_rpm[drive]) {
                StopDrives(active_drives);
                snprintf(message, sizeof(message), "ERR DRV N%u: RPM exceeds configured maximum.\r\n", drive + 1u);
                UART_send_string(CONSOLE_UART, message);
                return;
            }
        }
    } else if (rpm[0] != 0 || rpm[1] != 0) {
        if (!StartChassis(CHASSIS_WEB, target, 0u)) return;
    } else {
        if (!PrepareMotionStart()) return;
        if (turn) {
            ResetWebCan();
            for (drive = 0u; drive < DRIVE_COUNT; ++drive) {
                if (!ZLAC8015D_ConfigureVelocityPdo((uint8_t)(drive + 1u))) {
                    UART_send_string(CONSOLE_UART, "ERR TRN: velocity PDO configuration failed.\r\n");
                    return;
                }
            }
            memset(web_desired, 0, sizeof(web_desired));
            web_write_pending = (uint8_t)((1u << WHEEL_COUNT) - 1u);
            web_reply_rpm[0] = web_reply_rpm[1] = 0;
            web_reply_turn = web_reply_pending = true;
            web_reply_wait = web_write_pending;
            ++web_command_id;
        } else {
            UART_send_string(CONSOLE_UART, "DRV OK L=0 R=0 RPM\r\n");
        }
        return;
    }
    if (turn) {
        /* Apply the TRN feedforward after validating the requested RPM. */
        target[0] = target[0] * TURN_FEEDFORWARD_PERCENT / 100;
        target[1] = -target[0];
    }
    web_turn_active = turn;
    chassis_source = CHASSIS_WEB;
    web_release_speed_pending = 0u;
    last_keepalive = micros();
    web_reply_rpm[0] = rpm[0];
    web_reply_rpm[1] = rpm[1];
    web_reply_pending = true;
    ++web_command_id;
    web_reply_turn = turn;
    web_reply_wait = (uint8_t)((1u << WHEEL_COUNT) - 1u);
    QueueWebTargets(target);
}

#ifdef SBUS_CHASSIS_CONTROL
static void ServiceRadio(void)
{
    int32_t target[DRIVE_COUNT];
    uint32_t now = micros();
    RadioInput input = ReadRadioTargets(target);

    if (stop_unconfirmed != 0u ||
        (active_drives != 0u && chassis_source != CHASSIS_RADIO)) {
        return;
    }
    if (input != RADIO_INPUT_VALID) {
        if (chassis_source == CHASSIS_RADIO) {
            StopRadioMotion(input);
        }
        return;
    }
    if (chassis_source == CHASSIS_IDLE && !RadioMoving(target)) {
        radio_requires_neutral = false;
        return;
    }
    if (radio_requires_neutral || HasPendingCommand()) {
        return;
    }
    if (chassis_source == CHASSIS_IDLE) {
        if (!StartChassis(CHASSIS_RADIO, target, RADIO_MAX_RPM)) {
            return;
        }
        UART_send_string(CONSOLE_UART, "RC ACTIVE\r\n");
    } else {
        if ((uint32_t)(now - radio_last_update) < RADIO_UPDATE_US) {
            return;
        }
        RampRadioTargets(target);
        if (target[0] == radio_last_target[0] && target[1] == radio_last_target[1]) {
            /* Release the drives one update after applying a neutral zero target. */
            if (!RadioMoving(target)) {
                StopRadioMotion(RADIO_INPUT_VALID);
            }
            return;
        }
        if (!WriteChassisTargets(CHASSIS_RADIO, target)) {
            return;
        }
    }
    radio_last_update = micros();
    radio_last_target[0] = target[0];
    radio_last_target[1] = target[1];
}
#endif

/* The web client renews its subscription while idle. DRV/KEEP renew it in motion. */
/* Alternate current and encoder speed, one CAN request per step. */
static void ResetWebCan(void)
{
    ZLAC8015D_CancelVelocityBatch();
    ZLAC8015D_CancelSdo();
    web_velocity_pending = false;
    web_can_operation = WEB_CAN_NONE;
    web_write_pending = 0u;
    web_reply_pending = false;
    web_release_speed_pending = 0u;
    web_current_valid = web_speed_valid = 0u;
    web_read_step = 0u;
}

static void QueueWebTargets(const int32_t target[DRIVE_COUNT])
{
    unsigned int wheel;
    for (wheel = 0u; wheel < WHEEL_COUNT; ++wheel) {
        unsigned int drive = wheel / WHEELS_PER_DRIVE;
        uint8_t bit = (uint8_t)(1u << wheel);
        web_desired[wheel] = target[chassis_side_by_drive[drive]] * forward_sign[wheel] *
                             chassis_units_per_rpm[drive] / TENTHS_PER_RPM;
        if (web_desired[wheel] != web_wheel_command[wheel]) {
            web_write_pending |= bit;
        } else if (!web_velocity_pending) {
            web_write_pending &= (uint8_t)~bit;
            web_reply_wait &= (uint8_t)~bit;
        }
    }
}

static uint16_t ReadCAN2U16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static void ReplyCAN2(uint8_t status, uint8_t seq, uint16_t session)
{
    CanTxMsg reply = {0};

    reply.StdId = CAN2_STATUS_ID;
    reply.IDE = CAN_ID_STD;
    reply.RTR = CAN_RTR_DATA;
    reply.DLC = 8u;
    reply.Data[0] = status;
    reply.Data[1] = seq;
    reply.Data[2] = (uint8_t)session;
    reply.Data[3] = (uint8_t)(session >> 8);
    /* Advertise the common wheel limit only after both drives are enabled.
     * Legacy peers ignore these reserved bytes. 0x50,0x46 mark this extension. */
    if (status == CAN2_READY) {
        uint16_t limit = CAN2_MAX_TENTHS_RPM;
        unsigned int drive;
        for (drive = 0u; drive < DRIVE_COUNT; ++drive) {
            if (chassis_max_rpm[drive] < limit / TENTHS_PER_RPM) {
                limit = (uint16_t)(chassis_max_rpm[drive] * TENTHS_PER_RPM);
            }
        }
        reply.Data[4] = (uint8_t)limit;
        reply.Data[5] = (uint8_t)(limit >> 8);
        reply.Data[6] = 0x50u;
        reply.Data[7] = 0x46u;
    }
    CAN_Transmit(CAN2, &reply);
}

static int16_t ClampTenths(int32_t value)
{
    if (value > 32767) return 32767;
    if (value < -32768) return -32768;
    return (int16_t)value;
}

/* Four little-endian int16 values: LF, LR, RF, RR. */
static void SendCAN2Quad(uint32_t id, const int16_t value[WHEEL_COUNT])
{
    CanTxMsg frame = {0};
    unsigned int wheel;

    frame.StdId = id;
    frame.IDE = CAN_ID_STD;
    frame.RTR = CAN_RTR_DATA;
    frame.DLC = 8u;
    for (wheel = 0u; wheel < WHEEL_COUNT; ++wheel) {
        frame.Data[wheel * 2u] = (uint8_t)(uint16_t)value[wheel];
        frame.Data[wheel * 2u + 1u] = (uint8_t)((uint16_t)value[wheel] >> 8);
    }
    CAN_Transmit(CAN2, &frame);
}

/* Three little-endian int16 values plus a read status at data[6]; 0 means success. */
static void SendCAN2Triple(uint32_t id, const int16_t value[3], uint8_t ok)
{
    CanTxMsg frame = {0};
    unsigned int axis;

    frame.StdId = id;
    frame.IDE = CAN_ID_STD;
    frame.RTR = CAN_RTR_DATA;
    frame.DLC = 8u;
    for (axis = 0u; axis < 3u; ++axis) {
        frame.Data[axis * 2u] = (uint8_t)(uint16_t)value[axis];
        frame.Data[axis * 2u + 1u] = (uint8_t)((uint16_t)value[axis] >> 8);
    }
    frame.Data[6] = ok;
    CAN_Transmit(CAN2, &frame);
}

/* Uplink wheel speed, current and IMU samples to the ROS 2 driver.
 * Runs only while CAN2 is initialised. The wheel frames reuse the existing
 * SDO read cycle, so they stop while the radio or the serial console owns
 * the drive bus; the driver then sees stale telemetry and marks odom invalid. */
static void ServiceCan2Telemetry(void)
{
    uint32_t now = micros();
    JY901P_Sample sample;
    static const int16_t zero[3] = { 0, 0, 0 };
    static bool imu_ready;

    if (!can2_telemetry) return;
    if ((uint32_t)(now - can2_imu_updated) < CAN2_IMU_INTERVAL_US) return;
    can2_imu_updated = now;

    /* JY901P_Init is otherwise only reached through the IMU1/IMU9 command. */
    if (!imu_ready) {
        JY901P_Init();
        imu_ready = true;
    }

    if (JY901P_ReadSample(&sample) != JY901P_OK) {
        SendCAN2Triple(CAN2_IMU_ANGLE_ID, zero, 1u);
        SendCAN2Triple(CAN2_IMU_GYRO_ID, zero, 1u);
        SendCAN2Triple(CAN2_IMU_ACCEL_ID, zero, 1u);
        return;
    }
    SendCAN2Triple(CAN2_IMU_ANGLE_ID, sample.angle_raw, 0u);
    SendCAN2Triple(CAN2_IMU_GYRO_ID, sample.gyro_raw, 0u);
    SendCAN2Triple(CAN2_IMU_ACCEL_ID, sample.accel_raw, 0u);
}

static void HandleCAN2Command(const CanRxMsg *frame)
{
    uint16_t session;
    uint8_t opcode, seq, step;
    int32_t target[DRIVE_COUNT];
    unsigned int drive;

    if (frame->IDE != CAN_ID_STD || frame->RTR != CAN_RTR_DATA ||
        frame->StdId != CAN2_COMMAND_ID || frame->DLC != 8u) return;
    opcode = frame->Data[0];
    seq = frame->Data[1];
    session = ReadCAN2U16(frame->Data + 2);
    if (session == 0u) return;
    target[0] = (int16_t)ReadCAN2U16(frame->Data + 4);
    target[1] = (int16_t)ReadCAN2U16(frame->Data + 6);

    if (opcode == CAN2_ARM) {
        if (target[0] != 0 || target[1] != 0) return;
        if (chassis_source != CHASSIS_IDLE || active_drives != 0u || HasPendingCommand()) {
            ReplyCAN2(CAN2_BUSY, seq, session);
        } else if (StartChassis(CHASSIS_CAN2, target, 0u)) {
            can2_session = session;
            can2_sequence = seq;
            ReplyCAN2(CAN2_READY, seq, session);
        } else {
            ReplyCAN2(CAN2_FAULT, seq, session);
        }
        return;
    }

    if (chassis_source != CHASSIS_CAN2 || session != can2_session) {
        ReplyCAN2(chassis_source == CHASSIS_IDLE && stop_unconfirmed == 0u ? CAN2_STOPPED : CAN2_BUSY,
                  seq, session);
        return;
    }
    if (opcode == CAN2_STOP && target[0] == 0 && target[1] == 0) {
        ReplyCAN2(StopDrives(active_drives) ? CAN2_STOPPED : CAN2_FAULT, seq, session);
        return;
    }
    if (opcode != CAN2_SPEED) return;
    step = (uint8_t)(seq - can2_sequence);
    if (step == 0u || step >= 128u) return;
    for (drive = 0u; drive < DRIVE_COUNT; ++drive) {
        long speed = labs((long)target[chassis_side_by_drive[drive]]);
        if (speed > CAN2_MAX_TENTHS_RPM ||
            (uint32_t)(speed + TENTHS_PER_RPM - 1) / TENTHS_PER_RPM > chassis_max_rpm[drive]) {
            StopDrives(active_drives);
            ReplyCAN2(CAN2_REJECTED, seq, session);
            return;
        }
    }
    can2_sequence = seq;
    last_keepalive = micros();
    QueueWebTargets(target);
    ReplyCAN2(CAN2_READY, seq, session);
}

static void ServiceCAN2(void)
{
    unsigned int remaining;
    CanRxMsg frame;

    if (chassis_source == CHASSIS_CAN2 &&
        (uint32_t)(micros() - last_keepalive) >= CHASSIS_KEEPALIVE_US) {
        StopDrives(active_drives);
        UART_send_string(CONSOLE_UART, "CAN2 STOP: command timeout.\r\n");
    }
    remaining = CAN_MessagePending(CAN2, CAN_FIFO0);
    for (; remaining != 0u; --remaining) {
        CAN_Receive(CAN2, CAN_FIFO0, &frame);
        HandleCAN2Command(&frame);
    }
}

static void ServiceFastGyro(void)
{
    uint32_t now = micros();
    int16_t gyro_z_raw;

    if ((!imu_stream && !web_turn_active) || (uint32_t)(now - gyro_polled_us) < GYRO_POLL_US) return;
    gyro_polled_us = now;
    if (JY901P_ReadGyroZ(&gyro_z_raw, &gyro_sample_us) == JY901P_OK) gyro_available = true;
}

static void ServiceWebTurn(void)
{
    if (chassis_source == CHASSIS_WEB && web_turn_active &&
        (!gyro_available || (uint32_t)(micros() - gyro_sample_us) >= GYRO_TIMEOUT_US)) {
        StartWebRelease(false);
        UART_send_string(CONSOLE_UART, "ERR TRN: gyro unavailable.\r\n");
    }
}

static void ServiceWebCan(void)
{
    uint32_t now = micros(), value = 0u;
    unsigned int wheel;
    char frame[100];

    if (web_velocity_pending) {
        ZLAC8015D_SdoResult result = ZLAC8015D_PollVelocityBatch();
        if (result == ZLAC8015D_SDO_FAILED || result == ZLAC8015D_SDO_IDLE) {
            StopDrives(active_drives);
            UART_send_string(CONSOLE_UART, "ERR DRV: CAN velocity batch failed.\r\n");
            return;
        }
        if (result == ZLAC8015D_SDO_DONE) {
            web_velocity_pending = false;
            for (wheel = 0u; wheel < WHEEL_COUNT; ++wheel) {
                web_wheel_command[wheel] = web_batch_velocity[wheel];
                if (web_can_command_id == web_command_id) {
                    web_reply_wait &= (uint8_t)~(1u << wheel);
                }
                if (web_desired[wheel] == web_batch_velocity[wheel]) {
                    web_write_pending &= (uint8_t)~(1u << wheel);
                    web_reply_wait &= (uint8_t)~(1u << wheel);
                }
            }
        }
    }
    if (web_write_pending && !web_velocity_pending &&
        !(chassis_source == CHASSIS_WEB_RELEASING && web_release_speed_pending &&
          (uint32_t)(now - web_release_started) < WEB_RELEASE_US)) {
        if (ZLAC8015D_BeginVelocityBatch(web_desired)) {
            memcpy(web_batch_velocity, web_desired, sizeof(web_batch_velocity));
            web_can_command_id = web_command_id;
            web_velocity_pending = true;
        }
    }
    if (web_can_operation != WEB_CAN_NONE) {
        ZLAC8015D_SdoResult result = ZLAC8015D_PollSdo(&value);
        bool success;
        if (result == ZLAC8015D_SDO_BUSY) return;
        success = result == ZLAC8015D_SDO_DONE;
        wheel = web_can_wheel;
        if (web_can_operation == WEB_CAN_STATUS) {
            if (!success || !ZLAC8015D_StatusIsEnabled(value, BOTH_AXES)) {
                StopDrives(active_drives);
                UART_send_string(CONSOLE_UART, "ERR DRV: drive status lost or unsafe.\r\n");
                return;
            }
        } else if (web_can_operation == WEB_CAN_CURRENT) {
            if (success) {
                web_current[wheel] = (int16_t)value;
                web_current_valid |= (uint8_t)(1u << wheel);
                if (can2_telemetry) {
                    can2_current_tenths[wheel] =
                        ClampTenths((int32_t)(int16_t)value * forward_sign[wheel]);
                    can2_current_mask |= (uint8_t)(1u << wheel);
                }
            }
            if (imu_stream && wheel == WHEEL_COUNT - 1u) {
                snprintf(frame, sizeof(frame), "CUR1 %lu %u %d %d %d %d\r\n",
                         (unsigned long)now, (unsigned)web_current_valid,
                         web_current[0], web_current[1], web_current[2], web_current[3]);
                UART_send_string(CONSOLE_UART, frame);
                web_current_valid = 0u;
            }
            /* Send only when all four wheels reported; a partial frame would make
             * the driver integrate a mixed fresh/stale pair. */
            if (can2_telemetry && wheel == WHEEL_COUNT - 1u && can2_current_mask == 0x0Fu) {
                SendCAN2Quad(CAN2_WHEEL_CURRENT_ID, can2_current_tenths);
            }
            if (wheel == WHEEL_COUNT - 1u) can2_current_mask = 0u;
        } else if (web_can_operation == WEB_CAN_SPEED) {
            bool release_read = (web_release_speed_pending & (1u << wheel)) != 0u;
            if (web_release_speed_pending & (1u << wheel)) {
                web_release_speed_pending &= (uint8_t)~(1u << wheel);
                if (!success) web_release_started = now - WEB_RELEASE_US;
            }
            web_speed_updated[wheel] = success ? now : 0u;
            if (success) {
                web_speed[wheel] = (int32_t)value;
                web_speed_valid |= (uint8_t)(1u << wheel);
                if (can2_telemetry) {
                    /* web_speed is in 0.1 RPM with the drive's native sign; the
                     * ROS 2 driver expects chassis-forward-positive. */
                    can2_speed_tenths[wheel] = ClampTenths((int32_t)value * forward_sign[wheel]);
                    can2_speed_mask |= (uint8_t)(1u << wheel);
                }
            }
            if (imu_stream && wheel == WHEEL_COUNT - 1u) {
                snprintf(frame, sizeof(frame), "SPD1 %lu %u %ld %ld %ld %ld\r\n",
                         (unsigned long)now, (unsigned)web_speed_valid,
                         (long)web_speed[0], (long)web_speed[1], (long)web_speed[2], (long)web_speed[3]);
                UART_send_string(CONSOLE_UART, frame);
                web_speed_valid = 0u;
            }
            /* Send only when all four wheels reported; a partial frame would make
             * the driver integrate a mixed fresh/stale pair. */
            if (can2_telemetry && wheel == WHEEL_COUNT - 1u && can2_speed_mask == 0x0Fu) {
                SendCAN2Quad(CAN2_WHEEL_SPEED_ID, can2_speed_tenths);
            }
            if (wheel == WHEEL_COUNT - 1u) can2_speed_mask = 0u;
            if (release_read && !web_release_speed_pending && chassis_source == CHASSIS_WEB_RELEASING) {
                web_can_operation = WEB_CAN_NONE;
                return;
            }
        }
        web_can_operation = WEB_CAN_NONE;
    }
    if (web_reply_pending && !web_reply_wait) {
        snprintf(frame, sizeof(frame), "%s OK L=%ld R=%ld RPM\r\n",
                 web_reply_turn ? "TRN" : "DRV", (long)web_reply_rpm[0], (long)web_reply_rpm[1]);
        UART_send_string(CONSOLE_UART, frame);
        web_reply_pending = false;
    }
    if (chassis_source == CHASSIS_WEB_RELEASING &&
        (uint32_t)(now - web_release_started) < WEB_RELEASE_US) {
        for (wheel = 0u; wheel < WHEEL_COUNT; ++wheel) {
            if (web_release_speed_pending & (1u << wheel)) {
                if (ZLAC8015D_BeginRead((uint8_t)(wheel / WHEELS_PER_DRIVE + 1u),
                                      0x606Cu, (uint8_t)WheelAxis(wheel), 4u)) {
                    web_can_operation = WEB_CAN_SPEED;
                    web_can_wheel = wheel;
                }
                return;
            }
        }
    }
    if ((chassis_source == CHASSIS_WEB || chassis_source == CHASSIS_WEB_RELEASING ||
         chassis_source == CHASSIS_CAN2) &&
        (uint32_t)(now - web_status_updated) >= 50000u &&
        (web_status_next || !imu_stream || chassis_source == CHASSIS_CAN2)) {
        if (ZLAC8015D_BeginRead((uint8_t)(web_status_drive + 1u), 0x6041u, 0u, 4u)) {
            web_can_operation = WEB_CAN_STATUS;
            web_status_drive = (web_status_drive + 1u) % DRIVE_COUNT;
            web_status_updated = now;
            web_status_next = false;
        }
        return;
    }
    if (!imu_stream && !can2_telemetry) {
        web_read_step = 0u;
        web_current_valid = web_speed_valid = 0u;
        return;
    }
    if (chassis_source == CHASSIS_RADIO || rx_head != rx_tail ||
        (uint32_t)(now - web_read_updated) < 12500u) return;
    wheel = web_read_step / 2u;
    if (ZLAC8015D_BeginRead((uint8_t)(wheel / WHEELS_PER_DRIVE + 1u),
                          (web_read_step & 1u) ? 0x606Cu : 0x6077u,
                          (uint8_t)WheelAxis(wheel), (web_read_step & 1u) ? 4u : 2u)) {
        web_can_operation = (web_read_step & 1u) ? WEB_CAN_SPEED : WEB_CAN_CURRENT;
        web_can_wheel = wheel;
        web_read_updated = now;
        web_status_next = true;
        web_read_step = (web_read_step + 1u) % (WHEEL_COUNT * 2u);
    }
}

static void ServiceWebImu(void)
{
    JY901P_Sample sample;
    char frame[112];
    int length;
    uint32_t now = micros();
    if (!imu_stream) return;
    if ((uint32_t)(now - imu_lease_us) >= 5000000u) {
        imu_stream = false;
        return;
    }
    if (chassis_source == CHASSIS_RADIO || rx_head != rx_tail ||
        (uint32_t)(now - imu_sample_us) < 50000u) return;
    imu_sample_us = now;
    if (JY901P_ReadSample(&sample) != JY901P_OK) {
        UART_send_string(CONSOLE_UART, imu_with_mag ? "IMU9 LOST\r\n" : "IMU1 LOST\r\n");
        return;
    }
    length = snprintf(frame, sizeof(frame), "%s %lu %d %d %d %d %d %d %d %d %d",
             imu_with_mag ? "IMU9" : "IMU1",
             (unsigned long)sample.timestamp_us,
             sample.angle_raw[0], sample.angle_raw[1], sample.angle_raw[2],
             sample.gyro_raw[0], sample.gyro_raw[1], sample.gyro_raw[2],
             sample.accel_raw[0], sample.accel_raw[1], sample.accel_raw[2]);
    if (imu_with_mag) {
        snprintf(frame + length, sizeof(frame) - length, " %d %d %d\r\n",
                 sample.mag_raw[0], sample.mag_raw[1], sample.mag_raw[2]);
    } else {
        strcpy(frame + length, "\r\n");
    }
    UART_send_string(CONSOLE_UART, frame);
}

static void HandleCommand(char *line)
{
    const char *command = strtok(line, TOKEN_SEPARATOR);

    if (command == NULL) {
        return;
    }
    if ((strcmp(command, "IMU1") == 0 || strcmp(command, "IMU9") == 0) && strtok(NULL, TOKEN_SEPARATOR) == NULL) {
        imu_with_mag = strcmp(command, "IMU9") == 0;
        if (!imu_stream) JY901P_Init();
        imu_stream = true;
        imu_lease_us = micros();
        return;
    }
    if (imu_stream && (strcmp(command, "DRV") == 0 || strcmp(command, "TRN") == 0 ||
                       strcmp(command, "KEEP") == 0))
        imu_lease_us = micros();
    if (strcmp(command, "STP") == 0 && strtok(NULL, TOKEN_SEPARATOR) == NULL) {
        if (chassis_source == CHASSIS_WEB) {
            StartWebRelease(true);
        } else if (chassis_source != CHASSIS_WEB_RELEASING) {
            StopDrives(ALL_DRIVES);
        }
    } else if (strcmp(command, "STA") == 0 && strtok(NULL, TOKEN_SEPARATOR) == NULL) {
        if (active_drives != 0u && chassis_source != CHASSIS_WEB_RELEASING) {
            UART_send_string(CONSOLE_UART, "BUSY: send STA after motion or use STP.\r\n");
            return;
        }
        PrintStatus(1u);
        PrintStatus(2u);
    } else if (strcmp(command, "ACC") == 0 && strtok(NULL, TOKEN_SEPARATOR) == NULL) {
        PrintAccelerationTimes();
    } else if (strcmp(command, "JOG") == 0) {
        JogRequest request[WHEEL_COUNT] = {{0}};

        if (ParseJog(request)) {
            StartJog(request);
        } else {
            UART_send_string(CONSOLE_UART, "ERR JOG: use JOG 2R -10 1.5 1L 20 3 (wheel RPM seconds).\r\n");
        }
    } else if (strcmp(command, "MOV") == 0) {
        HandleMove();
    } else if (strcmp(command, "DRV") == 0 || strcmp(command, "TRN") == 0) {
        HandleDrive(strcmp(command, "TRN") == 0);
    } else if (strcmp(command, "KEEP") == 0 && strtok(NULL, TOKEN_SEPARATOR) == NULL) {
        uint32_t now = micros();

        if ((chassis_source == CHASSIS_SERIAL || chassis_source == CHASSIS_WEB) &&
            (uint32_t)(now - last_keepalive) < CHASSIS_KEEPALIVE_US) {
            last_keepalive = now;
        }
    } else {
        UART_send_string(CONSOLE_UART, "ERR command. Use STA, ACC, STP, JOG, MOV, DRV or KEEP.\r\n");
    }
}

void ZLAC8015D_RunWheelTest(void)
{
    char command[80];
    unsigned int length = 0u;
    bool discard_line = false;
    bool can2_ready;
    uint8_t byte;

    My_Config_USART_Init(CONSOLE_UART, 115200, 1);
    UART_send_string(CONSOLE_UART, "\r\nZLAC8015D V4 wheel test (nodes 1 and 2).\r\n");
    if (!CAN_ConfigInterrupt(CAN1, CAN_BITRATE)) {
        UART_send_string(CONSOLE_UART, "CAN1 initialization failed.\r\n");
        for (;;) {}
    }
    can2_ready = CAN_ConfigPolling(CAN2, CAN_BITRATE) == CAN_InitStatus_Success;
    if (!can2_ready) UART_send_string(CONSOLE_UART, "CAN2 initialization failed.\r\n");
    can2_telemetry = can2_ready;
    UART_send_string(CONSOLE_UART, "STA | ACC | STP | JOG 2R -10 1.5 1L 20 3. End with CR or LF.\r\n");
    UART_send_string(CONSOLE_UART, "MOV " MOV_ACTIONS " <1..300 RPM>. Send KEEP every 100 ms while driving.\r\n");
    UART_send_string(CONSOLE_UART, "DRV <left RPM> <right RPM>, each -300..300. STP releases both drives.\r\n");
    UART_send_string(CONSOLE_UART, "TRN <left RPM> <right RPM> <0.1 deg/s>: open-loop turn with gyro watchdog.\r\n");
#ifdef SBUS_CHASSIS_CONTROL
    UART_send_string(CONSOLE_UART, "SBUS control: CH1 steering, CH2 throttle.\r\n");
#endif

    for (;;) {
        if (can2_ready) ServiceCAN2();
        if (can2_ready) ServiceCan2Telemetry();
        if (TakeInputError()) {
            length = 0u;
            discard_line = true;
            StopDrives(active_drives);
            UART_send_string(CONSOLE_UART, "ERR UART receive. Send a new line.\r\n");
        }
        while (rx_tail != rx_head) {
            byte = rx_buffer[rx_tail];
            rx_tail = (rx_tail + 1u) % RX_BUFFER_SIZE;
            if (byte == '\r' || byte == '\n') {
                if (discard_line) {
                    UART_send_string(CONSOLE_UART, "ERR line discarded.\r\n");
                } else if (length != 0u) {
                    command[length] = '\0';
                    HandleCommand(command);
                }
                length = 0u;
                discard_line = false;
                break;
            } else if (length >= sizeof(command) - 1u ||
                       (byte < ' ' && byte != '\t') || byte > '~') {
                discard_line = true;
            } else if (!discard_line) {
                command[length++] = (char)byte;
            }
        }
#ifdef SBUS_CHASSIS_CONTROL
        ServiceRadio();
#endif
        if (chassis_source == CHASSIS_WEB_RELEASING) {
            ServiceWebRelease();
        } else if (chassis_source == CHASSIS_SERIAL || chassis_source == CHASSIS_WEB) {
            ServiceChassis();
        } else if (chassis_source == CHASSIS_RADIO) {
            CheckDriveStatus();
        } else if (chassis_source == CHASSIS_IDLE) {
            ServiceJog();
        }
        ServiceFastGyro();
        ServiceWebTurn();
        ServiceWebCan();
        ServiceWebImu();
    }
}
