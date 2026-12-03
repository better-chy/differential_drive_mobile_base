#include "ZLAC8015D_Console.h"
#include "MOTOR_ZLAC8015D.h"
#include "bsp_can.h"
#include "bsp_systick.h"
#include "bsp_uart.h"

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
#define CHASSIS_KEEPALIVE_US 500000u
#define BOTH_AXES (ZLAC8015D_LEFT | ZLAC8015D_RIGHT)
#define STATUS_INTERVAL_US 100000u
#define CAN_BITRATE 500000u
#define CONSOLE_UART UART4  /* NIMTE board H2, PC10 TX and PC11 RX. */
#define RX_BUFFER_SIZE 128u
#define RX_ERRORS (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)
#define TOKEN_SEPARATOR " \t"

typedef struct {
    int32_t milli_rpm;
    uint32_t duration_us;
} JogRequest;

typedef struct {
    uint32_t started;
    uint32_t duration_us;
} WheelRun;

/* Node 1 = left side, node 2 = right side. Verify each forward sign with JOG. */
static const int8_t forward_sign[WHEEL_COUNT] = { +1, +1, -1, -1 }; /* 1L, 1R, 2L, 2R */

static const struct {
    const char *name;
    int8_t left;
    int8_t right;
} chassis_actions[] = {
    { "FWD",    2,  2 },
    { "REV",   -2, -2 },
    { "LEFT",   -2,  2 },
    { "RIGHT",  2,  -2 }
};

static volatile uint8_t rx_buffer[RX_BUFFER_SIZE];
static volatile uint8_t rx_head;
static volatile uint8_t rx_tail;
static volatile bool rx_lost;
static WheelRun running[WHEEL_COUNT];
static uint8_t active_drives;
static uint8_t stop_unconfirmed;
static uint32_t last_check;
static bool chassis_running;
static uint32_t last_keepalive;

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
    unsigned int drive;
    char message[96];

    if (drives != 0u) {
        chassis_running = false;
    }
    /* Send stop requests to all involved drives before waiting for state changes. */
    for (drive = 0u; drive < DRIVE_COUNT; ++drive) {
        uint8_t bit = DriveBit(drive);

        if ((drives & bit) == 0u) {
            continue;
        }
        if (!ZLAC8015D_RequestStop((uint8_t)(drive + 1u))) {
            failed |= bit;
        }
        running[drive * WHEELS_PER_DRIVE].duration_us = 0u;
        running[drive * WHEELS_PER_DRIVE + 1u].duration_us = 0u;
    }
    for (drive = 0u; drive < DRIVE_COUNT; ++drive) {
        uint8_t bit = DriveBit(drive);

        if ((drives & bit) != 0u && (failed & bit) == 0u &&
            !ZLAC8015D_ConfirmStopped((uint8_t)(drive + 1u))) {
            failed |= bit;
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

    result = ZLAC8015D_EnableVelocity((uint8_t)(drive + 1u), axes, greatest_rpm, units_per_rpm);
    if (result == ZLAC8015D_ENABLED || result == ZLAC8015D_ENABLE_UNCONFIRMED) {
        active_drives |= DriveBit(drive);
    }
    if (result == ZLAC8015D_ENABLED) {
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

static bool MotionAvailable(void)
{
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

    if (!MotionAvailable()) {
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
    for (drive = 0u; drive < DRIVE_COUNT; ++drive) {
        uint8_t axes = chassis_running ? BOTH_AXES : RunningAxes(drive);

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

static bool ChassisStartCancelled(void)
{
    if (!HasPendingCommand()) {
        return false;
    }
    StopDrives(active_drives);
    UART_send_string(CONSOLE_UART, "ERR MOV: cancelled by pending serial input.\r\n");
    return true;
}

static void StartChassis(const char *action, const int32_t side_rpm[DRIVE_COUNT])
{
    uint16_t units_per_rpm[DRIVE_COUNT];
    unsigned int drive;
    unsigned int wheel;
    char message[80];

    if (!MotionAvailable()) {
        return;
    }
    for (drive = 0u; drive < DRIVE_COUNT; ++drive) {
        if (ChassisStartCancelled() ||
            !EnableDrive(drive, BOTH_AXES, (uint16_t)labs((long)side_rpm[drive]),
                         &units_per_rpm[drive])) {
            return;
        }
    }
    for (wheel = 0u; wheel < WHEEL_COUNT; ++wheel) {
        ZLAC8015D_Axis axis = WheelAxis(wheel);
        int32_t target;

        drive = wheel / WHEELS_PER_DRIVE;
        target = side_rpm[drive] * forward_sign[wheel] * units_per_rpm[drive];
        if (ChassisStartCancelled()) {
            return;
        }
        if (!ZLAC8015D_SetVelocity((uint8_t)(drive + 1u), axis, target)) {
            StopDrives(active_drives);
            snprintf(message, sizeof(message), "ERR MOV %u%c: speed write unconfirmed.\r\n",
                     drive + 1u, AxisLetter(axis));
            UART_send_string(CONSOLE_UART, message);
            return;
        }
    }
    if (ChassisStartCancelled()) {
        return;
    }
    last_keepalive = micros();
    last_check = last_keepalive;
    chassis_running = true;
    snprintf(message, sizeof(message), "MOV OK %s L=%ld R=%ld RPM\r\n",
             action, (long)side_rpm[0], (long)side_rpm[1]);
    UART_send_string(CONSOLE_UART, message);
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
                int32_t side_rpm[DRIVE_COUNT] = {
                    rpm * chassis_actions[i].left / 2,
                    rpm * chassis_actions[i].right / 2
                };

                StartChassis(action, side_rpm);
                return;
            }
        }
    }
    UART_send_string(CONSOLE_UART, "ERR MOV: use MOV FWD|REV|LEFT|RIGHT <1..10 RPM>.\r\n");
}

static void ServiceChassis(void)
{
    if ((uint32_t)(micros() - last_keepalive) >= CHASSIS_KEEPALIVE_US) {
        StopDrives(active_drives);
        UART_send_string(CONSOLE_UART, "ERR MOV: keepalive timeout.\r\n");
    } else {
        CheckDriveStatus();
    }
}

static void HandleCommand(char *line)
{
    const char *command = strtok(line, TOKEN_SEPARATOR);

    if (command == NULL) {
        return;
    }
    if (strcmp(command, "STP") == 0 && strtok(NULL, TOKEN_SEPARATOR) == NULL) {
        StopDrives(ALL_DRIVES);
    } else if (strcmp(command, "STA") == 0 && strtok(NULL, TOKEN_SEPARATOR) == NULL) {
        if (active_drives != 0u) {
            UART_send_string(CONSOLE_UART, "BUSY: send STA after motion or use STP.\r\n");
            return;
        }
        PrintStatus(1u);
        PrintStatus(2u);
    } else if (strcmp(command, "JOG") == 0) {
        JogRequest request[WHEEL_COUNT] = {{0}};

        if (ParseJog(request)) {
            StartJog(request);
        } else {
            UART_send_string(CONSOLE_UART, "ERR JOG: use JOG 2R -10 1.5 1L 20 3 (wheel RPM seconds).\r\n");
        }
    } else if (strcmp(command, "MOV") == 0) {
        HandleMove();
    } else if (strcmp(command, "KEEP") == 0 && strtok(NULL, TOKEN_SEPARATOR) == NULL) {
        uint32_t now = micros();

        if (chassis_running && (uint32_t)(now - last_keepalive) < CHASSIS_KEEPALIVE_US) {
            last_keepalive = now;
        }
    } else {
        UART_send_string(CONSOLE_UART, "ERR command. Use STA, STP, JOG, MOV or KEEP.\r\n");
    }
}

void ZLAC8015D_RunWheelTest(void)
{
    char command[80];
    unsigned int length = 0u;
    bool discard_line = false;
    uint8_t byte;

    My_Config_USART_Init(CONSOLE_UART, 115200, 1);
    UART_send_string(CONSOLE_UART, "\r\nZLAC8015D V4 wheel test (nodes 1 and 2).\r\n");
    if (!CAN_ConfigPolling(CAN1, CAN_BITRATE)) {
        UART_send_string(CONSOLE_UART, "CAN1 initialization failed.\r\n");
        for (;;) {}
    }
    UART_send_string(CONSOLE_UART, "STA | STP | JOG 2R -10 1.5 1L 20 3. End with CR or LF.\r\n");
    UART_send_string(CONSOLE_UART, "MOV FWD|REV|LEFT|RIGHT <1..10 RPM>. Send KEEP every 100 ms while driving.\r\n");

    for (;;) {
        if (TakeInputError()) {
            length = 0u;
            discard_line = true;
            StopDrives(active_drives);
            UART_send_string(CONSOLE_UART, "ERR UART receive. Send a new line.\r\n");
        }
        if (rx_tail != rx_head) {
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
            } else if (length >= sizeof(command) - 1u ||
                       (byte < ' ' && byte != '\t') || byte > '~') {
                discard_line = true;
            } else if (!discard_line) {
                command[length++] = (char)byte;
            }
        }
        if (chassis_running) {
            ServiceChassis();
        } else {
            ServiceJog();
        }
    }
}
