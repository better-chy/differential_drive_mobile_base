#include <assert.h>
#include <string.h>
#include "MOTOR_Control/MOTOR_Control.h"
#include "MOTOR_APSL2DB/MOTOR_APSL2DB.h"
#include "MOTOR_RMD/MOTOR_RMD.h"
#include "IMU.h"

extern command_t recived_cmd;
USART_TypeDef test_usart1;
imu_Dat IMU_Data;
volatile moto_measure_t moto_chassis[4], moto_rmd_chassis[4];
volatile uint32_t Timer2_Counter2;
static uint8_t emergency_stop;
static double sent_rpm[4];

uint8_t Read_Isolated_Input(uint8_t channel)
{
    return channel == 1 ? emergency_stop : 0;
}

void MOTOR_APSL2DB_Set_RPM(uint16_t id, double rpm) { sent_rpm[id - 1] = rpm; }
void MOTOR_RMD_Set_Angle_ALLMotor(int32_t angle) { (void)angle; }
void MOTOR_RMD_Set_Angle(uint16_t id, uint16_t speed, int32_t angle)
{
    (void)id; (void)speed; (void)angle;
}
void UART_send_string(USART_TypeDef *port, char *data) { (void)port; (void)data; }
void UART_send_buffer(USART_TypeDef *port, unsigned char *data, unsigned int size)
{
    (void)port; (void)data; (void)size;
}

static void put_word(uint8_t *frame, unsigned int index, uint16_t value)
{
    frame[index] = value >> 8;
    frame[index + 1] = value & 0xff;
}

static void send_speed(uint8_t command)
{
    /* Existing protocol: (1.0 + 10) * 100 = 1100; zero rotation = 1000. */
    uint8_t frame[] = {0xAE, 0xEA, 9, 0, 0x04, 0x4C, 0x03, 0xE8,
                       0x03, 0xE8, 0, 0xEF, 0xFE};
    frame[3] = command;
    memset(&recived_cmd, 0, sizeof(recived_cmd));
    Timer2_Counter2 = 19;
    assert(Motor_WriteData_In_Buff(frame, sizeof(frame)) == 1);
    assert(recived_cmd.speed_available == 1);
    assert(Timer2_Counter2 == 0);
}

int main(void)
{
    uint8_t direct[31] = {0xAE, 0xEA, 27, 0xFA};
    const int16_t expected[] = {-10, 20, -30, 40, -50, 60};
    unsigned int i;

    /* No receiver or switch state is required for any supported motion command. */
    send_speed(0xF3);
    assert(recived_cmd.tag_rpm[0] == -112);
    assert(recived_cmd.tag_rpm[1] == -112);
    assert(recived_cmd.tag_rpm[2] == 112);
    assert(recived_cmd.tag_rpm[3] == 112);
    send_speed(0xF2);
    send_speed(0xF4);
    assert(recived_cmd.tag_rpm[0] == -70);
    assert(recived_cmd.tag_rpm[3] == 70);

    for (i = 0; i < 6; i++) {
        put_word(direct, 4 + i * 4, 36000);
        put_word(direct, 6 + i * 4, 10000 + expected[i]);
    }
    direct[29] = 0xEF;
    direct[30] = 0xFE;
    assert(Motor_WriteData_In_Buff(direct, sizeof(direct)) == 1);
    assert(recived_cmd.rpm_available == 1);
    for (i = 0; i < 6; i++) {
        assert(recived_cmd.tag_rpm[i] == expected[i]);
        assert(recived_cmd.tag_angl[i] == 0);
    }

    /* An absent remote must not stop fresh host commands. */
    Timer2_Counter2 = 20;
    Chasiss_Control_Routing();
    assert(recived_cmd.tag_rpm[0] == -10);
    Timer2_Counter2 = 21;
    Chasiss_Control_Routing();
    assert(recived_cmd.rpm_available == 0);
    assert(recived_cmd.speed_available == 0);
    for (i = 0; i < 4; i++) assert(recived_cmd.tag_rpm[i] == 0);

    /* Emergency input must still zero commands sent to all four motors. */
    send_speed(0xF3);
    emergency_stop = 1;
    for (i = 1; i <= 4; i++) ChasissDiffX4_Control_Routing(i);
    for (i = 0; i < 4; i++) assert(sent_rpm[i] == 0);
    assert(recived_cmd.speed_available == 0);
    puts("PASS: host motion commands, timeout boundary, emergency stop");
    return 0;
}
