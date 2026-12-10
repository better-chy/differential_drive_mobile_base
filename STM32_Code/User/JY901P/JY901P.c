#include "JY901P.h"
#include "bsp_systick.h"
#include "stm32f4xx.h"

#define JY901P_ADDR_7BIT 0x50u
#define JY901P_REG_AX 0x34u
#define JY901P_REG_GX 0x37u
#define JY901P_REG_GZ 0x39u
#define JY901P_REG_HX 0x3Au
#define JY901P_REG_ROLL 0x3Du
#define JY901P_REG_YAW 0x3Fu
#define JY901P_READ_BYTES (2u * (JY901P_REG_YAW - JY901P_REG_AX + 1u))
#define JY901P_ANGLE_OFFSET (2u * (JY901P_REG_ROLL - JY901P_REG_AX))
#define I2C_TIMEOUT_US 10000u
#define I2C_ERRORS (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR)

void JY901P_Init(void)
{
    GPIO_InitTypeDef gpio;
    I2C_InitTypeDef i2c;

    /* The board's MPU6050 header routes SCL to PB6 and SDA to PB7. */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);
    I2C_DeInit(I2C1);

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_I2C1);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_I2C1);
    gpio.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_OD;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &gpio);

    I2C_StructInit(&i2c);
    i2c.I2C_ClockSpeed = 100000u;
    i2c.I2C_Ack = I2C_Ack_Enable;
    I2C_Init(I2C1, &i2c);
    I2C_Cmd(I2C1, ENABLE);
}

static JY901P_Result WaitForFlag(uint16_t flag, uint32_t started)
{
    uint16_t status;

    do {
        status = I2C1->SR1;
        if ((status & (I2C_ERRORS & ~I2C_SR1_AF)) != 0u) {
            return JY901P_BUS_ERROR;
        }
        if ((status & I2C_SR1_AF) != 0u) {
            return JY901P_NO_ACK;
        }
        if ((status & flag) != 0u) {
            return JY901P_OK;
        }
    } while ((uint32_t)(micros() - started) < I2C_TIMEOUT_US);

    return JY901P_TIMEOUT;
}

static int WaitForIdle(uint32_t started)
{
    while ((I2C1->SR2 & I2C_SR2_BUSY) != 0u || (I2C1->CR1 & I2C_CR1_STOP) != 0u) {
        if ((uint32_t)(micros() - started) >= I2C_TIMEOUT_US) {
            return 0;
        }
    }
    return 1;
}

static JY901P_Result AddressSensor(uint8_t direction, uint32_t started)
{
    JY901P_Result result;

    I2C_GenerateSTART(I2C1, ENABLE);
    result = WaitForFlag(I2C_SR1_SB, started);
    if (result != JY901P_OK) {
        return result;
    }

    I2C_Send7bitAddress(I2C1, JY901P_ADDR_7BIT << 1, direction);
    result = WaitForFlag(I2C_SR1_ADDR, started);
    if (result == JY901P_OK && direction == I2C_Direction_Transmitter) {
        /* Reading SR2 after SR1 clears ADDR and releases SCL. */
        (void)I2C1->SR2;
    }
    return result;
}

static JY901P_Result ReadRegisters(uint8_t first_register, uint8_t *data, unsigned int length)
{
    uint32_t started = micros();
    JY901P_Result result;
    unsigned int index;

    if (!WaitForIdle(started)) {
        JY901P_Init();
        return JY901P_BUS_BUSY;
    }

    I2C_NACKPositionConfig(I2C1, I2C_NACKPosition_Current);
    I2C_AcknowledgeConfig(I2C1, ENABLE);
    result = AddressSensor(I2C_Direction_Transmitter, started);
    if (result != JY901P_OK) {
        goto failed;
    }
    I2C_SendData(I2C1, first_register);
    result = WaitForFlag(I2C_SR1_BTF, started);
    if (result != JY901P_OK) {
        goto failed;
    }

    /* Repeated START after selecting the first data register. */
    result = AddressSensor(I2C_Direction_Receiver, started);
    if (result != JY901P_OK) {
        goto failed;
    }
    if (length == 2u) {
        /* RM0090 two-byte reception: select NACK on the next byte before
         * clearing ADDR, then STOP while both bytes are buffered. */
        I2C_AcknowledgeConfig(I2C1, DISABLE);
        I2C_NACKPositionConfig(I2C1, I2C_NACKPosition_Next);
        (void)I2C1->SR2;
        result = WaitForFlag(I2C_SR1_BTF, started);
        if (result != JY901P_OK) {
            goto failed;
        }
        I2C_GenerateSTOP(I2C1, ENABLE);
        data[0] = I2C_ReceiveData(I2C1);
        data[1] = I2C_ReceiveData(I2C1);
        I2C_NACKPositionConfig(I2C1, I2C_NACKPosition_Current);
        I2C_AcknowledgeConfig(I2C1, ENABLE);
        return JY901P_OK;
    }
    (void)I2C1->SR2;
    for (index = 0u; index < length - 3u; ++index) {
        result = WaitForFlag(I2C_SR1_RXNE, started);
        if (result != JY901P_OK) {
            goto failed;
        }
        data[index] = I2C_ReceiveData(I2C1);
    }

    /* Use the STM32F407 master receiver sequence for the last three bytes. */
    result = WaitForFlag(I2C_SR1_BTF, started);
    if (result != JY901P_OK) {
        goto failed;
    }
    I2C_AcknowledgeConfig(I2C1, DISABLE);
    data[index++] = I2C_ReceiveData(I2C1);
    result = WaitForFlag(I2C_SR1_BTF, started);
    if (result != JY901P_OK) {
        goto failed;
    }
    I2C_GenerateSTOP(I2C1, ENABLE);
    data[index++] = I2C_ReceiveData(I2C1);
    data[index] = I2C_ReceiveData(I2C1);
    I2C_AcknowledgeConfig(I2C1, ENABLE);
    return JY901P_OK;

failed:
    I2C1->SR1 = (uint16_t)~I2C_ERRORS;
    if ((I2C1->SR2 & I2C_SR2_MSL) != 0u) {
        I2C_GenerateSTOP(I2C1, ENABLE);
    }
    if (!WaitForIdle(micros())) {
        JY901P_Init();
    }
    I2C_NACKPositionConfig(I2C1, I2C_NACKPosition_Current);
    I2C_AcknowledgeConfig(I2C1, ENABLE);
    return result;
}

static int16_t DecodeRegister(const uint8_t *bytes)
{
    return (int16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

JY901P_Result JY901P_ReadSample(JY901P_Sample *sample)
{
    uint8_t data[JY901P_READ_BYTES];
    JY901P_Result result = ReadRegisters(JY901P_REG_AX, data, sizeof(data));
    unsigned int axis;

    if (result != JY901P_OK) {
        return result;
    }
    for (axis = 0u; axis < 3u; ++axis) {
        sample->accel_raw[axis] = DecodeRegister(&data[2u * axis]);
        sample->gyro_raw[axis] = DecodeRegister(&data[2u * (JY901P_REG_GX - JY901P_REG_AX + axis)]);
        sample->mag_raw[axis] = DecodeRegister(&data[2u * (JY901P_REG_HX - JY901P_REG_AX + axis)]);
        sample->angle_raw[axis] = DecodeRegister(&data[JY901P_ANGLE_OFFSET + 2u * axis]);
    }
    sample->timestamp_us = micros();
    return JY901P_OK;
}

JY901P_Result JY901P_ReadGyroZ(int16_t *raw_z, uint32_t *timestamp_us)
{
    uint8_t data[2];
    JY901P_Result result = ReadRegisters(JY901P_REG_GZ, data, sizeof(data));

    if (result != JY901P_OK) {
        return result;
    }
    *raw_z = DecodeRegister(data);
    *timestamp_us = micros();
    return JY901P_OK;
}
