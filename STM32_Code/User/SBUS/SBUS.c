#include "SBUS.h"
#include "bsp_systick.h"
#include "bsp_uart.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define SBUS_FRAME_SIZE 25u
#define SBUS_FLAGS_OFFSET 23u
#define SBUS_START_BYTE 0x0Fu
#define SBUS_END_BYTE 0x00u
#define SBUS_FLAG_LOST 0x04u
#define SBUS_FLAG_FAILSAFE 0x08u
#define SBUS_FRAME_GAP_US 2000u
#define SBUS_TIMEOUT_US 166000u
#define SBUS_PRINT_INTERVAL_US 1000000u
#define DEBUG_BURST_BYTES 24u
#define DEBUG_BURST_GAP_US 5000u
#define SBUS_USART_ERRORS (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)

typedef struct {
    uint8_t frame[SBUS_FRAME_SIZE];
    uint32_t received_us;
    uint32_t frames;
    uint32_t bytes;
    uint32_t uart_errors;
    uint32_t bad_frames;
    bool have_frame;
    bool link_warning;
} SBUS_Snapshot;

static uint8_t candidate[SBUS_FRAME_SIZE];
static uint8_t length = SBUS_FRAME_SIZE;
static uint32_t last_byte_us;
static volatile SBUS_Snapshot latest;

void SBUS_InitReceiver(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef uart;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_USART2);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_3;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);

    USART_StructInit(&uart);
    uart.USART_BaudRate = 100000u;
    /* On STM32F407 the parity bit occupies the MSB of the configured word. */
    uart.USART_WordLength = USART_WordLength_9b;
    uart.USART_Parity = USART_Parity_Even;
    uart.USART_StopBits = USART_StopBits_2;
    uart.USART_Mode = USART_Mode_Rx;
    USART_Init(USART2, &uart);

    last_byte_us = micros() - SBUS_FRAME_GAP_US;
    USART2_NVIC_Configuration();
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    USART_ITConfig(USART2, USART_IT_PE, ENABLE);
    USART_ITConfig(USART2, USART_IT_ERR, ENABLE);
    USART_Cmd(USART2, ENABLE);
}

static void ReceiveByte(uint8_t byte, uint32_t now)
{
    uint32_t gap = now - last_byte_us;
    unsigned int i;

    last_byte_us = now;
    if (gap >= SBUS_FRAME_GAP_US) {
        if (length > 0u && length < SBUS_FRAME_SIZE) {
            ++latest.bad_frames;
        }
        length = byte == SBUS_START_BYTE ? 0u : SBUS_FRAME_SIZE;
    }
    if (length == SBUS_FRAME_SIZE) {
        return;
    }
    candidate[length++] = byte;
    if (length != SBUS_FRAME_SIZE) {
        return;
    }
    if (candidate[SBUS_FRAME_SIZE - 1u] != SBUS_END_BYTE ||
        (candidate[SBUS_FLAGS_OFFSET] & 0xF0u) != 0u) {
        ++latest.bad_frames;
        return;
    }
    for (i = 0u; i < SBUS_FRAME_SIZE; ++i) {
        latest.frame[i] = candidate[i];
    }
    latest.received_us = now;
    ++latest.frames;
    latest.have_frame = true;
    if ((candidate[SBUS_FLAGS_OFFSET] & (SBUS_FLAG_FAILSAFE | SBUS_FLAG_LOST)) != 0u) {
        latest.link_warning = true;
    }
}

void SBUS_RxIRQ(void)
{
    uint32_t status = USART2->SR;
    uint8_t byte;
    uint32_t now;

    if ((status & (USART_SR_RXNE | SBUS_USART_ERRORS)) == 0u) {
        return;
    }
    /* Read SR then DR to clear RXNE and receive errors. */
    byte = (uint8_t)USART2->DR;
    now = micros();
    if ((status & USART_SR_RXNE) != 0u) {
        ++latest.bytes;
    }
    if ((status & SBUS_USART_ERRORS) != 0u) {
        ++latest.uart_errors;
        length = SBUS_FRAME_SIZE;
        last_byte_us = now;
        return;
    }
    ReceiveByte(byte, now);
}

static void DecodeChannels(const uint8_t frame[SBUS_FRAME_SIZE],
                           unsigned int channel[SBUS_CHANNEL_COUNT])
{
    const uint8_t *payload = &frame[1];
    uint32_t bits = 0u;
    unsigned int bit_count = 0u;
    unsigned int i;

    for (i = 0u; i < SBUS_CHANNEL_COUNT; ++i) {
        while (bit_count < 11u) {
            bits |= (uint32_t)*payload++ << bit_count;
            bit_count += 8u;
        }
        channel[i] = (unsigned int)(bits & 0x7FFu);
        bits >>= 11u;
        bit_count -= 11u;
    }
}

static const char *FrameState(const SBUS_Snapshot *snapshot, uint32_t now)
{
    if (!snapshot->have_frame) {
        return "NO_FRAME";
    }
    if ((uint32_t)(now - snapshot->received_us) >= SBUS_TIMEOUT_US) {
        return "TIMEOUT";
    }
    if ((snapshot->frame[SBUS_FLAGS_OFFSET] & SBUS_FLAG_FAILSAFE) != 0u) {
        return "FAILSAFE";
    }
    if ((snapshot->frame[SBUS_FLAGS_OFFSET] & SBUS_FLAG_LOST) != 0u) {
        return "FRAME_LOST";
    }
    return "OK";
}

static void ReadSnapshot(SBUS_Snapshot *snapshot, bool consume_warning)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    *snapshot = latest;
    if (consume_warning) {
        latest.link_warning = false;
    }
    __set_PRIMASK(primask);
}

bool SBUS_ReadChannels(unsigned int channel[SBUS_CHANNEL_COUNT])
{
    SBUS_Snapshot snapshot;

    ReadSnapshot(&snapshot, true);
    if (!snapshot.have_frame || snapshot.link_warning ||
        (uint32_t)(micros() - snapshot.received_us) >= SBUS_TIMEOUT_US ||
        (snapshot.frame[SBUS_FLAGS_OFFSET] & (SBUS_FLAG_FAILSAFE | SBUS_FLAG_LOST)) != 0u) {
        return false;
    }
    DecodeChannels(snapshot.frame, channel);
    return true;
}

static void SendDiagnosticText(char *text)
{
    size_t remaining = strlen(text);

    /* Let the board's USB serial bridge drain between short bursts. */
    while (remaining != 0u) {
        unsigned int count = remaining > DEBUG_BURST_BYTES ? DEBUG_BURST_BYTES : (unsigned int)remaining;
        uint32_t started;

        UART_send_buffer(UART4, (unsigned char *)text, count);
        text += count;
        remaining -= count;
        started = micros();
        while ((uint32_t)(micros() - started) < DEBUG_BURST_GAP_US) {
        }
    }
}

static void PrintSnapshot(void)
{
    SBUS_Snapshot snapshot;
    uint32_t now;
    char status[112];

    ReadSnapshot(&snapshot, false);
    now = micros();
    snprintf(status, sizeof(status), "SBUS %s frames=%lu bytes=%lu uart_err=%lu bad=%lu",
             FrameState(&snapshot, now), (unsigned long)snapshot.frames,
             (unsigned long)snapshot.bytes, (unsigned long)snapshot.uart_errors,
             (unsigned long)snapshot.bad_frames);
    SendDiagnosticText(status);
    if (snapshot.have_frame && (uint32_t)(now - snapshot.received_us) < SBUS_TIMEOUT_US) {
        unsigned int channel[SBUS_CHANNEL_COUNT];
        char values[64];

        DecodeChannels(snapshot.frame, channel);
        snprintf(values, sizeof(values),
                 " CH1=%u CH2=%u CH3=%u CH4=%u CH5=%u",
                 channel[0], channel[1], channel[2], channel[3], channel[4]);
        SendDiagnosticText(values);
    }
    SendDiagnosticText("\r\n");
}

void SBUS_RunDiagnostic(void)
{
    uint32_t last_print;

    My_Config_USART_Init(UART4, 115200u, 0u);
    SBUS_InitReceiver();
    SendDiagnosticText("\r\nSBUS diagnostic: USART2 PA3 100000 8E2; UART4 115200 8N1.\r\n");
    last_print = micros() - SBUS_PRINT_INTERVAL_US;
    for (;;) {
        uint32_t now = micros();

        if ((uint32_t)(now - last_print) >= SBUS_PRINT_INTERVAL_US) {
            last_print = now;
            PrintSnapshot();
        }
    }
}
