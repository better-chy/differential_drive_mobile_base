"""Exercise the production GPIO startup and LED diagnostic on a host model."""

from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def function(path, name, encoding):
    source = (ROOT / path).read_text(encoding=encoding, errors="replace")
    match = re.search(r"void\s+" + name + r"\([^;]*?\)\s*\{", source)
    if match is None:
        raise RuntimeError("Missing production function: " + name)
    start = match.start()
    cursor = match.end()
    depth = 1
    while depth:
        depth += (source[cursor] == "{") - (source[cursor] == "}")
        cursor += 1
    return source[start:cursor] + "\n"


HARDWARE = r"""
#ifndef TEST_GPIO_MODEL_H
#define TEST_GPIO_MODEL_H
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <setjmp.h>
#include <string.h>
typedef struct { uint32_t ODR; uint32_t output_mask; } GPIO_TypeDef;
typedef enum { GPIO_Mode_IN, GPIO_Mode_OUT } GPIOMode_TypeDef;
typedef struct {
    uint32_t GPIO_Pin, GPIO_Mode, GPIO_OType, GPIO_PuPd, GPIO_Speed;
} GPIO_InitTypeDef;
extern GPIO_TypeDef ports[11];
#define GPIO_OType_PP 0
#define GPIO_PuPd_UP 1
#define GPIO_PuPd_DOWN 2
#define GPIO_PuPd_NOPULL 0
#define GPIO_Low_Speed 0
#define ENABLE 1
#define USART1 1
#define USART6 6
#define ADC1 1
#define ADC_Channel_1 1
#endif
"""

MODEL = r"""
#include "stm32f4xx.h"
#include "Mick_IO/Mick_IO.h"
GPIO_TypeDef ports[11];
volatile uint16_t ADC_ConvertedValue[1];
static jmp_buf loop_exit;
static unsigned int ticks;
static uint32_t previous_leds;
static const uint16_t outputs = GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5;
static const uint16_t leds = GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;

static uint16_t actuator_mask(GPIO_TypeDef *port)
{
    return port == GPIOF ? outputs : (port == GPIOA ? GPIO_Pin_0 : 0);
}
void RCC_AHB1PeriphClockCmd(uint32_t clock, int enable) { (void)clock; (void)enable; }
void GPIO_SetBits(GPIO_TypeDef *port, uint16_t pins)
{
    assert((pins & actuator_mask(port)) == 0 && "actuator driven high");
    port->ODR |= pins;
}
void GPIO_ResetBits(GPIO_TypeDef *port, uint16_t pins) { port->ODR &= ~pins; }
void GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *config)
{
    if (config->GPIO_Mode == GPIO_Mode_OUT) {
        assert((port->ODR & config->GPIO_Pin & actuator_mask(port)) == 0
               && "output latch must be low before enabling actuator pin");
        port->output_mask |= config->GPIO_Pin;
    }
}
void UART_send_string(unsigned int port, char *text) { (void)port; (void)text; }
void UART_send_floatdat(unsigned int port, float value) { (void)port; (void)value; }
void MY_ADC_DMA_Init(unsigned int port, unsigned int channel)
{
    (void)port; (void)channel;
    assert(0 && "LED-only diagnostic must not start ADC load testing");
}
uint8_t Read_Key(uint8_t channel) { (void)channel; return 1; }
uint8_t Read_Code_Switch(void) { return 0; }
uint8_t Read_Isolated_Input(uint8_t channel) { (void)channel; return 0; }
static void diagnostic_tick(void)
{
    uint32_t current = GPIOF->ODR & leds;
    assert((GPIOF->ODR & outputs) == 0);
    assert((GPIOA->ODR & GPIO_Pin_0) == 0);
    assert((current ^ previous_leds) == leds && "all three LEDs must toggle");
    previous_leds = current;
    if (++ticks == 128) longjmp(loop_exit, 1);
}
void Delay_10ms(uint32_t units) { assert(units == 50); diagnostic_tick(); }
void Main_Delay(unsigned int value) { (void)value; diagnostic_tick(); }
volatile uint8_t Isolated_Output_Value;
"""

HARNESS = r"""
int main(int argc, char **argv)
{
    assert(argc == 2);
    if (strcmp(argv[1], "startup") == 0) {
        /* Model retained high latches while pins are still inputs. */
        GPIOF->ODR = outputs;
        GPIOA->ODR = GPIO_Pin_0;
        Init_Mick_GPIO();
        assert((GPIOF->ODR & outputs) == 0);
        assert((GPIOA->ODR & GPIO_Pin_0) == 0);
        assert((GPIOF->output_mask & outputs) == outputs);
        assert((GPIOA->output_mask & GPIO_Pin_0) != 0);
        puts("PASS: no actuator pulse during GPIO startup");
    } else {
        if (setjmp(loop_exit) == 0) {
            Test_Mick_IO();
            assert(0 && "diagnostic must not fall through to motor startup");
        }
        puts("PASS: 128 LED cycles with isolated outputs and buzzer off");
    }
    return 0;
}
"""


def main():
    compiler = shutil.which("gcc")
    if compiler is None:
        raise SystemExit("GCC is required for host GPIO tests")
    header = HARDWARE
    for index, letter in enumerate("ABCDEFGHIJK"):
        header += f"#define GPIO{letter} (&ports[{index}])\n"
        header += f"#define RCC_AHB1Periph_GPIO{letter} (1u << {index})\n"
    for index in range(16):
        header += f"#define GPIO_Pin_{index} (1u << {index})\n"
    code = MODEL
    for path, name, encoding in (
        ("Bsp/bsp_gpio/bsp_gpio.c", "My_GPIO_Init", "gbk"),
        ("Bsp/bsp_gpio/bsp_gpio.c", "GPIO_Flip_level", "gbk"),
        ("User/Mick_IO/Mick_IO.c", "Init_Mick_GPIO", "gbk"),
        ("User/Mick_IO/Mick_IO.c", "Set_Isolated_Output", "gbk"),
        ("User/main.c", "Test_Mick_IO", "utf-8"),
    ):
        code += function(path, name, encoding)
    code += HARNESS
    with tempfile.TemporaryDirectory(prefix="chassis-io-tests-") as directory:
        temporary = Path(directory)
        (temporary / "stm32f4xx.h").write_text(header, encoding="utf-8")
        source = temporary / "io_test.c"
        source.write_text(code, encoding="utf-8")
        executable = temporary / "io_test.exe"
        subprocess.run([
            compiler, "-std=c99", "-Werror=implicit-function-declaration",
            "-I", str(temporary), "-I", str(ROOT / "User"),
            str(source), "-o", str(executable),
        ], check=True)
        failed = False
        for case in ("startup", "loop"):
            result = subprocess.run([str(executable), case], capture_output=True)
            print((result.stdout + result.stderr).decode(errors="replace"))
            failed |= result.returncode != 0
        if failed:
            raise SystemExit(1)


if __name__ == "__main__":
    main()
