"""Run the real chassis control code with host-side hardware substitutes."""

from pathlib import Path
import shutil
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
STUBS = {
    "stm32f4xx.h": """
#ifndef TEST_STM32F4XX_H
#define TEST_STM32F4XX_H
#include <stdint.h>
#include <stdio.h>
#define __packed
typedef struct { int unused; } USART_TypeDef;
extern USART_TypeDef test_usart1;
#define USART1 (&test_usart1)
static inline void __set_FAULTMASK(int value) { (void)value; }
static inline void NVIC_SystemReset(void) {}
#endif
""",
    "stm32f4xx_usart.h": '#include "stm32f4xx.h"\n',
    "bsp_uart.h": """
#include "stm32f4xx.h"
void UART_send_string(USART_TypeDef *, char *);
void UART_send_buffer(USART_TypeDef *, unsigned char *, unsigned int);
""",
    "bsp_systick.h": "",
    "Mick_IO/Mick_IO.h": """
#include "stm32f4xx.h"
uint8_t Read_Isolated_Input(uint8_t channel);
""",
}


def main():
    compiler = shutil.which("gcc")
    if compiler is None:
        raise SystemExit("GCC is required for the host control tests")
    with tempfile.TemporaryDirectory(prefix="chassis-control-tests-") as directory:
        temporary = Path(directory)
        for name, content in STUBS.items():
            path = temporary / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content, encoding="ascii")
        executable = temporary / "motor_control_test.exe"
        command = [compiler, "-std=c99", "-Werror=implicit-function-declaration"]
        for include in (temporary, ROOT / "User", ROOT / "User/IMU"):
            command.extend(["-I", str(include)])
        command.extend([
            str(ROOT / "tests/motor_control_host_test.c"),
            str(ROOT / "User/MOTOR_Control/MOTOR_Control.c"),
            "-lm", "-o", str(executable),
        ])
        subprocess.run(command, check=True)
        subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    main()
