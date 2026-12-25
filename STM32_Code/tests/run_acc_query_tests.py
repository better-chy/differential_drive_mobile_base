"""Exercise the real ACC command with host-only UART and CAN substitutes."""

from pathlib import Path
import re
import shutil
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
CONSOLE = ROOT / "User/MOTOR_ZLAC8015D/ZLAC8015D_Console.c"


def function(source, name):
    match = re.search(
        r"(?:static\s+)?(?:void|char)\s+" + re.escape(name) + r"\([^;]*?\)\s*\{",
        source,
    )
    if match is None:
        raise RuntimeError("Missing production function: " + name)
    cursor = match.end()
    depth = 1
    while depth:
        if cursor >= len(source):
            raise RuntimeError("Unclosed production function: " + name)
        depth += (source[cursor] == "{") - (source[cursor] == "}")
        cursor += 1
    return source[match.start():cursor] + "\n"


def declaration(source, kind, name):
    match = re.search(
        r"typedef\s+" + kind + r"\s*\{[^}]*\}\s*" + name + r"\s*;",
        source,
    )
    if match is None:
        raise RuntimeError("Missing production type: " + name)
    return match.group() + "\n"


def constant(source, name):
    match = re.search(r"^#define\s+" + name + r"\s+[^\n]+", source, re.MULTILINE)
    if match is None:
        raise RuntimeError("Missing production constant: " + name)
    return match.group() + "\n"


MODEL = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "MOTOR_ZLAC8015D/MOTOR_ZLAC8015D.h"
#define UART4 4u

typedef struct {
    bool begin_ok;
    unsigned int busy_polls;
    ZLAC8015D_SdoResult terminal;
    uint32_t value;
} ReadPlan;
static ReadPlan plans[4];
static unsigned int begin_calls, poll_calls, pending_read, pending_busy;
static unsigned int other_calls, cancel_calls;
static bool pending;
static char output[2048];

static void UART_send_string(unsigned int uart, const char *text)
{
    size_t used = strlen(output), length = strlen(text);
    assert(uart == UART4);
    assert(used + length < sizeof(output));
    memcpy(output + used, text, length + 1u);
}

bool ZLAC8015D_BeginRead(uint8_t node, uint16_t index, uint8_t subindex, uint8_t size)
{
    unsigned int request = begin_calls++;
    assert(request < 4u && "ACC must read exactly four channels");
    assert(!pending && "ACC must finish each SDO before beginning the next");
    assert(node == request / 2u + 1u && "ACC node order must be 1, 1, 2, 2");
    assert(index == 0x6083u && "ACC must upload acceleration time");
    assert(subindex == request % 2u + 1u && "ACC axis order must be L, R");
    assert(size == 4u && "acceleration time is an unsigned 32-bit object");
    if (!plans[request].begin_ok) return false;
    pending = true;
    pending_read = request;
    pending_busy = plans[request].busy_polls;
    return true;
}

ZLAC8015D_SdoResult ZLAC8015D_PollSdo(uint32_t *value)
{
    ZLAC8015D_SdoResult result;
    assert(pending && "ACC must not poll a rejected or completed transaction");
    assert(value != NULL);
    assert(++poll_calls < 100u && "ACC busy loop did not terminate");
    if (pending_busy != 0u) {
        --pending_busy;
        return ZLAC8015D_SDO_BUSY;
    }
    result = plans[pending_read].terminal;
    if (result == ZLAC8015D_SDO_DONE) *value = plans[pending_read].value;
    pending = false;
    return result;
}

void ZLAC8015D_CancelSdo(void) { ++cancel_calls; }
void ZLAC8015D_CancelVelocityBatch(void) { ++cancel_calls; }
static void ResetWebCan(void) { ++cancel_calls; }

/* Other production command branches compile but cannot reach real hardware. */
static void JY901P_Init(void) { ++other_calls; }
static uint32_t micros(void) { return 1000u; }
static void StartWebRelease(bool ease) { (void)ease; ++other_calls; }
static void StopDrives(uint8_t drives) { (void)drives; ++other_calls; }
static void PrintStatus(uint8_t node) { (void)node; ++other_calls; }
static void HandleMove(void) { ++other_calls; }
static void HandleDrive(bool turn) { (void)turn; ++other_calls; }
"""


STATE = r"""
static uint8_t active_drives, stop_unconfirmed;
static ChassisSource chassis_source;
static bool imu_stream, imu_with_mag;
static uint32_t imu_lease_us, last_keepalive;
static bool ParseJog(JogRequest *request) { (void)request; ++other_calls; return false; }
static void StartJog(const JogRequest *request) { (void)request; ++other_calls; }
"""


HARNESS = r"""
static void reset_model(void)
{
    unsigned int i;
    const uint32_t values[4] = {500u, 600u, 0u, 32767u};
    memset(output, 0, sizeof(output));
    active_drives = stop_unconfirmed = 0u;
    chassis_source = CHASSIS_IDLE;
    imu_stream = imu_with_mag = false;
    imu_lease_us = last_keepalive = 0u;
    begin_calls = poll_calls = other_calls = cancel_calls = 0u;
    pending = false;
    for (i = 0u; i < 4u; ++i) {
        plans[i].begin_ok = true;
        plans[i].busy_polls = i % 3u;
        plans[i].terminal = ZLAC8015D_SDO_DONE;
        plans[i].value = values[i];
    }
}

static void expect_output(const char *expected)
{
    if (strcmp(output, expected) != 0) {
        fprintf(stderr, "Expected UART output:\n%sActual UART output:\n%s", expected, output);
        assert(0 && "ACC UART output mismatch");
    }
    assert(other_calls == 0u && "ACC reached an unrelated command or hardware action");
    assert(cancel_calls == 0u && "read-only ACC must not cancel another CAN transaction");
    assert(!pending && "ACC left its transaction unconsumed");
}

static void expect_success(void)
{
    expect_output("ACC N1L: 500 ms\r\n"
                  "ACC N1R: 600 ms\r\n"
                  "ACC N2L: 0 ms\r\n"
                  "ACC N2R: 32767 ms\r\n");
    assert(begin_calls == 4u);
    assert(poll_calls == 7u && "ACC must poll BUSY results until terminal");
}

static void command(const char *text)
{
    char line[100];
    assert(strlen(text) < sizeof(line));
    strcpy(line, text);
    HandleCommand(line);
}

static void busy_guards(void)
{
    unsigned int condition;
    for (condition = 0u; condition < 6u; ++condition) {
        reset_model();
        if (condition == 0u) active_drives = 1u;
        else if (condition == 1u) stop_unconfirmed = 2u;
        else chassis_source = (ChassisSource)(CHASSIS_SERIAL + condition - 2u);
        PrintAccelerationTimes();
        expect_output("BUSY: send ACC after motion and confirmed stop.\r\n");
        assert(begin_calls == 0u && poll_calls == 0u);
    }
    reset_model();
    stop_unconfirmed = 1u;
    command("ACC");
    expect_output("BUSY: send ACC after motion and confirmed stop.\r\n");
    assert(begin_calls == 0u && poll_calls == 0u);
    puts("PASS: active, unconfirmed-stop and every non-idle source block ACC without CAN access");
}

static void failed_reads_continue(void)
{
    unsigned int failed, i;
    for (failed = 0u; failed < 4u; ++failed) {
        char expected[256] = "";
        unsigned int expected_polls = 0u;
        reset_model();
        plans[failed].terminal = ZLAC8015D_SDO_FAILED;
        for (i = 0u; i < 4u; ++i) {
            char line[64];
            expected_polls += plans[i].busy_polls + 1u;
            if (i == failed) {
                snprintf(line, sizeof(line), "ERR ACC N%u%c: read failed.\r\n",
                         i / 2u + 1u, i % 2u == 0u ? 'L' : 'R');
            } else {
                snprintf(line, sizeof(line), "ACC N%u%c: %lu ms\r\n",
                         i / 2u + 1u, i % 2u == 0u ? 'L' : 'R',
                         (unsigned long)plans[i].value);
            }
            strcat(expected, line);
        }
        PrintAccelerationTimes();
        expect_output(expected);
        assert(begin_calls == 4u && poll_calls == expected_polls);
    }
    puts("PASS: a failed upload on any channel reports failure and continues other channels");
}

static void rejected_begin_preserves_transaction(void)
{
    unsigned int rejected, i;
    for (rejected = 0u; rejected < 4u; ++rejected) {
        char expected[256] = "";
        unsigned int expected_polls = 0u;
        reset_model();
        plans[rejected].begin_ok = false;
        for (i = 0u; i < rejected; ++i) {
            char line[64];
            snprintf(line, sizeof(line), "ACC N%u%c: %lu ms\r\n",
                     i / 2u + 1u, i % 2u == 0u ? 'L' : 'R',
                     (unsigned long)plans[i].value);
            strcat(expected, line);
            expected_polls += plans[i].busy_polls + 1u;
        }
        strcat(expected, "BUSY ACC: CAN transaction pending.\r\n");
        PrintAccelerationTimes();
        expect_output(expected);
        assert(begin_calls == rejected + 1u && poll_calls == expected_polls);
    }
    puts("PASS: rejected BeginRead returns immediately without polling or canceling another transaction");
}

static void dispatch_requires_no_arguments(void)
{
    const char *invalid[] = {"ACC extra", "ACC extra more", "ACC\textra", "acc"};
    unsigned int i;
    reset_model();
    command("ACC");
    expect_success();
    reset_model();
    command(" \tACC\t ");
    expect_success();
    for (i = 0u; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        reset_model();
        command(invalid[i]);
        assert(strncmp(output, "ERR command.", strlen("ERR command.")) == 0);
        assert(begin_calls == 0u && poll_calls == 0u);
        assert(other_calls == 0u && cancel_calls == 0u);
    }
    puts("PASS: real command dispatcher accepts standalone ACC and rejects extra arguments");
}

int main(void)
{
    reset_model();
    PrintAccelerationTimes();
    expect_success();
    puts("PASS: four ordered 6083 uploads wait for completion and print milliseconds, including 0 and 32767");
    busy_guards();
    failed_reads_continue();
    rejected_begin_preserves_transaction();
    dispatch_requires_no_arguments();
    return 0;
}
"""


def main():
    source = CONSOLE.read_text(encoding="utf-8")
    # Fail before compiling when production has not implemented the feature yet.
    helper = function(source, "PrintAccelerationTimes")
    dispatch = function(source, "HandleCommand")
    compiler = shutil.which("gcc")
    if compiler is None:
        raise SystemExit("GCC is required for host ACC command tests")
    code = MODEL
    for name in (
        "DRIVE_COUNT", "WHEELS_PER_DRIVE", "WHEEL_COUNT", "ALL_DRIVES",
        "CHASSIS_KEEPALIVE_US", "CONSOLE_UART", "TOKEN_SEPARATOR",
    ):
        code += constant(source, name)
    code += declaration(source, "enum", "ChassisSource")
    code += declaration(source, "struct", "JogRequest")
    code += STATE
    code += function(source, "AxisLetter")
    code += helper + dispatch + HARNESS
    with tempfile.TemporaryDirectory(prefix="chassis-acc-tests-") as directory:
        temporary = Path(directory)
        host_source = temporary / "acc_query_test.c"
        host_source.write_text(code, encoding="utf-8")
        executable = temporary / "acc_query_test.exe"
        subprocess.run([
            compiler, "-std=c99", "-Werror=implicit-function-declaration",
            "-I", str(ROOT / "User"), str(host_source), "-o", str(executable),
        ], check=True)
        subprocess.run([str(executable)], check=True, timeout=10)


if __name__ == "__main__":
    main()
