"""Exercise the real BCM sonar decoder and buzzer with front/side warnings."""
from pathlib import Path
import os
import re
import subprocess
import tempfile
import uuid

SOURCE = Path(__file__).resolve().parents[1] / "BCM_ECU/Core/Src/main.c"


def section(source, name):
    return source.split("/* USER CODE BEGIN " + name + " */", 1)[1].split(
        "/* USER CODE END " + name + " */", 1
    )[0]


def function(source, name):
    return re.search(
        r"^static [^\n;]+\b" + name + r"\([^;]*?\)\n\{\n.*?^\}",
        source, re.M | re.S
    )[0]


STUBS = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t TickType_t;
typedef struct { uint16_t outputs; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
static GPIO_TypeDef gpioA, gpioB;
#define GPIOA (&gpioA)
#define GPIOB (&gpioB)
#define GPIO_PIN_5 (1U << 5)
#define configTICK_RATE_HZ 1000U
#define configUSE_16_BIT_TICKS 0
#define configUSE_TASK_NOTIFICATIONS 1
static void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState on)
{
    if (on) port->outputs |= pin;
    else port->outputs &= (uint16_t)~pin;
}
"""

HARNESS = r"""
static BcmCanFrame frame(uint32_t at, uint8_t frontLevel, uint8_t frontCm)
{
    BcmCanFrame f = {0};
    f.id = BCM_CAN_SONAR; f.length = 6; f.receivedAt = at;
    f.bytes[0] = f.bytes[4] = 0; f.bytes[1] = f.bytes[5] = 200;
    f.bytes[2] = frontLevel; f.bytes[3] = frontCm;
    return f;
}

static void test_front_cadence(void)
{
    const unsigned periods[] = {0, 250, 800, 1400};
    const uint8_t distances[] = {0, 8, 15, 40};
    for (uint8_t level = 1; level <= 3; ++level) {
        BcmBlindSpot blind = {0};
        BcmCanFrame f = frame(0, level, distances[level]);
        gpioA.outputs = (1U << 9); /* The buzzer must not alter the brake lamp. */
        for (uint32_t at = 0; at <= 2800; at += 10) {
            if (at % 100 == 0) {
                f.receivedAt = at;
                Bcm_BlindSpotAccept(&blind, &f);
            }
            Bcm_BlindSpotStep(&blind, at);
            assert(blind.level == level);
            assert(blind.phase == ((at % periods[level]) < 100));
            assert(!!(gpioB.outputs & GPIO_PIN_5) == blind.phase);
            assert(gpioA.outputs == (1U << 9));
        }
    }
}

static void test_nearest_sensor_and_reset(void)
{
    BcmBlindSpot blind = {0};
    BcmCanFrame f = frame(0, 2, 15);
    f.bytes[0] = 3; f.bytes[1] = 40;
    Bcm_BlindSpotAccept(&blind, &f); Bcm_BlindSpotStep(&blind, 0);
    assert(blind.level == 2 && blind.phase); /* Front wins over far left. */
    f.bytes[4] = 1; f.bytes[5] = 8; f.receivedAt = 100;
    Bcm_BlindSpotAccept(&blind, &f); Bcm_BlindSpotStep(&blind, 100);
    assert(blind.level == 1 && blind.phase); /* Right wins over front. */
    f.bytes[2] = f.bytes[3] = 255; f.receivedAt = 150;
    Bcm_BlindSpotAccept(&blind, &f); Bcm_BlindSpotStep(&blind, 200);
    assert(blind.level == 1 && !blind.phase); /* No cadence reset for same level. */
    f.bytes[4] = f.bytes[5] = 255; f.receivedAt = 250;
    Bcm_BlindSpotAccept(&blind, &f); Bcm_BlindSpotStep(&blind, 250);
    assert(blind.level == 3 && blind.phase);
    f = frame(300, 0, 51);
    Bcm_BlindSpotAccept(&blind, &f); Bcm_BlindSpotStep(&blind, 300);
    assert(blind.level == 255 && !blind.phase);
}

static void test_invalid_and_timeout(void)
{
    BcmBlindSpot blind = {0};
    BcmCanFrame f = frame(0, 3, 50);
    Bcm_BlindSpotAccept(&blind, &f); Bcm_BlindSpotStep(&blind, 0);
    assert(blind.level == 3 && blind.phase);
    f.receivedAt = 200; f.bytes[2] = 1; /* Contradiction: level 1 at 50 cm. */
    uint32_t rejected = bcmDiagnostics.rejectedSonarFrames;
    Bcm_BlindSpotAccept(&blind, &f);
    assert(bcmDiagnostics.rejectedSonarFrames == rejected + 1);
    assert(blind.receivedAt == 0);
    Bcm_BlindSpotStep(&blind, BCM_CAN_RX_TIMEOUT_MS);
    assert(!blind.valid && !blind.phase && !(gpioB.outputs & GPIO_PIN_5));
    f = frame(600, 255, 255);
    Bcm_BlindSpotAccept(&blind, &f); Bcm_BlindSpotStep(&blind, 600);
    assert(blind.level == 255 && !blind.phase);
    f = frame(700, 2, 20);
    Bcm_BlindSpotAccept(&blind, &f); Bcm_BlindSpotStep(&blind, 700);
    assert(blind.level == 2 && blind.phase);
}

int main(void)
{
    test_front_cadence();
    test_nearest_sensor_and_reset();
    test_invalid_and_timeout();
    puts("PASS front/left/right warning cadence, arbitration, stale/invalid "
         "data and brake-output independence");
    return 0;
}
"""


def main():
    source = SOURCE.read_text(encoding="utf-8")
    functions = "\n".join(function(source, name) for name in (
        "Bcm_WriteOutput", "Bcm_SonarLevelForDistance", "Bcm_SonarDecode",
        "Bcm_BlindSpotAccept", "Bcm_BlindSpotStep",
    ))
    program = (STUBS + section(source, "PTD") + section(source, "PD")
               + "\nstatic BcmDiagnostics bcmDiagnostics;\n" + functions + HARNESS)
    path = Path(tempfile.gettempdir()) / ("bcm-front-" + uuid.uuid4().hex)
    path.mkdir()
    test = path / "regression.c"
    executable = path / ("regression.exe" if os.name == "nt" else "regression")
    try:
        test.write_text(program, encoding="utf-8")
        subprocess.run([os.environ.get("CC", "gcc"), "-std=c11", "-Wall",
                        "-Wextra", "-Werror", "-O2", str(test), "-o",
                        str(executable)], check=True)
        subprocess.run([str(executable)], check=True)
    finally:
        test.unlink(missing_ok=True)
        executable.unlink(missing_ok=True)
        path.rmdir()


if __name__ == "__main__":
    main()
