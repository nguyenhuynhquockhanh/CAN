"""Run ACC/AEB regressions against the controller functions in ADAS main.c.

Requires Python 3 and a host C compiler (CC, or gcc by default).
Run from any directory: python tests/test_acc_aeb.py
"""
from pathlib import Path
import os
import subprocess
import tempfile
import uuid

REPO = Path(__file__).resolve().parents[1]
SOURCE = REPO / "ADAS_ECU/Core/Src/main.c"


def user_section(source, name):
    return source.split("/* USER CODE BEGIN " + name + " */", 1)[1].split(
        "/* USER CODE END " + name + " */", 1
    )[0]


HARNESS = r"""
static AdasInputs input;
static AdasController state;
static AdasOutput result;
static SonarFilter sonar;
static uint32_t now;

static void control(uint32_t elapsed)
{
    now += elapsed;
    input.modeAtMs = input.speedAtMs = input.driverAtMs = now;
    Adas_Step(&state, &input, now, &result);
}

static void sample(uint16_t raw, uint16_t filtered, uint32_t elapsed)
{
    now += elapsed;
    AdasRange *front = &input.range[ADAS_FRONT];
    ++front->sequence;
    front->atMs = now;
    front->rawCm = raw;
    front->cm = filtered;
    front->valid = 1;
    control(0);
}

static void echo(uint16_t cm, uint32_t elapsed)
{
    now += elapsed;
    Sonar_Process(&sonar, 1, (uint16_t)(cm * ADAS_SONAR_US_PER_CM),
                  now, &input.range[ADAS_FRONT]);
    control(0);
}

static void setup(uint8_t mode, uint8_t speed)
{
    memset(&input, 0, sizeof(input));
    memset(&sonar, 0, sizeof(sonar));
    now = 1000;
    Adas_Init(&state, now);
    input.mode = mode;
    input.modeSeen = input.speedSeen = input.driverSeen = input.driverValid = 1;
    input.speedKmh = speed;
    input.pedalAdc = 1600;
    input.pedalPct = 40;
    input.appliedDutyPct = input.driverDutyPct = 65;
    sample(100, 100, 0);
}

static void test_acc_bands_and_single_echo_noise(void)
{
    const uint16_t crawl[] = {50, 30, 20};
    setup(5, 50);
    assert(result.acc == ACC_CRUISE && result.targetKmh == 50);
    for (unsigned i = 0; i < sizeof(crawl) / sizeof(crawl[0]); ++i) {
        sample(crawl[i], crawl[i], 130);
        assert(result.acc == ACC_FOLLOW && result.targetKmh == 30);
        assert(result.aeb == AEB_MONITOR && !result.brake);
        assert(!(result.flags & (ADAS_FLAG_WARNING | ADAS_FLAG_INHIBIT)));
    }
    /* A normal stop is based on the filtered distance exported in 030. */
    sample(15, 30, 130);
    assert(result.acc == ACC_FOLLOW && result.targetKmh == 30 && !result.brake);
    sample(5, 30, 130);
    assert(result.aeb == AEB_MONITOR && result.acc == ACC_FOLLOW && !result.brake);
    for (unsigned i = 0; i < 20; ++i) control(10);
    assert(result.aeb == AEB_MONITOR && !result.brake);
    sample(30, 30, 0);
    assert(result.acc == ACC_FOLLOW && !result.brake);
}

static void test_median_filter_and_emergency_confirmation(void)
{
    setup(5, 50);
    echo(30, 130); echo(30, 130); echo(30, 130);
    echo(5, 130);
    assert(input.range[ADAS_FRONT].cm == 30);
    assert(result.acc == ACC_FOLLOW && result.aeb == AEB_MONITOR && !result.brake);
    echo(30, 130);
    echo(30, 130);
    echo(30, 130);
    echo(10, 130);
    assert(input.range[ADAS_FRONT].cm == 30 && !result.brake);
    /* Re-running the task cannot count the same echo twice. */
    control(10); control(10);
    assert(result.aeb == AEB_MONITOR && !result.brake);
    echo(10, 110);
    assert(input.range[ADAS_FRONT].cm == 10);
    assert(result.aeb == AEB_BRAKING && result.acc == ACC_SUSPENDED);
    assert(result.brake && (result.flags & ADAS_FLAG_INHIBIT) && !result.targetKmh);
}

static void test_confirmation_reset_and_filtered_guard(void)
{
    setup(5, 50);
    sample(8, 30, 130);
    sample(8, 30, 130);
    assert(result.aeb == AEB_MONITOR && !result.brake);
    sample(30, 30, 130);
    sample(8, 8, 130);
    assert(result.aeb == AEB_WARNING); /* ACC STOP may brake, not AEB. */
    input.range[ADAS_FRONT].valid = 0;
    control(10);
    assert(result.acc == ACC_FAULT); /* Existing sensor-loss policy is preserved. */
    input.mode = 4; control(10);
    input.mode = 5;
    sample(8, 8, 130);
    assert(result.aeb != AEB_BRAKING); /* Invalid data reset the near count. */
    sample(8, 8, 130);
    assert(result.aeb == AEB_BRAKING && result.brake);

    setup(5, 50);
    sample(8, 8, 130);
    /* Same valid flag but expired measurement must not carry confirmation. */
    control(ADAS_FRONT_TIMEOUT_MS);
    input.mode = 4; control(0);
    input.mode = 5;
    sample(8, 8, 130);
    assert(result.aeb != AEB_BRAKING);
    sample(8, 8, 130);
    assert(result.aeb == AEB_BRAKING);
}

static void test_stop_go_hold_and_stationary_pedal(void)
{
    setup(5, 0);
    sample(15, 15, 130);
    assert(result.acc == ACC_STOPPED && result.brake);
    sample(8, 8, 130); sample(8, 8, 130);
    assert(result.acc == ACC_STOPPED && result.aeb == AEB_MONITOR);
    sample(30, 30, 100);
    assert(result.acc == ACC_FOLLOW && result.targetKmh == 30 && !result.brake);
    sample(15, 15, 130);
    uint32_t stoppedAt = now;
    while (now - stoppedAt < 2999) {
        uint32_t remaining = 2999 - (now - stoppedAt);
        sample(15, 15, remaining < 130 ? remaining : 130);
    }
    assert(result.acc == ACC_STOPPED);
    sample(30, 30, 1);
    assert(result.acc == ACC_HOLD && result.brake); /* Exact 3 s wins. */
    sample(8, 8, 130); sample(8, 8, 130);
    assert(result.acc == ACC_HOLD && result.aeb == AEB_MONITOR);
    sample(30, 30, 130);
    assert(result.acc == ACC_HOLD && result.brake); /* Held pedal cannot resume. */
    input.pedalAdc = 1650; control(10);
    assert(result.acc == ACC_HOLD);
    input.pedalAdc = 1651; control(10);
    assert(result.acc == ACC_FOLLOW && result.targetKmh == 30 && !result.brake);

    setup(5, 0); sample(15, 15, 130);
    sample(8, 8, 130); sample(8, 8, 130);
    input.speedKmh = 3; control(10);
    assert(result.aeb == AEB_BRAKING && result.brake); /* Rolling is still unsafe. */
}

static void test_real_brake_latch_and_recovery(void)
{
    setup(5, 50);
    sample(10, 10, 130); sample(10, 10, 130);
    assert(result.aeb == AEB_BRAKING && result.brake);
    input.range[ADAS_FRONT].valid = 0; control(1000);
    assert(result.aeb == AEB_BRAKING && result.brake);
    input.mode = 4; control(10);
    assert(result.aeb == AEB_BRAKING && result.brake);
    input.speedKmh = 0;
    input.pedalAdc = input.pedalPct = 0;
    sample(20, 20, 100); sample(20, 20, 100); sample(20, 20, 100);
    assert(result.aeb == AEB_RECOVERY && result.brake);
    sample(20, 20, 250);
    sample(20, 20, 249);
    assert(result.aeb == AEB_RECOVERY && result.brake);
    /* Refresh the range before the recovery deadline. */
    sample(20, 20, 1);
    assert(result.aeb == AEB_MONITOR && !result.brake && result.acc == ACC_OFF);

    setup(5, 50);
    sample(10, 10, 130); sample(10, 10, 130);
    input.mode = 4; input.speedKmh = 0; input.pedalAdc = input.pedalPct = 0;
    sample(20, 20, 100); sample(20, 20, 100); sample(20, 20, 100);
    assert(result.aeb == AEB_RECOVERY && result.brake);
    input.range[ADAS_FRONT].valid = 0; control(10);
    assert(result.aeb == AEB_BRAKING && result.brake);
    sample(20, 20, 100); sample(20, 20, 100); sample(20, 20, 100);
    assert(result.aeb == AEB_RECOVERY && result.brake);
    input.driverValid = 0; control(10);
    assert(result.aeb == AEB_BRAKING && result.brake);
    uint8_t command[2];
    Adas_EncodeTarget(&result, command);
    assert(command[0] == 0 && command[1] == 0);

    setup(5, 50);
    sample(10, 10, 130); sample(10, 10, 130);
    input.mode = 4; input.speedKmh = 0; input.pedalAdc = input.pedalPct = 0;
    sample(20, 20, 100); sample(20, 20, 100); sample(20, 20, 100);
    assert(result.aeb == AEB_RECOVERY && result.brake);
    control(499); /* Echo expires even though its valid flag remains set. */
    assert(result.aeb == AEB_BRAKING && result.brake);
}

static void test_cc_capture_is_unchanged(void)
{
    setup(6, 185);
    assert(result.cc == CC_ACTIVE && result.targetKmh == 185);
    sample(30, 30, 130);
    input.driverDutyPct = input.pedalPct = 0; control(10);
    assert(result.cc == CC_ACTIVE && result.targetKmh == 185 && !result.brake);
    input.driverDutyPct = 70; control(10);
    assert(result.cc == CC_ACTIVE);
    input.driverDutyPct = 71; control(10);
    assert(result.cc == CC_SUSPENDED && result.reason == ADAS_DRIVER_ACCEL);
    setup(6, 29);
    assert(result.cc == CC_STANDBY && result.reason == ADAS_SET_SPEED_RANGE);
    setup(6, 30);
    assert(result.cc == CC_ACTIVE && result.targetKmh == 30);
}

int main(void)
{
    test_acc_bands_and_single_echo_noise();
    test_median_filter_and_emergency_confirmation();
    test_confirmation_reset_and_filtered_guard();
    test_stop_go_hold_and_stationary_pedal();
    test_real_brake_latch_and_recovery();
    test_cc_capture_is_unchanged();
    puts("PASS ACC/AEB: 50/30/20 bands, noisy echoes, fresh-sample confirmation, "
         "STOP/HOLD, rolling emergency, brake latch and CC capture");
    return 0;
}
"""


def main():
    source = SOURCE.read_text(encoding="utf-8")
    types = user_section(source, "PTD").split(
        "typedef struct {\n    uint32_t rxAccepted", 1
    )[0]
    config = user_section(source, "PD").split("#define ADAS_CAN_BITRATE", 1)[0]
    functions = user_section(source, "0").split("static uint32_t NowMs(void)", 1)[0]
    program = (
        "#include <assert.h>\n#include <stdint.h>\n#include <stdio.h>\n"
        "#include <string.h>\n#include <limits.h>\n"
        + types + config + functions + HARNESS
    )
    path = Path(tempfile.gettempdir()) / ("acc-aeb-" + uuid.uuid4().hex)
    path.mkdir()
    test = path / "regression.c"
    executable = path / ("regression.exe" if os.name == "nt" else "regression")
    try:
        test.write_text(program, encoding="utf-8")
        subprocess.run(
            [os.environ.get("CC", "gcc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
             "-Wno-unused-function", "-O2", str(test), "-o", str(executable)],
            check=True,
        )
        subprocess.run([str(executable)], check=True)
    finally:
        test.unlink(missing_ok=True)
        executable.unlink(missing_ok=True)
        path.rmdir()


if __name__ == "__main__":
    main()
