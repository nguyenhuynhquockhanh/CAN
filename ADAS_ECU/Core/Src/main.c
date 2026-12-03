/* USER CODE BEGIN Header */
/* ADAS application for the STM32F103 tabletop model.
 * CubeMX owns the peripheral, IRQ, and CMSIS-RTOS initialization. */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <string.h>
#include <limits.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
enum { ADAS_LEFT = 0, ADAS_FRONT = 1, ADAS_RIGHT = 2, ADAS_SENSOR_COUNT = 3 };
typedef enum { CC_OFF, CC_STANDBY, CC_ACTIVE, CC_OVERRIDE, CC_SUSPENDED, CC_FAULT } AdasCcState;
typedef enum { ACC_OFF, ACC_STANDBY, ACC_CRUISE, ACC_FOLLOW, ACC_OVERRIDE,
               ACC_STOPPING, ACC_STOPPED, ACC_HOLD, ACC_SUSPENDED, ACC_FAULT } AdasAccState;
typedef enum { AEB_OFF, AEB_MONITOR, AEB_WARNING, AEB_BRAKING, AEB_RECOVERY, AEB_FAULT } AdasAebState;
typedef enum { ADAS_OK, ADAS_WAIT_OFF, ADAS_BAD_MODE, ADAS_STALE_MODE,
               ADAS_STALE_SPEED, ADAS_STALE_DRIVER, ADAS_BAD_FRONT,
               ADAS_DRIVER_BRAKE, ADAS_AEB_INTERVENTION, ADAS_OVERRIDE_TIMEOUT,
               ADAS_SET_SPEED_RANGE, ADAS_TRANSPORT_FAULT, ADAS_TASK_FAULT } AdasReason;

enum { ADAS_FLAG_AUTHORITY = 1U, ADAS_FLAG_INHIBIT = 2U, ADAS_FLAG_WARNING = 4U,
       ADAS_FLAG_HOLD = 8U, ADAS_FLAG_OVERRIDE = 16U, ADAS_FLAG_FAULT = 32U };

typedef struct {
    uint32_t atMs, sequence;
    uint16_t rawCm, cm;
    uint8_t valid;
} AdasRange;

typedef struct {
    uint32_t modeAtMs, speedAtMs, driverAtMs;
    uint32_t offEpoch, brakePressSeq;
    uint8_t modeSeen, speedSeen, driverSeen, driverValid;
    uint8_t mode, rpmByte, speedKmh, pedalPct, pedalBrake;
    uint8_t transportFault, taskFault;
    AdasRange range[ADAS_SENSOR_COUNT];
} AdasInputs;

typedef struct {
    uint8_t cc, acc, aeb, flags, setKmh, targetKmh, brake, reason;
} AdasOutput;

typedef struct {
    AdasCcState cc;
    AdasAccState acc;
    AdasAebState aeb;
    AdasReason blockedReason;
    uint32_t lastStepMs, lastOffEpoch, lastBrakeSeq, frontSeq;
    uint32_t previousFrontAtMs, overrideAtMs, stopAtMs, clearAtMs;
    uint32_t aebAtMs, recoveryAtMs;
    int32_t rampMilliKmh;
    uint16_t previousFrontCm, ttcMs;
    uint8_t ccBlocked, accBlocked, haveOff, pedalBaseline, setKmh;
    uint8_t havePreviousFront, closeCount, clearCount, clearTiming, stoppedTiming;
    uint8_t holdPedalArmed, accBrakeLatched;
} AdasController;

typedef enum { SONAR_IDLE, SONAR_WAIT_RISE, SONAR_WAIT_FALL, SONAR_DONE, SONAR_TIMEOUT } SonarPhase;
typedef struct {
    volatile SonarPhase phase;
    volatile uint16_t riseUs, widthUs;
    volatile uint8_t sensor;
} SonarCapture;
typedef struct {
    uint16_t history[3];
    uint8_t count, next;
    uint32_t sequence;
} SonarFilter;

typedef struct {
    uint32_t rxAccepted, rxRejected, rxDropped, canErrors, txSubmitted, txBusy;
    uint32_t sonarTimeouts[3], sonarStuckHigh[3], sonarRejected[3], controlCycles;
    uint32_t lastControlMs, lastSonarMs, lastTxMs;
    uint32_t freeHeap, minimumHeap;
    uint16_t stackFreeWords[5];
    uint8_t rxOverflowLatched, taskFaultLatched, ready, startupError;
    AdasOutput output;
} AdasDiagnostics;

enum { TASK_RX, TASK_CONTROL, TASK_SONAR, TASK_TX, TASK_MONITOR, TASK_COUNT };
typedef struct {
    uint32_t atMs;
    uint16_t id;
    uint8_t dlc, data[8];
} RxFrame;
typedef struct {
    GPIO_TypeDef *trigPort, *echoPort;
    uint16_t trigPin, echoPin;
} SensorPins;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Bench model calibration. These are NOT production vehicle calibrations. */
#define ADAS_CAN_BRAKE          0x010U
#define ADAS_CAN_ECM_BRAKE      0x011U
#define ADAS_CAN_TARGET         0x020U
#define ADAS_CAN_SPEED          0x021U  /* Same measured motion as the cluster. */
#define ADAS_CAN_DRIVER         0x022U
#define ADAS_CAN_SONAR          0x030U
#define ADAS_CAN_MODE           0x050U
#define ADAS_CAN_STATUS         0x051U
#define ADAS_PROTOCOL_VERSION   1U

#define ADAS_MODE_ACC           0x01U
#define ADAS_MODE_CC            0x02U
#define ADAS_MODE_AEB           0x04U
#define ADAS_SPEED_MAX_KMH      240U
#define ADAS_RPM_AT_MAX_SPEED   270U /* Match ECM_MODEL_RPM_AT_MAX_SPEED. */
#define ADAS_RPM_BYTE_STEP      10U
#define ADAS_CC_MIN_KMH         30U
#define ADAS_CC_MAX_KMH         120U
#define ADAS_ACC_MIN_SET_KMH    10U
#define ADAS_ACC_MAX_KMH        50U

#define ADAS_CONTROL_MS         10U
#define ADAS_TX_COMMAND_MS      50U
#define ADAS_TX_SONAR_MS        100U
#define ADAS_TX_STATUS_MS       100U
#define ADAS_MODE_TIMEOUT_MS    500U
#define ADAS_SPEED_TIMEOUT_MS   300U
#define ADAS_DRIVER_TIMEOUT_MS  200U
#define ADAS_FRONT_TIMEOUT_MS   350U
#define ADAS_SIDE_TIMEOUT_MS    450U
#define ADAS_CONTROL_WATCH_MS   100U
#define ADAS_SENSOR_WATCH_MS    500U

#define ADAS_SONAR_SLOT_MS       65U
#define ADAS_SONAR_TRIGGER_US    12U
#define ADAS_SONAR_TIMEOUT_US    25000U
#define ADAS_SONAR_WAIT_MS       30U
#define ADAS_SONAR_MIN_US        116U
#define ADAS_SONAR_MAX_US        23200U
#define ADAS_SONAR_US_PER_CM     58U
#define ADAS_LEVEL_NEAR_CM       50U
#define ADAS_LEVEL_VERY_NEAR_CM  20U
#define ADAS_WIRE_INVALID        0xFFU

/* Geometry scale 1:100: simulated km/h -> physical tabletop cm/s.
 * Calibrate this together with ECM_MODEL_RPM_AT_MAX_SPEED before moving a model. */
#define ADAS_MODEL_DISTANCE_SCALE 100U
#define ADAS_ACC_HEADWAY_MS       1500U
#define ADAS_ACC_STOP_CM          30U
#define ADAS_ACC_RESTART_CM       40U
#define ADAS_ACC_CLEAR_MS         300U
#define ADAS_ACC_AUTO_RESUME_MS   3000U
#define ADAS_ACCEL_KMH_PER_S      5U
#define ADAS_DECEL_KMH_PER_S      20U
#define ADAS_OVERRIDE_ENTER_PCT   10U
#define ADAS_OVERRIDE_EXIT_PCT    3U
#define ADAS_OVERRIDE_MAX_MS      20000U
#define ADAS_STOP_SPEED_KMH       2U

#define ADAS_AEB_IMMEDIATE_CM     8U
#define ADAS_AEB_BRAKE_CM         20U
#define ADAS_AEB_RELEASE_CM       35U
#define ADAS_AEB_TTC_LIMIT_CM     80U
#define ADAS_AEB_TTC_BRAKE_MS     700U
#define ADAS_AEB_TTC_WARN_MS      1500U
#define ADAS_AEB_MIN_HOLD_MS      300U
#define ADAS_AEB_RECOVERY_MS      500U
#define ADAS_AEB_CLEAR_SAMPLES    3U

#define ADAS_CAN_BITRATE       125000U
#define ADAS_TIMER_TICK_HZ     1000000U
#define ADAS_IRQ_PRIORITY     5U
#define RX_QUEUE_LENGTH       16U

#define ADAS_L_TRIG_PIN GPIO_PIN_0
#define ADAS_L_ECHO_PIN GPIO_PIN_1
#define ADAS_F_TRIG_PIN GPIO_PIN_10
#define ADAS_F_ECHO_PIN GPIO_PIN_11
#define ADAS_R_TRIG_PIN GPIO_PIN_2
#define ADAS_R_ECHO_PIN GPIO_PIN_3

#if (configUSE_16_BIT_TICKS != 0) || (configUSE_TASK_NOTIFICATIONS != 1)
#error ADAS requires 32-bit ticks and task notifications
#endif
#if (INCLUDE_vTaskSuspend != 1)
#error ADAS requires INCLUDE_vTaskSuspend for indefinite CAN queue waits
#endif
#if (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY > ADAS_IRQ_PRIORITY)
#error ADAS IRQ priority must permit FreeRTOS FromISR calls
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define TICKS(ms) pdMS_TO_TICKS(ms)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

osThreadId canRxTaskHandle;
osThreadId adasTaskHandle;
osThreadId sonarTaskHandle;
osThreadId canTxTaskHandle;
osThreadId monitorTaskHandle;
osMutexId canTxMutexHandle;
/* USER CODE BEGIN PV */
static const SensorPins sensorPins[3] = {
    {GPIOA, GPIOA, ADAS_L_TRIG_PIN, ADAS_L_ECHO_PIN},
    {GPIOB, GPIOB, ADAS_F_TRIG_PIN, ADAS_F_ECHO_PIN},
    {GPIOA, GPIOA, ADAS_R_TRIG_PIN, ADAS_R_ECHO_PIN}
};
static const uint8_t scanOrder[4] = {ADAS_FRONT, ADAS_LEFT, ADAS_FRONT, ADAS_RIGHT};
static TaskHandle_t tasks[TASK_COUNT];
static QueueHandle_t rxQueue;
static AdasInputs inputs;
static AdasOutput output;
static AdasController controller;
static SonarFilter filters[3];
static SonarCapture capture;
static volatile uint32_t captureAtMs;
static volatile uint16_t captureStartUs;
volatile AdasDiagnostics adasDiagnostics;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM2_Init(void);
void StartCanRxTask(void const * argument);
void StartAdasTask(void const * argument);
void StartSonarTask(void const * argument);
void StartCanTxTask(void const * argument);
void StartMonitorTask(void const * argument);

/* USER CODE BEGIN PFP */
static void Adas_Fail(uint8_t code);
static void Adas_PreparePeripherals(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* CC, ACC and AEB state machines and CAN message encoding. */
static int Fresh(uint8_t seen, uint32_t now, uint32_t at, uint32_t limit)
{
    return seen != 0U && (uint32_t)(now - at) < limit;
}

static uint8_t LimitSpeed(uint32_t speed, uint32_t low, uint32_t high)
{
    return (uint8_t)(speed < low ? low : (speed > high ? high : speed));
}

static void Adas_Init(AdasController *s, uint32_t nowMs)
{
    memset(s, 0, sizeof(*s));
    s->lastStepMs = nowMs;
    s->ttcMs = UINT16_MAX;
}

/* Bounds are expressed in half-RPM units to include rounding at both ends
 * of a wire RPM bucket. Clamp at the same speed limit as ECM. */
static uint8_t RpmBoundaryKmh(uint32_t twiceRpm)
{
    uint32_t kmh = (twiceRpm * ADAS_SPEED_MAX_KMH + ADAS_RPM_AT_MAX_SPEED)
                 / (2U * ADAS_RPM_AT_MAX_SPEED);
    return LimitSpeed(kmh, 0U, ADAS_SPEED_MAX_KMH);
}

static int Adas_SpeedMatchesRpm(uint8_t rpmByte, uint8_t speedKmh)
{
    uint32_t twiceCenterRpm = 2U * rpmByte * ADAS_RPM_BYTE_STEP;
    uint32_t lowerRpm = rpmByte == 0U ? 0U : twiceCenterRpm - ADAS_RPM_BYTE_STEP;
    uint8_t minKmh = RpmBoundaryKmh(lowerRpm);
    uint8_t maxKmh = rpmByte == UINT8_MAX ? ADAS_SPEED_MAX_KMH
                                         : RpmBoundaryKmh(twiceCenterRpm + ADAS_RPM_BYTE_STEP);
    return speedKmh >= minKmh && speedKmh <= maxKmh;
}

static int Adas_AcceptCan(AdasInputs *in, uint16_t id, uint8_t dlc,
                   const uint8_t data[8], uint32_t receivedAtMs)
{
    switch (id) {
    case ADAS_CAN_MODE:
        if (dlc != 1U || (data[0] & 0xF8U) != 0U || (data[0] & 3U) == 3U) return 0;
        if ((data[0] & 3U) == 0U && (in->modeSeen == 0U || (in->mode & 3U) != 0U))
            ++in->offEpoch;
        in->mode = data[0];
        in->modeSeen = 1U;
        in->modeAtMs = receivedAtMs;
        return 1;
    case ADAS_CAN_SPEED:
        if (dlc != 2U || !Adas_SpeedMatchesRpm(data[0], data[1])) return 0;
        in->rpmByte = data[0];
        in->speedKmh = data[1];
        in->speedSeen = 1U;
        in->speedAtMs = receivedAtMs;
        return 1;
    case ADAS_CAN_DRIVER:
        if (dlc != 2U || (data[0] > 100U && data[0] != ADAS_WIRE_INVALID) || data[1] > 1U) return 0;
        if (data[1] != 0U && (in->driverSeen == 0U || in->pedalBrake == 0U)) ++in->brakePressSeq;
        in->pedalPct = data[0];
        in->pedalBrake = data[1];
        in->driverValid = data[0] <= 100U;
        in->driverSeen = 1U;
        in->driverAtMs = receivedAtMs;
        return 1;
    default:
        return 0;
    }
}

static uint8_t Adas_Level(uint16_t cm)
{
    return cm <= ADAS_LEVEL_VERY_NEAR_CM ? 3U : (cm <= ADAS_LEVEL_NEAR_CM ? 2U : 1U);
}

static void Adas_EncodeSonar(const AdasInputs *in, uint32_t nowMs, uint8_t data[6])
{
    unsigned i;
    for (i = 0U; i < ADAS_SENSOR_COUNT; ++i) {
        const AdasRange *r = &in->range[i];
        uint32_t timeout = i == ADAS_FRONT ? ADAS_FRONT_TIMEOUT_MS : ADAS_SIDE_TIMEOUT_MS;
        if (Fresh(r->valid, nowMs, r->atMs, timeout)) {
            uint8_t cm = r->cm > 254U ? 254U : (uint8_t)r->cm;
            data[2U * i] = Adas_Level(cm);
            data[2U * i + 1U] = cm;
        } else {
            data[2U * i] = ADAS_WIRE_INVALID;
            data[2U * i + 1U] = ADAS_WIRE_INVALID;
        }
    }
}

static void Adas_EncodeTarget(const AdasOutput *out, uint8_t data[2])
{
    const uint32_t divisor = ADAS_SPEED_MAX_KMH * ADAS_RPM_BYTE_STEP;
    uint32_t rpmByte = ((uint32_t)out->targetKmh * ADAS_RPM_AT_MAX_SPEED + divisor / 2U) / divisor;
    data[0] = (uint8_t)(rpmByte > UINT8_MAX ? UINT8_MAX : rpmByte);
    data[1] = out->targetKmh;
}

static void Adas_EncodeStatus(const AdasOutput *out, uint8_t data[8])
{
    data[0] = ADAS_PROTOCOL_VERSION;
    data[1] = out->cc; data[2] = out->acc; data[3] = out->aeb;
    data[4] = out->flags; data[5] = out->setKmh;
    data[6] = out->targetKmh; data[7] = out->reason;
}

static AdasReason InputFault(const AdasInputs *in, uint32_t now)
{
    if (in->taskFault != 0U) return ADAS_TASK_FAULT;
    if (in->transportFault != 0U) return ADAS_TRANSPORT_FAULT;
    if (!Fresh(in->modeSeen, now, in->modeAtMs, ADAS_MODE_TIMEOUT_MS)) return ADAS_STALE_MODE;
    if ((in->mode & 3U) == 3U) return ADAS_BAD_MODE;
    if (!Fresh(in->speedSeen, now, in->speedAtMs, ADAS_SPEED_TIMEOUT_MS)) return ADAS_STALE_SPEED;
    if (!Fresh(in->driverSeen, now, in->driverAtMs, ADAS_DRIVER_TIMEOUT_MS) || !in->driverValid)
        return ADAS_STALE_DRIVER;
    return ADAS_OK;
}

static void UpdateFront(AdasController *s, const AdasInputs *in, int valid)
{
    const AdasRange *f = &in->range[ADAS_FRONT];
    if (!valid) {
        s->havePreviousFront = 0U;
        s->closeCount = 0U; s->clearCount = 0U; s->ttcMs = UINT16_MAX;
        return;
    }
    if (s->frontSeq == f->sequence) return;
    s->frontSeq = f->sequence;
    s->ttcMs = UINT16_MAX;
    if (s->havePreviousFront) {
        uint32_t dt = f->atMs - s->previousFrontAtMs;
        if (dt >= 60U && dt <= ADAS_FRONT_TIMEOUT_MS && s->previousFrontCm > f->rawCm) {
            uint32_t closing = ((uint32_t)s->previousFrontCm - f->rawCm) * 1000U / dt;
            if (closing >= 20U) {
                uint32_t ttc = (uint32_t)f->rawCm * 1000U / closing;
                s->ttcMs = ttc >= UINT16_MAX ? UINT16_MAX : (uint16_t)ttc;
            }
        }
    }
    s->previousFrontCm = f->rawCm;
    s->previousFrontAtMs = f->atMs;
    s->havePreviousFront = 1U;
    if (f->rawCm <= ADAS_AEB_BRAKE_CM ||
        (f->rawCm <= ADAS_AEB_TTC_LIMIT_CM && s->ttcMs <= ADAS_AEB_TTC_BRAKE_MS)) {
        if (s->closeCount < 3U) ++s->closeCount;
    } else s->closeCount = 0U;
    if (f->rawCm >= ADAS_AEB_RELEASE_CM && f->cm >= ADAS_AEB_RELEASE_CM) {
        if (s->clearCount < ADAS_AEB_CLEAR_SAMPLES) ++s->clearCount;
    } else s->clearCount = 0U;
}

static void StepAeb(AdasController *s, const AdasInputs *in, uint32_t now,
                    AdasReason fault, int frontValid)
{
    const AdasRange *f = &in->range[ADAS_FRONT];
    int enabled = !in->modeSeen || (in->mode & ADAS_MODE_AEB) != 0U;
    int moving = in->speedKmh > ADAS_STOP_SPEED_KMH ||
                 (in->driverValid && in->pedalPct > 2U);
    int danger = frontValid && moving &&
                 (f->rawCm <= ADAS_AEB_IMMEDIATE_CM || s->closeCount >= 2U);

    if (s->aeb == AEB_BRAKING) {
        /* Neither an echo timeout, a mode toggle nor our own 0x011 feedback
         * may release a latched intervention. Driver brake is ONLY 0x022. */
        if (fault == ADAS_OK && frontValid && s->clearCount >= ADAS_AEB_CLEAR_SAMPLES &&
            now - s->aebAtMs >= ADAS_AEB_MIN_HOLD_MS && in->speedKmh <= ADAS_STOP_SPEED_KMH &&
            (in->pedalPct <= 2U || in->pedalBrake != 0U)) {
            s->aeb = AEB_RECOVERY;
            s->recoveryAtMs = now;
        }
        return;
    }
    if (!enabled) { s->aeb = AEB_OFF; return; }
    if (fault != ADAS_OK || !frontValid) { s->aeb = AEB_FAULT; return; }
    if (danger) {
        s->aeb = AEB_BRAKING; s->aebAtMs = now; s->clearCount = 0U;
        s->ccBlocked = 1U; s->accBlocked = 1U;
        s->blockedReason = ADAS_AEB_INTERVENTION;
        return;
    }
    if (s->aeb == AEB_RECOVERY && now - s->recoveryAtMs < ADAS_AEB_RECOVERY_MS) return;
    s->aeb = moving && (f->rawCm <= ADAS_LEVEL_NEAR_CM || s->ttcMs <= ADAS_AEB_TTC_WARN_MS)
             ? AEB_WARNING : AEB_MONITOR;
}

static int PedalOverride(const AdasController *s, const AdasInputs *in)
{
    return (uint32_t)in->pedalPct >= (uint32_t)s->pedalBaseline + ADAS_OVERRIDE_ENTER_PCT;
}

static int PedalReleased(const AdasController *s, const AdasInputs *in)
{
    return (uint32_t)in->pedalPct <= (uint32_t)s->pedalBaseline + ADAS_OVERRIDE_EXIT_PCT;
}

static uint8_t Ramp(AdasController *s, uint8_t target, uint32_t dt)
{
    int32_t wanted = (int32_t)target * 1000;
    int32_t rate = (int32_t)(target * 1000U >= (uint32_t)s->rampMilliKmh
                            ? ADAS_ACCEL_KMH_PER_S : ADAS_DECEL_KMH_PER_S);
    int32_t step = rate * (int32_t)dt;
    if (wanted > s->rampMilliKmh) {
        s->rampMilliKmh += step;
        if (s->rampMilliKmh > wanted) s->rampMilliKmh = wanted;
    } else {
        s->rampMilliKmh -= step;
        if (s->rampMilliKmh < wanted) s->rampMilliKmh = wanted;
    }
    return (uint8_t)(s->rampMilliKmh / 1000);
}

static void StepCc(AdasController *s, const AdasInputs *in, uint32_t now,
                   uint32_t dt, AdasOutput *out)
{
    if (s->cc == CC_OFF || s->cc == CC_STANDBY) {
        s->cc = CC_STANDBY;
        if (in->speedKmh < ADAS_CC_MIN_KMH || in->speedKmh > ADAS_CC_MAX_KMH) {
            out->reason = ADAS_SET_SPEED_RANGE;
            return;
        }
        s->setKmh = in->speedKmh; s->pedalBaseline = in->pedalPct;
        s->rampMilliKmh = (int32_t)in->speedKmh * 1000;
        s->cc = CC_ACTIVE;
    }
    if (s->cc == CC_ACTIVE && PedalOverride(s, in)) {
        s->cc = CC_OVERRIDE; s->overrideAtMs = now;
    }
    if (s->cc == CC_OVERRIDE) {
        if (PedalReleased(s, in)) {
            s->cc = CC_ACTIVE;
            s->rampMilliKmh = (int32_t)in->speedKmh * 1000;
        } else if (now - s->overrideAtMs >= ADAS_OVERRIDE_MAX_MS) {
            s->cc = CC_SUSPENDED; s->ccBlocked = 1U;
            s->blockedReason = ADAS_OVERRIDE_TIMEOUT;
            out->reason = ADAS_OVERRIDE_TIMEOUT;
            return;
        } else { out->flags |= ADAS_FLAG_OVERRIDE; return; }
    }
    if (s->cc == CC_ACTIVE) {
        out->flags |= ADAS_FLAG_AUTHORITY;
        out->targetKmh = Ramp(s, s->setKmh, dt);
    }
}

static void StepAcc(AdasController *s, const AdasInputs *in, uint32_t now,
                    uint32_t dt, AdasOutput *out)
{
    const AdasRange *f = &in->range[ADAS_FRONT];
    uint16_t distance = f->rawCm < f->cm ? f->rawCm : f->cm;
    uint32_t cap;
    int clear = distance >= ADAS_ACC_RESTART_CM;
    if (!clear) s->clearTiming = 0U;
    else if (!s->clearTiming) { s->clearTiming = 1U; s->clearAtMs = now; }
    clear = clear && now - s->clearAtMs >= ADAS_ACC_CLEAR_MS;

    if (s->acc == ACC_OFF || s->acc == ACC_STANDBY) {
        s->acc = ACC_STANDBY;
        if (in->speedKmh < ADAS_ACC_MIN_SET_KMH) {
            out->reason = ADAS_SET_SPEED_RANGE;
            return;
        }
        s->setKmh = LimitSpeed(in->speedKmh, ADAS_ACC_MIN_SET_KMH, ADAS_ACC_MAX_KMH);
        s->pedalBaseline = in->pedalPct;
        s->rampMilliKmh = (int32_t)in->speedKmh * 1000;
        s->stoppedTiming = 0U;
        s->acc = ACC_CRUISE;
    }
    if ((s->acc == ACC_CRUISE || s->acc == ACC_FOLLOW) && PedalOverride(s, in)) {
        s->acc = ACC_OVERRIDE; s->overrideAtMs = now;
    }
    if (s->acc == ACC_OVERRIDE) {
        if (PedalReleased(s, in)) {
            s->acc = ACC_CRUISE;
            s->rampMilliKmh = (int32_t)in->speedKmh * 1000;
        } else if (now - s->overrideAtMs >= ADAS_OVERRIDE_MAX_MS) {
            s->acc = ACC_SUSPENDED; s->accBlocked = 1U;
            s->blockedReason = ADAS_OVERRIDE_TIMEOUT;
            out->reason = ADAS_OVERRIDE_TIMEOUT;
            return;
        } else { out->flags |= ADAS_FLAG_OVERRIDE; return; }
    }
    if (s->acc == ACC_HOLD) {
        if (PedalReleased(s, in)) s->holdPedalArmed = 1U;
        if (s->holdPedalArmed && PedalOverride(s, in) && clear) {
            s->acc = ACC_CRUISE; s->stoppedTiming = 0U;
            s->pedalBaseline = in->pedalPct; s->rampMilliKmh = 0;
        } else {
            out->flags |= ADAS_FLAG_AUTHORITY | ADAS_FLAG_HOLD;
            out->brake = 1U; return;
        }
    }
    if (distance <= ADAS_ACC_STOP_CM || s->acc == ACC_STOPPING || s->acc == ACC_STOPPED) {
        out->flags |= ADAS_FLAG_AUTHORITY;
        if (in->speedKmh <= ADAS_STOP_SPEED_KMH) {
            s->acc = ACC_STOPPED;
            if (!s->stoppedTiming) { s->stopAtMs = now; s->stoppedTiming = 1U; }
            if (now - s->stopAtMs >= ADAS_ACC_AUTO_RESUME_MS) {
                s->acc = ACC_HOLD; s->holdPedalArmed = (uint8_t)PedalReleased(s, in);
                out->flags |= ADAS_FLAG_HOLD;
            } else if (clear) { s->acc = ACC_CRUISE; s->stoppedTiming = 0U; }
        } else s->acc = ACC_STOPPING;
        if (s->acc != ACC_CRUISE) {
            out->brake = 1U; s->rampMilliKmh = 0; return;
        }
    }
    /* Distance headway policy for the scaled bench, capped at the captured set speed. */
    cap = distance > ADAS_ACC_STOP_CM
          ? (uint32_t)(distance - ADAS_ACC_STOP_CM) * 36U * ADAS_MODEL_DISTANCE_SCALE / ADAS_ACC_HEADWAY_MS
          : 0U;
    if (cap > s->setKmh) cap = s->setKmh;
    if (cap < s->setKmh) s->acc = ACC_FOLLOW;
    else {
        uint32_t gapAtSet = ADAS_ACC_STOP_CM +
            ((uint32_t)s->setKmh * ADAS_ACC_HEADWAY_MS + 36U * ADAS_MODEL_DISTANCE_SCALE - 1U) /
            (36U * ADAS_MODEL_DISTANCE_SCALE);
        if (s->acc != ACC_FOLLOW || distance >= gapAtSet + 5U) s->acc = ACC_CRUISE;
    }
    out->flags |= ADAS_FLAG_AUTHORITY;
    out->targetKmh = Ramp(s, (uint8_t)cap, dt);
    /* A smaller gap is a hard upper bound; comfort ramp must not defeat it. */
    if (out->targetKmh > cap) {
        out->targetKmh = (uint8_t)cap;
        s->rampMilliKmh = (int32_t)cap * 1000;
    }
}

static void Adas_Step(AdasController *s, const AdasInputs *in, uint32_t nowMs, AdasOutput *out)
{
    AdasReason fault = InputFault(in, nowMs);
    const AdasRange *f = &in->range[ADAS_FRONT];
    int frontValid = Fresh(f->valid, nowMs, f->atMs, ADAS_FRONT_TIMEOUT_MS);
    uint8_t selected = in->mode & 3U;
    int brakeEvent = in->pedalBrake || in->brakePressSeq != s->lastBrakeSeq;
    uint32_t dt = nowMs - s->lastStepMs;
    if (dt > ADAS_CONTROL_WATCH_MS) dt = ADAS_CONTROL_WATCH_MS;
    s->lastStepMs = nowMs;
    s->lastBrakeSeq = in->brakePressSeq;
    memset(out, 0, sizeof(*out));

    if (s->lastOffEpoch != in->offEpoch) {
        s->lastOffEpoch = in->offEpoch; s->haveOff = 1U;
        s->ccBlocked = 0U; s->accBlocked = 0U; s->blockedReason = ADAS_OK;
        s->cc = CC_OFF; s->acc = ACC_OFF;
    }
    UpdateFront(s, in, frontValid);
    StepAeb(s, in, nowMs, fault, frontValid);
    if (s->aeb == AEB_WARNING) out->flags |= ADAS_FLAG_WARNING;
    if (s->aeb == AEB_FAULT) out->flags |= ADAS_FLAG_FAULT;
    if (s->aeb == AEB_BRAKING || s->aeb == AEB_RECOVERY) {
        s->ccBlocked = 1U; s->accBlocked = 1U; s->blockedReason = ADAS_AEB_INTERVENTION;
        s->cc = selected == ADAS_MODE_CC ? CC_SUSPENDED : CC_OFF;
        s->acc = selected == ADAS_MODE_ACC ? ACC_SUSPENDED : ACC_OFF;
        out->reason = ADAS_AEB_INTERVENTION;
        out->flags |= ADAS_FLAG_INHIBIT;
        out->brake = s->aeb == AEB_BRAKING;
        goto done;
    }
    if (brakeEvent) {
        s->ccBlocked = 1U; s->accBlocked = 1U; s->blockedReason = ADAS_DRIVER_BRAKE;
    }
    if (selected == 0U) {
        s->cc = CC_OFF; s->acc = ACC_OFF; s->clearTiming = 0U;
        s->setKmh = 0U;
        s->accBrakeLatched = 0U;
        if (fault != ADAS_OK) {
            /* Driver controls propulsion. AEB intervention takes precedence above. */
            out->flags |= ADAS_FLAG_FAULT; out->reason = (uint8_t)fault;
        } else if (!brakeEvent) {
            /* An OFF state held through pedal release is an explicit re-arm. */
            s->ccBlocked = 0U; s->accBlocked = 0U;
            if (s->aeb == AEB_FAULT && !frontValid) out->reason = ADAS_BAD_FRONT;
        }
        goto done;
    }
    if ((selected == ADAS_MODE_ACC || (in->mode & ADAS_MODE_AEB) != 0U) && !frontValid && fault == ADAS_OK)
        fault = ADAS_BAD_FRONT;
    if (selected == ADAS_MODE_CC) {
        s->acc = ACC_OFF; s->accBrakeLatched = 0U; s->clearTiming = 0U;
    }
    else s->cc = CC_OFF;
    if (fault != ADAS_OK) {
        /* No automatic start when a missing input returns. Show the unmet
         * condition while parked in standby; a new OFF/ON selection re-arms.
         * A fault DURING control still revokes authority and latches below. */
        int waiting = selected == ADAS_MODE_CC ? s->cc <= CC_STANDBY : s->acc <= ACC_STANDBY;
        int missing = fault == ADAS_BAD_FRONT || fault == ADAS_STALE_DRIVER || fault == ADAS_STALE_SPEED;
        if (waiting && missing && !brakeEvent && s->haveOff) {
            if (selected == ADAS_MODE_CC) { s->cc = CC_STANDBY; s->ccBlocked = 1U; }
            else { s->acc = ACC_STANDBY; s->accBlocked = 1U; }
            s->blockedReason = ADAS_WAIT_OFF;
            out->flags |= ADAS_FLAG_FAULT;
            out->reason = (uint8_t)fault;
            goto done;
        }
        s->ccBlocked = 1U; s->accBlocked = 1U; s->blockedReason = fault;
        if (selected == ADAS_MODE_CC) s->cc = CC_FAULT; else s->acc = ACC_FAULT;
        out->flags |= ADAS_FLAG_FAULT | ADAS_FLAG_INHIBIT;
        out->reason = (uint8_t)fault;
        goto done;
    }
    if (!s->haveOff || (selected == ADAS_MODE_CC ? s->ccBlocked : s->accBlocked)) {
        out->reason = s->haveOff ? (uint8_t)s->blockedReason : ADAS_WAIT_OFF;
        if (selected == ADAS_MODE_CC) {
            if (s->cc != CC_FAULT) s->cc = CC_SUSPENDED;
            else out->flags |= ADAS_FLAG_FAULT | ADAS_FLAG_INHIBIT;
        } else {
            if (s->acc != ACC_FAULT) s->acc = ACC_SUSPENDED;
            else out->flags |= ADAS_FLAG_FAULT | ADAS_FLAG_INHIBIT;
        }
        goto done;
    }
    if (selected == ADAS_MODE_CC) StepCc(s, in, nowMs, dt, out);
    else {
        StepAcc(s, in, nowMs, dt, out);
        s->accBrakeLatched = out->brake;
    }
done:
    if (selected == ADAS_MODE_ACC && s->acc == ACC_FAULT && s->accBrakeLatched) out->brake = 1U;
    if (out->brake || (out->flags & ADAS_FLAG_INHIBIT)) out->targetKmh = 0U;
    out->cc = (uint8_t)s->cc; out->acc = (uint8_t)s->acc; out->aeb = (uint8_t)s->aeb;
    out->setKmh = (s->cc == CC_STANDBY || s->acc == ACC_STANDBY) ? 0U : s->setKmh;
}

/* Echo edge capture and thread-side range filtering. */
static void Sonar_Arm(SonarCapture *capture, uint8_t sensor)
{
    capture->sensor = sensor;
    capture->riseUs = 0U;
    capture->widthUs = 0U;
    capture->phase = SONAR_WAIT_RISE;
}

static int Sonar_Edge(SonarCapture *capture, uint8_t sensor, int high, uint16_t timestampUs)
{
    if (sensor != capture->sensor) return 0;
    if (capture->phase == SONAR_WAIT_RISE && high) {
        capture->riseUs = timestampUs;
        capture->phase = SONAR_WAIT_FALL;
    } else if (capture->phase == SONAR_WAIT_FALL && !high) {
        capture->widthUs = (uint16_t)(timestampUs - capture->riseUs);
        capture->phase = SONAR_DONE;
        return 1;
    }
    return 0;
}

static int Sonar_Timeout(SonarCapture *capture)
{
    if (capture->phase != SONAR_WAIT_RISE && capture->phase != SONAR_WAIT_FALL) return 0;
    capture->phase = SONAR_TIMEOUT;
    return 1;
}

static void Sonar_Process(SonarFilter *filter, int complete, uint16_t widthUs,
                    uint32_t nowMs, AdasRange *range)
{
    uint16_t a, b, c, tmp;
    range->atMs = nowMs;
    range->sequence = ++filter->sequence;
    range->valid = 0U;
    range->rawCm = 0U;
    range->cm = 0U;
    if (!complete || widthUs < ADAS_SONAR_MIN_US || widthUs > ADAS_SONAR_MAX_US) {
        filter->count = 0U; filter->next = 0U;
        return;
    }
    range->rawCm = (uint16_t)((widthUs + ADAS_SONAR_US_PER_CM / 2U) / ADAS_SONAR_US_PER_CM);
    filter->history[filter->next] = range->rawCm;
    filter->next = (uint8_t)((filter->next + 1U) % 3U);
    if (filter->count < 3U) ++filter->count;
    range->valid = 1U;
    if (filter->count < 3U) { range->cm = range->rawCm; return; }
    a = filter->history[0]; b = filter->history[1]; c = filter->history[2];
    if (a > b) { tmp = a; a = b; b = tmp; }
    if (b > c) { tmp = b; b = c; c = tmp; }
    if (a > b) b = a;
    range->cm = b;
}

static uint32_t NowMs(void) { return (uint32_t)xTaskGetTickCount(); }
static uint32_t IsrMs(void) { return (uint32_t)xTaskGetTickCountFromISR(); }

static uint32_t Snapshot(AdasInputs *in, AdasOutput *out, uint32_t *controlAt)
{
    uint32_t now;
    taskENTER_CRITICAL();
    if (in != NULL) *in = inputs;
    if (out != NULL) *out = output;
    if (controlAt != NULL) *controlAt = adasDiagnostics.lastControlMs;
    /* Time and data belong to one snapshot. Sampling time before taking the
     * lock could see a newer ISR timestamp as an unsigned timeout. */
    now = NowMs();
    taskEXIT_CRITICAL();
    return now;
}

static void NotifyIsr(TaskHandle_t task, BaseType_t *wake)
{
    if (adasDiagnostics.ready != 0U) vTaskNotifyGiveFromISR(task, wake);
}

static void FilterPair(uint32_t bank, uint16_t first, uint16_t second)
{
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = bank;
    filter.FilterMode = CAN_FILTERMODE_IDLIST;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = (uint32_t)first << 5;
    filter.FilterMaskIdHigh = (uint32_t)second << 5;
    /* Low halves are zero: require standard data frame, not extended/RTR. */
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = CAN_FILTER_ENABLE;
    if (HAL_CAN_ConfigFilter(&hcan, &filter) != HAL_OK) Adas_Fail(4U);
}

static int StartMeasurement(uint8_t sensor)
{
    const SensorPins *pins = &sensorPins[sensor];
    uint16_t start;
    int low;
    taskENTER_CRITICAL();
    TIM2->DIER &= ~(TIM_DIER_CC1IE | TIM_DIER_CC2IE);
    capture.phase = SONAR_IDLE;
    __HAL_GPIO_EXTI_CLEAR_IT(pins->echoPin);
    low = (pins->echoPort->IDR & pins->echoPin) == 0U;
    if (low) {
        Sonar_Arm(&capture, sensor);
        pins->trigPort->BSRR = pins->trigPin;
        start = (uint16_t)TIM2->CNT;
        captureStartUs = start;
        TIM2->CCR1 = (uint16_t)(start + ADAS_SONAR_TRIGGER_US);
        TIM2->CCR2 = (uint16_t)(start + ADAS_SONAR_TIMEOUT_US);
        TIM2->SR = ~(TIM_SR_CC1IF | TIM_SR_CC2IF);
        TIM2->DIER |= TIM_DIER_CC1IE | TIM_DIER_CC2IE;
        if ((uint16_t)((uint16_t)TIM2->CNT - start) >= ADAS_SONAR_TRIGGER_US) {
            /* Do not leave TRIG high for a full wrap if a debugger or a higher
             * priority interrupt delayed compare setup past its deadline. */
            pins->trigPort->BSRR = (uint32_t)pins->trigPin << 16;
            TIM2->DIER &= ~TIM_DIER_CC1IE;
        }
    }
    taskEXIT_CRITICAL();
    return low;
}

static int Send(uint16_t id, uint8_t dlc, const uint8_t *payload)
{
    CAN_TxHeaderTypeDef header = {0};
    uint8_t bytes[8] = {0};
    uint32_t mailbox;
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U) { ++adasDiagnostics.txBusy; return 0; }
    memcpy(bytes, payload, dlc);
    header.StdId = id; header.IDE = CAN_ID_STD; header.RTR = CAN_RTR_DATA; header.DLC = dlc;
    if (HAL_CAN_AddTxMessage(&hcan, &header, bytes, &mailbox) != HAL_OK) return 0;
    ++adasDiagnostics.txSubmitted;
    return 1;
}

static void Adas_Fail(uint8_t code)
{
    adasDiagnostics.startupError = code;
    Error_Handler();
}

/* Derive the peripheral prescalers from the actual clock configured in .ioc. */
static void Adas_PreparePeripherals(void)
{
    static const IRQn_Type irqs[] = {
        EXTI1_IRQn, EXTI3_IRQn, EXTI15_10_IRQn,
        TIM2_IRQn, USB_LP_CAN1_RX0_IRQn, USB_HP_CAN1_TX_IRQn, CAN1_SCE_IRQn
    };
    const uint32_t pclk1Hz = HAL_RCC_GetPCLK1Freq();
    const uint32_t timerHz = (RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1
                           ? pclk1Hz : 2U * pclk1Hz;
    const uint32_t canDivider = pclk1Hz / (ADAS_CAN_BITRATE * 4U);
    const uint32_t timerDivider = timerHz / ADAS_TIMER_TICK_HZ;
    TIM_OC_InitTypeDef compare = {0};
    unsigned i;

    if (configTICK_RATE_HZ != 1000U ||
        hcan.Instance != CAN1 || hcan.Init.Mode != CAN_MODE_NORMAL ||
        hcan.Init.SyncJumpWidth != CAN_SJW_1TQ ||
        hcan.Init.TimeSeg1 != CAN_BS1_2TQ || hcan.Init.TimeSeg2 != CAN_BS2_1TQ ||
        canDivider == 0U || canDivider > 1024U || pclk1Hz % (ADAS_CAN_BITRATE * 4U) != 0U ||
        htim2.Instance != TIM2 || htim2.Init.CounterMode != TIM_COUNTERMODE_UP ||
        htim2.Init.Period != UINT16_MAX || timerDivider == 0U || timerDivider > 65536U ||
        timerHz % ADAS_TIMER_TICK_HZ != 0U) {
        Adas_Fail(1U);
    }

    if (HAL_NVIC_GetPriorityGrouping() != NVIC_PRIORITYGROUP_4) Adas_Fail(2U);
    for (i = 0U; i < sizeof(irqs) / sizeof(irqs[0]); ++i) {
        /* Equal priorities prevent TIM2 and EXTI from nesting while updating capture. */
        if (!NVIC_GetEnableIRQ(irqs[i]) || NVIC_GetPriority(irqs[i]) != ADAS_IRQ_PRIORITY)
            Adas_Fail(2U);
    }

    /* GPIO and AFIO remain owned by CubeMX's HAL_CAN_MspInit. */
    if (!__HAL_RCC_AFIO_IS_CLK_ENABLED() || !__HAL_RCC_GPIOB_IS_CLK_ENABLED() ||
        (AFIO->MAPR & AFIO_MAPR_CAN_REMAP) != AFIO_MAPR_CAN_REMAP_REMAP2 ||
        (GPIOB->CRH & GPIO_CRH_MODE8) != 0U ||
        ((GPIOB->CRH & GPIO_CRH_CNF8) != GPIO_CRH_CNF8_0 &&
         (GPIOB->CRH & GPIO_CRH_CNF8) != GPIO_CRH_CNF8_1) ||
        (GPIOB->CRH & GPIO_CRH_CNF9) != GPIO_CRH_CNF9_1 ||
        (GPIOB->CRH & GPIO_CRH_MODE9) == 0U) {
        Adas_Fail(5U);
    }

    if (hcan.Init.Prescaler != canDivider) {
        hcan.Init.Prescaler = canDivider;
        /* HAL_CAN_Init may update BTR while the peripheral is stopped. */
        if (HAL_CAN_Init(&hcan) != HAL_OK) Adas_Fail(4U);
    }

    if (htim2.Init.Prescaler != timerDivider - 1U) {
        htim2.Init.Prescaler = timerDivider - 1U;
        __HAL_TIM_SET_PRESCALER(&htim2, htim2.Init.Prescaler);
        /* PSC is buffered. Load it before starting the counter. */
        TIM2->EGR = TIM_EGR_UG;
    }
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE | TIM_FLAG_CC1 | TIM_FLAG_CC2);

    /* Match against CNT on CH1/CH2 without driving a timer AF pin. */
    compare.OCMode = TIM_OCMODE_TIMING;
    compare.OCPolarity = TIM_OCPOLARITY_HIGH;
    compare.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_OC_ConfigChannel(&htim2, &compare, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_OC_ConfigChannel(&htim2, &compare, TIM_CHANNEL_2) != HAL_OK) {
        Adas_Fail(4U);
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_CAN_Init();
  MX_TIM3_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  Adas_PreparePeripherals();
  /* USER CODE END 2 */

  /* Create the mutex(es) */
  /* definition and creation of canTxMutex */
  osMutexDef(canTxMutex);
  canTxMutexHandle = osMutexCreate(osMutex(canTxMutex));

  /* USER CODE BEGIN RTOS_MUTEX */
  if (canTxMutexHandle == NULL) Adas_Fail(3U);
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  rxQueue = xQueueCreate(RX_QUEUE_LENGTH, sizeof(RxFrame));
  if (rxQueue == NULL) Adas_Fail(3U);
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of canRxTask */
  osThreadDef(canRxTask, StartCanRxTask, osPriorityHigh, 0, 256);
  canRxTaskHandle = osThreadCreate(osThread(canRxTask), NULL);

  /* definition and creation of adasTask */
  osThreadDef(adasTask, StartAdasTask, osPriorityAboveNormal, 0, 384);
  adasTaskHandle = osThreadCreate(osThread(adasTask), NULL);

  /* definition and creation of sonarTask */
  osThreadDef(sonarTask, StartSonarTask, osPriorityAboveNormal, 0, 256);
  sonarTaskHandle = osThreadCreate(osThread(sonarTask), NULL);

  /* definition and creation of canTxTask */
  osThreadDef(canTxTask, StartCanTxTask, osPriorityNormal, 0, 256);
  canTxTaskHandle = osThreadCreate(osThread(canTxTask), NULL);

  /* definition and creation of monitorTask */
  osThreadDef(monitorTask, StartMonitorTask, osPriorityBelowNormal, 0, 192);
  monitorTaskHandle = osThreadCreate(osThread(monitorTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  tasks[TASK_RX] = (TaskHandle_t)canRxTaskHandle;
  tasks[TASK_CONTROL] = (TaskHandle_t)adasTaskHandle;
  tasks[TASK_SONAR] = (TaskHandle_t)sonarTaskHandle;
  tasks[TASK_TX] = (TaskHandle_t)canTxTaskHandle;
  tasks[TASK_MONITOR] = (TaskHandle_t)monitorTaskHandle;
  for (unsigned i = 0U; i < TASK_COUNT; ++i) {
    if (tasks[i] == NULL) Adas_Fail(3U);
  }
  /* USER CODE END RTOS_THREADS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Adas_Fail(3U); /* Scheduler start must not return. */
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN_Init(void)
{

  /* USER CODE BEGIN CAN_Init 0 */
  /* USER CODE END CAN_Init 0 */

  /* USER CODE BEGIN CAN_Init 1 */
  /* USER CODE END CAN_Init 1 */
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 72;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_2TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = ENABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = DISABLE;
  hcan.Init.ReceiveFifoLocked = ENABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */
  /* USER CODE END CAN_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */
  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */
  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV2;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */
  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */
  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */
  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 3599;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */
  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0|GPIO_PIN_2, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA0 PA2 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PA1 PA3 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB10 */
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB11 */
  GPIO_InitStruct.Pin = GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *handle)
{
    BaseType_t wake = pdFALSE;
    unsigned count;
    if (handle != &hcan || !adasDiagnostics.ready) return;
    for (count = 0U; count < 3U && HAL_CAN_GetRxFifoFillLevel(handle, CAN_RX_FIFO0) != 0U; ++count) {
        CAN_RxHeaderTypeDef header;
        RxFrame frame;
        if (HAL_CAN_GetRxMessage(handle, CAN_RX_FIFO0, &header, frame.data) != HAL_OK) break;
        if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.DLC > 8U) {
            ++adasDiagnostics.rxRejected; continue;
        }
        frame.id = (uint16_t)header.StdId;
        frame.dlc = (uint8_t)header.DLC;
        frame.atMs = IsrMs();
        if (xQueueSendFromISR(rxQueue, &frame, &wake) != pdTRUE) {
            ++adasDiagnostics.rxDropped;
            adasDiagnostics.rxOverflowLatched = 1U;
            NotifyIsr(tasks[TASK_CONTROL], &wake);
        }
    }
    portYIELD_FROM_ISR(wake);
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *handle)
{
    BaseType_t wake = pdFALSE;
    if (handle != &hcan || !adasDiagnostics.ready) return;
    ++adasDiagnostics.canErrors;
    if ((HAL_CAN_GetError(handle) & HAL_CAN_ERROR_RX_FOV0) != 0U) adasDiagnostics.rxOverflowLatched = 1U;
    NotifyIsr(tasks[TASK_CONTROL], &wake);
    NotifyIsr(tasks[TASK_TX], &wake);
    portYIELD_FROM_ISR(wake);
}

static void TxWake(CAN_HandleTypeDef *handle)
{
    BaseType_t wake = pdFALSE;
    if (handle == &hcan) NotifyIsr(tasks[TASK_TX], &wake);
    portYIELD_FROM_ISR(wake);
}
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *h) { TxWake(h); }
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *h) { TxWake(h); }
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *h) { TxWake(h); }
void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *h) { TxWake(h); }
void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *h) { TxWake(h); }
void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *h) { TxWake(h); }

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    BaseType_t wake = pdFALSE;
    uint8_t sensor;
    uint16_t timestamp;
    int finished;
    if (!adasDiagnostics.ready) return;
    if (pin == ADAS_L_ECHO_PIN) sensor = ADAS_LEFT;
    else if (pin == ADAS_F_ECHO_PIN) sensor = ADAS_FRONT;
    else if (pin == ADAS_R_ECHO_PIN) sensor = ADAS_RIGHT;
    else return;
    timestamp = (uint16_t)TIM2->CNT;
    if (sensor != capture.sensor) return;
    if ((uint16_t)(timestamp - captureStartUs) >= ADAS_SONAR_TIMEOUT_US)
        finished = Sonar_Timeout(&capture);
    else finished = Sonar_Edge(&capture, sensor, (sensorPins[sensor].echoPort->IDR & pin) != 0U, timestamp);
    if (finished) {
        TIM2->DIER &= ~TIM_DIER_CC2IE;
        captureAtMs = IsrMs();
        NotifyIsr(tasks[TASK_SONAR], &wake);
    }
    portYIELD_FROM_ISR(wake);
}

/* CubeMX's TIM2_IRQHandler calls HAL_TIM_IRQHandler, which handles CCxIF. */
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *handle)
{
    BaseType_t wake = pdFALSE;
    if (handle != &htim2) return;

    switch (handle->Channel) {
    case HAL_TIM_ACTIVE_CHANNEL_1:
        __HAL_TIM_DISABLE_IT(handle, TIM_IT_CC1);
        if (capture.sensor < ADAS_SENSOR_COUNT) {
            const SensorPins *pins = &sensorPins[capture.sensor];
            pins->trigPort->BSRR = (uint32_t)pins->trigPin << 16;
        }
        break;
    case HAL_TIM_ACTIVE_CHANNEL_2:
        __HAL_TIM_DISABLE_IT(handle, TIM_IT_CC2);
        if (Sonar_Timeout(&capture)) {
            captureAtMs = IsrMs();
            NotifyIsr(tasks[TASK_SONAR], &wake);
        }
        break;
    default:
        break;
    }
    portYIELD_FROM_ISR(wake);
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartCanRxTask */
/* USER CODE END Header_StartCanRxTask */
void StartCanRxTask(void const * argument)
{
  /* USER CODE BEGIN 5 */
    RxFrame frame;
    unsigned batch = 0U;
    (void)argument;
    FilterPair(0U, ADAS_CAN_SPEED, ADAS_CAN_MODE);
    FilterPair(1U, ADAS_CAN_DRIVER, ADAS_CAN_DRIVER);
    if (HAL_CAN_Start(&hcan) != HAL_OK) Adas_Fail(4U);
    adasDiagnostics.ready = 1U;
    if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN |
                                     CAN_IT_TX_MAILBOX_EMPTY | CAN_IT_BUSOFF | CAN_IT_ERROR |
                                     CAN_IT_ERROR_PASSIVE | CAN_IT_ERROR_WARNING | CAN_IT_LAST_ERROR_CODE) != HAL_OK) {
        Adas_Fail(4U);
    }
    for (;;) {
        if (xQueueReceive(rxQueue, &frame, portMAX_DELAY) == pdTRUE) {
            int accepted;
            taskENTER_CRITICAL();
            accepted = Adas_AcceptCan(&inputs, frame.id, frame.dlc, frame.data, frame.atMs);
            if (accepted) ++adasDiagnostics.rxAccepted;
            else ++adasDiagnostics.rxRejected;
            taskEXIT_CRITICAL();
            if (accepted) xTaskNotifyGive(tasks[TASK_CONTROL]);
            /* A flooded bus cannot keep this high-priority task runnable forever. */
            if (++batch >= 8U) { batch = 0U; vTaskDelay(TICKS(1U)); }
        }
    }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartAdasTask */
/* USER CODE END Header_StartAdasTask */
void StartAdasTask(void const * argument)
{
  /* USER CODE BEGIN StartAdasTask */
    (void)argument;
    Adas_Init(&controller, NowMs());
    for (;;) {
        AdasInputs in;
        AdasOutput out;
        uint32_t now = Snapshot(&in, NULL, NULL);
        in.transportFault = (uint8_t)(adasDiagnostics.rxOverflowLatched || (CAN1->ESR & CAN_ESR_BOFF) != 0U);
        in.taskFault = adasDiagnostics.taskFaultLatched;
        Adas_Step(&controller, &in, now, &out);
        taskENTER_CRITICAL();
        output = out;
        adasDiagnostics.output = out;
        adasDiagnostics.lastControlMs = now;
        ++adasDiagnostics.controlCycles;
        taskEXIT_CRITICAL();
        xTaskNotifyGive(tasks[TASK_TX]);
        /* CAN/sonar events wake immediately; tick timeout evaluates all deadlines. */
        (void)ulTaskNotifyTake(pdTRUE, TICKS(ADAS_CONTROL_MS));
    }
  /* USER CODE END StartAdasTask */
}

/* USER CODE BEGIN Header_StartSonarTask */
/* USER CODE END Header_StartSonarTask */
void StartSonarTask(void const * argument)
{
  /* USER CODE BEGIN StartSonarTask */
    unsigned slot = 0U;
    (void)argument;
    if (HAL_TIM_Base_Start(&htim2) != HAL_OK) Adas_Fail(4U);
    for (;;) {
        uint8_t sensor = scanOrder[slot];
        TickType_t started;
        AdasRange range;
        uint16_t width;
        uint32_t measuredAt;
        int complete, armed;
        (void)ulTaskNotifyTake(pdTRUE, 0U);
        armed = StartMeasurement(sensor);
        /* Start the quiet-slot clock AFTER arming, so task preemption before
         * TRIG cannot shorten the acoustic separation of two real pulses. */
        started = xTaskGetTickCount();
        if (armed)
            (void)ulTaskNotifyTake(pdTRUE, TICKS(ADAS_SONAR_WAIT_MS));
        taskENTER_CRITICAL();
        complete = capture.phase == SONAR_DONE && capture.sensor == sensor;
        width = capture.widthUs;
        measuredAt = complete ? captureAtMs : NowMs();
        TIM2->DIER &= ~(TIM_DIER_CC1IE | TIM_DIER_CC2IE);
        sensorPins[sensor].trigPort->BSRR = (uint32_t)sensorPins[sensor].trigPin << 16;
        capture.phase = SONAR_IDLE;
        taskEXIT_CRITICAL();
        Sonar_Process(&filters[sensor], complete, width, measuredAt, &range);
        if (!armed) ++adasDiagnostics.sonarStuckHigh[sensor];
        else if (!complete) ++adasDiagnostics.sonarTimeouts[sensor];
        else if (!range.valid) ++adasDiagnostics.sonarRejected[sensor];
        taskENTER_CRITICAL();
        inputs.range[sensor] = range;
        adasDiagnostics.lastSonarMs = NowMs();
        taskEXIT_CRITICAL();
        xTaskNotifyGive(tasks[TASK_CONTROL]);
        xTaskNotifyGive(tasks[TASK_TX]);
        slot = (slot + 1U) % 4U;
        /* Never compress missed slots into a burst of ultrasonic triggers. */
        {
            TickType_t elapsed = xTaskGetTickCount() - started;
            if (elapsed < TICKS(ADAS_SONAR_SLOT_MS)) vTaskDelay(TICKS(ADAS_SONAR_SLOT_MS) - elapsed);
        }
    }
  /* USER CODE END StartSonarTask */
}

/* USER CODE BEGIN Header_StartCanTxTask */
/* USER CODE END Header_StartCanTxTask */
void StartCanTxTask(void const * argument)
{
  /* USER CODE BEGIN StartCanTxTask */
    uint32_t brakeAt = 0U, targetAt = 0U, sonarAt = 0U, statusAt = 0U;
    uint8_t lastBrake = 0xFFU, lastTarget[2] = {0xFFU, 0xFFU}, lastStatus[8];
    (void)argument;
    memset(lastStatus, 0xFF, sizeof(lastStatus));
    for (;;) {
        AdasInputs in;
        AdasOutput out;
        uint8_t target[2], sonar[6], status[8];
        uint32_t controlAt;
        uint32_t now = Snapshot(&in, &out, &controlAt);
        /* Independent TX-side watchdog: never refresh an obsolete authority lease. */
        if (now - controlAt >= ADAS_CONTROL_WATCH_MS ||
            adasDiagnostics.taskFaultLatched || adasDiagnostics.rxOverflowLatched) {
            out.flags = ADAS_FLAG_FAULT | ADAS_FLAG_INHIBIT;
            out.targetKmh = 0U;
            out.reason = ADAS_TASK_FAULT;
            /* Keep an already asserted brake; do not manufacture an emergency brake. */
        }
        Adas_EncodeTarget(&out, target);
        Adas_EncodeSonar(&in, now, sonar);
        Adas_EncodeStatus(&out, status);
        if (adasDiagnostics.ready) {
            if (out.brake && lastBrake != 1U)
                (void)HAL_CAN_AbortTxRequest(&hcan, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
            if (out.brake != lastBrake || now - brakeAt >= ADAS_TX_COMMAND_MS) {
                if (Send(ADAS_CAN_BRAKE, 1U, &out.brake)) { lastBrake = out.brake; brakeAt = now; }
                else goto wait;
            }
            if (memcmp(lastTarget, target, 2U) != 0 || now - targetAt >= ADAS_TX_COMMAND_MS) {
                if (Send(ADAS_CAN_TARGET, 2U, target)) { memcpy(lastTarget, target, 2U); targetAt = now; }
                else goto wait;
            }
            if (memcmp(lastStatus, status, 8U) != 0 || now - statusAt >= ADAS_TX_STATUS_MS) {
                if (Send(ADAS_CAN_STATUS, 8U, status)) { memcpy(lastStatus, status, 8U); statusAt = now; }
                else goto wait;
            }
            if (now - sonarAt >= ADAS_TX_SONAR_MS) {
                if (Send(ADAS_CAN_SONAR, 6U, sonar)) sonarAt = now;
            }
        }
wait:
        adasDiagnostics.lastTxMs = now;
        (void)ulTaskNotifyTake(pdTRUE, TICKS(5U));
    }
  /* USER CODE END StartCanTxTask */
}

/* USER CODE BEGIN Header_StartMonitorTask */
/* USER CODE END Header_StartMonitorTask */
void StartMonitorTask(void const * argument)
{
  /* USER CODE BEGIN StartMonitorTask */
    (void)argument;
    for (;;) {
#if (INCLUDE_uxTaskGetStackHighWaterMark == 1)
        unsigned i;
#endif
        uint32_t now, controlAt, sonarAt, txAt;
        vTaskDelay(TICKS(100U));
        taskENTER_CRITICAL();
        controlAt = adasDiagnostics.lastControlMs;
        sonarAt = adasDiagnostics.lastSonarMs;
        txAt = adasDiagnostics.lastTxMs;
        now = NowMs();
        taskEXIT_CRITICAL();
        if (now - controlAt >= ADAS_CONTROL_WATCH_MS ||
            now - sonarAt >= ADAS_SENSOR_WATCH_MS ||
            now - txAt >= ADAS_CONTROL_WATCH_MS) {
            adasDiagnostics.taskFaultLatched = 1U;
            xTaskNotifyGive(tasks[TASK_CONTROL]);
            xTaskNotifyGive(tasks[TASK_TX]);
        }
#if (INCLUDE_uxTaskGetStackHighWaterMark == 1)
        for (i = 0U; i < TASK_COUNT; ++i)
            adasDiagnostics.stackFreeWords[i] = (uint16_t)uxTaskGetStackHighWaterMark(tasks[i]);
#endif
        adasDiagnostics.freeHeap = (uint32_t)xPortGetFreeHeapSize();
        adasDiagnostics.minimumHeap = (uint32_t)xPortGetMinimumEverFreeHeapSize();
    }
  /* USER CODE END StartMonitorTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM4 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */
  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM4)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1) { }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
