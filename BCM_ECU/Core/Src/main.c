/* USER CODE BEGIN Header */
/* BCM ECU - STM32F103, HAL + CMSIS-RTOS v1 / FreeRTOS.
 * Based on the user's CubeMX main.c received on 2026-11-27.
 * Four generated tasks are kept. All application edits are in USER CODE.
 * See README_VI.md for pin wiring, CAN byte layouts and IRQ integration.
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
    BCM_INPUT_LEFT = 0,
    BCM_INPUT_RIGHT,
    BCM_INPUT_HAZARD,
    BCM_INPUT_CC,
    BCM_INPUT_ACC,
    BCM_INPUT_COUNT
} BcmInputId;

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
} BcmInputPin;

typedef struct
{
    uint32_t sequence;
    TickType_t at;
} BcmInputEdge;

typedef struct
{
    BcmInputId id;
    uint32_t seenSequence;
    TickType_t since;
    uint8_t stable;
    uint8_t candidate;
    uint8_t settling;
    uint8_t armed;
} BcmButton;

typedef struct
{
    TickType_t receivedAt;
    uint16_t id;
    uint8_t length;
    uint8_t bytes[8];
} BcmCanFrame;

typedef struct
{
    TickType_t receivedAt;
    uint8_t valid;
    uint8_t active;
} BcmBrakeSource;

typedef struct
{
    BcmBrakeSource ecm;
    BcmBrakeSource adas;
    TickType_t assertedAt;
    uint8_t hadAssertion;
} BcmBrake;

typedef struct
{
    TickType_t phaseAt;
    uint8_t hazard;
    uint8_t command;
    uint8_t phase;
} BcmTurn;

typedef struct
{
    TickType_t receivedAt;
    TickType_t phaseAt;
    uint8_t sensorLevel[3];
    uint8_t distance[3];
    uint8_t valid;
    uint8_t level;
    uint8_t phase;
} BcmBlindSpot;

typedef struct
{
    TickType_t sentAt;
    TickType_t attemptedAt;
    uint8_t value;
    uint8_t sentOnce;
    uint8_t attempted;
} BcmPeriodicTx;

typedef enum
{
    BCM_START_OK = 0,
    BCM_START_RTOS_OBJECTS,
    BCM_START_CAN_IRQ_DISABLED,
    BCM_START_CAN
} BcmStartupError;

typedef struct
{
    BcmStartupError startupError;
    uint32_t canRxErrors;
    uint32_t brakeQueueOverflow;
    uint32_t rejectedBrakeFrames;
    uint32_t rejectedSonarFrames;
    uint32_t canTxBusy;
    uint8_t brakeSourceStale; /* bit 0 ECM, bit 1 ADAS */
    uint8_t sonarStale;
    uint8_t driverStale;
    uint8_t speedStale;
    uint32_t rejectedCcRequests;
    uint8_t sonarInvalidMask; /* bit 0 left, bit 1 front, bit 2 right */
    uint8_t turnInputConflict;
    uint8_t brakeLamp;
    uint8_t turnCommand;
    uint8_t adasMode;
    uint8_t blindSpotLevel;
} BcmDiagnostics;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Standard CAN IDs, shared with the existing ECM. */
#define BCM_CAN_ADAS_BRAKE         0x010U
#define BCM_CAN_ECM_BRAKE          0x011U
#define BCM_CAN_SPEED              0x021U
#define BCM_CAN_DRIVER_INPUT       0x070U
#define BCM_SPEED_TIMEOUT_MS       300U
#define BCM_CC_MIN_KMH             30U
#define BCM_CAN_ADAS_STATUS        0x051U
#define BCM_DRIVER_TIMEOUT_MS      200U
#define BCM_CAN_SONAR              0x030U
#define BCM_CAN_ADAS_MODE          0x050U
#define BCM_CAN_TURN_STATUS        0x060U

#define BCM_MODE_ACC               0x01U
#define BCM_MODE_CC                0x02U
#define BCM_MODE_AEB               0x04U
#define BCM_AEB_DEFAULT_ENABLED    1U
#define BCM_TURN_LEFT              0x01U
#define BCM_TURN_HAZARD            0x02U
#define BCM_TURN_RIGHT             0x04U

/* Follow the latest pasted CubeMX pin configuration and the BCM diagram. */
#define BCM_BRAKE_PORT             GPIOA
#define BCM_BRAKE_PIN              GPIO_PIN_9
#define BCM_LEFT_PORT              GPIOB
#define BCM_LEFT_PIN               GPIO_PIN_0
#define BCM_RIGHT_PORT             GPIOB
#define BCM_RIGHT_PIN              GPIO_PIN_1
#define BCM_BUZZER_PORT            GPIOB
#define BCM_BUZZER_PIN             GPIO_PIN_5
#define BCM_OUTPUT_ACTIVE          GPIO_PIN_SET
#define BCM_BUTTON_ACTIVE          GPIO_PIN_RESET

#define BCM_DEBOUNCE_MS            30U
#define BCM_INPUT_SERVICE_MS       5U
#define BCM_OUTPUT_SERVICE_MS      10U
#define BCM_BLINK_HALF_PERIOD_MS   400U
#define BCM_CAN_HEARTBEAT_MS       100U
#define BCM_CAN_RETRY_MS           10U
#define BCM_CAN_RX_TIMEOUT_MS      500U
#define BCM_BRAKE_MIN_ON_MS        100U
#define BCM_BRAKE_QUEUE_LENGTH     16U

/* 0x030, DLC=6: [left_level, left_cm, front_level, front_cm,
 *               right_level, right_cm]. Levels: 1 closest (2..10 cm),
 * 2 near (11..20 cm), 3 far (21..50 cm), 0 clear (>50 cm). Invalid: FF FF.
 * Valid distance is 2..254 cm, saturated to 254 above that range.
 * ADAS computes the level from the transmitted, integer centimetres.
 * The former packed three-byte format is intentionally rejected. */
#define BCM_SONAR_DLC              6U
#define BCM_DISTANCE_INVALID       255U
#define BCM_SONAR_LEVEL_INVALID    255U
#define BCM_SONAR_LEVEL_CLEAR      0U
#define BCM_SONAR_LEVEL_FAR        3U
#define BCM_SONAR_LEVEL_NEAR       2U
#define BCM_SONAR_LEVEL_VERY_NEAR  1U
#define BCM_SONAR_FAR_CM           50U
#define BCM_SONAR_WARN_CM          20U
#define BCM_SONAR_VERY_NEAR_CM     10U
#define BCM_SONAR_SLOW_PERIOD_MS   800U
#define BCM_SONAR_FAST_PERIOD_MS   250U
#define BCM_SONAR_FAR_PERIOD_MS    1400U
#define BCM_SONAR_AUDIBLE_MAX_CM   50U
#define BCM_SONAR_BEEP_ON_MS       100U

#define BCM_EVENT_BRAKE            (1UL << 8)
#define BCM_INPUT_EVENT(id)        (1UL << (uint32_t)(id))
#define BCM_TICKS(ms) ((TickType_t)(((uint32_t)(ms) * configTICK_RATE_HZ + 999U) / 1000U))
#define BCM_IRQ_PRIORITY (configMAX_SYSCALL_INTERRUPT_PRIORITY >> (8U - __NVIC_PRIO_BITS))

#if configUSE_16_BIT_TICKS != 0
#error BCM requires 32-bit FreeRTOS ticks, as in the ECM project.
#endif
#if configUSE_TASK_NOTIFICATIONS != 1
#error Enable FreeRTOS task notifications for BCM input interrupts.
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan;

TIM_HandleTypeDef htim3;

osThreadId BrakeTaskHandle;
osThreadId TurnHazardTaskHandle;
osThreadId BlindSpotTaskHandle;
osThreadId AdasModeTaskHandle;
osMutexId canTxMutexHandle;
/* USER CODE BEGIN PV */
static const BcmInputPin bcmInputPins[BCM_INPUT_COUNT] =
{
    {GPIOB, BTN_LEFT_Pin},
    {GPIOB, BTN_RIGHT_Pin},
    {BTN_HAZARD_GPIO_Port, BTN_HAZARD_Pin},
    {BTN_CC_GPIO_Port, BTN_CC_Pin},
    {BTN_ACC_GPIO_Port, BTN_ACC_Pin}
};

static volatile BcmInputEdge bcmInputEdges[BCM_INPUT_COUNT];
static volatile uint8_t bcmInterruptsReady;
static volatile uint8_t bcmCanReady;
static volatile uint8_t bcmBrakeActive;
static volatile uint8_t bcmDriverBrake, bcmDriverValid;
static volatile TickType_t bcmDriverAt;
static volatile TickType_t bcmSpeedAt;
static volatile uint8_t bcmSpeedValid, bcmSpeedKmh;
static volatile uint8_t bcmBrakeOverflowPending;
static QueueHandle_t bcmBrakeQueue;
static QueueHandle_t bcmSonarQueue;

/* Inspect this structure in the debugger; it is not an extra CAN message. */
static volatile BcmDiagnostics bcmDiagnostics;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN_Init(void);
static void MX_TIM3_Init(void);
void StartDefaultTask(void const * argument);
void StartTask02(void const * argument);
void StartTask03(void const * argument);
void StartTask04(void const * argument);

/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void Bcm_WriteOutput(GPIO_TypeDef *port, uint16_t pin, uint8_t on)
{
    GPIO_PinState inactive = BCM_OUTPUT_ACTIVE == GPIO_PIN_SET
                           ? GPIO_PIN_RESET : GPIO_PIN_SET;
    HAL_GPIO_WritePin(port, pin, on != 0U ? BCM_OUTPUT_ACTIVE : inactive);
}

static uint8_t Bcm_InputActive(BcmInputId id)
{
    return HAL_GPIO_ReadPin(bcmInputPins[id].port, bcmInputPins[id].pin)
           == BCM_BUTTON_ACTIVE;
}

static void Bcm_ButtonInit(BcmButton *button, BcmInputId id, TickType_t now)
{
    taskENTER_CRITICAL();
    now = xTaskGetTickCount();
    button->id = id;
    button->seenSequence = bcmInputEdges[id].sequence;
    button->candidate = Bcm_InputActive(id);
    button->stable = 0U;
    button->since = now;
    button->settling = 1U;
    /* A pushbutton held during power-up must be released before toggling. */
    button->armed = button->candidate == 0U;
    taskEXIT_CRITICAL();
}

static uint8_t Bcm_ButtonStep(BcmButton *button, TickType_t now)
{
    uint8_t pressed = 0U;
    uint8_t raw;
    uint32_t sequence;

    taskENTER_CRITICAL();
    /* Sample time under the same lock as the ISR timestamp. An edge may
     * have preempted the caller after it sampled its own loop time. */
    now = xTaskGetTickCount();
    sequence = bcmInputEdges[button->id].sequence;
    if (sequence != button->seenSequence)
    {
        button->seenSequence = sequence;
        button->since = bcmInputEdges[button->id].at;
        button->candidate = Bcm_InputActive(button->id);
        button->settling = 1U;
    }
    /* No GPIO polling when stable. Only an EXTI edge reopens this window. */
    if (button->settling != 0U)
    {
        raw = Bcm_InputActive(button->id);
        if (raw != button->candidate)
        {
            button->candidate = raw;
            button->since = now;
        }
        if ((TickType_t)(now - button->since) >= BCM_TICKS(BCM_DEBOUNCE_MS))
        {
            button->settling = 0U;
            if (button->stable != button->candidate)
            {
                button->stable = button->candidate;
                if (button->stable != 0U && button->armed != 0U)
                    pressed = 1U;
            }
            button->armed = button->stable == 0U;
        }
    }
    taskEXIT_CRITICAL();
    return pressed;
}

static void Bcm_CanFilterPair(uint32_t bank, uint16_t first, uint16_t second)
{
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = bank;
    filter.FilterMode = CAN_FILTERMODE_IDLIST;
    filter.FilterScale = CAN_FILTERSCALE_16BIT;
    /* In 16-bit list mode both halves of FR1 and FR2 are identifier slots.
     * Repeat the pair rather than leaving slots that would accept ID 0x000. */
    filter.FilterIdLow = (uint16_t)(first << 5);
    filter.FilterMaskIdLow = (uint16_t)(second << 5);
    filter.FilterIdHigh = filter.FilterIdLow;
    filter.FilterMaskIdHigh = filter.FilterMaskIdLow;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = CAN_FILTER_ENABLE;
    if (HAL_CAN_ConfigFilter(&hcan, &filter) != HAL_OK) Error_Handler();
}

static void Bcm_CanStart(void)
{
    bcmDiagnostics.startupError = BCM_START_CAN;
    Bcm_CanFilterPair(0U, BCM_CAN_ADAS_BRAKE, BCM_CAN_ECM_BRAKE);
    Bcm_CanFilterPair(1U, BCM_CAN_SONAR, BCM_CAN_DRIVER_INPUT);
    Bcm_CanFilterPair(2U, BCM_CAN_ADAS_STATUS, BCM_CAN_SPEED);
    if (HAL_CAN_Start(&hcan) != HAL_OK ||
        HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
        Error_Handler();
    bcmCanReady = 1U;
    bcmDiagnostics.startupError = BCM_START_OK;
}

static uint8_t Bcm_CanSendByte(uint16_t id, uint8_t value)
{
    CAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {0};
    uint32_t mailbox;
    uint8_t sent = 0U;

    if (bcmCanReady == 0U) return 0U;
    if (xSemaphoreTake((SemaphoreHandle_t)canTxMutexHandle, 0U) != pdTRUE)
        return 0U;
    header.StdId = id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 1U;
    data[0] = value;
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) != 0U)
        sent = HAL_CAN_AddTxMessage(&hcan, &header, data, &mailbox) == HAL_OK;
    if (sent == 0U) ++bcmDiagnostics.canTxBusy;
    (void)xSemaphoreGive((SemaphoreHandle_t)canTxMutexHandle);
    return sent;
}

static void Bcm_SendPeriodic(BcmPeriodicTx *tx, uint16_t id, uint8_t value,
                             TickType_t now)
{
    uint8_t changed = tx->sentOnce == 0U || value != tx->value;
    if (changed == 0U && (TickType_t)(now - tx->sentAt) < BCM_TICKS(BCM_CAN_HEARTBEAT_MS))
        return;
    if (tx->attempted != 0U &&
        (TickType_t)(now - tx->attemptedAt) < BCM_TICKS(BCM_CAN_RETRY_MS)) return;
    tx->attempted = 1U;
    tx->attemptedAt = now;
    if (Bcm_CanSendByte(id, value) != 0U)
    {
        tx->value = value;
        tx->sentAt = now;
        tx->sentOnce = 1U;
    }
}

static void Bcm_BrakeAccept(BcmBrake *brake, const BcmCanFrame *frame)
{
    BcmBrakeSource *source;
    if (frame->id == BCM_CAN_ADAS_STATUS)
    {
        /* AEB and driver acceleration cancel the selected cruise mode.
         * ACC Stop & Go braking preserves its selection and timer. */
        if (frame->length != 8U || frame->bytes[0] != 4U ||
            frame->bytes[1] > 5U || frame->bytes[2] > 9U || frame->bytes[3] > 5U ||
            (frame->bytes[4] & 0xC0U) != 0U || frame->bytes[5] > 240U ||
            frame->bytes[6] > 240U || frame->bytes[7] > 14U)
        {
            ++bcmDiagnostics.rejectedBrakeFrames;
            return;
        }
        if (frame->bytes[3] == 3U || (frame->bytes[1] == 4U && frame->bytes[7] == 9U))
            (void)xTaskNotify((TaskHandle_t)AdasModeTaskHandle, BCM_EVENT_BRAKE, eSetBits);
        return;
    }
    if (frame->id == BCM_CAN_SPEED)
    {
        if (frame->length != 2U || frame->bytes[1] > 240U || frame->bytes[0] == 0xFFU)
        {
            if (frame->length == 2U) bcmSpeedValid = 0U;
            ++bcmDiagnostics.rejectedBrakeFrames;
            return;
        }
        taskENTER_CRITICAL();
        bcmSpeedAt = frame->receivedAt;
        bcmSpeedKmh = frame->bytes[1];
        bcmSpeedValid = 1U;
        taskEXIT_CRITICAL();
        return;
    }
    if (frame->id == BCM_CAN_DRIVER_INPUT)
    {
        /* Physical brake is independent of ADC validity in the status frame. */
        if (frame->length != 8U || frame->bytes[4] > 1U || (frame->bytes[7] & ~7U) != 0U)
        {
            ++bcmDiagnostics.rejectedBrakeFrames;
            return;
        }
        if (!(frame->bytes[7] & 4U)) return;
        taskENTER_CRITICAL();
        bcmDriverAt = frame->receivedAt;
        bcmDriverValid = (frame->bytes[7] & 1U) != 0U;
        bcmDriverBrake = frame->bytes[4];
        taskEXIT_CRITICAL();
        if (frame->bytes[4] != 0U)
            (void)xTaskNotify((TaskHandle_t)AdasModeTaskHandle, BCM_EVENT_BRAKE, eSetBits);
        return;
    }
    if ((frame->id != BCM_CAN_ECM_BRAKE && frame->id != BCM_CAN_ADAS_BRAKE) ||
        frame->length != 1U || frame->bytes[0] > 1U)
    {
        ++bcmDiagnostics.rejectedBrakeFrames;
        return;
    }
    source = frame->id == BCM_CAN_ECM_BRAKE ? &brake->ecm : &brake->adas;
    source->receivedAt = frame->receivedAt;
    source->valid = 1U;
    source->active = frame->bytes[0];
    if (source->active != 0U)
    {
        brake->assertedAt = frame->receivedAt;
        brake->hadAssertion = 1U;
        /* Aggregate brake controls the lamp only. Physical pedal is 0x070 byte 4. */
    }
}

static void Bcm_BrakeStep(BcmBrake *brake, TickType_t now)
{
    uint8_t stale = 0U;
    uint8_t active;
    uint8_t overflow;
    if (brake->ecm.valid == 0U ||
        (TickType_t)(now - brake->ecm.receivedAt) >= BCM_TICKS(BCM_CAN_RX_TIMEOUT_MS))
    {
        stale |= 1U;
        brake->ecm.valid = 0U;
    }
    if (brake->adas.valid == 0U ||
        (TickType_t)(now - brake->adas.receivedAt) >= BCM_TICKS(BCM_CAN_RX_TIMEOUT_MS))
    {
        stale |= 2U;
        brake->adas.valid = 0U;
    }
    bcmDiagnostics.brakeSourceStale = stale;
    /* Missing communication never clears a previously asserted brake lamp.
     * Each source releases its own state with a valid zero frame. */
    active = brake->ecm.active != 0U || brake->adas.active != 0U;
    if (brake->hadAssertion != 0U)
    {
        if ((TickType_t)(now - brake->assertedAt) < BCM_TICKS(BCM_BRAKE_MIN_ON_MS))
            active = 1U;
        else
            brake->hadAssertion = 0U;
    }
    taskENTER_CRITICAL();
    overflow = bcmBrakeOverflowPending;
    bcmBrakeOverflowPending = 0U;
    taskEXIT_CRITICAL();
    if (overflow != 0U)
    {
        /* Conservatively hold both sources until each sends a valid release. */
        brake->ecm.active = 1U;
        brake->adas.active = 1U;
        active = 1U;
        (void)xTaskNotify((TaskHandle_t)AdasModeTaskHandle, BCM_EVENT_BRAKE, eSetBits);
    }
    if (active != bcmBrakeActive)
    {
        bcmBrakeActive = active;
    }
    bcmDiagnostics.brakeLamp = active;
    Bcm_WriteOutput(BCM_BRAKE_PORT, BCM_BRAKE_PIN, active);
}

static uint8_t Bcm_TurnStep(BcmTurn *turn, uint8_t left, uint8_t right,
                           uint8_t hazardPressed, TickType_t now)
{
    uint8_t command;
    TickType_t periods;
    if (hazardPressed != 0U) turn->hazard ^= 1U;
    bcmDiagnostics.turnInputConflict = left != 0U && right != 0U;
    if (turn->hazard != 0U)
        command = BCM_TURN_LEFT | BCM_TURN_HAZARD | BCM_TURN_RIGHT;
    else if (left != 0U && right == 0U)
        command = BCM_TURN_LEFT;
    else if (right != 0U && left == 0U)
        command = BCM_TURN_RIGHT;
    else
        command = 0U;

    if (command != turn->command)
    {
        turn->command = command;
        turn->phaseAt = now;
        turn->phase = command != 0U;
    }
    else if (command != 0U)
    {
        periods = (TickType_t)(now - turn->phaseAt) / BCM_TICKS(BCM_BLINK_HALF_PERIOD_MS);
        if (periods != 0U)
        {
            turn->phaseAt += periods * BCM_TICKS(BCM_BLINK_HALF_PERIOD_MS);
            if ((periods & 1U) != 0U) turn->phase ^= 1U;
        }
    }
    Bcm_WriteOutput(BCM_LEFT_PORT, BCM_LEFT_PIN,
                    turn->phase != 0U && (command & BCM_TURN_LEFT) != 0U);
    Bcm_WriteOutput(BCM_RIGHT_PORT, BCM_RIGHT_PIN,
                    turn->phase != 0U && (command & BCM_TURN_RIGHT) != 0U);
    bcmDiagnostics.turnCommand = command;
    return command;
}

static uint8_t Bcm_ModeStep(uint8_t mode, uint8_t ccPressed, uint8_t accPressed,
                           uint8_t ccHeld, uint8_t accHeld, uint8_t cancel)
{
    uint8_t aeb = BCM_AEB_DEFAULT_ENABLED != 0U ? BCM_MODE_AEB : 0U;
    uint8_t cruise = mode & (BCM_MODE_CC | BCM_MODE_ACC);
    uint8_t rawBrake, rawValid, speedValid, speedKmh;
    TickType_t rawAt, speedAt, now;
    taskENTER_CRITICAL();
    rawBrake = bcmDriverBrake; rawValid = bcmDriverValid; rawAt = bcmDriverAt;
    speedAt = bcmSpeedAt; speedValid = bcmSpeedValid; speedKmh = bcmSpeedKmh;
    now = xTaskGetTickCount();
    taskEXIT_CRITICAL();
    /* 050 is the driver's requested mode. ADAS validates its own fresh
     * copy of 021/070 before granting authority and reports the reason on 051. */
    bcmDiagnostics.driverStale = !rawValid ||
        (TickType_t)(now - rawAt) >= BCM_TICKS(BCM_DRIVER_TIMEOUT_MS);
    bcmDiagnostics.speedStale = !speedValid ||
        (TickType_t)(now - speedAt) >= BCM_TICKS(BCM_SPEED_TIMEOUT_MS);
    if (cancel != 0U || rawBrake != 0U || (ccHeld != 0U && accHeld != 0U))
        cruise = 0U;
    else if (ccPressed != 0U)
    {
        if (cruise == BCM_MODE_CC) cruise = 0U;
        else if (!bcmDiagnostics.speedStale && speedKmh >= BCM_CC_MIN_KMH) cruise = BCM_MODE_CC;
        else ++bcmDiagnostics.rejectedCcRequests;
    }
    else if (accPressed != 0U)
        cruise = cruise == BCM_MODE_ACC ? 0U : BCM_MODE_ACC;
    return cruise | aeb;
}

static uint8_t Bcm_SonarLevelForDistance(uint8_t cm)
{
    if (cm == BCM_DISTANCE_INVALID) return BCM_SONAR_LEVEL_INVALID;
    if (cm <= BCM_SONAR_VERY_NEAR_CM) return BCM_SONAR_LEVEL_VERY_NEAR;
    if (cm <= BCM_SONAR_WARN_CM) return BCM_SONAR_LEVEL_NEAR;
    if (cm <= BCM_SONAR_FAR_CM) return BCM_SONAR_LEVEL_FAR;
    return BCM_SONAR_LEVEL_CLEAR;
}

static uint8_t Bcm_SonarDecode(const BcmCanFrame *frame, uint8_t *sensorLevel,
                              uint8_t *distance)
{
    uint8_t i;
    if (frame->id != BCM_CAN_SONAR || frame->length != BCM_SONAR_DLC) return 0U;
    for (i = 0U; i < 3U; ++i)
    {
        uint8_t level = frame->bytes[i * 2U];
        uint8_t cm = frame->bytes[i * 2U + 1U];
        /* Reject unknown levels, half-invalid pairs, and contradictory
         * level/distance data. FF FF is a valid report of a failed sensor. */
        if (cm < 2U || level != Bcm_SonarLevelForDistance(cm)) return 0U;
        sensorLevel[i] = level;
        distance[i] = cm;
    }
    return 1U;
}

static void Bcm_BlindSpotAccept(BcmBlindSpot *blind, const BcmCanFrame *frame)
{
    uint8_t sensorLevel[3];
    uint8_t distance[3];
    uint8_t i;
    uint8_t invalidMask = 0U;
    if (Bcm_SonarDecode(frame, sensorLevel, distance) == 0U)
    {
        ++bcmDiagnostics.rejectedSonarFrames;
        return;
    }
    for (i = 0U; i < 3U; ++i)
    {
        blind->sensorLevel[i] = sensorLevel[i];
        blind->distance[i] = distance[i];
        if (sensorLevel[i] == BCM_SONAR_LEVEL_INVALID)
            invalidMask |= (uint8_t)(1U << i);
    }
    bcmDiagnostics.sonarInvalidMask = invalidMask;
    blind->receivedAt = frame->receivedAt;
    blind->valid = 1U;
}

static void Bcm_BlindSpotStep(BcmBlindSpot *blind, TickType_t now)
{
    uint8_t level = BCM_SONAR_LEVEL_INVALID;
    uint8_t i;
    uint8_t on = 0U;
    TickType_t period;
    TickType_t elapsed;
    bcmDiagnostics.sonarStale = blind->valid == 0U ||
        (TickType_t)(now - blind->receivedAt) >= BCM_TICKS(BCM_CAN_RX_TIMEOUT_MS);
    if (bcmDiagnostics.sonarStale != 0U)
    {
        blind->valid = 0U;
        bcmDiagnostics.sonarInvalidMask = 7U;
    }
    if (bcmDiagnostics.sonarStale == 0U)
    {
        /* One buzzer follows the nearest warning across left, front and right.
         * Only ADAS decides whether the front distance requires braking. */
        for (i = 0U; i < 3U; ++i)
        {
            if (blind->distance[i] <= BCM_SONAR_AUDIBLE_MAX_CM &&
                blind->sensorLevel[i] != BCM_SONAR_LEVEL_INVALID &&
                (level == BCM_SONAR_LEVEL_INVALID || blind->sensorLevel[i] < level))
                level = blind->sensorLevel[i];
        }
    }
    if (level != blind->level)
    {
        blind->level = level;
        blind->phaseAt = now;
    }
    if (level != BCM_SONAR_LEVEL_INVALID)
    {
        static const uint16_t periodMs[] = {
            0U, BCM_SONAR_FAST_PERIOD_MS, BCM_SONAR_SLOW_PERIOD_MS, BCM_SONAR_FAR_PERIOD_MS
        };
        period = BCM_TICKS(periodMs[level]);
        elapsed = (TickType_t)(now - blind->phaseAt);
        blind->phaseAt += (elapsed / period) * period;
        on = (elapsed % period) < BCM_TICKS(BCM_SONAR_BEEP_ON_MS);
    }
    blind->phase = on;
    bcmDiagnostics.blindSpotLevel = level;
    /* PB5 drives an active buzzer. This is its on/off envelope, not audio PWM. */
    Bcm_WriteOutput(BCM_BUZZER_PORT, BCM_BUZZER_PIN, on);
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
  /* USER CODE BEGIN 2 */
  Bcm_WriteOutput(BCM_BRAKE_PORT, BCM_BRAKE_PIN, 0U);
  Bcm_WriteOutput(BCM_LEFT_PORT, BCM_LEFT_PIN, 0U);
  Bcm_WriteOutput(BCM_RIGHT_PORT, BCM_RIGHT_PIN, 0U);
  Bcm_WriteOutput(BCM_BUZZER_PORT, BCM_BUZZER_PIN, 0U);

  /* CubeMX must generate the CAN RX0 IRQ handler and enable it in HAL MSP. */
  if (NVIC_GetEnableIRQ(USB_LP_CAN1_RX0_IRQn) == 0U)
  {
      bcmDiagnostics.startupError = BCM_START_CAN_IRQ_DISABLED;
      Error_Handler();
  }
  HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, BCM_IRQ_PRIORITY, 0U);
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, BCM_IRQ_PRIORITY, 0U);
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, BCM_IRQ_PRIORITY, 0U);
  /* USER CODE END 2 */

  /* Create the mutex(es) */
  /* definition and creation of canTxMutex */
  osMutexDef(canTxMutex);
  canTxMutexHandle = osMutexCreate(osMutex(canTxMutex));

  /* USER CODE BEGIN RTOS_MUTEX */
  bcmDiagnostics.startupError = BCM_START_RTOS_OBJECTS;
  if (canTxMutexHandle == NULL) Error_Handler();
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  bcmBrakeQueue = xQueueCreate(BCM_BRAKE_QUEUE_LENGTH, sizeof(BcmCanFrame));
  bcmSonarQueue = xQueueCreate(1U, sizeof(BcmCanFrame));
  if (bcmBrakeQueue == NULL || bcmSonarQueue == NULL) Error_Handler();
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of BrakeTask */
  osThreadDef(BrakeTask, StartDefaultTask, osPriorityHigh, 0, 256);
  BrakeTaskHandle = osThreadCreate(osThread(BrakeTask), NULL);

  /* definition and creation of TurnHazardTask */
  osThreadDef(TurnHazardTask, StartTask02, osPriorityAboveNormal, 0, 256);
  TurnHazardTaskHandle = osThreadCreate(osThread(TurnHazardTask), NULL);

  /* definition and creation of BlindSpotTask */
  osThreadDef(BlindSpotTask, StartTask03, osPriorityNormal, 0, 256);
  BlindSpotTaskHandle = osThreadCreate(osThread(BlindSpotTask), NULL);

  /* definition and creation of AdasModeTask */
  osThreadDef(AdasModeTask, StartTask04, osPriorityNormal, 0, 256);
  AdasModeTaskHandle = osThreadCreate(osThread(AdasModeTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  if (BrakeTaskHandle == NULL || TurnHazardTaskHandle == NULL ||
      BlindSpotTaskHandle == NULL || AdasModeTaskHandle == NULL)
      Error_Handler();
  /* USER CODE END RTOS_THREADS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      Error_Handler();
  }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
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
  hcan.Init.AutoBusOff = DISABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = ENABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */
  /* Keep CubeMX timing and one-shot transmit. Recover after bus-off.
   * 0x050/0x060 heartbeats always submit the current application state. */
  hcan.Init.AutoBusOff = ENABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK) Error_Handler();
  /* USER CODE END CAN_Init 2 */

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
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : BTN_LEFT_Pin BTN_RIGHT_Pin */
  GPIO_InitStruct.Pin = BTN_LEFT_Pin|BTN_RIGHT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : BTN_HAZARD_Pin */
  GPIO_InitStruct.Pin = BTN_HAZARD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(BTN_HAZARD_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BTN_CC_Pin */
  GPIO_InitStruct.Pin = BTN_CC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(BTN_CC_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BTN_ACC_Pin */
  GPIO_InitStruct.Pin = BTN_ACC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(BTN_ACC_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PA9 */
  GPIO_InitStruct.Pin = GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* Pull-up inputs are active LOW. Both edges are needed to debounce
   * pressing AND releasing, including CC/ACC originally set to RISING. */
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Pin = BTN_LEFT_Pin | BTN_RIGHT_Pin;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = BTN_HAZARD_Pin;
  HAL_GPIO_Init(BTN_HAZARD_GPIO_Port, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = BTN_CC_Pin;
  HAL_GPIO_Init(BTN_CC_GPIO_Port, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = BTN_ACC_Pin;
  HAL_GPIO_Init(BTN_ACC_GPIO_Port, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    BaseType_t wake = pdFALSE;
    uint32_t i;
    if (bcmInterruptsReady == 0U) return;
    for (i = 0U; i < BCM_INPUT_COUNT; ++i)
    {
        if (pin == bcmInputPins[i].pin)
        {
            TaskHandle_t task = i <= BCM_INPUT_HAZARD
                ? (TaskHandle_t)TurnHazardTaskHandle : (TaskHandle_t)AdasModeTaskHandle;
            bcmInputEdges[i].at = xTaskGetTickCountFromISR();
            ++bcmInputEdges[i].sequence;
            (void)xTaskNotifyFromISR(task, BCM_INPUT_EVENT(i), eSetBits, &wake);
            break;
        }
    }
    /* No debounce, GPIO output, CAN transmit or delay in a button ISR. */
    portYIELD_FROM_ISR(wake);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
    BaseType_t wake = pdFALSE;
    uint8_t count;
    if (can != &hcan || bcmInterruptsReady == 0U) return;
    /* The hardware FIFO holds three frames. Bound the work of one callback. */
    for (count = 0U; count < 3U && HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0) != 0U; ++count)
    {
        CAN_RxHeaderTypeDef header;
        BcmCanFrame frame;
        if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, frame.bytes) != HAL_OK)
        {
            ++bcmDiagnostics.canRxErrors;
            break;
        }
        if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.DLC > 8U)
            continue;
        frame.id = (uint16_t)header.StdId;
        frame.length = (uint8_t)header.DLC;
        frame.receivedAt = xTaskGetTickCountFromISR();
        if (frame.id == BCM_CAN_ECM_BRAKE || frame.id == BCM_CAN_ADAS_BRAKE || frame.id == BCM_CAN_DRIVER_INPUT ||
            frame.id == BCM_CAN_ADAS_STATUS || frame.id == BCM_CAN_SPEED)
        {
            if (xQueueSendFromISR(bcmBrakeQueue, &frame, &wake) != pdPASS)
            {
                ++bcmDiagnostics.brakeQueueOverflow;
                bcmBrakeOverflowPending = 1U;
            }
        }
        else if (frame.id == BCM_CAN_SONAR)
        {
            /* A one-element queue keeps the newest distance measurement. */
            (void)xQueueOverwriteFromISR(bcmSonarQueue, &frame, &wake);
        }
    }
    portYIELD_FROM_ISR(wake);
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN 5 */
  BcmBrake brake = {0};
  BcmCanFrame frame;
  uint32_t count;
  (void)argument;

  bcmInterruptsReady = 1U;
  Bcm_CanStart();
  for (;;)
  {
      if (xQueueReceive(bcmBrakeQueue, &frame, BCM_TICKS(BCM_OUTPUT_SERVICE_MS)) == pdPASS)
      {
          Bcm_BrakeAccept(&brake, &frame);
          for (count = 1U; count < BCM_BRAKE_QUEUE_LENGTH; ++count)
          {
              if (xQueueReceive(bcmBrakeQueue, &frame, 0U) != pdPASS) break;
              Bcm_BrakeAccept(&brake, &frame);
          }
      }
      Bcm_BrakeStep(&brake, xTaskGetTickCount());
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartTask02 */
/* USER CODE END Header_StartTask02 */
void StartTask02(void const * argument)
{
  /* USER CODE BEGIN StartTask02 */
  BcmButton left, right, hazard;
  BcmTurn turn = {0};
  BcmPeriodicTx tx = {0};
  TickType_t now = xTaskGetTickCount();
  uint32_t events;
  uint8_t press;
  uint8_t command;
  (void)argument;

  Bcm_ButtonInit(&left, BCM_INPUT_LEFT, now);
  Bcm_ButtonInit(&right, BCM_INPUT_RIGHT, now);
  Bcm_ButtonInit(&hazard, BCM_INPUT_HAZARD, now);
  for (;;)
  {
      now = xTaskGetTickCount();
      (void)Bcm_ButtonStep(&left, now);
      (void)Bcm_ButtonStep(&right, now);
      press = Bcm_ButtonStep(&hazard, now);
      now = xTaskGetTickCount();
      command = Bcm_TurnStep(&turn, left.stable, right.stable, press, now);
      Bcm_SendPeriodic(&tx, BCM_CAN_TURN_STATUS, command, now);
      (void)xTaskNotifyWait(0U, UINT32_MAX, &events, BCM_TICKS(BCM_INPUT_SERVICE_MS));
  }
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/* USER CODE END Header_StartTask03 */
void StartTask03(void const * argument)
{
  /* USER CODE BEGIN StartTask03 */
  BcmBlindSpot blind = {0};
  BcmCanFrame frame;
  (void)argument;

  for (;;)
  {
      if (xQueueReceive(bcmSonarQueue, &frame, BCM_TICKS(BCM_OUTPUT_SERVICE_MS)) == pdPASS)
          Bcm_BlindSpotAccept(&blind, &frame);
      Bcm_BlindSpotStep(&blind, xTaskGetTickCount());
  }
  /* USER CODE END StartTask03 */
}

/* USER CODE BEGIN Header_StartTask04 */
/* USER CODE END Header_StartTask04 */
void StartTask04(void const * argument)
{
  /* USER CODE BEGIN StartTask04 */
  BcmButton cc, acc;
  BcmPeriodicTx tx = {0};
  TickType_t now = xTaskGetTickCount();
  uint32_t events = 0U;
  uint8_t mode = BCM_AEB_DEFAULT_ENABLED != 0U ? BCM_MODE_AEB : 0U;
  uint8_t ccPressed, accPressed;
  (void)argument;

  Bcm_ButtonInit(&cc, BCM_INPUT_CC, now);
  Bcm_ButtonInit(&acc, BCM_INPUT_ACC, now);
  for (;;)
  {
      now = xTaskGetTickCount();
      ccPressed = Bcm_ButtonStep(&cc, now);
      accPressed = Bcm_ButtonStep(&acc, now);
      now = xTaskGetTickCount();
      mode = Bcm_ModeStep(mode, ccPressed, accPressed, cc.stable, acc.stable,
                          (events & BCM_EVENT_BRAKE) != 0U);
      bcmDiagnostics.adasMode = mode;
      Bcm_SendPeriodic(&tx, BCM_CAN_ADAS_MODE, mode, now);
      events = 0U;
      (void)xTaskNotifyWait(0U, UINT32_MAX, &events, BCM_TICKS(BCM_INPUT_SERVICE_MS));
  }
  /* USER CODE END StartTask04 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  bcmInterruptsReady = 0U;
  bcmCanReady = 0U;
  /* Also works if startup failed before MX_GPIO_Init completed. */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  Bcm_WriteOutput(BCM_BRAKE_PORT, BCM_BRAKE_PIN, 0U);
  Bcm_WriteOutput(BCM_LEFT_PORT, BCM_LEFT_PIN, 0U);
  Bcm_WriteOutput(BCM_RIGHT_PORT, BCM_RIGHT_PIN, 0U);
  Bcm_WriteOutput(BCM_BUZZER_PORT, BCM_BUZZER_PIN, 0U);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
  while (1)
  {
  }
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
  (void)file;
  (void)line;
  Error_Handler();
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
