/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : ECM ECU: analog inputs, motor/servo, quadrature encoder and CAN
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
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
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
    uint16_t throttle;
    uint16_t steering;
    uint16_t fuel;
    uint16_t coolant;
    TickType_t updatedAt;
    uint8_t valid;
} EcmAnalog;

typedef struct
{
    float rpm;
    TickType_t updatedAt;
    uint8_t valid;
} EcmEncoder;

typedef struct
{
    TickType_t targetAt;
    TickType_t modeAt;
    uint8_t control;      /* 0 local pedal, 1 ACC, 2 CC, bit 7 inhibits drive. */
    uint8_t speedRequest;
    uint8_t targetValid;
    uint8_t commandLost;
    uint8_t mode;
    uint8_t brake;
    uint8_t brakePulse;
} EcmAdas;

typedef enum
{
    ECM_DRIVE_OFF,
    ECM_DRIVE_FORWARD
} EcmDriveDirection;

enum { ECM_ADC_CHANNELS = 4 };

typedef union
{
    uint32_t words[ECM_ADC_CHANNELS / 2U];
    uint16_t values[ECM_ADC_CHANNELS];
} EcmDmaBuffer;

typedef enum
{
    ECM_START_OK = 0,
    ECM_START_CAN_IRQ_DISABLED,
    ECM_START_RTOS_IRQ_PRIORITY,
    ECM_START_ADC_DMA,
    ECM_START_TIMERS,
    ECM_START_TASKS,
    ECM_START_CAN
} EcmStartupError;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Network settings shared by BCM, ADAS, ECM and Cluster. */
#define ECM_CAN_ADAS_BRAKE        0x010U
#define ECM_CAN_BRAKE_STATUS      0x011U
#define ECM_CAN_ADAS_TARGET       0x020U
#define ECM_DRIVER_FEEDBACK_MS    50U
#define ECM_DRIVER_BRAKE_HOLD_MS  100U
#define ECM_COMMAND_INHIBIT       0x80U
#define ECM_CAN_SPEED_STATUS      0x021U /* Cluster: measured RPM and model km/h. */
#define ECM_CAN_STEERING          0x040U /* Cluster: signed steering position in whole degrees. */
#define ECM_CAN_ADAS_MODE         0x050U
#define ECM_CAN_ENVIRONMENT       0x070U
#define ECM_MODE_CRUISE_MASK      0x03U  /* bit 0 ACC, bit 1 CC, bit 2 AEB */
#define ECM_RPM_PER_BYTE_STEP     10.0f
#define ECM_MODEL_SPEED_MAX_KMH   240U
/* Match ADAS_RPM_AT_MAX_SPEED. This is the model display and control scale. */
#define ECM_MODEL_RPM_AT_MAX_SPEED 270.0f

#define ECM_CONTROL_MS            10U
#define ECM_ADC_PERIOD_MS         10U
#define ECM_ADC_TIMEOUT_MS        4U
#define ECM_INPUT_TIMEOUT_MS      50U
#define ECM_ENCODER_PERIOD_MS     20U
#define ECM_SPEED_FEEDBACK_MS     100U
#define ECM_ENV_FEEDBACK_MS       500U
#define ECM_BRAKE_HEARTBEAT_MS    100U
#define ECM_CAN_RETRY_MS          5U
#define ECM_ADAS_TIMEOUT_MS       500U
#define ECM_BRAKE_RELEASE_MS      25U

#define ECM_ENCODER_COUNTS_REV    1920.0f /* output shaft value from the old project */
#define ECM_ENCODER_SIGN          1.0f
#define ECM_BRAKE_ACTIVE          GPIO_PIN_RESET
#define ECM_BRAKE_PULL            GPIO_PULLUP
#define ECM_MOTOR_FORWARD_PIN     GPIO_PIN_0
#define ECM_MOTOR_REVERSE_PIN     GPIO_PIN_1
#define ECM_MAX_DUTY              1000U    /* permille, initial bench limit */
#define ECM_DUTY_RISE_PER_STEP    20U
#define ECM_CRUISE_KP             2.50f   /* PWM permille per RPM, initial bench gains. */
#define ECM_CRUISE_KI             2.00f   /* PWM permille per RPM-second. */
#define ECM_CRUISE_CAPTURE_KMH    5.0f
#define ECM_CRUISE_STOP_RPM       2.0f
#define ECM_START_KICK_WINDOW_MS  450U    /* Includes the existing 2%/10ms rise ramp. */
#define ECM_START_KICK_HOLD_MS    200U
#define ECM_DUTY_FULL             1000U
#define ECM_MIN_RUN_DUTY          420U    /* ~42% PWM (vu?t ngu?ng ma sát tinh 1.394V) */

#define ECM_ADC_THROTTLE          0U
#define ECM_ADC_STEERING          1U
#define ECM_ADC_FUEL              2U
#define ECM_ADC_COOLANT           3U
#define ECM_THROTTLE_IDLE_ADC     120U
#define ECM_THROTTLE_FULL_ADC     4000U
#define ECM_STEER_LEFT_ADC        0U
#define ECM_STEER_CENTER_ADC      2048U
#define ECM_STEER_RIGHT_ADC       4095U
/* Default scale from the network design. Adjust to measured travel if needed. */
#define ECM_STEER_LEFT_TRAVEL_DEG  45U
#define ECM_STEER_RIGHT_TRAVEL_DEG 45U
#define ECM_STEER_WIRE_LIMIT_DEG   45U
#define ECM_STEER_UNAVAILABLE      0x80U
#define ECM_SERVO_LEFT_US         1000U
#define ECM_SERVO_CENTER_US       1500U
#define ECM_SERVO_RIGHT_US        2000U
#define ECM_FUEL_EMPTY_ADC        0U
#ifndef ECM_FUEL_FULL_ADC
/* Provisional full point: the level sender reached about 50% on the 4095 scale.
 * Set to the settled PA4 ADC count measured with the reservoir full. */
#define ECM_FUEL_FULL_ADC         2048U
#endif
#define ECM_SENSOR_UNAVAILABLE    0xFFU
/* Enter two calibration points for a linear sensor. For an NTC, replace
 * Ecm_CoolantByte with the sensor's calibration curve. */
//#define ECM_COOLANT_CALIBRATED    1
//#define ECM_COOLANT_ADC_LOW        0U
//#define ECM_COOLANT_ADC_HIGH      4095U
//#define ECM_COOLANT_LOW_C          0U
//#define ECM_COOLANT_HIGH_C        125U

#define ECM_COOLANT_CALIBRATED    1      /* B?t bu?c d?i t? 0 -> 1 d? m? khóa Byte 1 */
#define ECM_COOLANT_ADC_LOW       1550U  /* M?c ADC khi ngu?i (~0x26) */
#define ECM_COOLANT_ADC_HIGH      80U    /* M?c ADC khi d?t nóng (~0x02) */
#define ECM_COOLANT_LOW_C         28U    /* Nhi?t d? phòng (°C) */
#define ECM_COOLANT_HIGH_C        100U   /* Nhi?t d? t?i da tuong ?ng (°C) */

#define ECM_TICKS(ms) ((TickType_t)(((uint32_t)(ms) * configTICK_RATE_HZ + 999U) / 1000U))
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

CAN_HandleTypeDef hcan;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

osThreadId defaultTaskHandle;
/* USER CODE BEGIN PV */
static EcmAnalog analogState;
static EcmEncoder encoderState;
static volatile EcmAdas adasState;
static volatile EcmDmaBuffer adcDma;

static TaskHandle_t adcTask;
static TaskHandle_t controlTask;
static TaskHandle_t brakeTxTask;
static volatile uint8_t appInterruptsReady;
static volatile uint8_t adcComplete;
static volatile uint8_t pedalPulse;
static volatile uint8_t brakeStatus;
static volatile uint8_t driverBrakeStatus; /* Physical pedal only, never ADAS feedback. */

/* Writable only by the control task after startup. */
static uint16_t appliedDuty;
static float cruiseIntegral;
static uint8_t cruiseStartKick;
static uint8_t cruiseKickAtDuty;
static TickType_t cruiseKickStartedAt, cruiseKickAtDutyAt;
static volatile EcmStartupError ecmStartupError;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_CAN_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
void StartDefaultTask(void const * argument);

/* USER CODE BEGIN PFP */
static void Ecm_ControlTask(void *argument);
static void Ecm_EncoderTask(void *argument);
static void Ecm_TelemetryTask(void *argument);
static void Ecm_BrakeTxTask(void *argument);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint16_t Ecm_Scale(uint16_t value, uint16_t from, uint16_t to, uint16_t range)
{
    int32_t span = (int32_t)to - from;
    int32_t offset = (int32_t)value - from;

    if (span < 0)
    {
        span = -span;
        offset = -offset;
    }
    if (offset <= 0 || span == 0) return 0U;
    if (offset >= span) return range;
    return (uint16_t)((offset * range + span / 2) / span);
}

/* Same median for ADC and signed encoder samples. One isolated spike is rejected. */
static float Ecm_Median3(float a, float b, float c)
{
    if (a > b) { float swap = a; a = b; b = swap; }
    if (c <= a) return a;
    return c < b ? c : b;
}

static uint8_t Ecm_BrakePressed(void)
{
    return HAL_GPIO_ReadPin(BRAKE_SW_GPIO_Port, BRAKE_SW_Pin) == ECM_BRAKE_ACTIVE;
}

static void Ecm_MotorDrive(EcmDriveDirection direction, uint16_t duty)
{
    uint32_t pwmCounts = __HAL_TIM_GET_AUTORELOAD(&htim3) + 1U;

    if (direction != ECM_DRIVE_FORWARD || duty == 0U)
    {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
        HAL_GPIO_WritePin(GPIOB, ECM_MOTOR_FORWARD_PIN | ECM_MOTOR_REVERSE_PIN,
                          GPIO_PIN_RESET);
        appliedDuty = 0U;
        return;
    }

    if (duty > ECM_MAX_DUTY) duty = ECM_MAX_DUTY;
    HAL_GPIO_WritePin(GPIOB, ECM_MOTOR_REVERSE_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, ECM_MOTOR_FORWARD_PIN, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1,
                          (pwmCounts * duty + ECM_DUTY_FULL / 2U) / ECM_DUTY_FULL);
    appliedDuty = duty;
}

static void Ecm_UpdateSteering(const EcmAnalog *input)
{
    uint16_t pulse = ECM_SERVO_CENTER_US;

    if (input->valid != 0U)
    {
        if (input->steering < ECM_STEER_CENTER_ADC)
        {
            pulse -= Ecm_Scale(input->steering, ECM_STEER_CENTER_ADC, ECM_STEER_LEFT_ADC,
                               ECM_SERVO_CENTER_US - ECM_SERVO_LEFT_US);
        }
        else
        {
            pulse += Ecm_Scale(input->steering, ECM_STEER_CENTER_ADC, ECM_STEER_RIGHT_ADC,
                               ECM_SERVO_RIGHT_US - ECM_SERVO_CENTER_US);
        }
    }

    /* The generated TIM1 prescaler gives one count per microsecond. */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse);
}

static void Ecm_CanFilterPair(uint32_t bank, uint16_t firstId, uint16_t secondId)
{
    CAN_FilterTypeDef filter = {0};

    /* 32-bit list: each comparison includes IDE and RTR, both zero. */
    filter.FilterBank = bank;
    filter.FilterMode = CAN_FILTERMODE_IDLIST;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = (uint16_t)(firstId << 5);
    filter.FilterMaskIdHigh = (uint16_t)(secondId << 5);
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = CAN_FILTER_ENABLE;
    if (HAL_CAN_ConfigFilter(&hcan, &filter) != HAL_OK) Error_Handler();
}

static void Ecm_CanStart(void)
{
    ecmStartupError = ECM_START_CAN;
    Ecm_CanFilterPair(0U, ECM_CAN_ADAS_BRAKE, ECM_CAN_ADAS_TARGET);
    Ecm_CanFilterPair(1U, ECM_CAN_ADAS_MODE, ECM_CAN_ADAS_MODE);

    if (HAL_CAN_Start(&hcan) != HAL_OK ||
        HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        Error_Handler();
    }
    ecmStartupError = ECM_START_OK;
}

static uint8_t Ecm_CanSend(uint16_t id, uint8_t length, const uint8_t *bytes)
{
    CAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {0};
    uint32_t mailbox;
    uint8_t sent = 0U;
    uint8_t index;

    header.StdId = id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = length;
    for (index = 0U; index < length; ++index) data[index] = bytes[index];

    /* Keep mailbox selection and submission atomic across both TX tasks. */
    taskENTER_CRITICAL();
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) != 0U)
    {
        sent = HAL_CAN_AddTxMessage(&hcan, &header, data, &mailbox) == HAL_OK;
    }
    taskEXIT_CRITICAL();
    return sent;
}

static void Ecm_AcceptAdasFrame(const CAN_RxHeaderTypeDef *header, const uint8_t *bytes)
{
    if (header->IDE != CAN_ID_STD || header->RTR != CAN_RTR_DATA) return;
    TickType_t now = xTaskGetTickCountFromISR();

    switch (header->StdId)
    {
        case ECM_CAN_ADAS_BRAKE:
            /* A malformed frame or a silent sender cannot release an asserted brake. */
            if (header->DLC == 1U && bytes[0] <= 1U)
            {
                adasState.brake = bytes[0];
                if (adasState.brake != 0U) adasState.brakePulse = 1U;
            }
            break;

        case ECM_CAN_ADAS_TARGET:
            if (header->DLC == 3U && bytes[1] <= ECM_MODEL_SPEED_MAX_KMH &&
                (bytes[2] == 0U || bytes[2] == 1U || bytes[2] == 2U ||
                 bytes[2] == 0x80U || bytes[2] == 0x81U || bytes[2] == 0x82U))
            {
                uint8_t selected = bytes[2] & ECM_MODE_CRUISE_MASK;
                if ((adasState.control & ECM_MODE_CRUISE_MASK) && adasState.targetValid &&
                    (TickType_t)(now - adasState.targetAt) >= ECM_TICKS(ECM_ADAS_TIMEOUT_MS))
                    adasState.commandLost = 1U;
                /* Ignore a delayed ACC/CC command after the driver selected OFF
                 * or a different mode. The next periodic 020 can authorize it. */
                if (selected != 0U &&
                    (adasState.commandLost || selected != (adasState.mode & ECM_MODE_CRUISE_MASK) ||
                     (TickType_t)(now - adasState.modeAt) >= ECM_TICKS(ECM_ADAS_TIMEOUT_MS))) break;
                if ((bytes[2] == 0U || (bytes[2] & ECM_COMMAND_INHIBIT)) &&
                    (bytes[0] != 0U || bytes[1] != 0U)) break;
                adasState.control = bytes[2];
                if (bytes[2] == 0U) adasState.commandLost = 0U;
                adasState.speedRequest = bytes[1];
                adasState.targetAt = now;
                adasState.targetValid = 1U;
            }
            break;

        case ECM_CAN_ADAS_MODE:
            if (header->DLC == 1U && (bytes[0] & 0xF8U) == 0U && (bytes[0] & 3U) != 3U)
            {
                if ((adasState.control & ECM_MODE_CRUISE_MASK) &&
                    (TickType_t)(now - adasState.modeAt) >= ECM_TICKS(ECM_ADAS_TIMEOUT_MS))
                    adasState.commandLost = 1U;
                adasState.mode = bytes[0];
                adasState.modeAt = now;
                if (!(bytes[0] & ECM_MODE_CRUISE_MASK)) adasState.commandLost = 0U;
                if (!(bytes[0] & ECM_MODE_CRUISE_MASK) &&
                    (adasState.control & ECM_MODE_CRUISE_MASK))
                {
                    /* OFF returns the pedal immediately. Global AEB inhibit and
                     * the independent 010 brake latch still take precedence. */
                    adasState.control = 0U;
                    adasState.targetValid = 0U;
                    adasState.commandLost = 0U;
                }
            }
            break;

        default:
            break;
    }
}

static float Ecm_ClampFloat(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static uint16_t Ecm_PedalDuty(const EcmAnalog *input)
{
    if (!input->valid || input->throttle <= ECM_THROTTLE_IDLE_ADC) return 0U;
    return ECM_MIN_RUN_DUTY + Ecm_Scale(input->throttle, ECM_THROTTLE_IDLE_ADC,
                                       ECM_THROTTLE_FULL_ADC, ECM_MAX_DUTY - ECM_MIN_RUN_DUTY);
}

static void Ecm_SeedCruiseIntegral(uint8_t requestKmh, float actualRpm)
{
    float magnitude = actualRpm < 0.0f ? -actualRpm : actualRpm;
    float actualKmh = magnitude * ECM_MODEL_SPEED_MAX_KMH / ECM_MODEL_RPM_AT_MAX_SPEED;
    float error = requestKmh * ECM_MODEL_RPM_AT_MAX_SPEED / ECM_MODEL_SPEED_MAX_KMH - magnitude;
    float difference = actualKmh - requestKmh;
    if (difference < 0.0f) difference = -difference;
    /* Capture CC from its running PWM. A lower ACC target must first coast
     * instead of preserving the driver's former, faster duty. */
    cruiseIntegral = difference <= ECM_CRUISE_CAPTURE_KMH
        ? Ecm_ClampFloat((float)appliedDuty - (float)requestKmh * ECM_MAX_DUTY / ECM_MODEL_SPEED_MAX_KMH
                         - ECM_CRUISE_KP * error, -(float)ECM_MAX_DUTY, (float)ECM_MAX_DUTY)
        : 0.0f;
}

static uint16_t Ecm_CruiseDuty(uint8_t requestKmh, float actualRpm, TickType_t elapsed)
{
    float magnitude = actualRpm < 0.0f ? -actualRpm : actualRpm;
    float error = requestKmh * ECM_MODEL_RPM_AT_MAX_SPEED / ECM_MODEL_SPEED_MAX_KMH - magnitude;
    float feedForward = (float)requestKmh * ECM_MAX_DUTY / ECM_MODEL_SPEED_MAX_KMH;
    float proportional = ECM_CRUISE_KP * error;
    float output = feedForward + proportional + cruiseIntegral;
    TickType_t now = xTaskGetTickCount();
    if (!requestKmh) { cruiseStartKick = 0U; cruiseIntegral = 0.0f; return 0U; }
    if (cruiseStartKick) {
        if (!cruiseKickAtDuty && appliedDuty >= ECM_MIN_RUN_DUTY) {
            cruiseKickAtDuty = 1U;
            cruiseKickAtDutyAt = now;
        }
        if ((TickType_t)(now - cruiseKickStartedAt) < ECM_TICKS(ECM_START_KICK_WINDOW_MS) &&
            (!cruiseKickAtDuty || (TickType_t)(now - cruiseKickAtDutyAt) < ECM_TICKS(ECM_START_KICK_HOLD_MS)))
            return ECM_MIN_RUN_DUTY;
        cruiseStartKick = 0U;
        Ecm_SeedCruiseIntegral(requestKmh, actualRpm);
        output = feedForward + proportional + cruiseIntegral;
    }
    if ((output > 0.0f && output < ECM_MAX_DUTY) ||
        (output <= 0.0f && error > 0.0f) || (output >= ECM_MAX_DUTY && error < 0.0f)) {
        cruiseIntegral = Ecm_ClampFloat(cruiseIntegral + ECM_CRUISE_KI * error *
            (float)elapsed / (float)configTICK_RATE_HZ, -(float)ECM_MAX_DUTY, (float)ECM_MAX_DUTY);
    }
    /* Once moving, the speed controller can use PWM below the starting duty.
     * This allows the 30/50 km/h bench targets to regulate at low shaft RPM. */
    return (uint16_t)(Ecm_ClampFloat(feedForward + proportional + cruiseIntegral,
                                   0.0f, (float)ECM_MAX_DUTY) + 0.5f);
}

/* A single 020 selects local ADC or the ADAS speed target. 051 is display only. */
static uint8_t Ecm_AdasAuthority(const EcmAdas *adas, TickType_t now)
{
    uint8_t selected = adas->control & ECM_MODE_CRUISE_MASK;
    if (adas->control & ECM_COMMAND_INHIBIT) return 2U;
    if (!selected) return 0U;
    /* Loss of an active command coasts the motor. It must never hand an
     * unattended motor back to a previously held physical throttle. */
    if (adas->commandLost || !adas->targetValid ||
        (TickType_t)(now - adas->targetAt) >= ECM_TICKS(ECM_ADAS_TIMEOUT_MS) ||
        (TickType_t)(now - adas->modeAt) >= ECM_TICKS(ECM_ADAS_TIMEOUT_MS) ||
        selected != (adas->mode & ECM_MODE_CRUISE_MASK)) return 2U;
    return 1U;
}

static uint8_t Ecm_DriveTarget(const EcmAdas *adas)
{
    return adas->speedRequest;
}

static void Ecm_BeginCruise(uint8_t requestKmh, float actualRpm)
{
    float magnitude = actualRpm < 0.0f ? -actualRpm : actualRpm;
    Ecm_SeedCruiseIntegral(requestKmh, actualRpm);
    cruiseStartKick = requestKmh != 0U && magnitude <= ECM_CRUISE_STOP_RPM;
    cruiseKickStartedAt = xTaskGetTickCount();
    cruiseKickAtDuty = 0U;
}

static void Ecm_ControlTask(void *argument)
{
    TickType_t lastControl;
    TickType_t lastBrake = 0U;
    TickType_t rawBrakeAt = 0U;
    uint8_t rawBrakeHeld = 0U;
    uint8_t brakeHeld = 0U;
    uint8_t previousCruiseControl = 0U;
    uint8_t cruiseHandoverPending = 0U;
    uint8_t previousCruiseTarget = 0U;
    (void)argument;

    appInterruptsReady = 1U;
    Ecm_CanStart();
    lastControl = xTaskGetTickCount();
    for (;;)
    {
        EcmAnalog input;
        EcmEncoder speed;
        EcmAdas adas;
        TickType_t now;
        TickType_t elapsed;
        uint16_t desired;
        uint8_t pedal;
        uint8_t stoppedByInput;
        uint8_t cruise, authority;

        taskENTER_CRITICAL();
        input = analogState;
        speed = encoderState;
        adas = adasState;
        adasState.brakePulse = 0U;
        pedal = pedalPulse;
        pedalPulse = 0U;
        taskEXIT_CRITICAL();

        now = xTaskGetTickCount();
        elapsed = (TickType_t)(now - lastControl);
        if ((TickType_t)(now - input.updatedAt) >= ECM_TICKS(ECM_INPUT_TIMEOUT_MS))
            input.valid = 0U;
        if ((TickType_t)(now - speed.updatedAt) >= ECM_TICKS(ECM_INPUT_TIMEOUT_MS))
            speed.valid = 0U;

        /* Latch even a brief physical press for the CAN consumers. */
        if (pedal != 0U || Ecm_BrakePressed() != 0U)
        {
            rawBrakeHeld = 1U;
            rawBrakeAt = now;
        }
        else if ((TickType_t)(now - rawBrakeAt) >= ECM_TICKS(ECM_DRIVER_BRAKE_HOLD_MS))
            rawBrakeHeld = 0U;
        if (driverBrakeStatus != rawBrakeHeld)
        {
            driverBrakeStatus = rawBrakeHeld;
            xTaskNotifyGive(brakeTxTask);
        }
        if (pedal != 0U || Ecm_BrakePressed() != 0U || adas.brake != 0U || adas.brakePulse != 0U)
        {
            brakeHeld = 1U;
            lastBrake = now;
        }
        else if ((TickType_t)(now - lastBrake) >= ECM_TICKS(ECM_BRAKE_RELEASE_MS))
        {
            brakeHeld = 0U;
        }
        if (brakeStatus != brakeHeld)
        {
            brakeStatus = brakeHeld;
            xTaskNotifyGive(brakeTxTask);
        }

        authority = Ecm_AdasAuthority(&adas, now);
        cruise = authority == 1U;
        if (cruise && (adas.control != previousCruiseControl ||
                       (!previousCruiseTarget && Ecm_DriveTarget(&adas))))
            cruiseHandoverPending = 1U;
        else if (!cruise) {
            cruiseHandoverPending = 0U;
            cruiseIntegral = 0.0f;
            cruiseStartKick = 0U;
        }
        previousCruiseTarget = cruise ? Ecm_DriveTarget(&adas) : 0U;
        previousCruiseControl = cruise ? adas.control : 0U;
        stoppedByInput = brakeHeld != 0U || input.valid == 0U || authority == 2U ||
                         (cruise != 0U && speed.valid == 0U);

        if (stoppedByInput != 0U)
        {
            cruiseIntegral = 0.0f;
            cruiseStartKick = 0U;
            Ecm_MotorDrive(ECM_DRIVE_OFF, 0U);
        }
        else if (cruiseHandoverPending)
        {
            /* STOP release may arrive before the short brake-release hold ends.
             * Consume the handover only when propulsion is actually allowed. */
            Ecm_BeginCruise(Ecm_DriveTarget(&adas), speed.rpm);
            cruiseHandoverPending = 0U;
        }

        if (elapsed >= ECM_TICKS(ECM_CONTROL_MS))
        {
            lastControl = now;
            Ecm_UpdateSteering(&input);
            if (stoppedByInput == 0U)
            {
                EcmAdas latest;
                uint8_t latestAuthority;
                if (cruise != 0U)
                {
                    desired = Ecm_CruiseDuty(Ecm_DriveTarget(&adas), speed.rpm, elapsed);
                }
                else desired = Ecm_PedalDuty(&input);
                if (desired > appliedDuty + ECM_DUTY_RISE_PER_STEP)
                    desired = (uint16_t)(appliedDuty + ECM_DUTY_RISE_PER_STEP);
                /* Recheck urgent input after calculating the duty. A CAN or GPIO
                 * interrupt may have occurred while the control snapshot was in use. */
                taskENTER_CRITICAL();
                latest = adasState;
                latestAuthority = Ecm_AdasAuthority(&latest, xTaskGetTickCount());
                if (pedalPulse != 0U || Ecm_BrakePressed() != 0U ||
                    latest.brake || latest.brakePulse || latestAuthority != authority ||
                    (cruise && latest.control != adas.control))
                {
                    cruiseStartKick = 0U;
                    Ecm_MotorDrive(ECM_DRIVE_OFF, 0U);
                }
                else
                {
                    if (cruise && Ecm_DriveTarget(&latest) == 0U) {
                        desired = 0U;
                        cruiseStartKick = 0U;
                        cruiseIntegral = 0.0f;
                    }
                    else if (cruise && Ecm_DriveTarget(&latest) < Ecm_DriveTarget(&adas) &&
                        desired > appliedDuty) desired = appliedDuty;
                    Ecm_MotorDrive(ECM_DRIVE_FORWARD, desired);
                }
                taskEXIT_CRITICAL();
            }
        }

        elapsed = (TickType_t)(xTaskGetTickCount() - lastControl);
        if (elapsed < ECM_TICKS(ECM_CONTROL_MS))
            (void)ulTaskNotifyTake(pdTRUE, ECM_TICKS(ECM_CONTROL_MS) - elapsed);
    }
}

static void Ecm_EncoderTask(void *argument)
{
    TickType_t wake = xTaskGetTickCount();
    TickType_t lastSample = wake;
    uint16_t previous = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    float olderRpm = 0.0f, previousRpm = 0.0f;
    uint8_t historyValid = 0U;
    (void)argument;

    for (;;)
    {
        EcmEncoder sample;
        TickType_t now;
        TickType_t elapsed;
        uint16_t count;
        uint16_t wrapped;
        int32_t delta;

        vTaskDelayUntil(&wake, ECM_TICKS(ECM_ENCODER_PERIOD_MS));
        now = xTaskGetTickCount();
        elapsed = (TickType_t)(now - lastSample);
        if (elapsed == 0U) continue;

        count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
        wrapped = (uint16_t)(count - previous);
        delta = wrapped < 32768U ? (int32_t)wrapped : (int32_t)wrapped - 65536;
        previous = count;
        lastSample = now;

        sample.rpm = (float)delta * ECM_ENCODER_SIGN * 60.0f * (float)configTICK_RATE_HZ /
                     (ECM_ENCODER_COUNTS_REV * (float)elapsed);
        sample.updatedAt = now;
        sample.valid = elapsed < ECM_TICKS(ECM_INPUT_TIMEOUT_MS);
        if (sample.valid)
        {
            float raw = sample.rpm;
            if (historyValid) sample.rpm = Ecm_Median3(olderRpm, previousRpm, raw);
            olderRpm = historyValid ? previousRpm : raw;
            previousRpm = raw;
        }
        historyValid = sample.valid;

        taskENTER_CRITICAL();
        encoderState = sample;
        taskEXIT_CRITICAL();
    }
}

static uint8_t Ecm_CoolantByte(uint16_t raw)
{
#if ECM_COOLANT_CALIBRATED
    return (uint8_t)(ECM_COOLANT_LOW_C +
                     Ecm_Scale(raw, ECM_COOLANT_ADC_LOW, ECM_COOLANT_ADC_HIGH,
                               ECM_COOLANT_HIGH_C - ECM_COOLANT_LOW_C));
#else
    (void)raw;
    return ECM_SENSOR_UNAVAILABLE;
#endif
}

static void Ecm_EncodeSpeed(float rpm, uint8_t payload[2])
{
    const float magnitude = rpm < 0.0f ? -rpm : rpm;
    const float modelKmh = magnitude * ECM_MODEL_SPEED_MAX_KMH / ECM_MODEL_RPM_AT_MAX_SPEED;

    payload[0] = (uint8_t)(Ecm_ClampFloat(magnitude / ECM_RPM_PER_BYTE_STEP, 0.0f, 255.0f) + 0.5f);
    payload[1] = (uint8_t)(Ecm_ClampFloat(modelKmh, 0.0f, (float)ECM_MODEL_SPEED_MAX_KMH) + 0.5f);
}

static uint8_t Ecm_SteeringByte(uint16_t adc)
{
    int16_t angle;
    if (adc < ECM_STEER_CENTER_ADC)
    {
        angle = -(int16_t)Ecm_Scale(adc, ECM_STEER_CENTER_ADC,
                                    ECM_STEER_LEFT_ADC, ECM_STEER_LEFT_TRAVEL_DEG);
    }
    else
    {
        angle = (int16_t)Ecm_Scale(adc, ECM_STEER_CENTER_ADC,
                                   ECM_STEER_RIGHT_ADC, ECM_STEER_RIGHT_TRAVEL_DEG);
    }
    if (angle < -(int16_t)ECM_STEER_WIRE_LIMIT_DEG) angle = -(int16_t)ECM_STEER_WIRE_LIMIT_DEG;
    if (angle >  (int16_t)ECM_STEER_WIRE_LIMIT_DEG) angle =  (int16_t)ECM_STEER_WIRE_LIMIT_DEG;
    return (uint8_t)angle;
}

static void Ecm_CanSendTelemetry(uint16_t id, uint8_t length, const uint8_t *bytes)
{
    if (!Ecm_CanSend(id, length, bytes))
    {
        /* Give the shared mailboxes time to drain. Brake TX remains higher priority. */
        vTaskDelay(ECM_TICKS(ECM_CAN_RETRY_MS));
        (void)Ecm_CanSend(id, length, bytes);
    }
}

static void Ecm_TelemetryTask(void *argument)
{
    TickType_t wake = xTaskGetTickCount();
    TickType_t lastEnv = wake - ECM_TICKS(ECM_ENV_FEEDBACK_MS);
    (void)argument;

    for (;;)
    {
        EcmAnalog input;
        TickType_t now;
        uint8_t frame[2], steering;
        uint8_t analogFresh;

        taskENTER_CRITICAL();
        input = analogState;
        now = xTaskGetTickCount();
        taskEXIT_CRITICAL();
        analogFresh = input.valid != 0U &&
                      (TickType_t)(now - input.updatedAt) < ECM_TICKS(ECM_INPUT_TIMEOUT_MS);

        steering = analogFresh ? Ecm_SteeringByte(input.steering) : ECM_STEER_UNAVAILABLE;
        Ecm_CanSendTelemetry(ECM_CAN_STEERING, 1U, &steering);

        if ((TickType_t)(now - lastEnv) >= ECM_TICKS(ECM_ENV_FEEDBACK_MS))
        {
            lastEnv = now;
            frame[0] = ECM_SENSOR_UNAVAILABLE;
            frame[1] = ECM_SENSOR_UNAVAILABLE;
            if (analogFresh)
            {
                frame[0] = (uint8_t)Ecm_Scale(input.fuel, ECM_FUEL_EMPTY_ADC, ECM_FUEL_FULL_ADC, 100U);
                frame[1] = Ecm_CoolantByte(input.coolant);
            }
            Ecm_CanSendTelemetry(ECM_CAN_ENVIRONMENT, sizeof(frame), frame);
        }

        vTaskDelayUntil(&wake, ECM_TICKS(ECM_SPEED_FEEDBACK_MS));
    }
}

static void Ecm_BrakeTxTask(void *argument)
{
    (void)argument;
    for (;;)
    {
        EcmAnalog input;
        EcmEncoder speed;
        uint8_t feedback[8], brake, ok;
        uint16_t duty;
        TickType_t now;
        taskENTER_CRITICAL();
        input = analogState;
        speed = encoderState;
        feedback[3] = driverBrakeStatus;
        brake = brakeStatus;
        duty = appliedDuty;
        taskEXIT_CRITICAL();
        now = xTaskGetTickCount();
        feedback[0] = feedback[1] = ECM_SENSOR_UNAVAILABLE;
        if (speed.valid && (TickType_t)(now - speed.updatedAt) < ECM_TICKS(ECM_INPUT_TIMEOUT_MS))
            Ecm_EncodeSpeed(speed.rpm, feedback);
        feedback[2] = input.valid &&
            (TickType_t)(now - input.updatedAt) < ECM_TICKS(ECM_INPUT_TIMEOUT_MS)
            ? (uint8_t)Ecm_Scale(input.throttle, ECM_THROTTLE_IDLE_ADC, ECM_THROTTLE_FULL_ADC, 100U)
            : ECM_SENSOR_UNAVAILABLE;
        feedback[4] = feedback[5] = feedback[7] = ECM_SENSOR_UNAVAILABLE;
        if (feedback[2] != ECM_SENSOR_UNAVAILABLE) {
            feedback[4] = (uint8_t)input.throttle;
            feedback[5] = (uint8_t)(input.throttle >> 8);
            feedback[7] = (uint8_t)((Ecm_PedalDuty(&input) + 5U) / 10U);
        }
        feedback[6] = (uint8_t)((duty + 5U) / 10U);
        /* 021 carries filtered ADC counts for the >50-count HOLD gesture,
         * applied PWM and pedal demand for the CC cancellation margin.
         * Physical brake remains available during ADC/encoder faults. */
        ok = Ecm_CanSend(ECM_CAN_BRAKE_STATUS, 1U, &brake);
        if (!Ecm_CanSend(ECM_CAN_SPEED_STATUS, sizeof(feedback), feedback)) ok = 0U;
        (void)ulTaskNotifyTake(pdTRUE, ECM_TICKS(ok ? ECM_DRIVER_FEEDBACK_MS : ECM_CAN_RETRY_MS));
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
  GPIO_InitTypeDef brakeInput = {0};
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
  MX_DMA_Init();
  MX_CAN_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  Ecm_MotorDrive(ECM_DRIVE_OFF, 0U);
  brakeInput.Pin = BRAKE_SW_Pin;
  brakeInput.Mode = GPIO_MODE_IT_RISING_FALLING;
  brakeInput.Pull = ECM_BRAKE_PULL;
  HAL_GPIO_Init(BRAKE_SW_GPIO_Port, &brakeInput);
  pedalPulse = Ecm_BrakePressed();

  /* The old generated ARR is 999. Use the complete 16-bit quadrature counter
   * so software can unfold reverse and forward wraps while sampling RPM. */
  __HAL_TIM_SET_AUTORELOAD(&htim2, UINT16_MAX);
  __HAL_TIM_SET_COUNTER(&htim2, 0U);

  if (NVIC_GetEnableIRQ(USB_LP_CAN1_RX0_IRQn) == 0U)
  {
    ecmStartupError = ECM_START_CAN_IRQ_DISABLED;
    Error_Handler();
  }
#if defined(configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY)
  if (NVIC_GetPriority(USB_LP_CAN1_RX0_IRQn) < configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY ||
      NVIC_GetPriority(EXTI15_10_IRQn) < configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY ||
      NVIC_GetPriority(DMA1_Channel1_IRQn) < configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY)
  {
    ecmStartupError = ECM_START_RTOS_IRQ_PRIORITY;
    Error_Handler();
  }
#endif
  if (hadc1.DMA_Handle == NULL || hadc1.DMA_Handle->Init.Mode != DMA_NORMAL ||
      hadc1.DMA_Handle->Init.PeriphDataAlignment != DMA_PDATAALIGN_HALFWORD ||
      hadc1.DMA_Handle->Init.MemDataAlignment != DMA_MDATAALIGN_HALFWORD ||
      hadc1.DMA_Handle->Init.MemInc != DMA_MINC_ENABLE ||
      HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
  {
    ecmStartupError = ECM_START_ADC_DMA;
    Error_Handler();
  }
  if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK)
  {
    ecmStartupError = ECM_START_TIMERS;
    Error_Handler();
  }
  /* USER CODE END 2 */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 256);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* Reuse CubeMX's defaultTask for the ADC worker. Four additional tasks
   * bring the total to five application tasks. */
  adcTask = (TaskHandle_t)defaultTaskHandle;
  if (adcTask == NULL ||
      xTaskCreate(Ecm_ControlTask, "ECM Control", 192U, NULL,
                  tskIDLE_PRIORITY + 4U, &controlTask) != pdPASS ||
      xTaskCreate(Ecm_EncoderTask, "ECM Encoder", 128U, NULL,
                  tskIDLE_PRIORITY + 2U, NULL) != pdPASS ||
      xTaskCreate(Ecm_TelemetryTask, "ECM Telemetry", 160U, NULL,
                  tskIDLE_PRIORITY + 1U, NULL) != pdPASS ||
      xTaskCreate(Ecm_BrakeTxTask, "ECM Brake TX", 128U, NULL,
                  tskIDLE_PRIORITY + 3U, &brakeTxTask) != pdPASS)
  {
    ecmStartupError = ECM_START_TASKS;
    Error_Handler();
  }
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 4;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_71CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  hcan.Init.AutoRetransmission = DISABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */

  /* USER CODE END CAN_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 19999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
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
  TIM_OC_InitTypeDef sConfigOC = {0};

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
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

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
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : BRAKE_SW_Pin */
  GPIO_InitStruct.Pin = BRAKE_SW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BRAKE_SW_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    BaseType_t wake = pdFALSE;

    if (pin != BRAKE_SW_Pin) return;

    if (Ecm_BrakePressed() != 0U) pedalPulse = 1U;
    if (appInterruptsReady != 0U) vTaskNotifyGiveFromISR(controlTask, &wake);
    portYIELD_FROM_ISR(wake);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
    BaseType_t wake = pdFALSE;
    uint8_t count;

    if (can != &hcan) return;

    for (count = 0U; count < 3U && HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0) != 0U; ++count)
    {
        CAN_RxHeaderTypeDef header;
        uint8_t data[8];

        if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, data) != HAL_OK) break;
        Ecm_AcceptAdasFrame(&header, data);
    }

    vTaskNotifyGiveFromISR(controlTask, &wake);
    portYIELD_FROM_ISR(wake);
}

/* Completion/error hooks dispatched by the generated DMA1_Channel1 IRQ. */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc)
{
    BaseType_t wake = pdFALSE;

    if (adc == &hadc1 && adcTask != NULL)
    {
        adcComplete = 1U;
        vTaskNotifyGiveFromISR(adcTask, &wake);
        portYIELD_FROM_ISR(wake);
    }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc)
{
    BaseType_t wake = pdFALSE;

    if (adc == &hadc1 && adcTask != NULL)
    {
        adcComplete = 0U;
        vTaskNotifyGiveFromISR(adcTask, &wake);
        portYIELD_FROM_ISR(wake);
    }
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN 5 */
  TickType_t wake = xTaskGetTickCount();
  EcmAnalog input = {0};
  uint16_t olderThrottle = 0U, previousThrottle = 0U;
  uint32_t fuelSum = 0U, coolantSum = 0U;
  (void)argument;

  for (;;)
  {
    (void)ulTaskNotifyTake(pdTRUE, 0U);
    adcComplete = 0U;
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adcDma.words, ECM_ADC_CHANNELS) == HAL_OK &&
        ulTaskNotifyTake(pdTRUE, ECM_TICKS(ECM_ADC_TIMEOUT_MS)) != 0U &&
        adcComplete != 0U)
    {
      TickType_t now = xTaskGetTickCount();
      uint16_t throttle = adcDma.values[ECM_ADC_THROTTLE];
      uint16_t fuel = adcDma.values[ECM_ADC_FUEL];
      uint16_t coolant = adcDma.values[ECM_ADC_COOLANT];
      if (!input.valid || (TickType_t)(now - input.updatedAt) >= ECM_TICKS(ECM_INPUT_TIMEOUT_MS))
      {
        olderThrottle = previousThrottle = throttle;
        fuelSum = 8U * fuel;
        coolantSum = 8U * coolant;
      }
      input.throttle = (uint16_t)Ecm_Median3(olderThrottle, previousThrottle, throttle);
      olderThrottle = previousThrottle;
      previousThrottle = throttle;
      input.steering = adcDma.values[ECM_ADC_STEERING];
      fuelSum = fuelSum - (fuelSum + 4U) / 8U + fuel;
      coolantSum = coolantSum - (coolantSum + 4U) / 8U + coolant;
      input.fuel = (uint16_t)((fuelSum + 4U) / 8U);
      input.coolant = (uint16_t)((coolantSum + 4U) / 8U);
      input.updatedAt = now;
      input.valid = 1U;
      taskENTER_CRITICAL();
      analogState = input;
      taskEXIT_CRITICAL();
    }
    else
    {
      (void)HAL_ADC_Stop_DMA(&hadc1);
      /* A missed conversion must not publish four zeros or refresh the last sample.
       * Every consumer independently enforces the original 50 ms age limit. */
    }
    vTaskDelayUntil(&wake, ECM_TICKS(ECM_ADC_PERIOD_MS));
  }
  /* USER CODE END 5 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  if (htim3.Instance == TIM3) Ecm_MotorDrive(ECM_DRIVE_OFF, 0U);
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
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
