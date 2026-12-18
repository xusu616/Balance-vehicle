#include "motor_test.h"
#include "motor.h"
#include "encoder.h"
#include "mpu6050.h"
#include "balance.h"
#include "angle_trial.h"
#include "bluetooth.h"
#include "remote_control.h"
#include "tim.h"
#include "usart.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define TEST_PULSE_MS        400U
#define LONG_PULSE_MS       5000U /* a/A (Left) & t/T (Right): 5s run */
#define BOTH_PULSE_MS       3000U /* b/B (Both wheels): 3s run */
#define TEST_REST_MS        1000U
#define HEARTBEAT_MS        1000U
#define IMU_PERIOD_MS        100U /* 'i' stream rate: 10 Hz */
#define IMU_CAL_SAMPLES      200U
#define PD_REPORT_PERIOD_MS  100U

typedef enum {
    TARGET_LEFT = 0,
    TARGET_RIGHT = 1,
    TARGET_BOTH = 2
} TestTarget;

static uint16_t test_duty = 250U; /* Default 25% duty cycle */
static uint8_t running;
static uint32_t started_at;
static uint32_t active_pulse_ms = TEST_PULSE_MS;
static uint32_t stopped_at;
static uint32_t last_heartbeat_at;
static int32_t pulse_start_enc_r;
static int32_t pulse_start_enc_l;
static uint8_t imu_stream;
static uint8_t imu_ready;
static uint32_t imu_last_ms;
typedef enum { PREVIEW_OFF, PREVIEW_PD, PREVIEW_SPEED, PD_TRIAL } BalanceMode;
static BalanceMode balance_mode;
static TrialHold trial_hold;
static float hold_value;
static uint8_t trial_request;
static void StartBalancePreview(BalanceMode mode);
static uint8_t encoders_ready, measuring_forward;
static uint16_t forward_start[2];
static uint32_t balance_report_ms;
static RemoteControl remote;
static uint32_t remote_period_ms;
static int16_t remote_applied_left, remote_applied_right;

static void UartPrint(const char *msg)
{
    (void)HAL_UART_Transmit(&huart2, (const uint8_t *)msg,
                            (uint16_t)strlen(msg), 100U);
}

/* Format a float as fixed point without pulling in newlib float printf. */
static void FormatFixed(char *out, size_t out_size, float value, unsigned int decimals)
{
    long div = 1;
    long scaled;
    char sign = '+';
    unsigned int i;

    for (i = 0U; i < decimals; i++) {
        div *= 10;
    }
    scaled = (long)lroundf(value * (float)div);
    if (scaled < 0) {
        sign = '-';
        scaled = -scaled;
    }
    (void)snprintf(out, out_size, "%c%ld.%0*ld", sign,
                   scaled / div, (int)decimals, scaled % div);
}

static uint8_t ReadCommand(uint8_t *command)
{
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE) != RESET) {
        __HAL_UART_CLEAR_OREFLAG(&huart2);
    }
    return HAL_UART_Receive(&huart2, command, 1U, 0U) == HAL_OK &&
           *command != '\r' && *command != '\n';
}

static void RemoteStatus(void)
{
    char buf[144];
    (void)snprintf(buf, sizeof(buf),
        "[BT] %s target=%d,%d output=%d,%d rx=%lu err=%lu drop=%lu\r\n",
        remote.enabled ? "BENCH" : (balance_mode == PREVIEW_SPEED ? "PI-SIM" : "PREVIEW"),
        (int)remote.target_left, (int)remote.target_right,
        (int)remote.output_left, (int)remote.output_right,
        (unsigned long)bluetooth_stats.rx_bytes,
        (unsigned long)bluetooth_stats.uart_errors,
        (unsigned long)bluetooth_stats.rx_dropped);
    Bluetooth_Send(buf);
}

/* The phone can split any UART reply. Only a true ready event uses READY. */
static void TrialStatusText(void)
{
    char msg[56], value[16];
    if (AngleTrial_Status() == TRIAL_RUNNING) {
        Bluetooth_Send("[PD] LIVE\r\n");
    } else if (AngleTrial_Ready()) {
        Bluetooth_Send("[PD] READY\r\n");
    } else if (trial_hold == HOLD_STILL) {
        (void)snprintf(msg, sizeof(msg), "[PD] HOLD %u/%u\r\n",
                       (unsigned)AngleTrial_Progress(), TRIAL_STILL_SAMPLES);
        Bluetooth_Send(msg);
    } else {
        FormatFixed(value, sizeof(value), hold_value, 2);
        const char *label = trial_hold == HOLD_TILT ? "TILT" :
                            trial_hold == HOLD_OFFSET ? "OFFSET" : "GYRO";
        (void)snprintf(msg, sizeof(msg), "[PD] %s %s %s\r\n",
                       label, value, trial_hold == HOLD_RATE ? "dps" : "deg");
        Bluetooth_Send(msg);
    }
}

static void StopAll(void)
{
    const uint32_t now = HAL_GetTick();
    Motor_EmergencyStop();
    AngleTrial_Reset();
    trial_request = 0U;
    RemoteControl_Disarm(&remote, now);
    remote_applied_left = remote_applied_right = 0;
    running = measuring_forward = 0U;
    balance_mode = PREVIEW_OFF;
    stopped_at = now;
}

static void EndTrial(const char *reason)
{
    uint8_t n;
    const TrialRecord *log = AngleTrial_Log(&n);
    const uint8_t was_live = AngleTrial_Status() != TRIAL_IDLE;
    StopAll();
    Bluetooth_Discard();
    Bluetooth_Send(reason);
    UartPrint(reason);
    if (was_live) {
        char line[80];
        UartPrint("ms,err_cdeg,gyro_dps,pwm_per_mille\r\n");
        for (uint8_t i = 0; i < n; ++i) {
            (void)snprintf(line, sizeof(line), "%u,%d,%d,%d\r\n",
                           log[i].elapsed_ms, log[i].error_cdeg, log[i].rate_dps, log[i].duty);
            UartPrint(line);
        }
    }
}

static void ArmRemote(void)
{
    const uint32_t now = HAL_GetTick();
    if (running || balance_mode ||
        (!remote.enabled && (uint32_t)(now - stopped_at) < TEST_REST_MS)) {
        Bluetooth_Send("[BT] BUSY: stop the test/PD and wait 1s before E.\r\n");
        return;
    }
    Motor_EmergencyStop();
    RemoteControl_Arm(&remote, now);
    measuring_forward = 0U;
    remote_applied_left = remote_applied_right = 0;
    remote_period_ms = now;
    imu_stream = 0U;
    Bluetooth_Discard(); /* Arming never executes old queued direction bytes. */
    Bluetooth_Send("[BT] BENCH armed, wheels lifted only. F/B/L/R, S ramp stop, X disarm.\r\n");
}

static void PollBluetooth(void)
{
    BluetoothByte byte;
    if (Bluetooth_PollFault()) {
        if (remote.enabled || balance_mode || running) StopAll();
        Bluetooth_Send("[BT] UART error/overflow: stopped; check baud and wiring.\r\n");
        return;
    }
    /* Bound work per main-loop pass even if a noisy sender streams bytes. */
    for (unsigned int i = 0; i < 64U && Bluetooth_Read(&byte); ++i) {
        const uint8_t command = byte.byte;
        const uint32_t now = HAL_GetTick();
        if (command == '\r' || command == '\n' || command == '\t') continue;
        if (balance_mode == PD_TRIAL) {
            if (command == '?') {
                TrialStatusText();
                continue;
            }
            if (command == '!' && AngleTrial_Status() == TRIAL_IDLE &&
                (uint32_t)(now - byte.received_ms) < 100U) {
                trial_request = AngleTrial_Ready();
                if (!trial_request) TrialStatusText();
                continue;
            }
            EndTrial("[PD] STOP\r\n");
            return;
        }
        if (command == 'X' || command == 'x' || command == ' ') {
            StopAll();
            Bluetooth_Discard();
            Bluetooth_Send("[BT] STOPPED / PREVIEW. Send E to arm again.\r\n");
            return;
        }
        if (command == 'S') {
            RemoteControl_Stop(&remote, byte.received_ms);
            /* A separate USB test pulse has no ramp controller. */
            if (running) StopAll();
            RemoteStatus();
            continue;
        }
        if (command == 'P') {
            StopAll();
            Bluetooth_Discard();
            RemoteStatus();
            return;
        }
        if (command == '?') {
            RemoteStatus();
            continue;
        }
        if ((uint32_t)(now - byte.received_ms) >= REMOTE_COMMAND_TIMEOUT_MS) {
            if (remote.enabled || balance_mode || running) StopAll();
            Bluetooth_Discard();
            Bluetooth_Send("[BT] STALE command discarded. Send E to arm again.\r\n");
            return;
        }
        if (command == 'H') {
            if (remote.enabled || running || balance_mode || !imu_ready ||
                (uint32_t)(now - stopped_at) < TEST_REST_MS) {
                Bluetooth_Send("[PD] BUSY or IMU unavailable. X, wait 1s, retry H.\r\n");
                return;
            }
            StartBalancePreview(PD_TRIAL);
            return;
        }
        if (command == 'E') {
            ArmRemote();
            return;
        }
        if (!RemoteControl_Request(&remote, command, byte.received_ms)) {
            if (remote.enabled || balance_mode || running) StopAll();
            Bluetooth_Discard();
            Bluetooth_Send("[BT] ERR: use single ASCII E/F/B/L/R/S/X/P/?.\r\n");
            return;
        }
        RemoteStatus();
    }
}

static void UpdateRemoteMotors(void)
{
    const uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - remote_period_ms) < 10U) return;
    remote_period_ms = now; /* No catch-up bursts after a delayed poll. */
    if (RemoteControl_Update(&remote, now)) {
        Motor_EmergencyStop();
        remote_applied_left = remote_applied_right = 0;
        stopped_at = now;
        Bluetooth_Send("[BT] BENCH stopped. F/B/L/R to move, X to disarm.\r\n");
        return;
    }
    if (remote.output_left == remote_applied_left &&
        remote.output_right == remote_applied_right) return;
    if (remote.output_left == 0 && remote.output_right == 0) {
        Motor_EmergencyStop();
        remote_applied_left = remote_applied_right = 0;
        return;
    }
    HAL_StatusTypeDef status = Motor_Enable();
    if (status == HAL_OK)
        status = Motor_SetSpeed(MOTOR_LEFT, remote.output_left);
    if (status == HAL_OK)
        status = Motor_SetSpeed(MOTOR_RIGHT, remote.output_right);
    if (status != HAL_OK) {
        StopAll();
        Bluetooth_Send("[BT] Motor error: stopped.\r\n");
        return;
    }
    remote_applied_left = remote.output_left;
    remote_applied_right = remote.output_right;
}

static void StartBalancePreview(BalanceMode mode)
{
    BalanceSample sample;
    char angle[16];
    char buf[72];

    if (imu_ready == 0U) {
        UartPrint(">> MPU6050 not ready.\r\n");
        return;
    }

    int8_t left = 0, right = 0;
    const uint8_t with_speed = mode == PREVIEW_SPEED;
    if (with_speed) {
        if (!measuring_forward) {
            UartPrint(">> Send k, roll both wheels forward by hand, then q.\r\n");
            return;
        }
        int16_t dl = (int16_t)(Encoder_GetRawCounter(MOTOR_LEFT) - forward_start[0]);
        int16_t dr = (int16_t)(Encoder_GetRawCounter(MOTOR_RIGHT) - forward_start[1]);
        if ((dl > -100 && dl < 100) || (dr > -100 && dr < 100)) {
            UartPrint(">> Need >=100 forward counts on each wheel.\r\n");
            return;
        }
        left = dl > 0 ? 1 : -1;
        right = dr > 0 ? 1 : -1;
    }
    Motor_EmergencyStop();
    RemoteControl_Disarm(&remote, HAL_GetTick());
    Bluetooth_Discard();
    imu_stream = 0U;
    const BalanceStatus status = Balance_StartPreview(&sample, left, right);
    if (mode == PD_TRIAL && status != BALANCE_SAMPLE_READY) {
        Bluetooth_Send(status == BALANCE_NOT_UPRIGHT ? "[PD] OFF: hold upright, retry H\r\n" :
                                                       "[PD] OFF: IMU error\r\n");
    }
    if (status == BALANCE_NOT_UPRIGHT) {
        UartPrint(">> Hold upright and still, then retry.\r\n");
        return;
    }
    if (status != BALANCE_SAMPLE_READY) {
        UartPrint(">> PD: MPU6050 read failed.\r\n");
        return;
    }

    measuring_forward = 0U;
    FormatFixed(angle, sizeof(angle), sample.target_deg, 2);
    if (mode == PD_TRIAL) {
        if (fabsf(sample.pitch_deg) > TRIAL_START_DEG) {
            (void)snprintf(buf, sizeof(buf), "[PD] OFF: TILT %s deg, level then H\r\n", angle);
            Bluetooth_Send(buf);
            return;
        }
        AngleTrial_Reset();
        trial_request = 0U;
        trial_hold = HOLD_STILL;
        Bluetooth_Send("[PD] HOLD\r\n");
    }
    balance_mode = mode;
    balance_report_ms = HAL_GetTick();
    (void)snprintf(buf, sizeof(buf), ">> %s upright=%s signs=%d,%d STBY=0. x exits.\r\n",
                   with_speed ? "PI+PD" : "PD", angle, left, right);
    UartPrint(buf);
}

static void StopBalancePreview(const char *message)
{
    StopAll();
    UartPrint(message);
}

static void PollBalancePreview(void)
{
    uint8_t command;
    BalanceSample sample;
    char buf[112], pitch[16], rate[16], error[16], target_angle[16];

    const uint8_t trial = balance_mode == PD_TRIAL;
    if (trial && AngleTrial_Status() != TRIAL_IDLE && AngleTrial_Status() != TRIAL_RUNNING) {
        EndTrial(AngleTrial_Status() == TRIAL_DONE ? "[PD] DONE 2s, OFF\r\n" : "[PD] feedback late, OFF\r\n");
        return;
    }
    if (ReadCommand(&command)) {
        if (trial && command != '?') {
            EndTrial("[PD] USB stop\r\n");
            return;
        }
        if (command == 'x' || command == ' ') {
            StopBalancePreview(">> PD preview OFF.\r\n");
            return;
        }
        if (command == 'S') RemoteControl_Stop(&remote, HAL_GetTick());
    }

    const uint32_t tick = HAL_GetTick();
    if ((uint32_t)(tick - remote.received_ms) >= REMOTE_COMMAND_TIMEOUT_MS)
        RemoteControl_Stop(&remote, tick);
    const BalanceStatus status = Balance_PollPreview(&sample, remote.forward, remote.turn);
    if (trial && status != BALANCE_WAITING && status != BALANCE_SAMPLE_READY) {
        EndTrial(status == BALANCE_TILT_LIMIT ? "[PD] tilt, OFF\r\n" :
                 status == BALANCE_SAMPLE_LATE ? "[PD] late, OFF\r\n" : "[PD] IMU error, OFF\r\n");
        return;
    }
    switch (status) {
    case BALANCE_WAITING:
        return;
    case BALANCE_SAMPLE_READY:
        break;
    case BALANCE_SAMPLE_LATE:
        StopBalancePreview(">> PD preview OFF: missed sample deadline.\r\n");
        return;
    case BALANCE_TILT_LIMIT:
        StopBalancePreview(">> PD preview OFF: tilt limit reached.\r\n");
        return;
    default:
        StopBalancePreview(">> PD preview OFF: MPU6050 read failed.\r\n");
        return;
    }

    if (trial) {
        if (AngleTrial_Status() == TRIAL_IDLE) {
            const uint8_t ready = AngleTrial_Ready();
            trial_hold = AngleTrial_Observe(&sample);
            hold_value = trial_hold == HOLD_TILT ? sample.pitch_deg :
                         trial_hold == HOLD_OFFSET ? sample.pitch_deg - sample.target_deg : sample.rate_dps;
            if (ready != AngleTrial_Ready()) TrialStatusText();
            if (!trial_request) return;
            trial_request = 0U;
            if (AngleTrial_Start() != TRIAL_RUNNING) {
                EndTrial("[PD] start refused, OFF\r\n");
                return;
            }
            Bluetooth_Send("[PD] LIVE 2s\r\n");
        }
        TrialStatus result = AngleTrial_Apply(&sample);
        if (result != TRIAL_RUNNING) {
            EndTrial(result == TRIAL_DONE ? "[PD] DONE 2s, OFF\r\n" :
                     result == TRIAL_LIMIT ? "[PD] tilt/rate, OFF\r\n" : "[PD] driver/timing, OFF\r\n");
        }
        return;
    }
    const uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - balance_report_ms) >= PD_REPORT_PERIOD_MS) {
        balance_report_ms = now;
        FormatFixed(pitch, sizeof(pitch), sample.pitch_deg, 2);
        if (balance_mode == PREVIEW_SPEED) {
            FormatFixed(target_angle, sizeof(target_angle), sample.target_deg, 2);
            (void)snprintf(buf, sizeof(buf), "SIM ref=%d cps=%ld pitch=%s target=%s u=%d turn=%d\r\n",
                           (int)sample.reference_cps, (long)sample.measured_cps,
                           pitch, target_angle, (int)sample.forward_permille, (int)sample.turn_permille);
            UartPrint(buf);
            return;
        }
        FormatFixed(error, sizeof(error), sample.target_deg - sample.pitch_deg, 2);
        FormatFixed(rate, sizeof(rate), sample.rate_dps, 1);
        (void)snprintf(buf, sizeof(buf), "PD pitch=%s err=%s rate=%s u=%+d/1000\r\n",
                       pitch, error, rate, (int)sample.forward_permille);
        UartPrint(buf);
    }
}

static void PrintImuLine(const MPU6050_Data *d, float angle_deg)
{
    static char buf[192];
    char ang[16], gx[16], gy[16], gz[16], ax[16], ay[16], az[16];

    FormatFixed(ang, sizeof(ang), angle_deg, 2);
    FormatFixed(gx, sizeof(gx), d->gyro_dps[0], 1);
    FormatFixed(gy, sizeof(gy), d->gyro_dps[1], 1);
    FormatFixed(gz, sizeof(gz), d->gyro_dps[2], 1);
    FormatFixed(ax, sizeof(ax), d->accel_g[0], 3);
    FormatFixed(ay, sizeof(ay), d->accel_g[1], 3);
    FormatFixed(az, sizeof(az), d->accel_g[2], 3);

    (void)snprintf(buf, sizeof(buf),
                   ">> IMU pitch=%s deg | gyro=%s,%s,%s dps | acc=%s,%s,%s g\r\n",
                   ang, gx, gy, gz, ax, ay, az);
    UartPrint(buf);
}

static void PrintImuBias(void)
{
    static char buf[128];
    float bias[3];
    char bx[16], by[16], bz[16];

    MPU6050_GetGyroBias(bias);
    FormatFixed(bx, sizeof(bx), bias[0], 2);
    FormatFixed(by, sizeof(by), bias[1], 2);
    FormatFixed(bz, sizeof(bz), bias[2], 2);
    (void)snprintf(buf, sizeof(buf),
                   ">> Gyro bias: X=%s Y=%s Z=%s dps (send G to redo)\r\n",
                   bx, by, bz);
    UartPrint(buf);
}

static void PrintHelp(void)
{
    static const char text[] =
        "\r\n=== Balance-Vehicle Dual Motor & Encoder Test (USART2 115200) ===\r\n"
        "Left  (AO1/AO2, PA8, PB12/13, EncA PA0/1): l/L = 0.4s +/- | a/A = 5s +/-\r\n"
        "Right (BO1/BO2, PA11, PB14/15, EncB PA6/7): r/R = 0.4s +/- | t/T = 5s +/-\r\n"
        "Both  (Left + Right together)            : b/B = 3.0s +/-\r\n"
        "Duty / Control: 1..5 = 10%..50% | x or space = Emergency Stop\r\n"
        "IMU   (MPU6050 PB6/PB7, idle): g = one sample | i = stream 10Hz | G = gyro cal\r\n"
        "PD    : p = preview, hold upright | x or space = exit\r\n"
        "PI+PD : k, hand-roll both forward, q = preview only (STBY=0)\r\n"
        "BT    (USART1 PA9/PA10 9600): e = enable BENCH remote, v = preview only\r\n"
        "PD live: BT H, wait READY, ! runs 2s with support, X stops\r\n"
        "Phone : E arm once | F/B/L/R tap 350ms or repeat 100ms | S stop | X disarm | ? status\r\n"
        "Utils         : c = Clear encoders | d = GPIO/TIM1 state | ? = Help\r\n";
    UartPrint(text);
}

static void PrintDriverState(void)
{
    static char buf[192];
    (void)snprintf(buf, sizeof(buf),
                   ">> LEFT(A) : AIN1=%u AIN2=%u CCR1=%lu CH1=%u | RIGHT(B): BIN1=%u BIN2=%u CCR4=%lu CH4=%u\r\n",
                   (unsigned int)HAL_GPIO_ReadPin(LEFT_AIN1_GPIO_Port, LEFT_AIN1_Pin),
                   (unsigned int)HAL_GPIO_ReadPin(LEFT_AIN2_GPIO_Port, LEFT_AIN2_Pin),
                   (unsigned long)__HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_1),
                   (unsigned int)((htim1.Instance->CCER & TIM_CCER_CC1E) != 0U),
                   (unsigned int)HAL_GPIO_ReadPin(RIGHT_BIN1_GPIO_Port, RIGHT_BIN1_Pin),
                   (unsigned int)HAL_GPIO_ReadPin(RIGHT_BIN2_GPIO_Port, RIGHT_BIN2_Pin),
                   (unsigned long)__HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_4),
                   (unsigned int)((htim1.Instance->CCER & TIM_CCER_CC4E) != 0U));
    UartPrint(buf);
    (void)snprintf(buf, sizeof(buf),
                   ">> COMMON  : STBY=%u ARR=%lu CEN=%u MOE=%u | GPIOB ODR=%04lX IDR=%04lX\r\n",
                   (unsigned int)HAL_GPIO_ReadPin(TB6612_STBY_GPIO_Port, TB6612_STBY_Pin),
                   (unsigned long)__HAL_TIM_GET_AUTORELOAD(&htim1),
                   (unsigned int)((htim1.Instance->CR1 & TIM_CR1_CEN) != 0U),
                   (unsigned int)((htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U),
                   (unsigned long)GPIOB->ODR,
                   (unsigned long)GPIOB->IDR);
    UartPrint(buf);
}

static uint8_t SingleMotorPinsMatch(MotorId motor, int16_t duty)
{
    GPIO_TypeDef *port = (motor == MOTOR_LEFT) ? LEFT_AIN1_GPIO_Port : RIGHT_BIN1_GPIO_Port;
    uint16_t pin1 = (motor == MOTOR_LEFT) ? LEFT_AIN1_Pin : RIGHT_BIN1_Pin;
    uint16_t pin2 = (motor == MOTOR_LEFT) ? LEFT_AIN2_Pin : RIGHT_BIN2_Pin;
    const int32_t electrical = Motor_ElectricalDuty(motor, duty);
    return HAL_GPIO_ReadPin(port, pin1) == (electrical > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET) &&
           HAL_GPIO_ReadPin(port, pin2) == (electrical > 0 ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static uint8_t CheckControlPins(TestTarget target, int16_t duty)
{
    if (HAL_GPIO_ReadPin(TB6612_STBY_GPIO_Port, TB6612_STBY_Pin) != GPIO_PIN_SET) {
        UartPrint(">> ERROR: STBY(PB0) readback is 0; stopped! Check PB0/VCC wiring.\r\n");
        return 0U;
    }
    if ((target == TARGET_LEFT || target == TARGET_BOTH) &&
        SingleMotorPinsMatch(MOTOR_LEFT, duty) == 0U) {
        UartPrint(">> ERROR: LEFT AIN1/AIN2(PB12/PB13) readback mismatch; stopped!\r\n");
        return 0U;
    }
    if ((target == TARGET_RIGHT || target == TARGET_BOTH) &&
        SingleMotorPinsMatch(MOTOR_RIGHT, duty) == 0U) {
        UartPrint(">> ERROR: RIGHT BIN1/BIN2(PB14/PB15) readback mismatch; stopped!\r\n");
        return 0U;
    }
    return 1U;
}

static void StartPulse(TestTarget target, int16_t duty, uint32_t now, uint32_t duration_ms)
{
    static char buf[96];
    const char *name;
    HAL_StatusTypeDef status = Motor_Enable();

    (void)Encoder_GetDelta(MOTOR_LEFT);
    (void)Encoder_GetDelta(MOTOR_RIGHT);
    pulse_start_enc_l = Encoder_GetTotal(MOTOR_LEFT);
    pulse_start_enc_r = Encoder_GetTotal(MOTOR_RIGHT);

    if (status == HAL_OK) {
        if (target == TARGET_LEFT) {
            status = Motor_SetSpeed(MOTOR_LEFT, duty);
        } else if (target == TARGET_RIGHT) {
            status = Motor_SetSpeed(MOTOR_RIGHT, duty);
        } else {
            status = Motor_SetSpeed(MOTOR_LEFT, duty);
            if (status == HAL_OK) {
                status = Motor_SetSpeed(MOTOR_RIGHT, duty);
            }
        }
    }

    if (status != HAL_OK) {
        Motor_EmergencyStop();
        running = 0U;
        stopped_at = now;
        UartPrint(">> ERROR: Motor enable/set failed!\r\n");
        return;
    }

    started_at = HAL_GetTick();
    active_pulse_ms = duration_ms;
    running = 1U;

    name = (target == TARGET_LEFT)  ? "LEFT(AO1/AO2)" :
           (target == TARGET_RIGHT) ? "RIGHT(BO1/BO2)" : "BOTH(A+B)";
    (void)snprintf(buf, sizeof(buf),
                   ">> RUN %s: duty=%+d%% (%lums)\r\n",
                   name, (int)(duty / 10), (unsigned long)duration_ms);
    UartPrint(buf);
    PrintDriverState();

    if (CheckControlPins(target, duty) == 0U) {
        Motor_EmergencyStop();
        running = 0U;
        stopped_at = HAL_GetTick();
    }
}

void MotorTest_Init(void)
{
    running = 0U;
    test_duty = 250U;
    stopped_at = HAL_GetTick();
    last_heartbeat_at = stopped_at;
    pulse_start_enc_l = 0;
    pulse_start_enc_r = 0;
    imu_stream = 0U;
    imu_ready = 0U;
    imu_last_ms = stopped_at;
    balance_mode = PREVIEW_OFF;
    RemoteControl_Init(&remote);
    remote_applied_left = remote_applied_right = 0;

    Motor_EmergencyStop();
    encoders_ready = Encoder_Init() == HAL_OK;
    measuring_forward = 0U;

    PrintHelp();

    {
        static char rst[96];
        uint32_t csr = RCC->CSR;
        (void)snprintf(rst, sizeof(rst),
                       ">> BOOT reset cause:%s%s%s%s%s\r\n",
                       (csr & RCC_CSR_PORRSTF)  ? " POWER(POR/BOR)" : "",
                       (csr & RCC_CSR_PINRSTF)  ? " NRST-pin" : "",
                       (csr & RCC_CSR_SFTRSTF)  ? " software" : "",
                       (csr & RCC_CSR_IWDGRSTF) ? " IWDG" : "",
                       (csr & RCC_CSR_LPWRRSTF) ? " low-power" : "");
        UartPrint(rst);
        RCC->CSR |= RCC_CSR_RMVF;
    }

    {
        static char buf[96];
        uint8_t who = 0U;

        if (MPU6050_Init() == HAL_OK && MPU6050_ReadWhoAmI(&who) == HAL_OK) {
            (void)snprintf(buf, sizeof(buf),
                           ">> MPU6050 OK (WHO_AM_I=0x%02X), keep car still while calibrating...\r\n",
                           (unsigned int)who);
            UartPrint(buf);
            if (MPU6050_CalibrateGyro(IMU_CAL_SAMPLES) == HAL_OK) {
                imu_ready = 1U;
                PrintImuBias();
            } else {
                UartPrint(">> MPU6050 gyro calibration failed (I2C error).\r\n");
            }
        } else {
            UartPrint(">> MPU6050 not found on PB6/PB7. Check VCC/GND/SCL/SDA/AD0.\r\n");
        }
    }
}

void MotorTest_Poll(void)
{
    uint8_t command;
    TestTarget target;
    int16_t duty;
    uint32_t duration_ms = TEST_PULSE_MS;

    PollBluetooth();
    const uint32_t now = HAL_GetTick();
    if (remote.enabled) {
        UpdateRemoteMotors();
        if (ReadCommand(&command)) {
            if (command == 'x' || command == ' ' || command == 'v') {
                StopAll();
                Bluetooth_Discard();
                UartPrint(">> BT PREVIEW, motors stopped.\r\n");
            } else if (command == 'S') {
                RemoteControl_Stop(&remote, now);
            } else if (command == 'd') {
                PrintDriverState();
                RemoteStatus();
            } else if (command == '?') {
                UartPrint(">> BENCH: S ramp stop, x/v disarm, d state.\r\n");
            }
            /* No motor pulse, PD start or blocking IMU/calibration in BENCH mode. */
        }
        return;
    }

    if (balance_mode != 0U) {
        PollBalancePreview();
        return;
    }

    /* 1. Stop pulse when deadline expires and report both encoder deltas */
    if (running != 0U && (uint32_t)(now - started_at) >= active_pulse_ms) {
        static char buf[112];
        Motor_EmergencyStop();
        running = 0U;
        stopped_at = now;
        (void)Encoder_GetDelta(MOTOR_LEFT);
        (void)Encoder_GetDelta(MOTOR_RIGHT);
        (void)snprintf(buf, sizeof(buf),
                       ">> STOP | Pulse delta -> EncA(Left PA0/1)=%+ld, EncB(Right PA6/7)=%+ld\r\n",
                       (long)(Encoder_GetTotal(MOTOR_LEFT) - pulse_start_enc_l),
                       (long)(Encoder_GetTotal(MOTOR_RIGHT) - pulse_start_enc_r));
        UartPrint(buf);
    }

    /* 2. Periodic 1s status: print BOTH Left (EncA) and Right (EncB) counts & RPM */
    if ((uint32_t)(now - last_heartbeat_at) >= HEARTBEAT_MS) {
        uint32_t dt_ms = (uint32_t)(now - last_heartbeat_at);
        int16_t d_l = Encoder_GetDelta(MOTOR_LEFT);
        int16_t d_r = Encoder_GetDelta(MOTOR_RIGHT);
        int32_t tot_l = Encoder_GetTotal(MOTOR_LEFT);
        int32_t tot_r = Encoder_GetTotal(MOTOR_RIGHT);
        static char buf[144];

        last_heartbeat_at = now;

        (void)snprintf(buf, sizeof(buf),
                       "[%lus] Duty=%u%% | EncA(L PA0/1): tot=%ld spd=%+d %+ldrpm | EncB(R PA6/7): tot=%ld spd=%+d %+ldrpm\r\n",
                       (unsigned long)(now / 1000U),
                       (unsigned int)(test_duty / 10U),
                       (long)tot_l, (int)d_l, (long)Encoder_DeltaToRPM(d_l, dt_ms),
                       (long)tot_r, (int)d_r, (long)Encoder_DeltaToRPM(d_r, dt_ms));
        UartPrint(buf);
    }

    /* Skip blocking I2C reads during motor pulses so the stop check can run. */
    if (running == 0U && imu_stream != 0U && (uint32_t)(now - imu_last_ms) >= IMU_PERIOD_MS) {
        uint32_t dt_ms = (uint32_t)(now - imu_last_ms);
        MPU6050_Data d;

        imu_last_ms = now;
        if (MPU6050_UpdateAngle((float)dt_ms / 1000.0f, &d) == HAL_OK) {
            PrintImuLine(&d, MPU6050_GetAngleDeg());
        } else {
            imu_stream = 0U;
            UartPrint(">> IMU read failed; stream stopped. Check PB6/PB7.\r\n");
        }
    }

    if (ReadCommand(&command) == 0U) {
        return;
    }

    if (command == 'x' || command == ' ' || command == 'S') {
        StopAll();
        Bluetooth_Discard();
        UartPrint(">> EMERGENCY STOP!\r\n");
        return;
    }
    if (command == 'd') {
        PrintDriverState();
        return;
    }
    if (running != 0U) {
        UartPrint(">> Busy running, ignored (press x to stop).\r\n");
        return;
    }
    if (command == 'k') {
        if (!encoders_ready) {
            UartPrint(">> Encoder init failed.\r\n");
            return;
        }
        Motor_EmergencyStop();
        forward_start[0] = Encoder_GetRawCounter(MOTOR_LEFT);
        forward_start[1] = Encoder_GetRawCounter(MOTOR_RIGHT);
        measuring_forward = 1U;
        UartPrint(">> Roll both forward by hand, hold upright, send q.\r\n");
        return;
    }
    if (command == 'p' || command == 'q') {
        StartBalancePreview(command == 'q' ? PREVIEW_SPEED : PREVIEW_PD);
        return;
    }
    if (command == 'e' || command == 'E') {
        ArmRemote();
        UartPrint(">> BT mode request received; phone ? reports PREVIEW/BENCH.\r\n");
        return;
    }
    if (command == 'v') {
        StopAll();
        Bluetooth_Discard();
        UartPrint(">> BT PREVIEW, motors stopped.\r\n");
        return;
    }
    if (command == 'g') {
        uint32_t dt_ms = (uint32_t)(now - imu_last_ms);
        MPU6050_Data d;

        if (imu_ready == 0U) {
            UartPrint(">> MPU6050 not ready. Check PB6/PB7 wiring.\r\n");
            return;
        }
        imu_last_ms = now;
        if (MPU6050_UpdateAngle(imu_stream != 0U ? (float)dt_ms / 1000.0f : 0.0f, &d) == HAL_OK) {
            PrintImuLine(&d, MPU6050_GetAngleDeg());
        } else {
            UartPrint(">> MPU6050 read failed (I2C). Check PB6/PB7 and pull-ups.\r\n");
        }
        return;
    }
    if (command == 'i' || command == 'I') {
        if (imu_ready == 0U) {
            UartPrint(">> MPU6050 not ready. Check PB6/PB7 wiring.\r\n");
            return;
        }
        imu_stream = (imu_stream == 0U) ? 1U : 0U;
        imu_last_ms = now;
        MPU6050_ResetAngle();
        UartPrint((imu_stream != 0U) ? ">> IMU stream ON (10 Hz)\r\n"
                                     : ">> IMU stream OFF\r\n");
        return;
    }
    if (command == '?') {
        PrintHelp();
        return;
    }
    if (command == 'G') {
        if (imu_ready == 0U) {
            UartPrint(">> MPU6050 not ready. Check PB6/PB7 wiring.\r\n");
            return;
        }
        UartPrint(">> Keep car still: calibrating gyro...\r\n");
        if (MPU6050_CalibrateGyro(IMU_CAL_SAMPLES) == HAL_OK) {
            PrintImuBias();
        } else {
            UartPrint(">> Gyro calibration failed (I2C).\r\n");
        }
        imu_last_ms = HAL_GetTick();
        return;
    }
    if (command == 'c' || command == 'C') {
        measuring_forward = 0U;
        Encoder_ResetAll();
        UartPrint(">> Both encoders cleared to 0.\r\n");
        return;
    }
    if (command >= '1' && command <= '5') {
        static char buf[64];
        test_duty = (uint16_t)(command - '0') * 100U;
        (void)snprintf(buf, sizeof(buf), ">> Duty set to %u%%\r\n",
                       (unsigned int)(test_duty / 10U));
        UartPrint(buf);
        return;
    }
    if ((uint32_t)(now - stopped_at) < TEST_REST_MS) {
        UartPrint(">> Wait 1s cool-down before next pulse.\r\n");
        return;
    }

    switch (command) {
    case 'l': target = TARGET_LEFT;  duty = (int16_t)test_duty;  duration_ms = TEST_PULSE_MS; break;
    case 'L': target = TARGET_LEFT;  duty = -(int16_t)test_duty; duration_ms = TEST_PULSE_MS; break;
    case 'a': target = TARGET_LEFT;  duty = (int16_t)test_duty;  duration_ms = LONG_PULSE_MS; break;
    case 'A': target = TARGET_LEFT;  duty = -(int16_t)test_duty; duration_ms = LONG_PULSE_MS; break;
    case 'r': target = TARGET_RIGHT; duty = (int16_t)test_duty;  duration_ms = TEST_PULSE_MS; break;
    case 'R': target = TARGET_RIGHT; duty = -(int16_t)test_duty; duration_ms = TEST_PULSE_MS; break;
    case 't': target = TARGET_RIGHT; duty = (int16_t)test_duty;  duration_ms = LONG_PULSE_MS; break;
    case 'T': target = TARGET_RIGHT; duty = -(int16_t)test_duty; duration_ms = LONG_PULSE_MS; break;
    case 'b': target = TARGET_BOTH;  duty = (int16_t)test_duty;  duration_ms = BOTH_PULSE_MS; break;
    case 'B': target = TARGET_BOTH;  duty = -(int16_t)test_duty; duration_ms = BOTH_PULSE_MS; break;
    default:
        UartPrint(">> Unknown cmd (send ? for help)\r\n");
        return;
    }
    measuring_forward = 0U;
    StartPulse(target, duty, now, duration_ms);
}
