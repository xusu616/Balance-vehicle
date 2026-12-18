#include "angle_trial.h"
#include "motor.h"
#include "main.h"
#include <math.h>

#define FEEDBACK_LIMIT_MS 20U

static volatile TrialStatus state;
static volatile uint32_t start_ms, feedback_ms;
static uint8_t still_samples;
static int16_t previous;
static TrialRecord records[TRIAL_DURATION_MS / TRIAL_LOG_MS];
static uint8_t count;

/* Runs from SysTick even while a foreground I2C read is blocked. Only the
 * foreground can start a trial, and it never raises STBY again during one. */
void AngleTrial_Tick(void)
{
    if (state != TRIAL_RUNNING) return;
    const uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - start_ms) >= TRIAL_DURATION_MS) state = TRIAL_DONE;
    else if ((uint32_t)(now - feedback_ms) >= FEEDBACK_LIMIT_MS) state = TRIAL_LATE;
    else return;
    HAL_GPIO_WritePin(TB6612_STBY_GPIO_Port, TB6612_STBY_Pin, GPIO_PIN_RESET);
}

TrialStatus AngleTrial_Status(void) { return state; }

void AngleTrial_Reset(void)
{
    state = TRIAL_IDLE;
    still_samples = 0;
    previous = 0;
}

uint8_t AngleTrial_Ready(void) { return still_samples >= TRIAL_STILL_SAMPLES; }
uint8_t AngleTrial_Progress(void) { return still_samples; }

TrialHold AngleTrial_Observe(const BalanceSample *sample)
{
    TrialHold reason = HOLD_STILL;
    if (!(fabsf(sample->pitch_deg) <= TRIAL_START_DEG)) reason = HOLD_TILT;
    else if (!(fabsf(sample->pitch_deg - sample->target_deg) <= 1.0f)) reason = HOLD_OFFSET;
    else if (!(fabsf(sample->rate_dps) <= 5.0f)) reason = HOLD_RATE;
    if (reason != HOLD_STILL) {
        still_samples = 0;
    } else if (!AngleTrial_Ready()) {
        ++still_samples;
    }
    return reason;
}

TrialStatus AngleTrial_Start(void)
{
    if (state != TRIAL_IDLE || !AngleTrial_Ready()) return TRIAL_IDLE;
    still_samples = count = 0;
    previous = 0;
    if (Motor_Enable() != HAL_OK) return TRIAL_DRIVER;
    start_ms = feedback_ms = HAL_GetTick();
    state = TRIAL_RUNNING;
    return TRIAL_RUNNING;
}

TrialStatus AngleTrial_Apply(const BalanceSample *sample)
{
    if (state != TRIAL_RUNNING) return state;
    const uint32_t now = HAL_GetTick();
    const float error = sample->target_deg - sample->pitch_deg;
    if (!isfinite(error) || !isfinite(sample->rate_dps) ||
        fabsf(error) >= 10.0f || fabsf(sample->rate_dps) >= 120.0f) {
        return TRIAL_LIMIT;
    }
    /* Leave one sample at zero drive when the correction changes sign. */
    int16_t duty = sample->forward_permille;
    if ((int32_t)previous * duty < 0) duty = 0;
    if (Motor_SetSpeed(MOTOR_LEFT, duty) != HAL_OK ||
        Motor_SetSpeed(MOTOR_RIGHT, duty) != HAL_OK) return TRIAL_DRIVER;
    previous = duty;
    feedback_ms = now;

    const uint32_t elapsed = now - start_ms;
    if (count < TRIAL_DURATION_MS / TRIAL_LOG_MS && elapsed >= count * TRIAL_LOG_MS) {
        records[count++] = (TrialRecord){ (int16_t)(error * 100.0f),
            (int16_t)sample->rate_dps, duty, (uint16_t)elapsed };
    }
    return state;
}

const TrialRecord *AngleTrial_Log(uint8_t *length)
{
    *length = count;
    return records;
}
