#include "balance.h"
#include "mpu6050.h"
#include "encoder.h"
#include <math.h>

#define BALANCE_PERIOD_MS           10U
#define BALANCE_START_ANGLE_DEG     10.0f
#define BALANCE_START_RATE_DPS      5.0f
#define BALANCE_TILT_LIMIT_DEG      30.0f
#define BALANCE_OUTPUT_LIMIT        250.0f
#define BALANCE_KP                  12.0f /* PWM per mille / deg */
#define BALANCE_KD                  2.0f  /* PWM per mille / (deg/s) */

/* Preview settings, not tuned gains. Use counts/s until wheel CPR is verified. */
#define SPEED_PERIOD_MS    50U
#define SPEED_GOAL_CPS     200
#define SPEED_STEP_CPS     5   /* 5 counts/s per 10 ms: 400 ms from full to zero */
#define SPEED_KP           0.005f
#define SPEED_KI           0.002f
#define LEAN_LIMIT_DEG     2.0f
#define TURN_LIMIT         40

static float upright_deg;
static uint32_t period_ms;
static uint32_t sample_ms;
static struct {
    int8_t left_sign, right_sign;
    int16_t reference, turn;
    int32_t measured;
    float integral, lean;
    uint32_t measured_at;
} speed;

static int16_t Ramp(int16_t value, int16_t command, int16_t limit, int16_t step)
{
    int16_t goal = command > 0 ? limit : (command < 0 ? -limit : 0);
    if (goal > value + step) return value + step;
    if (goal < value - step) return value - step;
    return goal;
}

static float Limit(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

static void UpdateSpeed(uint32_t now, int16_t drive, int16_t turn)
{
    speed.reference = Ramp(speed.reference, drive, SPEED_GOAL_CPS, SPEED_STEP_CPS);
    speed.turn = Ramp(speed.turn, turn, TURN_LIMIT, 1);
    uint32_t dt = now - speed.measured_at;
    if (dt < SPEED_PERIOD_MS) return;
    speed.measured_at = now;
    int32_t left = speed.left_sign * (int32_t)Encoder_GetDelta(MOTOR_LEFT);
    int32_t right = speed.right_sign * (int32_t)Encoder_GetDelta(MOTOR_RIGHT);
    speed.measured = (left + right) * 500 / (int32_t)dt;
    float error = (float)speed.reference - (float)speed.measured;
    float p = SPEED_KP * error;
    /* Limit integral buildup and release residual lean when stopped. */
    if (!speed.reference && !speed.measured) {
        speed.integral *= 0.8f;
    } else if (fabsf(p + speed.integral) < LEAN_LIMIT_DEG ||
               (p + speed.integral) * error < 0.0f) {
        speed.integral = Limit(speed.integral + SPEED_KI * error * (0.001f * dt),
                               LEAN_LIMIT_DEG);
    }
    speed.lean = Limit(p + speed.integral, LEAN_LIMIT_DEG);
}

BalanceStatus Balance_StartPreview(BalanceSample *sample, int8_t left_sign, int8_t right_sign)
{
    MPU6050_Data data;
    const uint32_t now = HAL_GetTick();

    /* A zero interval seeds the filter from the current accelerometer sample. */
    if (MPU6050_UpdateAngle(0.0f, &data) != HAL_OK) {
        return BALANCE_IMU_ERROR;
    }

    const float pitch = MPU6050_GetAngleDeg();
    const float rate = MPU6050_GetPitchRateDps(&data);
    if (!isfinite(pitch) || !isfinite(rate)) return BALANCE_IMU_ERROR;
    if (fabsf(pitch) > BALANCE_START_ANGLE_DEG || fabsf(rate) > BALANCE_START_RATE_DPS) {
        return BALANCE_NOT_UPRIGHT;
    }

    upright_deg = pitch;
    speed.reference = speed.turn = speed.measured = 0;
    speed.integral = speed.lean = 0.0f;
    speed.measured_at = now;
    speed.left_sign = left_sign;
    speed.right_sign = right_sign;
    if (left_sign && right_sign) {
        (void)Encoder_GetDelta(MOTOR_LEFT);
        (void)Encoder_GetDelta(MOTOR_RIGHT);
    }
    period_ms = now;
    sample_ms = now;
    *sample = (BalanceSample){ .target_deg = upright_deg, .pitch_deg = pitch, .rate_dps = rate };
    return BALANCE_SAMPLE_READY;
}

BalanceStatus Balance_PollPreview(BalanceSample *sample, int16_t drive, int16_t turn)
{
    const uint32_t now = HAL_GetTick();
    const uint32_t phase_ms = now - period_ms;
    MPU6050_Data data;

    if (phase_ms < BALANCE_PERIOD_MS) {
        return BALANCE_WAITING;
    }
    if (phase_ms >= 2U * BALANCE_PERIOD_MS) {
        return BALANCE_SAMPLE_LATE;
    }

    /* Keep the 10 ms schedule and integrate using actual time between reads. */
    const float dt_s = (float)(now - sample_ms) * 0.001f;
    period_ms += BALANCE_PERIOD_MS;
    sample_ms = now;
    if (MPU6050_UpdateAngle(dt_s, &data) != HAL_OK) {
        return BALANCE_IMU_ERROR;
    }
    if ((uint32_t)(HAL_GetTick() - period_ms) >= BALANCE_PERIOD_MS) {
        return BALANCE_SAMPLE_LATE;
    }

    const float pitch = MPU6050_GetAngleDeg();
    const float rate = MPU6050_GetPitchRateDps(&data);
    if (!isfinite(pitch) || !isfinite(rate)) return BALANCE_IMU_ERROR;
    if (fabsf(upright_deg - pitch) > BALANCE_TILT_LIMIT_DEG) {
        return BALANCE_TILT_LIMIT;
    }

    if (speed.left_sign && speed.right_sign) UpdateSpeed(now, drive, turn);
    /* Positive speed error asks for nose-down lean. Never ramp the catch torque. */
    const float target_deg = upright_deg - speed.lean;
    const float error = target_deg - pitch;
    /* Nose up is positive pitch and the vehicle must catch itself backward. */
    float duty = BALANCE_KP * error - BALANCE_KD * rate;
    duty = Limit(duty, BALANCE_OUTPUT_LIMIT);
    *sample = (BalanceSample){
        .target_deg = target_deg, .pitch_deg = pitch, .rate_dps = rate,
        .forward_permille = (int16_t)duty, .reference_cps = speed.reference,
        .measured_cps = speed.measured,
        .turn_permille = (int16_t)Limit(speed.turn, BALANCE_OUTPUT_LIMIT - fabsf(duty))
    };
    return BALANCE_SAMPLE_READY;
}
