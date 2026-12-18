#include "balance.h"
#include "encoder.h"
#include "mpu6050.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static uint32_t ms;
static float pitch, rate;
static int16_t delta[2];
static HAL_StatusTypeDef imu;
static BalanceSample sample;

uint32_t HAL_GetTick(void) { return ms; }
HAL_StatusTypeDef MPU6050_UpdateAngle(float dt, MPU6050_Data *data)
{
    (void)dt;
    (void)data;
    return imu;
}
float MPU6050_GetAngleDeg(void) { return pitch; }
float MPU6050_GetPitchRateDps(const MPU6050_Data *data) { (void)data; return rate; }
int16_t Encoder_GetDelta(MotorId wheel)
{
    int16_t count = delta[wheel];
    delta[wheel] = 0;
    return count;
}

static void Step(int drive, int turn)
{
    ms += 10;
    assert(Balance_PollPreview(&sample, drive, turn) == BALANCE_SAMPLE_READY);
    assert(fabsf(sample.target_deg) <= 2.0f);
    assert(abs(sample.forward_permille) + abs(sample.turn_permille) <= 250);
}

int main(void)
{
    ms = UINT32_MAX - 250U;
    assert(Balance_StartPreview(&sample, -1, 1) == BALANCE_SAMPLE_READY);
    assert(Balance_PollPreview(&sample, 1, 0) == BALANCE_WAITING);
    for (int i = 1; i <= 40; ++i) {
        Step(1, 0);
        assert(sample.reference_cps == i * 5);
    }
    assert(sample.target_deg < 0);
    delta[0] = -20;
    delta[1] = 20;
    for (int i = 1; i <= 40; ++i) {
        pitch = (i % 2) ? 5.0f : -5.0f;
        Step(0, 0);
        assert(sample.reference_cps == 200 - i * 5);
        assert(pitch > 0 ? sample.forward_permille < 0 : sample.forward_permille > 0);
        if (i == 5) assert(sample.measured_cps == 400 && sample.target_deg > 0);
    }
    pitch = 0;
    for (int i = 1; i <= 60; ++i) Step(-1, 0);
    assert(sample.reference_cps == -200 && sample.target_deg > 0);
    for (int i = 1; i <= 40; ++i) Step(0, -1);
    assert(!sample.reference_cps && sample.turn_permille == -40);
    rate = 150;
    Step(0, -1);
    assert(sample.forward_permille == -250 && !sample.turn_permille);
    rate = 0;
    for (int i = 1; i <= 40; ++i) Step(0, 0);
    assert(!sample.turn_permille);
    pitch = 31;
    ms += 10;
    assert(Balance_PollPreview(&sample, 0, 0) == BALANCE_TILT_LIMIT);
    assert(Balance_StartPreview(&sample, 0, 0) == BALANCE_NOT_UPRIGHT);
    pitch = 0;
    assert(Balance_StartPreview(&sample, 0, 0) == BALANCE_SAMPLE_READY);
    pitch = 3;
    for (int i = 0; i < 10; ++i) Step(1, 1);
    assert(!sample.reference_cps && !sample.turn_permille && sample.forward_permille == -36);
    ms += 20;
    assert(Balance_PollPreview(&sample, 0, 0) == BALANCE_SAMPLE_LATE);
    pitch = NAN;
    assert(Balance_StartPreview(&sample, 1, 1) == BALANCE_IMU_ERROR);
    pitch = 0;
    imu = HAL_ERROR;
    assert(Balance_StartPreview(&sample, 1, 1) == BALANCE_IMU_ERROR);
    puts("balance preview: speed/turn ramp, signed feedback, PD during stop, limits and deadlines OK");
}
