#ifndef APP_BALANCE_H
#define APP_BALANCE_H

#include <stdint.h>

typedef enum {
    BALANCE_WAITING,
    BALANCE_SAMPLE_READY,
    BALANCE_NOT_UPRIGHT,
    BALANCE_IMU_ERROR,
    BALANCE_SAMPLE_LATE,
    BALANCE_TILT_LIMIT
} BalanceStatus;

typedef struct {
    float target_deg;
    float pitch_deg;
    float rate_dps;
    int16_t forward_permille; /* Positive commands motion toward the nose. */
    int16_t reference_cps;    /* Average wheel speed, encoder counts per second. */
    int32_t measured_cps;
    int16_t turn_permille;    /* Left = forward - turn, right = forward + turn. */
} BalanceSample;

/* Both signs zero for PD alone, or measured +/-1 per wheel for speed PI. */
BalanceStatus Balance_StartPreview(BalanceSample *sample, int8_t left_sign, int8_t right_sign);
/* Only the signs of drive and turn are used. Zero requests a ramp to rest.
 * Any failure requires a new start. Neither function touches motor outputs. */
BalanceStatus Balance_PollPreview(BalanceSample *sample, int16_t drive, int16_t turn);

#endif
