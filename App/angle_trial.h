#ifndef APP_ANGLE_TRIAL_H
#define APP_ANGLE_TRIAL_H

#include "balance.h"

#define TRIAL_DURATION_MS 2000U
#define TRIAL_LOG_MS 50U
#define TRIAL_START_DEG 5.0f
#define TRIAL_STILL_SAMPLES 50U

typedef enum { HOLD_STILL, HOLD_TILT, HOLD_OFFSET, HOLD_RATE } TrialHold;

typedef enum {
    TRIAL_IDLE, TRIAL_RUNNING, TRIAL_DONE, TRIAL_LATE, TRIAL_LIMIT, TRIAL_DRIVER
} TrialStatus;

typedef struct {
    int16_t error_cdeg, rate_dps, duty;
    uint16_t elapsed_ms;
} TrialRecord;

void AngleTrial_Reset(void);
uint8_t AngleTrial_Ready(void);
TrialHold AngleTrial_Observe(const BalanceSample *sample);
uint8_t AngleTrial_Progress(void);
TrialStatus AngleTrial_Start(void);
TrialStatus AngleTrial_Apply(const BalanceSample *sample);
TrialStatus AngleTrial_Status(void);
void AngleTrial_Tick(void);
const TrialRecord *AngleTrial_Log(uint8_t *length);

#endif
