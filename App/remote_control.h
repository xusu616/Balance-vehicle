#ifndef APP_REMOTE_CONTROL_H
#define APP_REMOTE_CONTROL_H

#include <stdint.h>

#define REMOTE_COMMAND_TIMEOUT_MS 350U
#define REMOTE_RAMP_DOWN_MS       200U
#define REMOTE_REVERSAL_REST_MS  1000U
#define REMOTE_DUTY_PERMILLE     250

typedef struct {
    uint8_t enabled;
    int16_t forward, turn;             /* Logical vehicle directions, PWM/1000. */
    int16_t target_left, target_right;
    int16_t output_left, output_right;
    int16_t last_left, last_right;
    uint32_t left_stopped_ms, right_stopped_ms;
    uint32_t received_ms, stop_ms;
} RemoteControl;

void RemoteControl_Init(RemoteControl *state);
void RemoteControl_Arm(RemoteControl *state, uint32_t now);
/* S starts a bounded ramp. Disarm always clears output immediately. */
void RemoteControl_Stop(RemoteControl *state, uint32_t now);
void RemoteControl_Disarm(RemoteControl *state, uint32_t now);
/* F/B/L/R only. Also records preview targets while disarmed. */
uint8_t RemoteControl_Request(RemoteControl *state, uint8_t command, uint32_t received_ms);
/* Returns 1 when a tap or a soft stop ends, keeping BENCH armed. */
uint8_t RemoteControl_Update(RemoteControl *state, uint32_t now);

#endif
