#include "remote_control.h"

_Static_assert(REMOTE_RAMP_DOWN_MS > 0 && REMOTE_RAMP_DOWN_MS <= REMOTE_COMMAND_TIMEOUT_MS,
               "Ramp must fit inside the command watchdog");

static uint8_t Opposite(int16_t a, int16_t b)
{
    return (a < 0 && b > 0) || (a > 0 && b < 0);
}

static int16_t LimitDuty(int16_t value, int16_t limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

static void SetOutput(RemoteControl *s, int16_t left, int16_t right, uint32_t now)
{
    if (s->output_left != 0 && left == 0) s->left_stopped_ms = now;
    if (s->output_right != 0 && right == 0) s->right_stopped_ms = now;
    if (left != 0) s->last_left = left;
    if (right != 0) s->last_right = right;
    s->output_left = left;
    s->output_right = right;
}

void RemoteControl_Init(RemoteControl *s)
{
    *s = (RemoteControl){0};
}

void RemoteControl_Stop(RemoteControl *s, uint32_t now)
{
    if (s->target_left || s->target_right) s->stop_ms = now;
    s->forward = s->turn = 0;
    s->target_left = s->target_right = 0;
}

void RemoteControl_Disarm(RemoteControl *s, uint32_t now)
{
    RemoteControl_Stop(s, now);
    SetOutput(s, 0, 0, now);
    s->enabled = 0U;
}

void RemoteControl_Arm(RemoteControl *s, uint32_t now)
{
    RemoteControl_Disarm(s, now); /* Never replay a target received before arming. */
    s->enabled = 1U;
}

uint8_t RemoteControl_Request(RemoteControl *s, uint8_t command, uint32_t received_ms)
{
    int16_t forward = 0, turn = 0;
    switch (command) {
    case 'F': forward = REMOTE_DUTY_PERMILLE; break;
    case 'B': forward = -REMOTE_DUTY_PERMILLE; break;
    case 'L': turn = REMOTE_DUTY_PERMILLE; break;
    case 'R': turn = -REMOTE_DUTY_PERMILLE; break;
    default: return 0U;
    }
    s->forward = forward;
    s->turn = turn;
    s->target_left = forward - turn;
    s->target_right = forward + turn;
    s->received_ms = received_ms;
    return 1U;
}

uint8_t RemoteControl_Update(RemoteControl *s, uint32_t now)
{
    if (s->enabled == 0U) {
        SetOutput(s, 0, 0, now);
        return 0U;
    }
    /* A tap always ends by the original watchdog deadline. S can only shorten it. */
    const uint8_t stopping = !s->target_left && !s->target_right;
    if (stopping && !s->output_left && !s->output_right) return 0U;
    const uint32_t age = now - s->received_ms;
    const uint32_t elapsed = now - s->stop_ms;
    if (age >= REMOTE_COMMAND_TIMEOUT_MS || (stopping && elapsed >= REMOTE_RAMP_DOWN_MS)) {
        RemoteControl_Stop(s, now);
        SetOutput(s, 0, 0, now);
        return 1U;
    }
    uint32_t remaining = REMOTE_COMMAND_TIMEOUT_MS - age;
    if (stopping && remaining > REMOTE_RAMP_DOWN_MS - elapsed)
        remaining = REMOTE_RAMP_DOWN_MS - elapsed;
    if (remaining > REMOTE_RAMP_DOWN_MS) remaining = REMOTE_RAMP_DOWN_MS;
    const int16_t duty = (int16_t)(REMOTE_DUTY_PERMILLE * remaining / REMOTE_RAMP_DOWN_MS);
    if (stopping) {
        /* Ramp only wheels that were actually moving. Never revive a pending reversal. */
        SetOutput(s, LimitDuty(s->output_left, duty), LimitDuty(s->output_right, duty), now);
        return 0U;
    }
    if (Opposite(s->output_left, s->target_left) ||
        Opposite(s->output_right, s->target_right)) {
        SetOutput(s, 0, 0, now);
    }
    /* Both wheels coast for a full rest interval before either reverses. */
    if ((Opposite(s->last_left, s->target_left) && s->output_left == 0 &&
         (uint32_t)(now - s->left_stopped_ms) < REMOTE_REVERSAL_REST_MS) ||
        (Opposite(s->last_right, s->target_right) && s->output_right == 0 &&
         (uint32_t)(now - s->right_stopped_ms) < REMOTE_REVERSAL_REST_MS)) {
        SetOutput(s, 0, 0, now);
        return 0U;
    }
    SetOutput(s, LimitDuty(s->target_left, duty), LimitDuty(s->target_right, duty), now);
    return 0U;
}
