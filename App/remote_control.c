#include "remote_control.h"

static uint8_t Opposite(int16_t a, int16_t b)
{
    return (a < 0 && b > 0) || (a > 0 && b < 0);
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
    s->forward = s->turn = 0;
    s->target_left = s->target_right = 0;
    SetOutput(s, 0, 0, now);
}

void RemoteControl_Disarm(RemoteControl *s, uint32_t now)
{
    RemoteControl_Stop(s, now);
    s->enabled = 0U;
}

void RemoteControl_Arm(RemoteControl *s, uint32_t now)
{
    RemoteControl_Stop(s, now); /* Never replay a target received before arming. */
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
    if ((s->target_left != 0 || s->target_right != 0) &&
        (uint32_t)(now - s->received_ms) >= REMOTE_COMMAND_TIMEOUT_MS) {
        RemoteControl_Stop(s, now);
        return 1U;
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
    SetOutput(s, s->target_left, s->target_right, now);
    return 0U;
}
