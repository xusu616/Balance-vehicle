#include "remote_control.h"
#include "motor.h"
#include <assert.h>
#include <stdio.h>

static void Check(RemoteControl *s, int left, int right)
{
    assert(s->output_left == left && s->output_right == right);
}

int main(void)
{
    RemoteControl s;
    RemoteControl_Init(&s);
    assert(RemoteControl_Request(&s, 'F', 100));
    RemoteControl_Update(&s, 110);
    Check(&s, 0, 0); /* Preview cannot drive. */
    assert(s.target_left == 250 && s.target_right == 250);
    RemoteControl_Arm(&s, 120);
    RemoteControl_Update(&s, 130);
    Check(&s, 0, 0); /* No replay on arm. */
    RemoteControl_Request(&s, 'F', 140);
    RemoteControl_Update(&s, 150);
    Check(&s, 250, 250);
    assert(!RemoteControl_Update(&s, 290));
    Check(&s, 250, 250);
    assert(!RemoteControl_Update(&s, 390));
    Check(&s, 125, 125);
    RemoteControl_Stop(&s, 400); /* S late in a tap cannot extend the deadline. */
    assert(!RemoteControl_Update(&s, 489));
    Check(&s, 1, 1);
    assert(RemoteControl_Update(&s, 490)); /* Exact 350ms boundary. */
    assert(s.enabled && !s.target_left && !s.target_right);
    Check(&s, 0, 0);
    assert(!RemoteControl_Update(&s, 1500));
    Check(&s, 0, 0);
    RemoteControl_Request(&s, 'F', 1510);
    RemoteControl_Update(&s, 1520);
    Check(&s, 250, 250); /* Second tap without another E. */
    assert(RemoteControl_Update(&s, 1860));
    RemoteControl_Request(&s, 'B', 1870);
    RemoteControl_Update(&s, 1880);
    Check(&s, 0, 0); /* Reversal rest still applies after timeout. */
    assert(RemoteControl_Update(&s, 2220));
    RemoteControl_Update(&s, 2900);
    Check(&s, 0, 0); /* No delayed motion from the expired tap. */
    RemoteControl_Disarm(&s, 2910);
    RemoteControl_Request(&s, 'F', 2920);
    RemoteControl_Update(&s, 2930);
    assert(!s.enabled);
    Check(&s, 0, 0); /* X or a fault requires E again. */

    const uint8_t commands[] = {'F', 'B', 'L', 'R'};
    const int left[] = {250, -250, -250, 250};
    const int right[] = {250, -250, 250, -250};
    for (unsigned int i = 0; i < 4; ++i) {
        RemoteControl_Init(&s);
        RemoteControl_Arm(&s, 0);
        RemoteControl_Request(&s, commands[i], 0);
        RemoteControl_Update(&s, 10);
        Check(&s, left[i], right[i]);
        assert(Motor_ElectricalDuty(MOTOR_LEFT, s.output_left) == left[i]);
        assert(Motor_ElectricalDuty(MOTOR_RIGHT, s.output_right) == -right[i]);
        RemoteControl_Stop(&s, 50);
        for (unsigned t = 50; t < 250; t += 10) {
            assert(!RemoteControl_Update(&s, t));
            Check(&s, left[i] * (250 - (int)t) / 200, right[i] * (250 - (int)t) / 200);
            RemoteControl_Stop(&s, t); /* Repeated S cannot extend the ramp. */
        }
        assert(RemoteControl_Update(&s, 250));
        Check(&s, 0, 0);
        assert(s.enabled);
        RemoteControl_Request(&s, commands[i], 300);
        RemoteControl_Update(&s, 310);
        RemoteControl_Stop(&s, 320);
        RemoteControl_Update(&s, 350);
        RemoteControl_Disarm(&s, 351); /* X mid-ramp */
        Check(&s, 0, 0);
        assert(!s.enabled);
    }

    RemoteControl_Init(&s);
    RemoteControl_Arm(&s, 0);
    RemoteControl_Request(&s, 'F', 0);
    RemoteControl_Update(&s, 10);
    RemoteControl_Request(&s, 'B', 20);
    RemoteControl_Update(&s, 20);
    Check(&s, 0, 0);
    for (unsigned int t = 120; t < 1020; t += 100) {
        RemoteControl_Request(&s, 'B', t);
        RemoteControl_Update(&s, t);
        Check(&s, 0, 0);
    }
    RemoteControl_Request(&s, 'B', 1020);
    RemoteControl_Update(&s, 1020);
    Check(&s, -250, -250);
    RemoteControl_Stop(&s, 1030);
    RemoteControl_Update(&s, 1080);
    Check(&s, -187, -187);
    assert(s.enabled);
    RemoteControl_Request(&s, 'F', 1100);
    RemoteControl_Update(&s, 1100);
    Check(&s, 0, 0); /* S cannot bypass the reversal rest. */
    RemoteControl_Stop(&s, 1200);
    assert(s.left_stopped_ms == 1100); /* Repeated S must not extend rest. */
    RemoteControl_Request(&s, 'F', 2030);
    RemoteControl_Update(&s, 2030);
    Check(&s, 0, 0);
    RemoteControl_Update(&s, 2100);
    Check(&s, 250, 250);
    assert(!RemoteControl_Request(&s, 'z', 2110));
    RemoteControl_Disarm(&s, 2120);
    RemoteControl_Arm(&s, 2130);
    Check(&s, 0, 0);
    assert(!s.target_left && !s.target_right);

    /* Tick wrap, and delayed servicing cannot make old packets look fresh. */
    RemoteControl_Init(&s);
    RemoteControl_Arm(&s, UINT32_MAX - 200U);
    RemoteControl_Request(&s, 'F', UINT32_MAX - 100U);
    assert(!RemoteControl_Update(&s, 248U));
    Check(&s, 1, 1);
    assert(RemoteControl_Update(&s, 249U));
    Check(&s, 0, 0);
    RemoteControl_Arm(&s, 1000);
    RemoteControl_Request(&s, 'R', 1000);
    assert(RemoteControl_Update(&s, 1500));
    Check(&s, 0, 0);
    puts("remote control: preview, repeated taps, soft stop, right inversion, stop, disarm, reversal and tick wrap OK");
    return 0;
}
