/*
 * Host-side unit tests for the HAL-free logic layer.
 * Build and run with `make test` from the repository root.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "bt_cmd.h"
#include "link_monitor.h"
#include "mecanum.h"
#include "odometry.h"
#include "pid.h"
#include "qr_frame.h"
#include "servo_slew.h"
#include "wit_frame.h"

static int failures;
static int checks;

#define CHECK(cond)                                                     \
    do                                                                  \
    {                                                                   \
        checks++;                                                       \
        if (!(cond))                                                    \
        {                                                               \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
            failures++;                                                 \
        }                                                               \
    } while (0)

static void check_near(double actual, double expected, double eps, const char *what)
{
    checks++;
    if (fabs(actual - expected) > eps)
    {
        printf("FAIL %s: expected %.6f, got %.6f\n", what, expected, actual);
        failures++;
    }
}

/* ---------------------------------------------------------------- mecanum */

static void test_mecanum(void)
{
    const double hl = 10.0, hw = 11.0; /* k = w * 21 */
    mecanum_wheel_t w;

    mecanum_solve(0.0, 0.0, 0.0, hl, hw, &w);
    check_near(w.fr, 0.0, 1e-9, "mecanum idle fr");
    check_near(w.fl, 0.0, 1e-9, "mecanum idle fl");
    check_near(w.bl, 0.0, 1e-9, "mecanum idle bl");
    check_near(w.br, 0.0, 1e-9, "mecanum idle br");

    /* straight forward: all wheels turn at the same speed */
    mecanum_solve(0.0, 1.0, 0.0, hl, hw, &w);
    check_near(w.fr, 1.0, 1e-9, "forward fr");
    check_near(w.fl, 1.0, 1e-9, "forward fl");
    check_near(w.bl, 1.0, 1e-9, "forward bl");
    check_near(w.br, 1.0, 1e-9, "forward br");

    /* strafe right: front-left and back-right drive, the others reverse */
    mecanum_solve(1.0, 0.0, 0.0, hl, hw, &w);
    check_near(w.fr, -1.0, 1e-9, "strafe fr");
    check_near(w.fl, 1.0, 1e-9, "strafe fl");
    check_near(w.bl, -1.0, 1e-9, "strafe bl");
    check_near(w.br, 1.0, 1e-9, "strafe br");

    /* pure rotation: left side against right side */
    mecanum_solve(0.0, 0.0, 1.0, hl, hw, &w);
    check_near(w.fr, 21.0, 1e-9, "spin fr");
    check_near(w.fl, 21.0, 1e-9, "spin fl");
    check_near(w.bl, -21.0, 1e-9, "spin bl");
    check_near(w.br, -21.0, 1e-9, "spin br");

    /* combined command */
    mecanum_solve(0.3, 0.4, -0.5, hl, hw, &w);
    check_near(w.fr, -10.4, 1e-9, "mixed fr");
    check_near(w.fl, -9.8, 1e-9, "mixed fl");
    check_near(w.bl, 10.6, 1e-9, "mixed bl");
    check_near(w.br, 11.2, 1e-9, "mixed br");

    /* the transform is linear, so solutions must add up */
    {
        mecanum_wheel_t a, b, ab;
        mecanum_solve(0.3, 0.4, -0.5, hl, hw, &a);
        mecanum_solve(-0.7, 1.2, 0.25, hl, hw, &b);
        mecanum_solve(-0.4, 1.6, -0.25, hl, hw, &ab);
        check_near(ab.fr, a.fr + b.fr, 1e-9, "superposition fr");
        check_near(ab.fl, a.fl + b.fl, 1e-9, "superposition fl");
        check_near(ab.bl, a.bl + b.bl, 1e-9, "superposition bl");
        check_near(ab.br, a.br + b.br, 1e-9, "superposition br");
    }
}

/* ---------------------------------------------------------------- bt_cmd */

static void test_bt_decode(void)
{
    bt_cmd_t c;

    c = bt_decode('f', true);
    CHECK(c.valid && c.is_press && c.key == 'F');

    c = bt_decode('F', true);
    CHECK(c.valid && !c.is_press && c.key == 'F');

    c = bt_decode('F', false);
    CHECK(c.valid && c.is_press && c.key == 'F');

    c = bt_decode('a', true);
    CHECK(c.is_press && c.key == 'A');
    c = bt_decode('A', true);
    CHECK(!c.is_press && c.key == 'A');

    c = bt_decode('z', true);
    CHECK(c.is_press && c.key == 'Z');
    c = bt_decode('Z', true);
    CHECK(!c.is_press && c.key == 'Z');

    /* digits and symbols are always presses and bypass case folding */
    c = bt_decode('1', true);
    CHECK(c.valid && c.is_press && c.key == '1');
    c = bt_decode('0', true);
    CHECK(c.valid && c.is_press && c.key == '0');
    c = bt_decode('+', true);
    CHECK(c.valid && c.is_press && c.key == '+');

    /* NUL is ignored by the firmware */
    c = bt_decode(0, true);
    CHECK(!c.valid);

    /* non-ASCII bytes pass through untouched */
    c = bt_decode(0x80, true);
    CHECK(c.valid && c.is_press && c.key == 0x80);
}

/* ------------------------------------------------------------ servo_slew */

static uint16_t clamp16(uint16_t v, uint16_t lo, uint16_t hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}

/* Original clip branch of TIM7_IRQHandler, verbatim semantics. */
static uint16_t ref_clip(uint16_t duty, uint16_t target, uint16_t step,
                         uint16_t lo, uint16_t hi)
{
    if (duty < target)
    {
        return clamp16((uint16_t)(duty + step), lo, hi);
    }
    if (duty > target)
    {
        uint16_t next = (duty > step) ? (uint16_t)(duty - step) : lo;
        return clamp16(next, lo, hi);
    }
    return duty;
}

/* Original turntable / platform branch, verbatim semantics. */
static uint16_t ref_smooth(uint16_t duty, uint16_t target, uint16_t step)
{
    if (duty < target)
    {
        uint16_t next = (uint16_t)(duty + step);
        if (next > target)
            next = target;
        return next;
    }
    if (duty > target)
    {
        if (duty > step)
            return (uint16_t)(duty - step);
        return target;
    }
    return duty;
}

static void test_servo_slew(void)
{
    static const uint16_t clip_targets[] = {150, 260};
    static const uint16_t turntable_targets[] = {70, 180, 210, 250};
    static const uint16_t platform_targets[] = {0, 135, 270};
    static const uint16_t steps[] = {1, 2, 5, 10, 30, 125};

    /* clip: pure slew followed by the 150..260 constrain of the original code.
       The one intentional deviation is covered separately below. */
    for (uint16_t t = 0; t < 2; t++)
        for (uint16_t d = 140; d <= 270; d++)
        {
            if (clip_targets[t] > d && clip_targets[t] - d == 1)
                continue;
            uint16_t got = clamp16(servo_slew(d, clip_targets[t], 2), 150, 260);
            uint16_t want = ref_clip(d, clip_targets[t], 2, 150, 260);
            CHECK(got == want);
        }

    /* Documented deviation: with a one-count gap the original rising branch
       overshoots past the target (149 -> 151) and then falls back by a full
       step (-> 149), jittering forever every 100 ms. servo_slew stops on the
       target instead. Unreachable with the shipped constants, kept as a test
       so the difference stays visible. */
    CHECK(ref_clip(149, 150, 2, 150, 260) == 151);
    CHECK(servo_slew(149, 150, 2) == 150);

    /* turntable and platform: no clamping inside the loop, as in the original */
    for (uint16_t t = 0; t < 4; t++)
        for (uint16_t s = 0; s < 6; s++)
            for (uint16_t d = 0; d <= 300; d++)
                CHECK(servo_slew(d, turntable_targets[t], steps[s]) ==
                      ref_smooth(d, turntable_targets[t], steps[s]));

    for (uint16_t t = 0; t < 3; t++)
        for (uint16_t s = 0; s < 6; s++)
            for (uint16_t d = 0; d <= 300; d++)
                CHECK(servo_slew(d, platform_targets[t], steps[s]) ==
                      ref_smooth(d, platform_targets[t], steps[s]));

    /* already on target: no jitter */
    CHECK(servo_slew(180, 180, 10) == 180);
    CHECK(servo_slew(0, 0, 2) == 0);
}

/* --------------------------------------------------------- link_monitor */

static void test_link_monitor(void)
{
    CHECK(!link_timed_out(10, 10, 1));
    CHECK(!link_timed_out(11, 10, 1));
    CHECK(link_timed_out(12, 10, 1));

    CHECK(!heartbeat_due(9, 8, 2));
    CHECK(heartbeat_due(10, 8, 2));

    /* 32-bit wrap must not produce a false timeout */
    CHECK(link_timed_out(1u, 0xFFFFFFFEu, 1u));
    CHECK(!link_timed_out(5u, 0xFFFFFFF0u, 100u));
    CHECK(heartbeat_due(2u, 0xFFFFFFFEu, 2u));
}

/* ------------------------------------------------------------ wit_frame */

static void test_wit_frame(void)
{
    uint8_t frame[WIT_FRAME_LEN];
    wit_frame_t parser;
    wit_sample_t sample;

    memset(frame, 0, sizeof(frame));
    frame[0] = 0x55;
    frame[1] = 0x52;
    frame[6] = 0x34;
    frame[7] = 0x12;
    frame[17] = 0x00;
    frame[18] = 0x40;

    memset(&parser, 0, sizeof(parser));
    for (int i = 0; i < WIT_FRAME_LEN - 1; i++)
        CHECK(!wit_feed(&parser, frame[i], &sample));

    CHECK(wit_feed(&parser, frame[WIT_FRAME_LEN - 1], &sample));
    CHECK(sample.yaw_raw == 0x4000);
    CHECK(sample.wz_raw == 0x1234);

    check_near(wit_yaw_deg(sample.yaw_raw), 90.0, 1e-4, "wit yaw 90deg");
    check_near(wit_wz(32767), 1999.94, 0.01, "wit wz scale");

    /* a false 0x55 followed by the wrong second byte must resync */
    memset(&parser, 0, sizeof(parser));
    CHECK(!wit_feed(&parser, 0x00, &sample));
    CHECK(!wit_feed(&parser, 0x55, &sample));
    CHECK(!wit_feed(&parser, 0x11, &sample));
    for (int i = 0; i < WIT_FRAME_LEN - 1; i++)
        wit_feed(&parser, frame[i], &sample);
    CHECK(wit_feed(&parser, frame[WIT_FRAME_LEN - 1], &sample));
    CHECK(sample.yaw_raw == 0x4000);

    /* negative angles survive the signed conversion */
    frame[17] = 0xF0;
    frame[18] = 0xFF;
    memset(&parser, 0, sizeof(parser));
    for (int i = 0; i < WIT_FRAME_LEN - 1; i++)
        wit_feed(&parser, frame[i], &sample);
    CHECK(wit_feed(&parser, frame[WIT_FRAME_LEN - 1], &sample));
    CHECK(sample.yaw_raw == -16);
}

/* ------------------------------------------------------------ qr_frame */

static void feed_string(qr_frame_t *parser, const char *s, int *decoded, int32_t *value)
{
    for (const char *p = s; *p; p++)
    {
        if (qr_feed(parser, (uint8_t)*p, value))
            (*decoded)++;
    }
}

static void test_qr_frame(void)
{
    qr_frame_t parser;
    int32_t value = 0;
    int decoded;

    memset(&parser, 0, sizeof(parser));
    decoded = 0;
    feed_string(&parser, "123+456", &decoded, &value);
    CHECK(decoded == 1);
    CHECK(value == 123456);

    memset(&parser, 0, sizeof(parser));
    decoded = 0;
    value = -1;
    feed_string(&parser, "123-456", &decoded, &value);
    CHECK(decoded == 0);
    CHECK(value == -1);

    memset(&parser, 0, sizeof(parser));
    decoded = 0;
    value = -1;
    feed_string(&parser, "12++456", &decoded, &value);
    CHECK(decoded == 0);
    CHECK(value == -1);

    /* a malformed window is dropped, the next one is parsed again */
    memset(&parser, 0, sizeof(parser));
    decoded = 0;
    value = 0;
    feed_string(&parser, "abcdefg", &decoded, &value);
    feed_string(&parser, "987+654", &decoded, &value);
    CHECK(decoded == 1);
    CHECK(value == 987654);
}

/* ------------------------------------------------- mecanum_forward */

static void test_mecanum_roundtrip(void)
{
    static const double hl = 10.0, hw = 11.0;
    static const double cases[][3] = {
        {0.0, 0.0, 0.0},
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0},
        {0.3, 0.4, -0.5},
        {-2.5, 7.0, 0.75},
    };

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        mecanum_wheel_t wheel;
        double vx, vy, w;
        mecanum_solve(cases[i][0], cases[i][1], cases[i][2], hl, hw, &wheel);
        mecanum_forward(&wheel, hl, hw, &vx, &vy, &w);
        check_near(vx, cases[i][0], 1e-9, "roundtrip vx");
        check_near(vy, cases[i][1], 1e-9, "roundtrip vy");
        check_near(w, cases[i][2], 1e-9, "roundtrip w");
    }
}

/* ---------------------------------------------------------------- pid */

static void test_pid(void)
{
    incremental_pid_t inc;
    position_pid_t pos;
    int i;

    CHECK(pid_limit(5.0f, 10.0f) == 5.0f);
    CHECK(pid_limit(-5.0f, 10.0f) == -5.0f);
    CHECK(pid_limit(15.0f, 10.0f) == 10.0f);
    CHECK(pid_limit(-15.0f, 10.0f) == -10.0f);

    /* incremental form accumulates Kp*de + Ki*e + Kd*dde */
    memset(&inc, 0, sizeof(inc));
    inc.Kp = 1.0f;
    inc.Ki = 0.5f;
    inc.Kd = 0.0f;
    inc.OutputMax = 1000.0f;

    incremental_pid_step(&inc, 10.0f, 0.0f);   /* e=10 -> +10 + 5  = 15 */
    check_near(inc.Output, 15.0, 1e-5, "inc step 1");
    incremental_pid_step(&inc, 10.0f, 4.0f);   /* e=6  -> -4 + 3   = 16 */
    check_near(inc.Output, 14.0, 1e-5, "inc step 2");
    incremental_pid_step(&inc, 10.0f, 10.0f);  /* e=0  -> -6       = 10 */
    check_near(inc.Output, 8.0, 1e-5, "inc step 3");

    memset(&inc, 0, sizeof(inc));
    inc.Kp = 100.0f;
    inc.OutputMax = 50.0f;
    incremental_pid_step(&inc, 100.0f, 0.0f);
    check_near(inc.Output, 50.0, 1e-5, "inc saturation");

    /* positional form: inside the dead zone the integral is active */
    memset(&pos, 0, sizeof(pos));
    pos.Kp = 1.0f;
    pos.Kd = 0.0f;
    pos.Ki = 0.1f;
    pos.I_outputMax = 100.0f;
    pos.OutputMax = 100.0f;

    position_pid_step(&pos, 10.0f, 0.0f, 300.0f);
    check_near(pos.Output, 11.0, 1e-5, "pos step 1");
    position_pid_step(&pos, 10.0f, 0.0f, 300.0f);
    check_near(pos.Output, 12.0, 1e-5, "pos step 2");

    /* outside the dead zone the integral is frozen */
    memset(&pos, 0, sizeof(pos));
    pos.Kp = 1.0f;
    pos.Ki = 0.1f;
    pos.I_outputMax = 100.0f;
    pos.OutputMax = 100.0f;
    position_pid_step(&pos, 10.0f, 0.0f, 1.0f);
    check_near(pos.Integral, 0.0, 1e-6, "pos dead zone integral");
    check_near(pos.Output, 10.0, 1e-5, "pos dead zone output");

    /* integral and output saturation */
    memset(&pos, 0, sizeof(pos));
    pos.Ki = 10.0f;
    pos.I_outputMax = 5.0f;
    pos.OutputMax = 3.0f;
    for (i = 0; i < 10; i++)
        position_pid_step(&pos, 10.0f, 0.0f, 300.0f);
    check_near(pos.Integral, 5.0, 1e-5, "pos integral clamp");
    check_near(pos.Output, 3.0, 1e-5, "pos output clamp");
}

/* ----------------------------------------------------------- odometry */

static void test_odometry(void)
{
    const float ec = 0.01f; /* cm per count  */
    const float dt = 0.01f; /* s per tick    */
    float dx, dy, vx, vy, heading;

    /* straight ahead: all wheels turn the same amount */
    odometry_step(100.0f, 100.0f, 100.0f, 0.0f, ec, dt, &dx, &dy, &vx, &vy, &heading);
    check_near(dx, 0.0, 1e-6, "odom forward dx");
    check_near(dy, 1.0, 1e-6, "odom forward dy");
    check_near(vx, 0.0, 1e-4, "odom forward vx");
    check_near(vy, 100.0, 1e-4, "odom forward vy");

    /* strafe right: fl and br positive, fr negative */
    odometry_step(-100.0f, 100.0f, 100.0f, 0.0f, ec, dt, &dx, &dy, &vx, &vy, &heading);
    check_near(dx, 1.0, 1e-6, "odom strafe dx");
    check_near(dy, 0.0, 1e-6, "odom strafe dy");

    /* the rotation term cancels out of both translation sums */
    odometry_step(-100.0f + 21.0f, 100.0f + 21.0f, 100.0f - 21.0f, 0.0f, ec, dt,
                  &dx, &dy, &vx, &vy, &heading);
    check_near(dx, 1.0, 1e-6, "odom spin-free dx");
    check_near(dy, 0.0, 1e-6, "odom spin-free dy");

    /* yaw 90 deg rotates the body-frame delta by -90 deg */
    odometry_step(-100.0f, 100.0f, 100.0f, 90.0f, ec, dt, &dx, &dy, &vx, &vy, &heading);
    check_near(dx, 0.0, 1e-6, "odom yaw90 dx");
    check_near(dy, -1.0, 1e-6, "odom yaw90 dy");

    /* yaw outside [0, 360) is normalised */
    odometry_step(100.0f, 100.0f, 100.0f, 450.0f, ec, dt, &dx, &dy, &vx, &vy, &heading);
    check_near(heading, 1.5707964f, 1e-5, "odom heading wrap");
}

/* --------------------------------------------------------- closed loop */

/*
 * Command -> inverse kinematics -> four incremental PIDs -> first-order
 * motor model -> forward kinematics. Checks that the control law converges
 * back to the commanded chassis velocity with the firmware's own gains.
 */
static void test_closed_loop(void)
{
    const double hl = 10.0, hw = 11.0;
    const float target_vx = 10.0f, target_vy = 20.0f, target_w = 0.2f;
    mecanum_wheel_t target, measured;
    incremental_pid_t pid[4];
    float speed[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float wheel_target[4];
    double vx = 0.0, vy = 0.0, w = 0.0;
    int i, step;

    mecanum_solve(target_vx, target_vy, target_w, hl, hw, &target);
    wheel_target[0] = (float)target.fr;
    wheel_target[1] = (float)target.fl;
    wheel_target[2] = (float)target.bl;
    wheel_target[3] = (float)target.br;

    /* firmware gains from Motor_parameter_Init() */
    for (i = 0; i < 4; i++)
    {
        memset(&pid[i], 0, sizeof(pid[i]));
        pid[i].Kp = 10.0f;
        pid[i].Ki = 3.0f;
        pid[i].Kd = 0.0f;
        pid[i].OutputMax = 5999.0f;
    }

    for (step = 0; step < 800; step++)
    {
        for (i = 0; i < 4; i++)
        {
            incremental_pid_step(&pid[i], wheel_target[i], speed[i]);
            /* first-order motor + gearbox: steady-state speed = 0.05 * PWM */
            speed[i] += 0.05f * (0.05f * pid[i].Output - speed[i]);
        }
    }

    measured.fr = speed[0];
    measured.fl = speed[1];
    measured.bl = speed[2];
    measured.br = speed[3];
    mecanum_forward(&measured, hl, hw, &vx, &vy, &w);

    check_near(vx, target_vx, fabs(target_vx) * 0.02 + 1e-3, "closed loop vx");
    check_near(vy, target_vy, fabs(target_vy) * 0.02 + 1e-3, "closed loop vy");
    check_near(w, target_w, fabs(target_w) * 0.02 + 1e-3, "closed loop w");

    for (i = 0; i < 4; i++)
        CHECK(fabs(speed[i]) < 3.0 * (fabs(wheel_target[i]) + 1.0));
}

int main(void)
{
    test_mecanum();
    test_mecanum_roundtrip();
    test_bt_decode();
    test_servo_slew();
    test_link_monitor();
    test_wit_frame();
    test_qr_frame();
    test_pid();
    test_odometry();
    test_closed_loop();

    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
