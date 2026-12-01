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

int main(void)
{
    test_mecanum();
    test_bt_decode();
    test_servo_slew();
    test_link_monitor();
    test_wit_frame();
    test_qr_frame();

    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
