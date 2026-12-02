/* Checks of the core API beyond the recorded vectors: calibration, gain, the code paths the
 * recordings don't reach, report timing, recentring and screen mapping.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#include "wiipointer/wiipointer.h"
#include "wiipointer/motionplus.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #cond);        \
            failures++;                                                      \
        }                                                                    \
    } while (0)

static unsigned bits(float f)
{
    unsigned u;
    memcpy(&u, &f, 4);
    return u;
}

static const wp_calibration level_cal = {{500, 500, 500}, {100, 100, 100}};

/* A report from a level remote (1 g on z) seeing the given dots (x, y pairs; -1 ends). */
static wp_report report(const int *dots)
{
    wp_report r;
    int i;
    memset(&r, 0, sizeof r);
    r.flags = WP_HAS_ACCEL | WP_HAS_IR;
    r.accel[0] = 500;
    r.accel[1] = 500;
    r.accel[2] = 600;
    for (i = 0; i < 4; i++) {
        r.ir[i].x = r.ir[i].y = 1023;
        if (dots && dots[2 * i] >= 0) {
            r.ir[i].x = (uint16_t)dots[2 * i];
            r.ir[i].y = (uint16_t)dots[2 * i + 1];
        } else {
            dots = NULL;
        }
    }
    return r;
}

static void feed(wp_tracker *t, const int *dots, int times)
{
    const wp_report r = report(dots);
    while (times--)
        wp_feed(t, &r);
}

static void test_calibration(void)
{
    static const uint8_t eeprom[10] = {0x78, 0x78, 0x78, 0x3e, 0x91, 0x91, 0x90, 0x03, 0x40, 0xf0};
    uint8_t bad[10];
    wp_calibration c;
    memset(&c, 0, sizeof c);
    CHECK(wp_calibration_parse(&c, eeprom));
    CHECK(c.zero[0] == 483 && c.zero[1] == 483 && c.zero[2] == 482);
    CHECK(c.unit[0] == 97 && c.unit[1] == 97 && c.unit[2] == 97);
    memcpy(bad, eeprom, 10);
    bad[9] ^= 1;
    CHECK(!wp_calibration_parse(&c, bad));
    CHECK(c.zero[0] == 483);
}

static void test_gain(void)
{
    wp_settings s;
    wp_tracker t;
    wp_vec2 c = {0.0f, 0.0f};
    wp_settings_wii_play(&s, WP_BAR_ABOVE);
    wp_init(&t, &s, NULL);
    CHECK(bits(t.gain) == 0x40055555u); /* 2.0833333, as Wii Play */
    wp_settings_wii_play(&s, WP_BAR_BELOW);
    wp_set_settings(&t, &s);
    CHECK(bits(t.gain) == 0x40480000u); /* 3.125 */
    wp_set_centre(&t, c);
    CHECK(t.gain == 1.25f / 0.75f);
}

static void test_directions(void)
{
    static const int ahead[] = {460, 384, 564, 384, -1}, right[] = {420, 384, 524, 384, -1},
                     up[] = {460, 344, 564, 344, -1};
    wp_settings s;
    wp_tracker t;
    float x0, y0;
    wp_settings_plain(&s, WP_BAR_ABOVE);
    wp_init(&t, &s, &level_cal);
    feed(&t, ahead, 50);
    CHECK(wp_get(&t)->status == WP_BOTH);
    x0 = wp_get(&t)->pos.x;
    y0 = wp_get(&t)->pos.y;
    CHECK(fabsf(wp_get(&t)->roll.y) < 1e-6f);
    feed(&t, right, 1); /* turning right moves the dots left in the picture */
    CHECK(wp_get(&t)->pos.x > x0 + 0.1f);
    feed(&t, up, 1); /* tilting up moves them down (camera y grows upward) */
    CHECK(wp_get(&t)->pos.y < y0 - 0.1f);
}

static void test_duplicates(void)
{
    static const int dup[] = {460, 384, 460, 384, 564, 384, -1}, pair[] = {460, 384, 564, 384, -1};
    wp_settings s;
    wp_tracker a, b;
    wp_settings_plain(&s, WP_BAR_ABOVE);
    wp_init(&a, &s, &level_cal);
    wp_init(&b, &s, &level_cal);
    feed(&a, dup, 3);
    feed(&b, pair, 3);
    CHECK(wp_get(&a)->status == WP_BOTH);
    CHECK(bits(wp_get(&a)->pos.x) == bits(wp_get(&b)->pos.x));
}

static void test_one_end_first(void)
{
    /* one dot near the picture's right edge: the bar's other end is inferred beyond the edge */
    static const int right_edge[] = {950, 384, -1}, left_edge[] = {70, 384, -1};
    wp_settings s;
    wp_tracker t;
    wp_settings_plain(&s, WP_BAR_ABOVE);
    wp_init(&t, &s, &level_cal);
    feed(&t, right_edge, 1);
    CHECK(wp_get(&t)->status == WP_ONE_FIRST);
    CHECK(t.end[0].seen && !t.end[1].seen);
    wp_reset(&t);
    feed(&t, left_edge, 1);
    CHECK(wp_get(&t)->status == WP_ONE_FIRST);
    CHECK(!t.end[0].seen && t.end[1].seen);
    feed(&t, left_edge, 1); /* followed from then on */
    CHECK(wp_get(&t)->status == WP_ONE_FIRST);
    wp_feed(&t, NULL);
    CHECK(wp_get(&t)->status == WP_LOST);
}

static void test_timing(void)
{
    static const int pair[] = {460, 384, 564, 384, -1};
    const wp_report r = report(pair);
    wp_settings s;
    wp_tracker t;
    int n;
    wp_settings_wii_play(&s, WP_BAR_ABOVE);
    wp_init(&t, &s, &level_cal);
    CHECK(wp_repeat_due(&t) < 0);
    wp_feed_at(&t, &r, 100.0);
    CHECK(fabs(wp_repeat_due(&t) - 100.0075) < 1e-9);
    CHECK(wp_catch_up(&t, 100.0074) == 0);
    CHECK(wp_catch_up(&t, 100.0076) == 1);  /* the 5 ms step, repeated */
    wp_feed_at(&t, &r, 100.0101);           /* the next report: no extra repeat */
    CHECK(wp_catch_up(&t, 100.0101) == 0);
    CHECK(wp_catch_up(&t, 100.0400) == 5);  /* reports stopped: 200 Hz from the last one */
    n = wp_catch_up(&t, 200.0);             /* at most a second of steps after a pause */
    CHECK(n >= 199 && n <= 201);
    wp_feed_at(&t, NULL, 200.001);          /* gone: nothing to repeat */
    CHECK(wp_get(&t)->status == WP_LOST);
    CHECK(wp_catch_up(&t, 201.0) == 0);
}

static void test_recentre(void)
{
    static const int off[] = {600, 300, 704, 300, -1};
    wp_settings s;
    wp_tracker t;
    wp_vec2 c;
    wp_settings_plain(&s, WP_BAR_ABOVE);
    wp_init(&t, &s, &level_cal);
    CHECK(!wp_current_centre(&t, &c));
    feed(&t, off, 10);
    CHECK(fabsf(wp_get(&t)->pos.x) > 0.3f);
    CHECK(wp_current_centre(&t, &c));
    wp_set_centre(&t, c);
    feed(&t, off, 1);
    CHECK(wp_get(&t)->pos.x == 0.0f && wp_get(&t)->pos.y == 0.0f);
}

static void test_mapping(void)
{
    wp_output o;
    float x = -1, y = -1;
    memset(&o, 0, sizeof o);
    o.status = WP_BOTH;
    CHECK(wp_map_crosshair(&o, 1920, 1080, &x, &y) && x == 960 && y == 540);
    o.pos.x = 2;
    o.pos.y = 2;
    CHECK(wp_map_crosshair(&o, 1920, 1080, &x, &y));
    CHECK(fabsf(x - (960 + 0.965f * 960)) < 0.01f && fabsf(y - (540 + 0.985f * 1080 / 1920 * 960)) < 0.01f);
    CHECK(wp_map_crosshair(&o, 640, 480, &x, &y)); /* 4:3 */
    CHECK(fabsf(x - (320 + 0.985f * 320)) < 0.01f && fabsf(y - (240 + 0.98f * 480 / 640 * 320)) < 0.01f);
    CHECK(wp_map_crosshair_full(&o, 1920, 1080, &x, &y) && x == 1920 && y == 1080); /* every edge */
    o.pos.x = -2;
    o.pos.y = -2;
    CHECK(wp_map_crosshair_full(&o, 1920, 1080, &x, &y) && x == 0 && y == 0);
    o.pos.x = 0.5f;
    o.pos.y = -0.5f;
    CHECK(wp_map_crosshair_full(&o, 1920, 1080, &x, &y) && x == 1440 && y == 540 - 480);
    CHECK(wp_map_cursor(&o, 100, 100, &x, &y) && x == 75 && y == 25);
    o.status = WP_ONE_FIRST;
    CHECK(!wp_map_cursor(&o, 100, 100, &x, &y) && x == 75);
    o.status = WP_LOST;
    CHECK(!wp_map_crosshair(&o, 100, 100, &x, &y) && x == 75);
}

static void test_motionplus_api(void)
{
    static const float tilted[3][3] = {{0.0f, 1.0f, 0.0f}, {-1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    wp_mp_settings s;
    wp_mp m;
    wp_mp_settings_default(&s);
    CHECK(s.zero_drift && !s.zero_play && s.acc_correction && s.dpd_correction && !s.dir_correction);
    CHECK(s.drift_tolerance == 0.01f && s.drift_window == 200 && s.drift_rate == 0.02f && s.damping == 0.6f);
    wp_mp_drift_tight(&s);
    CHECK(s.drift_tolerance == 0.005f && s.drift_rate == 0.01f);
    wp_mp_drift_loose(&s);
    CHECK(s.drift_tolerance == 0.02f && s.drift_rate == 0.04f);
    wp_mp_init(&m, &s);
    CHECK(wp_mp_get(&m)->dir[0][0] == 1.0f && wp_mp_get(&m)->dir[2][2] == 1.0f && wp_mp_get(&m)->angle[1] == 0.0f);
    wp_mp_set_angle(&m, 0.25f, -0.5f, 1.0f);
    CHECK(wp_mp_get(&m)->angle[0] == 0.25f && wp_mp_get(&m)->angle[1] == -0.5f && wp_mp_get(&m)->angle[2] == 1.0f);
    wp_mp_set_direction(&m, tilted);
    CHECK(wp_mp_get(&m)->dir[0][1] == 1.0f && wp_mp_get(&m)->dir[1][0] == -1.0f);
    CHECK(!wp_mp_command_wanted(&m));   /* not calibrating */
    wp_mp_read(&m, NULL, 0, 0.005, 0, NULL);   /* no samples: nothing changes */
    CHECK(wp_mp_get(&m)->dir[0][1] == 1.0f);
}

int main(void)
{
    test_calibration();
    test_gain();
    test_directions();
    test_duplicates();
    test_one_end_first();
    test_timing();
    test_recentre();
    test_mapping();
    test_motionplus_api();
    printf("unit: %s\n", failures ? "FAILED" : "ok");
    return failures != 0;
}
