/* wiipointer demo for the Wii: Wii Play's pointer on libogc, the MotionPlus, and a self-test that
 * this console computes both bit for bit like the games (Wii Play, Wii Sports Resort).
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <gccore.h>
#include <ogc/conf.h>
#include <wiiuse/wpad.h>
#include <zlib.h>

#include "bar_above_vec_gz.h"
#include "bar_below_vec_gz.h"
#include "mpls_motion_vec_gz.h"
#include "mpls_replay.h"
#include "mpls_settings_vec_gz.h"
#include "replay.h"
#include "wiipointer/ogc.h"

static GXRModeObj *rmode;
static u32 *fb;
static int fbw, fbh;

/* ---- Self-test --------------------------------------------------------------------------- */

typedef struct {
    s32 done, ok;
    s32 reports[2], exact[2];
    s32 reads[2], reads_exact[2];   /* MotionPlus */
} selftest_t;

/* Also read by the instrumented emulator at a breakpoint on wp_demo_selftest_done. */
volatile selftest_t wp_demo_selftest;

void __attribute__((noinline)) wp_demo_selftest_done(volatile selftest_t *r)
{
    __asm__ volatile("" : : "r"(r) : "memory");
}

static char *gunzip(const u8 *data, size_t size)
{
    const u32 n = data[size - 4] | data[size - 3] << 8 | data[size - 2] << 16 | (u32)data[size - 1] << 24;
    char *out = malloc(n + 1);
    z_stream z;
    int ret;

    if (!out)
        return NULL;
    memset(&z, 0, sizeof z);
    if (inflateInit2(&z, 16 + MAX_WBITS) != Z_OK) {
        free(out);
        return NULL;
    }
    z.next_in = (Bytef *)data;
    z.avail_in = (uInt)size;
    z.next_out = (Bytef *)out;
    z.avail_out = n;
    ret = inflate(&z, Z_FINISH);
    inflateEnd(&z);
    if (ret != Z_STREAM_END) {
        free(out);
        return NULL;
    }
    out[n] = 0;
    return out;
}

static void selftest(void)
{
    const u8 *data[2] = {bar_above_vec_gz, bar_below_vec_gz};
    const size_t size[2] = {bar_above_vec_gz_size, bar_below_vec_gz_size};
    int i, ok = 1;

    for (i = 0; i < 2; i++) {
        wpr_result r;
        char *text = gunzip(data[i], size[i]);
        memset(&r, 0, sizeof r);
        if (text) {
            ok &= wpr_replay(text, &r, 0);
            free(text);
        } else {
            ok = 0;
        }
        wp_demo_selftest.reports[i] = (s32)r.reports;
        wp_demo_selftest.exact[i] = (s32)r.exact;
    }
    for (i = 0; i < 2; i++) {
        static const u8 *const mdata[2] = {mpls_motion_vec_gz, mpls_settings_vec_gz};
        const size_t msize[2] = {mpls_motion_vec_gz_size, mpls_settings_vec_gz_size};
        wpm_result r;
        char *text = gunzip(mdata[i], msize[i]);
        memset(&r, 0, sizeof r);
        if (text) {
            ok &= wpm_replay(text, &r, 0);
            free(text);
        } else {
            ok = 0;
        }
        wp_demo_selftest.reads[i] = (s32)r.reads;
        wp_demo_selftest.reads_exact[i] = (s32)r.exact;
    }
    wp_demo_selftest.ok = ok;
    wp_demo_selftest.done = 1;
    wp_demo_selftest_done(&wp_demo_selftest);
}

/* ---- Drawing ----------------------------------------------------------------------------- */

static void put(int x, int y, u32 c)
{
    if (x >= 0 && y >= 0 && x < fbw && y < fbh)
        fb[y * (fbw / 2) + x / 2] = c; /* two pixels per word */
}

static void crosshair(int x, int y, u32 c)
{
    int d;
    for (d = -16; d <= 16; d++) {
        if (d > -5 && d < 5)
            continue;
        put(x + d, y, c);
        put(x + d, y + 1, c);
        put(x, y + d, c);
        put(x + 1, y + d, c);
    }
}

static void cursor(int x, int y, u32 c)
{
    int d;
    for (d = 0; d < 20; d++) { /* an arrow pointing up-left */
        put(x + d / 2, y + d, c);
        put(x + d, y + d / 2, c);
        put(x + d, y + d, c);
    }
}

static void line(int row, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void line(int row, const char *fmt, ...)
{
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    printf("\x1b[%d;2H%-74s", row, buf);
}

/* ---- Main -------------------------------------------------------------------------------- */

int main(void)
{
    const char *const status_names[] = {"one end seen, other inferred (first sight)", "not seen",
                                        "one end seen, other inferred", "both ends seen"};
    const int wide = CONF_GetAspectRatio() == CONF_ASPECT_16_9;
    const int bar_top = CONF_GetSensorBarPosition() == CONF_SENSORBAR_TOP;
    const float W = wide ? 480.0f * 16.0f / 9.0f : 640.0f, H = 480.0f; /* the screen's shape */
    static const float identity[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    int style_cursor = 0, mark_x = -100, mark_y = -100, mark_cursor = 0;
    float x = W / 2, y = H / 2;
    wp_mp_settings mp_settings;

    VIDEO_Init();
    rmode = VIDEO_GetPreferredMode(NULL);
    fb = MEM_K0_TO_K1(SYS_AllocateFramebuffer(rmode));
    fbw = rmode->fbWidth;
    fbh = rmode->xfbHeight;
    console_init(fb, 0, 0, fbw, fbh, fbw * VI_DISPLAY_PIX_SZ);
    VIDEO_Configure(rmode);
    VIDEO_SetNextFramebuffer(fb);
    VIDEO_SetBlack(false);
    VIDEO_Flush();
    VIDEO_WaitVSync();
    if (rmode->viTVMode & VI_NON_INTERLACE)
        VIDEO_WaitVSync();

    WPAD_Init();
    WPAD_SetDataFormat(WPAD_CHAN_ALL, WPAD_FMT_BTNS_ACC_IR);
    wpo_init(NULL);
    wp_mp_settings_default(&mp_settings);
    mp_settings.aiming = 1;                 /* as Wii Sports Resort runs it */
    mp_settings.bar_on_top = bar_top;
    wpo_set_motionplus(0, &mp_settings);

    printf("\x1b[2J");
    line(2, "wiipointer: Wii Play's pointer on libogc");
    line(8, "Self-test: running...");
    VIDEO_WaitVSync();
    selftest();

    for (;;) {
        const wp_output *o;
        u32 down;
        int shown, px, py;

        wpo_scan();
        down = WPAD_ButtonsDown(0);
        if (down & WPAD_BUTTON_HOME)
            break;
        if (down & WPAD_BUTTON_A)
            style_cursor = !style_cursor;
        if ((down & WPAD_BUTTON_2) && wpo_motionplus(0))
            wp_mp_set_direction(wpo_motionplus(0), identity);
        if (down & WPAD_BUTTON_1) {
            line(8, "Self-test: running...");
            VIDEO_WaitVSync();
            selftest();
        }

        o = wpo_pointer(0);
        if (style_cursor) {
            shown = wp_map_cursor(o, W, H, &x, &y);
        } else {
            wp_map_crosshair(o, W, H, &x, &y); /* keeps x, y while the bar is lost */
            shown = 1;
        }
        px = (int)(x * (float)fbw / W);
        py = (int)(y * (float)fbh / H);

        /* erase the old mark, draw the new one */
        if (mark_cursor)
            cursor(mark_x, mark_y, COLOR_BLACK);
        else
            crosshair(mark_x, mark_y, COLOR_BLACK);
        mark_x = shown ? px : -100;
        mark_y = shown ? py : -100;
        mark_cursor = style_cursor;
        if (style_cursor)
            cursor(mark_x, mark_y, COLOR_WHITE);
        else
            crosshair(mark_x, mark_y, o->status > 0 ? COLOR_WHITE : COLOR_GRAY);

        line(2, "wiipointer: Wii Play's pointer on libogc");
        if (wpo_connected(0))
            line(4, "Remote 1: %d reports/s%s, accelerometer %s", wpo_rate(0),
                 wpo_rate(0) && wpo_rate(0) < 150 ? " (200 refused; each report counted twice)" : "",
                 wpo_calibrated(0) ? "calibrated" : "calibrating (move the remote)");
        else
            line(4, "Remote 1: press 1 and 2, or SYNC");
        line(5, "Sensor bar: %s, %.2f m, roll %+.0f deg", status_names[o->status + 1], o->dist,
             atan2f(o->roll.y, o->roll.x) * 57.29578f);
        line(6, "Style: %s, sensor bar %s the TV (Wii settings), %s", style_cursor ? "menu cursor" : "Shooting Range crosshair",
             bar_top ? "above" : "below", wide ? "16:9" : "4:3");
        if (wpo_motionplus(0)) {
            const wp_mp *m = wpo_motionplus(0);
            const wp_mp_output *g = wp_mp_get(m);
            line(7, "MotionPlus: %+5.0f %+5.0f %+5.0f deg/s, aim %+.2f %+.2f %+.2f%s", g->rate[0] * 360.0f,
                 g->rate[1] * 360.0f, g->rate[2] * 360.0f, g->dir[2][0], g->dir[2][1], g->dir[2][2],
                 wp_mp_calibrating(m) ? ", calibrating (hold still)" : "");
        } else {
            line(7, "MotionPlus: none");
        }
        if (wp_demo_selftest.done) {
            line(8, "Self-test: %s  (pointer: bar above %d/%d, bar below %d/%d bit-exact)",
                 wp_demo_selftest.ok ? "PASS" : "FAIL", (int)wp_demo_selftest.exact[0],
                 (int)wp_demo_selftest.reports[0], (int)wp_demo_selftest.exact[1],
                 (int)wp_demo_selftest.reports[1]);
            line(9, "           (MotionPlus: motion %d/%d, settings %d/%d bit-exact)",
                 (int)wp_demo_selftest.reads_exact[0], (int)wp_demo_selftest.reads[0],
                 (int)wp_demo_selftest.reads_exact[1], (int)wp_demo_selftest.reads[1]);
        }
        line(11, "A: crosshair / cursor   1: self-test again   2: recentre MotionPlus   HOME: exit");
        VIDEO_WaitVSync();
    }
    WPAD_Shutdown();
    return 0;
}
