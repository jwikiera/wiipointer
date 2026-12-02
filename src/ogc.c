/* wiipointer for Wii homebrew, on libogc's WPAD (wiiuse) and Bluetooth stack (libbte).
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#include "wiipointer/ogc.h"

#include "ogc_cal.h"

#include <string.h>

#include <bte/bd_addr.h>
#include <gccore.h>
#include <ogc/conf.h>
#include <ogc/lwp_watchdog.h>
#include <ogc/machine/processor.h>
#include <wiiuse/wpad.h>

/* libbte's list of open ACL links (only its leading fields are declared here) and its HCI Sniff
 * Mode command. libogc has no public API for either. */
struct wpo_hci_link {
    struct wpo_hci_link *next;
    struct bd_addr bdaddr;
};
extern struct wpo_hci_link *hci_active_links;
extern s8 hci_sniff_mode(struct bd_addr *bdaddr, u16 max_interval, u16 min_interval, u16 attempt,
                         u16 timeout);

typedef struct {
    wp_tracker tracker;
    int connected;
    axis_cal axis[3];
    int calibrated;
    int count;      /* reports since `since` */
    u64 since;
    int rate;
    int mp_wanted;
    int mp_on;      /* the last report came from an active MotionPlus */
    wp_mp mp;
} chan_t;

static chan_t s_chan[WPO_CHANS];
static wp_settings s_settings;
static int s_fast = 1;
static struct bd_addr s_asked[8];
static int s_nasked;

static void learn_calibration(chan_t *c, const WPADData *d)
{
    const int accel[3] = {d->accel.x, d->accel.y, d->accel.z};
    const float gforce[3] = {d->gforce.x, d->gforce.y, d->gforce.z};
    int i, solved = 0;
    for (i = 0; i < 3; i++)
        solved += learn_axis(&c->axis[i], accel[i], gforce[i]);
    if (solved == 3) {
        wp_calibration cal;
        for (i = 0; i < 3; i++) {
            cal.zero[i] = c->axis[i].zero[0];
            cal.unit[i] = (uint16_t)(c->axis[i].unit[0] + UNIT_MIN);
        }
        wp_set_calibration(&c->tracker, &cal);
        c->calibrated = 1;
    }
}

static void reset_chan(chan_t *c)
{
    const int mp_wanted = c->mp_wanted;
    const wp_mp_settings mp_settings = c->mp.s;
    int i;
    memset(c, 0, sizeof *c);
    wp_init(&c->tracker, &s_settings, NULL);
    c->mp_wanted = mp_wanted;
    wp_mp_init(&c->mp, &mp_settings);
    for (i = 0; i < 3; i++)
        c->axis[i].n = -1;
    c->since = gettime();
}

void wpo_set_fast_reports(int enable)
{
    s_fast = enable;
}

void wpo_init(const wp_settings *settings)
{
    int i;
    if (settings) {
        s_settings = *settings;
    } else {
        const s32 sens = CONF_GetIRSensitivity();
        wp_settings_wii_play(&s_settings, CONF_GetSensorBarPosition() == CONF_SENSORBAR_TOP ? WP_BAR_ABOVE
                                                                                         : WP_BAR_BELOW);
        if (sens >= 1 && sens <= 5)
            s_settings.sensitivity = (int)sens;
    }
    for (i = 0; i < WPO_CHANS; i++) {
        s_chan[i].mp_wanted = 0;
        wp_mp_settings_default(&s_chan[i].mp.s);
        reset_chan(&s_chan[i]);
    }
    s_nasked = 0;
}

void wpo_set_motionplus(int chan, const wp_mp_settings *settings)
{
    chan_t *c;
    if (chan < 0 || chan >= WPO_CHANS)
        return;
    c = &s_chan[chan];
    c->mp_wanted = settings != NULL;
    if (settings)
        wp_mp_init(&c->mp, settings);
    c->mp_on = 0;
    if (c->connected)
        WPAD_SetMotionPlus(chan, settings != NULL);
}

/* libwiiuse's motion_plus_event: rx pitch, ry roll, rz yaw; status bit 0 pitch, 1 yaw, 2 roll slow */
static void motionplus_report(chan_t *c, const WPADData *d, int steps)
{
    const double t = (double)ticks_to_microsecs(gettime()) * 1e-6;
    wp_mp_sample s;
    memset(&s, 0, sizeof s);
    if (d->err == WPAD_ERR_NONE) {
        const struct motion_plus_t *mp = &d->exp.mp;
        if (d->exp.type != EXP_MOTION_PLUS) {
            c->mp_on = 0;
            return;
        }
        if (!c->mp_on) {
            wp_mp_calibration cal;
            wp_mp_calibration_default(&cal);
            wp_mp_set_calibration(&c->mp, &cal);
            c->mp_on = 1;
        }
        s.ok = 1;
        s.pitch = mp->rx & 0x3FFF;
        s.roll = mp->ry & 0x3FFF;
        s.yaw = mp->rz & 0x3FFF;
        s.flags = (mp->status & 1 ? WP_MP_PITCH_SLOW : 0) | (mp->status & 2 ? WP_MP_YAW_SLOW : 0) |
                  (mp->status & 4 ? WP_MP_ROLL_SLOW : 0);
    } else if (!c->mp_on) {
        return;
    }
    while (steps--)
        wp_mp_push(&c->mp, &s, t);
}

static void on_report(s32 chan, const WPADData *d)
{
    chan_t *c;
    wp_report r;
    int i;

    if (chan < 0 || chan >= WPO_CHANS)
        return;
    c = &s_chan[chan];
    c->count++;
    if (c->mp_wanted)
        motionplus_report(c, d, c->rate > 0 && c->rate < 150 ? 2 : 1);
    if (d->err != WPAD_ERR_NONE) {
        wp_feed(&c->tracker, NULL);
        return;
    }
    memset(&r, 0, sizeof r);
    if (d->data_present & WPAD_DATA_ACCEL) {
        if (!c->calibrated)
            learn_calibration(c, d);
        if (c->calibrated) {
            r.flags |= WP_HAS_ACCEL;
            r.accel[0] = d->accel.x;
            r.accel[1] = d->accel.y;
            r.accel[2] = d->accel.z;
        }
    }
    if (d->data_present & WPAD_DATA_IR) {
        r.flags |= WP_HAS_IR;
        for (i = 0; i < 4; i++) {
            const ir_dot_t *dot = &d->ir.dot[i];
            r.ir[i].x = r.ir[i].y = 1023;
            if (dot->visible) {
                r.ir[i].x = (uint16_t)(1023 - dot->rx); /* wiiuse mirrors x */
                r.ir[i].y = (uint16_t)dot->ry;
            }
        }
    }
    wp_feed(&c->tracker, &r);
    /* a remote still at 100 reports per second: the second 5 ms step repeats the report */
    if (c->rate > 0 && c->rate < 150)
        wp_feed(&c->tracker, &r);
}

static int asked(const struct bd_addr *a)
{
    int i;
    for (i = 0; i < s_nasked; i++)
        if (!memcmp(&s_asked[i], a, sizeof *a))
            return 1;
    return 0;
}

/* Nintendo's Wii Remote library puts every remote's link in sniff mode with a 5 ms (8 slot)
 * interval, which makes the remote report every 5 ms. libogc allows sniff mode on its links but
 * never asks for it. */
static void ask_for_fast_reports(void)
{
    struct bd_addr open[8];
    struct wpo_hci_link *l;
    int n = 0, i;
    u32 level;

    _CPU_ISR_Disable(level);
    for (l = hci_active_links; l && n < 8; l = l->next) {
        open[n++] = l->bdaddr;
        if (s_fast && !asked(&l->bdaddr))
            hci_sniff_mode(&l->bdaddr, 8, 8, 1, 0);
    }
    _CPU_ISR_Restore(level);
    /* remember exactly the open links, so a remote that reconnects is asked again */
    for (i = 0; i < n; i++)
        s_asked[i] = open[i];
    s_nasked = n;
}

int wpo_scan(void)
{
    const u64 now = gettime();
    int i, n, any = 0;

    for (i = 0; i < WPO_CHANS; i++) {
        chan_t *c = &s_chan[i];
        u32 type;
        const int up = WPAD_Probe(i, &type) == WPAD_ERR_NONE;
        if (up && !c->connected) {
            reset_chan(c);
            c->connected = 1;
            if (c->mp_wanted)
                WPAD_SetMotionPlus(i, 1);
        } else if (!up && c->connected) {
            c->connected = 0;
            c->mp_on = 0;
            wp_feed(&c->tracker, NULL);
        }
        any |= up;
        if (diff_usec(c->since, now) >= 1000000) {
            c->rate = (int)((u64)c->count * 1000000 / diff_usec(c->since, now));
            c->count = 0;
            c->since = now;
        }
    }
    n = WPAD_ReadPending(WPAD_CHAN_ALL, on_report);
    for (i = 0; i < WPO_CHANS; i++) {
        chan_t *c = &s_chan[i];
        if (!c->mp_wanted)
            continue;
        /* libogc gives no way to send the MotionPlus the start-up calibration's command */
        if (wp_mp_command_wanted(&c->mp))
            wp_mp_command_done(&c->mp, 1);
        wp_mp_update(&c->mp, c->mp_on ? 0 : 2, wp_get(&c->tracker));
    }
    /* only once a remote is through libogc's handshake */
    if (any)
        ask_for_fast_reports();
    return n < 0 ? 0 : n;
}

const wp_output *wpo_pointer(int chan)
{
    return chan >= 0 && chan < WPO_CHANS ? wp_get(&s_chan[chan].tracker) : NULL;
}

wp_tracker *wpo_tracker(int chan)
{
    return chan >= 0 && chan < WPO_CHANS ? &s_chan[chan].tracker : NULL;
}

int wpo_connected(int chan)
{
    return chan >= 0 && chan < WPO_CHANS && s_chan[chan].connected;
}

int wpo_rate(int chan)
{
    return chan >= 0 && chan < WPO_CHANS ? s_chan[chan].rate : 0;
}

wp_mp *wpo_motionplus(int chan)
{
    return chan >= 0 && chan < WPO_CHANS && s_chan[chan].mp_on ? &s_chan[chan].mp : NULL;
}

int wpo_calibrated(int chan)
{
    return chan >= 0 && chan < WPO_CHANS && s_chan[chan].calibrated;
}
