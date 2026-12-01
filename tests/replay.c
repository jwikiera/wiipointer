/* See replay.h.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#include "replay.h"

#include "wiipointer/wiipointer.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

const char *const wpr_field_names[WPR_FIELDS] = {
    "pos.x", "pos.y", "pos_step.x", "pos_step.y", "pos_speed", "roll.x", "roll.y", "roll_step.x",
    "roll_step.y", "roll_speed", "dist", "dist_step", "dist_speed", "accel.x", "accel.y", "accel.z",
    "accel_magnitude", "accel_change", "pitch.x", "pitch.y"};

static float from_bits(unsigned long u)
{
    unsigned v = (unsigned)u;
    float f;
    memcpy(&f, &v, 4);
    return f;
}

static unsigned to_bits(float f)
{
    unsigned u;
    memcpy(&u, &f, 4);
    return u;
}

static void outputs(const wp_output *o, float v[WPR_FIELDS])
{
    const float a[WPR_FIELDS] = {o->pos.x, o->pos.y, o->pos_step.x, o->pos_step.y, o->pos_speed,
                                 o->roll.x, o->roll.y, o->roll_step.x, o->roll_step.y, o->roll_speed,
                                 o->dist, o->dist_step, o->dist_speed, o->accel[0], o->accel[1],
                                 o->accel[2], o->accel_magnitude, o->accel_change, o->pitch.x,
                                 o->pitch.y};
    memcpy(v, a, sizeof a);
}

int wpr_replay(char *text, wpr_result *res, int verbose)
{
    static wp_tracker t;
    wp_settings s;
    char *line = text;
    int i;

    memset(res, 0, sizeof *res);
    wp_settings_plain(&s, WP_BAR_ABOVE);
    wp_init(&t, &s, NULL);

    while (line && *line) {
        char *next = strchr(line, '\n'), *p = line + 2;
        if (next)
            *next++ = 0;
        if (line[0] == 'c') {
            wp_calibration cal;
            for (i = 0; i < 3; i++)
                cal.zero[i] = (uint16_t)strtol(p, &p, 10);
            for (i = 0; i < 3; i++)
                cal.unit[i] = (uint16_t)strtol(p, &p, 10);
            wp_set_calibration(&t, &cal);
        } else if (line[0] == 's') {
            float v[11];
            for (i = 0; i < 11; i++)
                v[i] = from_bits(strtoul(p, &p, 16));
            s.pointer.radius = v[0];
            s.pointer.gain = v[1];
            s.roll.radius = v[2];
            s.roll.gain = v[3];
            s.distance.radius = v[4];
            s.distance.gain = v[5];
            s.accel.radius = v[6];
            s.accel.gain = v[7];
            s.centre.x = v[8];
            s.centre.y = v[9];
            wp_set_settings(&t, &s);
            if (to_bits(t.gain) != to_bits(v[10])) {
                if (verbose)
                    printf("pointer gain %.9g, expected %.9g\n", t.gain, v[10]);
                res->gain_bad++;
            }
        } else if (line[0] == 'r') {
            wp_report r;
            const int ok = (int)strtol(p, &p, 10);
            const int has_accel = (int)strtol(p, &p, 10);
            const int has_ir = (int)strtol(p, &p, 10);
            memset(&r, 0, sizeof r);
            r.flags = (has_accel ? WP_HAS_ACCEL : 0) | (has_ir ? WP_HAS_IR : 0);
            for (i = 0; i < 3; i++)
                r.accel[i] = (uint16_t)strtol(p, &p, 10);
            for (i = 0; i < 4; i++) {
                r.ir[i].x = (uint16_t)strtol(p, &p, 10);
                r.ir[i].y = (uint16_t)strtol(p, &p, 10);
                strtol(p, &p, 10); /* size: not used */
            }
            wp_feed(&t, ok ? &r : NULL);
        } else if (line[0] == 'e') {
            const int status = (int)strtol(p, &p, 10);
            float mine[WPR_FIELDS];
            int same = 1;
            outputs(wp_get(&t), mine);
            res->reports++;
            if (status != t.out.status) {
                res->status_bad++;
                same = 0;
                if (verbose)
                    printf("#%ld status %d, expected %d\n", res->reports, t.out.status, status);
            }
            for (i = 0; i < WPR_FIELDS; i++) {
                const float want = from_bits(strtoul(p, &p, 16));
                if (to_bits(mine[i]) != to_bits(want)) {
                    if (verbose && res->field_bad[i] < 5)
                        printf("#%ld %s %.9g, expected %.9g\n", res->reports, wpr_field_names[i], mine[i], want);
                    res->field_bad[i]++;
                    same = 0;
                }
            }
            if (!same && !res->first_bad)
                res->first_bad = res->reports;
            res->exact += same;
        }
        line = next;
    }
    return res->reports > 0 && res->exact == res->reports && !res->gain_bad;
}
