/* Replay recorded Wii Remote reports through the tracker and compare every output with what the
 * Wii computed, bit for bit. Usage: vectors <file.vec[.gz]> [-v]
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#define _POSIX_C_SOURCE 200809L /* popen */
#include "wiipointer/wiipointer.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *names[20] = {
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

static void outputs(const wp_output *o, float v[20])
{
    const float a[20] = {o->pos.x, o->pos.y, o->pos_step.x, o->pos_step.y, o->pos_speed,
                         o->roll.x, o->roll.y, o->roll_step.x, o->roll_step.y, o->roll_speed,
                         o->dist, o->dist_step, o->dist_speed, o->accel[0], o->accel[1], o->accel[2],
                         o->accel_magnitude, o->accel_change, o->pitch.x, o->pitch.y};
    memcpy(v, a, sizeof a);
}

static FILE *open_vectors(const char *path)
{
    size_t n = strlen(path);
    if (n > 3 && !strcmp(path + n - 3, ".gz")) {
        char cmd[4096];
        snprintf(cmd, sizeof cmd, "gzip -dc '%s'", path);
        return popen(cmd, "r");
    }
    return fopen(path, "r");
}

int main(int argc, char **argv)
{
    static char line[4096];
    int verbose = argc > 2 && !strcmp(argv[2], "-v");
    long reports = 0, exact = 0, status_bad = 0, field_bad[20] = {0}, first_bad = 0;
    wp_settings s;
    wp_tracker t;
    FILE *f;
    int i, fail = 0;

    if (argc < 2) {
        fprintf(stderr, "usage: %s <file.vec[.gz]> [-v]\n", argv[0]);
        return 2;
    }
    f = open_vectors(argv[1]);
    if (!f) {
        perror(argv[1]);
        return 2;
    }
    wp_settings_plain(&s, WP_BAR_ABOVE);
    wp_init(&t, &s, NULL);

    while (fgets(line, sizeof line, f)) {
        char *p = line + 2;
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
                printf("pointer gain %.9g, expected %.9g\n", t.gain, v[10]);
                fail = 1;
            }
        } else if (line[0] == 'r') {
            wp_report r;
            int ok = (int)strtol(p, &p, 10);
            int has_accel = (int)strtol(p, &p, 10);
            int has_ir = (int)strtol(p, &p, 10);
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
            int status = (int)strtol(p, &p, 10), same = 1;
            float mine[20];
            outputs(wp_get(&t), mine);
            reports++;
            if (status != t.out.status) {
                status_bad++;
                same = 0;
                if (verbose)
                    printf("#%ld status %d, expected %d\n", reports, t.out.status, status);
            }
            for (i = 0; i < 20; i++) {
                const float want = from_bits(strtoul(p, &p, 16));
                if (to_bits(mine[i]) != to_bits(want)) {
                    if (verbose && field_bad[i] < 5)
                        printf("#%ld %s %.9g, expected %.9g\n", reports, names[i], mine[i], want);
                    field_bad[i]++;
                    same = 0;
                }
            }
            if (!same && !first_bad)
                first_bad = reports;
            exact += same;
        }
    }
    printf("%s: %ld reports, %ld bit-exact", argv[1], reports, exact);
    if (exact != reports) {
        printf(" (first difference at report %ld)", first_bad);
        if (status_bad)
            printf("; status differs %ld times", status_bad);
        for (i = 0; i < 20; i++)
            if (field_bad[i])
                printf("; %s %ld", names[i], field_bad[i]);
        fail = 1;
    }
    printf("\n");
    return fail || reports == 0;
}
