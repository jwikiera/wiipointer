/* Replay recorded MotionPlus reads (Wii Sports Resort) through wp_mp and compare every result with
 * the game's, bit for bit. Usage: mpls_vectors <file.vec[.gz]> [-v]
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#define _POSIX_C_SOURCE 200809L /* popen */
#include "wiipointer/motionplus.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define popen _popen
#define pclose _pclose
#endif

#define MAX_SAMPLES 64
#define FIELDS 24

static const char *const names[FIELDS] = {
    "rate.x", "rate.y", "rate.z", "angle.x", "angle.y", "angle.z", "dir.X.x", "dir.X.y", "dir.X.z",
    "dir.Y.x", "dir.Y.y", "dir.Y.z", "dir.Z.x", "dir.Z.y", "dir.Z.z", "zero.x", "zero.y", "zero.z",
    "calibrating", "steadiness", "zero play", "dir corrected", "acc corrected", "dpd corrected"};

static float bits(unsigned long u)
{
    unsigned v = (unsigned)u;
    float f;
    memcpy(&f, &v, 4);
    return f;
}

static unsigned ubits(float f)
{
    unsigned u;
    memcpy(&u, &f, 4);
    return u;
}

static FILE *open_vectors(const char *path)
{
    const size_t n = strlen(path);
    if (n > 3 && !strcmp(path + n - 3, ".gz")) {
        char cmd[4096];
        snprintf(cmd, sizeof cmd, "gzip -dc \"%s\"", path);
        return popen(cmd, "r");
    }
    return fopen(path, "r");
}

int main(int argc, char **argv)
{
    static char line[4096];
    const int verbose = argc > 2 && !strcmp(argv[2], "-v") ? 1 : argc > 2 && !strcmp(argv[2], "-vv") ? 2 : 0;
    wp_mp_settings s;
    wp_mp_calibration cal;
    wp_mp m;
    wp_mp_sample samples[MAX_SAMPLES];
    wp_output pointer;
    double dt = 0;
    int unit = 2, command = 0, n = 0, i;
    long reads = 0, exact = 0, first_bad = 0, field_bad[FIELDS] = {0};
    FILE *f;

    if (argc < 2) {
        fprintf(stderr, "usage: %s <file.vec[.gz]> [-v]\n", argv[0]);
        return 2;
    }
    f = open_vectors(argv[1]);
    if (!f) {
        perror(argv[1]);
        return 2;
    }
    wp_mp_settings_default(&s);
    wp_mp_init(&m, &s);
    memset(&pointer, 0, sizeof pointer);

    while (fgets(line, sizeof line, f)) {
        char *p = line + 2;
        if (line[0] == 'k') {
            wp_mp_range *r[2] = {&cal.fast, &cal.slow};
            int k;
            for (k = 0; k < 2; k++) {
                for (i = 0; i < 3; i++) {
                    r[k]->zero[i] = bits(strtoul(p, &p, 16));
                    r[k]->scale[i] = bits(strtoul(p, &p, 16));
                }
                r[k]->degrees = (int)strtol(p, &p, 10);
            }
            wp_mp_set_calibration(&m, &cal);
        } else if (line[0] == 's') {
            s.zero_play = (int)strtol(p, &p, 10);
            s.zero_play_param = bits(strtoul(p, &p, 16));
            s.zero_drift = (int)strtol(p, &p, 10);
            s.drift_tolerance = bits(strtoul(p, &p, 16));
            s.drift_window = (int)strtol(p, &p, 10);
            s.drift_rate = bits(strtoul(p, &p, 16));
            s.dir_correction = (int)strtol(p, &p, 10);
            s.dir_param = bits(strtoul(p, &p, 16));
            s.acc_correction = (int)strtol(p, &p, 10);
            s.acc_weight = bits(strtoul(p, &p, 16));
            s.acc_range = bits(strtoul(p, &p, 16));
            s.dpd_correction = (int)strtol(p, &p, 10);
            s.dpd_param = bits(strtoul(p, &p, 16));
            s.aiming = (int)strtol(p, &p, 10);
            s.sensor_height = bits(strtoul(p, &p, 16));
            s.bar_on_top = (int)strtol(p, &p, 10);
            s.damping = bits(strtoul(p, &p, 16));
            s.dir_gain = bits(strtoul(p, &p, 16));
            for (i = 0; i < 3; i++)
                s.degree_gain[i] = bits(strtoul(p, &p, 16));
            for (i = 0; i < 9; i++)
                s.reference[i / 3][i % 3] = bits(strtoul(p, &p, 16));
            wp_mp_set_settings(&m, &s);
        } else if (line[0] == 'a') {
            float v[3];
            for (i = 0; i < 3; i++)
                v[i] = bits(strtoul(p, &p, 16));
            wp_mp_set_angle(&m, v[0], v[1], v[2]);
        } else if (line[0] == 'd') {
            float d[3][3];
            for (i = 0; i < 9; i++)
                d[i / 3][i % 3] = bits(strtoul(p, &p, 16));
            wp_mp_set_direction(&m, (const float(*)[3])d);
        } else if (line[0] == 't') {
            unsigned long long u = strtoull(p, &p, 16);
            memcpy(&dt, &u, 8);
            unit = (int)strtol(p, &p, 10);
            command = (int)strtol(p, &p, 10);
            n = 0;
        } else if (line[0] == 'm' && n < MAX_SAMPLES) {
            samples[n].ok = (int)strtol(p, &p, 10);
            samples[n].flags = (unsigned)strtoul(p, &p, 16);
            samples[n].pitch = (int)strtol(p, &p, 10);
            samples[n].yaw = (int)strtol(p, &p, 10);
            samples[n].roll = (int)strtol(p, &p, 10);
            n++;
        } else if (line[0] == 'p') {
            for (i = 0; i < 3; i++)
                pointer.accel[i] = bits(strtoul(p, &p, 16));
            pointer.pos.x = bits(strtoul(p, &p, 16));
            pointer.pos.y = bits(strtoul(p, &p, 16));
            pointer.roll.x = bits(strtoul(p, &p, 16));
            pointer.roll.y = bits(strtoul(p, &p, 16));
            pointer.status = (int)strtol(p, &p, 10);
        } else if (line[0] == 'e') {
            float mine[FIELDS];
            int same = 1;
            wp_mp_command_done(&m, command);
            wp_mp_read(&m, samples, n, dt, unit, &pointer);
            memcpy(mine, m.out.rate, 3 * sizeof(float));
            memcpy(mine + 3, m.out.angle, 3 * sizeof(float));
            memcpy(mine + 6, m.out.dir, 9 * sizeof(float));
            memcpy(mine + 15, m.zero, 3 * sizeof(float));
            mine[18] = (float)m.calibrating;
            mine[19] = m.steadiness;
            mine[20] = m.zero_play_measure;
            memcpy(mine + 21, m.corrected, 3 * sizeof(float));
            reads++;
            for (i = 0; i < FIELDS; i++) {
                float want;
                if (i == 18)
                    want = (float)strtol(p, &p, 10);
                else
                    want = bits(strtoul(p, &p, 16));
                if (ubits(mine[i]) != ubits(want)) {
                    if (verbose && (field_bad[i] < 4 || verbose > 1))
                        printf("read %ld: %s %.9g, expected %.9g\n", reads, names[i], mine[i], want);
                    field_bad[i]++;
                    same = 0;
                }
            }
            if (!same && !first_bad)
                first_bad = reads;
            exact += same;
        }
    }
    printf("%s: %ld reads, %ld bit-exact", argv[1], reads, exact);
    if (exact != reads) {
        printf(" (first difference at read %ld)", first_bad);
        for (i = 0; i < FIELDS; i++)
            if (field_bad[i])
                printf("; %s %ld", names[i], field_bad[i]);
    }
    printf("\n");
    return exact != reads || !reads;
}
