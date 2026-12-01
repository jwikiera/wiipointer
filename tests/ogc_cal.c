/* The Wii backend recovers each remote's accelerometer calibration from libogc's gforce values.
 * Simulate libogc for many remotes: the recovery must find the true calibration, quickly, and
 * never settle on a wrong one.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#include "../src/ogc_cal.h"

#include <stdio.h>
#include <stdlib.h>

static unsigned long long seed = 12345;

static int rnd(int lo, int hi)
{
    seed = seed * 6364136223846793005ULL + 1442695040888963407ULL;
    return lo + (int)((seed >> 33) % (unsigned long long)(hi - lo + 1));
}

/* what libogc's calculate_gforce hands out */
static float gforce(int accel, int zero, int unit)
{
    return ((float)accel - (float)zero) / (float)unit;
}

int main(void)
{
    int remote, failures = 0, worst = 0, total = 0;

    for (remote = 0; remote < 20000; remote++) {
        const int zero = rnd(460, 540), unit = rnd(85, 115), rest = rnd(-1, 1); /* 0 g, 1 g, -1 g */
        axis_cal a;
        int reading, solved = 0;
        a.n = -1;
        /* held in a hand: tremor moves the reading by a count or two */
        for (reading = 1; reading <= 200 && !solved; reading++) {
            const int accel = zero + rest * unit + rnd(-2, 2);
            solved = learn_axis(&a, accel, gforce(accel, zero, unit));
        }
        if (!solved || a.zero[0] != zero || a.unit[0] + UNIT_MIN != unit) {
            printf("remote %d (zero %d, unit %d): %s\n", remote, zero, unit,
                   solved ? "settled on a wrong calibration" : "never settled");
            failures++;
        }
        total += reading - 1;
        if (reading - 1 > worst)
            worst = reading - 1;
    }
    /* perfectly still: ambiguous, so it must not settle */
    {
        axis_cal a;
        int i, solved = 0;
        a.n = -1;
        for (i = 0; i < 100; i++)
            solved |= learn_axis(&a, 600, gforce(600, 500, 100));
        if (solved) {
            printf("settled without any change in the reading\n");
            failures++;
        }
    }
    printf("ogc_cal: %s (readings per axis: mean %.1f, worst %d)\n", failures ? "FAILED" : "ok",
           (double)total / 20000, worst);
    return failures != 0;
}
