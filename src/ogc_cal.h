/* Recovering the accelerometer calibration libogc keeps private (used by ogc.c; portable so the
 * desktop tests can check it).
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#ifndef WIIPOINTER_OGC_CAL_H
#define WIIPOINTER_OGC_CAL_H

#include <stdint.h>

/* Accelerometer calibration. libogc reads the remote's but only hands out
 * gforce = ((float)accel - (float)zero) / (float)unit. A reading leaves at most one zero per
 * unit that gives exactly that gforce, and the hand's slightest tremor rules out all but one. */
#define UNIT_MIN 60
#define UNIT_MAX 160

typedef struct {
    int n;                                  /* candidates left; -1 before the first reading */
    uint16_t zero[UNIT_MAX - UNIT_MIN + 1];
    uint8_t unit[UNIT_MAX - UNIT_MIN + 1];  /* minus UNIT_MIN */
} axis_cal;

static inline int gives(int accel, int zero, int unit, float gforce)
{
    return ((float)accel - (float)zero) / (float)unit == gforce;
}

/* Returns 1 when one candidate is left. */
static inline int learn_axis(axis_cal *a, int accel, float gforce)
{
    int i, k = 0;
    if (a->n < 0) {
        for (i = UNIT_MIN; i <= UNIT_MAX; i++) {
            const double z = (double)accel - (double)gforce * i;
            const int zero = (int)(z < 0 ? z - 0.5 : z + 0.5);
            if (zero >= 300 && zero <= 724 && gives(accel, zero, i, gforce)) {
                a->zero[k] = (uint16_t)zero;
                a->unit[k++] = (uint8_t)(i - UNIT_MIN);
            }
        }
    } else {
        for (i = 0; i < a->n; i++) {
            if (gives(accel, a->zero[i], a->unit[i] + UNIT_MIN, gforce)) {
                a->zero[k] = a->zero[i];
                a->unit[k++] = a->unit[i];
            }
        }
    }
    a->n = k ? k : -1; /* nothing fits: start over */
    return k == 1;
}

#endif
