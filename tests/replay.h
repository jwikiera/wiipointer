/* Replay recorded Wii Remote reports through the tracker and compare every output with what the
 * Wii computed, bit for bit. Shared by tests/vectors.c and the Wii demo's self-test.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#ifndef WIIPOINTER_REPLAY_H
#define WIIPOINTER_REPLAY_H

#define WPR_FIELDS 20

typedef struct {
    long reports, exact;        /* reports compared, of which every output was bit-exact */
    long first_bad;             /* the first report that was not (0: none) */
    long status_bad;
    long field_bad[WPR_FIELDS];
    int gain_bad;               /* settings whose pointer gain differed */
} wpr_result;

extern const char *const wpr_field_names[WPR_FIELDS];

/* text: a whole .vec file, NUL-terminated; it is cut into lines in place. verbose: print the
 * first few differences of each field. Returns 1 if everything matched. */
int wpr_replay(char *text, wpr_result *res, int verbose);

#endif
