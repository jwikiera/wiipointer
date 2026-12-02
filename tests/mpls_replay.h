/* Replay recorded MotionPlus reads (Wii Sports Resort) through wp_mp and compare every result with
 * the game's, bit for bit. Shared by tests/mpls_vectors.c and the Wii demo's self-test.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#ifndef WIIPOINTER_MPLS_REPLAY_H
#define WIIPOINTER_MPLS_REPLAY_H

#define WPM_FIELDS 24

typedef struct {
    long reads, exact;          /* reads compared, of which every result was bit-exact */
    long first_bad;             /* the first read that was not (0: none) */
    long field_bad[WPM_FIELDS];
} wpm_result;

extern const char *const wpm_field_names[WPM_FIELDS];

/* text: a whole .vec file, NUL-terminated; it is cut into lines in place. verbose: 1 print the
 * first few differences of each field, 2 all of them. Returns 1 if everything matched. */
int wpm_replay(char *text, wpm_result *res, int verbose);

#endif
