/* Replay recorded MotionPlus reads (Wii Sports Resort) through wp_mp and compare every result with
 * the game's, bit for bit. Usage: mpls_vectors <file.vec[.gz]> [-v|-vv]
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#define _POSIX_C_SOURCE 200809L /* popen */
#include "mpls_replay.h"
#include "slurp.h"

int main(int argc, char **argv)
{
    const int verbose = argc > 2 && !strcmp(argv[2], "-v") ? 1 : argc > 2 && !strcmp(argv[2], "-vv") ? 2 : 0;
    wpm_result res;
    char *text;
    int ok, i;

    if (argc < 2) {
        fprintf(stderr, "usage: %s <file.vec[.gz]> [-v|-vv]\n", argv[0]);
        return 2;
    }
    text = slurp(argv[1]);
    if (!text) {
        perror(argv[1]);
        return 2;
    }
    ok = wpm_replay(text, &res, verbose);
    free(text);
    printf("%s: %ld reads, %ld bit-exact", argv[1], res.reads, res.exact);
    if (res.exact != res.reads) {
        printf(" (first difference at read %ld)", res.first_bad);
        for (i = 0; i < WPM_FIELDS; i++)
            if (res.field_bad[i])
                printf("; %s %ld", wpm_field_names[i], res.field_bad[i]);
    }
    printf("\n");
    return !ok;
}
