/* Replay recorded Wii Remote reports through the tracker and compare every output with what the
 * Wii computed, bit for bit. Usage: vectors <file.vec[.gz]> [-v]
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#define _POSIX_C_SOURCE 200809L /* popen */
#include "replay.h"
#include "slurp.h"

int main(int argc, char **argv)
{
    wpr_result res;
    char *text;
    int ok, i;

    if (argc < 2) {
        fprintf(stderr, "usage: %s <file.vec[.gz]> [-v]\n", argv[0]);
        return 2;
    }
    text = slurp(argv[1]);
    if (!text) {
        perror(argv[1]);
        return 2;
    }
    ok = wpr_replay(text, &res, argc > 2 && !strcmp(argv[2], "-v"));
    free(text);
    printf("%s: %ld reports, %ld bit-exact", argv[1], res.reports, res.exact);
    if (res.exact != res.reports) {
        printf(" (first difference at report %ld)", res.first_bad);
        if (res.status_bad)
            printf("; status differs %ld times", res.status_bad);
        for (i = 0; i < WPR_FIELDS; i++)
            if (res.field_bad[i])
                printf("; %s %ld", wpr_field_names[i], res.field_bad[i]);
    }
    if (res.gain_bad)
        printf("; pointer gain differs %d times", res.gain_bad);
    printf("\n");
    return !ok;
}
