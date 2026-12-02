/* Read a test vector file whole, through gzip if it ends in .gz. Shared by the test drivers.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#ifndef WIIPOINTER_SLURP_H
#define WIIPOINTER_SLURP_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define popen _popen
#define pclose _pclose
#endif

/* The whole file, decompressed if it ends in .gz. */
static char *slurp(const char *path)
{
    const size_t n = strlen(path);
    const int gz = n > 3 && !strcmp(path + n - 3, ".gz");
    char cmd[4096], *buf = NULL;
    size_t len = 0, cap = 0, got;
    FILE *f;

    if (gz) {
        snprintf(cmd, sizeof cmd, "gzip -dc \"%s\"", path);
        f = popen(cmd, "r");
    } else {
        f = fopen(path, "r");
    }
    if (!f)
        return NULL;
    do {
        if (len + 65536 + 1 > cap) {
            char *more = realloc(buf, cap = (cap + 65536) * 2);
            if (!more) {
                free(buf);
                buf = NULL;
                break;
            }
            buf = more;
        }
        got = fread(buf + len, 1, 65536, f);
        len += got;
    } while (got);
    if (buf)
        buf[len] = 0;
    if (gz)
        pclose(f);
    else
        fclose(f);
    return buf;
}

#endif
