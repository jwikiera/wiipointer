/* Button names for remote.h.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#include "wiipointer/remote.h"

#include <ctype.h>

static const char *const names[WP_BUTTON_COUNT] = {
    "A", "B", "1", "2", "PLUS", "MINUS", "HOME", "UP", "DOWN", "LEFT", "RIGHT", "C", "Z"};

const char *wp_button_name(wp_button b)
{
    return (unsigned)b < WP_BUTTON_COUNT ? names[b] : "?";
}

int wp_button_from_name(const char *name)
{
    int i, k;
    for (i = 0; i < WP_BUTTON_COUNT; i++) {
        for (k = 0; names[i][k] && toupper((unsigned char)name[k]) == names[i][k]; k++)
            ;
        if (!names[i][k] && !name[k])
            return i;
    }
    return -1;
}
