/* wiipointer: buttons and events, shared by the backends that talk to remotes (linux.h, hid.h).
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#ifndef WIIPOINTER_REMOTE_H
#define WIIPOINTER_REMOTE_H

#include "wiipointer.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    WP_BUTTON_A, WP_BUTTON_B, WP_BUTTON_ONE, WP_BUTTON_TWO,
    WP_BUTTON_PLUS, WP_BUTTON_MINUS, WP_BUTTON_HOME,
    WP_BUTTON_UP, WP_BUTTON_DOWN, WP_BUTTON_LEFT, WP_BUTTON_RIGHT, /* d-pad, remote pointing ahead */
    WP_BUTTON_C, WP_BUTTON_Z,                                      /* Nunchuk */
    WP_BUTTON_COUNT
} wp_button;

/* "A", "B", "1", "2", "PLUS", "MINUS", "HOME", "UP", "DOWN", "LEFT", "RIGHT", "C", "Z" */
const char *wp_button_name(wp_button b);
int wp_button_from_name(const char *name); /* -1 if unknown; case does not matter */

typedef enum {
    WP_EVENT_CONNECTED = 1,     /* a remote was found and opened */
    WP_EVENT_DISCONNECTED,      /* it went away (held buttons are released first) */
    WP_EVENT_PRESSED,
    WP_EVENT_RELEASED,
    WP_EVENT_NUNCHUK_ATTACHED,
    WP_EVENT_NUNCHUK_DETACHED,
    WP_EVENT_MOTIONPLUS_ATTACHED,   /* active and calibrated from its memory (when asked for) */
    WP_EVENT_MOTIONPLUS_DETACHED
} wp_event_type;

typedef struct {
    wp_event_type type;
    wp_button button;           /* WP_EVENT_PRESSED, WP_EVENT_RELEASED */
} wp_event;

#ifdef __cplusplus
}
#endif

#endif
