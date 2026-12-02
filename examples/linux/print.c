/* The smallest wiipointer program on Linux (hid-wiimote): prints what the remote does.
 * Arguments: "motionplus" to use a MotionPlus too (needs udev/70-wiipointer.rules for hidraw), a
 * Bluetooth address to pick a remote.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "wiipointer/linux.h"

int main(int argc, char **argv)
{
    static const float identity[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    wp_settings settings;
    wp_mp_settings mp_settings;
    wpl_options options;
    wpl_remote *remote;
    double next = 0;
    int a;

    wp_settings_wii_play(&settings, WP_BAR_ABOVE);
    memset(&options, 0, sizeof options);
    for (a = 1; a < argc; a++) {
        if (!strcmp(argv[a], "motionplus")) {
            wp_mp_settings_default(&mp_settings);
            mp_settings.aiming = 1;     /* as Wii Sports Resort runs it */
            options.motionplus = &mp_settings;
        } else {
            options.address = argv[a];
        }
    }
    remote = wpl_open(&settings, &options);
    if (!remote)
        return 1;
    printf("waiting for a Wii Remote (HOME quits, 2 recentres the MotionPlus)\n");
    for (;;) {
        wp_event ev[16];
        int n, i, x, y;
        wpl_wait(remote, 10);
        n = wpl_poll(remote, ev, 16);
        for (i = 0; i < n; i++) {
            switch (ev[i].type) {
            case WP_EVENT_CONNECTED: printf("connected %s\n", wpl_address(remote)); break;
            case WP_EVENT_DISCONNECTED: printf("disconnected\n"); break;
            case WP_EVENT_NUNCHUK_ATTACHED: printf("Nunchuk attached\n"); break;
            case WP_EVENT_NUNCHUK_DETACHED: printf("Nunchuk detached\n"); break;
            case WP_EVENT_MOTIONPLUS_ATTACHED: printf("MotionPlus attached: hold the remote still\n"); break;
            case WP_EVENT_MOTIONPLUS_DETACHED: printf("MotionPlus detached\n"); break;
            case WP_EVENT_PRESSED: printf("%s pressed\n", wp_button_name(ev[i].button)); break;
            case WP_EVENT_RELEASED: printf("%s released\n", wp_button_name(ev[i].button)); break;
            }
            if (ev[i].type == WP_EVENT_PRESSED && ev[i].button == WP_BUTTON_HOME) {
                wpl_close(remote);
                return 0;
            }
            if (ev[i].type == WP_EVENT_PRESSED && ev[i].button == WP_BUTTON_TWO && wpl_motionplus(remote))
                wp_mp_set_direction(wpl_motionplus(remote), identity);
        }
        if (wpl_connected(remote) && wpl_now() >= next) {
            const wp_output *p = wpl_pointer(remote);
            next = wpl_now() + 0.2;
            printf("status %2d  pos %+.3f %+.3f  roll %+4.0f deg", p->status, p->pos.x, p->pos.y,
                   atan2f(p->roll.y, p->roll.x) * 57.29578f);
            if (wpl_nunchuk(remote, &x, &y))
                printf("  stick %+4d %+4d", x, y);
            if (wpl_motionplus(remote)) {
                const wp_mp *m = wpl_motionplus(remote);
                const wp_mp_output *o = wp_mp_get(m);
                printf("  gyro %+6.0f %+6.0f %+6.0f deg/s  aim %+.2f %+.2f %+.2f%s", o->rate[0] * 360.0f,
                       o->rate[1] * 360.0f, o->rate[2] * 360.0f, o->dir[2][0], o->dir[2][1], o->dir[2][2],
                       wp_mp_calibrating(m) ? "  calibrating" : "");
            }
            if (*wpl_problem(remote))
                printf("  (%s)", wpl_problem(remote));
            printf("\n");
            fflush(stdout);
        }
    }
}
