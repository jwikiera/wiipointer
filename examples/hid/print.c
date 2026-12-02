/* The smallest wiipointer program on Windows, macOS or Linux (hidapi): prints what the remote does.
 * With the argument "motionplus" it also uses a MotionPlus.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "wiipointer/hid.h"

int main(int argc, char **argv)
{
    wp_settings settings;
    wp_mp_settings mp_settings;
    wph_options options = {0};
    wph_remote *remote;
    int frame = 0;

    wp_settings_wii_play(&settings, WP_BAR_ABOVE);
    if (argc > 1 && !strcmp(argv[1], "motionplus")) {
        wp_mp_settings_default(&mp_settings);
        mp_settings.aiming = 1;     /* as Wii Sports Resort runs it */
        options.motionplus = &mp_settings;
    }
    remote = wph_open(&settings, &options);
    if (!remote)
        return 1;
    printf("waiting for a Wii Remote (pair it in the Bluetooth settings first)\n");
    for (;;) {
        wp_event ev[16];
        int n, i, x, y;
        wph_wait(remote, 10);
        n = wph_poll(remote, ev, 16);
        for (i = 0; i < n; i++) {
            switch (ev[i].type) {
            case WP_EVENT_CONNECTED: printf("connected %s\n", wph_address(remote)); break;
            case WP_EVENT_DISCONNECTED: printf("disconnected\n"); break;
            case WP_EVENT_NUNCHUK_ATTACHED: printf("Nunchuk attached\n"); break;
            case WP_EVENT_NUNCHUK_DETACHED: printf("Nunchuk detached\n"); break;
            case WP_EVENT_MOTIONPLUS_ATTACHED: printf("MotionPlus attached: hold the remote still\n"); break;
            case WP_EVENT_MOTIONPLUS_DETACHED: printf("MotionPlus detached\n"); break;
            case WP_EVENT_PRESSED: printf("%s pressed\n", wp_button_name(ev[i].button)); break;
            case WP_EVENT_RELEASED: printf("%s released\n", wp_button_name(ev[i].button)); break;
            }
            if (ev[i].type == WP_EVENT_PRESSED && ev[i].button == WP_BUTTON_HOME) {
                wph_close(remote);
                return 0;
            }
        }
        if (wph_connected(remote) && ++frame % 20 == 0) {
            const wp_output *p = wph_pointer(remote);
            printf("status %2d  pos %+.3f %+.3f  dist %.2f m  roll %+4.0f deg  %d reports/s  accel %s",
                   p->status, p->pos.x, p->pos.y, p->dist, atan2f(p->roll.y, p->roll.x) * 57.29578f,
                   wph_rate(remote), wph_calibrated(remote) ? "calibrated" : "not calibrated");
            if (wph_nunchuk(remote, &x, &y))
                printf("  stick %+4d %+4d", x, y);
            if (wph_motionplus(remote)) {
                const wp_mp *m = wph_motionplus(remote);
                const wp_mp_output *o = wp_mp_get(m);
                printf("  gyro %+6.0f %+6.0f %+6.0f deg/s  aim %+.2f %+.2f %+.2f%s", o->rate[0] * 360.0f,
                       o->rate[1] * 360.0f, o->rate[2] * 360.0f, o->dir[2][0], o->dir[2][1], o->dir[2][2],
                       wp_mp_calibrating(m) ? "  calibrating" : "");
            }
            if (*wph_problem(remote))
                printf("  (%s)", wph_problem(remote));
            printf("\n");
            fflush(stdout);
        }
    }
}
