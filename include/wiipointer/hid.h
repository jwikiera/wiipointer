/* wiipointer over hidapi: Wii Remotes on Windows and macOS (and Linux, where linux.h, through the
 * kernel's driver, is the better choice).
 *
 * Talks to the remote directly: switches its camera on with the Wii's sensitivity settings, reads
 * its accelerometer calibration, sets up a Nunchuk (and, when asked, a MotionPlus, with a Nunchuk
 * passed through it), and feeds every report to a wp_tracker with the Wii's timing (each report
 * counts for as many 5 ms steps as it covers).
 *
 * Pair the remote in the system's Bluetooth settings first (the red SYNC button). macOS 26 asks
 * for a PIN that can't be typed (the remote's is binary); see the README.
 *
 *   wph_remote *remote = wph_open(&settings, NULL);
 *   for (;;) {
 *       wp_event ev[16];
 *       int n = wph_poll(remote, ev, 16);      once per frame; never blocks
 *       const wp_output *p = wph_pointer(remote);
 *   }
 *
 * Not thread-safe: use one remote from one thread. With the environment variable
 * WIIPOINTER_HID_DEBUG set, it logs the HID devices it sees and every report to stderr.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#ifndef WIIPOINTER_HID_H
#define WIIPOINTER_HID_H

#include "motionplus.h"
#include "remote.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const char *address;    /* use only this remote (as hidapi reports its serial number);
                               NULL: the first one found */
    unsigned leds;          /* player LEDs, bit 0 = LED 1; 0: LED 1 */
    /* use a MotionPlus (attachment or Wii Remote Plus) with these settings; NULL: leave it off */
    const wp_mp_settings *motionplus;
} wph_options;

typedef struct wph_remote wph_remote;

/* Start looking for a remote (every second until one is found). NULL only when out of memory. */
wph_remote *wph_open(const wp_settings *settings, const wph_options *options);
void wph_close(wph_remote *r);

/* Read everything the remote sent and update the tracker. Never blocks. Returns how many events
 * it stored in events (at most max; the rest wait for the next call). */
int wph_poll(wph_remote *r, wp_event *events, int max);
/* Block until the remote sends something, at most max_ms (-1: no limit). */
void wph_wait(wph_remote *r, int max_ms);

const wp_output *wph_pointer(wph_remote *r);
wp_tracker *wph_tracker(wph_remote *r);

int wph_connected(const wph_remote *r);
const char *wph_address(const wph_remote *r);         /* "" if unknown or not connected */
unsigned wph_held(const wph_remote *r);               /* bit (1u << wp_button) per held button */
int wph_nunchuk(const wph_remote *r, int *x, int *y); /* stick -128..127, y up; 0 if none */
int wph_calibrated(const wph_remote *r);              /* accelerometer calibration read */
int wph_rate(const wph_remote *r);                    /* reports per second: 100 on Linux,
                                                         about 66 on macOS */
/* The MotionPlus, fed and read every wph_poll, once active and its calibration read (NULL
 * otherwise): wp_mp_get for its rates, angle and direction, wp_mp_set_direction to recentre,
 * wp_mp_calibrating while the start-up calibration runs. */
wp_mp *wph_motionplus(wph_remote *r);
void wph_rumble(wph_remote *r, int on);
/* What is wrong, for the user ("" if nothing). */
const char *wph_problem(const wph_remote *r);

#ifdef __cplusplus
}
#endif

#endif
