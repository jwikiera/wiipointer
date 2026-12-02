/* wiipointer on Linux: a Wii Remote through the kernel's hid-wiimote driver.
 *
 * Finds the remote (and waits for one), reads its accelerometer calibration, merges the driver's
 * separate IR and accelerometer devices back into reports, feeds them to a wp_tracker at the Wii's
 * timing, and reports buttons and the Nunchuk.
 *
 * Needs read access to the remote's /dev/input/event* nodes (group "input" on most systems) and,
 * for the calibration and the MotionPlus, read-write access to its /dev/hidraw* node
 * (udev/70-wiipointer.rules).
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#ifndef WIIPOINTER_LINUX_H
#define WIIPOINTER_LINUX_H

#include "motionplus.h"
#include "remote.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const char *address;    /* use only this remote ("00:22:AA:8D:D8:66"); NULL: the first found */
    int grab;               /* take its buttons and Nunchuk away from other programs */
    /* use a MotionPlus (attachment or Wii Remote Plus) with these settings; NULL: leave it off.
     * Its raw reports and calibration come through the hidraw node: hid-wiimote's own MotionPlus
     * device drops the slow-range flags. */
    const wp_mp_settings *motionplus;
} wpl_options;

typedef struct wpl_remote wpl_remote;

/* Start looking for a remote. Returns NULL only when out of memory or file descriptors. */
wpl_remote *wpl_open(const wp_settings *settings, const wpl_options *options);
void wpl_close(wpl_remote *r);

/* A descriptor that becomes readable when there is input; then call wpl_poll. */
int wpl_fd(const wpl_remote *r);
/* Milliseconds until wpl_poll has work even without input (-1: none). For poll()'s timeout. */
int wpl_timeout(const wpl_remote *r);
/* Block until input or wpl_timeout passes, at most max_ms (-1: no limit). */
void wpl_wait(wpl_remote *r, int max_ms);

/* Read everything available and update the tracker. Never blocks. Returns how many events it
 * stored in events (at most max; the rest wait for the next call). */
int wpl_poll(wpl_remote *r, wp_event *events, int max);

/* The pointer, brought up to date (repeating the last report at the Wii's 200 Hz). */
const wp_output *wpl_pointer(wpl_remote *r);
wp_tracker *wpl_tracker(wpl_remote *r);

int wpl_connected(const wpl_remote *r);
const char *wpl_address(const wpl_remote *r);       /* "" while not connected */
unsigned wpl_held(const wpl_remote *r);             /* bit (1u << wp_button) per held button */
int wpl_nunchuk(const wpl_remote *r, int *x, int *y); /* stick -128..127, y up; 0 if none */
/* 1 if the accelerometer calibration was read and the accelerometer is in use. */
int wpl_calibrated(const wpl_remote *r);
/* The MotionPlus, fed and read every wpl_poll, while it is active and its calibration known
 * (NULL otherwise): wp_mp_get for its rates, angle and direction, wp_mp_set_direction to recentre,
 * wp_mp_calibrating while the start-up calibration runs. */
wp_mp *wpl_motionplus(wpl_remote *r);
/* Take the buttons and Nunchuk away from other programs (1) or share them (0). */
void wpl_set_grab(wpl_remote *r, int grab);
/* What is wrong, for the user ("" if nothing): missing permissions, no calibration. */
const char *wpl_problem(const wpl_remote *r);

/* The monotonic clock wpl uses, in seconds. */
double wpl_now(void);

#ifdef __cplusplus
}
#endif

#endif
