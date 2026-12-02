/* wiipointer for Wii homebrew: libogc's Wii Remote reports through the Wii's own pointer.
 *
 *   WPAD_Init();
 *   WPAD_SetDataFormat(WPAD_CHAN_ALL, WPAD_FMT_BTNS_ACC_IR);
 *   wpo_init(NULL);
 *   for (;;) {
 *       wpo_scan();                            instead of WPAD_ScanPads()
 *       if (wp_map_crosshair(wpo_pointer(0), 640, 480, &x, &y))
 *           ...
 *   }
 *
 * libogc's own ir.x / ir.y smooth the pointer with a rubber band, scale the camera picture
 * unevenly and leave remotes at 100 reports per second; this replaces all of that.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#ifndef WIIPOINTER_OGC_H
#define WIIPOINTER_OGC_H

#include "motionplus.h"
#include "wiipointer.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WPO_CHANS 4

/* Call after WPAD_Init(). settings NULL: Wii Play's, with the sensor bar position and the
 * sensitivity from the Wii's settings. */
void wpo_init(const wp_settings *settings);

/* Use instead of WPAD_ScanPads(), once per frame: feeds every report each remote sent since the
 * last call to its tracker. WPAD_ButtonsDown/Held/Up and WPAD_Data work as after WPAD_ScanPads().
 * Returns the number of reports read. */
int wpo_scan(void);

const wp_output *wpo_pointer(int chan);  /* NULL if chan is not 0..3 */
wp_tracker *wpo_tracker(int chan);
int wpo_connected(int chan);
/* Reports per second the remote sent over the last second: about 200, or 100 if it did not
 * accept the faster rate (each report is then processed twice, which keeps the Wii's timing). */
int wpo_rate(int chan);
/* 1 once the accelerometer calibration is known. libogc keeps it private, so it is worked out
 * from the first readings; until then the accelerometer is not used. */
int wpo_calibrated(int chan);

/* Use the MotionPlus of remote chan (attachment or Wii Remote Plus) with these settings, or stop
 * (NULL). libogc activates it alone (a Nunchuk plugged into it is not passed through) and keeps the
 * attachment's memory private, so its readings are converted with the console's default
 * calibration; the zero is learnt anyway (start-up calibration and zero drift). */
void wpo_set_motionplus(int chan, const wp_mp_settings *settings);
/* The MotionPlus of remote chan, fed and read every wpo_scan, while it reports (NULL otherwise). */
wp_mp *wpo_motionplus(int chan);

/* Ask remotes for 200 reports per second, as Wii games do (Bluetooth sniff mode with a 5 ms
 * interval); libogc alone leaves them at 100. On by default; applies to remotes that connect
 * afterwards. */
void wpo_set_fast_reports(int enable);

#ifdef __cplusplus
}
#endif

#endif
