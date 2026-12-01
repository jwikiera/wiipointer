/* wiipointer: the Wii's IR pointer, reproduced exactly.
 *
 * Feed it Wii Remote reports (IR camera dots and accelerometer readings, as the remote sends
 * them) and it computes the pointer the way Wii games do: same tracking of the sensor bar, same
 * filtering, same numbers, bit for bit. docs/SPEC.md describes every step.
 *
 * Portable C99, no allocation, no I/O. One wp_tracker per remote.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#ifndef WIIPOINTER_H
#define WIIPOINTER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_MSC_VER) && !defined(__cplusplus)
#define WP_INLINE __inline
#else
#define WP_INLINE inline
#endif

#define WP_VERSION_MAJOR 0
#define WP_VERSION_MINOR 1

typedef struct {
    float x, y;
} wp_vec2;

/* ---- Input ------------------------------------------------------------------------------- */

/* One camera slot, in the remote's own coordinates: x 0..1023 to the right of the picture,
 * y 0..767 upward. A slot with x > 1023 or y > 767 is empty (the remote sends 1023, 1023). */
typedef struct {
    uint16_t x, y;
} wp_dot;

enum {
    WP_HAS_ACCEL = 1, /* accel[] is valid */
    WP_HAS_IR = 2     /* ir[] is valid */
};

/* One report from the remote. */
typedef struct {
    unsigned flags;     /* WP_HAS_ACCEL | WP_HAS_IR */
    uint16_t accel[3];  /* raw 10-bit accelerometer readings x, y, z (0..1023) */
    wp_dot ir[4];
} wp_report;

/* The accelerometer's calibration, as stored in the remote's EEPROM at 0x0016. */
typedef struct {
    uint16_t zero[3];   /* reading at 0 g, per axis */
    uint16_t unit[3];   /* reading at 1 g minus reading at 0 g */
} wp_calibration;

/* Decode the 10 bytes read from EEPROM address 0x0016. Returns 0 (and leaves *cal alone) if the
 * checksum is wrong or an axis's range is implausible (under 50; remotes have about 100). */
int wp_calibration_parse(wp_calibration *cal, const uint8_t eeprom[10]);

/* The fallback (0 g = 512, 1 g = +100). Readings from an uncalibrated remote are far enough off
 * to make the tracker reject the sensor bar; without the real calibration, prefer feeding reports
 * without WP_HAS_ACCEL. */
void wp_calibration_default(wp_calibration *cal);

/* ---- Settings ---------------------------------------------------------------------------- */

/* A soft dead zone: changes smaller than radius per report are damped with the fourth power of
 * their size, larger ones pass. Radius 0, gain 1 passes everything through. */
typedef struct {
    float radius, gain;
} wp_filter;

typedef struct {
    wp_filter pointer, roll, distance, accel;
    wp_vec2 centre;        /* bar midpoint in the camera's view (x -1..1, y -0.75..0.75, down)
                              that puts the pointer in the centre of the screen */
    float bar_width;       /* metres between the sensor bar's light clusters: 0.20 */
    int sensitivity;       /* the Wii's sensor bar sensitivity, 1..5: bar ignored beyond 1 + it m */
    wp_vec2 bar_axis;      /* the sensor bar's direction in the camera view, remote level: (1, 0) */
    wp_vec2 gravity_axis;  /* gravity in the remote's x-z plane, remote level: (0, -1) */
} wp_settings;

typedef enum {
    WP_BAR_ABOVE = 0,
    WP_BAR_BELOW = 1
} wp_bar_position;

/* Wii Play: pointer filter radius 0.06, centre (0, -0.15) above the TV, (0, 0.35) below. */
void wp_settings_wii_play(wp_settings *s, wp_bar_position bar);
/* No filtering, centre (0, -0.2) above, (0, 0.2) below. */
void wp_settings_plain(wp_settings *s, wp_bar_position bar);

/* ---- Tracking ---------------------------------------------------------------------------- */

typedef enum {
    WP_LOST = 0,       /* no sensor bar */
    WP_BOTH = 2,       /* both ends of the bar seen */
    WP_ONE = 1,        /* one end seen, the other inferred, after both had been seen */
    WP_ONE_FIRST = -1  /* one end seen and inferred since the bar first came into view that way */
} wp_status;

typedef struct {
    int status;              /* wp_status */
    wp_vec2 pos;             /* pointer: (0, 0) centre of the screen, +-1 its edges, y down;
                                not clamped */
    wp_vec2 pos_step;        /* change of pos in the last report */
    float pos_speed;         /* length of pos_step */
    wp_vec2 roll;            /* (cos, sin) of the remote's roll, from the bar */
    wp_vec2 roll_step;
    float roll_speed;
    float dist;              /* metres to the bar */
    float dist_step;
    float dist_speed;
    float accel[3];          /* acceleration in g: x, y, z in the console's axes */
    float accel_magnitude;
    float accel_change;      /* length of the last change of accel */
    wp_vec2 pitch;           /* (cos, sin) of the remote's tilt from horizontal, from gravity */
} wp_output;

typedef struct {
    wp_vec2 p;
    int seen;      /* 1 seen in the camera, 0 inferred */
    int accepted;  /* usable for following */
} wp_end;

/* All fields are private; the struct is public so it can live anywhere without allocation. */
typedef struct {
    wp_settings settings;
    wp_calibration cal;
    float inv_unit[3];
    float gain;              /* pointer scale from the centre */
    float dist_k;            /* bar_width / tan(21 deg) */
    float dist_max;
    wp_output out;
    wp_end end[2];
    float span;              /* bar length in the view */
    wp_vec2 dir;             /* bar unit vector */
    float bar_dist;
    float trusted_span;
    float gravity[3];        /* last raw gravity vector */
    wp_vec2 grav_roll;
    wp_vec2 steady_point;
    int steady_count;
    int both_count;
    /* report repetition (wp_feed_at / wp_catch_up) */
    wp_report last;
    int have_last;
    double next_step;
} wp_tracker;

/* Start tracking. cal may be NULL (wp_calibration_default). */
void wp_init(wp_tracker *t, const wp_settings *s, const wp_calibration *cal);
/* Forget the bar and all motion, as after the remote reconnects. Settings stay. */
void wp_reset(wp_tracker *t);
void wp_set_settings(wp_tracker *t, const wp_settings *s);
void wp_set_calibration(wp_tracker *t, const wp_calibration *cal);

/* Move the centre; the pointer's gain follows (as large as keeps the screen inside the camera). */
void wp_set_centre(wp_tracker *t, wp_vec2 centre);
/* The centre that would put the pointer in the middle of the screen right now. Returns 0 while
 * no bar is tracked. Use it with wp_set_centre to recentre where the player points. */
int wp_current_centre(const wp_tracker *t, wp_vec2 *centre);

/* Process one report: one step of 5 ms. r == NULL means the report could not be read (the remote
 * is gone or sent an error): the bar is lost, nothing else changes. */
void wp_feed(wp_tracker *t, const wp_report *r);

/* Wiis receive a report every 5 ms; PCs every 10 ms, and drivers may suppress reports that did not
 * change. wp_feed_at keeps the Wii's timing: it repeats the previous report for every 5 ms step
 * that passed before `seconds` (the report's arrival on any monotonic clock), then processes r.
 * wp_catch_up(now) repeats the last report up to now; call it before reading the output. A repeat
 * is made 2.5 ms after it is due, so that a fresh report arriving a little late replaces it.
 * wp_repeat_due tells when wp_catch_up will next have work (-1: nothing to repeat). */
void wp_feed_at(wp_tracker *t, const wp_report *r, double seconds);
int wp_catch_up(wp_tracker *t, double seconds);
double wp_repeat_due(const wp_tracker *t);

static WP_INLINE const wp_output *wp_get(const wp_tracker *t)
{
    return &t->out;
}

/* ---- Placing the pointer on a screen ----------------------------------------------------- */

/* A menu cursor (as in Wii Play's menus): pos clamped to +-1 and spread over the whole screen.
 * Returns 0, leaving x and y alone, while status <= 0 (hide the cursor). */
int wp_map_cursor(const wp_output *o, float width, float height, float *x, float *y);

/* A crosshair (as in Wii Play's Shooting Range): the same pixels per unit on both axes, clamped
 * just inside the screen. Returns 0, leaving x and y alone, while status <= 0 (keep it there). */
int wp_map_crosshair(const wp_output *o, float width, float height, float *x, float *y);

/* The same crosshair without Wii Play's margins: it reaches every edge of the screen (for a
 * desktop pointer). */
int wp_map_crosshair_full(const wp_output *o, float width, float height, float *x, float *y);

#ifdef __cplusplus
}
#endif

#endif
