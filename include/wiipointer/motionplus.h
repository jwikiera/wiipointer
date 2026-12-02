/* wiipointer MotionPlus: the Wii's own MotionPlus processing (as in Wii Sports Resort), reproduced.
 *
 * Feed it the MotionPlus samples of each read, the time per sample, and the pointer's output for the
 * same read; it keeps the remote's rotation speed, the accumulated angle and the remote's direction
 * (an orthonormal matrix) the way Wii games compute them: factory calibration, smoothing, glitch
 * rejection, zero drift (the zero is re-learnt whenever the remote holds still), optional dead zone,
 * and corrections of the direction towards gravity (accelerometer) and the screen (pointer).
 *
 * Units: rates in turns per second (1 = 360 deg/s), angles in turns. Axis order pitch (x), yaw (y),
 * roll (z). Direction rows X, Y, Z are the remote's axes in the world; identity = level, pointing at
 * the screen.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#ifndef WIIPOINTER_MOTIONPLUS_H
#define WIIPOINTER_MOTIONPLUS_H

#include <stdint.h>

#include "wiipointer.h"

#ifdef __cplusplus
extern "C" {
#endif

/* The MotionPlus's factory calibration for one range, as the console derives it from the attachment's
 * memory: per axis (pitch, yaw, roll) the zero reading and the reading span for `degrees` deg/s. */
typedef struct {
    float zero[3];
    float scale[3];
    int degrees;
} wp_mp_range;

typedef struct {
    wp_mp_range fast, slow;
} wp_mp_calibration;

/* Decode the 32 bytes the MotionPlus keeps at 0x20 of its registers (0xA60020 before activation,
 * 0xA40020 once active), as the console does: per range zeros 5000 + u16/10, spans s16/10 moved
 * 4000 away from zero, degrees byte*6 (91 if 0), axis order in memory yaw, roll, pitch. Returns 0,
 * and the console's fallback (zeros 8192, spans 5333 fast / 5400 slow, 1200 / 270 degrees), when
 * the CRC-32 the block carries does not match. */
int wp_mp_calibration_parse(wp_mp_calibration *cal, const uint8_t block[32]);
void wp_mp_calibration_default(wp_mp_calibration *cal);

/* Slow-mode flags of a sample (the MotionPlus reports each axis in a fine or a coarse range). */
enum { WP_MP_ROLL_SLOW = 0x02, WP_MP_PITCH_SLOW = 0x04, WP_MP_YAW_SLOW = 0x08 };

typedef struct {
    int ok;            /* 0: the report could not be read */
    unsigned flags;    /* WP_MP_*_SLOW */
    int pitch, yaw, roll;  /* raw 14-bit readings */
} wp_mp_sample;

/* Decode the 6 extension bytes of a report while the MotionPlus is active. Returns 0 if they are
 * the passed-through extension's data instead (in passthrough mode the two alternate). */
int wp_mp_decode(const uint8_t ext[6], wp_mp_sample *s);

/* The MotionPlus register write behind the start-up calibration's command: 0x00 to 0xA400F2. */
#define WP_MP_COMMAND_ADDRESS 0xA400F2u

typedef struct {
    int zero_play;            float zero_play_param;      /* dead zone, turns/s */
    int zero_drift;           float drift_tolerance;      /* stillness tolerance, turns/s */
    int drift_window;         float drift_rate;           /* samples; zero follow rate */
    int dir_correction;       float dir_param;            /* pull towards `reference` */
    int acc_correction;       float acc_weight, acc_range;
    int dpd_correction;       float dpd_param;            /* pull towards the pointer */
    int aiming;               float sensor_height;        /* the pointer's settings (KPAD's) */
    int bar_on_top;
    float damping;            /* glitches continue the last change times this */
    float dir_gain;
    float degree_gain[3];
    float reference[3][3];    /* rows X, Y, Z */
} wp_mp_settings;

/* Nintendo's defaults: zero drift standard (0.01, 200, 0.02), no dead zone (0.005), corrections:
 * accelerometer (0.03, 0.4) and pointer (0.05) on, reference off (0.5); damping 0.6; gains 1. */
void wp_mp_settings_default(wp_mp_settings *s);
/* The zero drift presets (Nintendo's loose, standard, tight). */
void wp_mp_drift_loose(wp_mp_settings *s);
void wp_mp_drift_standard(wp_mp_settings *s);
void wp_mp_drift_tight(wp_mp_settings *s);

typedef struct {
    float rate[3];
    float angle[3];
    float dir[3][3];
} wp_mp_output;

#define WP_MP_QUEUE 16            /* samples kept between reads, like the console's ring */

/* All fields private. */
typedef struct {
    wp_mp_settings s;
    wp_mp_calibration cal;
    wp_mp_output out;
    float prev_rate[3], change[3];
    float out_scale[3];
    float read_dir[3][3];
    float dt, dt360, dttau;
    int calibrating;
    int unit;
    int command;              /* 1 done, 0 pending, -1 failed */
    float cal_tolerance;
    float zero_play_measure, steadiness;
    float corrected[3];       /* direction, accelerometer, pointer corrections of the last read */
    float pointer_scale;
    int seen_aiming;
    float seen_height;
    double range_scale[2][3]; /* [0] fast, [1] slow */
    double smooth[3];
    float zero[3];
    unsigned ring_pos;
    int32_t ring[3][256];
    /* wp_mp_push / wp_mp_update */
    wp_mp_sample queue[WP_MP_QUEUE];
    int queued, held, timed;
    double arrived, newest[3];
    int counts[2];
} wp_mp;

void wp_mp_init(wp_mp *m, const wp_mp_settings *s);
void wp_mp_set_settings(wp_mp *m, const wp_mp_settings *s);
/* The factory calibration (read from the attachment); used from the next read on. */
void wp_mp_set_calibration(wp_mp *m, const wp_mp_calibration *cal);

/* Set the direction (rows X, Y, Z; e.g. identity to recentre) or the accumulated angle, as games
 * do at the start of a scene. */
void wp_mp_set_direction(wp_mp *m, const float dir[3][3]);
void wp_mp_set_angle(wp_mp *m, float pitch, float yaw, float roll);

/* One read: n samples (oldest first), seconds per sample, unit (0 MotionPlus, 1 with an extension
 * passed through, 2 none), and the pointer's output for the read (accelerometer and pointer feed
 * the corrections; NULL: none). */
void wp_mp_read(wp_mp *m, const wp_mp_sample *samples, int n, double dt, int unit, const wp_output *pointer);

/* Feeding it the way the console does, for a live remote: wp_mp_push each sample as it arrives
 * (t: its arrival time in seconds, any steady clock; a report covering several of the Wii's 5 ms
 * steps is pushed that many times), then once per frame wp_mp_update, which runs the read: the
 * samples since the last update except the newest, which waits for the next one (preceded by the
 * one that waited), with the time per sample measured over the last three updates (the samples'
 * arrival span over their count, at most 0.3 s). Beyond WP_MP_QUEUE waiting samples the oldest
 * are dropped. Unit as for wp_mp_read; unit 2 also empties the queue. */
void wp_mp_push(wp_mp *m, const wp_mp_sample *s, double t);
void wp_mp_update(wp_mp *m, int unit, const wp_output *pointer);

/* The start-up calibration asks the MotionPlus to run a command; report its outcome here
 * (1 done, -1 failed). wp_mp_command_wanted() is 1 while a command waits to be sent. */
int wp_mp_command_wanted(const wp_mp *m);
void wp_mp_command_done(wp_mp *m, int status);

/* 1 until the start-up calibration has finished (the remote must be held still for it, about a
 * second per step; the outputs move meanwhile but are not yet trustworthy). */
static WP_INLINE int wp_mp_calibrating(const wp_mp *m)
{
    return m->calibrating || m->range_scale[0][0] == 0.0;
}

static WP_INLINE const wp_mp_output *wp_mp_get(const wp_mp *m)
{
    return &m->out;
}

#ifdef __cplusplus
}
#endif

#endif
