/* wiipointer MotionPlus: see motionplus.h and docs/MOTIONPLUS.md.
 *
 * Evaluated exactly as written, in the precision written (float or double), no fused multiply-add.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#include "wiipointer/motionplus.h"

#include <float.h>
#include <math.h>
#include <string.h>

#if defined(__clang__)
#pragma STDC FP_CONTRACT OFF
#elif defined(__GNUC__)
#pragma GCC optimize("fp-contract=off")
#elif defined(_MSC_VER)
#pragma fp_contract(off)
#endif

#define UNITS_PER_TURN_DIV 8388607   /* the integer value range (and glitch limit) */
#define DEGREES_FULL 1600            /* deg/s the integer range stands for */
#define RAW_TO_UNITS 5242.879375     /* 8388607 / 1600 */
#define STILL_LIMIT 2.999f           /* re-orthonormalise until the cross products sum to this */

typedef float vec3[3];
typedef float mat3[3][3];            /* rows X, Y, Z */

static const mat3 identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};

/* ---- Settings ---------------------------------------------------------------------------- */

void wp_mp_drift_standard(wp_mp_settings *s)
{
    s->drift_tolerance = 0.01f;
    s->drift_window = 200;
    s->drift_rate = 0.02f;
}

void wp_mp_drift_tight(wp_mp_settings *s)
{
    s->drift_tolerance = 0.005f;
    s->drift_window = 200;
    s->drift_rate = 0.01f;
}

void wp_mp_drift_loose(wp_mp_settings *s)
{
    s->drift_tolerance = 0.02f;
    s->drift_window = 200;
    s->drift_rate = 0.04f;
}

void wp_mp_settings_default(wp_mp_settings *s)
{
    memset(s, 0, sizeof *s);
    s->zero_play = 0;
    s->zero_play_param = 0.005f;
    s->zero_drift = 1;
    wp_mp_drift_standard(s);
    s->dir_correction = 0;
    s->dir_param = 0.5f;
    s->acc_correction = 1;
    s->acc_weight = 0.03f;
    s->acc_range = 0.4f;
    s->dpd_correction = 1;
    s->dpd_param = 0.05f;
    s->aiming = 0;
    s->sensor_height = 0.0f;
    s->bar_on_top = 1;
    s->damping = 0.6f;
    s->dir_gain = 1.0f;
    s->degree_gain[0] = s->degree_gain[1] = s->degree_gain[2] = 1.0f;
    memcpy(s->reference, identity, sizeof identity);
}

/* ---- The console's floating point mode ---------------------------------------------------- */

/* The console's FPU runs in non-IEEE mode: any result too small for a normal float or double becomes
 * zero. The direction's corrections drive matrix entries towards zero until their products get
 * there, so each read runs with the host's flush-to-zero mode on. Where the host has none, only the
 * explicit flushes below apply (exact unless entries get that small). */
#if defined(__GNUC__) || defined(__clang__)
#define NOINLINE __attribute__((noinline))
#elif defined(_MSC_VER)
#define NOINLINE __declspec(noinline)
#else
#define NOINLINE
#endif

#if defined(__x86_64__) || defined(__i386__) || defined(_M_X64) || defined(_M_IX86)
#include <xmmintrin.h>
typedef unsigned fpmode;
static fpmode ftz_on(void)
{
    const unsigned saved = _mm_getcsr();
    _mm_setcsr(saved | 0x8000);           /* FTZ */
    return saved;
}
static void ftz_restore(fpmode saved)
{
    _mm_setcsr(saved);
}
#elif defined(__aarch64__) && (defined(__GNUC__) || defined(__clang__))
typedef unsigned long long fpmode;
static fpmode ftz_on(void)
{
    unsigned long long saved;
    __asm__ volatile("mrs %0, fpcr" : "=r"(saved));
    __asm__ volatile("msr fpcr, %0" : : "r"(saved | (1ULL << 24)));   /* FZ */
    return saved;
}
static void ftz_restore(fpmode saved)
{
    __asm__ volatile("msr fpcr, %0" : : "r"(saved));
}
#elif defined(__arm__) && defined(__VFP_FP__) && !defined(__SOFTFP__) && (defined(__GNUC__) || defined(__clang__))
typedef unsigned fpmode;
static fpmode ftz_on(void)
{
    unsigned saved;
    __asm__ volatile("vmrs %0, fpscr" : "=r"(saved));
    __asm__ volatile("vmsr fpscr, %0" : : "r"(saved | (1U << 24)));   /* FZ */
    return saved;
}
static void ftz_restore(fpmode saved)
{
    __asm__ volatile("vmsr fpscr, %0" : : "r"(saved));
}
#elif (defined(__powerpc__) || defined(__PPC__) || defined(GEKKO)) && defined(__GNUC__)
typedef unsigned fpmode;
static fpmode ftz_on(void)
{
    union {
        double d;
        unsigned long long u;
    } f;
    __asm__ volatile("mffs %0" : "=f"(f.d));
    __asm__ volatile("mtfsb1 29");          /* NI */
    return (unsigned)f.u;
}
static void ftz_restore(fpmode saved)
{
    if (!(saved & 4))
        __asm__ volatile("mtfsb0 29");
}
#else
typedef int fpmode;
static fpmode ftz_on(void)
{
    return 0;
}
static void ftz_restore(fpmode saved)
{
    (void)saved;
}
#endif

/* ---- Small helpers ----------------------------------------------------------------------- */

/* The console turns results below the smallest normal float into zero (keeping the sign); the
 * steadiness weight's 32nd power reaches that range. */
static float flush(float x)
{
    return (x < FLT_MIN && x > -FLT_MIN) ? x * 0.0f : x;
}

static int round_f(float x)
{
    return x < 0.0f ? (int)(x - 0.5f) : (int)(x + 0.5f);
}

static int32_t round_d(double x)
{
    return x < 0.0 ? (int32_t)(x - 0.5) : (int32_t)(x + 0.5);
}

static float len3(const float *v)
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static float normalize3(float *v)
{
    const float l = len3(v);
    if (l != 0.0f) {
        const float r = 1.0f / l;
        v[0] *= r;
        v[1] *= r;
        v[2] *= r;
    }
    return l;
}

/* Make the rows orthonormal again: normalise each, then average each with the cross product of the
 * other two, until those cross products' lengths add up to `limit`. */
static void orthonormalize(mat3 d, float limit)
{
    mat3 c;
    float total, l, r;
    int i;
    do {
        for (i = 0; i < 3; i++) {
            r = 1.0f / len3(d[i]);
            d[i][0] *= r;
            d[i][1] *= r;
            d[i][2] *= r;
        }
        c[0][0] = d[1][1] * d[2][2] - d[1][2] * d[2][1];
        c[0][1] = d[1][2] * d[2][0] - d[1][0] * d[2][2];
        c[0][2] = d[1][0] * d[2][1] - d[1][1] * d[2][0];
        c[1][0] = d[2][1] * d[0][2] - d[2][2] * d[0][1];
        c[1][1] = d[2][2] * d[0][0] - d[2][0] * d[0][2];
        c[1][2] = d[2][0] * d[0][1] - d[2][1] * d[0][0];
        c[2][0] = d[0][1] * d[1][2] - d[0][2] * d[1][1];
        c[2][1] = d[0][2] * d[1][0] - d[0][0] * d[1][2];
        c[2][2] = d[0][0] * d[1][1] - d[0][1] * d[1][0];
        total = len3(c[0]);
        r = 1.0f / total;
        for (i = 0; i < 3; i++)
            d[0][i] = (r * c[0][i] + d[0][i]) * 0.5f;
        l = len3(c[1]);
        total += l;
        r = 1.0f / l;
        for (i = 0; i < 3; i++)
            d[1][i] = (r * c[1][i] + d[1][i]) * 0.5f;
        l = len3(c[2]);
        total += l;
        r = 1.0f / l;
        for (i = 0; i < 3; i++)
            d[2][i] = (r * c[2][i] + d[2][i]) * 0.5f;
    } while (total < limit);
}

/* The rotation that takes unit vector a to unit vector b (about their common normal). */
static void rotation_between(mat3 out, const float *a, const float *b)
{
    float c[3], p[3], q[3], g, h, i, j, k, l, r, cyx, czx, czy;

    g = a[1] * b[2];
    j = a[2] * b[1];
    c[0] = g - j;
    h = a[2] * b[0];
    k = a[0] * b[2];
    c[1] = h - k;
    i = a[0] * b[1];
    l = a[1] * b[0];
    c[2] = i - l;
    r = len3(c);
    if (r == 0.0f) {
        memcpy(out, identity, sizeof identity);
        return;
    }
    r = 1.0f / r;
    c[0] *= r;
    c[1] *= r;
    c[2] *= r;
    p[0] = a[1] * c[2] - a[2] * c[1];
    p[1] = a[2] * c[0] - a[0] * c[2];
    p[2] = a[0] * c[1] - a[1] * c[0];
    q[0] = b[1] * c[2] - b[2] * c[1];
    q[1] = b[2] * c[0] - b[0] * c[2];
    q[2] = b[0] * c[1] - b[1] * c[0];
    out[0][0] = c[0] * c[0] + q[0] * p[0] + b[0] * a[0];
    cyx = c[1] * c[0];
    out[0][1] = q[1] * p[0] + cyx + i;
    czx = c[2] * c[0];
    out[0][2] = q[2] * p[0] + czx + k;
    out[1][0] = q[0] * p[1] + cyx + l;
    out[1][1] = c[1] * c[1] + q[1] * p[1] + b[1] * a[1];
    czy = c[2] * c[1];
    out[1][2] = q[2] * p[1] + czy + g;
    out[2][0] = q[0] * p[2] + czx + h;
    out[2][1] = q[1] * p[2] + czy + j;
    out[2][2] = c[2] * c[2] + q[2] * p[2] + b[2] * a[2];
}

/* out = rows of b, each expressed through the rows of a (b applied after a). */
static void compose(mat3 out, mat3 a, mat3 b)
{
    int r, k;
    for (r = 0; r < 3; r++)
        for (k = 0; k < 3; k++)
            out[r][k] = b[r][0] * a[0][k] + b[r][1] * a[1][k] + b[r][2] * a[2][k];
}

static void blend(mat3 out, mat3 a, mat3 b, float t)
{
    int r, k;
    for (r = 0; r < 3; r++)
        for (k = 0; k < 3; k++)
            out[r][k] = a[r][k] + (b[r][k] - a[r][k]) * t;
    orthonormalize(out, STILL_LIMIT);
}

/* ---- The attachment's calibration and data ------------------------------------------------ */

static uint32_t crc32_update(uint32_t crc, const uint8_t *p, size_t n)
{
    int k;
    while (n--) {
        crc ^= *p++;
        for (k = 0; k < 8; k++)
            crc = crc & 1 ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
    }
    return crc;
}

void wp_mp_calibration_default(wp_mp_calibration *cal)
{
    int i;
    for (i = 0; i < 3; i++) {
        cal->fast.zero[i] = cal->slow.zero[i] = 8192.0f;
        cal->fast.scale[i] = 5333.0f;
        cal->slow.scale[i] = 5400.0f;
    }
    cal->fast.degrees = 1200;
    cal->slow.degrees = 270;
}

static void parse_range(wp_mp_range *r, const uint8_t *b)
{
    /* in memory: yaw, roll, pitch zeros, then yaw, roll, pitch spans, then degrees / 6 */
    static const int axis_at[3] = {1, 2, 0};
    int k;
    for (k = 0; k < 3; k++) {
        const int axis = axis_at[k];
        const int zero = b[2 * k] << 8 | b[2 * k + 1];
        const int span = (int16_t)(b[6 + 2 * k] << 8 | b[7 + 2 * k]);
        float scale = (float)span / 10.0f;
        r->zero[axis] = 5000.0f + (float)zero / 10.0f;
        r->scale[axis] = scale < 0.0f ? scale - 4000.0f : 4000.0f + scale;
    }
    r->degrees = b[12] * 6;
    if (r->degrees == 0)
        r->degrees = 91;
}

int wp_mp_calibration_parse(wp_mp_calibration *cal, const uint8_t b[32])
{
    uint32_t crc = crc32_update(0xFFFFFFFFu, b, 14);
    crc = crc32_update(crc, b + 16, 14) ^ 0xFFFFFFFFu;
    wp_mp_calibration_default(cal);
    if (crc != ((uint32_t)b[14] << 24 | (uint32_t)b[15] << 16 | (uint32_t)b[30] << 8 | b[31]))
        return 0;
    parse_range(&cal->fast, b);
    parse_range(&cal->slow, b + 16);
    return 1;
}

int wp_mp_decode(const uint8_t e[6], wp_mp_sample *s)
{
    if (!(e[5] & 0x02))
        return 0;
    s->ok = 1;
    s->yaw = e[0] | (e[3] >> 2) << 8;
    s->roll = e[1] | (e[4] >> 2) << 8;
    s->pitch = e[2] | (e[5] >> 2) << 8;
    s->flags = (e[3] & 0x02 ? WP_MP_YAW_SLOW : 0) | (e[3] & 0x01 ? WP_MP_PITCH_SLOW : 0) |
               (e[4] & 0x02 ? WP_MP_ROLL_SLOW : 0);
    return 1;
}

/* ---- State ------------------------------------------------------------------------------- */

void wp_mp_set_settings(wp_mp *m, const wp_mp_settings *s)
{
    m->s = *s;
}

void wp_mp_set_calibration(wp_mp *m, const wp_mp_calibration *cal)
{
    m->cal = *cal;
}

void wp_mp_init(wp_mp *m, const wp_mp_settings *s)
{
    memset(m, 0, sizeof *m);
    m->s = *s;
    memcpy(m->out.dir, identity, sizeof identity);
}

void wp_mp_set_direction(wp_mp *m, const float dir[3][3])
{
    memcpy(m->out.dir, dir, sizeof m->out.dir);
    memcpy(m->read_dir, dir, sizeof m->read_dir);
}

void wp_mp_set_angle(wp_mp *m, float pitch, float yaw, float roll)
{
    m->out.angle[0] = pitch;
    m->out.angle[1] = yaw;
    m->out.angle[2] = roll;
}

int wp_mp_command_wanted(const wp_mp *m)
{
    return m->calibrating && m->command == 0;
}

void wp_mp_command_done(wp_mp *m, int status)
{
    m->command = status;
}

/* Forget the steady run: the next sample starts a new one. */
static void restart_steadiness(wp_mp *m)
{
    const unsigned at = (m->ring_pos + 0xff) % 0x100;
    m->ring[0][at] = m->ring[1][at] = m->ring[2][at] = INT32_MIN;
    m->steadiness = 0.0f;
}

static void set_unit(wp_mp *m, int unit)
{
    int i;
    if (m->unit != unit)
        m->range_scale[0][0] = 0.0;
    m->unit = unit;
    for (i = 0; i < 3; i++)
        m->out_scale[i] = (float)(1.0 / (360.0 / DEGREES_FULL * UNITS_PER_TURN_DIV));
}

static void start_calibration(wp_mp *m)
{
    m->calibrating = 1;
    m->cal_tolerance = 0.03f;
    restart_steadiness(m);
}

/* Raw scales from the factory calibration; then the start-up calibration begins. */
static void use_calibration(wp_mp *m)
{
    const wp_mp_range *range[2] = {&m->cal.fast, &m->cal.slow};
    int r, i;

    if (m->unit >= 2) {
        m->range_scale[0][0] = 0.0;
        return;
    }
    for (r = 0; r < 2; r++)
        for (i = 0; i < 3; i++)
            if (range[r]->scale[i] == 0.0f) {
                m->range_scale[0][0] = 0.0;
                return;
            }
    for (r = 0; r < 2; r++) {
        const double degrees = range[r]->degrees * RAW_TO_UNITS;
        for (i = 0; i < 3; i++)
            m->range_scale[r][i] = degrees / range[r]->scale[i];
    }
    m->command = 1;
    start_calibration(m);
}

/* ---- Feeding ----------------------------------------------------------------------------- */

void wp_mp_push(wp_mp *m, const wp_mp_sample *s, double t)
{
    if (!m->timed) {
        m->newest[0] = m->newest[1] = m->newest[2] = t;
        m->timed = 1;
    }
    if (m->queued == WP_MP_QUEUE) {
        memmove(m->queue, m->queue + 1, (WP_MP_QUEUE - 1) * sizeof *m->queue);
        m->queued--;
        m->held = 0;
    }
    m->queue[m->queued++] = *s;
    m->arrived = t;
}

void wp_mp_update(wp_mp *m, int unit, const wp_output *pointer)
{
    const int fresh = m->queued - m->held;
    double span;
    int count;

    if (fresh <= 0 || unit >= 2) {
        if (unit != m->unit)
            wp_mp_read(m, NULL, 0, 0.0, unit, pointer);
        if (unit >= 2)
            m->queued = m->held = m->timed = 0;
        return;
    }
    span = m->arrived - m->newest[2];
    m->newest[2] = m->newest[1];
    m->newest[1] = m->newest[0];
    m->newest[0] = m->arrived;
    count = fresh + m->counts[0] + m->counts[1];
    m->counts[1] = m->counts[0];
    m->counts[0] = fresh;
    if (span > 0.3)
        span = 0.3;
    wp_mp_read(m, m->queue, m->queued - 1, span / count, unit, pointer);
    m->queue[0] = m->queue[m->queued - 1];
    m->queued = m->held = 1;
}

/* ---- One sample -------------------------------------------------------------------------- */

static int32_t convert(wp_mp *m, int axis, int raw, unsigned flags)
{
    static const unsigned slow_bit[3] = {WP_MP_PITCH_SLOW, WP_MP_YAW_SLOW, WP_MP_ROLL_SLOW};
    const int slow = (flags & slow_bit[axis]) != 0;
    const wp_mp_range *range = slow ? &m->cal.slow : &m->cal.fast;
    const double zero = range->zero[axis], scale = m->range_scale[slow][axis];
    double v, gain;

    v = scale * (raw - zero);
    v -= m->smooth[axis];
    gain = 50.0 * v;
    if (gain < 0.0)
        gain = -gain;
    if (gain < 0.1)
        gain = 0.1;
    else if (gain > 1.0)
        gain = 1.0;
    m->smooth[axis] += v * gain;
    return round_d(m->smooth[axis] * m->s.degree_gain[axis]);
}

static void rotate(wp_mp *m)
{
    /* the sample's small rotation about each axis, all computed first: t = dt*360*rate in turns,
     * a = (1 + 1e-4 t^2) * dt*2pi*rate in radians; then pitch turns Y and Z, yaw Z and X, roll X and Y */
    float a[3], t, k, d[3][3];
    int axis, c;

    for (axis = 0; axis < 3; axis++) {
        const float b = m->s.dir_gain * m->out.rate[axis];
        t = m->dt360 * b;
        k = 1.0f + t * t * 0.0001f;
        a[axis] = k * (m->dttau * b);
    }
    memcpy(d, m->out.dir, sizeof d);
    for (c = 0; c < 3; c++) {
        m->out.dir[2][c] = (d[2][c] - a[0] * d[1][c]) + a[1] * d[0][c];
        m->out.dir[0][c] = (d[0][c] - a[1] * d[2][c]) + a[2] * d[1][c];
        m->out.dir[1][c] = (d[1][c] + a[0] * d[2][c]) - a[2] * d[0][c];
    }
    orthonormalize(m->out.dir, STILL_LIMIT);
}

static void sample(wp_mp *m, const wp_mp_sample *in, int drift, const int32_t tolerance_units[3], int window, float rate)
{
    const int raw[3] = {in->pitch, in->yaw, in->roll};
    float prev[3];
    int axis;

    memcpy(prev, m->prev_rate, sizeof prev);
    memcpy(m->prev_rate, m->out.rate, sizeof prev);
    if (!in->ok) {
        for (axis = 0; axis < 3; axis++) {
            m->change[axis] *= m->s.damping;
            m->out.rate[axis] += m->change[axis];
        }
        m->zero_play_measure = 0.0f;
        m->steadiness = 0.0f;
    } else {
        int run[3], shortest;
        float a;
        m->ring_pos = (m->ring_pos + 1) & 0xff;
        for (axis = 0; axis < 3; axis++) {
            const int32_t value = convert(m, axis, raw[axis], in->flags);
            const int32_t k = tolerance_units[axis];
            int32_t off;
            m->ring[axis][m->ring_pos] = value;
            run[axis] = 1;
            off = value - round_f(m->zero[axis]);
            if (off <= -UNITS_PER_TURN_DIV || off >= UNITS_PER_TURN_DIV) {
                /* a glitch: continue the last change, damped */
                m->change[axis] *= m->s.damping;
                m->out.rate[axis] += m->change[axis];
                m->zero_play_measure = 0.0f;
            } else {
                const int32_t lo = value - k, hi = value + k;
                const unsigned stop = (m->ring_pos - (unsigned)window) & 0xff;
                unsigned j = (m->ring_pos - 1) & 0xff;
                int32_t sum = value;
                float r;
                m->out.rate[axis] = (float)value;
                do {
                    if (m->ring[axis][j] < lo || m->ring[axis][j] > hi)
                        break;
                    sum += m->ring[axis][j];
                    run[axis]++;
                    j = (j - 1) & 0xff;
                } while (j != stop);
                a = (float)(run[axis] - 1) / (float)(window - 1);
                a = flush(a * a);
                a = flush(a * a);
                a = flush(a * a);
                a = flush(a * a);
                a = flush(a * a);
                m->out.rate[axis] += flush(a * ((float)sum / (float)run[axis] - m->out.rate[axis]));
                if (drift) {
                    a = flush(a * rate);
                    m->zero[axis] += flush(a * (m->out.rate[axis] - m->zero[axis]));
                }
                m->out.rate[axis] = m->out_scale[axis] * (m->out.rate[axis] - m->zero[axis]);
                r = m->out.rate[axis];
                if (m->s.zero_play) {
                    if (r >= -m->s.zero_play_param && r <= m->s.zero_play_param) {
                        a = r < 0.0f ? -r : r;
                        a = 1.0f - a / m->s.zero_play_param;
                        if (a < m->zero_play_measure)
                            m->zero_play_measure = a;
                        m->out.rate[axis] = 0.0f;
                    } else {
                        m->zero_play_measure = 0.0f;
                    }
                }
                if (m->unit == 1)
                    m->change[axis] = (m->out.rate[axis] - prev[axis]) * 0.5f;
                else
                    m->change[axis] = m->out.rate[axis] - m->prev_rate[axis];
            }
        }
        shortest = run[2];
        if (run[0] < run[1]) {
            if (run[0] < shortest)
                shortest = run[0];
        } else if (run[1] < shortest) {
            shortest = run[1];
        }
        a = (float)(shortest - 1) / (float)(window - 1);
        if (a < m->steadiness)
            m->steadiness = a;
    }
    for (axis = 0; axis < 3; axis++)
        m->out.angle[axis] += m->dt * m->out.rate[axis];
    rotate(m);
}

/* ---- Corrections, once per read ---------------------------------------------------------- */

static float pull_axis(wp_mp *m, float *v, const float *start, const float *ref)
{
    float a3[3], b3[3], a, b;
    int k;
    for (k = 0; k < 3; k++)
        a3[k] = v[k] - start[k];
    a = len3(a3);
    for (k = 0; k < 3; k++)
        b3[k] = v[k] - ref[k];
    b = b3[0] * a3[0] + b3[1] * a3[1] + b3[2] * a3[2];
    if (b >= 0.0f)
        return 0.0f;
    b = v[0] * b3[0] + v[1] * b3[1] + v[2] * b3[2];
    for (k = 0; k < 3; k++)
        b3[k] -= b * v[k];
    b = len3(b3);
    if (b < 0.001f)
        return 0.0f;
    b = a * m->s.dir_param / b;
    for (k = 0; k < 3; k++)
        v[k] -= b * b3[k];
    return b;
}

static float correct_reference(wp_mp *m)
{
    float b = pull_axis(m, m->out.dir[0], m->read_dir[0], m->s.reference[0]), a;
    a = pull_axis(m, m->out.dir[1], m->read_dir[1], m->s.reference[1]);
    if (a > b)
        b = a;
    a = pull_axis(m, m->out.dir[2], m->read_dir[2], m->s.reference[2]);
    if (a > b)
        b = a;
    orthonormalize(m->out.dir, STILL_LIMIT);
    return b;
}

static float correct_gravity(wp_mp *m, const float *acc)
{
    const float range = m->s.acc_range;
    float a = acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2], b, g[3], w[3], t[3];
    mat3 turn, d;
    int k;

    if (a == 0.0f)
        return 0.0f;
    a = sqrtf(a);
    if (a < 1.0f) {
        if (a <= 1.0f - range)
            return 0.0f;
        b = 1.0f / range * (a - (1.0f - range));
    } else {
        if (a >= 1.0f + range)
            return 0.0f;
        b = -1.0f / range * (a - (1.0f + range));
    }
    b *= b;
    b *= m->s.acc_weight;
    a = 1.0f / a;
    g[0] = a * acc[0];
    g[1] = a * acc[1];
    g[2] = a * acc[2];
    for (k = 0; k < 3; k++)
        w[k] = g[0] * m->out.dir[0][k] + g[1] * m->out.dir[1][k] + g[2] * m->out.dir[2][k];
    t[0] = w[0] + -w[0] * b;
    t[1] = w[1] + (-1.0f - w[1]) * b;
    t[2] = w[2] + -w[2] * b;
    if (normalize3(t) == 0.0f)
        return 0.0f;
    rotation_between(turn, w, t);
    compose(d, turn, m->out.dir);
    memcpy(m->out.dir, d, sizeof d);
    orthonormalize(m->out.dir, STILL_LIMIT);
    for (k = 0; k < 3; k++)
        w[k] -= t[k];
    return len3(w);
}

/* The pointer's screen gain, as KPAD computes it for the sensor bar's position. */
static void update_pointer_scale(wp_mp *m)
{
    const float zero = 0.0f;
    float height, c, e = 1.0f, f = 0.75f;
    if (m->seen_aiming)
        height = m->s.bar_on_top ? -0.2f : 0.2f;
    else
        height = -m->seen_height;
    c = sqrtf(e * e + f * f);
    if (zero < 0.0f)
        e += zero;
    else
        e -= zero;
    if (height < 0.0f)
        f += height;
    else
        f -= height;
    m->pointer_scale = c / (e < f ? e : f);
}

static float correct_pointer(wp_mp *m, const wp_output *p)
{
    float a = 0.383864f, b, va[3], vb[3], e[3];
    mat3 from_roll, turn, step, target, before;
    int r, k;

    if (m->seen_aiming != m->s.aiming || m->seen_height != m->s.sensor_height) {
        m->seen_aiming = m->s.aiming;
        m->seen_height = m->s.sensor_height;
        update_pointer_scale(m);
    }
    a /= m->pointer_scale;
    if (p->status != 2)
        return 0.0f;
    from_roll[0][0] = p->roll.x;
    from_roll[0][1] = p->roll.y;
    from_roll[0][2] = 0.0f;
    from_roll[1][0] = -p->roll.y;
    from_roll[1][1] = p->roll.x;
    from_roll[1][2] = 0.0f;
    memcpy(from_roll[2], identity[2], sizeof from_roll[2]);
    memcpy(va, identity[2], sizeof va);
    memcpy(vb, identity[2], sizeof vb);
    vb[0] = -a * p->pos.x;
    normalize3(vb);
    rotation_between(turn, va, vb);
    compose(step, turn, from_roll);
    memcpy(va, step[2], sizeof va);
    memcpy(vb, step[2], sizeof vb);
    b = sqrtf(m->out.dir[2][0] * m->out.dir[2][0] + m->out.dir[2][2] * m->out.dir[2][2]);
    vb[0] *= b;
    vb[2] *= b;
    vb[1] = m->out.dir[2][1];
    rotation_between(turn, va, vb);
    compose(target, turn, step);
    memcpy(before, m->out.dir, sizeof before);
    blend(m->out.dir, m->out.dir, target, m->s.dpd_param);
    for (r = 0; r < 3; r++) {
        for (k = 0; k < 3; k++)
            before[r][k] -= m->out.dir[r][k];
        e[r] = before[r][0] * before[r][0] + before[r][1] * before[r][1] + before[r][2] * before[r][2];
    }
    if (e[0] > e[1])
        return sqrtf(e[0] > e[2] ? e[0] : e[2]);
    return sqrtf(e[1] > e[2] ? e[1] : e[2]);
}

/* Each time the remote was steady over the whole window: narrow the tolerance and have the
 * MotionPlus run its command, until the tolerance reaches 0.01. */
static void calibration_step(wp_mp *m)
{
    if (m->command == 0) {
        restart_steadiness(m);
        return;
    }
    if (m->command < 0) {
        m->command = 0;
        return;
    }
    if (m->steadiness != 1.0f)
        return;
    if (m->cal_tolerance <= 0.01f) {
        m->calibrating = 0;
        return;
    }
    m->command = 0;
    m->cal_tolerance -= 0.01f;
    restart_steadiness(m);
}

/* ---- One read ---------------------------------------------------------------------------- */

static NOINLINE void read_samples(wp_mp *m, const wp_mp_sample *samples, int n, double dt, int unit,
                                  const wp_output *pointer);

void wp_mp_read(wp_mp *m, const wp_mp_sample *samples, int n, double dt, int unit, const wp_output *pointer)
{
    const fpmode saved = ftz_on();
    read_samples(m, samples, n, dt, unit, pointer);
    ftz_restore(saved);
}

static NOINLINE void read_samples(wp_mp *m, const wp_mp_sample *samples, int n, double dt, int unit, const wp_output *pointer)
{
    float tolerance, rate;
    int32_t units[3];
    int drift, window, i;

    set_unit(m, unit);
    if (n <= 0 || unit == 2)
        return;
    m->dt = (float)dt;
    m->dt360 = (float)(360.0 * dt);
    m->dttau = (float)(6.283185307179586 * dt);
    if (m->range_scale[0][0] == 0.0)
        use_calibration(m);
    memcpy(m->read_dir, m->out.dir, sizeof m->read_dir);

    if (m->calibrating) {
        drift = 1;
        tolerance = m->cal_tolerance;
        window = (int)(1500.0f * m->cal_tolerance);
        rate = 0.9f;
    } else {
        drift = m->s.zero_drift;
        tolerance = m->s.drift_tolerance;
        window = m->s.drift_window;
        rate = m->s.drift_rate;
    }
    for (i = 0; i < 3; i++) {
        int k = round_f(tolerance / m->out_scale[i]);
        if (k == 0)
            k = 1;
        units[i] = k;
    }
    m->zero_play_measure = 1.0f;
    m->steadiness = 1.0f;
    for (i = 0; i < n; i++)
        sample(m, &samples[i], drift, units, window, rate);

    if (m->calibrating)
        calibration_step(m);
    m->corrected[0] = m->s.dir_correction ? correct_reference(m) : 0.0f;
    m->corrected[1] = m->s.acc_correction && pointer ? correct_gravity(m, pointer->accel) : 0.0f;
    m->corrected[2] = m->s.dpd_correction && pointer ? correct_pointer(m, pointer) : 0.0f;
}
