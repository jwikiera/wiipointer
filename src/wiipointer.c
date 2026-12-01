/* wiipointer core: docs/SPEC.md, section by section.
 *
 * Every float expression here is evaluated exactly as written, in single precision. The pragmas
 * below stop GCC, Clang and MSVC from fusing multiply-adds; do not compile with -ffast-math, or
 * with Clang's -ffp-contract=fast, which ignores pragmas. The results then match a Wii's to the
 * last bit.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#include "wiipointer/wiipointer.h"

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

/* float computed as double or long double (0, and 16 for targets with half floats, are fine) */
#if defined(FLT_EVAL_METHOD) && (FLT_EVAL_METHOD == 1 || FLT_EVAL_METHOD == 2)
#error "wiipointer needs single precision float arithmetic (on 32-bit x86: -msse2 -mfpmath=sse)"
#endif

#define STEP_SECONDS 0.005

/* The console's FPU turns results below the smallest normal float into zero (keeping the sign);
 * the filters' fourth powers reach that range. */
static float flush(float x)
{
    return (x < FLT_MIN && x > -FLT_MIN) ? x * 0.0f : x;
}

static float mul_ftz(float a, float b)
{
    return flush(a * b);
}

static float len2(float x, float y)
{
    return sqrtf(x * x + y * y);
}

/* ---- Calibration ------------------------------------------------------------------------- */

int wp_calibration_parse(wp_calibration *cal, const uint8_t b[10])
{
    unsigned sum = 0x55;
    wp_calibration c;
    int i;

    for (i = 0; i < 9; i++)
        sum += b[i];
    if ((sum & 0xFF) != b[9])
        return 0;
    for (i = 0; i < 3; i++) {
        const int shift = 4 - 2 * i;
        const int zero = b[i] << 2 | (b[3] >> shift & 3);
        const int one = b[4 + i] << 2 | (b[7] >> shift & 3);
        if (one - zero < 50)    /* about 100 on every remote */
            return 0;
        c.zero[i] = (uint16_t)zero;
        c.unit[i] = (uint16_t)(one - zero);
    }
    *cal = c;
    return 1;
}

void wp_calibration_default(wp_calibration *cal)
{
    int i;
    for (i = 0; i < 3; i++) {
        cal->zero[i] = 512;
        cal->unit[i] = 100;
    }
}

/* ---- Settings ---------------------------------------------------------------------------- */

void wp_settings_plain(wp_settings *s, wp_bar_position bar)
{
    const wp_filter none = {0.0f, 1.0f};
    s->pointer = s->roll = s->distance = s->accel = none;
    s->centre.x = 0.0f;
    s->centre.y = bar == WP_BAR_BELOW ? 0.2f : -0.2f;
    s->bar_width = 0.2f;
    s->sensitivity = 3;
    s->bar_axis.x = 1.0f;
    s->bar_axis.y = 0.0f;
    s->gravity_axis.x = 0.0f;
    s->gravity_axis.y = -1.0f;
}

void wp_settings_wii_play(wp_settings *s, wp_bar_position bar)
{
    wp_settings_plain(s, bar);
    s->pointer.radius = 0.06f;
    s->centre.y = bar == WP_BAR_BELOW ? 0.35f : -0.15f;
}

/* Section 3: the largest gain that keeps a pointer excursion of 1 inside the camera picture. */
static float gain_for(wp_vec2 c)
{
    const float sx = c.x < 0.0f ? 1.0f + c.x : 1.0f - c.x;
    const float sy = c.y < 0.0f ? 0.75f + c.y : 0.75f - c.y;
    const float diag = sqrtf(1.0f * 1.0f + 0.75f * 0.75f);
    return diag / (sx < sy ? sx : sy);
}

void wp_set_centre(wp_tracker *t, wp_vec2 centre)
{
    t->settings.centre = centre;
    t->gain = gain_for(centre);
}

void wp_set_settings(wp_tracker *t, const wp_settings *s)
{
    t->settings = *s;
    t->dist_k = s->bar_width / 0.383864f;
    t->dist_max = 1.0f + (float)s->sensitivity;
    wp_set_centre(t, s->centre);
}

void wp_set_calibration(wp_tracker *t, const wp_calibration *cal)
{
    int i;
    if (cal)
        t->cal = *cal;
    else
        wp_calibration_default(&t->cal);
    for (i = 0; i < 3; i++)
        t->inv_unit[i] = 1.0f / (float)t->cal.unit[i];
}

/* ---- State ------------------------------------------------------------------------------- */

void wp_reset(wp_tracker *t)
{
    const wp_vec2 level = {1.0f, 0.0f};
    wp_output *o = &t->out;

    memset(o, 0, sizeof *o);
    o->status = WP_LOST;
    o->roll = level;
    o->pitch = level;
    o->dist = 1.0f;
    o->accel[1] = -1.0f;
    o->accel_magnitude = 1.0f;
    t->grav_roll = level;
    t->steady_point = level;
    t->steady_count = 100;
    t->bar_dist = 1.0f;
    t->span = t->dist_k / 1.0f;
    t->trusted_span = t->span;
    t->dir = t->settings.bar_axis;
    t->gravity[0] = 0.0f;
    t->gravity[1] = -1.0f;
    t->gravity[2] = 0.0f;
    memset(t->end, 0, sizeof t->end);
    t->both_count = 0;
    t->have_last = 0;
}

void wp_init(wp_tracker *t, const wp_settings *s, const wp_calibration *cal)
{
    memset(t, 0, sizeof *t);
    wp_set_settings(t, s);
    wp_set_calibration(t, cal);
    wp_reset(t);
}

/* ---- Filter (section 9) ------------------------------------------------------------------ */

static float factor(const wp_filter *f, float a)
{
    float k = 1.0f;
    if (a < f->radius) {
        k = a / f->radius;
        k = mul_ftz(k, k);
        k = mul_ftz(k, k);
    }
    return mul_ftz(k, f->gain);
}

/* ---- Acceleration (5.1) ------------------------------------------------------------------ */

static float clamp_g(float v)
{
    return v < -3.4f ? -3.4f : v > 3.4f ? 3.4f : v;
}

static void follow_accel(const wp_filter *f, float *value, float target)
{
    const float d = target - *value;
    *value += mul_ftz(factor(f, d < 0.0f ? -d : d), d);
}

static void update_gravity_roll(wp_tracker *t, const float *g)
{
    const wp_vec2 G = t->settings.gravity_axis;
    wp_vec2 a, tg, n, e;
    float m, w, l;

    m = len2(g[0], g[1]);
    if (m == 0.0f || m >= 2.0f)
        return;
    a.x = g[0] / m;
    a.y = g[1] / m;
    if (m > 1.0f)
        m = 2.0f - m;
    w = m * (m * 0.05f);
    tg.x = G.x * a.x + G.y * a.y;
    tg.y = G.y * a.x - G.x * a.y;
    n.x = t->grav_roll.x + w * (tg.x - t->grav_roll.x);
    n.y = t->grav_roll.y + w * (tg.y - t->grav_roll.y);
    l = len2(n.x, n.y);
    if (l == 0.0f)
        return;
    t->grav_roll.x = n.x / l;
    t->grav_roll.y = n.y / l;

    t->steady_point.x = t->steady_point.x + 0.06f * (t->grav_roll.x - t->steady_point.x);
    t->steady_point.y = t->steady_point.y + 0.06f * (t->grav_roll.y - t->steady_point.y);
    e.x = t->grav_roll.x - t->steady_point.x;
    e.y = t->grav_roll.y - t->steady_point.y;
    if (0.07f * 0.07f < e.x * e.x + e.y * e.y)
        t->steady_count = 100;
    else if (t->steady_count > 0)
        t->steady_count--;
}

static void update_pitch(wp_tracker *t, const float *g)
{
    wp_vec2 *V = &t->out.pitch;
    const float h = g[0] * g[0] + g[1] * g[1];
    float c = sqrtf(h), z = -g[2], f, w, l, nx, ny;

    f = sqrtf(h + z * z);
    if (f == 0.0f || f >= 2.0f)
        return;
    c = c / f;
    z = z / f;
    if (f > 1.0f)
        f = 2.0f - f;
    w = f * (f * 0.05f);
    nx = V->x + w * (c - V->x);
    ny = V->y + w * (z - V->y);
    l = len2(nx, ny);
    if (l == 0.0f)
        return;
    V->x = nx / l;
    V->y = ny / l;
}

static void update_accel(wp_tracker *t, const uint16_t raw[3])
{
    wp_output *o = &t->out;
    float g[3], prev[3], dx, dy, dz;
    int i;

    g[0] = clamp_g((float)-((int)raw[0] - (int)t->cal.zero[0]) * t->inv_unit[0]);
    g[1] = clamp_g((float)-((int)raw[2] - (int)t->cal.zero[2]) * t->inv_unit[2]);
    g[2] = clamp_g((float)((int)raw[1] - (int)t->cal.zero[1]) * t->inv_unit[1]);
    for (i = 0; i < 3; i++) {
        t->gravity[i] = g[i];
        prev[i] = o->accel[i];
        follow_accel(&t->settings.accel, &o->accel[i], g[i]);
    }
    o->accel_magnitude = sqrtf(o->accel[2] * o->accel[2] + (o->accel[0] * o->accel[0] + o->accel[1] * o->accel[1]));
    dx = prev[0] - o->accel[0];
    dy = prev[1] - o->accel[1];
    dz = prev[2] - o->accel[2];
    o->accel_change = sqrtf(dz * dz + (dx * dx + dy * dy));

    update_gravity_roll(t, g);
    update_pitch(t, g);
}

/* ---- Objects (5.2) ----------------------------------------------------------------------- */

typedef struct {
    wp_vec2 p[4];
    int n;
} points;

static int near_edge(wp_vec2 p)
{
    const float x0 = -1.0f + 0.05f, x1 = 1.0f - 0.05f;
    const float y0 = -0.75f + 0.05f, y1 = 0.75f - 0.05f;
    return p.x <= x0 || p.x >= x1 || p.y <= y0 || p.y >= y1;
}

static void collect(const wp_report *r, points *pts)
{
    int i, j;

    memset(pts, 0, sizeof *pts);
    if (!(r->flags & WP_HAS_IR))
        return;
    for (i = 0; i < 4; i++) {
        const wp_dot d = r->ir[i];
        wp_vec2 p;
        int dup = 0;
        if (d.x > 1023 || d.y > 767)
            continue;
        p.x = (float)d.x * (2.0f / 1024.0f) - 1023.0f / 1024.0f;
        p.y = (float)(767 - (int)d.y) * (2.0f / 1024.0f) - 767.0f / 1024.0f;
        if (near_edge(p))
            continue;
        for (j = 0; j < pts->n; j++)
            if (pts->p[j].x == p.x && pts->p[j].y == p.y)
                dup = 1;
        if (!dup)
            pts->p[pts->n++] = p;
    }
}

/* ---- Finding the bar (5.3) --------------------------------------------------------------- */

static void set_ends(wp_tracker *t, wp_vec2 e0, int seen0, wp_vec2 e1, int seen1)
{
    t->end[0].p = e0;
    t->end[0].seen = seen0;
    t->end[0].accepted = 1;
    t->end[1].p = e1;
    t->end[1].seen = seen1;
    t->end[1].accepted = 1;
}

/* The bar's direction in the view if it agreed with gravity. */
static wp_vec2 gravity_bar(const wp_tracker *t)
{
    const wp_vec2 R = t->settings.bar_axis, Q = t->grav_roll;
    wp_vec2 o;
    o.x = R.x * Q.x + R.y * Q.y;
    o.y = R.y * Q.x - R.x * Q.y;
    return o;
}

static int find_both(wp_tracker *t, const points *pts)
{
    const wp_vec2 R = t->settings.bar_axis, Q = t->grav_roll;
    float best = 0.9f;
    int i, j, bi = -1, bj = -1;

    for (i = 0; i < pts->n; i++) {
        for (j = i + 1; j < pts->n; j++) {
            const float ex = pts->p[j].x - pts->p[i].x, ey = pts->p[j].y - pts->p[i].y;
            const float r = 1.0f / len2(ex, ey);
            const float d = t->dist_k * r;
            float ox, oy, p;
            if (!(t->dist_k < d && d < t->dist_max))
                continue;
            ox = R.x * ex * r + R.y * ey * r;
            oy = R.y * ex * r - R.x * ey * r;
            p = Q.x * ox + Q.y * oy;
            if ((p < 0.0f ? -p : p) > best) {
                best = p < 0.0f ? -p : p;
                bi = p >= 0.0f ? i : j;
                bj = p >= 0.0f ? j : i;
            }
        }
    }
    if (bi < 0)
        return 0;
    set_ends(t, pts->p[bi], 1, pts->p[bj], 1);
    return 1;
}

static int follow_both(wp_tracker *t, const points *pts)
{
    float best = 2.0f;
    int i, j, bi = -1, bj = -1;

    for (i = 0; i < pts->n; i++) {
        for (j = i + 1; j < pts->n; j++) {
            const float ex = pts->p[j].x - pts->p[i].x, ey = pts->p[j].y - pts->p[i].y;
            const float r = 1.0f / len2(ex, ey);
            const float d = t->dist_k * r;
            float c, q, cost;
            int flip;
            if (!(t->dist_k < d && d < t->dist_max))
                continue;
            c = d - t->bar_dist;
            c = c * (c >= 0.0f ? 1.0f / 0.04f : -1.0f / 0.04f);
            if (!(c < 1.0f))
                continue;
            q = t->dir.x * ex * r + t->dir.y * ey * r;
            flip = q < 0.0f;
            if (flip)
                q = -q;
            if (!(q > 0.9f))
                continue;
            cost = c + (1.0f - q) / (1.0f - 0.9f);
            if (cost < best) {
                best = cost;
                bi = flip ? j : i;
                bj = flip ? i : j;
            }
        }
    }
    if (bi < 0)
        return 0;
    set_ends(t, pts->p[bi], 1, pts->p[bj], 1);
    return 1;
}

static int find_one(wp_tracker *t, const points *pts)
{
    const wp_vec2 o = gravity_bar(t);
    wp_vec2 h;
    int i;

    h.x = o.x * t->trusted_span;
    h.y = o.y * t->trusted_span;
    for (i = 0; i < pts->n; i++) {
        const wp_vec2 p = pts->p[i];
        wp_vec2 p0, p1;
        int out0, out1;
        p0.x = p.x - h.x;
        p0.y = p.y - h.y;
        p1.x = p.x + h.x;
        p1.y = p.y + h.y;
        out0 = near_edge(p0);
        out1 = near_edge(p1);
        if (out0 && !out1) {
            set_ends(t, p0, 0, p, 1);
            return 1;
        }
        if (!out0 && out1) {
            set_ends(t, p, 1, p1, 0);
            return 1;
        }
    }
    return 0;
}

static int follow_one(wp_tracker *t, const points *pts)
{
    float best = 0.1f * 0.1f;
    int k, i, bk = -1, bi = -1;
    wp_vec2 n, h;

    for (k = 0; k < 2; k++) {
        if (!t->end[k].seen || !t->end[k].accepted)
            continue;
        for (i = 0; i < pts->n; i++) {
            const float dx = t->end[k].p.x - pts->p[i].x, dy = t->end[k].p.y - pts->p[i].y;
            const float d2 = dx * dx + dy * dy;
            if (d2 < best) {
                best = d2;
                bk = k;
                bi = i;
            }
        }
    }
    if (bk < 0)
        return 0;
    n = gravity_bar(t);
    h.x = t->span * n.x;
    h.y = t->span * n.y;
    if (bk == 0) {
        wp_vec2 e1;
        e1.x = pts->p[bi].x + h.x;
        e1.y = pts->p[bi].y + h.y;
        set_ends(t, pts->p[bi], 1, e1, 0);
    } else {
        wp_vec2 e0;
        e0.x = pts->p[bi].x - h.x;
        e0.y = pts->p[bi].y - h.y;
        set_ends(t, e0, 0, pts->p[bi], 1);
    }
    return 1;
}

static int find_bar(wp_tracker *t, const points *pts)
{
    const int prev = t->out.status;

    if (t->out.pitch.x <= 0.7f)
        return WP_LOST;
    if (prev == WP_BOTH) {
        if (pts->n >= 2 && follow_both(t, pts))
            return WP_BOTH;
        if (pts->n >= 1 && follow_one(t, pts))
            return WP_ONE;
    } else if (prev != WP_LOST) {
        if (pts->n >= 2 && find_both(t, pts))
            return WP_BOTH;
        if (pts->n >= 1 && follow_one(t, pts))
            return prev < 0 ? WP_ONE_FIRST : WP_ONE;
    } else {
        if (pts->n >= 2 && find_both(t, pts))
            return WP_BOTH;
        if (pts->n == 1 && find_one(t, pts))
            return WP_ONE_FIRST;
    }
    return WP_LOST;
}

/* ---- After finding a bar (5.4) ----------------------------------------------------------- */

static int check_bar(wp_tracker *t, int status)
{
    const wp_vec2 R = t->settings.bar_axis, Q = t->grav_roll;
    const int prev = t->out.status;

    if (status != WP_LOST) {
        const float ex = t->end[1].p.x - t->end[0].p.x, ey = t->end[1].p.y - t->end[0].p.y;
        float r, bx, by;
        t->span = len2(ex, ey);
        r = 1.0f / t->span;
        t->dir.x = ex * r;
        t->dir.y = ey * r;
        t->bar_dist = t->dist_k * r;
        bx = R.x * t->dir.x + R.y * t->dir.y;
        by = R.y * t->dir.x - R.x * t->dir.y;
        if (t->steady_count == 0 && bx * Q.x + by * Q.y <= 0.9f) {
            status = WP_LOST;
            t->end[0].accepted = t->end[1].accepted = 0;
        }
    }
    if (prev == WP_BOTH && status == WP_BOTH) {
        if (t->both_count == 200)
            t->trusted_span = t->span;
        else
            t->both_count++;
    } else {
        t->both_count = 0;
    }
    return status;
}

/* ---- Outputs (5.5) ----------------------------------------------------------------------- */

static void update_outputs(wp_tracker *t, int status)
{
    const wp_settings *s = &t->settings;
    const wp_vec2 R = s->bar_axis, G = s->gravity_axis, N = t->dir;
    const int first = t->out.status == WP_LOST;
    wp_output *o = &t->out;
    wp_vec2 tg, q, m;
    float a, b, k, d, l;

    if (status == WP_LOST) {
        o->status = WP_LOST;
        return;
    }

    /* roll */
    tg.x = R.x * N.x + R.y * N.y;
    tg.y = R.y * N.x - R.x * N.y;
    if (first) {
        o->roll = tg;
        o->roll_step.x = o->roll_step.y = 0.0f;
        o->roll_speed = 0.0f;
    } else {
        wp_vec2 dd, n;
        dd.x = tg.x - o->roll.x;
        dd.y = tg.y - o->roll.y;
        k = factor(&s->roll, len2(dd.x, dd.y));
        n.x = o->roll.x + mul_ftz(k, dd.x);
        n.y = o->roll.y + mul_ftz(k, dd.y);
        l = len2(n.x, n.y);
        n.x = n.x / l;
        n.y = n.y / l;
        o->roll_step.x = n.x - o->roll.x;
        o->roll_step.y = n.y - o->roll.y;
        o->roll_speed = sqrtf(mul_ftz(o->roll_step.x, o->roll_step.x) + mul_ftz(o->roll_step.y, o->roll_step.y));
        o->roll = n;
    }

    /* distance */
    d = t->dist_k / t->span;
    if (first) {
        o->dist = d;
        o->dist_step = 0.0f;
        o->dist_speed = 0.0f;
    } else {
        d = d - o->dist;
        o->dist_step = mul_ftz(factor(&s->distance, d < 0.0f ? -d : d), d);
        o->dist_speed = o->dist_step < 0.0f ? -o->dist_step : o->dist_step;
        o->dist = o->dist + o->dist_step;
    }

    /* position */
    a = N.x * R.x + N.y * R.y;
    m.x = 0.5f * (t->end[0].p.x + t->end[1].p.x);
    b = -N.y * R.x + N.x * R.y;
    m.y = 0.5f * (t->end[0].p.y + t->end[1].p.y);
    q.x = t->gain * (s->centre.x - (a * m.x - b * m.y));
    q.y = t->gain * (s->centre.y - (b * m.x + a * m.y));
    tg.x = -G.y * q.x + G.x * q.y;
    tg.y = -G.x * q.x - G.y * q.y;
    if (first) {
        o->pos = tg;
        o->pos_step.x = o->pos_step.y = 0.0f;
        o->pos_speed = 0.0f;
    } else {
        const float dx = tg.x - o->pos.x, dy = tg.y - o->pos.y;
        k = factor(&s->pointer, len2(dx, dy));
        o->pos_step.x = mul_ftz(k, dx);
        o->pos_step.y = mul_ftz(k, dy);
        o->pos_speed = sqrtf(mul_ftz(o->pos_step.x, o->pos_step.x) + mul_ftz(o->pos_step.y, o->pos_step.y));
        o->pos.x = o->pos.x + o->pos_step.x;
        o->pos.y = o->pos.y + o->pos_step.y;
    }
    o->status = status;
}

/* ---- Each report (5) --------------------------------------------------------------------- */

void wp_feed(wp_tracker *t, const wp_report *r)
{
    points pts;
    int status;

    if (!r) {
        t->out.status = WP_LOST;
        return;
    }
    if (r->flags & WP_HAS_ACCEL)
        update_accel(t, r->accel);
    collect(r, &pts);
    status = find_bar(t, &pts);
    status = check_bar(t, status);
    update_outputs(t, status);
}

int wp_current_centre(const wp_tracker *t, wp_vec2 *centre)
{
    const wp_vec2 R = t->settings.bar_axis, N = t->dir;
    float a, b, mx, my;

    if (t->out.status == WP_LOST)
        return 0;
    a = N.x * R.x + N.y * R.y;
    b = -N.y * R.x + N.x * R.y;
    mx = 0.5f * (t->end[0].p.x + t->end[1].p.x);
    my = 0.5f * (t->end[0].p.y + t->end[1].p.y);
    centre->x = a * mx - b * my;
    centre->y = b * mx + a * my;
    return 1;
}

/* ---- Report rate (section 7) ------------------------------------------------------------- */

/* A repeat is made half a step after it was due: by then a fresh report that arrived with normal
 * timing jitter has taken its place. */
static int repeat_until(wp_tracker *t, double deadline)
{
    int n = 0;

    if (!t->have_last)
        return 0;
    if (deadline - t->next_step > 1.0)
        t->next_step = deadline - 1.0;  /* after a long pause the filters have settled anyway */
    while (t->next_step <= deadline) {
        wp_feed(t, &t->last);
        t->next_step += STEP_SECONDS;
        n++;
    }
    return n;
}

int wp_catch_up(wp_tracker *t, double seconds)
{
    return repeat_until(t, seconds - STEP_SECONDS / 2);
}

double wp_repeat_due(const wp_tracker *t)
{
    return t->have_last ? t->next_step + STEP_SECONDS / 2 : -1.0;
}

void wp_feed_at(wp_tracker *t, const wp_report *r, double seconds)
{
    repeat_until(t, seconds - STEP_SECONDS / 2);
    wp_feed(t, r);
    t->have_last = r != NULL;
    if (r)
        t->last = *r;
    t->next_step = seconds + STEP_SECONDS;
}

/* ---- Placing the pointer (section 8) ----------------------------------------------------- */

static float clampf(float v, float lim)
{
    return v < -lim ? -lim : v > lim ? lim : v;
}

int wp_map_cursor(const wp_output *o, float width, float height, float *x, float *y)
{
    if (o->status <= 0)
        return 0;
    *x = (clampf(o->pos.x, 1.0f) + 1.0f) * 0.5f * width;
    *y = (clampf(o->pos.y, 1.0f) + 1.0f) * 0.5f * height;
    return 1;
}

int wp_map_crosshair_full(const wp_output *o, float width, float height, float *x, float *y)
{
    const float half = 0.5f * width;

    if (o->status <= 0)
        return 0;
    *x = half + clampf(o->pos.x, 1.0f) * half;
    *y = 0.5f * height + clampf(o->pos.y, height / width) * half;
    return 1;
}

int wp_map_crosshair(const wp_output *o, float width, float height, float *x, float *y)
{
    const int wide = width > 1.5f * height;
    const float half = 0.5f * width;

    if (o->status <= 0)
        return 0;
    *x = half + clampf(o->pos.x, wide ? 0.965f : 0.985f) * half;
    *y = 0.5f * height + clampf(o->pos.y, (wide ? 0.985f : 0.98f) * height / width) * half;
    return 1;
}
