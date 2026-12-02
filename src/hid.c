/* wiipointer over hidapi. See hid.h; the protocol itself is in wiimote.c.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#if !defined(_WIN32) && !defined(__APPLE__)
#define _POSIX_C_SOURCE 200809L /* clock_gettime, nanosleep */
#endif
#include "wiipointer/hid.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <hidapi.h>

#include "wiimote.h"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
static double now(void)
{
    LARGE_INTEGER f, c;
    QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)f.QuadPart;
}
static void sleep_ms(int ms)
{
    Sleep((DWORD)ms);
}
#else
#include <time.h>
static double now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}
static void sleep_ms(int ms)
{
    struct timespec ts;
    ts.tv_sec = ms / 1000;
    ts.tv_nsec = (long)(ms % 1000) * 1000000L;
    nanosleep(&ts, NULL);
}
#endif

#define VENDOR 0x057E
#define COMMANDS 32
#define EVENTS 64
#define REPLY_TIMEOUT 0.3   /* seconds to wait for an acknowledgement or a memory read */
#define RESCAN 1.0          /* look for a remote this often while none is connected */
#define MODE 0x37           /* buttons, acceleration, 10 bytes of camera, 6 of extension */

typedef enum { WAIT_NONE, WAIT_ACK, WAIT_READ } wait_kind;
typedef enum { ON_NONE, ON_CALIBRATION, ON_EXTENSION_ID, ON_MP_PROBE, ON_MP_CHECK, ON_MP_CAL, ON_MP_COMMAND } reply_kind;

/* The MotionPlus, as the console handles it: found inactive at 0xA600FE, activated (alone, or
 * passing a Nunchuk through), then active as the extension at 0xA4. */
enum { MP_NONE, MP_PROBING, MP_ACTIVATING, MP_STARTING, MP_READY };
#define MP_PROBE_EVERY 1.0  /* look for an inactive MotionPlus this often while there is none */
#define MP_ACTIVATE_WAIT 1.0 /* go on if the remote does not announce the activated MotionPlus */
#define MP_SWITCH_AFTER 10  /* reports saying a Nunchuk came or went before switching modes */
#define MP_FAILS 3          /* refusals of its command before going on as if it had run */

typedef struct {
    uint8_t data[WM_REPORT_SIZE];
    size_t len;
    wait_kind wait;
    reply_kind on;
    uint16_t addr;          /* low 16 bits, to match a read's answer */
} command;

struct wph_remote {
    char want[64];
    unsigned leds;
    wp_settings settings;
    wp_tracker tracker;
    hid_device *dev;
    int connected;
    char address[64];
    int calibrated;
    unsigned held;
    int extension;          /* the remote says one is plugged in */
    int nunchuk;            /* and it is a Nunchuk, set up */
    int stick[2];
    int rumble;
    command cmd[COMMANDS];
    int chead, clen;
    int waiting, tries;
    double sent_at;
    int count, rate;
    double rate_exact;      /* reports per second, measured over the last second */
    double steps;           /* 5 ms steps owed to the tracker, fractions carried over */
    double since, rescan_at;
    uint8_t stash[WM_REPORT_SIZE];
    int stash_len;
    wp_event events[EVENTS];
    int ehead, elen;
    char problem[256];
    /* the MotionPlus */
    int mp_wanted;
    int mp_state;
    int mp_announced;       /* WP_EVENT_MOTIONPLUS_ATTACHED sent (stays through mode switches) */
    double mp_probe_at, mp_since;
    int mp_ext;             /* the mode to activate: 1 Nunchuk passed through, 0 alone, -1 per status */
    uint8_t mp_mode;        /* 0x04 alone, 0x05 with a Nunchuk */
    uint8_t mp_block[32];   /* its calibration, as read */
    unsigned mp_got;
    int mp_tries;
    int mp_odd;             /* reports in a row whose passthrough bit disagrees with the mode */
    int mp_have;
    wp_mp_sample mp_last;
    int mp_command, mp_fails;
    wp_mp mp;
};

static int hid_users;
static int debug = -1;     /* WIIPOINTER_HID_DEBUG set: log devices and reports to stderr */

static int debugging(void)
{
    if (debug < 0)
        debug = getenv("WIIPOINTER_HID_DEBUG") != NULL;
    return debug;
}

static void dump(const char *dir, const uint8_t *b, size_t n)
{
    size_t i;
    if (!debugging())
        return;
    fprintf(stderr, "%.3f %s", now(), dir);
    for (i = 0; i < n; i++)
        fprintf(stderr, " %02x", b[i]);
    fputc('\n', stderr);
}

/* every HID device the system shows, once: is the remote there at all? */
static void list_devices(void)
{
    static int listed;
    struct hid_device_info *all, *d;
    if (!debugging() || listed++)
        return;
    all = hid_enumerate(0, 0);
    for (d = all; d; d = d->next)
        fprintf(stderr, "hid device %04x:%04x usage %04x:%04x \"%ls\" \"%ls\" serial \"%ls\" %s\n",
                d->vendor_id, d->product_id, d->usage_page, d->usage,
                d->manufacturer_string ? d->manufacturer_string : L"",
                d->product_string ? d->product_string : L"",
                d->serial_number ? d->serial_number : L"", d->path);
    hid_free_enumeration(all);
}

/* ---- Events and buttons ------------------------------------------------------------------ */

static void push_event(wph_remote *r, wp_event_type type, wp_button button)
{
    wp_event *e;
    if (r->elen == EVENTS)
        return;
    e = &r->events[(r->ehead + r->elen++) % EVENTS];
    e->type = type;
    e->button = button;
}

static void set_held(wph_remote *r, unsigned mask, unsigned held)
{
    int b;
    for (b = 0; b < WP_BUTTON_COUNT; b++) {
        const unsigned bit = 1u << b;
        if ((mask & bit) && (r->held & bit) != (held & bit)) {
            r->held ^= bit;
            push_event(r, (held & bit) ? WP_EVENT_PRESSED : WP_EVENT_RELEASED, (wp_button)b);
        }
    }
}

#define REMOTE_BUTTONS ((1u << WP_BUTTON_C) - 1)
#define NUNCHUK_BUTTONS (1u << WP_BUTTON_C | 1u << WP_BUTTON_Z)

/* ---- Commands ---------------------------------------------------------------------------- */

static command *queue(wph_remote *r)
{
    command *c;
    if (r->clen == COMMANDS)
        return NULL;
    c = &r->cmd[(r->chead + r->clen++) % COMMANDS];
    memset(c, 0, sizeof *c);
    return c;
}

static command *queue_write(wph_remote *r, uint8_t space, uint32_t addr, const uint8_t *data, size_t len)
{
    command *c = queue(r);
    if (!c)
        return NULL;
    c->len = wm_write(c->data, space, addr, data, len);
    c->wait = WAIT_ACK;
    return c;
}

static void queue_read(wph_remote *r, uint8_t space, uint32_t addr, uint16_t len, reply_kind on)
{
    command *c = queue(r);
    if (!c)
        return;
    c->len = wm_read(c->data, space, addr, len);
    c->wait = WAIT_READ;
    c->on = on;
    c->addr = (uint16_t)addr;
}

static void queue_mode(wph_remote *r)
{
    command *c = queue(r);
    if (c)
        c->len = wm_mode(c->data, MODE);
}

static void queue_leds(wph_remote *r)
{
    command *c = queue(r);
    if (c)
        c->len = wm_leds(c->data, r->leds);
}

static void lose_remote(wph_remote *r);
static void gave_up(wph_remote *r, const command *c);

static void send_head(wph_remote *r)
{
    command *c = &r->cmd[r->chead];
    uint8_t out[WM_REPORT_SIZE];
    memcpy(out, c->data, c->len);
    out[1] |= (uint8_t)r->rumble; /* every output report carries the rumble bit */
    dump(">", out, c->len);
    if (hid_write(r->dev, out, c->len) < 0) {
        lose_remote(r);
        return;
    }
    r->sent_at = now();
}

static void pop(wph_remote *r)
{
    r->chead = (r->chead + 1) % COMMANDS;
    r->clen--;
    r->waiting = 0;
    r->tries = 0;
}

/* Send what can be sent: commands without an answer at once, the next one once answered. */
static void pump(wph_remote *r)
{
    while (r->connected && r->clen) {
        if (r->waiting) {
            if (now() - r->sent_at < REPLY_TIMEOUT)
                return;
            if (++r->tries < 3) {
                send_head(r);
                return;
            }
            snprintf(r->problem, sizeof r->problem, "the remote did not answer a command (report 0x%02x)",
                     r->cmd[r->chead].data[0]);
            gave_up(r, &r->cmd[r->chead]);
            pop(r);
            continue;
        }
        send_head(r);
        if (!r->connected)
            return;
        if (r->cmd[r->chead].wait == WAIT_NONE) {
            pop(r);
        } else {
            r->waiting = 1;
            return;
        }
    }
}

/* ---- Setup ------------------------------------------------------------------------------- */

static void setup(wph_remote *r)
{
    static const uint8_t on = 0x08, basic = 0x01;
    const int level = r->settings.sensitivity;
    command *c;

    queue_leds(r);
    if ((c = queue(r)))
        c->len = wm_status_request(c->data);
    queue_read(r, WM_EEPROM, 0x0016, 10, ON_CALIBRATION);
    /* the camera, as the Wii sets it up: clocks on, sensitivity, basic (10 byte) objects */
    if ((c = queue(r)))
        c->len = wm_camera_enable(c->data, 0);
    if ((c = queue(r)))
        c->len = wm_camera_enable(c->data, 1);
    queue_write(r, WM_REGISTERS, 0xB00030, &on, 1);
    queue_write(r, WM_REGISTERS, 0xB00000, wm_camera_block1(level), 9);
    queue_write(r, WM_REGISTERS, 0xB0001A, wm_camera_block2(level), 2);
    queue_write(r, WM_REGISTERS, 0xB00033, &basic, 1);
    queue_write(r, WM_REGISTERS, 0xB00030, &on, 1);
    queue_mode(r);
    if (r->mp_wanted) {
        r->mp_state = MP_PROBING;
        queue_read(r, WM_REGISTERS, 0xA600FE, 2, ON_MP_PROBE);
    }
}

static void setup_extension(wph_remote *r)
{
    static const uint8_t init1 = 0x55, init2 = 0x00;
    /* the unencrypted initialisation, then the extension's id */
    queue_write(r, WM_REGISTERS, 0xA400F0, &init1, 1);
    queue_write(r, WM_REGISTERS, 0xA400FB, &init2, 1);
    queue_read(r, WM_REGISTERS, 0xA400FA, 6, ON_EXTENSION_ID);
    queue_mode(r);
}

static void lose_nunchuk(wph_remote *r)
{
    if (!r->nunchuk)
        return;
    r->nunchuk = 0;
    r->stick[0] = r->stick[1] = 0;
    set_held(r, NUNCHUK_BUTTONS, 0);
    push_event(r, WP_EVENT_NUNCHUK_DETACHED, WP_BUTTON_A);
}

/* ---- The MotionPlus ---------------------------------------------------------------------- */

static void lose_motionplus(wph_remote *r)
{
    if (r->mp_announced)
        push_event(r, WP_EVENT_MOTIONPLUS_DETACHED, WP_BUTTON_A);
    if (r->mp_state >= MP_STARTING)
        lose_nunchuk(r);    /* it was plugged into the MotionPlus */
    r->mp_announced = 0;
    r->mp_state = MP_NONE;
    r->mp_ext = -1;
    r->mp_got = 0;
    r->mp_odd = r->mp_have = 0;
    r->mp_command = r->mp_fails = 0;
    r->mp_probe_at = now() + MP_PROBE_EVERY;
    wp_mp_update(&r->mp, 2, NULL);
}

/* 0x55 to 0xA600F0, then the mode to 0xA600FE: it leaves 0xA6 and becomes the extension */
static void activate_motionplus(wph_remote *r)
{
    static const uint8_t init = 0x55;
    r->mp_mode = (r->mp_ext >= 0 ? r->mp_ext : r->extension) ? 0x05 : 0x04;
    r->mp_ext = -1;
    r->mp_state = MP_ACTIVATING;
    r->mp_since = now();
    queue_write(r, WM_REGISTERS, 0xA600F0, &init, 1);
    queue_write(r, WM_REGISTERS, 0xA600FE, &r->mp_mode, 1);
}

/* active: unencrypted, check its mode, read its calibration (two reads of 16) */
static void start_motionplus(wph_remote *r)
{
    static const uint8_t zero = 0x00;
    r->mp_state = MP_STARTING;
    r->mp_got = 0;
    r->mp_tries = 0;
    queue_write(r, WM_REGISTERS, 0xA400FB, &zero, 1);
    queue_read(r, WM_REGISTERS, 0xA400FE, 2, ON_MP_CHECK);
    queue_read(r, WM_REGISTERS, 0xA40020, 16, ON_MP_CAL);
    queue_read(r, WM_REGISTERS, 0xA40030, 16, ON_MP_CAL);
    queue_mode(r);
}

static void motionplus_ready(wph_remote *r)
{
    wp_mp_calibration cal;
    if (!wp_mp_calibration_parse(&cal, r->mp_block))
        snprintf(r->problem, sizeof r->problem, "the MotionPlus's calibration is damaged: using the console's defaults");
    wp_mp_set_calibration(&r->mp, &cal);
    r->mp_state = MP_READY;
    r->mp_have = 0;
    if (!r->mp_announced)
        push_event(r, WP_EVENT_MOTIONPLUS_ATTACHED, WP_BUTTON_A);
    r->mp_announced = 1;
}

/* A Nunchuk was plugged into it or pulled out: deactivate and activate again in the other mode. */
static void switch_motionplus(wph_remote *r, int ext)
{
    static const uint8_t off = 0x55;
    lose_nunchuk(r);
    r->mp_state = MP_PROBING;
    r->mp_ext = ext;
    r->mp_odd = r->mp_have = 0;
    queue_write(r, WM_REGISTERS, 0xA400F0, &off, 1);
    queue_read(r, WM_REGISTERS, 0xA600FE, 2, ON_MP_PROBE);
}

static void mp_command_result(wph_remote *r, int status)
{
    r->mp_command = 0;
    if (status < 0 && ++r->mp_fails >= MP_FAILS)
        status = 1;         /* a MotionPlus that refuses it: go on as if it had run */
    if (status > 0)
        r->mp_fails = 0;
    if (r->mp_state == MP_READY)
        wp_mp_command_done(&r->mp, status);
}

/* A memory read for the MotionPlus came back (data NULL: failed or never answered). */
static void mp_answer(wph_remote *r, const command *c, const uint8_t *data, size_t len)
{
    if (c->on == ON_MP_PROBE && r->mp_state == MP_PROBING) {
        if (data && len >= 2 && data[1] == 0x05) {
            activate_motionplus(r);
        } else {
            r->mp_state = MP_NONE;
            r->mp_probe_at = now() + MP_PROBE_EVERY;
        }
    } else if (c->on == ON_MP_CHECK && r->mp_state == MP_STARTING) {
        if (!data || len < 2 || data[1] != 0x05)
            lose_motionplus(r);
    } else if (c->on == ON_MP_CAL && r->mp_state == MP_STARTING) {
        if (data && len == 16) {
            memcpy(r->mp_block + (c->addr - 0x0020), data, 16);
            r->mp_got |= c->addr == 0x0020 ? 1u : 2u;
            if (r->mp_got == 3)
                motionplus_ready(r);
        } else if (++r->mp_tries < MP_FAILS) {
            queue_read(r, WM_REGISTERS, 0xA40000u | c->addr, 16, ON_MP_CAL);
        } else {
            memset(r->mp_block, 0, sizeof r->mp_block); /* fails its check: the defaults */
            motionplus_ready(r);
        }
    }
}

static void gave_up(wph_remote *r, const command *c)
{
    if (c->on == ON_MP_COMMAND)
        mp_command_result(r, -1);
    else
        mp_answer(r, c, NULL, 0);
}

/* The 6 extension bytes of a report while the MotionPlus is active; steps: 5 ms steps covered. */
static void motionplus_data(wph_remote *r, const uint8_t *e, int steps)
{
    wp_mp_sample s;
    if (wp_mp_decode(e, &s)) {
        const int ext = e[4] & 0x01;    /* something is plugged into it */
        r->mp_last = s;
        r->mp_have = 1;
        if (ext != (r->mp_mode == 0x05)) {
            if (++r->mp_odd >= MP_SWITCH_AFTER) {
                switch_motionplus(r, ext);
                return;
            }
        } else {
            r->mp_odd = 0;
        }
    } else if (r->mp_have) {
        if (r->mp_mode == 0x05) {
            int c, z;
            if (!r->nunchuk) {
                r->nunchuk = 1;
                push_event(r, WP_EVENT_NUNCHUK_ATTACHED, WP_BUTTON_A);
            }
            wm_nunchuk_passthrough(e, &r->stick[0], &r->stick[1], &c, &z);
            set_held(r, NUNCHUK_BUTTONS, (c ? 1u << WP_BUTTON_C : 0) | (z ? 1u << WP_BUTTON_Z : 0));
        }
        s = r->mp_last;     /* the last reading stands for the passed-through report */
    } else {
        return;
    }
    if (r->mp_state == MP_READY) {
        const double t = now();
        while (steps--)
            wp_mp_push(&r->mp, &s, t);
    }
}

/* Once per wph_poll: the read, the command the start-up calibration asks for, the search. */
static void motionplus_frame(wph_remote *r)
{
    const double t = now();
    if (!r->mp_wanted || !r->connected)
        return;
    if (r->mp_state == MP_NONE && t >= r->mp_probe_at && !r->clen) {
        r->mp_state = MP_PROBING;
        queue_read(r, WM_REGISTERS, 0xA600FE, 2, ON_MP_PROBE);
    }
    if (r->mp_state == MP_ACTIVATING && t - r->mp_since > MP_ACTIVATE_WAIT)
        start_motionplus(r);
    wp_mp_update(&r->mp, r->mp_state != MP_READY ? 2 : r->mp_mode == 0x05 ? 1 : 0, wp_get(&r->tracker));
    if (r->mp_state == MP_READY && !r->mp_command && wp_mp_command_wanted(&r->mp)) {
        static const uint8_t zero = 0x00;
        command *c = queue_write(r, WM_REGISTERS, WP_MP_COMMAND_ADDRESS, &zero, 1);
        if (c) {
            c->on = ON_MP_COMMAND;
            r->mp_command = 1;
        }
    }
}

/* ---- Connection -------------------------------------------------------------------------- */

static void lose_remote(wph_remote *r)
{
    if (!r->connected)
        return;
    set_held(r, ~0u, 0);
    if (r->mp_wanted)
        lose_motionplus(r);
    lose_nunchuk(r);
    hid_close(r->dev);
    r->dev = NULL;
    r->connected = 0;
    r->address[0] = 0;
    r->clen = r->chead = r->waiting = 0;
    r->stash_len = 0;
    wp_feed(&r->tracker, NULL);
    push_event(r, WP_EVENT_DISCONNECTED, WP_BUTTON_A);
    r->rescan_at = now() + RESCAN;
}

static void find_remote(wph_remote *r)
{
    struct hid_device_info *list, *d;
    char serial[64];

    list_devices();
    list = hid_enumerate(VENDOR, 0);

    for (d = list; d; d = d->next) {
        size_t i;
        if (d->product_id != 0x0306 && d->product_id != 0x0330)
            continue;
        serial[0] = 0;
        for (i = 0; d->serial_number && d->serial_number[i] && i + 1 < sizeof serial; i++)
            serial[i] = d->serial_number[i] < 128 ? (char)d->serial_number[i] : '?';
        if (d->serial_number)
            serial[i] = 0;
        if (r->want[0] && strcmp(r->want, serial) != 0)
            continue;
        r->dev = hid_open_path(d->path);
        if (!r->dev) {
            snprintf(r->problem, sizeof r->problem, "cannot open the remote (%s)", d->path);
            continue;
        }
        hid_set_nonblocking(r->dev, 1);
        snprintf(r->address, sizeof r->address, "%s", serial);
        break;
    }
    hid_free_enumeration(list);
    if (!r->dev)
        return;
    r->connected = 1;
    r->problem[0] = 0;
    r->held = 0;
    r->extension = r->nunchuk = r->calibrated = 0;
    r->mp_state = MP_NONE;
    r->mp_ext = -1;
    r->count = r->rate = 0;
    r->rate_exact = r->steps = 0;
    r->since = now();
    wp_reset(&r->tracker);
    wp_set_calibration(&r->tracker, NULL);
    push_event(r, WP_EVENT_CONNECTED, WP_BUTTON_A);
    setup(r);
}

/* ---- Input ------------------------------------------------------------------------------- */

static void answered(wph_remote *r, const wm_input *in)
{
    command *c = &r->cmd[r->chead];
    if (!r->waiting)
        return;
    if (in->id == 0x22 && c->wait == WAIT_ACK && in->ack_report == c->data[0]) {
        if (c->on == ON_MP_COMMAND)
            mp_command_result(r, in->ack_error ? -1 : 1);
        else if (in->ack_error)
            snprintf(r->problem, sizeof r->problem, "the remote refused a write to %02x%02x%02x (error %d)",
                     c->data[2], c->data[3], c->data[4], in->ack_error);
        pop(r);
    } else if (in->id == 0x21 && c->wait == WAIT_READ && in->read_addr == c->addr) {
        if (c->on == ON_CALIBRATION && !in->read_error && in->read_len >= 10) {
            wp_calibration cal;
            if (wp_calibration_parse(&cal, in->read_data)) {
                wp_set_calibration(&r->tracker, &cal);
                r->calibrated = 1;
            } else {
                snprintf(r->problem, sizeof r->problem, "the remote's accelerometer calibration is damaged");
            }
        } else if (c->on == ON_EXTENSION_ID && !in->read_error && in->read_len >= 6) {
            const uint8_t *id = in->read_data;
            if (id[2] == 0xA4 && id[3] == 0x20 && id[4] == 0x00 && id[5] == 0x00 && !r->nunchuk) {
                r->nunchuk = 1;
                push_event(r, WP_EVENT_NUNCHUK_ATTACHED, WP_BUTTON_A);
            }
        } else if (c->on >= ON_MP_PROBE) {
            mp_answer(r, c, in->read_error ? NULL : in->read_data, in->read_len);
        }
        pop(r);
    }
}

static void handle(wph_remote *r, const uint8_t *buf, int len)
{
    wm_input in;
    dump("<", buf, (size_t)len);
    if (!wm_parse(buf, (size_t)len, &in))
        return;
    if (in.has_buttons)
        set_held(r, REMOTE_BUTTONS, in.buttons);
    if (in.id == 0x20) {
        /* a status report: the remote stops sending data until its mode is set again */
        if (r->mp_state == MP_ACTIVATING) {
            if (in.extension)
                start_motionplus(r);
        } else if (r->mp_state >= MP_STARTING) {
            if (!in.extension)
                lose_motionplus(r);     /* pulled out */
        } else if (in.extension && !r->extension) {
            setup_extension(r);
        } else if (!in.extension && r->extension) {
            lose_nunchuk(r);
        }
        r->extension = in.extension;
        queue_mode(r);
        return;
    }
    if (in.id == 0x21 || in.id == 0x22) {
        answered(r, &in);
        return;
    }
    if (in.id >= 0x30) {
        wp_report rep;
        int i, n = 1;
        r->count++;
        /* The Wii steps its filters every 5 ms. A report covers 200 / rate of those steps
         * (2 at a PC's usual 100 per second, 3 at macOS's 66): repeat it for each. */
        if (r->rate_exact > 0 && r->rate_exact < 190) {
            r->steps += 200.0 / r->rate_exact;
            n = (int)r->steps;
            r->steps -= n;
            n = n < 1 ? 1 : n > 8 ? 8 : n;
        }
        memset(&rep, 0, sizeof rep);
        if (in.has_accel && r->calibrated) {
            rep.flags |= WP_HAS_ACCEL;
            for (i = 0; i < 3; i++)
                rep.accel[i] = in.accel[i];
        }
        if (in.has_ir) {
            rep.flags |= WP_HAS_IR;
            for (i = 0; i < 4; i++) {
                rep.ir[i].x = in.ir[i][0];
                rep.ir[i].y = in.ir[i][1];
            }
        }
        if (in.ext && in.ext_len >= 6 && r->mp_state >= MP_STARTING) {
            motionplus_data(r, in.ext, n);
        } else if (in.ext && in.ext_len >= 6 && r->nunchuk && r->mp_state != MP_ACTIVATING) {
            int c, z;
            wm_nunchuk(in.ext, &r->stick[0], &r->stick[1], &c, &z);
            set_held(r, NUNCHUK_BUTTONS, (c ? 1u << WP_BUTTON_C : 0) | (z ? 1u << WP_BUTTON_Z : 0));
        }
        if (rep.flags)
            while (n--)
                wp_feed(&r->tracker, &rep);
    }
}

/* ---- API --------------------------------------------------------------------------------- */

wph_remote *wph_open(const wp_settings *settings, const wph_options *options)
{
    wph_remote *r = calloc(1, sizeof *r);
    if (!r)
        return NULL;
    if (hid_users++ == 0)
        hid_init();
    r->settings = *settings;
    r->leds = 1;
    if (options) {
        if (options->address)
            snprintf(r->want, sizeof r->want, "%s", options->address);
        if (options->leds)
            r->leds = options->leds;
        if (options->motionplus) {
            r->mp_wanted = 1;
            wp_mp_init(&r->mp, options->motionplus);
        }
    }
    wp_init(&r->tracker, settings, NULL);
    find_remote(r);
    if (!r->connected)
        r->rescan_at = now() + RESCAN;
    pump(r);
    return r;
}

void wph_close(wph_remote *r)
{
    if (!r)
        return;
    if (r->dev)
        hid_close(r->dev);
    free(r);
    if (--hid_users == 0)
        hid_exit();
}

void wph_wait(wph_remote *r, int max_ms)
{
    if (r->elen)
        return;
    if (r->connected && !r->stash_len) {
        const int n = hid_read_timeout(r->dev, r->stash, sizeof r->stash, max_ms);
        if (n > 0)
            r->stash_len = n;
        else if (n < 0)
            lose_remote(r);
    } else if (!r->connected) {
        int ms = (int)((r->rescan_at - now()) * 1000.0) + 1;
        if (max_ms >= 0 && max_ms < ms)
            ms = max_ms;
        if (ms > 0)
            sleep_ms(ms);
    }
}

int wph_poll(wph_remote *r, wp_event *events, int max)
{
    const double t = now();
    uint8_t buf[WM_REPORT_SIZE];
    int n, out = 0;

    if (!r->connected && t >= r->rescan_at) {
        find_remote(r);
        if (!r->connected)
            r->rescan_at = t + RESCAN;
    }
    if (r->connected && r->stash_len) {
        handle(r, r->stash, r->stash_len);
        r->stash_len = 0;
    }
    while (r->connected && (n = hid_read_timeout(r->dev, buf, sizeof buf, 0)) != 0) {
        if (n < 0) {
            lose_remote(r);
            break;
        }
        handle(r, buf, n);
    }
    motionplus_frame(r);
    pump(r);
    if (r->connected && t - r->since >= 1.0) {
        r->rate_exact = r->count / (t - r->since);
        r->rate = (int)(r->rate_exact + 0.5);
        r->count = 0;
        r->since = t;
    }
    while (out < max && r->elen) {
        events[out++] = r->events[r->ehead];
        r->ehead = (r->ehead + 1) % EVENTS;
        r->elen--;
    }
    return out;
}

const wp_output *wph_pointer(wph_remote *r)
{
    return wp_get(&r->tracker);
}

wp_tracker *wph_tracker(wph_remote *r)
{
    return &r->tracker;
}

int wph_connected(const wph_remote *r)
{
    return r->connected;
}

const char *wph_address(const wph_remote *r)
{
    return r->address;
}

unsigned wph_held(const wph_remote *r)
{
    return r->held;
}

int wph_nunchuk(const wph_remote *r, int *x, int *y)
{
    if (!r->nunchuk)
        return 0;
    *x = r->stick[0];
    *y = r->stick[1];
    return 1;
}

int wph_calibrated(const wph_remote *r)
{
    return r->calibrated;
}

int wph_rate(const wph_remote *r)
{
    return r->rate;
}

wp_mp *wph_motionplus(wph_remote *r)
{
    return r->mp_announced ? &r->mp : NULL;
}

void wph_rumble(wph_remote *r, int on)
{
    r->rumble = !!on;
    if (r->connected) {
        queue_leds(r); /* any report carries the rumble bit; this one changes nothing else */
        pump(r);
    }
}

const char *wph_problem(const wph_remote *r)
{
    return r->problem;
}
