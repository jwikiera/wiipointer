/* wiipointer on Linux, through hid-wiimote.
 *
 * The driver splits each remote into input devices: "Nintendo Wii Remote" (buttons), "... IR"
 * (camera slots as ABS_HAT0X..ABS_HAT3Y, raw, 1023 when empty), "... Accelerometer" (ABS_RX..RZ,
 * raw minus 512, uncalibrated) and, while plugged in, "... Nunchuk". It turns the camera and the
 * accelerometer on only while their device is open. Opening them, merging their events back into
 * the remote's reports and reading the calibration the driver ignores is most of what this file
 * does. The MotionPlus likewise runs while "... Motion Plus" is open; its raw data and calibration
 * are read from the hidraw node, which sees every report the remote sends.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#define _GNU_SOURCE
#include "wiipointer/linux.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <linux/input.h>
#include <math.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/epoll.h>
#include <sys/inotify.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include "wiimote.h"

enum { NODE_BUTTONS, NODE_ACCEL, NODE_IR, NODE_NUNCHUK, NODE_MOTIONPLUS, NODE_COUNT };

static const char *const node_names[NODE_COUNT] = {
    "Nintendo Wii Remote", "Nintendo Wii Remote Accelerometer", "Nintendo Wii Remote IR",
    "Nintendo Wii Remote Nunchuk", "Nintendo Wii Remote Motion Plus"};

#define TAG_INOTIFY 100
#define TAG_RAW 101
#define QUEUE 64
#define CHUNK 256
#define GROUP_GAP 0.001     /* the devices' events from one remote report lie closer than this */
#define GROUP_WAIT 0.002    /* how long an accelerometer change waits for the IR part */
#define RESCAN_IDLE 2.0     /* look for a remote this often even without hotplug news */
#define RESCAN_SETTLE 0.2   /* after a device node appears, give udev time to set permissions */
#define MP_LIVE 0.25        /* the MotionPlus counts as active this long after the driver's last event */
#define MP_SETTLE 0.5       /* no MotionPlus samples this long after a Nunchuk comes or goes */
#define MP_CAL_WAIT 0.5     /* retry the calibration read after this long */
#define MP_CAL_TRIES 5
#define MP_ACK_WAIT 0.5     /* the command counts as failed (and is sent again) after this long */

enum { MP_OFF, MP_WAITING, MP_READY };

struct node {
    int fd;
    int dropped;            /* SYN_DROPPED seen: ignore events until the next SYN_REPORT */
};

struct wpl_remote {
    int grab;
    char want[32];
    int epoll, inotify;
    int connected;
    char hid[PATH_MAX];
    char address[32];
    struct node node[NODE_COUNT];
    int calibrated;
    wp_calibration cal;
    char problem[640];
    wp_tracker tracker;
    int ir[8];
    int accel[3];
    int stick[2];
    unsigned held;
    int pending;
    double pending_time;
    double rescan_at;
    wp_event queue[QUEUE];
    int qhead, qlen;
    struct input_event buf[2][CHUNK];
    /* the MotionPlus */
    int mp_wanted;
    int raw;                /* hidraw: raw reports and memory reads */
    int mp_state;
    double mp_live;         /* the driver's last MotionPlus event, plus MP_LIVE */
    double mp_settle;       /* no samples before this */
    uint8_t mp_block[32];   /* its calibration, as read */
    unsigned mp_got;        /* bit 0: bytes 0-15 arrived, bit 1: bytes 16-31 */
    int mp_tries;
    double mp_asked;
    int mp_command;         /* our command write waits for its acknowledgement */
    double mp_command_at;
    int mp_have, mp_passed; /* a sample seen; MotionPlus reports since a passed-through one */
    wp_mp_sample mp_last;
    int raw_count;          /* data reports in the current second */
    double raw_since, raw_rate, raw_steps;
    wp_mp mp;
};

double wpl_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static double event_time(const struct input_event *e)
{
#ifdef input_event_sec
    return (double)e->input_event_sec + (double)e->input_event_usec * 1e-6;
#else
    return (double)e->time.tv_sec + (double)e->time.tv_usec * 1e-6;
#endif
}

static void push(wpl_remote *r, wp_event_type type, wp_button button)
{
    wp_event *e;
    if (r->qlen == QUEUE)
        return;
    e = &r->queue[(r->qhead + r->qlen++) % QUEUE];
    e->type = type;
    e->button = button;
}

static void set_held(wpl_remote *r, wp_button b, int down)
{
    const unsigned bit = 1u << b;
    if (!!(r->held & bit) == !!down)
        return;
    r->held ^= bit;
    push(r, down ? WP_EVENT_PRESSED : WP_EVENT_RELEASED, b);
}

static int button_of(int kind, int code)
{
    if (kind == NODE_NUNCHUK)
        return code == BTN_C ? WP_BUTTON_C : code == BTN_Z ? WP_BUTTON_Z : -1;
    switch (code) {
    case BTN_A: return WP_BUTTON_A;
    case BTN_B: return WP_BUTTON_B;
    case BTN_1: return WP_BUTTON_ONE;
    case BTN_2: return WP_BUTTON_TWO;
    case KEY_NEXT: return WP_BUTTON_PLUS;
    case KEY_PREVIOUS: return WP_BUTTON_MINUS;
    case BTN_MODE: return WP_BUTTON_HOME;
    case KEY_UP: return WP_BUTTON_UP;
    case KEY_DOWN: return WP_BUTTON_DOWN;
    case KEY_LEFT: return WP_BUTTON_LEFT;
    case KEY_RIGHT: return WP_BUTTON_RIGHT;
    default: return -1;
    }
}

/* ---- sysfs ------------------------------------------------------------------------------- */

static int read_line(const char *path, char *buf, size_t n)
{
    FILE *f = fopen(path, "re");
    int ok = 0;
    if (!f)
        return 0;
    if (fgets(buf, (int)n, f)) {
        buf[strcspn(buf, "\n")] = 0;
        ok = 1;
    }
    fclose(f);
    return ok;
}

/* The kind of an event node, or -1 if it is not a part of a Wii Remote we use. */
static int node_kind(const char *event)
{
    char path[PATH_MAX], name[128];
    int k;
    snprintf(path, sizeof path, "/sys/class/input/%s/device/name", event);
    if (!read_line(path, name, sizeof name))
        return -1;
    for (k = 0; k < NODE_COUNT; k++)
        if (!strcmp(name, node_names[k]))
            return k;
    return -1;
}

/* The sysfs directory of the HID device an event node belongs to:
 * /sys/devices/.../0005:057E:0306.0007/input/input23/event19 -> .../0005:057E:0306.0007 */
static int hid_of(const char *event, char *out)
{
    char path[PATH_MAX];
    char *s;
    int i;
    snprintf(path, sizeof path, "/sys/class/input/%s/device", event);
    if (!realpath(path, out))
        return 0;
    for (i = 0; i < 2; i++) {
        s = strrchr(out, '/');
        if (!s || s == out)
            return 0;
        *s = 0;
    }
    return 1;
}

static void address_of(const char *hid, char *out, size_t n)
{
    char path[PATH_MAX + 16], line[256];
    FILE *f;
    out[0] = 0;
    snprintf(path, sizeof path, "%s/uevent", hid);
    f = fopen(path, "re");
    if (!f)
        return;
    while (fgets(line, sizeof line, f)) {
        if (!strncmp(line, "HID_UNIQ=", 9)) {
            line[strcspn(line, "\n")] = 0;
            if (snprintf(out, n, "%s", line + 9) >= (int)n)
                out[0] = 0;
        }
    }
    fclose(f);
}

/* ---- Calibration through hidraw ---------------------------------------------------------- */

static int find_hidraw(const char *hid, char *dev, size_t n)
{
    char path[PATH_MAX + 16];
    struct dirent *d;
    DIR *dir;
    int found = 0;
    snprintf(path, sizeof path, "%s/hidraw", hid);
    dir = opendir(path);
    if (!dir)
        return 0;
    while (!found && (d = readdir(dir)))
        if (!strncmp(d->d_name, "hidraw", 6))
            found = snprintf(dev, n, "/dev/%s", d->d_name) < (int)n;
    closedir(dir);
    return found;
}

/* Ask for 10 bytes of EEPROM at 0x0016 (output report 0x17) and wait for the answer (input
 * report 0x21), the way a Wii does. hid-wiimote neither reads nor applies this calibration. */
static void read_calibration(wpl_remote *r)
{
    static const unsigned char request[7] = {0x17, 0x00, 0x00, 0x00, 0x16, 0x00, 0x0A};
    char dev[64];
    int fd, attempt;

    r->calibrated = 0;
    if (!find_hidraw(r->hid, dev, sizeof dev)) {
        snprintf(r->problem, sizeof r->problem,
                 "no hidraw node for the remote: accelerometer calibration unknown, accelerometer not used");
        return;
    }
    fd = open(dev, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        snprintf(r->problem, sizeof r->problem,
                 "cannot open %s (%s): accelerometer calibration unknown, accelerometer not used; "
                 "install udev/70-wiipointer.rules", dev, strerror(errno));
        return;
    }
    for (attempt = 0; attempt < 3 && !r->calibrated; attempt++) {
        const double end = wpl_now() + 0.3;
        if (write(fd, request, sizeof request) != (ssize_t)sizeof request)
            break;
        while (!r->calibrated && wpl_now() < end) {
            struct pollfd p = {fd, POLLIN, 0};
            unsigned char b[64];
            ssize_t n;
            if (poll(&p, 1, 20) <= 0)
                continue;
            n = read(fd, b, sizeof b);
            if (n >= 16 && b[0] == 0x21 && !(b[3] & 0x0F) && b[4] == 0x00 && b[5] == 0x16)
                r->calibrated = wp_calibration_parse(&r->cal, b + 6);
        }
    }
    close(fd);
    if (!r->calibrated)
        snprintf(r->problem, sizeof r->problem,
                 "the remote did not send its accelerometer calibration: accelerometer not used");
}

/* ---- The MotionPlus ---------------------------------------------------------------------- */

static void raw_write(wpl_remote *r, const uint8_t *b, size_t n)
{
    if (write(r->raw, b, n) != (ssize_t)n && r->mp_state != MP_READY)
        snprintf(r->problem, sizeof r->problem, "cannot write to the remote's hidraw node (%s)", strerror(errno));
}

static void open_raw(wpl_remote *r)
{
    char dev[64];
    struct epoll_event ev;

    r->raw = -1;
    if (!find_hidraw(r->hid, dev, sizeof dev) || (r->raw = open(dev, O_RDWR | O_NONBLOCK | O_CLOEXEC)) < 0) {
        snprintf(r->problem, sizeof r->problem,
                 "cannot open the remote's hidraw node: MotionPlus not used; install udev/70-wiipointer.rules");
        return;
    }
    memset(&ev, 0, sizeof ev);
    ev.events = EPOLLIN;
    ev.data.u32 = TAG_RAW;
    epoll_ctl(r->epoll, EPOLL_CTL_ADD, r->raw, &ev);
    r->raw_count = 0;
    r->raw_since = wpl_now();
    r->raw_rate = r->raw_steps = 0;
}

static void mp_off(wpl_remote *r)
{
    if (r->mp_state == MP_READY)
        push(r, WP_EVENT_MOTIONPLUS_DETACHED, WP_BUTTON_A);
    r->mp_state = MP_OFF;
    r->mp_live = 0;
    r->mp_got = 0;
    r->mp_tries = 0;
    r->mp_command = 0;
    r->mp_have = 0;
    r->mp_passed = 0;
    wp_mp_update(&r->mp, 2, NULL);
}

static void close_raw(wpl_remote *r)
{
    mp_off(r);
    if (r->raw < 0)
        return;
    epoll_ctl(r->epoll, EPOLL_CTL_DEL, r->raw, NULL);
    close(r->raw);
    r->raw = -1;
}

/* 32 bytes at 0xA40020: the active MotionPlus's calibration (two answers of 16) */
static void ask_mp_calibration(wpl_remote *r)
{
    uint8_t out[WM_REPORT_SIZE];
    r->mp_got = 0;
    r->mp_asked = wpl_now();
    r->mp_tries++;
    raw_write(r, out, wm_read(out, WM_REGISTERS, 0xA40020, 32));
}

static void mp_calibrated(wpl_remote *r)
{
    wp_mp_calibration cal;
    if (!wp_mp_calibration_parse(&cal, r->mp_block))
        snprintf(r->problem, sizeof r->problem, "the MotionPlus's calibration is damaged: using the console's defaults");
    wp_mp_set_calibration(&r->mp, &cal);
    r->mp_state = MP_READY;
    push(r, WP_EVENT_MOTIONPLUS_ATTACHED, WP_BUTTON_A);
}

/* how many of the Wii's 5 ms steps the latest report covers, from the measured report rate */
static int raw_steps(wpl_remote *r, double t)
{
    int n = 1;
    r->raw_count++;
    if (t - r->raw_since >= 1.0) {
        r->raw_rate = r->raw_count / (t - r->raw_since);
        r->raw_count = 0;
        r->raw_since = t;
    }
    if (r->raw_rate > 0 && r->raw_rate < 190) {
        r->raw_steps += 200.0 / r->raw_rate;
        n = (int)r->raw_steps;
        r->raw_steps -= n;
        n = n < 1 ? 1 : n > 8 ? 8 : n;
    }
    return n;
}

static void raw_report(wpl_remote *r, const uint8_t *b, size_t len, double t)
{
    wm_input in;
    wp_mp_sample s;
    int n;

    if (!wm_parse(b, len, &in))
        return;
    if (in.id == 0x21) {
        const unsigned at = in.read_addr;
        if (r->mp_state != MP_WAITING || (at != 0x0020 && at != 0x0030))
            return;
        if (in.read_error || in.read_len != 16) {
            r->mp_got = 0;              /* asked again after MP_CAL_WAIT */
            return;
        }
        memcpy(r->mp_block + (at - 0x0020), in.read_data, 16);
        r->mp_got |= at == 0x0020 ? 1u : 2u;
        if (r->mp_got == 3)
            mp_calibrated(r);
        return;
    }
    if (in.id == 0x22) {
        if (r->mp_command && in.ack_report == 0x16) {
            r->mp_command = 0;
            wp_mp_command_done(&r->mp, in.ack_error ? -1 : 1);
        }
        return;
    }
    if (in.id < 0x30)
        return;
    n = raw_steps(r, t);
    if (!in.ext || in.ext_len < 6 || t >= r->mp_live)
        return;
    if (wp_mp_decode(in.ext, &s)) {
        r->mp_last = s;
        r->mp_have = 1;
        if (r->mp_passed < 1000)
            r->mp_passed++;
    } else if (r->mp_have) {
        s = r->mp_last;                 /* a passed-through report: the last reading stands */
        r->mp_passed = 0;
    } else {
        return;
    }
    if (r->mp_state == MP_OFF) {
        r->mp_state = MP_WAITING;
        r->mp_tries = 0;
        ask_mp_calibration(r);
    }
    if (r->mp_state == MP_READY && t >= r->mp_settle)
        while (n--)
            wp_mp_push(&r->mp, &s, t);
}

static void read_raw(wpl_remote *r)
{
    uint8_t b[64];
    ssize_t n;
    while (r->raw >= 0 && (n = read(r->raw, b, sizeof b)) != 0) {
        if (n < 0) {
            if (errno == EINTR)
                continue;
            if (errno != EAGAIN)
                close_raw(r);
            return;
        }
        raw_report(r, b, (size_t)n, wpl_now());
    }
}

/* Once per wpl_poll: retries, the start-up calibration's command, then the read itself. */
static void mp_frame(wpl_remote *r, double now)
{
    if (!r->mp_wanted)
        return;
    if (r->mp_state != MP_OFF && now >= r->mp_live && r->node[NODE_MOTIONPLUS].fd < 0)
        mp_off(r);
    if (r->mp_state == MP_WAITING && r->mp_got != 3 && now - r->mp_asked > MP_CAL_WAIT) {
        if (r->mp_tries < MP_CAL_TRIES) {
            ask_mp_calibration(r);
        } else {
            memset(r->mp_block, 0, sizeof r->mp_block);   /* fails its check: the defaults */
            mp_calibrated(r);
        }
    }
    if (r->mp_state != MP_READY)
        return;
    if (r->mp_command && now - r->mp_command_at > MP_ACK_WAIT) {
        r->mp_command = 0;
        wp_mp_command_done(&r->mp, -1);
    }
    if (wp_mp_command_wanted(&r->mp) && !r->mp_command) {
        /* what the console sends when the start-up calibration asks; without hidraw write
         * access it counts as done */
        static const uint8_t zero = 0x00;
        uint8_t out[WM_REPORT_SIZE];
        r->mp_command = 1;
        r->mp_command_at = now;
        if (write(r->raw, out, wm_write(out, WM_REGISTERS, WP_MP_COMMAND_ADDRESS, &zero, 1)) < 0) {
            r->mp_command = 0;
            wp_mp_command_done(&r->mp, 1);
        }
    }
    wp_catch_up(&r->tracker, now);
    /* while the driver reconfigures it (a Nunchuk came or went) it counts as absent, as in the
     * hidapi backend's mode switch: samples and time step start afresh afterwards */
    wp_mp_update(&r->mp, now >= r->mp_live || now < r->mp_settle ? 2 : r->mp_passed < 8 ? 1 : 0,
                 wp_get(&r->tracker));
}

/* ---- Device nodes ------------------------------------------------------------------------ */

static void sync_node(wpl_remote *r, int kind)
{
    const int fd = r->node[kind].fd;
    struct input_absinfo a;
    int i;

    if (kind == NODE_IR) {
        for (i = 0; i < 8; i++)
            r->ir[i] = ioctl(fd, EVIOCGABS(ABS_HAT0X + i), &a) == 0 ? a.value : 1023;
    } else if (kind == NODE_ACCEL) {
        for (i = 0; i < 3; i++)
            r->accel[i] = ioctl(fd, EVIOCGABS(ABS_RX + i), &a) == 0 ? a.value : 0;
    } else if (kind == NODE_NUNCHUK) {
        for (i = 0; i < 2; i++)
            r->stick[i] = ioctl(fd, EVIOCGABS(ABS_HAT0X + i), &a) == 0 ? a.value : 0;
    }
    if (kind == NODE_BUTTONS || kind == NODE_NUNCHUK) {
        unsigned char keys[KEY_MAX / 8 + 1];
        int b;
        memset(keys, 0, sizeof keys);
        ioctl(fd, EVIOCGKEY(sizeof keys), keys);
        for (i = 0; i < KEY_MAX; i++)
            if ((b = button_of(kind, i)) >= 0)
                set_held(r, (wp_button)b, keys[i / 8] >> (i % 8) & 1);
    }
}

static int open_node(wpl_remote *r, int kind, const char *event)
{
    char path[sizeof "/dev/input/" + 256];
    struct epoll_event ev;
    int fd, clock = CLOCK_MONOTONIC;

    snprintf(path, sizeof path, "/dev/input/%s", event);
    fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        if (errno == EACCES)
            snprintf(r->problem, sizeof r->problem,
                     "no permission to read %s: add yourself to the group that owns it (usually \"input\")",
                     path);
        return 0;
    }
    ioctl(fd, EVIOCSCLOCKID, &clock);
    if (r->grab && (kind == NODE_BUTTONS || kind == NODE_NUNCHUK))
        ioctl(fd, EVIOCGRAB, 1);
    memset(&ev, 0, sizeof ev);
    ev.events = EPOLLIN;
    ev.data.u32 = (uint32_t)kind;
    epoll_ctl(r->epoll, EPOLL_CTL_ADD, fd, &ev);
    r->node[kind].fd = fd;
    r->node[kind].dropped = 0;
    sync_node(r, kind);
    return 1;
}

static void close_node(wpl_remote *r, int kind)
{
    if (r->node[kind].fd < 0)
        return;
    epoll_ctl(r->epoll, EPOLL_CTL_DEL, r->node[kind].fd, NULL);
    close(r->node[kind].fd);
    r->node[kind].fd = -1;
}

static void detach_nunchuk(wpl_remote *r)
{
    r->mp_settle = wpl_now() + MP_SETTLE;
    close_node(r, NODE_NUNCHUK);
    set_held(r, WP_BUTTON_C, 0);
    set_held(r, WP_BUTTON_Z, 0);
    r->stick[0] = r->stick[1] = 0;
    push(r, WP_EVENT_NUNCHUK_DETACHED, WP_BUTTON_A);
}

static void disconnect(wpl_remote *r)
{
    int b, k;
    if (!r->connected)
        return;
    for (b = 0; b < WP_BUTTON_COUNT; b++)
        set_held(r, (wp_button)b, 0);
    for (k = 0; k < NODE_COUNT; k++)
        close_node(r, k);
    close_raw(r);
    r->connected = 0;
    r->pending = 0;
    r->address[0] = 0;
    r->calibrated = 0;
    r->problem[0] = 0;
    wp_feed_at(&r->tracker, NULL, wpl_now());
    push(r, WP_EVENT_DISCONNECTED, WP_BUTTON_A);
    r->rescan_at = wpl_now() + RESCAN_SETTLE;
}

/* Look for a remote (or, when connected, for parts of it not open yet, like a new Nunchuk). */
static void scan(wpl_remote *r)
{
    char hid[PATH_MAX], address[32];
    char events[16][16];
    int kinds[16], n = 0, i, had_nunchuk = r->node[NODE_NUNCHUK].fd >= 0;
    struct dirent *d;
    DIR *dir = opendir("/sys/class/input");

    if (!dir)
        return;
    if (!r->connected)
        r->problem[0] = 0;
    /* the remote: the first HID device with a camera (balance boards and Pro Controllers have none) */
    if (!r->connected) {
        while ((d = readdir(dir))) {
            if (strncmp(d->d_name, "event", 5) || node_kind(d->d_name) != NODE_IR || !hid_of(d->d_name, hid))
                continue;
            address_of(hid, address, sizeof address);
            if (r->want[0] && strcasecmp(r->want, address))
                continue;
            snprintf(r->hid, sizeof r->hid, "%s", hid);
            snprintf(r->address, sizeof r->address, "%s", address);
            break;
        }
        if (!d) {
            closedir(dir);
            return;
        }
        rewinddir(dir);
    }
    while ((d = readdir(dir)) && n < 16) {
        int kind;
        if (strncmp(d->d_name, "event", 5) || (kind = node_kind(d->d_name)) < 0)
            continue;
        if (r->node[kind].fd >= 0 || (kind == NODE_MOTIONPLUS && !r->mp_wanted) || !hid_of(d->d_name, hid) ||
            strcmp(hid, r->hid))
            continue;
        if (snprintf(events[n], sizeof events[n], "%s", d->d_name) < (int)sizeof events[n])
            kinds[n++] = kind;
    }
    closedir(dir);

    if (!r->connected) {
        for (i = 0; i < n; i++)
            if (kinds[i] == NODE_IR && open_node(r, NODE_IR, events[i]))
                break;
        if (i == n) { /* no camera we may read */
            r->address[0] = 0;
            return;
        }
        r->connected = 1;
        wp_reset(&r->tracker);
        r->held = 0;
        r->pending = 0;
        r->stick[0] = r->stick[1] = 0;
        read_calibration(r);
        wp_set_calibration(&r->tracker, r->calibrated ? &r->cal : NULL);
        push(r, WP_EVENT_CONNECTED, WP_BUTTON_A);
        if (r->mp_wanted)
            open_raw(r);
    }
    for (i = 0; i < n; i++)
        if (r->node[kinds[i]].fd < 0)
            open_node(r, kinds[i], events[i]);
    if (!had_nunchuk && r->node[NODE_NUNCHUK].fd >= 0) {
        r->mp_settle = wpl_now() + MP_SETTLE;
        push(r, WP_EVENT_NUNCHUK_ATTACHED, WP_BUTTON_A);
    }
}

/* ---- Reports ----------------------------------------------------------------------------- */

static void flush_report(wpl_remote *r)
{
    wp_report rep;
    int i;

    memset(&rep, 0, sizeof rep);
    if (r->node[NODE_IR].fd >= 0) {
        rep.flags |= WP_HAS_IR;
        for (i = 0; i < 4; i++) {
            const int x = r->ir[2 * i], y = r->ir[2 * i + 1];
            rep.ir[i].x = (uint16_t)(x < 0 ? 1023 : x > 1023 ? 1023 : x);
            rep.ir[i].y = (uint16_t)(y < 0 ? 1023 : y > 1023 ? 1023 : y);
        }
    }
    if (r->node[NODE_ACCEL].fd >= 0 && r->calibrated) {
        rep.flags |= WP_HAS_ACCEL;
        for (i = 0; i < 3; i++) {
            const int v = r->accel[i] + 512;
            rep.accel[i] = (uint16_t)(v < 0 ? 0 : v > 1023 ? 1023 : v);
        }
    }
    wp_feed_at(&r->tracker, &rep, r->pending_time);
    r->pending = 0;
}

/* One event from the IR or accelerometer device, in time order. */
static void report_event(wpl_remote *r, int kind, const struct input_event *e)
{
    const double t = event_time(e);
    struct node *nd = &r->node[kind];

    if (r->pending && t - r->pending_time > GROUP_GAP)
        flush_report(r);
    if (e->type == EV_SYN && e->code == SYN_DROPPED) {
        nd->dropped = 1;
        return;
    }
    if (nd->dropped) {
        if (e->type == EV_SYN && e->code == SYN_REPORT) {
            nd->dropped = 0;
            sync_node(r, kind);
        } else {
            return;
        }
    }
    if (e->type == EV_ABS) {
        if (kind == NODE_IR && e->code >= ABS_HAT0X && e->code <= ABS_HAT3Y)
            r->ir[e->code - ABS_HAT0X] = e->value;
        else if (kind == NODE_ACCEL && e->code >= ABS_RX && e->code <= ABS_RZ)
            r->accel[e->code - ABS_RX] = e->value;
    } else if (e->type == EV_SYN && e->code == SYN_REPORT) {
        if (!r->pending) {
            r->pending = 1;
            r->pending_time = t;
        }
        /* the driver sends a report's accelerometer part first, its camera part last */
        if (kind == NODE_IR)
            flush_report(r);
    }
}

static void input_event(wpl_remote *r, int kind, const struct input_event *e)
{
    struct node *nd = &r->node[kind];
    int b;

    if (e->type == EV_SYN && e->code == SYN_DROPPED) {
        nd->dropped = 1;
        return;
    }
    if (nd->dropped) {
        if (e->type == EV_SYN && e->code == SYN_REPORT) {
            nd->dropped = 0;
            sync_node(r, kind);
        }
        return;
    }
    if (e->type == EV_KEY && e->value != 2 && (b = button_of(kind, e->code)) >= 0)
        set_held(r, (wp_button)b, e->value);
    else if (e->type == EV_ABS && kind == NODE_NUNCHUK && (e->code == ABS_HAT0X || e->code == ABS_HAT0Y))
        r->stick[e->code - ABS_HAT0X] = e->value;
}

/* Read up to CHUNK events; -1 when the device is gone. */
static int read_events(int fd, struct input_event *ev)
{
    ssize_t n;
    do
        n = read(fd, ev, CHUNK * sizeof *ev);
    while (n < 0 && errno == EINTR);
    if (n < 0)
        return errno == EAGAIN ? 0 : -1;
    return (int)(n / (ssize_t)sizeof *ev);
}

static void read_reports(wpl_remote *r)
{
    struct input_event *acc = r->buf[0], *ir = r->buf[1];
    int more = 1;

    while (more && r->connected) {
        int na = 0, ni = 0, a = 0, i = 0;
        if (r->node[NODE_ACCEL].fd >= 0 && (na = read_events(r->node[NODE_ACCEL].fd, acc)) < 0) {
            disconnect(r);
            return;
        }
        if (r->node[NODE_IR].fd >= 0 && (ni = read_events(r->node[NODE_IR].fd, ir)) < 0) {
            disconnect(r);
            return;
        }
        while (a < na || i < ni) {
            if (i == ni || (a < na && event_time(&acc[a]) <= event_time(&ir[i])))
                report_event(r, NODE_ACCEL, &acc[a++]);
            else
                report_event(r, NODE_IR, &ir[i++]);
        }
        more = na == CHUNK || ni == CHUNK;
    }
}

static void read_inputs(wpl_remote *r, int kind)
{
    struct input_event *ev = r->buf[0];
    int n, i;

    while (r->connected && r->node[kind].fd >= 0) {
        n = read_events(r->node[kind].fd, ev);
        if (n < 0) {
            if (kind == NODE_NUNCHUK)
                detach_nunchuk(r);
            else if (kind == NODE_MOTIONPLUS) {
                close_node(r, kind);
                mp_off(r);
            } else
                disconnect(r);
            return;
        }
        if (kind == NODE_MOTIONPLUS) {
            /* only a sign of life: the driver decodes MotionPlus data only while it is active */
            for (i = 0; i < n; i++)
                if (ev[i].type == EV_ABS)
                    r->mp_live = event_time(&ev[i]) + MP_LIVE;
            if (n < CHUNK)
                return;
            continue;
        }
        for (i = 0; i < n; i++)
            input_event(r, kind, &ev[i]);
        if (n < CHUNK)
            return;
    }
}

static void read_hotplug(wpl_remote *r)
{
    char buf[4096] __attribute__((aligned(__alignof__(struct inotify_event))));
    ssize_t n;
    while ((n = read(r->inotify, buf, sizeof buf)) > 0) {
        char *p = buf;
        while (p < buf + n) {
            const struct inotify_event *ie = (const struct inotify_event *)p;
            if (ie->len && !strncmp(ie->name, "event", 5)) {
                const double at = wpl_now() + RESCAN_SETTLE;
                if (r->rescan_at <= 0 || at < r->rescan_at)
                    r->rescan_at = at;
            }
            p += sizeof *ie + ie->len;
        }
    }
}

/* ---- API --------------------------------------------------------------------------------- */

wpl_remote *wpl_open(const wp_settings *settings, const wpl_options *options)
{
    wpl_remote *r = calloc(1, sizeof *r);
    struct epoll_event ev;
    int k;

    if (!r)
        return NULL;
    for (k = 0; k < NODE_COUNT; k++)
        r->node[k].fd = -1;
    r->raw = -1;
    if (options) {
        r->grab = options->grab;
        if (options->address)
            snprintf(r->want, sizeof r->want, "%s", options->address);
        if (options->motionplus) {
            r->mp_wanted = 1;
            wp_mp_init(&r->mp, options->motionplus);
        }
    }
    wp_init(&r->tracker, settings, NULL);
    r->epoll = epoll_create1(EPOLL_CLOEXEC);
    r->inotify = inotify_init1(IN_NONBLOCK | IN_CLOEXEC);
    if (r->epoll < 0 || r->inotify < 0) {
        if (r->epoll >= 0)
            close(r->epoll);
        if (r->inotify >= 0)
            close(r->inotify);
        free(r);
        return NULL;
    }
    inotify_add_watch(r->inotify, "/dev/input", IN_CREATE | IN_ATTRIB);
    memset(&ev, 0, sizeof ev);
    ev.events = EPOLLIN;
    ev.data.u32 = TAG_INOTIFY;
    epoll_ctl(r->epoll, EPOLL_CTL_ADD, r->inotify, &ev);
    scan(r);
    if (!r->connected)
        r->rescan_at = wpl_now() + RESCAN_IDLE;
    return r;
}

void wpl_close(wpl_remote *r)
{
    int k;
    if (!r)
        return;
    for (k = 0; k < NODE_COUNT; k++)
        close_node(r, k);
    if (r->raw >= 0)
        close(r->raw);
    close(r->inotify);
    close(r->epoll);
    free(r);
}

int wpl_fd(const wpl_remote *r)
{
    return r->epoll;
}

int wpl_timeout(const wpl_remote *r)
{
    const double now = wpl_now();
    double due = wp_repeat_due(&r->tracker), ms;

    if (r->qlen)
        return 0;
    if (r->pending && (due < 0 || r->pending_time + GROUP_WAIT < due))
        due = r->pending_time + GROUP_WAIT;
    if (r->rescan_at > 0 && (due < 0 || r->rescan_at < due))
        due = r->rescan_at;
    if (due < 0)
        return -1;
    ms = ceil((due - now) * 1000.0);
    return ms < 0 ? 0 : ms > 60000 ? 60000 : (int)ms;
}

void wpl_wait(wpl_remote *r, int max_ms)
{
    struct pollfd p = {r->epoll, POLLIN, 0};
    int t = wpl_timeout(r);
    if (max_ms >= 0 && (t < 0 || max_ms < t))
        t = max_ms;
    poll(&p, 1, t);
}

int wpl_poll(wpl_remote *r, wp_event *events, int max)
{
    struct epoll_event ready[NODE_COUNT + 2];
    int n, i, out = 0;
    double now;

    n = epoll_wait(r->epoll, ready, NODE_COUNT + 2, 0);
    for (i = 0; i < n; i++)
        if (ready[i].data.u32 == TAG_INOTIFY)
            read_hotplug(r);
    if (r->connected) {
        read_reports(r);
        read_inputs(r, NODE_BUTTONS);
        read_inputs(r, NODE_NUNCHUK);
        read_inputs(r, NODE_MOTIONPLUS);
        read_raw(r);
    }
    now = wpl_now();
    if (r->pending && now - r->pending_time > GROUP_WAIT)
        flush_report(r);
    if (r->connected)
        mp_frame(r, now);
    if (r->rescan_at > 0 && now >= r->rescan_at) {
        r->rescan_at = 0;
        scan(r);
        if (!r->connected)
            r->rescan_at = now + RESCAN_IDLE;
    }
    while (out < max && r->qlen) {
        events[out++] = r->queue[r->qhead];
        r->qhead = (r->qhead + 1) % QUEUE;
        r->qlen--;
    }
    return out;
}

const wp_output *wpl_pointer(wpl_remote *r)
{
    wp_catch_up(&r->tracker, wpl_now());
    return wp_get(&r->tracker);
}

wp_tracker *wpl_tracker(wpl_remote *r)
{
    return &r->tracker;
}

int wpl_connected(const wpl_remote *r)
{
    return r->connected;
}

const char *wpl_address(const wpl_remote *r)
{
    return r->address;
}

unsigned wpl_held(const wpl_remote *r)
{
    return r->held;
}

int wpl_nunchuk(const wpl_remote *r, int *x, int *y)
{
    if (r->node[NODE_NUNCHUK].fd < 0)
        return 0;
    *x = r->stick[0];
    *y = r->stick[1];
    return 1;
}

wp_mp *wpl_motionplus(wpl_remote *r)
{
    return r->mp_state == MP_READY ? &r->mp : NULL;
}

int wpl_calibrated(const wpl_remote *r)
{
    return r->calibrated;
}

void wpl_set_grab(wpl_remote *r, int grab)
{
    static const int kinds[2] = {NODE_BUTTONS, NODE_NUNCHUK};
    int i;
    r->grab = grab;
    for (i = 0; i < 2; i++) {
        if (r->node[kinds[i]].fd < 0)
            continue;
        ioctl(r->node[kinds[i]].fd, EVIOCGRAB, grab ? 1 : 0);
        sync_node(r, kinds[i]); /* presses and releases missed while another program had it */
    }
}

const char *wpl_problem(const wpl_remote *r)
{
    return r->problem;
}
