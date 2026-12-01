/* The Linux backend's event handling, without devices: hid-wiimote's IR and accelerometer events
 * must come back together as the remote's reports, buttons as presses and releases.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#include "../src/linux.c"

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #cond);        \
            failures++;                                                      \
        }                                                                    \
    } while (0)

static struct input_event ev(double t, int type, int code, int value)
{
    struct input_event e;
    memset(&e, 0, sizeof e);
#ifdef input_event_sec
    e.input_event_sec = (long)t;
    e.input_event_usec = (long)((t - (double)(long)t) * 1e6 + 0.5);
#else
    e.time.tv_sec = (long)t;
    e.time.tv_usec = (long)((t - (double)(long)t) * 1e6 + 0.5);
#endif
    e.type = (unsigned short)type;
    e.code = (unsigned short)code;
    e.value = value;
    return e;
}

static wpl_remote *fake(void)
{
    static const wp_calibration cal = {{512, 512, 512}, {100, 100, 100}};
    static wpl_remote r;
    wp_settings s;
    int k, i;
    memset(&r, 0, sizeof r);
    for (k = 0; k < NODE_COUNT; k++)
        r.node[k].fd = -1;
    r.node[NODE_IR].fd = r.node[NODE_ACCEL].fd = 1000; /* "open"; never read here */
    r.connected = r.calibrated = 1;
    r.cal = cal;
    for (i = 0; i < 8; i++)
        r.ir[i] = 1023;
    wp_settings_wii_play(&s, WP_BAR_ABOVE);
    wp_init(&r.tracker, &s, &cal);
    return &r;
}

static void send(wpl_remote *r, int kind, struct input_event e)
{
    report_event(r, kind, &e);
}

static void test_merging(void)
{
    wpl_remote *r = fake();

    /* one remote report: accelerometer part, then camera part a few microseconds later */
    send(r, NODE_ACCEL, ev(10.000000, EV_ABS, ABS_RZ, 100));
    send(r, NODE_ACCEL, ev(10.000000, EV_SYN, SYN_REPORT, 0));
    CHECK(r->pending && !r->tracker.have_last);
    send(r, NODE_IR, ev(10.000004, EV_ABS, ABS_HAT0X, 460));
    send(r, NODE_IR, ev(10.000004, EV_ABS, ABS_HAT0Y, 384));
    send(r, NODE_IR, ev(10.000004, EV_SYN, SYN_REPORT, 0));
    CHECK(!r->pending && r->tracker.have_last);
    CHECK(r->tracker.next_step == 10.005);
    CHECK(r->tracker.last.accel[2] == 612 && r->tracker.last.ir[0].x == 460 && r->tracker.last.ir[1].y == 1023);
    CHECK(r->tracker.last.flags == (WP_HAS_ACCEL | WP_HAS_IR));

    /* camera unchanged (no IR events): the accelerometer part alone is a report */
    send(r, NODE_ACCEL, ev(10.010000, EV_ABS, ABS_RX, 7));
    send(r, NODE_ACCEL, ev(10.010000, EV_SYN, SYN_REPORT, 0));
    CHECK(r->pending);
    send(r, NODE_ACCEL, ev(10.020000, EV_ABS, ABS_RX, 8));  /* the next report flushes it */
    CHECK(r->tracker.last.accel[0] == 519 && r->tracker.next_step == 10.015);
    send(r, NODE_ACCEL, ev(10.020000, EV_SYN, SYN_REPORT, 0));
    send(r, NODE_IR, ev(10.020003, EV_ABS, ABS_HAT0X, 470));
    send(r, NODE_IR, ev(10.020003, EV_SYN, SYN_REPORT, 0));
    CHECK(r->tracker.last.accel[0] == 520 && r->tracker.last.ir[0].x == 470);

    /* accelerometer unchanged: the camera part alone */
    send(r, NODE_IR, ev(10.030002, EV_ABS, ABS_HAT0X, 480));
    send(r, NODE_IR, ev(10.030002, EV_SYN, SYN_REPORT, 0));
    CHECK(!r->pending && r->tracker.last.ir[0].x == 480 && r->tracker.next_step == 10.035002);

    /* without calibration the accelerometer is left out */
    r->calibrated = 0;
    send(r, NODE_IR, ev(10.040000, EV_SYN, SYN_REPORT, 0));
    CHECK(r->tracker.last.flags == WP_HAS_IR);
}

static void test_buttons(void)
{
    wpl_remote *r = fake();
    struct input_event e;
    wp_event out[8];
    int n;

    r->node[NODE_BUTTONS].fd = 1000;
    e = ev(1, EV_KEY, BTN_A, 1);
    input_event(r, NODE_BUTTONS, &e);
    e = ev(1, EV_KEY, KEY_PREVIOUS, 1);
    input_event(r, NODE_BUTTONS, &e);
    e = ev(1, EV_KEY, BTN_A, 2); /* autorepeat */
    input_event(r, NODE_BUTTONS, &e);
    e = ev(1, EV_KEY, BTN_A, 0);
    input_event(r, NODE_BUTTONS, &e);
    e = ev(1, EV_KEY, BTN_C, 1); /* from the remote's node: not the Nunchuk's C */
    input_event(r, NODE_BUTTONS, &e);
    CHECK(r->qlen == 3);
    CHECK(wpl_held(r) == 1u << WP_BUTTON_MINUS);
    n = 0;
    while (r->qlen && n < 8) {
        out[n++] = r->queue[r->qhead];
        r->qhead = (r->qhead + 1) % QUEUE;
        r->qlen--;
    }
    CHECK(n == 3);
    CHECK(out[0].type == WP_EVENT_PRESSED && out[0].button == WP_BUTTON_A);
    CHECK(out[1].type == WP_EVENT_PRESSED && out[1].button == WP_BUTTON_MINUS);
    CHECK(out[2].type == WP_EVENT_RELEASED && out[2].button == WP_BUTTON_A);
    CHECK(wp_button_from_name("minus") == WP_BUTTON_MINUS && wp_button_from_name("2") == WP_BUTTON_TWO);
    CHECK(!strcmp(wp_button_name(WP_BUTTON_HOME), "HOME"));
}

int main(void)
{
    test_merging();
    test_buttons();
    printf("linux: %s\n", failures ? "FAILED" : "ok");
    return failures != 0;
}
