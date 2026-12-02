/* The Wii Remote protocol layer (src/wiimote.c): output reports byte for byte, input reports
 * decoded from reports built here by hand following the documented layouts.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#include "../src/wiimote.h"

#include <stdio.h>
#include <string.h>

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #cond);        \
            failures++;                                                      \
        }                                                                    \
    } while (0)

static void test_output(void)
{
    static const uint8_t data[2] = {0x63, 0x03};
    uint8_t out[WM_REPORT_SIZE];
    size_t n;

    n = wm_leds(out, 1);
    CHECK(n == 2 && out[0] == 0x11 && out[1] == 0x10);
    n = wm_mode(out, 0x37);
    CHECK(n == 3 && out[0] == 0x12 && out[1] == 0x04 && out[2] == 0x37);
    n = wm_read(out, WM_EEPROM, 0x0016, 10);
    CHECK(n == 7 && !memcmp(out, "\x17\x00\x00\x00\x16\x00\x0a", 7));
    n = wm_write(out, WM_REGISTERS, 0xB0001A, data, 2);
    CHECK(n == 22 && !memcmp(out, "\x16\x04\xb0\x00\x1a\x02\x63\x03\x00", 9));
    CHECK(wm_camera_block1(3)[6] == 0xaa && wm_camera_block2(3)[0] == 0x63);
    CHECK(wm_camera_enable(out, 1) == 2 && out[0] == 0x1A && out[1] == 0x04);
}

/* a 0x37 report: buttons A and Left, acceleration (515, 482, 610), objects (100, 200), (1000, 700),
 * none, none, and a Nunchuk with its stick right and up and C held */
static void build_37(uint8_t *r)
{
    const int ax = 515, ay = 482, az = 610;
    memset(r, 0, WM_REPORT_SIZE);
    r[0] = 0x37;
    r[1] = 0x01 | (ax & 3) << 5;                       /* Left; x's low bits */
    r[2] = 0x08 | (ay & 2) << 4 | (az & 2) << 5;       /* A; y's and z's bit 1 */
    r[3] = (uint8_t)(ax >> 2);
    r[4] = (uint8_t)(ay >> 2);
    r[5] = (uint8_t)(az >> 2);
    /* objects 0 and 1: x1, y1, [y1 hi, x1 hi, y2 hi, x2 hi], x2, y2 */
    r[6] = 100 & 0xFF;
    r[7] = 200 & 0xFF;
    r[8] = (uint8_t)((200 >> 8) << 6 | (100 >> 8) << 4 | (700 >> 8) << 2 | (1000 >> 8));
    r[9] = 1000 & 0xFF;
    r[10] = 700 & 0xFF;
    memset(r + 11, 0xFF, 5);                           /* objects 2 and 3: empty */
    r[16] = 128 + 90;                                  /* Nunchuk stick x */
    r[17] = 128 + 60;                                  /* stick y (up) */
    r[18] = r[19] = r[20] = 0x80;
    r[21] = 0x01;                                      /* Z released (1), C held (0) */
}

static void test_input(void)
{
    uint8_t r[WM_REPORT_SIZE];
    wm_input in;
    int x, y, c, z;

    build_37(r);
    CHECK(wm_parse(r, 22, &in));
    CHECK(in.has_buttons && in.buttons == (1u << WP_BUTTON_A | 1u << WP_BUTTON_LEFT));
    CHECK(in.has_accel && in.accel[0] == 515 && in.accel[1] == 482 && in.accel[2] == 610);
    CHECK(in.has_ir && in.ir[0][0] == 100 && in.ir[0][1] == 200 && in.ir[1][0] == 1000 && in.ir[1][1] == 700);
    CHECK(in.ir[2][0] == 1023 && in.ir[2][1] == 1023 && in.ir[3][0] == 1023 && in.ir[3][1] == 1023);
    CHECK(in.ext == r + 16 && in.ext_len == 6);
    wm_nunchuk(in.ext, &x, &y, &c, &z);
    CHECK(x == 90 && y == 60 && c && !z);
    CHECK(!wm_parse(r, 21, &in)); /* too short */

    /* status: Home and B, extension plugged in, battery 0xC0 */
    memset(r, 0, sizeof r);
    r[0] = 0x20;
    r[2] = 0x80 | 0x04;
    r[3] = 0x02;
    r[6] = 0xC0;
    CHECK(wm_parse(r, 7, &in) && in.extension && in.battery == 0xC0);
    CHECK(in.buttons == (1u << WP_BUTTON_HOME | 1u << WP_BUTTON_B));

    /* memory read: 10 bytes from 0x0016 */
    memset(r, 0, sizeof r);
    r[0] = 0x21;
    r[3] = 0x90;
    r[4] = 0x00;
    r[5] = 0x16;
    memcpy(r + 6, "\x78\x78\x78\x3e\x91\x91\x90\x03\x40\xf0", 10);
    CHECK(wm_parse(r, 22, &in) && !in.read_error && in.read_len == 10 && in.read_addr == 0x0016);
    CHECK(in.read_data == r + 6);

    /* acknowledgement of a write, with error 4 */
    memset(r, 0, sizeof r);
    r[0] = 0x22;
    r[3] = 0x16;
    r[4] = 0x04;
    CHECK(wm_parse(r, 5, &in) && in.ack_report == 0x16 && in.ack_error == 4);

    /* extended camera objects (report 0x33) */
    memset(r, 0, sizeof r);
    r[0] = 0x33;
    r[6] = 0x34;
    r[7] = 0x12;
    r[8] = (uint8_t)(1 << 6 | 3 << 4 | 5); /* y hi 1, x hi 3, size 5 */
    memset(r + 9, 0xFF, 9);
    CHECK(wm_parse(r, 18, &in) && in.ir[0][0] == (3 << 8 | 0x34) && in.ir[0][1] == (1 << 8 | 0x12));
    CHECK(in.ir[1][0] == 1023 && in.ir[3][1] == 1023);

    /* a Nunchuk passed through a MotionPlus: C pressed (bit 3 clear), Z released (bit 2 set) */
    memcpy(r, "\x90\x70\x80\x80\x81\xf4", 6);
    wm_nunchuk_passthrough(r, &x, &y, &c, &z);
    CHECK(x == 16 && y == -16 && c == 1 && z == 0);
}

int main(void)
{
    test_output();
    test_input();
    printf("wiimote: %s\n", failures ? "FAILED" : "ok");
    return failures != 0;
}
