/* See wiimote.h. Report layouts as documented by the WiiBrew wiki (wiibrew.org/wiki/Wiimote).
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#include "wiimote.h"

#include <string.h>

size_t wm_leds(uint8_t *out, unsigned leds)
{
    out[0] = 0x11;
    out[1] = (uint8_t)((leds & 0x0F) << 4);
    return 2;
}

size_t wm_mode(uint8_t *out, uint8_t mode)
{
    out[0] = 0x12;
    out[1] = 0x04; /* continuous: report even when nothing changed */
    out[2] = mode;
    return 3;
}

size_t wm_status_request(uint8_t *out)
{
    out[0] = 0x15;
    out[1] = 0x00;
    return 2;
}

size_t wm_camera_enable(uint8_t *out, int second)
{
    out[0] = second ? 0x1A : 0x13;
    out[1] = 0x04;
    return 2;
}

size_t wm_write(uint8_t *out, uint8_t space, uint32_t addr, const uint8_t *data, size_t len)
{
    memset(out, 0, WM_REPORT_SIZE);
    if (len > 16)
        len = 16;
    out[0] = 0x16;
    out[1] = space;
    out[2] = (uint8_t)(addr >> 16);
    out[3] = (uint8_t)(addr >> 8);
    out[4] = (uint8_t)addr;
    out[5] = (uint8_t)len;
    memcpy(out + 6, data, len);
    return WM_REPORT_SIZE;
}

size_t wm_read(uint8_t *out, uint8_t space, uint32_t addr, uint16_t len)
{
    out[0] = 0x17;
    out[1] = space;
    out[2] = (uint8_t)(addr >> 16);
    out[3] = (uint8_t)(addr >> 8);
    out[4] = (uint8_t)addr;
    out[5] = (uint8_t)(len >> 8);
    out[6] = (uint8_t)len;
    return 7;
}

static const uint8_t block1[5][9] = {
    {0x02, 0x00, 0x00, 0x71, 0x01, 0x00, 0x64, 0x00, 0xfe},
    {0x02, 0x00, 0x00, 0x71, 0x01, 0x00, 0x96, 0x00, 0xb4},
    {0x02, 0x00, 0x00, 0x71, 0x01, 0x00, 0xaa, 0x00, 0x64},
    {0x02, 0x00, 0x00, 0x71, 0x01, 0x00, 0xc8, 0x00, 0x36},
    {0x07, 0x00, 0x00, 0x71, 0x01, 0x00, 0x72, 0x00, 0x20}};
static const uint8_t block2[5][2] = {{0xfd, 0x05}, {0xb3, 0x04}, {0x63, 0x03}, {0x35, 0x03}, {0x1f, 0x03}};

const uint8_t *wm_camera_block1(int level)
{
    return block1[level < 1 ? 0 : level > 5 ? 4 : level - 1];
}

const uint8_t *wm_camera_block2(int level)
{
    return block2[level < 1 ? 0 : level > 5 ? 4 : level - 1];
}

static unsigned buttons_of(const uint8_t *b)
{
    static const struct { int byte, bit; wp_button button; } map[] = {
        {0, 0x01, WP_BUTTON_LEFT}, {0, 0x02, WP_BUTTON_RIGHT}, {0, 0x04, WP_BUTTON_DOWN},
        {0, 0x08, WP_BUTTON_UP},   {0, 0x10, WP_BUTTON_PLUS},  {1, 0x01, WP_BUTTON_TWO},
        {1, 0x02, WP_BUTTON_ONE},  {1, 0x04, WP_BUTTON_B},     {1, 0x08, WP_BUTTON_A},
        {1, 0x10, WP_BUTTON_MINUS}, {1, 0x80, WP_BUTTON_HOME}};
    unsigned held = 0, i;
    for (i = 0; i < sizeof map / sizeof map[0]; i++)
        if (b[map[i].byte] & map[i].bit)
            held |= 1u << map[i].button;
    return held;
}

/* bytes after the id: buttons in b[0..1], acceleration's high bits in b[2..4] */
static void accel_of(const uint8_t *b, uint16_t *a)
{
    a[0] = (uint16_t)(b[2] << 2 | (b[0] >> 5 & 3));
    a[1] = (uint16_t)(b[3] << 2 | (b[1] >> 4 & 2));
    a[2] = (uint16_t)(b[4] << 2 | (b[1] >> 5 & 2));
}

/* 12 bytes, 3 per object: x low, y low, then y and x high bits and the size */
static void ir_extended(const uint8_t *p, uint16_t (*ir)[2])
{
    int i;
    for (i = 0; i < 4; i++, p += 3) {
        ir[i][0] = (uint16_t)(p[0] | (p[2] >> 4 & 3) << 8);
        ir[i][1] = (uint16_t)(p[1] | (p[2] >> 6 & 3) << 8);
    }
}

/* 10 bytes, 5 per pair of objects: x1, y1, the high bits of both, x2, y2 */
static void ir_basic(const uint8_t *p, uint16_t (*ir)[2])
{
    int i;
    for (i = 0; i < 4; i += 2, p += 5) {
        ir[i][0] = (uint16_t)(p[0] | (p[2] >> 4 & 3) << 8);
        ir[i][1] = (uint16_t)(p[1] | (p[2] >> 6 & 3) << 8);
        ir[i + 1][0] = (uint16_t)(p[3] | (p[2] & 3) << 8);
        ir[i + 1][1] = (uint16_t)(p[4] | (p[2] >> 2 & 3) << 8);
    }
}

int wm_parse(const uint8_t *in, size_t len, wm_input *out)
{
    const uint8_t *b = in + 1;
    static const struct {
        uint8_t id;
        size_t len;           /* with the id */
        int accel, ir;        /* offsets after the id, -1 none */
        int ir_extended;
        int ext;
        size_t ext_len;
    } data[] = {
        {0x30, 3, -1, -1, 0, -1, 0},  {0x31, 6, 2, -1, 0, -1, 0},  {0x32, 11, -1, -1, 0, 2, 8},
        {0x33, 18, 2, 5, 1, -1, 0},   {0x34, 22, -1, -1, 0, 2, 19}, {0x35, 22, 2, -1, 0, 5, 16},
        {0x36, 22, -1, 2, 0, 12, 9},  {0x37, 22, 2, 5, 0, 15, 6},   {0x3d, 22, -1, -1, 0, 0, 21}};
    size_t i;

    memset(out, 0, sizeof *out);
    if (len < 1)
        return 0;
    out->id = in[0];
    if (in[0] == 0x20 || in[0] == 0x21 || in[0] == 0x22 || (in[0] >= 0x30 && in[0] <= 0x37)) {
        if (len < 3)
            return 0;
        out->has_buttons = 1;
        out->buttons = buttons_of(b);
    }
    switch (in[0]) {
    case 0x20:
        if (len < 7)
            return 0;
        out->extension = !!(b[2] & 0x02);
        out->battery = b[5];
        return 1;
    case 0x21:
        if (len < 22)
            return 0;
        out->read_error = b[2] & 0x0F;
        out->read_len = (size_t)(b[2] >> 4) + 1;
        out->read_addr = (uint16_t)(b[3] << 8 | b[4]);
        out->read_data = b + 5;
        return 1;
    case 0x22:
        if (len < 5)
            return 0;
        out->ack_report = b[2];
        out->ack_error = b[3];
        return 1;
    }
    for (i = 0; i < sizeof data / sizeof data[0]; i++) {
        if (data[i].id != in[0])
            continue;
        if (len < data[i].len)
            return 0;
        if (data[i].accel >= 0) {
            out->has_accel = 1;
            accel_of(b, out->accel);
        }
        if (data[i].ir >= 0) {
            out->has_ir = 1;
            if (data[i].ir_extended)
                ir_extended(b + data[i].ir, out->ir);
            else
                ir_basic(b + data[i].ir, out->ir);
        }
        if (data[i].ext >= 0) {
            out->ext = b + data[i].ext;
            out->ext_len = data[i].ext_len;
        }
        return 1;
    }
    return 0;
}

void wm_nunchuk(const uint8_t *e, int *x, int *y, int *c, int *z)
{
    *x = e[0] - 128;
    *y = e[1] - 128;
    *z = !(e[5] & 0x01);
    *c = !(e[5] & 0x02);
}

void wm_nunchuk_passthrough(const uint8_t *e, int *x, int *y, int *c, int *z)
{
    /* byte 5: accelerometer low bits 7..4, C 3, Z 2 (both 0 when pressed), MotionPlus data 1 */
    *x = e[0] - 128;
    *y = e[1] - 128;
    *z = !(e[5] & 0x04);
    *c = !(e[5] & 0x08);
}
