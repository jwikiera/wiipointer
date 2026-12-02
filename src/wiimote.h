/* The Wii Remote's HID protocol, without I/O: output reports to send, input reports decoded.
 * Used by hid.c; tests/wiimote.c checks it.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#ifndef WIIPOINTER_WIIMOTE_H
#define WIIPOINTER_WIIMOTE_H

#include <stddef.h>
#include <stdint.h>

#include "wiipointer/remote.h"

#define WM_REPORT_SIZE 22       /* the longest report, either way, with its id */
#define WM_REGISTERS 0x04       /* address space of memory reads and writes: control registers */
#define WM_EEPROM 0x00

/* Output reports. Each fills out[] and returns its length. */
size_t wm_leds(uint8_t *out, unsigned leds);                 /* bit 0 = LED 1 */
size_t wm_mode(uint8_t *out, uint8_t mode);                  /* continuous reporting */
size_t wm_status_request(uint8_t *out);
size_t wm_camera_enable(uint8_t *out, int second);           /* 0x13, then 0x1A */
size_t wm_write(uint8_t *out, uint8_t space, uint32_t addr, const uint8_t *data, size_t len);
size_t wm_read(uint8_t *out, uint8_t space, uint32_t addr, uint16_t len);

/* The camera's sensitivity settings for the Wii's levels 1..5 (9 + 2 bytes). */
const uint8_t *wm_camera_block1(int level);
const uint8_t *wm_camera_block2(int level);

typedef struct {
    uint8_t id;
    int has_buttons;
    unsigned buttons;           /* bit (1u << wp_button), remote's own buttons only */
    int has_accel;
    uint16_t accel[3];          /* raw 10-bit (y and z have 9 significant bits) */
    int has_ir;
    uint16_t ir[4][2];          /* x, y; 1023 when empty */
    const uint8_t *ext;         /* extension bytes inside the report, or NULL */
    size_t ext_len;
    /* 0x20 status */
    int extension;              /* an extension is plugged in */
    int battery;                /* 0..255 */
    /* 0x21 memory read */
    int read_error;
    uint16_t read_addr;         /* low 16 bits of the address */
    const uint8_t *read_data;
    size_t read_len;
    /* 0x22 acknowledgement */
    uint8_t ack_report;
    uint8_t ack_error;
} wm_input;

/* Decode an input report (with its id first). Returns 0 if it is too short or unknown. */
int wm_parse(const uint8_t *in, size_t len, wm_input *out);

/* The Nunchuk's 6 bytes (after the unencrypted initialisation): stick -128..127 (y up), C, Z. */
void wm_nunchuk(const uint8_t *ext, int *x, int *y, int *c, int *z);
/* The same, passed through an active MotionPlus (mode 0x05): bit 1 of byte 5 clear. */
void wm_nunchuk_passthrough(const uint8_t *ext, int *x, int *y, int *c, int *z);

#endif
