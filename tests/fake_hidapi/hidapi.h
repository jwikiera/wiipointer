/* The part of hidapi's interface src/hid.c uses, for tests/hid.c's simulated remote.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#ifndef FAKE_HIDAPI_H
#define FAKE_HIDAPI_H

#include <stddef.h>
#include <wchar.h>

typedef struct hid_device_ hid_device;

struct hid_device_info {
    char *path;
    unsigned short vendor_id, product_id;
    wchar_t *serial_number;
    wchar_t *manufacturer_string, *product_string;
    unsigned short usage_page, usage;
    struct hid_device_info *next;
};

int hid_init(void);
int hid_exit(void);
struct hid_device_info *hid_enumerate(unsigned short vendor_id, unsigned short product_id);
void hid_free_enumeration(struct hid_device_info *devs);
hid_device *hid_open_path(const char *path);
int hid_set_nonblocking(hid_device *dev, int nonblock);
int hid_write(hid_device *dev, const unsigned char *data, size_t length);
int hid_read_timeout(hid_device *dev, unsigned char *data, size_t length, int milliseconds);
void hid_close(hid_device *dev);

#endif
