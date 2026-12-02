/* The hidapi backend against a simulated Wii Remote with a MotionPlus attachment: finding and
 * activating it, its calibration, the start-up calibration's command, a Nunchuk plugged into it
 * and pulled out again, the attachment pulled out. The remote answers the way Dolphin's answered
 * Wii Sports Resort (research capture), memory errors as error 7.
 *
 * SPDX-License-Identifier: MPL-2.0
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy
 * of the MPL was not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/. */
#include "../src/hid.c"

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #cond);        \
            failures++;                                                      \
        }                                                                    \
    } while (0)

/* ---- The simulated remote ---------------------------------------------------------------- */

static struct {
    int mp_present, mp_active;
    int nunchuk;                /* plugged into the MotionPlus */
    uint8_t mode, mp_mode;
    int commands;               /* writes to 0xA400F2 */
    int data_due;               /* data reports to send before reads run dry */
    int flip;
    int yaw;
    uint8_t q[64][WM_REPORT_SIZE];
    int qhead, qn;
} sim;

static const uint8_t accel_cal[10] = {0x78, 0x78, 0x78, 0x3e, 0x91, 0x91, 0x90, 0x03, 0x40, 0xf0};
static const uint8_t mp_cal[32] = {
    0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x3c, 0x00, 0xc4, 0x00, 0x3c, 0x00, 0xc8, 0x0b, 0x3f, 0x4f,
    0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x3c, 0x00, 0xc4, 0x00, 0x3c, 0x00, 0x2d, 0xe9, 0xc9, 0xc1};

static uint8_t *sim_push(void)
{
    uint8_t *b = sim.q[(sim.qhead + sim.qn++) % 64];
    memset(b, 0, WM_REPORT_SIZE);
    return b;
}

static void sim_status(void)
{
    uint8_t *b = sim_push();
    b[0] = 0x20;
    b[3] = sim.mp_active || sim.nunchuk ? 0x02 : 0x00;
    b[6] = 0xc0;
}

static void sim_ack(uint8_t err)
{
    uint8_t *b = sim_push();
    b[0] = 0x22;
    b[3] = 0x16;
    b[4] = err;
}

static void sim_answer(uint32_t addr, const uint8_t *data, int len)
{
    do {
        const int n = len > 16 ? 16 : len;
        uint8_t *b = sim_push();
        b[0] = 0x21;
        b[3] = data ? (uint8_t)((n - 1) << 4) : 0xF7;
        b[4] = (uint8_t)(addr >> 8);
        b[5] = (uint8_t)addr;
        if (data) {
            memcpy(b + 6, data, (size_t)n);
            data += n;
        }
        addr += 16;
        len -= n;
    } while (data && len > 0);
}

static void sim_write(uint32_t addr, uint8_t v)
{
    if (addr == 0xA600F0 || addr == 0xA600FE) {
        if (!sim.mp_present || sim.mp_active) {
            sim_ack(7);
            return;
        }
        sim_ack(0);
        if (addr == 0xA600FE) {
            sim.mp_active = 1;
            sim.mp_mode = v;
            sim_status();
        }
    } else if (addr == 0xA400F0 && sim.mp_active && v == 0x55) {
        sim.mp_active = 0;
        sim_ack(0);
        sim_status();
    } else if (addr == 0xA400F2) {
        sim.commands += sim.mp_active;
        sim_ack(sim.mp_active ? 0 : 7);
    } else if ((addr >> 16) == 0xA4) {
        sim_ack(sim.mp_active || sim.nunchuk ? 0 : 7);
    } else {
        sim_ack(0);
    }
}

static void sim_read(uint8_t space, uint32_t addr, int len)
{
    static const uint8_t present[2] = {0x00, 0x05}, nunchuk_id[6] = {0, 0, 0xA4, 0x20, 0, 0};
    uint8_t active[2];
    active[0] = sim.mp_mode;
    active[1] = 0x05;
    if (space == WM_EEPROM && addr == 0x16)
        sim_answer(addr, accel_cal, 10);
    else if (addr == 0xA600FE)
        sim_answer(addr, sim.mp_present && !sim.mp_active ? present : NULL, len);
    else if (addr == 0xA400FE)
        sim_answer(addr, sim.mp_active ? active : NULL, len);
    else if (addr == 0xA400FA)
        sim_answer(addr, !sim.mp_active && sim.nunchuk ? nunchuk_id : NULL, len);
    else if (addr == 0xA40020 || addr == 0xA40030)
        sim_answer(addr, sim.mp_active ? mp_cal + (addr - 0xA40020) : NULL, len);
    else
        sim_answer(addr, NULL, len);
}

static void sim_data(uint8_t *b)
{
    uint8_t *e = b + 16;
    memset(b, 0, WM_REPORT_SIZE);
    b[0] = 0x37;
    b[3] = b[4] = b[5] = 0x80;
    memset(b + 6, 0xFF, 10);
    if (sim.mp_active && sim.mp_mode == 0x05 && sim.nunchuk && (sim.flip ^= 1)) {
        memcpy(e, "\x90\x70\x80\x80\x80\xf4", 6);   /* passed through: C held */
    } else if (sim.mp_active) {
        const int roll = 8192, pitch = 8192;
        e[0] = (uint8_t)sim.yaw;
        e[1] = (uint8_t)roll;
        e[2] = (uint8_t)pitch;
        e[3] = (uint8_t)((sim.yaw >> 8) << 2 | 0x03);
        e[4] = (uint8_t)((roll >> 8) << 2 | 0x02 | sim.nunchuk);
        e[5] = (uint8_t)((pitch >> 8) << 2 | 0x02);
    } else if (sim.nunchuk) {
        memcpy(e, "\x80\x80\x80\x80\x80\x03", 6);
    }
}

int hid_init(void)
{
    return 0;
}

int hid_exit(void)
{
    return 0;
}

struct hid_device_info *hid_enumerate(unsigned short vendor_id, unsigned short product_id)
{
    static struct hid_device_info d;
    (void)product_id;
    if (vendor_id && vendor_id != VENDOR)
        return NULL;
    d.path = (char *)"sim";
    d.vendor_id = VENDOR;
    d.product_id = 0x0306;
    d.serial_number = (wchar_t *)L"00:11:22:33:44:55";
    return &d;
}

void hid_free_enumeration(struct hid_device_info *devs)
{
    (void)devs;
}

hid_device *hid_open_path(const char *path)
{
    (void)path;
    return (hid_device *)&sim;
}

int hid_set_nonblocking(hid_device *dev, int nonblock)
{
    (void)dev;
    (void)nonblock;
    return 0;
}

int hid_write(hid_device *dev, const unsigned char *d, size_t n)
{
    const uint32_t addr = (uint32_t)(d[2] << 16 | d[3] << 8 | d[4]);
    (void)dev;
    switch (d[0]) {
    case 0x12: sim.mode = d[2]; break;
    case 0x15: sim_status(); break;
    case 0x16: sim_write(addr, d[6]); break;
    case 0x17: sim_read((uint8_t)(d[1] & ~1), addr, d[5] << 8 | d[6]); break;
    }
    return (int)n;
}

int hid_read_timeout(hid_device *dev, unsigned char *data, size_t length, int ms)
{
    (void)dev;
    (void)ms;
    if (length < WM_REPORT_SIZE)
        return -1;
    if (sim.qn) {
        memcpy(data, sim.q[sim.qhead], WM_REPORT_SIZE);
        sim.qhead = (sim.qhead + 1) % 64;
        sim.qn--;
        return data[0] == 0x22 ? 5 : data[0] == 0x20 ? 7 : WM_REPORT_SIZE;
    }
    if (!sim.mode || sim.data_due <= 0)
        return 0;
    sim.data_due--;
    sim_data(data);
    return WM_REPORT_SIZE;
}

void hid_close(hid_device *dev)
{
    (void)dev;
}

/* ---- The test ---------------------------------------------------------------------------- */

static unsigned seen;   /* bit per wp_event_type */

static void step(wph_remote *r, int reports)
{
    wp_event ev[16];
    int n, i;
    sim.data_due = reports;
    while ((n = wph_poll(r, ev, 16)) > 0)
        for (i = 0; i < n; i++)
            seen |= 1u << ev[i].type;
}

static void test_motionplus(void)
{
    wp_settings s;
    wp_mp_settings ms;
    wph_options o;
    wph_remote *r;
    wp_mp *m;
    int i, x = 0, y = 0;

    wp_settings_wii_play(&s, WP_BAR_ABOVE);
    wp_mp_settings_default(&ms);
    ms.aiming = 1;
    memset(&o, 0, sizeof o);
    o.motionplus = &ms;
    memset(&sim, 0, sizeof sim);
    sim.mp_present = 1;
    sim.yaw = 8192;

    r = wph_open(&s, &o);
    CHECK(r && wph_connected(r));
    for (i = 0; i < 50 && !wph_motionplus(r); i++)
        step(r, 2);
    m = wph_motionplus(r);
    CHECK(m && sim.mp_active && sim.mp_mode == 0x04);
    CHECK(seen & 1u << WP_EVENT_MOTIONPLUS_ATTACHED);
    CHECK(wph_calibrated(r));
    if (!m)
        return;
    CHECK(m->cal.fast.scale[2] == -5536.0f && m->cal.slow.degrees == 270);

    /* held still: the start-up calibration runs its two commands and ends */
    for (i = 0; i < 3000 && (wp_mp_calibrating(m) || i < 10); i++)
        step(r, 2);
    CHECK(!wp_mp_calibrating(m));
    CHECK(sim.commands == 2);
    CHECK(m->unit == 0);

    /* turning */
    sim.yaw = 8192 + 400;
    for (i = 0; i < 20; i++)
        step(r, 2);
    CHECK(wp_mp_get(m)->rate[1] != 0.0f);
    sim.yaw = 8192;

    /* a Nunchuk plugged into the MotionPlus: activated again, passing it through */
    sim.nunchuk = 1;
    for (i = 0; i < 100 && !wph_nunchuk(r, &x, &y); i++)
        step(r, 2);
    CHECK(sim.mp_mode == 0x05);
    CHECK(seen & 1u << WP_EVENT_NUNCHUK_ATTACHED);
    for (i = 0; i < 4; i++)
        step(r, 2);
    CHECK(wph_nunchuk(r, &x, &y) && x == 16 && y == -16);
    CHECK((wph_held(r) & (1u << WP_BUTTON_C)) && !(wph_held(r) & (1u << WP_BUTTON_Z)));
    CHECK(wph_motionplus(r) == m && m->unit == 1);
    CHECK(!(seen & 1u << WP_EVENT_MOTIONPLUS_DETACHED));

    /* and pulled out again */
    sim.nunchuk = 0;
    for (i = 0; i < 100 && wph_nunchuk(r, &x, &y); i++)
        step(r, 2);
    for (i = 0; i < 20; i++)
        step(r, 2);
    CHECK(!wph_nunchuk(r, &x, &y) && sim.mp_mode == 0x04 && m->unit == 0);
    CHECK(seen & 1u << WP_EVENT_NUNCHUK_DETACHED);

    /* the MotionPlus pulled out */
    sim.mp_present = sim.mp_active = 0;
    sim_status();
    step(r, 2);
    CHECK(!wph_motionplus(r));
    CHECK(seen & 1u << WP_EVENT_MOTIONPLUS_DETACHED);
    wph_close(r);
}

int main(void)
{
    test_motionplus();
    printf("hid: %s\n", failures ? "FAILED" : "ok");
    return failures != 0;
}
