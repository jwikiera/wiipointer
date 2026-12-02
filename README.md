# wiipointer

The Wii Remote's IR pointer, exactly as the Wii computes it.

Written by Claude (Anthropic's AI), reverse engineered from Wii Play: its pointer code was studied
and every report and pointer value it produced was recorded in an instrumented Dolphin.
[docs/SPEC.md](docs/SPEC.md) describes the behaviour; the code matches Wii Play bit for bit on
28,000 recorded reports, and Wii Sports Resort's MotionPlus processing on 19,000 recorded reads
(`ctest`).

- `src/wiipointer.c`: the pointer. C99, no allocation, no I/O.
- `src/motionplus.c`: MotionPlus as Wii Sports Resort computes it (rotation, angle, direction,
  zero drift: no flat-surface calibration needed). [docs/MOTIONPLUS.md](docs/MOTIONPLUS.md).
  All three backends feed it when asked (`motionplus` option, `wpo_set_motionplus`).
- `src/linux.c`: Linux backend (hid-wiimote).
- `src/ogc.c`: Wii homebrew backend (libogc); 200 reports/s like Wii games (libogc alone: 100).
- `src/hid.c`: Windows and macOS backend (hidapi; also builds on Linux).
- `wiipointer-mouse`: the remote as the mouse.

## Build

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build && ctest --test-dir build
sudo cmake --install build
```

## wiipointer-mouse

```sh
wiipointer-mouse --print         # show what the remote does, move nothing
wiipointer-mouse --config FILE   # default ~/.config/wiipointer/mouse.ini
```

Settings: [examples/mouse.ini](examples/mouse.ini). Needs the `input` group (`/dev/input/event*`,
`/dev/uinput`) and `udev/70-wiipointer.rules` (hidraw, for the accelerometer calibration).

## Wii homebrew

```sh
cmake -S . -B build-wii -DCMAKE_TOOLCHAIN_FILE=$DEVKITPRO/cmake/Wii.cmake && cmake --build build-wii
```

`build-wii/sd/apps/wiipointer` is a demo for the Homebrew Channel: crosshair or cursor, report
rate, MotionPlus, and a self-test that the console computes the pointer bit for bit like Wii Play
(passes on a real Wii) and the MotionPlus like Wii Sports Resort.

In your program: `wpo_init(NULL)` after `WPAD_Init()`, `wpo_scan()` instead of `WPAD_ScanPads()`,
then `wpo_pointer(chan)`. With a devkitPro Makefile, copy `include/wiipointer/`, `src/wiipointer.c`,
`src/ogc.c` and `src/ogc_cal.h`.

## macOS

macOS 26 can't pair a Wii Remote by itself: it asks for a PIN, and the remote's PIN is binary, so
it can't be typed. For pairing with the red SYNC button the PIN is the Mac's Bluetooth address,
bytes reversed (`system_profiler SPBluetoothDataType` shows the address). bluetoothd looks up
default PINs for known devices in an SQLite file, so the PIN can be put there (with sudo, after
backing the file up):

```sh
sudo sqlite3 "/Library/Application Support/BTServer/pincode_defaults.db"
```
```sql
-- example: Mac address 12:34:56:78:9A:BC -> PIN X'BC9A78563412';
-- 58:BD:A3 = the first three bytes of the remote's address; ids must be unused
INSERT INTO manufacturers(id, name) VALUES (9001, 'Nintendo');
INSERT INTO oui_assignments(oui, manufacturer_id) VALUES ('58:BD:A3', 9001);
INSERT INTO devices(id, booleanProperties, default_name, description, pincode)
  VALUES (9001, 0, 'Nintendo RVL-CNT-01-TR', 'Wii Remote Plus', CAST(X'BC9A78563412' AS TEXT));
INSERT INTO matching_rules_oui(id, device_id, manufacturer_id, name)
  VALUES (9001, 9001, 9001, 'Nintendo RVL-CNT-01-TR');
INSERT INTO matching_rules_did(id, vid_src, vid, pid, version, device_id)
  VALUES (9001, 2, 1406, 816, 1, 9001);   -- 057e:0330; an older remote is RVL-CNT-01, 057e:0306
```

Then `sudo killall bluetoothd`, press SYNC and Connect in System Settings. Tested with one Wii
Remote Plus on macOS 26.1. The PIN only works for that Mac, a PIN with a zero byte can't be stored
this way, and a macOS update may restore the file. Once paired, the hidapi backend works; macOS
delivers about 66 reports/s.

## Library

```c
wp_settings s;
wp_tracker t;
wp_settings_wii_play(&s, WP_BAR_ABOVE);
wp_init(&t, &s, &calibration);           /* or NULL */
wp_feed_at(&t, &report, now);            /* each report from the remote */
wp_catch_up(&t, now);                    /* each frame */
if (wp_map_crosshair(wp_get(&t), w, h, &x, &y))
    draw(x, y);
```

Compile without `-ffast-math` (or Clang's `-ffp-contract=fast`).

## Licence

MPL-2.0: use it in anything, closed source and static linking included; if you distribute
changes to wiipointer's own files, share them under the MPL.
