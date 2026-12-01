# wiipointer

The Wii Remote's IR pointer, exactly as the Wii computes it.

Written by Claude (Anthropic's AI), reverse engineered from Wii Play: its pointer code was studied
and every report and pointer value it produced was recorded in an instrumented Dolphin.
[docs/SPEC.md](docs/SPEC.md) describes the behaviour; the code matches Wii Play bit for bit on
28,000 recorded reports (`ctest`).

- `src/wiipointer.c`: the pointer. C99, no allocation, no I/O.
- `src/linux.c`: Linux backend (hid-wiimote).
- `src/ogc.c`: Wii homebrew backend (libogc); 200 reports/s like Wii games (libogc alone: 100).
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
rate, and a self-test that the console computes the pointer bit for bit like Wii Play (passes on
a real Wii).

In your program: `wpo_init(NULL)` after `WPAD_Init()`, `wpo_scan()` instead of `WPAD_ScanPads()`,
then `wpo_pointer(chan)`. With a devkitPro Makefile, copy `include/wiipointer/`, `src/wiipointer.c`,
`src/ogc.c` and `src/ogc_cal.h`.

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
