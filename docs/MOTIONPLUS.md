# Wii MotionPlus: behavioural specification

How a Wii game turns MotionPlus readings into a rotation speed, an accumulated angle and a direction
of the remote, in enough detail to reproduce it exactly. Worked out by reverse engineering Wii Sports
Resort (Nintendo's MotionPlus library as linked in it, March 2009) and recording, in an instrumented
emulator, every input it received and every value it kept. `src/motionplus.c` implements it.

Notation as in [SPEC.md](SPEC.md): single precision unless marked *(double)*; expressions evaluated as
written, left to right, rounding after each operation, no fused multiply-add. **Every** result whose
magnitude is below the smallest normal number of its precision is replaced by a zero of the same sign
(the console's FPU runs in non-IEEE mode); the implementation switches the host's flush-to-zero mode
on for each read. `sqrt(x)` is `(float)sqrt((double)x)`. `round(x)` is `(int)(x - 0.5)` for negative
x and `(int)(x + 0.5)` otherwise, in the precision of x.

Axis order is pitch (x), yaw (y), roll (z). Rates are in turns per second, angles in turns.

## 1. Input

Per **read** (once per frame): the samples received since the last read (each: readable or not,
slow-mode flags, raw 14-bit pitch, yaw, roll), the time per sample `dt` *(double)*, the unit (0
MotionPlus, 1 MotionPlus with an extension passed through, 2 none), and the pointer's latest output
(acceleration, position, roll, status) for the corrections. A sample's flags: bit 1 roll, bit 2
pitch, bit 3 yaw in slow (fine) mode.

**Factory calibration**: per range (fast, slow) and axis a zero reading `Z` and a span `S`, plus the
range's degrees `D` (the console reads them from the attachment, section 12; 1200 and 270 on the MotionPlus).

## 2. Settings

| Setting | Default |
|---|---|
| zero play (dead zone) on, param `P` | off, 0.005 |
| zero drift on, tolerance `T`, window `W`, rate `R` | on, 0.01, 200, 0.02 (standard). Tight: 0.005, 200, 0.01. Loose: 0.02, 200, 0.04 |
| reference correction on, param | off, 0.5 |
| accelerometer correction on, weight, range | on, 0.03, 0.4 |
| pointer correction on, param | on, 0.05 |
| damping `L` | 0.6 |
| direction gain `G`, degree gains `g` | 1, (1, 1, 1) |
| reference direction | identity |
| the pointer's aiming mode, sensor height, bar on top | from the pointer's settings |

Wii Sports Resort runs the defaults with aiming mode on, and switches the zero drift presets with the
game's state.

## 3. State

Rate, angle, direction (rows X, Y, Z), previous rate, last change, the direction at the start of the
read, `dt` and `dt360 = (float)(360 * dt)` and `dt2pi = (float)(2pi * dt)` *(double products)*,
calibrating flag and tolerance, the command status (section 9), unit, steadiness and zero-play
measures, the corrections' amounts, the pointer scale and the aiming settings it was made for, raw
scales per range and axis *(double)*, smoothing per axis *(double)*, the learnt zero per axis, and a
ring of the last 256 integer values per axis with its position.

**Reset**: everything zero, direction identity.

## 4. A read

1. If the unit changed, forget the raw scales. Output scale `K = (float)(1 / (360 / 1600 * 8388607))`
   *(double)* for each axis.
2. If there are no samples or the unit is 2: stop.
3. Store `dt`, `dt360`, `dt2pi`.
4. Without raw scales: if the unit is below 2 and no span is zero, raw scale = `D * 5242.879375 / S`
   *(double)* per range and axis; set the command status to done; start the calibration (section 9).
5. Remember the direction as the read's start direction.
6. Zero drift for this read: while calibrating: on, tolerance = the calibration tolerance `C`,
   window = `(int)(1500 * C)`, rate 0.9; otherwise the settings. Per axis the integer tolerance
   `k = round(T / K)`, at least 1.
7. Zero-play measure and steadiness = 1. Each sample in order (section 5).
8. While calibrating, the calibration step (section 9).
9. The corrections in this order, each only when on (section 7), recording their amounts (0 when off).

## 5. A sample

The previous rate becomes `prev2`, the current rate becomes the previous rate.

**Unreadable**: per axis `change = change * L`, `rate = rate + change`; zero-play measure and
steadiness = 0. Then the angle and rotation steps below.

**Readable**: the ring position advances (mod 256). Per axis:

1. **Value**: the range is slow if the axis's flag is set. `v = scale * (raw - Z)` *(double)*;
   `d = v - s`; `gain = 50 * d`, made positive, clamped to [0.1, 1]; `s = s + d * gain` (s: the
   axis's smoothing); `value = round(s * g)` *(double, then integer)*.
2. Store `value` in the ring. The axis's steady run = 1.
3. **Glitch**: if `value - round(zero)` is at most -8388607 or at least 8388607: `change = change * L`,
   `rate = rate + change`, zero-play measure = 0, next axis.
4. **Steady run**: `rate = (float)value`, `sum = value`. Walk back through the ring from the previous
   position while each entry lies within `value - k .. value + k`, adding it to `sum` and counting
   the run, stopping after `W - 1` entries.
5. `a = (float)(run - 1) / (float)(W - 1)`, squared five times (a^32).
   `rate = rate + a * ((float)sum / (float)run - rate)`.
6. **Zero drift** (when on): `a = a * R`; `zero = zero + a * (rate - zero)`.
7. `rate = K * (rate - zero)`.
8. **Zero play** (when on): if `-P <= rate <= P`: `a = 1 - |rate| / P`, the zero-play measure becomes
   `a` if smaller, `rate = 0`; otherwise the measure = 0.
9. `change = (rate - prev2) * 0.5` for unit 1, else `rate - previous rate`.

After the three axes: the shortest run (x if shorter than y and z, else y if shorter than z, else
z): `a = (float)(shortest - 1) / (float)(W - 1)`; steadiness becomes `a` if smaller.

**Angle**: `angle = angle + dt * rate` per axis.

**Rotation**: per axis `b = G * rate`, `t = dt360 * b`, `c = 1 + t * t * 0.0001`, `a = c * (dt2pi * b)`.
With the direction before this step (X0, Y0, Z0), component by component:

    Z = (Z0 - a_pitch * Y0) + a_yaw * X0
    X = (X0 - a_yaw * Z0) + a_roll * Y0
    Y = (Y0 + a_pitch * Z0) - a_roll * X0

then **re-orthonormalise** (section 6).

## 6. Re-orthonormalising

Repeat: scale each row by `1 / sqrt(x*x + y*y + z*z)`; the cross products `CX = Y x Z`, `CY = Z x X`,
`CZ = X x Y` (each component `a*b - c*d` as in the usual formula: x from y, z; y from z, x; z from x,
y); `total = |CX|`, `X = (CX / |CX| + X) * 0.5` (written `(1/|CX|) * CX[i] + X[i]`), then the same
for Y with `|CY|` added to `total`, and Z with `|CZ|`; until `total` is at least 2.999.

## 7. Corrections

**Reference** (pull towards the reference direction): for each row `v` with its start-of-read value
`v0` and reference `r`: `A = v - v0`, `a = |A|`; `B = v - r`; if `B . A >= 0`, nothing; else
`B = B - (v . B) v`; if `|B| < 0.001`, nothing; else `f = a * param / |B|`, `v = v - f B`. The amount
is the largest `f`; then re-orthonormalise.

**Gravity** (accelerometer): `m = |acc|`; nothing if 0, or if outside `(1 - range, 1 + range)`.
`w = ((m - (1 - range)) / range)` below 1, `(-(m - (1 + range)) / range)` above (written
`1/range * ...` and `-1/range * ...`), squared, times the weight. With `u = acc / m` (as
`u = (1/m) * acc`), gravity in the remote's frame `q = u_x X + u_y Y + u_z Z` (per component),
target `t = q + (down - q) * w` with down = (0, -1, 0) (written `q_x + -q_x * w`, `q_y + (-1 - q_y) *
w`, `q_z + -q_z * w`); normalise `t` (nothing if its length is 0); rotate the direction by the turn
from `q` to `t` (section 8) and re-orthonormalise. The amount is `|q - t|`.

**Pointer** (only with both bar ends seen): the pointer scale is KPAD's screen gain for the
sensor height (aiming mode: -0.2 with the bar on top, 0.2 below; else minus the sensor height):
`sqrt(1 + 0.75^2) / min(1, 0.75 - |h|)`, recomputed when the aiming settings change. `a = 0.383864
/ scale`. A frame from the pointer's roll `(rx, ry)`: rows `(rx, ry, 0)`, `(-ry, rx, 0)`, `(0, 0, 1)`;
turn it by the turn from `(0, 0, 1)` to `normalise(-a * pos.x, 0, 1)`; then its Z row, with x and z
scaled by `sqrt(Z.x^2 + Z.z^2)` of the current direction and y replaced by the direction's `Z.y`,
gives a second turn (from that Z row to the scaled one) applied after the first: the target. The
direction becomes `D + (target - D) * param` per component, re-orthonormalised. The amount is the
largest row's change length.

## 8. Turns between vectors

The turn taking unit vector `a` to unit vector `b`: `c = a x b` with the six products named
`g = a.y b.z`, `j = a.z b.y`, `h = a.z b.x`, `k = a.x b.z`, `i = a.x b.y`, `l = a.y b.x`; if `|c|` is 0
the identity, else `c = c / |c|` (as `(1/|c|) * c`), `p = a x c`, `e = b x c`, and

    X = (c.x c.x + e.x p.x + b.x a.x,   e.y p.x + c.y c.x + i,   e.z p.x + c.z c.x + k)
    Y = (e.x p.y + c.y c.x + l,   c.y c.y + e.y p.y + b.y a.y,   e.z p.y + c.z c.y + g)
    Z = (e.x p.z + c.z c.x + h,   e.y p.z + c.z c.y + j,   c.z c.z + e.z p.z + b.z a.z)

Applying turn `T` to direction `D`: row `r` of the result is `D_r.x T_X + D_r.y T_Y + D_r.z T_Z`.

## 9. Start-up calibration

When the raw scales are first set: calibrating, tolerance `C = 0.03`, steadiness restarted (the
ring entry before the current position set to the smallest integer, steadiness 0).

After each read's samples, while calibrating: if the MotionPlus command is pending, restart the
steadiness; if it failed, mark it pending again (it is resent); if steadiness is not exactly 1,
wait; if `C <= 0.01`, calibration ends; otherwise mark the command pending (the console asks the
MotionPlus to run its calibration command), `C = C - 0.01`, restart the steadiness. The command's
outcome arrives between reads.

## 10. Calls from the game

Setting the angle replaces it. Setting the direction replaces both the direction and the read's
start direction. Wii Sports Resort recentres to the identity at scene starts.

## 11. Feeding it

What the console's input library does around the module, per channel.

**Samples.** One per report the remote sends (every 5 ms on a Wii). A host receiving reports less
often hands each one over once per 5 ms it covers (the backends: 200 / measured report rate, the
fraction carried over). A report that failed is an unreadable sample. While an extension is passed
through (unit 1) every other report carries the extension's data instead; it repeats the last
MotionPlus reading (not verified on recordings).

**A read**, once per frame, gets the samples received since the previous read, but one behind:
the newest stays back for the next read, and the one that stayed back last time comes first. At
most 16 wait; beyond that the oldest are lost. `dt` is the time from the newest sample's arrival
three reads ago to the newest's arrival now, at most 0.3 s, divided by the number of samples
received in those three reads. No read happens without new samples.

**The command** the start-up calibration asks for (section 9) is a write of 0x00 to the
MotionPlus's register 0xF2 (address 0xA400F2); done when the remote acknowledges it, failed when it
refuses. What it makes the MotionPlus do is not known. The backends count a third refusal in a row
as done, so a MotionPlus that does not support it still finishes calibrating.

## 12. The attachment

**Finding and activating it** (as Wii Sports Resort does, from the recorded exchange). An inactive
MotionPlus answers a 2-byte read at 0xA600FE with `xx 05`; the console polls it about once a
second. Write 0x55 to 0xA600F0, then the mode to 0xA600FE: 0x04 alone, 0x05 passing a Nunchuk
through. The MotionPlus leaves 0xA6 and becomes the extension at 0xA4; the remote sends a status
report with the extension bit set. Then: 0x00 to 0xA400FB, read 0xA400FE (`mode 05`), read the
calibration (32 bytes at 0xA40020), set the reporting mode again. To change modes (a Nunchuk
plugged into it or pulled out), write 0x55 to 0xA400F0, which deactivates it, and activate again.

**Calibration block**, two ranges of 16 bytes (fast at 0, slow at 16), each: u16 big-endian zeros
for yaw, roll, pitch; s16 spans for yaw, roll, pitch; one byte degrees / 6; one byte; two bytes of
check. Per axis `Z = 5000 + (float)zero / 10` and `S = (float)span / 10`, then `S - 4000` if
negative, else `S + 4000`; `D = byte * 6`, or 91 if the byte is 0. The check: CRC-32 (zlib's) over
bytes 0..13 and 16..29, against bytes 14, 15, 30, 31 read as one big-endian word. On a mismatch
the console uses zeros 8192, spans 5333 (fast) and 5400 (slow), 1200 and 270 degrees.

**Data**, the 6 extension bytes of a report: yaw, roll, pitch in bytes 0, 1, 2 (low 8 bits) and
bits 7..2 of bytes 3, 4, 5 (high 6 bits). Byte 3 bit 1: yaw slow, bit 0: pitch slow. Byte 4 bit 1:
roll slow, bit 0: an extension is plugged into the MotionPlus. Byte 5 bit 1: set for MotionPlus
data, clear for a passed-through Nunchuk report (stick in bytes 0 and 1, byte 5 bit 3: C, bit 2:
Z, both 0 when pressed).

## 13. Verification

`tests/data/mpls_motion.vec.gz` (152 s: still, swings about each axis, fast swings beyond the slow
range, a drifting zero, the bar out of view) and `mpls_settings.vec.gz` (the same kinds of motion
with zero play, the reference correction and the tight and loose drift presets switched on in
turn), 9,744 reads each, recorded from Wii Sports Resort from a cold boot through its start-up
calibration. `tests/mpls_vectors.c` replays them; every output after every read matches bit for
bit. Not covered by recordings: unit 1 (an extension passed through), the calibration command
failing, and unreadable samples after start-up. The Wii demo (`examples/wii`) replays both on the
console's own processor.
