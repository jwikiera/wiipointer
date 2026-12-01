# Wii Remote pointer: behavioural specification

This document describes how a Wii game turns Wii Remote reports into an on-screen pointer, in
enough detail to reproduce it exactly. It was worked out by reverse engineering a retail game (Wii
Play) and recording, in an instrumented emulator, every report it received and every value it
computed; it describes behaviour in its own terms. `wiipointer` implements it. The test vectors in `tests/data/` are what the game computed for
recorded report streams; an implementation that follows this document reproduces them bit for bit.

Notation: all arithmetic is IEEE-754 single precision unless stated. Where an expression is written
out, evaluate it as written, left to right, rounding after every operation, with no fused
multiply-add. `sqrt` is the correctly rounded square root. A product whose magnitude is below the
smallest normal float (1.17549435e-38) is replaced by a zero of the same sign wherever this document
says "(flush)": the console's FPU does that.

## 1. Input

A report (sent by the remote about every 5 ms on a Wii, every 10 ms on PC Bluetooth stacks)
carries, for this purpose:

- **IR camera**: four slots, each either empty or holding an object at camera position
  `x` 0..1023, `y` 0..767 with a nonzero size. Positions are as the remote sends them: `x` grows to
  the right of the picture, `y` grows upward (pointing the remote down moves the objects to larger
  `y`). An empty slot is sent as y = 1023.
- **Accelerometer**: three 10-bit readings `ax`, `ay`, `az`.
- Whether the report could be read at all.

**Calibration.** Every remote stores its accelerometer's 0 g and 1 g readings in its EEPROM, 10
bytes at 0x0016: `b0 b1 b2` are bits 9..2 of 0 g for x, y, z, `b3` holds their low bits (x in bits
5..4, y in 3..2, z in 1..0), `b4..b7` the same for 1 g, `b9` = (b0 + ... + b8 + 0x55) & 0xFF. The
**unit** of an axis is (1 g reading - 0 g reading). Without calibration the unit is 100 and the
zero point 512. Guessed values are worse than none: a few counts of error tilt the gravity estimate
by tens of degrees (section 5 then refuses the bar), so an implementation that cannot read the
calibration should feed no accelerometer data at all.

## 2. Coordinates

Each object becomes a point in the **view plane**:

    u = x * (2/1024) - 1023/1024              (2/1024 = 0.001953125, 1023/1024 = 0.99902344)
    v = (767 - y) * (2/1024) - 767/1024       (767/1024 = 0.74902344)

`u` runs -1..1 across the picture, `v` -0.75..0.75, growing downward. `(767 - y)` is an integer,
converted to float before multiplying.

Two reference directions fix the frame (they allow a remote held sideways; normally they are the
defaults): the **bar axis** `R = (1, 0)`, the direction of the sensor bar's left-to-right vector in
the view plane when the remote is level, and the **gravity axis** `G = (0, -1)`, the direction of
gravity in the plane of the remote's x and z axes when it is level.

## 3. Settings

| Setting | Wii Play | Meaning |
|---|---|---|
| pointer filter (radius, gain) | 0.06, 1.0 | section 9, applied to the pointer position |
| roll filter | 0, 1 | applied to the roll output |
| distance filter | 0, 1 | applied to the distance output |
| accelerometer filter | 0, 1 | applied to each acceleration axis |
| centre `C` | (0, -0.15) above the TV, (0, 0.35) below | where the bar's midpoint sits in the view plane while the pointer is centred |
| bar width `W` | 0.20 m | distance between the bar's two light clusters |
| sensitivity level `S` | 3 (Wii Settings, 1..5) | the bar is ignored beyond 1 + S metres |

A filter with radius 0 and gain 1 passes values through unchanged. The library's *plain* preset uses
that for every filter, with the centre at (0, -0.2) above the TV and (0, 0.2) below.

**Gain.** Whenever the centre is set, the pointer gain becomes

    k = sqrt(1*1 + 0.75*0.75) / min(sx, sy)
    sx = 1 - |C.x| ,  sy = 0.75 - |C.y|          (computed as 1 + C.x when C.x < 0, else 1 - C.x)

so that a pointer excursion of 1 in any direction still lies inside the camera picture. With Wii
Play's centre above the TV, k = 1.25 / 0.6 = 2.0833334.

**Distance constant.** `D = W / 0.383864` (0.383864 = tan 21 deg, half the camera's field in the
console's model). A bar whose ends are `L` apart in the view plane is `D / L` metres away. The
nearest accepted distance is `D` itself (L below 1), the farthest `Dmax = 1 + S`.

## 4. State

- **status**: 2 = both ends of the bar seen; 1 = one end seen, the other inferred, after both had
  been seen; -1 = one end seen and inferred since the bar was first seen with a single end; 0 = no
  bar.
- the **bar**: two ends `E0`, `E1` (view-plane points, each with a *seen/inferred* mark and an
  *accepted* mark), its span `L`, unit direction `N`, distance estimate `Dbar`, and the **trusted
  span** `T` used to infer an end when the bar is first met with one end showing.
- **gravity roll** `Q` (unit vector), a **steadiness point** `P`, and a **steadiness count**
  (0..100). Counting down to 0 means the remote has held still.
- **pitch** `V` (unit vector: cos and sin of the remote's tilt from horizontal).
- smoothed acceleration, its magnitude and change.
- outputs: pointer position, its step and speed; roll (unit vector), step, speed; distance, step,
  speed.
- the counter of consecutive both-ends reports (0..200).

**Reset** (start, and after the remote reconnects): status 0; position (0, 0), step 0, speed 0;
roll output and gravity roll (1, 0), roll step 0, speed 0; pitch (1, 0); distance 1, step 0,
speed 0; `Dbar` = 1; `L` = `T` = D; `N` = R; acceleration (0, -1, 0), magnitude 1, change 0;
`P` = Q; steadiness count 100; both bar ends neither seen nor accepted; consecutive count 0.

## 5. Each report

If the report could not be read: status becomes 0, nothing else changes.

Otherwise, in this order: acceleration (if the report has it), then the bar (objects absent if the
report has no IR data), then the outputs.

### 5.1 Acceleration

The raw gravity vector, per axis with unit `U` and zero `Z` (`U` as a float `1/U` is precomputed):

    g.x = clamp( float(-(ax - Zx)) * (1/Ux) )
    g.y = clamp( float(-(az - Zz)) * (1/Uz) )
    g.z = clamp( float( (ay - Zy)) * (1/Uy) )
    clamp limits to [-3.4, 3.4]

Each smoothed acceleration axis `A` follows `g` through the accelerometer filter (section 9, one
dimension). Then

    magnitude = sqrt(A.z*A.z + (A.x*A.x + A.y*A.y))
    change    = sqrt(d.z*d.z + (d.x*d.x + d.y*d.y)),   d = previous A - new A

**Gravity roll.**

    m = sqrt(g.x*g.x + g.y*g.y)
    if m == 0 or m >= 2: skip the rest of the gravity roll (and the steadiness update)
    a = (g.x / m, g.y / m)
    if m > 1: m = 2 - m
    w = m * (m * 0.05)
    t = (G.x*a.x + G.y*a.y ,  G.y*a.x - G.x*a.y)
    n = (Q.x + w*(t.x - Q.x) ,  Q.y + w*(t.y - Q.y))
    l = sqrt(n.x*n.x + n.y*n.y);  if l == 0: skip the rest
    Q = (n.x / l, n.y / l)
    P = (P.x + 0.06*(Q.x - P.x) ,  P.y + 0.06*(Q.y - P.y))
    e = (Q.x - P.x, Q.y - P.y)
    if 0.07*0.07 < e.x*e.x + e.y*e.y: steadiness count = 100
    else if steadiness count > 0: decrease it by 1

(`0.07*0.07` is computed in float once.)

**Pitch.**

    h  = g.x*g.x + g.y*g.y
    s  = sqrt(h)
    z  = -g.z
    f  = sqrt(h + z*z)
    if f == 0 or f >= 2: skip
    c  = s / f ;  z = z / f
    if f > 1: f = 2 - f
    w  = f * (f * 0.05)
    n  = (V.x + w*(c - V.x) ,  V.y + w*(z - V.y))
    l  = sqrt(n.x*n.x + n.y*n.y);  if l == 0: skip
    V  = (n.x / l, n.y / l)

### 5.2 Objects

Each non-empty slot becomes a point (section 2), marked usable. Then, for every point:

- **near the edge**: not usable if `u <= -0.95` or `u >= 0.95` or `v <= -0.70` or `v >= 0.70`
  (the limits are computed in float: -1 + 0.05, 1 - 0.05, -0.75 + 0.05, 0.75 - 0.05);
- **duplicate**: among the usable points in slot order, a later point at exactly the same
  position as an earlier one is not usable.

### 5.3 Finding the bar

If `V.x <= 0.7` (the remote points more than about 45 degrees up or down), there is no bar.

Otherwise, by the status before this report:

| previous status | try, in order |
|---|---|
| 2 | *follow both* (if at least 2 usable points), then *follow one* (if at least 1) |
| 1 or -1 | *find both* (if at least 2), then *follow one* (if at least 1) |
| 0 | *find both* (if at least 2), then *find one* (if exactly 1) |

The first that succeeds gives the new status; if none does, the new status is 0. Pairs are visited
as (i, j) with i < j in slot order, skipping unusable points.

**Find both** (new status 2). For each pair (a, b):

    e = (b.u - a.u, b.v - a.v);   L = sqrt(e.x*e.x + e.y*e.y);   r = 1 / L
    d = D * r;  require  D < d < Dmax
    o = (R.x*e.x*r + R.y*e.y*r ,  R.y*e.x*r - R.x*e.y*r)       (products left to right)
    p = Q.x*o.x + Q.y*o.y

The pair with the largest `|p|` wins, provided it exceeds 0.9 and is strictly greater than every
earlier candidate's. If `p >= 0`, `E0 = a`, `E1 = b`, otherwise `E0 = b`, `E1 = a`. Both ends are
seen and accepted.

**Follow both** (new status 2). For each pair (a, b):

    e, L, r, d as above;  require  D < d < Dmax
    c = (d - Dbar) * (25 if d - Dbar >= 0 else -25)          (25 = 1 / 0.04 in float)
    require c < 1
    q = N.x*e.x*r + N.y*e.y*r;   flip = q < 0;   q = |q|
    require q > 0.9
    cost = c + (1 - q) / (1 - 0.9)

The lowest cost wins, provided it is below 2 and strictly lower than every earlier candidate's. If
`flip`, `E0 = b`, `E1 = a`, otherwise `E0 = a`, `E1 = b`. Both ends are seen and accepted.

**Find one** (new status -1; the seen end is accepted too). With `o = (R.x*Q.x + R.y*Q.y , R.y*Q.x - R.x*Q.y)` and
`h = (o.x * T, o.y * T)`, for each usable point `p` in slot order: let `p0 = p - h`, `p1 = p + h`.
If `p0` is near the edge (section 5.2's limits) and `p1` is not, then `E1 = p` (seen) and
`E0 = p0` (inferred); if `p0` is not near the edge and `p1` is, then `E0 = p` (seen) and
`E1 = p1` (inferred). The first point that fits decides; if none does, find one fails. The inferred
end is accepted.

**Follow one** (new status 1, or -1 if the previous status was negative). Among the previous ends
that were seen and accepted, and the usable points, take the pair (end, point) at the smallest
squared distance `(end.u-p.u)*(end.u-p.u) + (end.v-p.v)*(end.v-p.v)`, provided it is below
`0.1*0.1` and strictly smaller than every earlier candidate's (ends outer loop, points inner). That
end moves to the point and stays seen. Then

    n = (R.x*Q.x + R.y*Q.y ,  R.y*Q.x - R.x*Q.y)
    h = (L * n.x, L * n.y)                                   (L, the previous span)
    if the matched end is E0:  E1 = E0 + h   else  E0 = E1 - h

The end placed this way is marked inferred; both ends are accepted.

### 5.4 After finding a bar

    e = (E1.u - E0.u, E1.v - E0.v);   L = sqrt(e.x*e.x + e.y*e.y);   r = 1 / L
    N = (e.x * r, e.y * r);   Dbar = D * r
    B = (R.x*N.x + R.y*N.y ,  R.y*N.x - R.x*N.y)             (bar roll)

If the steadiness count is 0 and `B.x*Q.x + B.y*Q.y <= 0.9`, the bar disagrees with gravity while
the remote is still: there is no bar (status 0) and both ends lose their accepted mark.

Then, if both the previous and the new status are 2, the consecutive count goes up by one, except
that when it is already 200 the trusted span becomes `T = L` instead. In every other case
(including no bar) the count returns to 0.

### 5.5 Outputs

With no bar, only the status changes. Otherwise, with `s0` the status before this report:

**Roll.** Target `t = (R.x*N.x + R.y*N.y , R.y*N.x - R.x*N.y)`. If `s0 == 0`, the roll output
becomes `t`, step 0, speed 0. Otherwise, with the roll filter's (radius, gain):

    d = (t.x - o.x, t.y - o.y)                 (o, the roll output)
    k = factor(sqrt(d.x*d.x + d.y*d.y))        (section 9)
    n = (o.x + k*d.x (flush), o.y + k*d.y (flush))
    l = sqrt(n.x*n.x + n.y*n.y);   n = (n.x / l, n.y / l)
    step = (n.x - o.x, n.y - o.y);   speed = sqrt(step.x*step.x (flush) + step.y*step.y (flush))
    o = n

**Distance.** Target `t = D / L` (a division). If `s0 == 0`: distance = t, step 0, speed 0.
Otherwise `d = t - o`, `step = factor(|d|) * d (flush)`, `speed = |step|`, `o = o + step`.

**Position.**

    a = N.x*R.x + N.y*R.y ;   m.x = 0.5 * (E0.u + E1.u)
    b = -N.y*R.x + N.x*R.y ;  m.y = 0.5 * (E0.v + E1.v)
    q.x = k * (C.x - (a*m.x - b*m.y))           (k, the gain of section 3)
    q.y = k * (C.y - (b*m.x + a*m.y))
    target = (-G.y*q.x + G.x*q.y ,  -G.x*q.x - G.y*q.y)

(`-N.y` is a negation, exact.) If `s0 == 0`: position = target, step 0, speed 0. Otherwise, with
the pointer filter:

    d = (target.x - p.x, target.y - p.y)
    k = factor(sqrt(d.x*d.x + d.y*d.y))
    step = (k*d.x (flush), k*d.y (flush));   speed = sqrt(step.x*step.x (flush) + step.y*step.y (flush))
    p = (p.x + step.x, p.y + step.y)

The status then becomes the new status.

Position: (0, 0) is the centre of the screen, ±1 its edges, x to the right, y down. It is not
clamped; a game clamps or hides as it likes (section 8).

## 6. Bar ends and the camera

A summary of the consequences, for users: the pointer keeps working when one end of the bar leaves
the camera's picture (status 1), as long as the remaining end is followed from report to report
(it may move at most 0.1 per report). It is lost when both ends are gone, when the remote points
steeply up or down, beyond `1 + S` metres, when the bar width changes by more than 4 cm of
distance between reports, and when the remote is still but its bar disagrees with gravity by more
than about 25 degrees (a reflection, or a badly calibrated accelerometer).

## 7. Report rate

All filter constants assume one report every 5 ms, the rate a Wii obtains by putting the
remote's Bluetooth link in sniff mode with a 5 ms interval (HCI Sniff Mode, 8 slots both limits,
attempt 1, timeout 0). PC stacks leave the link active and the remote reports every 10 ms, and
drivers may suppress reports that changed nothing. To keep the console's dynamics, process each
report when it arrives and then the same report again every further 5 ms until the next one
arrives. The library makes each repeat 2.5 ms after it is due, so that a report delivered a little
late replaces the repeat instead of following it.

## 8. Placing the pointer

Two placements taken from the measured game:

- **Cursor** (its menus): hidden while status <= 0. `pos` clamped to [-1, 1] on each axis, then
  `x = (px + 1) * width / 2`, `y = (py + 1) * height / 2` (each axis spread over the whole
  screen; the cursor's rotation is the roll output's angle).
- **Crosshair** (its shooting game): equal pixel gain on both axes,
  `x = width/2 + px * width/2`, `y = height/2 + py * width/2`, with `px` clamped to ±0.965 and
  `py` to ±(0.985 * height / width) on screens wider than 3:2, ±0.985 and ±(0.98 * height / width)
  otherwise. It keeps its last place while status <= 0. In the game's own layout units (832x456 at
  16:9, 608x456 at 4:3) these clamps are ±0.965 x ±0.54 and ±0.985 x ±0.735.

## 9. The filter

Each filtered value follows its target once per report:

    factor(a) = 1                         if a >= radius
              = (a / radius)^4            otherwise, computed  t = a / radius;  t = t*t (flush);
                                          t = t*t (flush)
    ... then multiplied by gain:          factor = factor * gain (flush)

For one-dimensional values (acceleration axes, distance) `a = |target - value|`; for the position
and the roll it is the length of the 2D difference. The value moves by `factor * difference`.
Inside the radius the response falls with the fourth power of the distance: hand tremor is
ignored almost entirely, while moves larger than the radius per report pass unchanged. With Wii
Play's pointer radius of 0.06 (screen half-widths) and reports every 5 ms, that is any movement
faster than 12 half-widths per second.

The acceleration filter computes `value + (factor_without_gain * gain (flush)) * difference
(flush)`; the others as written in section 5.5.

## 10. Verification

`tests/data/bar_above.vec.gz` and `bar_below.vec.gz` hold about 14,000 reports each, recorded from
a cold boot of Wii Play with an emulated remote (sensor bar setting above, then below): steady
pointing, slow sweeps and fast flicks, circles, hand tremor, rolls to ±45 degrees, leaving the
picture to the side and the top (one end, then none) and coming back, the bar covered, reflections
(extra dots), walking from 1 to 4.5 m, gravity disagreeing with the bar, swinging, pointing steeply
up, and a random walk. Each report is followed by every output the game computed
for it. `tests/vectors.c` replays them; the implementation matches all of them bit for bit with GCC
and Clang from -O0 to -O3 -march=native. Allowing fused multiply-add changes about a third of
them, `-ffast-math` about half.
