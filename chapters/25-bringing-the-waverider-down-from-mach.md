*launchsim · [Contents](../README.md#contents) · [← 24. Flying an unstable airframe: the waverider's approach and landing (step 20)](24-flying-an-unstable-airframe-the-waveriders.md) · [26. Bringing the waverider in from orbit: hypersonic entry (step 22) →](26-bringing-the-waverider-in-from-orbit.md)*

## 25. Bringing the waverider down from Mach 2.5: terminal-area energy management (step 21)

Chapter 24 flew the waverider from 3 km to the stop. This chapter adds the leg before that: from **Mach 2.5 at 32 km
to the start of the outer glideslope**, 140 km of flight in nine minutes. It is the leg the HL-20 flew in chapter 15,
and the guidance is the same in structure: a heading-alignment circle, a reference altitude and energy for each
kilometre of range to go, the speedbrake for fine energy control, S-turns when there is too much energy.

What makes it a chapter of its own is the control problem underneath. Across these nine minutes the pitch plant
changes by more than an order of magnitude. At Mach 2.5 the airframe is nearly neutral in pitch and its elevons
have under half their subsonic power. Through Mach 1 it is unstable, doubling a disturbance in 0.17 s. The law of
chapter 24, designed on the approach, has to hold all of it with one set of gains. The guidance, in turn, is flying a
glider whose best lift-to-drag ratio dips to 1.9 through Mach 1. On the first flights the HL-20's energy reference
left this vehicle no margin at all.

The chapter is mostly about what the first flights taught, from a control point of view. Navigation is truth, as in
chapter 24.

The pieces:

- `fsw/wr_alg.c` gains the TAEM modes (acquisition, S-turn, heading-alignment circle) ahead of chapter 24's
  approach modes. It is the same library, and one `WR_Step` call flies the whole descent.
- `fsw/taem_geo.c` is new and shared. It holds the geometry both vehicles use: range to go around the circle,
  reference look-up, air velocity. It was moved out of the HL-20's `fsw/sp_alg.c` verbatim. The HL-20's TAEM run
  is bit-identical before and after the move (same CSV checksum).
- `lv/wr_taem.py` computes the reference on the ground and flies one TAEM descent in JSBSim.
- `lv/wr_taem_campaign.py` runs the campaign and draws the figures.
- `lv/wr_control.py --taem` runs the linear analysis along the reference.

### 25.1 The plant across Mach

The approach was linearised at three speeds. TAEM needs the whole envelope. Linearised along the reference
(constant dynamic pressure 3.5 kPa, at the landing mass, no control):

| Mach | Altitude | Airspeed | Trim α | Pitch pole | Doubling time | Elevon power |
|---|---|---|---|---|---|---|
| 2.8 | 34.1 km | 860 m/s | 3.7° | +0.06 s⁻¹ | 12 s | 0.10 rad/s² per degree |
| 2.5 | 32.5 km | 760 m/s | 3.0° | +0.12 s⁻¹ | 6 s | 0.18 rad/s² per degree |
| 2.2 | 30.8 km | 665 m/s | 3.0° | +1.5 s⁻¹ | 0.47 s | 0.25 rad/s² per degree |
| 2.0 | 29.6 km | 603 m/s | 3.2° | +2.4 s⁻¹ | 0.29 s | 0.30 rad/s² per degree |
| 1.4 | 24.9 km | 418 m/s | 4.4° | +4.2 s⁻¹ | 0.17 s | 0.36 rad/s² per degree |
| 1.0 | 20.6 km | 295 m/s | 5.1° | +4.2 s⁻¹ | 0.17 s | 0.39 rad/s² per degree |
| 0.5 | 11.8 km | 148 m/s | 5.5° | +3.9 s⁻¹ | 0.18 s | 0.39 rad/s² per degree |

Read it from a control engineer's side:

- **The instability is a subsonic and transonic matter.** The neutral point moves aft with Mach (chapter 23). Above
  Mach 2.3 the airframe is nearly neutral, and slightly stable by Mach 3. Below Mach 2 the pole sits at 2.4–4.3 s⁻¹,
  as on the approach. The vehicle crosses from one to the other in about 40 s.
- **The elevon power falls by a factor of four between Mach 1 and Mach 2.8.** Supersonic, a flap's lift falls off
  with Mach roughly as 1/√(M² − 1), and at constant dynamic pressure nothing compensates. The rate loop divides its
  gains by the onboard estimate of this power (24.2). The scheduling that kept the approach consistent now asks for
  four times the deflection per degree per second of error at Mach 2.8.
- **The dynamic pressure is constant, and that is chosen.** The HL-20 flew TAEM at constant dynamic pressure too.
  For a control engineer it has a pleasant side effect: the elevon power changes with Mach only, not with Mach *and*
  dynamic pressure. Why 3.5 kPa and not something else is a guidance question (25.3).
- **The Dutch roll** stays weakly damped (damping about 0.01 at Mach 2.5 and 2.5 kPa). The weathervane stability
  Cnβ, though, is positive everywhere in the onboard tables. The waverider has none of the HL-20's
  directional-stability hole above Mach 2 (15.5, lesson 1), and so needs no α floor for it.

### 25.2 One law for the whole envelope: margins along TAEM

![Linear analysis along TAEM](../docs/waverider_taem_control.png)

*Left: the plant along the reference (pitch pole and elevon power). Middle: loop-at-a-time phase margins of the
three axes and the pitch delay margin; crosses: the pitch phase margin without the floor on the elevon power.
Right: the largest angle-of-attack disturbance the pitch loop recovers from, with 60°/s and 30°/s actuators.*

The pitch law is chapter 24's, unchanged in structure: pitch-rate PI, α feedback that cancels the onboard model's
pitch stiffness, and a command model. Because every gain is divided by the onboard elevon power, the loop seen at
the elevon command is nearly the same at every point:

| Mach | Pitch phase margin | Crossover | Delay margin | Gain margin (lower / upper) | Roll phase margin | Disturbance recovered (60°/s) |
|---|---|---|---|---|---|---|
| 2.8 | 57° | 11.3 rad/s | 89 ms | −15.2 / +21.1 dB | 40° | 14.7° |
| 2.5 | 53° | 15.1 rad/s | 61 ms | −14.4 / +18.0 dB | 41° | 14.5° |
| 2.2 | 52° | 15.1 rad/s | 60 ms | −12.1 / +17.7 dB | 47° | 16.5° |
| 2.0 | 52° | 14.4 rad/s | 63 ms | −11.1 / +18.1 dB | 48° | 15.4° |
| 1.4 | 49° | 14.4 rad/s | 60 ms | −10.4 / +17.5 dB | 52° | 8.4° |
| 1.0 | 50° | 14.0 rad/s | 62 ms | −10.2 / +17.7 dB | 53° | 8.7° |
| 0.5 | 50° | 14.5 rad/s | 61 ms | −10.0 / +17.6 dB | 54° | 9.3° |

This is what gain scheduling by dynamic inversion buys: a 4:1 change in actuator effectiveness and a pole that moves
from 0 to 4.3 s⁻¹, and the phase margin stays at 49–57°. The delay margin of about 60 ms is set by the actuator
lag and the zero-order hold, not by the airframe.

Two things in the figure are not flat:

- **The recoverable disturbance halves below Mach 2.** This is the rate limit (24.2): where the airframe is
  unstable, an upset grows while the elevons are still slewing. Supersonic the airframe barely pushes back, so the
  same actuators recover from twice as much. With 30°/s actuators the margin falls to 4–5° through the transonic
  region. That is where the hardware requirement of chapter 24 comes from, again.
- **The roll margin was 40–41° above Mach 2.4**, below the usual 45°. It comes from the same weak elevons (they also
  roll the vehicle) and from the roll-yaw coupling of a flat vehicle. The flights of this chapter roll at most
  10°/s in TAEM and showed no sign of it. Chapter 26's entry, handing over with a heading error, did: one case
  crashed 5 s into TAEM (26.7). The roll gain is now scheduled on Mach (10 below Mach 2.0, 7 above 2.4), and the
  roll margin is 42–51° above Mach 2. The figure above shows the scheduled law.

**The floor on the elevon power.** At Mach 2.8 the first flights departed. Above Mach 2.5 the scheduled gains asked
for more elevon rate than the actuators have. They commanded 170°/s against a 60°/s limit, and the rate-limited
loop went into a growing pitch limit cycle that took roll with it. This is the HL-20's lesson 3 (15.5) again.
The answer is the same too: the software stops believing the surfaces are weaker than a floor (`mde_min`, 0.15 rad/s²
per degree). Below it the loop accepts a lower crossover (11.3 rad/s at Mach 2.8, against 15.8 without the floor)
rather than demand what the actuators cannot deliver. It costs nothing here, because at Mach 2.8 the airframe is
stable on its own: the crossover was only there to beat a pole that does not exist at that Mach. The floor
binds only above Mach 2.6 at 3.5 kPa. It leaves the approach and the subsonic TAEM untouched, since the elevon power
there is 0.19 rad/s² per degree or more.

A side change worth noting: the command model's lift slope (Zα) now comes from the onboard lift table instead of a
fixed value, because across TAEM it varies by a factor of three.

### 25.3 The reference, and why 3.5 kPa

The reference is computed on the ground (`lv/wr_taem.py`), as for the HL-20 (15.3). The vehicle glides from the TAEM
interface at constant dynamic pressure, with the angle of attack that gives the lift it needs and the speedbrake at
its nominal 15°. In the last 6 km of height the dynamic pressure ramps up to 7.4 kPa, the approach's 110 m/s
equivalent airspeed. The result, altitude and energy height h + V²/2g against range to go, is loaded into the
flight software as 16-point tables (I-loads).

The first reference flew at 2.5 kPa, as the HL-20's did. It looked efficient: α 7–9° supersonic, close to the best
lift-to-drag ratio. That was the problem. A TAEM reference must leave the vehicle a way to fly *further* than
planned when it is short of energy, and the only way is a better glide than the reference. A reference at max L/D
has none. The "25 km too far" case crashed short of the runway.

The fix is to measure the margin and choose the dynamic pressure for it. For each candidate, compare the reference's
range with the range of a maximum-L/D glide (α of best L/D at each Mach, speedbrake closed) from the same
interface:

| Reference dynamic pressure | TAEM interface | Reference range | Max-L/D glide | Margin |
|---|---|---|---|---|
| 2.5 kPa | 34.8 km | 154 km | 175 km | 21 km (13 %) |
| **3.5 kPa** | **32.5 km** | **138 km** | **165 km** | **27 km (20 %)** |
| 4.5 kPa | 30.9 km | 120 km | 158 km | 38 km (31 %) |

3.5 kPa gives the 20 % the HL-20's reference had. The waverider then flies TAEM faster than its best glide, at α
3.8–6° supersonic, and keeps the difference as a reserve. Higher would add margin but shorten the reach: the reach is
what the entry has to deliver, and a shorter one makes the entry's targeting harder.

### 25.4 The geometry and the lateral loops

![On the heading-alignment circle, in the CesiumJS viewer](../docs/cv_wr_hac.jpg)

*The waverider on the heading-alignment circle in the CesiumJS viewer (21.4): Mach 0.40 at 4 km, banked into the
turn over the salt lakes near Woomera. The yellow line behind is the path flown since the entry interface.*

The ground track is chapter 15's: fly to a tangent point of a 4 km heading-alignment circle (HAC), turn around it,
and leave it lined up with the runway 10 km out, 3.1 km up, on chapter 24's outer glideslope. The side of the circle
is chosen at the interface as the one whose range best matches the energy on board. Two control lessons came from
the circle:

- **Capturing the circle.** The HL-20's rule declared "on the circle" when the vehicle was within 15 % of the radius
  and flying within 0.5 rad of the circle's course. On the waverider's first flights that caught an ordinary
  tangent leg 2 km early, still crossing towards the centre at 28°, and the turn then cut 800 m inside the circle.
  The waverider uses 0.2 rad.
- **Holding the circle.** Around the circle, bank is commanded as the turn the circle needs at the current ground
  speed, atan(V²/(gR)), plus feedback on the radial error and its rate. The HL-20's gains gave a radial loop at
  0.03 rad/s, a 200 s period, longer than the turn itself. The error was never corrected, only carried round. The
  waverider's gains (1 × 10⁻³ rad/m, 0.016 rad/(m/s)) place it at 0.1 rad/s with damping 0.8. That is still far
  below the roll loop (about 6 rad/s), so the two loops stay separated.

Bank is limited to 45° and roll rate to 10°/s in TAEM. Turns are coordinated, with the yaw rate computed from bank
and speed, and the sideslip loop of chapter 24 keeps sideslip under 0.5° in every case but one.

### 25.5 Vertical guidance: from an altitude error to the elevons

The vertical guidance is a cascade. Each loop is slower than the one inside it:

```
 range to go --> reference altitude, slope --> sink-rate command --> path-angle command --> load factor --> angle of attack --> pitch-rate command --> pitch law (25.2)
                 (I-loads)                     (k_hh = 0.05 1/s)     (k_gt = 0.5 1/s,       (n = cos γ +     (onboard lift       (lift error +
                                                                      limited to 0.5 g)       V γ'/g)          table inverted)     α error)
```

- **Outer loop: altitude.** The sink rate commanded is the reference slope times the ground speed, plus 0.05 s⁻¹
  times the altitude error (a 20 s time constant). The correction is limited to ±40 m/s.
- **Path loop.** The path-angle error becomes a demanded rate of change of the flight-path angle, γ' = k_gt Δγ, and
  so a load factor n = cos γ + V γ'/g.
- **Angle of attack.** The load factor gives the lift coefficient, which the onboard lift table turns into an angle of
  attack. The pitch-rate command is the rate that turns the path at that lift, plus a term on the α error.

The lesson in this cascade is the **path loop's gain in g**. The demand V·k_gt·Δγ/g grows with speed. At 750 m/s,
k_gt = 0.5 s⁻¹ is 38 g per radian of path error, and the first supersonic flights pulled the elevons onto their stops
for a 2° path error. A loop with constant gain in path angle has a gain in load factor that scales with V. The fix
limits the demand to ±0.5 g. That is a rate limit on the path angle, which is ample far out (the path converges in
tens of seconds) and which TAEM can afford. The pitch-rate command is limited to 6°/s for the same reason.

Two guards ride on the sink-rate command: climb a little if the dynamic pressure exceeds 9 kPa, dive a little below
1.5 kPa (control authority). An α limiter keeps the angle of attack in 0–16°.

### 25.6 Energy management: three ways to fix an energy error

Energy height is E = h + V²/(2g): the height the vehicle would reach if it traded all its speed for altitude. The
flight software compares it with the reference energy for the range to go, corrected for the wind's effect on the
range through the air. It then acts in proportion to the error:

| Energy error | Action | Why |
|---|---|---|
| small (either sign) | speedbrake about its nominal 15°, 0.02° per metre of error | fine control, the speedbrake is fast and its range is ±15° around nominal |
| too much (> 1.5 km × range/40 km) | S-turn: turn away from the circle until the excess is gone | lengthen the path, as in 15.6 |
| too little (< −0.8 km × range/40 km) | maximum-L/D glide: speedbrake closed, α of best L/D | stretch the glide, using the 20 % margin (25.3) |
| still too little, inside 60 km | minimum entry point: move the circle 4 km closer | shorten the path, join the glideslope lower |

The thresholds grow with range to go, because far out an energy error can still be worked off.

Three lessons from the flights:

1. **When short of energy, keep the speed and accept being low.** The guidance tracks an altitude, and the
   vehicle's energy is altitude plus speed. Short of energy and tracking the reference altitude, the vehicle pulls
   up to it and pays with speed. The first "25 km too far" flight did this until it reached the 16° α limit at
   1.3 kPa. There it was on the back side of the drag curve, losing energy faster for every degree it pulled. The
   altitude target is now the reference altitude *minus the energy deficit*. With E = h + V²/2g, that holds the
   reference speed. Too much energy stays on the reference altitude, and the excess, which is speed, goes to the
   speedbrake.
2. **The threshold for the max-L/D glide was too high.** With a 15 % drag error the vehicle flew 1.2 km short all the
   way down, under the threshold (then 1.5 km). It stayed at the reference speed, at α 4° instead of the best-L/D
   5–6°, and the reference's final dive spent what was left. The threshold is now 0.8 km. The general point: an
   energy error that persists is a sign the plant differs from the reference. Waiting for it to grow before acting
   on it throws away range that cannot be recovered later.
3. **The minimum entry point** is the Shuttle's last resort, and the waverider has it too. When the energy is short by
   more than the max-L/D glide can make up (it beats the reference by about 20 % of the energy still to lose; the
   test counts on half of that), the circle's exit moves from 10 km to 6 km before the threshold. The vehicle then
   joins the 18° glideslope 1.3 km lower. The reference is still looked up as if the last leg were the nominal one,
   and both the energy and the altitude targets drop by the glideslope's 1.3 km. The decision is taken before the
   circle and latched: a guidance that changes its geometry back and forth is worse than either geometry. A first
   version lowered only the energy target, not the altitude. The vehicle then tracked an altitude 1.3 km too high,
   bled its speed to 46 m/s and crashed: the same trap as lesson 1, in another form.
4. **The max-L/D glide holds an angle of attack, not a path.** At the dynamic pressure of a low or fast interface,
   the best-L/D angle of attack gives more lift than weight, and the vehicle zooms. That is the phugoid, the slow
   exchange of speed and height, left to itself. The "2 km low" and "Mach 2.8" cases climbed until the dynamic
   pressure fell to 0.9 kPa and the angle of attack hit its 16° limit. The low-dynamic-pressure guard acted on the
   sink-rate command, which the max-L/D glide was ignoring. Now, below 1.5 kPa, the angle of attack is the lower
   of the best-L/D one and the one the path loop asks for, so the guard has the last word. The minimum dynamic
   pressure in those cases rose to 1.1–1.2 kPa, and the peak angle of attack fell from 16° to 13–14°.
   In control terms: a mode that opens an outer loop (the path) must keep the protections that loop carried.

### 25.7 Results

![The nominal TAEM](../docs/waverider_taem_nominal.png)

*The nominal descent. Top: ground track with the heading-alignment circle, and altitude and energy height against
range to go, with the I-loads (dashed). Bottom, against time from the interface: Mach and dynamic pressure; angle of
attack (commanded dotted) and bank; the three pitch effectors; the onboard elevon power and pitch stiffness the law
divides by.*

The nominal descent follows its reference to within 650 m of energy height. It takes 497 s to the circle and 520 s to
the hand-over, at 3.5–7.5 kPa and α 0.4–6.1°, with at most 22° of bank. The elevons stay within 3.6° of
neutral. Below the plots, the pitch effectors tell the trim story. Supersonic, the body flap sits at its −20° limit
to trim the airframe (chapter 23). Through Mach 1.3 it travels to about +8°, as the centre of pressure moves, and back towards 0° by the hand-over. The elevons
meanwhile stay within a few degrees of neutral, keeping their travel for control. The onboard model's
pitch stiffness M_α (red) grows from about −2 s⁻² (stable) at the interface to +20 s⁻² transonic and +37 s⁻² at the
hand-over. The law cancels it in every cycle. The hand-over to chapter 24's outer glideslope is 22 m off the
centreline and 17 m above the glideslope at 111 m/s, against a target of 110. Touchdown follows 437 m past the
threshold at 0.97 m/s of sink.

![Every TAEM case](../docs/waverider_taem_cases.png)

*Twenty-one cases: energy and interface errors (blue), approach direction (green), winds (purple), airframe errors
the onboard model does not know about (orange). Top right: the energy error against range to go, with the S-turn and
max-L/D thresholds (dashed). Bottom: height above the glideslope and equivalent airspeed at the hand-over, and the
touchdown sink rate.*

| Case | Energy actions | Peak energy error | Min q̄ | Peak α | Peak bank | Hand-over: height above glideslope, EAS | Touchdown sink | Stop |
|---|---|---|---|---|---|---|---|---|
| nominal | | 0.7 km | 3.5 kPa | 6.1° | 22° | +17 m, 111 m/s | 0.97 m/s | 1,010 m |
| 35 km too close | S-turn | 5.7 km | 2.2 kPa | 12.2° | 45° | +9 m, 110 m/s | 0.93 m/s | 1,009 m |
| 25 km too far | max L/D | 14.9 km | 1.3 kPa | 13.1° | 22° | −59 m, 110 m/s | 1.02 m/s | 1,012 m |
| 30 km too far | max L/D, MEP | 17.4 km | 1.3 kPa | 13.1° | 10° | +112 m, 75 m/s | 0.96 m/s | 1,050 m |
| 30 km too far, MEP disabled | max L/D | 17.4 km | 1.3 kPa | 13.1° | 10° | −304 m, 74 m/s | crashes short | |
| from the north-east (bearing 60°) | | 0.6 km | 3.5 kPa | 6.1° | 24° | +8 m, 110 m/s | 1.03 m/s | 1,009 m |
| from the south-west (bearing 240°) | | 0.7 km | 3.5 kPa | 6.1° | 23° | +13 m, 110 m/s | 1.03 m/s | 1,009 m |
| headwind 15 m/s | max L/D | 3.4 km | 2.1 kPa | 12.0° | 19° | +471 m, 114 m/s | 0.81 m/s | 751 m |
| tailwind 15 m/s | | 1.9 km | 3.5 kPa | 6.0° | 28° | −408 m, 115 m/s | 0.80 m/s | 1,544 m |
| crosswind 8 m/s | | 0.9 km | 3.5 kPa | 6.2° | 22° | +5 m, 111 m/s | 1.02 m/s | 1,016 m |
| headwind 10 + crosswind 8 m/s | max L/D | 2.8 km | 2.3 kPa | 12.1° | 20° | +351 m, 112 m/s | 0.92 m/s | 902 m |
| 2 km high | S-turn | 4.6 km | 2.4 kPa | 12.2° | 45° | +17 m, 111 m/s | 0.75 m/s | 1,010 m |
| 2 km low | max L/D | 6.8 km | 1.1 kPa | 13.0° | 22° | +17 m, 111 m/s | 0.98 m/s | 1,010 m |
| Mach 2.8 | max L/D | 7.6 km | 1.2 kPa | 14.0° | 24° | +9 m, 110 m/s | 0.88 m/s | 1,010 m |
| Mach 2.2 | max L/D | 7.6 km | 1.4 kPa | 13.0° | 22° | +17 m, 111 m/s | 0.95 m/s | 1,010 m |
| airframe 1.5 × as unstable | | 0.7 km | 3.5 kPa | 6.0° | 22° | +8 m, 111 m/s | 0.82 m/s | 1,003 m |
| pitching moment +0.005 | | 0.6 km | 3.4 kPa | 5.7° | 22° | +42 m, 111 m/s | 0.92 m/s | 1,020 m |
| pitching moment −0.005 | | 0.6 km | 3.5 kPa | 6.5° | 22° | −7 m, 110 m/s | 1.08 m/s | 995 m |
| lift 10 % low | | 0.7 km | 3.6 kPa | 6.5° | 21° | −17 m, 109 m/s | 1.61 m/s | 960 m |
| drag 15 % high | max L/D | 4.0 km | 1.7 kPa | 12.1° | 21° | −164 m, 107 m/s | 2.23 m/s | 851 m |
| drag 15 % low | | 1.8 km | 3.6 kPa | 5.4° | 25° | +20 m, 119 m/s | 0.87 m/s | 1,186 m |

(Peak energy errors far out are large by design: the thresholds grow with range to go. The stop is measured from the
threshold, on a 2.5 km runway.)

Twenty of the twenty-one cases land. The one that does not is the comparison case with the minimum entry point
switched off. What the cases say, from a control point of view:

- **The pitch law needed nothing new across the envelope.** The largest elevon deflection was 19° (the north-east
  approach), and most cases stay under 10°. The airframe errors that mattered on the
  approach, 1.5 times the instability and pitching-moment offsets, barely show in TAEM. The integrator takes the
  offset, and the α feedback cancels the stiffness the model predicts. The one place the law was in trouble, Mach
  2.8, was an actuator-rate problem, and the floor on the elevon power fixed it (25.2).
- **The energy cases exercise each mode.** S-turns take the excess in "35 km too close" and "2 km high", at the
  45° bank limit. Max-L/D glides recover the deficits of 25 km too far, the slow and fast interfaces, a 15 m/s
  headwind and 15 % more drag. At 30 km too far even the glide cannot. The minimum entry point lands it, by asking for a glideslope
  1.3 km lower. Without it, the same descent reaches the glideslope 304 m low at 74 m/s and does not make the runway.
- **Energy errors carried into the approach cost touchdown margin, not control.** Drag 15 % high hands over 164 m
  low and lands at 2.2 m/s of sink, the hardest touchdown, still under a typical 3 m/s gear limit. The same error
  cost 2.0 m/s in chapter 24's approach alone. Lift 10 % low lands at 1.6 m/s. The winds hand over high (headwind)
  or low (tailwind) by 400–470 m. Chapter 24's glideslope capture absorbs that, and the touchdowns are among the
  softest.
- **The max-L/D glide arrives slow.** In the 30 km case the vehicle reaches the glideslope at 75 m/s instead of 110.
  It flew the best-L/D speed to the end, because that is what stretches the glide. Chapter 24's approach trades
  the excess height for speed on the 18° glideslope. It is the one case where the hand-over speed is far from
  the target, and it still lands normally.

### 25.8 What is assumed, and what comes next

- **Truth navigation**, as in chapter 24. TAEM adds air data at Mach 2.5 to the sensor list: α, β and dynamic
  pressure feed the scheduling, the guidance and the wind estimate.
- **A steady wind, no turbulence**, constant with height. Real winds aloft at 20–30 km reach 50 m/s or more and
  change with height. The wind estimate (ground velocity minus air velocity, filtered over 10 s) would see that.
  Whether the energy margins hold is a question for a wind-profile study.
- **The reference is fixed at 3.5 kPa from Mach 2.5.** The interface state is chapter 24's landing mass and CG; the
  entry will hand over a slightly different vehicle (propellant used for attitude control in the entry).
- **The roll margin above Mach 2.4 was 40–41°** (25.2). Since chapter 26 the roll gain is scheduled on Mach, and
  the margin is 42° at Mach 2.8 and 48–51° from Mach 2.5 to 2.0 (26.7).
- **A bug found on the way.** The waverider's standard atmosphere in `lv/wr_vehicle.py` was isothermal above 11 km,
  which is correct only up to 20 km. Above that the real atmosphere warms. The density was off by up to 1.4 %
  (at 25 km). It now follows the US 1976 atmosphere to 47 km, unchanged below 20 km, so chapter 24's results are not
  affected.

Next for the waverider: the entry, from orbit to the TAEM interface, where the vehicle's hypersonic design point and
the onboard model's tables meet the HL-20's drag-tracking guidance. Chapter 26 flies it.

```
./build.sh                                              # builds build/mil/libwr_alg.so (with fsw/taem_geo.c)
python3 lv/wr_control.py --taem                         # the linear analysis along TAEM and docs/waverider_taem_control.png
PYTHONPATH=.pylib python3 lv/wr_taem.py                 # one TAEM descent and landing (options: --bearing, --dr, --dh, --dm,
                                                        #   --wind-head, --wind-cross, --q-taem, --ref-only, --set k=v)
PYTHONPATH=.pylib python3 lv/wr_taem_campaign.py        # the campaign and the chapter's figures
```

---

*[Contents](../README.md#contents) · [← 24. Flying an unstable airframe: the waverider's approach and landing (step 20)](24-flying-an-unstable-airframe-the-waveriders.md) · [26. Bringing the waverider in from orbit: hypersonic entry (step 22) →](26-bringing-the-waverider-in-from-orbit.md)*
