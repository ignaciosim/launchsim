*launchsim · [Contents](../README.md#contents) · [← 7. The simulation harness](07-the-simulation-harness.md) · [9. Things that went wrong along the way (and what they teach) →](09-things-that-went-wrong-along-the.md)*

## 8. Results of the reference mission

### 8.1 Timeline

Defaults: 500 km, 97.4°, from Mahia. About 40 s of computing (90 s with `--coast 5800`).

| T+ (s) | Event | Altitude | Inertial speed | Notes |
|---|---|---|---|---|
| 0 | Ignition, release | 0 | 361 m/s | The pad's own speed from the Earth's rotation |
| 8 | Pitch kick starts | 0.3 km | | |
| 16 | Gravity turn | 0.7 km | 369 m/s | 83 m/s relative to the air |
| 45–64 | Max-q throttle bucket | 5.5–11.5 km | | Down to 86 % throttle at T+54 s |
| 60 | Max q, 30.4 kPa | 10.0 km | | α·q 17 deg·kPa at most (35.6 kPa at T+62 s without the limiter) |
| 135 | Blend toward stage 2 begins | 57 km | 2.00 km/s | q = 1 kPa |
| 138–154 | Acceleration cap, 4.5 g | 60–77 km | | Throttle from 100 % down to 80 % |
| 154 | Stage-1 cutoff | 77 km | 2.75 km/s | Pitch 19°, 106 km downrange |
| 155 / 157 | Stage-1 separation / stage-2 ignition | 81 km | | Within 1° of the first PEG command |
| 184 | Fairing jettison | 110 km | | |
| 422–432 | Acceleration cap, 4.5 g | | | Throttle down to 87 % |
| 432 | Stage-2 cutoff | 213 km geodetic (200 km radius) | 7.86 km/s | Transfer orbit 200 x 487 km (aimed low for J2), 45.5 kg propellant left, 1294 km downrange |
| 433 | Kick-stage separation, coast | | | 44 min |
| 3076–3202 | Kick burn, 126 s | ≈513 km geodetic | 7.52 → 7.61 km/s | 6 kg of 20 kg propellant used |
| 3202 | Orbit | | | **497.9 x 503.1 km, 97.393°** |

The geodetic altitude in the plot (≈213 km at stage-2 cutoff) is higher than the orbit altitude (200 km). At about
50°S the ellipsoid surface lies ~13 km closer to the Earth's centre than the equatorial radius used for orbit
altitudes.

### 8.2 Accuracy

- **Inclination:** 97.393° against 97.40° (0.007°).
- **Orbit shape:** right after the burn the osculating orbit is 497.9 x 503.1 km (eccentricity 0.0004).
- **Over the following orbit** (`--coast 5800`): the altitude (radius − 6378 km) ranges 502.7–518.0 km, and the
  osculating semi-major axis 495.6–514.5 km, **mean 505.0 km**.
  - The ripple is J2 acting on a circular polar orbit, not eccentricity left by the guidance.
  - The ~5 km offset of the mean comes from circularizing the osculating orbit. Targeting mean elements would remove
    it.
- **Control:**
  - gimbal under 0.35° throughout (0.75° in step 3, mostly the PEG-start slew);
  - attitude error under 1° in steady flight, 1.7° at most during the blend;
  - stage 2 starts within 1° of its command (step 3: a 23° step, flown over ~5 s at 5°/s). Since step 5 the
    "thrust OK" hold (6.7) adds about 0.3 s of attitude hold at ignition, and the figure is 1.6–1.9°;
  - a 4.6° step at kick ignition (unchanged: the coast's pre-alignment, 5.2).

### 8.3 Earlier results that shaped the design

| Run | Result | Lesson |
|---|---|---|
| Stage 2 straight to 500 km, payload 250 kg, kick 2.5° | Propellant ran out; perigee deep inside the Earth | The vehicle cannot do 500 km without a kick stage (energy: needs ~29 MJ/kg, has ~28) |
| Kick angle sweep 2.5–7° (500 km) | Stage-1 cutoff from 98 km/44° (2.5°) to 52 km/11° (7°); max q 33 → 42 kPa | Flatter is better for orbit energy but costs structural load. 4° chosen |
| 250 km circular, no kick stage | 248.6 x 250.7 km, 97.394°, 7 kg left (payload 250 kg) | First closed-loop orbit |
| Kick stage without the J2 correction | Circular at 518 km | J2 shifts the apogee by ~18 km over the coast. Hence the on-board prediction |
| 250 km, no kick stage, current vehicle (`--peri 0`) | 249.3 x 251.1 km, 42 kg left | Still works; more margin, as the payload is lighter |

### 8.4 Step 4: what each change did

Each run is the reference mission with one feature or a combination switched on (`--set`). "Propellant left" is
stage 2's at separation: the performance margin.

| Run | Max q | Peak acceleration | Attitude error at stage-2 start | Stage-2 propellant left | Final orbit |
|---|---|---|---|---|---|
| Step 3 behaviour (`g_max=0 q_max=0 q_blend=0`) | 35.6 kPa | 5.64 g | 23.2° | 35.9 kg | 499.9 x 502.9 km |
| Acceleration cap only | 35.6 kPa | 4.50 g | 22.2° | 35.9 kg | 500.2 x 503.1 km |
| Max-q limiter only | 30.9 kPa | 5.64 g | 7.7° | 45.7 kg | 500.2 x 503.2 km |
| Blend only | 35.6 kPa | 5.64 g | 0.3° | 40.5 kg | 498.6 x 501.5 km |
| **All (defaults)** | **30.4 kPa** | **4.50 g** | **1.0°** | **45.5 kg** | **497.9 x 503.1 km** |

The max-q and blend runs above used the earlier limiter gain of 4 and no blend ramp. The defaults row is the final
setting.

Reading the table:
- **The acceleration cap costs nothing measurable here.** The cap engages only in the last ~15 s of each stage, where
  the vehicle is fast and nearly horizontal, so the extra burn time costs little against gravity.
- **The max-q limiter leaves 10 kg *more* propellant.** As explained in 3.10, it makes the gravity turn flatter.
  That is also why stage 2's first command is closer to the stage-1 attitude (7.7° instead of 23°).
- **The blend saves about 5 kg** and removes the hand-over transient. A slew at ignition spends thrust in directions
  that don't help.
- The final orbits differ by 1–2 km. That is the scatter of the kick-stage circularization (osculating elements
  plus J2), not the ascent.

**An impossible target** (`--alt 500 --peri 0`: stage 2 straight to 500 km circular without the kick stage):

| | Step 3 | Step 4 |
|---|---|---|
| Stage-2 guidance | Burn-time estimate collapses; attitude errors over 100°; the vehicle pitches tens of degrees off the flight path | Flag raised from the first cycle; nominal-shaped steering; attitude under 6.5° |
| Cutoff | Erratic | At the 10 kg reserve |
| Result | Suborbital | Suborbital (605 km apogee): the honest answer, flown sanely |

The same check on a feasible direct insertion (`--alt 250 --peri 0`) gives 247.7 x 250.3 km with 42 kg left.

---

### 8.5 Step 5: navigation accuracy

A campaign of 20 flights, with step 5's single IMU and single tracker (since step 6, `--imus 1 --trackers 1`):
two IMU grades × {IMU only, IMU + star tracker} × 5 random draws (`--seed 1..5`: unit
errors, alignment, mountings, noise). The reference mission throughout, coast mode on. "Inclination error" is
against the 97.393° that the same guidance reaches on truth. The navigation errors are estimate − truth.

| | Nav-grade, IMU only | Nav-grade, + star tracker | Tactical, IMU only | Tactical, + star tracker |
|---|---|---|---|---|
| Attitude error at stage-2 cutoff, mean / worst | 95″ / 163″ | 29″ / 65″ | 737″ / 1193″ | 34″ / 58″ |
| Velocity error at stage-2 cutoff | 3.8 / 6.0 m/s | 1.5 / 2.5 m/s | 19 / 32 m/s | 4.4 / 7.4 m/s |
| Position error at stage-2 cutoff | 0.7 / 1.1 km | 0.3 / 0.4 km | 2.8 / 4.6 km | 1.0 / 1.5 km |
| **Inclination error** | 0.019° / 0.033° | **0.004° / 0.007°** | 0.064° / 0.105° | **0.007° / 0.010°** |
| Transfer-orbit apogee (aim 487 km) | 481.8–488.9 km | 481.4–487.1 km | 472.0–502.6 km | 460.2–500.7 km |
| Final orbit, perigee / apogee range | 496.6–500.7 / 500.1–504.3 km | 496.7–498.6 / 500.2–503.4 km | 468.8–503.3 / 501.9–518.1 km | 474.7–503.4 / 497.8–516.4 km |

No fix was rejected in any flight, and no re-acquisition was needed. Each stellar flight used about 15 400 fixes.

What the table teaches:
- **The star tracker fixes the attitude, and with it the orbit plane.** Inclination error falls 5× with the
  navigation-grade IMU and 9× with the tactical one. With star fixes, the cheap IMU reaches a better plane than the
  expensive one alone. The pad azimuth error (0.05–0.1°) is removed at the first fix, and so is the gyro drift.
- **The attitude floor is the mounting knowledge, not the tracker.** Stellar attitude errors are 30–60″, not the
  tracker's 5″. The filter converges to the tracker's view of the body, and that view is off by the tracker's
  20″-per-axis mounting error. On real vehicles this is why the tracker and the IMU share a rigid, carefully
  aligned bracket.
- **It also trims the velocity error, through the boost correlation:** from 3.8 to 1.5 m/s for navigation grade,
  and 19 to 4.4 m/s for tactical. What remains is mostly accelerometer error (bias, and scale factor × the
  7.5 km/s gained), which star fixes cannot observe.
- **So stellar-inertial does not fix the orbit's energy.** With the tactical IMU, the transfer-orbit apogee still
  scatters by ±20 km and the final orbit by ±25 km. Fixing that needs a position and velocity measurement: GNSS
  on today's launchers, or a much better accelerometer.
- **Coasting magnifies velocity errors into position errors.** At kick ignition, 44 minutes later, the position
  error is 7–15 km (navigation grade) even with coast mode on. That is mostly *along-track*: the vehicle is a little
  ahead of or behind where the navigation thinks, on almost the same orbit. Kepler's laws turn a small velocity
  error into a growing phase error. Orbit-shape errors matter far more for the circularization, and they stay
  small, as the final orbits show.

With one draw, coast mode made a large difference (seed 1, stellar):

| | Kick-ignition navigation error |
|---|---|
| Accelerometers integrated through the coast (`nav_coast=0`) | 1751 m, 2.46 m/s |
| Coast mode (default) | 271 m, 0.26 m/s |

### 8.6 Step 6: the fault campaign

Each flight is the reference mission (stellar navigation, navigation-grade IMUs, seed 1) with one or two faults
injected. IMU faults start at T+100 s, in the middle of the stage-1 boost, where an IMU fault hurts most. Tracker
faults start at T+600 s, in the coast.

| Fault (`--fault`) | FDIR events | Nav error at kick ignition | Final orbit, inclination |
|---|---|---|---|
| None (reference) | none | 326 m, 0.42 m/s | 499.2 × 501.5 km, 97.391° |
| IMU 1 dead (`imu1:dead@100`) | `IMU_INVALID` at T+100.5 s | 993 m, 1.21 m/s | 499.5 × 501.3 km, 97.391° |
| IMU 1 stuck (`stuck`) | `IMU_ISOLATED` at T+101.0 s (vote) | 1235 m, 1.50 m/s | 499.7 × 501.4 km, 97.391° |
| IMU 1 outputs zero (`zero`) | `IMU_ISOLATED` at T+101.0 s | 1336 m, 1.62 m/s | 499.7 × 501.3 km, 97.391° |
| Gyro bias +100°/h (`bias_g=100`) | `IMU_ISOLATED` at T+101.0 s | 1096 m, 1.33 m/s | 499.5 × 501.3 km, 97.391° |
| Gyro bias +10°/h (`bias_g=10`) | `IMU_SOFT` at T+120 s (long window) | 981 m, 1.20 m/s | 499.5 × 501.3 km, 97.391° |
| Gyro bias +2°/h (`bias_g=2`) | none: below both thresholds | 352 m, 0.49 m/s | 499.2 × 501.4 km, 97.391° |
| Gyro drift 0.2°/h per s (`drift_g=0.2`) | `IMU_SOFT` at T+130 s | 911 m, 1.12 m/s | 499.4 × 501.3 km, 97.391° |
| Accelerometer bias 10 mg (`bias_a=10`) | `IMU_ISOLATED` at T+101.0 s | 1116 m, 1.35 m/s | 499.5 × 501.3 km, 97.392° |
| Accelerometer bias 1 mg (`bias_a=1`) | `IMU_SOFT` at T+180 s | 2131 m, 2.45 m/s | 499.8 × 501.5 km, 97.392° |
| Noise × 30 (`noise=30`) | `IMU_ISOLATED` at T+302 s | 502 m, 0.53 m/s | 499.2 × 501.4 km, 97.392° |
| IMU 0 dead, then IMU 1 gyro +100°/h at T+200 s | `IMU_INVALID`; `IMU_DISAGREE` + `NAV_DEGRADED` at T+201 s | 5515 m, 5.79 m/s | 499.6 × 504.1 km, 97.388° |
| Tracker A stale (`st0:stale@600`) | `ST_STALE`, `ST_ISOLATED` at T+605 s | 350 m, 0.46 m/s | 499.2 × 501.5 km, 97.391° |
| Tracker A off by 0.2° (`st0:bad@600=0.2`) | `ST_SUSPECT` at T+605 s (B blinded); `ST_XCHECK`, `ST_ISOLATED` A at T+927 s | 338 m, 0.43 m/s | 499.2 × 501.5 km, 97.391° |
| Same, `--set st_hold=60` | `NAV_REACQ` from A at T+665 s; `ST_XCHECK` isolates **B** at T+875 s | 997 m, attitude **0.20°** off | 499.3 × 501.6 km, 97.391° |
| One tracker only, off by 0.2° (`--trackers 1`) | `NAV_REACQ` at T+605 s | 894 m, attitude **0.20°** off | 499.2 × 501.6 km, 97.391° |
| IMU only (`--nav inertial`), no fault | none | 1708 m, 4.23 m/s | 499.5 × 501.0 km, 97.414° |
| IMU only, gyro bias +10°/h | `IMU_SOFT` at T+120 s | 2862 m, 5.24 m/s | 499.8 × 501.0 km, 97.416° |

What the table teaches:
- **Every single IMU fault was handled, and the orbit didn't notice.** Hard faults were isolated within a
  second, soft ones within 20–80 s. Thanks to mid-value selection, the failed unit never reached the navigation,
  even before isolation: the final orbits agree with the reference to 0.6 km and 0.001°. The navigation error at kick ignition grows
  from 0.3 to 1–2 km. That is the price of two IMUs instead of three for the rest of the flight (less averaging),
  and of the bias uncertainty reopened at reconfiguration.
- **The 2°/h fault was never detected, and didn't need to be.** It sits below what the vote can separate from the
  units' normal differences. Mid-value selection kept it out anyway, and the star fixes would have estimated it. A
  fault below the detection threshold must be one the system can fly with: that is how the thresholds are judged.
- **Noise is the hardest fault to see.** Thirty times the noise took 200 s to be voted out, because noise
  averages down over a window while biases add up.
- **Two IMUs left, then a second fault: degraded, not lost.** The disagreement was detected at once but could not
  be pinned on either unit. Navigation treated the blended bias as unknown, and the star fixes estimated it: no fix
  was rejected, and the orbit is 4 km off in apogee instead of being lost. In step 6's first version, without
  degraded mode, the same case rejected 19 972 fixes and re-acquired 389 times.
- **A bad tracker with no second opinion is caught by waiting.** Tracker A failed while B was blinded by the
  Earth. FDIR saw A rejected but had no way to tell "A is wrong" from "navigation is wrong". It kept rejecting A
  and coasted on the gyros for five minutes, until B came back. The tracker-to-tracker check then showed A's
  residual differing from B's, and A was isolated.
- **Impatience turns one fault into two.** With a 60 s wait, FDIR re-acquired its attitude from the bad tracker.
  When B came back, B now disagreed with a navigation that followed A, and the check isolated the *good* tracker.
  The 0.2° error stayed for the rest of the flight. This cascade is a classic FDIR failure mode: a recovery action
  taken on too little evidence corrupts the reference that later decisions use.
- **One tracker is a single string.** With only one, FDIR can't tell a tracker fault from a navigation fault, and
  trusts the tracker. A 0.2° tracker fault becomes a 0.2° navigation error. It happened in the coast, so the orbit
  survived. During a burn it would not.
- **IMU only, a soft fault costs nothing extra.** With three IMUs and no tracker, the 10°/h fault ends at
  97.416° against 97.414° without it. The inclination error itself is the IMU-only accuracy of step 5.

### 8.7 Step 7: the jet campaign

Stellar navigation, three IMUs, two trackers, FDIR on. Each run injects one jet fault (`--fault`). Orbits are read
60 s after kick cutoff (later, J2 makes the osculating perigee swing by several km, the same in every run).

| Case | Fault | Detected | Attitude transient | Jet propellant (A cold gas / B hydrazine) | Orbit |
|---|---|---|---|---|---|
| Nominal | — | No events | — | 0.091 / 0.030 kg | 499.2 × 501.5 km, 97.391° |
| `b1_open` | jetB1 stuck open in the coast, T+1000 s | `JET_OPEN` B1, pod latch closed, after 0.9 s | 1.0°, roll rate 4°/s | 0.091 / 0.081 kg | same |
| `b3_closed` | jetB3 failed closed in the coast, T+1000 s | `JET_CLOSED` B3 at T+3023 s, in the pre-burn slew | none until the slew | 0.091 / 0.036 kg | same |
| `b5_open_circ` | jetB5 stuck open in the kick burn, T+3120 s | `JET_OPEN` B5, latch closed, after 0.8 s | 0.7°, roll rate 4°/s | 0.091 / 0.038 kg | same |
| `a1_open` | jetA1 stuck open in the stage-2 burn, T+200 s | Search: first pod, after 2.1 s | 0.2°, roll rate 2.3°/s | 0.172 / 0.030 kg | same |
| `a6_open` | jetA6 stuck open in the stage-2 burn, T+300 s | Search: third pod, after 3.8 s | 0.2°, roll rate 2.2°/s | 0.250 / 0.030 kg | same |
| `a1_closed` | jetA1 failed closed in the stage-2 burn, T+200 s | Not detected (not covered, 6.14) | 0.1° | 0.086 / 0.030 kg | same |

The nominal flight's navigation errors match step 6's (0.34 km and 0.45 m/s at kick ignition): integrating the
accelerometers in jet frames costs nothing.

What the table teaches:
- **The jets cost little, and the design budget holds.** The whole flight uses 62 N·s from set A and 64 N·s from set
  B, close to the 80 N·s estimated in 4.5 from the ideal moments. The kick set fires 1 100 pulses, nearly all of
  them the coast's limit cycle.
- **A stuck-open jet is loud and quick to find.** It makes several times the detection threshold, so the residual
  names it within a second. The pod's healthy jet goes with it, and the stage flies on three pods. That costs
  propellant: after B1's pod closed, the rest of the coast used 2.7 times as much, because every correction now
  drags along side moments that other jets cancel.
- **A failed-closed jet is quiet until it is needed.** For 2 000 s of coast the other jets did B3's job without
  anyone noticing. The first real demand, the 9° slew before kick ignition, exposed it in 3 s. Real systems test
  for this on purpose, with a short firing check of every jet before the phases that need them.
- **The isolation search trades a few seconds for certainty.** Stage 2's roll residual could only say "one of
  four". Testing pods one at a time found the jet in 1–4 s, while the attitude loop held the stage to 0.2°. Without
  FDIR, the same stuck jet burns 10.5 kg of cold gas fighting itself until stage-2 cutoff: the harness has no tank
  limit, but a real tank would be empty long before.
- **Some faults are accepted, on purpose.** A stage-2 jet that fails closed costs roll authority the other pairs
  have in plenty: undetected, and harmless.

### 8.8 Step 8: bending and slosh

Every run flies the full mission with `--struct both` unless noted (truth navigation unless noted; orbits read 60 s
after kick cutoff). "Nose" and "IMU" are the peak bending deflection at the nose and the peak flex rate the gyros
see; slosh is the peak amplitude of the sloshing mass, S1 LOX / S1 kerosene / S2 LOX / S2 kerosene.

| Case | Stack | Filter | Max gimbal | Nose / IMU | Slosh peaks | Orbit |
|---|---|---|---|---|---|---|
| Rigid, stellar navigation | — | 9 Hz low-pass | 0.32° | — | — | 499.4 × 501.7 km, 97.391° |
| **Flexible, stellar navigation** | EI 1.4·10⁸ | 9 Hz low-pass | 0.32° | 0.3 mm / 0.11°/s | 98 / 104 / 9 / 17 mm | 499.3 × 501.6 km, 97.391° |
| No filter | nominal | none | 1.43° | **9.3 mm / 7.7°/s** | 91 / 135 / 104 / 66 mm | 499.2 × 502.1 km |
| Low-pass, soft stack | EI −25 % (mode 1 at 5.5 Hz) | 9 Hz low-pass | 0.38° | 0.4 mm / 0.12°/s | 87 / 104 / 8 / 15 mm | 499.3 × 502.3 km |
| Low-pass, stiff stack | EI +30 % (7.2 Hz) | 9 Hz low-pass | 0.37° | 0.2 mm / 0.07°/s | 88 / 104 / 8 / 15 mm | 499.4 × 502.3 km |
| Mode-2 notch, soft stack | EI −25 % | notch tuned on the nominal model | 0.80° | **12.2 mm / 9.2°/s** | 78 / 98 / 24 / 14 mm | 499.8 × 502.8 km |
| No slosh damping | nominal | 9 Hz low-pass | 0.37° | 0.3 mm / 0.11°/s | 91 / 109 / 11 / 21 mm | 499.4 × 502.3 km |
| Baffled tanks (ζ 0.03) | nominal | 9 Hz low-pass | 0.37° | 0.3 mm / 0.11°/s | 74 / 81 / 4 / 9 mm | 499.4 × 502.3 km |

Shorter runs (stage 1 only, to T+160 s), to place the filter corner:

| Filter | Result |
|---|---|
| Low-pass 9 Hz or 4 Hz | Stable: nose 0.3 mm |
| Low-pass 2 Hz, rigid vehicle | Stable: the rigid loop alone tolerates its 16° of lag |
| Low-pass 2 Hz, bending only | Stable |
| Low-pass 2 Hz, slosh only | **Slosh unstable**: the gimbal saturates at 6°, 19° attitude error, slosh "amplitudes" of metres |
| Notches on modes 1 and 2 (lift-off tuning), nominal stack | Stable: nose 0.3 mm |
| Notches on modes 1 and 2, soft stack | Unstable: nose 10 mm |

![The bending instability](../docs/struct_flex_instability.png)

*The first 25 s without and with the filter (sampled every 4 ms). Without it, the flex rate at the gyros grows from
T+3 s and settles into a limit cycle at about 6°/s within 10 s. With it, nothing is visible at this scale.*

What the tables teach:
- **Bending and slosh barely change the trajectory.** The orbit stays within 0.6 km in every case, and navigation
  is unaffected: stellar navigation used 27 118 star fixes, rejected none, and ended with the same errors as on
  the rigid vehicle (0.32 km and 0.46 m/s at orbit). Their importance is all in the control loop and the
  structure.
- **An unfiltered loop shakes the vehicle.** The second mode, at 19 Hz, entered a limit cycle within 10 s of
  lift-off and stayed in it until about T+90 s, when the mode's rising frequency took it out of reach. Nothing in the trajectory shows it, so it would go unnoticed in
  a rigid-body simulation and appear only in flight, which is why real programmes study it early.
- **The low-pass is robust; the notches are not.** With the stack 25 % softer than predicted, the mode-2 notch alone
  let the mode run (12 mm at the nose), and the mode 1 + mode 2 pair let it reach 10 mm. The 9 Hz low-pass held with
  the stack softer or stiffer. Notches are the right tool once ground vibration tests have measured the
  frequencies, and they keep more phase margin.
- **The filter corner sits in a window.** Above it is bending (6 Hz and up). Below it, a 2 Hz corner put enough lag
  on the 1–2 Hz slosh modes to destabilize them, though not the rigid vehicle. Where that window is narrow (long,
  thin vehicles: low bending frequencies; big tanks: high slosh mass), designers add phase-stabilized notches,
  baffles, or blend rate gyros at two stations, chosen so that a mode's slope cancels between them.
- **Slosh is moderate here, and baffles help.** Peaks of 80–100 mm appear in the last seconds of stage 1 (T+150–153 s),
  when the tanks are nearly empty, most of what is left sloshes, and the throttle changes. Baffles (ζ 0.03) cut them by about 20 % in stage
  1 and by half in stage 2; with no damping at all, they grew only slightly.
- **The linear slosh model has limits.** Above about a third of the tank radius, real slosh breaks into swirl and
  wave breaking. The harness warns when a run goes there; the 2 Hz case went far beyond it, a sign of instability,
  not a prediction of metre-high waves.

---

*[Contents](../README.md#contents) · [← 7. The simulation harness](07-the-simulation-harness.md) · [9. Things that went wrong along the way (and what they teach) →](09-things-that-went-wrong-along-the.md)*
