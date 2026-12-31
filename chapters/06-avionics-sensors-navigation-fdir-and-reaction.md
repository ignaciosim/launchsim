*launchsim · [Contents](../README.md#contents) · [← 5. The flight software](05-the-flight-software.md) · [7. The simulation harness →](07-the-simulation-harness.md)*

## 6. Avionics: sensors, navigation, FDIR and reaction jets

Up to step 4, the flight software read the simulator's true position, velocity and attitude. A real launcher has
no such thing. It knows where it is only through its sensors, and everything it does (guidance, control,
sequencing) runs on an *estimate*. Step 5 replaces truth with a realistic avionics chain. The aim is a didactic
sandbox: each unit behaves as a real one does, and the flight software does what real flight software must do with
it.

### 6.1 Inertial navigation in one page

An **inertial measurement unit (IMU)** has three gyros and three accelerometers, fixed to the vehicle
("strapdown").
- **Gyros** measure the rotation rate relative to inertial space. Integrating them keeps track of attitude.
- **Accelerometers** measure **specific force**: everything that pushes on the vehicle (thrust, drag, the pad's
  reaction), but *not* gravity. An accelerometer in free fall reads zero; one standing on the pad reads +1 g
  upward. So the navigation adds gravity from a model, then integrates twice: specific force + gravity →
  velocity → position.

Each step amplifies the sensors' errors:
- A **gyro bias** of 0.01°/h (navigation grade) tilts the computed attitude by 0.003° in 20 minutes.
- An **accelerometer bias** of 30 µg (about 0.0003 m/s²) is 0.8 m/s of velocity error after 45 minutes.
- An **attitude error** φ turns into a velocity error while thrusting, at the rate `f × φ`. At 4 g, 0.01° of
  misalignment is 0.007 m/s² of acceleration pushed in the wrong direction.

**Alignment on the pad.** Before lift-off the navigation needs an initial attitude.
- *Tilt* comes from the accelerometers, which see gravity's direction (to about bias ÷ g, 30 µrad).
- *Azimuth* (which way is north) comes from **gyrocompassing**: the gyros sense the Earth's rotation, whose
  horizontal component points north. Its accuracy is limited to gyro bias ÷ (Earth rate × cos latitude). At Mahia,
  that is 0.05° for a navigation-grade gyro. A cheaper "tactical" gyro (1°/h) can't gyrocompass at all, and the
  azimuth then comes from an optical transfer on the pad (theodolite to a mirror on the IMU).

**Why azimuth matters to a launcher.** An azimuth error rotates the whole computed frame about the vertical. The
vehicle then steers the orbit plane by that angle, and the inclination is off by about the same amount. 0.05° is
already 50 times our inclination accuracy with perfect navigation.

### 6.2 Stellar-inertial navigation

A **star tracker** is a camera that matches the star pattern it sees against a catalogue. It returns its own
attitude relative to the stars (the J2000 frame), to a few arcseconds, with no drift. It cannot tell position or
velocity.

The trick that made it attractive for submarine-launched ballistic missiles, the SR-71 and launchers: during the
boost, the attitude error and the velocity error it causes grow *together* (`f × φ`). A navigation filter that
models this keeps track of how they are correlated. When the first star fix arrives after the boost, it measures
the attitude error, and through the correlation the filter also corrects much of the velocity error that the
misalignment caused. A missile launched from a submarine, whose initial azimuth is poor, recovers most of its
accuracy this way.

In our launcher:
- the tracker sits under the fairing, so the first fix comes at fairing jettison (T+184 s, 110 km);
- from then on it locks the attitude, including the pad azimuth error and the gyro drift;
- through the correlation, it trims the velocity error from the stage-1 boost.

**Is this how real launchers navigate?** Partly, and it is worth being clear about where launchsim sits.
- *Where stellar-inertial guidance really lives.* The classic user is the submarine-launched ballistic missile:
  a submarine knows its launch position and heading only roughly, so the missile corrects its navigation with a
  star sighting once it is above the atmosphere. The star sensor sits on the guidance system in the upper part of
  the missile, protected by the nose shroud during the boost, and takes its sightings after the shroud is gone.
  Some solid-propellant satellite launchers derived from missiles inherited that guidance. So do some upper stages
  and space tugs that coast for hours between burns, where a star fix resets the gyros' drift cheaply.
- *Where launchsim's tracker sits.* On the kick stage, under the fairing, with the first fix after fairing
  jettison: the same arrangement as the missile's. The kick stage is the part that reaches orbit and makes the
  long coast, and the fairing protects the optics during the climb through the atmosphere. Another arrangement
  seen on real designs is a tracker on a stage's outer wall behind a door that is ejected once the air is thin.
  For navigation the effect is the same: no fixes until the cover is gone.
- *What most orbital launchers do instead.* An IMU corrected by a satellite-navigation (GNSS) receiver, as on
  Electron, Falcon 9 and most modern vehicles. GNSS measures position and velocity, which a star tracker cannot,
  so it also removes the orbit-energy error that star fixes leave behind (section 8.5). Stellar-inertial matters
  where GNSS cannot be relied on: military use, jamming, or independence from another nation's satellites.
- *Why launchsim uses it anyway.* It is the richer teaching case. It shows the attitude/velocity correlation of
  the boost, time-tagged fixes, frames (J2000, precession, nutation), mounting knowledge and blinding by the Sun
  and the Earth. A realistic Electron-class set would be IMU + GNSS, with a tracker optional. Adding a GNSS
  receiver model is listed in section 10.

These remarks come from general knowledge of published launcher and missile designs, not from a survey of
specific vehicles; treat the examples as indicative.

### 6.3 The architecture as modelled

```
   devices (harness, lv/fly.py)        flight computer (C, fsw/), every 1/60 s frame
  ┌───────────────────────┐ counts  ┌───────────────┐ body Δθ, Δv ┌────────────┐ r, v, attitude, ┌──────────┐ throttle
  │ IMU (case frame)      ├────────►│ sensor        ├────────────►│ navigation ├───────────────►│ guidance,├──► gimbals
  │ star tracker (J2000)  ├────────►│ processing    ├────────────►│ (lv_nav)   │ rates, accel.   │ control, │   jets
  └───────────────────────┘ quat +  │ (lv_sp)       │ body att. + └────────────┘                 │ sequence │   events
                            status, │ mission data: │ time tag                                   │ (lv_gnc) │
                            time tag│ mountings,    │                                            └──────────┘
                                    │ pulse weights,│
                                    │ launch epoch  │
                                    └───────────────┘
```

![Avionics bay](../docs/sketch_avionics.png)

*The avionics bay, in the kick stage: the part of the vehicle that reaches orbit, which is where navigation has
to live. It shows the redundant set of step 6 (6.9). Three IMUs (blue) sit side by side on one plate, each drawn with its own case axes: x along the nose,
y and z opposite to the body's. Two star trackers (orange) look out from under the fairing: A along
body −z, B along body +y. Until the fairing is dropped at 110 km, they see nothing.*

Real units do not deliver "the attitude" or "the acceleration" in vehicle axes:
- **The IMU** sends *pulse counts* (Δθ, Δv per frame), in its own **case frame**. Ours is mounted upside down on its
  shelf (case y, z = body −y, −z). The flight software turns counts into physical units with the pulse weights and
  applies the nominal mounting from the **mission data load**: the vehicle-specific constants loaded before flight.
- **The star tracker** sends the attitude of *its own* frame relative to J2000, as a quaternion. It comes with a
  **time tag**: the moment of the exposure, 0.1 s before the message arrives (integration plus image processing).
  It also sends a **status**: valid, or why not (no stars seen with the fairing on, Sun or Earth in the field of
  view, rates too high to track).
- **Frames.** The flight software navigates in its own inertial frame: the Earth-fixed frame frozen at T0 (the same
  as JSBSim's). To use a J2000 attitude it needs the rotation from J2000 to that frame at T0: precession since 2000
  (0.38° by 2027), nutation (17″ main term) and the Earth's rotation angle (sidereal time). These come from the
  launch epoch in the mission data. Leaving precession out would put a 0.38° error into every fix.
- **Mounting knowledge.** Each unit's true mounting differs from its nominal by what the ground alignment couldn't
  measure: 20″ per axis here. The filter cannot separate that from its own error, so it is told about it (6.6).

### 6.4 The units

**IMU** (`IMU` in `lv/fly.py`; 1σ values, drawn once per flight with `--seed`):

| | Navigation grade (default) | Tactical grade (`--imu tactical`) |
|---|---|---|
| Typical technology | Ring-laser or fibre-optic gyros, launcher class | Small fibre-optic or MEMS unit |
| Gyro bias | 0.01°/h | 1°/h |
| Angle random walk | 0.003°/√h | 0.1°/√h |
| Gyro scale factor | 5 ppm | 100 ppm |
| Accelerometer bias | 30 µg | 300 µg |
| Velocity random walk | 0.01 m/s/√h | 0.05 m/s/√h |
| Accelerometer scale factor | 50 ppm | 300 ppm |
| Pad alignment: tilt / azimuth | 30 µrad / 0.9 mrad (gyrocompassing) | 300 µrad / 1.7 mrad (optical transfer) |
| Pulse weights | 1″, 0.5 mm/s | same |

How the harness makes the IMU's output:
1. **The true increments come from the motion itself:** the inertial velocity change minus gravity, rotated into
   body axes, which is exactly what an accelerometer senses. JSBSim's force sum leaves out the hold-down reaction,
   which would make a pad accelerometer read zero.
2. They are turned into the case frame through the *true* mounting.
3. The errors are added: biases and scale factors, plus white noise every frame.
4. The result is quantized into pulses. The fraction of a pulse carries over to the next frame, as in a real pulse
   counter, so no velocity is lost to rounding.

**Star tracker:**

| Item | Value |
|---|---|
| Accuracy (1σ) | 5″ across the boresight, 35″ about it (a camera sees roll about its axis worse) |
| Output | Every 0.2 s; quaternion tracker → J2000; exposure 0.1 s before delivery |
| Mounting | Two trackers (step 6). A: boresight along body −z, the zenith side of the vehicle in the coast, which keeps the Earth out of view. B: along body +y, the orbit-normal side, so that the Sun or the Earth rarely blinds both. Their messages are staggered by 0.1 s |
| Exclusions | Fairing on; Sun within 30° of the boresight; Earth's limb within 15°; body rate above 2°/s |

![Tracker exclusions](../docs/sketch_trackers.png)

*The sky as seen from the vehicle in the coast, drawn as a sphere of directions. The vehicle flies nose along the
velocity with body z at the Earth. From 480 km the Earth fills a disc 68° in radius around nadir (dark grey), and
the 15° limb margin (dashed) keeps the trackers off its bright edge. Tracker A looks at the zenith and tracker B
at the orbit normal. Each has a 20° field of view (orange). A tracker gives no fix while its field of view
touches the Sun's 30° exclusion (aqua) or the Earth's margin. In the reference flight, B is blinded by the Earth
for about 12 minutes in all; A never is.*

### 6.5 Sensor processing (`fsw/lv_sp.c`)

Every frame:
- `SP_Imu`: check the status bit; pulses × pulse weight; case → body with the nominal mounting.
- `SP_Star`: check the status; quaternion → matrix; J2000 → launch frame (the rotation `W`, computed once at
  initialization by `SP_FrameJ2000` from the launch epoch); tracker → body with the nominal mounting. The result is
  the body attitude the tracker implies, at the exposure time.

### 6.6 Navigation (`fsw/lv_nav.c`)

**Strapdown propagation** (each 1/60 s frame):
1. Subtract the estimated gyro and accelerometer biases from the increments.
2. Update the attitude quaternion with the rotation Δθ.
3. Rotate Δv into the inertial frame with the mid-frame attitude.
4. Add gravity (J2 model, at the mid-frame position).
5. Integrate velocity and position (trapezoid).

**The filter** is an error-state Kalman filter with 15 states:

| States | Meaning |
|---|---|
| δr, δv (6) | Position and velocity error, inertial |
| φ (3) | Attitude error, inertial (`C_est = (I − [φ×]) C_true`) |
| δb_g, δb_a (6) | Gyro and accelerometer bias errors, body |

Error dynamics:
- `δṙ = δv`;
- `δv̇ = G δr + [f×] φ − C δb_a`, where G is the gravity gradient;
- `φ̇ = C δb_g`;
- biases constant (with a small random walk).

The `[f×] φ` term is the stellar-inertial coupling of 6.2. The covariance is propagated every frame with a
second-order transition matrix.

**Process noise** (how fast the filter's uncertainty grows):
- angle and velocity random walk, from the IMU grade;
- a **rotation-dependent attitude noise**: 20″ per radian of rotation. This stands for the IMU's residual
  misalignment and scale-factor error, which turn every rotation of the vehicle (the 70° pitch-over, above all)
  into attitude error.

**Star-tracker update:**
- *Residual:* the difference between the estimated attitude *at the fix's time tag* and the measured one. A 64-frame
  attitude history makes the time-tag lookup possible.
- *Noise model:* 5″ across the boresight and 35″ about it, plus the 20″ mounting knowledge.
- *Correction:* the Kalman gain spreads the correction over all 15 states, then the estimate is corrected. The
  Joseph form keeps the covariance positive.

**Consistency check and re-acquisition:**
- *Gating:* each fix's normalized residual is checked against a chi-square gate of 25 (3 degrees of freedom).
  Outliers are rejected.
- *The trap:* if the filter is over-confident about its own attitude, it rejects every good fix for ever.
- *Recovery:* when FDIR decides that the navigation, not the tracker, is wrong (6.11), it orders a
  **re-acquisition**: the attitude uncertainty is reset to the residual, the attitude correlations are cut, and the
  fix is used. The count is reported. In step 5, with one tracker, the decision was simply "25 rejections in a
  row"; with two trackers FDIR can do better.

**Coast mode.** In unpowered flight (the 44-minute coast and after orbit insertion), the navigation stops
integrating the accelerometers and propagates on gravity alone. Free fall reads zero, so the only thing the
accelerometers would add is their bias, 0.8 m/s over the coast for navigation grade. Real launchers do the same,
switching on the flight phase or on an acceleration threshold.

### 6.7 What guidance now sees, and what is still truth

`LV_Step` runs sensor processing and navigation, then builds a **navigated sensor set** for guidance and control:
- position, velocity, attitude;
- body rates and specific force (bias-compensated);
- air-relative velocity, assuming no wind (velocity minus the Earth's rotation);
- altitude, from the estimated position.

Still truth, and the next candidates for models:
- dynamic pressure, which a launcher computes from navigation and an atmosphere model;
- mass, CG and inertia, which it estimates from the thrust model and measured acceleration;
- thrust;
- the propellant gauge.

Two places needed real-world robustness once guidance ran on sensor data instead of truth:
- **"Thrust OK" before closed-loop guidance.** At stage-2 ignition, the attitude is held until the filtered measured
  acceleration has settled at 95 % of the expected value (3 s timeout).
- **Filtered acceleration for PEG.** PEG plans with a 0.1 s filtered acceleration and re-plans every 0.1 s for the
  first 2 s.

Section 9 tells why.

### 6.8 Running it

    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar                  # IMU + star tracker (navigation-grade IMU)
    PYTHONPATH=.pylib python3 lv/fly.py --nav inertial                 # IMU only
    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar --imu tactical --seed 3
    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar --set nav_coast=0 nav_nutation=0   # see what each does

| Option / parameter | Default | Meaning |
|---|---|---|
| `--nav` | truth | `truth` (steps 1–4), `inertial` (IMU only), `stellar` (IMU + star tracker) |
| `--imu` | nav | IMU grade (6.4); also sets the filter's model of it |
| `--seed` | 1 | The draw of unit errors, alignment errors, mountings and noise |
| `--utc` | 2027-03-20T22:00:00Z | Launch time: the Sun direction and the J2000 → launch-frame rotation |
| `C_bc`, `C_bt` | IMU upside down; tracker boresight −z | Nominal mountings (mission data) |
| `imu_lsb_th`, `imu_lsb_dv` | 1″, 0.5 mm/s | Pulse weights (mission data) |
| `jd0`, `nav_nutation` | from `--utc`, 1 | Launch epoch; include the main nutation term |
| `nav_sig_mis`, `st_sig_mount` | 20″, 20″ | Rotation-dependent attitude noise; tracker mounting knowledge |
| `st_period`, `st_gate`, `st_rej_max` | 0.2 s, 25, 25 | Fix interval used; chi-square gate; consecutive rejections before re-acquisition |
| `nav_coast` | 1 | Coast mode |

The printed report adds a navigation block: fixes used and rejected, re-acquisitions, the tracker's messages by
status, and the navigation error (estimate − truth) at stage-1 cutoff, stage-2 cutoff, kick ignition and orbit.


### 6.9 Redundancy and FDIR: why and how

A launcher has no second chance: a sensor that fails during the ten minutes of ascent must not lose the mission.
Avionics designers answer with **redundancy** (more than one of each critical unit) and **FDIR**: *fault
detection, isolation and recovery*, the flight-software logic that notices a fault, works out which unit has it,
and carries on without it.

The vocabulary:
- **Detection:** something is wrong. Checks on each message (status, range, a frozen output), and comparisons
  between units that should agree.
- **Isolation:** *which* unit is wrong. Two units that disagree show that one has failed, but not which one. Three
  can vote: the odd one out is isolated. This is why inertial systems for launchers come in threes (or in fours,
  with skewed axes).
- **Recovery** (or reconfiguration): carry on with what is left, and tell the rest of the software (the navigation
  filter's bias estimate belonged to the old set of units).
- **Hard and soft faults.** A hard fault is large and sudden (a dead unit, an output stuck, a big bias jump) and is
  easy to see in a short time. A soft fault is small or slow (a bias shift of a few degrees per hour, a drift).
  It hides in the units' normal differences, and needs a long look to see. Below some size a fault cannot be told
  from normal error at all; the system must then be good enough to fly with it.
- **Thresholds** trade missed faults against false alarms. They are set from the *healthy* differences between
  units (mounting errors, scale factors, biases, noise), with margin.
- **Persistence:** a test must fail several times in a row before acting, so that one glitch does not isolate a
  good unit.
- **Event log:** every decision goes into telemetry with its time, unit and value. After a flight, this is how
  engineers reconstruct what the software saw and why it acted.

### 6.10 The redundant set and fault injection

Fitted by default (`--imus`, `--trackers` change it):
- **three IMUs** of the same grade, side by side on one plate (no lever arm between them), each with its own errors
  and its own mounting error;
- **two star trackers**, A and B (6.4).

Faults are injected per unit from the command line, at a time, with a size:

    --fault UNIT:KIND@T[=VALUE]       e.g.  --fault imu1:bias_g@200=50   --fault st0:bad@600=0.2

| Kind | Unit | What happens | Value |
|---|---|---|---|
| `dead` | IMU, tracker | IMU: status "invalid"; tracker: no messages | |
| `stuck` | IMU | Repeats its last message for ever, status valid | |
| `zero` | IMU | Outputs zero pulses, status valid | |
| `bias_g` | IMU | Gyro bias step on all axes | deg/h |
| `bias_a` | IMU | Accelerometer bias step on all axes | mg |
| `drift_g` | IMU | Gyro bias growing linearly | deg/h per s |
| `noise` | IMU | Noise multiplied | × |
| `stale` | tracker | Repeats its last message (same time tag) | |
| `bad` | tracker | Attitude off by a fixed rotation (a bad star match, a corrupted catalogue) | deg |
| `tag` | tracker | Time tag late (a clock fault) | s |

### 6.11 The FDIR logic (`fsw/lv_fdir.c`)

Each frame, between sensor processing and navigation:

```
 IMU 0..2 ─► sensor processing ─► message checks ─► cross-channel vote ─► selection ─► navigation
                                  (status, range,   (short + long window,  (median of 3,     ▲  │ residual
                                   frozen output)    median reference)      mean of 2)        │  ▼
 tracker A,B ─► sensor processing ─► message checks ─────────────────────────────────► gated fix ─► verdict:
                                     (status, stale tag, age)                                    isolate tracker
                                                                                                 or re-acquire
```

**IMU checks.**
- *Message:* status bit; range (a rate above 1 rad/s or a specific force above 150 m/s² is not a launcher);
  frozen output (identical non-zero pulse counts for 2 s). An invalid message is skipped; one invalid for 0.5 s
  isolates the unit.
- *Cross-channel vote:* each unit's increments, in body axes, are summed over a window and compared with the
  median of the healthy units. A unit off by more than the threshold in two windows in a row is isolated. Two
  windows run side by side:

| Window | Navigation grade: gyro / accelerometer | Tactical grade | Catches |
|---|---|---|---|
| Short, 0.5 s | 5e-5 rad (a 20°/h difference) / 0.02 m/s (4 mg) | 1.5e-4 rad / 0.05 m/s | Hard faults, within a second |
| Long, 10 s | 2e-4 rad (4°/h) / 0.15 m/s (1.5 mg) | 6e-4 rad / 0.5 m/s | Soft faults, within half a minute |

  The healthy differences set those numbers: two 20″ mounting errors acting on a 10 s window's rotation (up to
  0.5 rad) and velocity gain (450 m/s at 4.5 g), plus scale-factor and bias differences.
- *Selection:* with three healthy units, the **median** of the three, component by component ("mid-value
  select"). A failed unit cannot pull the output, even in the second before it is isolated. With two units, their
  mean.
- *Two units left:* a disagreement is detected but cannot be isolated. FDIR declares the configuration
  **degraded**. It tells navigation to treat the blended gyro and accelerometer bias as unknown and wandering
  (bias uncertainty reopened to the detection threshold, bias random walk × 100). The star fixes then estimate
  the fault's effect: the trackers become the arbiter.
- *Recovery:* after an isolation, navigation reopens its bias uncertainty (the blend changed) and carries on.

**Tracker checks.**
- *Message:* status (a "no fix" status is not a fault: fairing, Sun, Earth or rate); a stale message (time tag not
  advancing, or older than 0.5 s) is rejected, and a tracker that stays stale is isolated.
- *After navigation's gate:* 25 rejections in a row of one tracker call for a verdict. The test is
  **tracker-to-tracker**, and does not depend on navigation. Each fix's residual is "navigation minus tracker". If
  navigation is wrong, both trackers see the *same* residual. If one tracker is wrong, their residuals *differ*:

| Situation | Verdict |
|---|---|
| The other tracker's recent residual agrees (within 200″) | Navigation is wrong: re-acquire the attitude |
| The residuals differ | The tracker with the larger residual is faulty: isolate it |
| The other tracker is silent (blinded by the Sun or the Earth) | Suspect: keep rejecting this tracker and wait for a second opinion (at most 30 min), coasting on the gyros |
| No other healthy tracker | Re-acquire |

  The last line is the **single-string risk**: one tracker cannot tell its own fault from a navigation fault, and
  a bad tracker then drags the navigation with it (8.6 shows it).

### 6.12 Running it

    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar --fault imu1:bias_g@100=100
    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar --fault imu0:dead@100 --fault imu1:bias_g@200=100
    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar --trackers 1 --fault st0:bad@600=0.2

The report adds the FDIR block: healthy units at the end, and the event log (time, event, unit, value):

| Event | Meaning |
|---|---|
| `IMU_INVALID`, `IMU_STUCK` | Message checks isolated the unit |
| `IMU_ISOLATED`, `IMU_SOFT` | Short-window or long-window vote isolated the unit (value: deviation ÷ threshold) |
| `IMU_DISAGREE`, `NAV_DEGRADED` | Two units left, and they disagree |
| `NAV_RECONFIG` | Navigation told the IMU set changed (value: units left) |
| `ST_STALE`, `ST_SUSPECT`, `ST_ISOLATED` | Tracker stale, under suspicion, isolated |
| `ST_XCHECK` | Tracker-to-tracker check (value: residual difference, arcsec) |
| `NAV_REACQ` | Attitude re-acquired from a tracker |

The trajectory CSV adds `imu_ok`, `st_ok` (healthy units, bit k = unit k) and `imu_used`. The navigation block of
the report lists each tracker's messages by status.

| Parameter | Default | Meaning |
|---|---|---|
| `n_imu`, `n_st` | 3, 2 | Units fitted (also `--imus`, `--trackers`) |
| `fd_win` | 30, 600 frames | Short and long vote windows |
| `fd_thr_g`, `fd_thr_a` | see 6.11 | Vote thresholds (the harness sets the tactical ones with `--imu tactical`) |
| `fd_persist`, `fd_stuck_n` | 2, 120 | Windows over threshold before isolation; identical frames for "frozen" |
| `fd_rate_max`, `fd_acc_max` | 1 rad/s, 150 m/s² | Range check |
| `st_age_max`, `st_rej_max` | 0.5 s, 25 | Oldest usable fix; rejections before a verdict |
| `st_xgate`, `st_hold` | 200″, 1800 s | Tracker-to-tracker agreement; longest wait for a second opinion (try 60 s: 8.6) |

### 6.13 Reaction jets as an avionics subsystem (`fsw/lv_rcs.c`)

Attitude control (5.4) works out a moment: so many N·m about roll, pitch and yaw. Until step 6 the harness applied
that moment directly. A real vehicle can't: it has valves that are either open or shut, in fixed places. Turning
the moment into valve commands is a subsystem of its own, and a classic piece of launcher and spacecraft avionics:

```
attitude control ──moment──► jet selection ──duty per jet──► pulse modulator ──on-times──► valve drivers ──► jets
     (5.4)                    which jets,                     on/off pulses,                (16 + 8 latch    (harness:
                              how hard                        ≥ 10 ms each                   valves)          JSBSim forces)
                                  ▲                                                                              │
                                  └───────── jet FDIR: the impulse commanded vs the rate change the gyros saw ◄───┘
```

**Which jets are active.** Stage 1 keeps the ideal roll moment. From the staging gap until stage-2 separation, set
A flies (staging gap, roll during the stage-2 burn, the separation second). From then on, set B (coast, kick burn,
orbit). Set A leaves with stage 2: the harness stops applying its forces at separation.

**Jet selection.** Each jet's moment per newton follows from its position and direction (mission data, the tables
in 4.5) and the CG of the moment. The flight software reads the CG from the vehicle's mass-properties model; in
launchsim, JSBSim's, as with the gimbal (5.1). Selection then asks: which jets, each on for what fraction of the
frame, give the demanded moment? It is a small non-negative least-squares problem. Every subset of up to four
available jets is solved; subsets needing a negative duty (a jet "pulling") are discarded; the best match wins. The
cost also counts the net force, weighted by 0.1 m, so a couple (pure moment) beats a pair that pushes the stage
sideways. Among equals, fewer jets win. If a jet would need more than 100 %, every duty is scaled down together, so
the moment keeps its direction. Many flight systems use a fixed **jet-select table** instead: for each sign
combination of roll, pitch and yaw demand, which jets fire. A table is simpler to verify. The solver adapts by
itself to the CG moving and to jets taken out by FDIR; a table needs a version for every failure case.

**Pulse modulation.** The frame is 16.7 ms (60 Hz). A valve can't usefully open for less than 10 ms (`jet_tmin`):
below that the thrust never builds up, and the impulse is unrepeatable. Each jet has an accumulator. Every frame
the wanted on-time (duty × frame) is added. Once the accumulator reaches 10 ms, the jet fires for what it holds (up
to the whole frame), and the rest carries over. With no demand, a leftover fades by 20 % per frame. A small demand
becomes sparse 10 ms pulses (pulse-frequency modulation); a large one, long or continuous firing (pulse-width
modulation). The average impulse is what attitude control asked for. Attitude hold in the coast becomes a limit
cycle of small pulses, the effect sized in 4.5.

**The jets as hardware** (harness, class `Jets`). Each jet's real thrust differs from its nominal by a random 3 %
(1σ, drawn once per flight); the flight software assumes nominal. The impulse of each 120 Hz plant step is exact: a
10 ms pulse is full thrust for the first 8.3 ms step and 20 % thrust for the second. Each pod of two jets sits
behind a latch valve the flight software can close. Faults: a valve stuck open (fires all the time, whatever is
commanded) or failed closed (never fires). The harness counts impulse and pulses per set, and converts the impulse to
propellant mass with assumed specific impulses of 70 s (cold nitrogen, set A) and 220 s (hydrazine, set B).

**What it changes for navigation.** In the coast, navigation ignores the accelerometers (6.6): in free fall they
read only their noise and bias. But jets push the stage. A pitch pair pushes 10 N on 210 kg; over a coast of
corrections that adds up to centimetres per second. So frames whose IMU data contains a jet pulse are integrated,
and the rest still skipped.

### 6.14 Jet FDIR: finding a jet that misbehaves

A failed jet is dangerous in two ways. One **stuck open** pushes all the time: the stage turns, the remaining jets
fight it, and the propellant drains. Without FDIR, a stuck-open stage-2 jet burns 10.5 kg of cold gas in the
remaining 230 s of the stage-2 burn (8.7); the budget is a fraction of a kilogram. One **failed closed** quietly
removes control authority, which matters when the stage has to turn. The one cure for a stuck valve is the
**latch valve** upstream of the pod: closing it also takes out the pod's healthy jet. The layout keeps every axis
controllable with any one pod closed.

The physics behind detection: over a short window, the change in the stage's angular momentum equals the moments
that acted on it. If the jets are the only significant moment, the gyros can check the jets.

**Method 1, the kick stage (coast, kick burn, orbit).** Nothing else turns the stage: gravity gradient is about
10⁻⁴ N·m; the kick engine's misalignment about 0.6 N·m. Every 0.5 s window the flight software computes
- the momentum change measured: `ΔH = I · (ω_end − ω_start)`, from the navigated (bias-corrected) gyro rates;
- the momentum change expected: `Σ t_j · F_j · m_j`, the commanded on-times times thrust times each jet's moment per
  newton;
- the residual between them.

Each jet's moment points in its own direction (the 4.5 table: eight different directions), so the residual's
direction says which jet:
- *stuck open:* a residual above 2 N·m (a stuck 5 N jet makes about 6.7) pointing within about 25° of one jet's
  moment. The latch valve of its pod closes; both jets of the pod leave selection.
- *failed closed:* the jet was asked for impulse and the residual takes at least 60 % of it back, in the opposite
  direction. The jet leaves selection.

A verdict needs two windows in a row (1 s). The rates are small (2°/s at most), so the gyroscopic term ω × Iω is
negligible.

![Jet signatures in moment space](../docs/sketch_jet_signatures.png)

*Each kick-stage jet's moment direction, its "signature" (unit length; J1–J8 as in 4.5, `jetB1`–`jetB8` in the
software). They lie in two planes: J1–J4 turn in roll and pitch, J5–J8 in roll and yaw. Any two are at least 53°
apart, so a 26° acceptance cone (aqua, around J1) names one jet without ambiguity. The orange residual, what the
gyros saw minus what the jets were told to do, falls in J1's cone: J1 is stuck open.*

**Method 2, stage 2 during its burn.** Here the gimbal makes most of the pitch and yaw moment. The flight software
knows that moment only roughly, through the thrust, the lever arm and the gimbal's lag, so pitch and yaw residuals
say little: method 1 there raises false alarms (9). Roll is clean: a single engine makes no roll moment. A roll
residual alone can't name the jet, though. It only says "one of the jets that push this way is stuck open". In
this layout there are four such jets, and each sits in a different pod. Real systems handle exactly this with a
**latch-valve isolation search**:

```
roll residual > 2 N·m for 1 s ──► candidates: the 4 jets whose roll moment has the residual's sign (one per pod)
       │
       ▼
close the first candidate's pod ──► skip one window (the valve change disturbs it) ──► residual still there?
       ▲                                                                                │           │
       │                                                                              yes          no
       └──────────────────────── reopen it, close the next candidate's pod ◄───────────┘           │
                                                                                                    ▼
                                                    found: the pod stays closed (JET_OPEN, RCS_LATCH)
                                                    all four tried and still there: RCS_NOTFOUND, all reopened
```

Each test takes about 1 s, so the worst case is four seconds. Meanwhile the attitude loop keeps flying on whatever
jets are open.

![Latch-valve isolation search](../docs/chart_latch_search.png)

*Jet A6 sticks open at T+300 s, in the stage-2 burn. Attitude control fights it at once: the roll moment it
demands saturates near −11 N·m, the most the remaining jets can give against the stuck one. The roll rate still
reaches 2.2°/s. After 0.7 s of persistent residual, the search closes pod 0 (A6's roll sign points to four jets,
one per pod), then pod 1: the residual stays, so each is reopened. Closing pod 2 clears it. A6 is found 3.8 s after
the fault, and the stage settles back in limit-cycle steps. The attitude error never exceeds 0.2°.*

**What is not covered.**
- *Set A failed closed in the burn:* roll keeps going on the other pairs (8.7).
- *Set A in the 3 s staging gap:* too short to decide.
- *Stage-1 roll:* still the ideal moment.
- *A jet whose thrust is merely low or high:* it reads as a small residual, absorbed by the attitude loop.

### 6.15 Running it

    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar --fault jetB1:open@1000       # kick-stage jet stuck open in the coast
    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar --fault jetA6:open@300        # stage-2 jet stuck open: the latch search
    PYTHONPATH=.pylib python3 lv/fly.py --set rcs_ideal=1                           # the ideal moments of steps 1-6

Jets are named `jetA1`…`jetA8` (stage 2) and `jetB1`…`jetB8` (kick stage), numbered as in the 4.5 table. Kinds:
`open` (stuck open) and `closed` (failed closed). The report adds a jet line: impulse, pulses and propellant per set,
then any jets out of selection and closed latches. New events:

| Event | Meaning |
|---|---|
| `JET_OPEN` | Jet stuck open (unit: jet 0–15, A1 = 0, B1 = 8; value: residual, N·m) |
| `JET_CLOSED` | Jet failed closed (value: residual, N·m) |
| `RCS_LATCH` | Pod latch valve closed for good (unit: pod 0–7; value: the jet that caused it) |
| `RCS_TEST` | Isolation search: pod closed to test it (value: roll residual, N·m) |
| `RCS_NOTFOUND` | Isolation search: no candidate pod cleared the residual |

The trajectory CSV's `rcs_*` columns now hold the moment attitude control asked for. New columns: `jets_on` (jets
firing in the frame), `jet_ok` (jets available, bit j) and `jet_latch` (closed latches, bit = pod).

| Parameter | Default | Meaning |
|---|---|---|
| `rcs_ideal` | 0 | 1: ideal moments throughout (steps 1–6) |
| `jet_pos`, `jet_dir`, `jet_F` | 4.5 | Jet positions (structural frame), push directions (body), thrusts |
| `jet_tmin` | 10 ms | Minimum on-time |
| `rcs_wf` | 0.1 m | Weight of the net force in selection |
| `fd_jet`, `fd_jet_win`, `fd_jet_persist`, `fd_jet_thr` | 1, 30 frames, 2, 2 N·m | Jet FDIR on; window; windows to a verdict; stuck-open threshold |

---

*[Contents](../README.md#contents) · [← 5. The flight software](05-the-flight-software.md) · [7. The simulation harness →](07-the-simulation-harness.md)*
