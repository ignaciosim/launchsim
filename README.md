# launchsim

Launcher flight simulation and flight control on [JSBSim](https://github.com/JSBSim-Team/jsbsim).

JSBSim provides the 6-DOF plant:
- rocket engines, propellant tanks and engine gimbals;
- a rotating WGS84 Earth with J2 gravity;
- an atmosphere that thins out into space.

Our own guidance, navigation and control software, written in C, flies the vehicle. This repo is a companion of
astrogator: JSBSim takes the vehicle up to orbit injection, and SatObject takes over from there.

This README explains what has been built, how to run it, and enough rocket dynamics to follow why each piece is
there. A reader who knows flight dynamics or attitude control but not launchers is the intended audience.

| Step | What | Result |
|---|---|---|
| 1 | Fly JSBSim's stock J246 launcher example | Flies, but does not reach orbit (by design of the example) |
| 2 | Electron-class two-stage launcher, our own vehicle model and flight software, closed loop to a 250 km orbit | 249 x 251 km, inclination 97.39 deg |
| 3 | Kick stage added: 500 km sun-synchronous orbit | 498 x 503 km, inclination 97.39 deg (target 500 km, 97.40 deg) |

![Reference mission](docs/electron_500km_overview.png)

*Reference mission (step 3). Eight panels cover the ascent (0–460 s):*
- *blue: stage 1;*
- *orange: stage 2;*
- *grey: unpowered coasting;*
- *dotted lines: stage separation, stage-2 ignition, stage-2 cutoff.*

*The ninth panel (bottom right) covers the whole mission: perigee and apogee of the orbit as the vehicle climbs onto
the 200 x 500 km transfer orbit, coasts, and circularizes with the kick stage (green).*

---

## Contents

1. [Quick start](#1-quick-start)
2. [Repository layout](#2-repository-layout)
3. [Rocket primer: the ideas behind every piece](#3-rocket-primer-the-ideas-behind-every-piece)
4. [The vehicle model](#4-the-vehicle-model)
5. [The flight software](#5-the-flight-software)
6. [The simulation harness](#6-the-simulation-harness)
7. [Results of the reference mission](#7-results-of-the-reference-mission)
8. [Things that went wrong along the way (and what they teach)](#8-things-that-went-wrong-along-the-way-and-what-they-teach)
9. [Known limits and next steps](#9-known-limits-and-next-steps)
10. [Step 1: the J246 example](#10-step-1-the-j246-example)

---

## 1. Quick start

### Setup

This machine has no Python virtual environments (`python3-venv` is not installed). JSBSim therefore goes into a local
folder `.pylib/`, which is gitignored. numpy and matplotlib come from the system Python.

    python3 -m pip install --target .pylib jsbsim==1.3.3 --no-deps

JSBSim's automatic lookup of its data folder fails with this kind of install. The scripts pass the folder explicitly:
the data ship next to the Python module.

### Build the flight software and fly

    ./build.sh                                   # C flight software -> build/mil/liblv_gnc.so
    PYTHONPATH=.pylib python3 lv/fly.py          # reference mission: 500 km, 97.4 deg, about 35 s of computing
    python3 lv/plot.py                           # -> results/electron/overview.png

The flight prints a short report:

    events: PAD T+0.0, VERTICAL T+0.0, KICK T+8.0, GRAVITY_TURN T+16.3, STAGING T+149.7, PEG T+152.7, SEP2 T+428.3, COAST T+429.3, CIRC T+3073.0, ORBIT T+3199.5
    max q 35.6 kPa at T+62 s; max alpha*q 18.7 deg*kPa; max gimbal 0.75 deg; max attitude error (guided phases) 22.94 deg
    stage-2 cutoff: transfer orbit 200.0 x 487.0 km, inclination 97.393 deg
    final: perigee 497.8 km, apogee 503.0 km, inclination 97.394 deg (target 500 km circular, 97.40 deg); propellant left: stage 2 35.9 kg (at separation), kick stage 13.96 kg

### Other ways to run it

    PYTHONPATH=.pylib python3 lv/fly.py --coast 5800                # also fly one full orbit after the last burn
    PYTHONPATH=.pylib python3 lv/fly.py --alt 250 --peri 0 --out results/direct   # no kick stage: stage 2 straight to 250 km
    PYTHONPATH=.pylib python3 lv/fly.py --alt 450 --incl 45 --set kick_deg=5 wn=3 --out results/x
    python3 lv/plot.py results/x

| Option | Default | Meaning |
|---|---|---|
| `--alt` | 500 | Target circular orbit altitude [km] |
| `--peri` | 200 | Perigee of the transfer orbit that stage 2 delivers [km]. 0 means no kick stage: stage 2 goes directly to the circular orbit |
| `--incl` | 97.4 | Target inclination [deg] (97.4 deg at 500 km is sun-synchronous) |
| `--coast` | 60 | Keep simulating this long after the final burn [s]. With 5800 (one orbit) it also reports the altitude range over that orbit |
| `--tmax` | 12000 | Hard stop [s] |
| `--set name=value ...` | | Override any flight-software parameter (see [5.5](#55-parameters)) |
| `--out` | results/electron | Output folder (`trajectory.csv`, `summary.txt`) |

Whenever you change the C code, rebuild with `./build.sh`. The harness refuses to start if the library is missing,
and it stops with an error if the library's data structures no longer match the Python copy.

---

## 2. Repository layout

| Path | What it is |
|---|---|
| `aircraft/electron/electron.xml` | The vehicle for JSBSim: masses, tanks, engines, aerodynamics, pad contacts, reaction jets |
| `engine/*.xml` | Engine and nozzle definitions: the stage-1 cluster, the stage-2 vacuum engine, the kick-stage engine |
| `fsw/lv_gnc.h`, `fsw/lv_gnc.c` | The flight software (C99): sequencing, guidance, attitude control |
| `build.sh` | Compiles the flight software into a shared library with strict warnings-as-errors flags |
| `lv/fsw.py` | Python binding of the library (ctypes): the C structures mirrored in Python |
| `lv/fly.py` | The simulation harness. It runs JSBSim, feeds the flight software and applies its commands, then records and reports |
| `lv/plot.py` | The overview plot |
| `fly_j246.py` | Step 1: flies JSBSim's J246 example |
| `docs/` | Images used by this README |
| `results/` | Outputs (gitignored) |

This structure follows the autoland project's MIL ("model in the loop") pattern. The flight software is plain C with
no dependency on the simulator, compiled into a library. A Python harness calls it once per control cycle with
sensor data and gets actuator commands back. The same C could later run on an embedded target or in a
hardware-in-the-loop rig unchanged.

---

## 3. Rocket primer: the ideas behind every piece

### 3.1 Orbit is about speed, not height

Reaching 500 km altitude is the easy part. The hard part is going sideways fast enough to keep falling around the
Earth instead of back onto it.
- At 500 km a circular orbit needs **7.61 km/s** of horizontal speed relative to the non-rotating ("inertial")
  frame.
- A rocket that went straight up to 500 km and stopped would just fall back.

So an ascent is shaped like this:
- it climbs steeply at first, to get out of the dense air quickly;
- then it tilts over until, near the end, it thrusts almost horizontally.

### 3.2 The rocket equation, specific impulse, and why rockets have stages

A rocket speeds up by throwing mass backwards. The ideal speed change ("delta-v") is given by the
Tsiolkovsky rocket equation:

    delta_v = ve * ln(m_start / m_end)

- **ve** is the exhaust velocity: how fast the engine throws the propellant.
- **Specific impulse (Isp)** is ve divided by g0 (9.81 m/s²), in seconds. Our stage-2 engine has Isp 343 s, so
  ve = 3364 m/s.
- The logarithm is the problem. To double delta-v you must square the mass ratio.

A single stage carrying all its empty tanks to orbit cannot reach the needed ratio with realistic structures. The
solution is **staging**: drop the big empty stage once it is used up, so the rest no longer has to accelerate it.

| | Mass at ignition | Mass at burnout | Ideal delta-v |
|---|---|---|---|
| Stage 1 | 12.86 t | 3.61 t | ≈ 4.1 km/s (with the vacuum Isp; less near the ground, see 3.3) |
| Stage 2 | 2.66 t | 0.50 t | ≈ 5.6 km/s |
| Kick stage | 0.21 t | 0.20 t | ≈ 0.09 km/s used (0.3 km/s available) |

The ideal total is about 9.8 km/s, against 7.6 km/s of orbital speed. The difference goes into **losses**:
- **Gravity loss:** while the rocket thrusts upward, part of its thrust only holds it up against gravity. This is
  the biggest loss.
- **Drag** through the atmosphere.
- **Steering:** thrust spent in directions other than the velocity.

The pad's own speed also matters. The Earth turns eastward, and at Mahia (39°S) the pad moves 360 m/s east. That is
a free gift for eastward launches. For our nearly polar, slightly westward orbit it is a small penalty of about
60 m/s.

### 3.3 Thrust, back-pressure, and thrust-to-weight

A rocket engine's thrust is lower at sea level than in vacuum. The surrounding air pushes back on the nozzle exit
(ambient pressure × exit area).
- Our stage-1 cluster gives 183 kN at sea level and 200 kN in vacuum.
- The thrust-to-weight ratio at lift-off is about 1.45 (183 kN against a 12.86 t × 9.81 m/s² weight). The rocket
  starts slowly, and that slow start is exactly where gravity losses build up.
- As propellant burns the vehicle gets lighter, so acceleration climbs. At stage-1 burnout it reaches 5.6 g.
  Real launchers throttle back to limit this. Ours does not yet (see section 9).

### 3.4 The atmosphere: dynamic pressure, max q, and the gravity turn

Aerodynamic forces scale with the **dynamic pressure** `q = ½ ρ v²`, where ρ is the air density.
- On the way up, speed grows while density falls.
- So q rises, peaks, and falls again. The peak is **max q**: 35.6 kPa at T+62 s, 10.9 km altitude, Mach 1.5 in our
  reference flight.

Max q is when the structure is loaded the most. A rocket is a long thin tube that tolerates **axial** load (along
its length) well and **side** load badly. The side load grows with q times the **angle of attack** α (the angle
between the vehicle axis and the oncoming air), so launchers watch the product **α·q**. Ours peaks at 19 deg·kPa.

This is why the ascent through the atmosphere uses a **gravity turn**:
1. The rocket rises vertically for a few seconds.
2. It is tipped over slightly in the direction of the orbit: the "pitch kick", 4° here.
3. From then on it keeps its nose exactly along the airflow (zero angle of attack).

Gravity then bends the trajectory over naturally: the velocity vector droops, and the vehicle follows it. There is no
side load, and the tilt-over comes "for free".

The kick angle is the one knob that sets how fast the trajectory flattens. A sweep (section 7.3) showed:
- 2.5° is too steep: stage 1 burns out at 98 km going up at 44°;
- 4° gives a good balance;
- larger kicks raise max q and α·q.

### 3.5 Stability and thrust-vector control (TVC)

An arrow flies straight because its feathers put the **centre of pressure** (CP, where the aerodynamic force acts)
**behind** the **centre of gravity** (CG). Any wobble then creates a restoring moment.

Electron has no fins. Its CP sits ahead of the CG, so the vehicle is **aerodynamically unstable**: left alone, any
small angle of attack grows. In our model the CP is at 6 m from the nose and the CG starts at 9.6 m.

The rocket is kept straight by **thrust-vector control**:
- the engines swivel on gimbals by a few degrees;
- the thrust then pushes sideways at the tail and creates a turning moment about the CG.

A 1° gimbal deflection on 183 kN at 8.4 m from the CG gives about 27 kN·m of moment. In the reference flight the
gimbal never needs more than 0.75°.

Gimballing only steers pitch and yaw. **Roll** (spin about the long axis) needs something else: we use small
**reaction jets** (thrusters that produce a pure turning moment). When no gimballed engine is firing, reaction jets
also control pitch and yaw. That covers coasts and the kick stage, whose engine is fixed.

### 3.6 Orbits: perigee, apogee, inclination, sun-synchronous

- An orbit is in general an **ellipse**. Its lowest point is the **perigee** and its highest the **apogee**. We
  quote both as altitudes, for example 200 x 500 km. A circular orbit has perigee = apogee.
- **Inclination** is the tilt of the orbit plane against the equator:
  - 0° means it follows the equator;
  - 90° means it crosses the poles;
  - above 90° means it travels slightly westward ("retrograde").
- A **sun-synchronous orbit (SSO)** is a near-polar orbit whose plane turns once per year. It keeps the same angle to
  the Sun all year, which is why Earth-observation satellites use it. At 500 km that needs an inclination of about
  97.4°.

From Mahia, reaching 97.4° means launching almost due south, about 9.5° west of south. The launch direction
("azimuth") follows from spherical trigonometry: `sin(azimuth) = cos(inclination) / cos(latitude)`.

The orbit plane must contain the Earth's centre and the vehicle. Any sideways speed left at the end tilts the orbit.
The guidance therefore also steers out-of-plane ("plane steering", see 5.3).

### 3.7 The kick stage and the transfer orbit

Stage 2 alone cannot reach 500 km circular with useful payload. The vehicle model has about 28 MJ/kg of energy
capability, against about 29 needed.

The cheap way up is a **two-burn transfer**, the same idea as a Hohmann transfer:
1. Stage 2 places the stack at the **perigee** of an ellipse whose **apogee** is at the target altitude: a
   200 x 500 km "transfer orbit".
2. The kick stage, a small third stage with a 150 N engine, separates and **coasts for half an orbit** (44 minutes)
   up to apogee.
3. At apogee it fires once to add the missing ~90 m/s of horizontal speed, which turns the ellipse into a circle.

The real Electron does the same with its Curie kick stage.

The coast is long and the burn is short compared with an orbit, so the burn is **centred on apogee**. It starts half
a burn-time before the apogee passage.

### 3.8 J2: the Earth is not a sphere

The Earth bulges at the equator (it is about 21 km wider than it is tall). Its gravity therefore differs slightly from
a perfect sphere's. The main term of that difference is called **J2**. JSBSim includes it.

The textbook orbit (perigee, apogee, ellipse) assumes a perfect sphere. With J2, the ellipse computed from the
current position and velocity changes continuously as the satellite moves. That instantaneous ellipse is the
**osculating** orbit.

In a polar orbit at 500 km the osculating apogee swings by ±15 km over half an orbit. That is large enough to matter:
- Our first kick-stage flight aimed the transfer orbit at a 500 km apogee using sphere formulas.
- The vehicle actually arrived 18 km too high.
- The flight software now predicts the coast with J2 on board and adjusts its aim (section 5.3).

Even a "perfect" circular orbit shows J2 ripples of a few km in altitude. Precise mission design therefore uses
**mean** elements, which average the ripples out.

### 3.9 Reference frames

| Frame | Origin and axes | Used for |
|---|---|---|
| Body | Vehicle CG. x forward (nose), y right, z down | Engine angles, reaction-jet moments, rates, accelerometers |
| NED (local) | Below the vehicle on the ellipsoid. North, East, Down, using **geodetic** latitude | JSBSim's attitude angles (roll φ, pitch θ, heading ψ) |
| ECEF | Earth's centre, turning with the Earth. z to the North Pole | Positions on the ground |
| ECI | Earth's centre, not rotating. Coincides with ECEF at t = 0; z to the North Pole | **All guidance**: orbits live here |

The harness converts JSBSim's state into ECI for the flight software:
`C_body→ECI = Rz(earth angle) · C_NED→ECEF(geodetic lat, lon) · C_body→NED(φ, θ, ψ)`.
A frame-consistency check against JSBSim's own ECEF and ECI velocities matched to 1e-9 ft/s.

One consequence shows up in the CSV:
- The atmosphere turns with the Earth. For a westward-tilted orbit the speed relative to the **air** is higher than
  the inertial speed: 7.93 vs 7.87 km/s at stage-2 cutoff.
- On an eastward launch it is the other way round.

---

## 4. The vehicle model

File: `aircraft/electron/electron.xml`. The numbers are **approximate public figures** for an Electron-class
vehicle. It is not Rocket Lab data: only the overall size and mass, the engine class, the stage burn times, and the
published payload to 500 km SSO were used to keep it realistic.

### 4.1 Geometry and masses

Lengths are measured from the nose tip backwards (JSBSim's "structural frame"): x points aft, the overall length is
about 18 m, and the diameter is 1.2 m.

| Item | Mass | Position (m from nose) | Notes |
|---|---|---|---|
| Payload | 150 kg | 1.6 | |
| Fairing | 50 kg | 1.5 | Dropped above 110 km once q < 50 Pa |
| Kick stage, dry | 40 kg | 2.6 | Plus 10 kg fuel + 10 kg oxidizer (tanks 4 and 5) |
| Stage 2, dry | 250 kg | 4.3 | Plus 632 kg kerosene + 1518 kg liquid oxygen (tanks 2 and 3) |
| Stage 1, dry + interstage | 950 kg | 12.5 | Plus 2721 kg kerosene + 6529 kg liquid oxygen (tanks 0 and 1) |
| **Lift-off** | **12.86 t** | CG 9.6 | |

Dropping a stage means setting its point mass to zero. At stage-2 separation the harness also empties stage 2's
leftover propellant. JSBSim recomputes the CG and the inertia from the remaining masses at every step. The control
loops therefore see a vehicle whose mass falls from 12.9 t to 0.2 t, and whose pitch inertia changes by orders of
magnitude.

### 4.2 Engines (`engine/`)

| Engine | Model | Thrust | Isp | Propellant flow | Gimbal |
|---|---|---|---|---|---|
| 0: stage-1 cluster | Nine Rutherford-class engines lumped as one | 183 kN sea level / 200 kN vacuum | 330 s vacuum | 61.8 kg/s, burns ≈150 s | ±6°, at x = 18 m |
| 1: stage-2 engine | One vacuum Rutherford-class engine | 25.8 kN | 343 s | 7.67 kg/s, ≈280 s | ±6°, at x = 5.8 m |
| 2: kick-stage engine | Curie-class | 150 N | 320 s | 0.048 kg/s | Fixed |

The real Electron has nine separate stage-1 engines. We treat them as one engine that gimbals as a block. The
sea-level thrust reduction comes from the nozzle exit area in the `*_nozzle.xml` files.

The gimbal is driven through an actuator model in the harness. This is the stand-in for an electromechanical
actuator:
- first-order lag of 40 ms;
- rate limit of 30°/s;
- travel limit of ±6°.

### 4.3 Aerodynamics

A deliberately simple slender-body model, acting at the aerodynamic reference point (6 m from the nose):

| Term | Model |
|---|---|
| Axial force (drag along the axis) | `q · S · CA(Mach)`. CA is 0.30 subsonic, rises to 0.55 around Mach 1.2 (transonic drag rise), falls to 0.22 at high Mach |
| Normal force (lift-like side force) | `q · S · 2.0 · sin(α)`, and likewise for sideslip β |
| Pitch and yaw damping | Small moments opposing rotation |

S is the 1.131 m² cross-section. There are no fins and no roll aerodynamics. Wind is not modelled yet.

### 4.4 Pad and hold-down

Three contact points at the base of stage 1 stand on the pad. JSBSim's `forces/hold-down` clamps the vehicle until
the flight software releases it.

The initial altitude is computed from the CG height so the contacts start just above the pad. Section 8 explains why
that matters.

### 4.5 Reaction jets

Three `external_reactions` moments, one about each body axis: `rcs_roll`, `rcs_pitch`, `rcs_yaw`. They are pure
moments with no translation. The flight software asks for a moment in N·m with a limit of ±50 N·m, and the harness
applies it directly. This idealizes real thrusters, which fire on/off pulses.

---

## 5. The flight software

Files: `fsw/lv_gnc.h` (the interface, documented field by field) and `fsw/lv_gnc.c`. It is C99, has no dynamic
memory, and depends on nothing but `math.h`. It compiles cleanly with `-Wall -Wextra -Werror -pedantic`.

### 5.1 Interface

```c
LV_DefaultParams(&p);                 // fill the parameter block with defaults (overridable)
LV_Init(state, &p, &sensors);         // once, on the pad
LV_Step(state, &p, &sensors, &cmd);   // every control cycle (60 Hz)
```

| Inputs (`LvSensors`) | Outputs (`LvCommands`) |
|---|---|
| Time; inertial position and velocity; attitude matrix (body→ECI); body rates; air-relative velocity in body axes; accelerometer specific force; dynamic pressure; altitude; mass, CG, inertia; engine thrusts | Throttle per engine (0–1); gimbal pitch and yaw for stages 1 and 2; reaction-jet moments (roll, pitch, yaw); discrete events (release, stage-1 separation, fairing jettison, stage-2 separation); telemetry: mode, commanded direction, attitude error, time to go, guidance coefficients, out-of-plane speed |

For now the "sensors" are the simulator's true values. Mass, CG, inertia and thrust are also truth; a real vehicle
would estimate them. Replacing truth with sensor and navigation models is a planned next step.

### 5.2 The flight sequence (modes)

The software is a state machine. Each mode sets a throttle, a **commanded thrust direction** (a unit vector in ECI),
and events. The attitude controller (5.4) then turns the vehicle toward that direction.

| # | Mode | What happens | Leaves when |
|---|---|---|---|
| 0 | PAD | Stage-1 ignition, held down, pointing straight up | Thrust > 1.1 × weight, then release |
| 1 | VERTICAL | Vertical rise, clears the pad | 8 s after release |
| 2 | KICK | Tilts 4° (at 1°/s) toward the launch direction | The velocity vector has followed the tilt |
| 3 | GRAVITY_TURN | Nose along the air-relative velocity (zero α) | Stage-1 thrust falls below 5 % of its peak (propellant out) |
| 4 | STAGING | Holds attitude; stage 1 separates after 1 s; stage 2 ignites after 3 s | Stage-2 ignition |
| 5 | PEG | Closed-loop guidance to the target (5.3). Fairing jettison above 110 km | Predicted cutoff time reached, or propellant out |
| 6 | SEP2 | Stage-2 cutoff; kick stage separates after 1 s | Separation (only with a kick stage; otherwise straight to ORBIT) |
| 7 | COAST | Half an orbit on reaction jets, nose along the local horizontal. Pre-aligns on the burn direction during the last 60 s | Time of ignition = apogee time − half the burn time |
| 8 | CIRC | Kick-stage burn, steered toward circular velocity | Speed still to gain < 0.1 m/s, or overshoot, or propellant out |
| 9 | ORBIT | Engines off, attitude hold | — |

The launch direction for the kick uses the **ground-track** azimuth, not the inertial one. The pad is already moving
east at 360 m/s, so the direction to push in relative to the ground differs slightly from the desired inertial
direction.

### 5.3 Guidance: where to point

**Gravity turn (stage 1).** Point along the air-relative velocity: it needs no computation beyond the frame change.
This is open loop with respect to the target orbit. Stage 1 doesn't know where it is going; it just flies a
structurally benign path. All the targeting happens on stage 2.

**PEG (stage 2): Powered Explicit Guidance.** This is the family of algorithms used from the Space Shuttle onwards.
The idea:

- *Steering law.* The radial (up/down) share of the thrust direction varies linearly in time,
  `f_r(t) = A + B·t + C(t)`. The term C(t) cancels gravity minus the centrifugal effect of the horizontal speed. This
  "linear tangent" form is close to the optimal (minimum-propellant) steering for a burn in a vacuum.
- *Targets.* At cutoff the stack must be at the target radius r_T, with zero vertical speed, at the target
  horizontal speed v_T.
  - With a kick stage, r_T is the transfer-orbit perigee (200 km) and v_T is the perigee speed of the 200 x 500 km
    ellipse.
  - Without one, both describe the circular orbit.
- *Solution.* Given the current state, the acceleration and the exhaust velocity, the rocket equation gives
  closed-form integrals of thrust over the remaining burn. Two linear equations then yield A and B: one for "vertical
  speed zero at cutoff", one for "radius r_T at cutoff".
- *Time to go.* The remaining burn time T comes from the angular momentum still to be gained
  (`r_T·v_T − r·v_t`), converted into a delta-v and then into a burn time with the rocket equation. A, B and T are
  iterated together.
- *Closed loop.* The solution is recomputed every second from the current state. Any error so far (thrust
  dispersion, trajectory deviation) is corrected automatically. During the last 8 s the coefficients are frozen,
  because the equations become ill-conditioned as T → 0. Cutoff happens at the predicted time.

**Plane steering.** PEG works in the plane of the target orbit. Each cycle, the flight software redefines that
plane as "through the current position with the target inclination". The orbit's orientation around the Earth's axis
(its RAAN) is left free, which is normal for an SSO launch at a chosen time.

An out-of-plane thrust share `f_n = −v_n / (a · t_go)` (limited to 30 %) removes any sideways speed by cutoff. At the
pad, the Earth's rotation gives an out-of-plane speed of ~90 m/s.

**J2 apogee correction (kick-stage missions).** Every PEG cycle, the software:
1. estimates the insertion state: target perigee, ahead along the plane by the distance still to fly;
2. propagates it on board with J2 gravity (RK4 integration with 10 s steps; about 300 steps, trivial for a CPU)
   until the vertical speed turns negative, which is the apogee actually reached;
3. moves its aim point by the miss and rebuilds v_T.

In the reference mission the aim converges to a sphere-formula apogee of 487 km, which J2 then brings to 500 km.

**Coast timing.** From the current state the software computes the time to apogee, using Kepler's equation for the
osculating ellipse. From the speed change needed there (circular speed minus apogee speed) it computes the burn time
with the rocket equation. Ignition is at apogee time minus half the burn time.

**Circularization: velocity-to-be-gained steering.** The kick stage thrusts along
`v_g = (circular speed at the current radius, along the local horizontal) − (current velocity)`. As the burn
proceeds, v_g shrinks and turns. The vehicle follows it, and cutoff comes when |v_g| < 0.1 m/s.

It is simple and robust:
- if the burn starts slightly before apogee, the remaining climb rate is part of v_g and gets cancelled too;
- near the end the direction of v_g becomes noisy, so the last 0.2 m/s are flown on a held attitude.

### 5.4 Attitude control: how to point

The attitude controller receives the commanded thrust direction d and makes the body x-axis (the nose) point along
it.

1. **Error.** The rotation vector from the nose to d is converted into body axes. Its y and z components are the
   pitch and yaw errors.
2. **Rate command.** `ω_cmd = (ωn / 2ζ) · error`, limited to 5°/s on TVC and 2°/s on reaction jets. This "rate
   limited PD" means large errors produce a steady slew rather than a violent one.
3. **Acceleration and moment.** `α_cmd = 2ζωn · (ω_cmd − ω)`, then `M = I · α_cmd`, using the current inertia. The
   loop natural frequency is ωn = 2.5 rad/s on TVC (0.5 rad/s on jets), and the damping ζ = 0.8.
4. **Actuator allocation.**
   - *TVC* (stage 1 or 2 burning): the engine must produce M = −T · l · sin(δ). Here T is the thrust and l the
     distance from the CG to the gimbal, which shrinks as propellant drains. Solve for the gimbal angle δ and clip it
     to ±6°.
   - *Reaction jets* (coasts, kick stage): apply M directly, clipped to ±50 N·m.
   - *Roll* always uses the jets. They keep the body y-axis aligned with the orbit-plane normal, so the vehicle does
     not spin.

Because the gains are expressed as a natural frequency and the moment is computed from the actual inertia, thrust
and lever arm, the same loop works from lift-off to kick stage. This is "scheduling" on the vehicle's own physical
parameters, with no gain tables.

The aerodynamic instability (3.5) acts as a disturbance that the TVC loop rejects.

### 5.5 Parameters

All are in `LvParams` (see `lv_gnc.h`). Override any of them from the command line with `--set name=value`.

| Parameter | Default | Meaning |
|---|---|---|
| `target_alt` | 500 km | Final circular altitude (`--alt`) |
| `insert_peri` | 200 km | Transfer-orbit perigee; the kick stage is used when it is below target_alt (`--peri`) |
| `target_incl` | 97.4° | Inclination (`--incl`) |
| `southward` | 1 | Launch toward the south (1) or north (0) |
| `kick_t`, `kick_deg`, `kick_rate` | 8 s, 4°, 1°/s | Pitch kick: delay after release, angle, rate |
| `wn`, `zeta`, `rate_max` | 2.5 rad/s, 0.8, 5°/s | TVC attitude loop |
| `wn_rcs`, `rate_max_rcs`, `rcs_max_py` | 0.5 rad/s, 2°/s, 50 N·m | Reaction-jet pitch and yaw loop |
| `wn_roll`, `rcs_max` | 1 rad/s, 50 N·m | Roll loop |
| `gimbal_max` | 6° | Gimbal travel |
| `fairing_alt`, `fairing_qbar` | 110 km, 50 Pa | Fairing jettison conditions |
| `sep_delay`, `ign_delay` | 1 s, 3 s | After a cutoff: separation, next ignition |
| `peg_cycle`, `peg_freeze` | 1 s, 8 s | PEG update interval; stop updating below this time to go |
| `fn_max` | 0.3 | Maximum out-of-plane thrust share |
| `kick_thrust`, `circ_tol` | 150 N, 0.1 m/s | Kick-stage thrust (for the timing); circularization cutoff |
| `ve[3]`, `x_eng[2]` | Isp × g0; 18 m, 5.8 m | Exhaust velocities; gimbal positions |

---

## 6. The simulation harness

File: `lv/fly.py` (with `lv/fsw.py` for the binding).

**Loop.** JSBSim integrates at 120 Hz. Every second step (60 Hz) the harness does the following:
1. builds the sensor structure from JSBSim's state (converting feet, pounds and slugs to SI, and NED angles to the
   ECI attitude matrix);
2. calls `LV_Step`;
3. applies the commands:
   - throttles;
   - gimbal angles through the actuator model;
   - reaction-jet moments;
   - discrete events, by zeroing point masses and tanks, or releasing the hold-down.

**Binding.** The C structures are mirrored as ctypes structures. At load time their sizes are compared with
`LV_*Size()` functions exported by the library. A mismatch, for example after editing the header without updating
Python, stops the run instead of silently corrupting data.

**Stop.** The run ends at ground impact, at `--tmax`, or `--coast` seconds after the final burn.

**Outputs** in `--out`:
- `trajectory.csv`: every 0.5 s, SI units (km, m/s, kPa, deg, N·m, kg, kN). Columns:

| Column | Meaning |
|---|---|
| `t_s`, `mode` | Time since ignition; flight mode number (5.2) |
| `alt_km` | Altitude above the WGS84 ellipsoid (geodetic) |
| `r_alt_km` | Distance from the Earth's centre minus 6378.137 km: the "altitude" orbits are quoted in |
| `downrange_km` | Great-circle distance from the pad (it folds back after half a revolution) |
| `v_inertial_mps`, `v_air_mps`, `mach`, `qbar_kpa` | Speeds, Mach, dynamic pressure |
| `alpha_deg`, `beta_deg`, `theta_deg` | Angle of attack, sideslip, pitch attitude above the local horizontal |
| `att_err_deg` | Angle between the nose and the commanded direction |
| `gimbal_pitch_deg`, `gimbal_yaw_deg` | Actual gimbal angles of the burning stage-1 or stage-2 engine |
| `rcs_roll_nm`, `rcs_pitch_nm`, `rcs_yaw_nm` | Reaction-jet moments |
| `roll_rate_dps`, `mass_kg`, `thrust_kn`, `accel_g` | Roll rate, mass, total thrust, total specific force |
| `tgo_s` | Time to go: PEG cutoff, kick ignition (during the coast), or burn end (during the kick burn) |
| `vn_mps` | Out-of-plane inertial speed |
| `perigee_km`, `apogee_km`, `sma_alt_km`, `incl_deg` | Osculating orbit (sphere formulas, altitudes above 6378.137 km) |

- `summary.txt`: events, final orbit, propellant left, max q.
- `lv/plot.py <folder>` → `overview.png` (the figure at the top of this README).

---

## 7. Results of the reference mission

### 7.1 Timeline

Defaults: 500 km, 97.4°, from Mahia. About 35 s of computing.

| T+ (s) | Event | Altitude | Inertial speed | Notes |
|---|---|---|---|---|
| 0 | Ignition, release | 0 | 361 m/s | The pad's own speed from the Earth's rotation |
| 8 | Pitch kick starts | 0.3 km | | |
| 16 | Gravity turn | 0.7 km | 369 m/s | 83 m/s relative to the air |
| 49 | Mach 1 | 6.6 km | | |
| 62 | Max q, 35.6 kPa | 10.9 km | | Mach 1.5, α·q 19 deg·kPa at most |
| 150 | Stage-1 cutoff | 82 km | 2.74 km/s | Pitch 29°, 99 km downrange, 5.6 g just before |
| 151 / 153 | Stage-1 separation / stage-2 ignition | 86 km | | |
| 172 | Fairing jettison | 110 km | | |
| 428 | Stage-2 cutoff | 213 km geodetic (200 km radius) | 7.87 km/s | Transfer orbit 200 x 487 km (aimed low for J2), 36 kg propellant left, 1270 km downrange |
| 429 | Kick-stage separation, coast | | | 44 min |
| 3073–3200 | Kick burn, 127 s | ≈513 km geodetic | 7.52 → 7.61 km/s | 6 kg of 20 kg propellant used |
| 3200 | Orbit | | | **497.8 x 503.0 km, 97.394°** |

The geodetic altitude in the plot (≈213 km at stage-2 cutoff) is higher than the orbit altitude (200 km). At about
50°S the ellipsoid surface lies ~13 km closer to the Earth's centre than the equatorial radius used for orbit
altitudes.

### 7.2 Accuracy

- **Inclination:** 97.394° against 97.40° (0.006°).
- **Orbit shape:** right after the burn the osculating orbit is 497.8 x 503.0 km (eccentricity 0.0004).
- **Over the following orbit** (`--coast 5800`): the altitude (radius − 6378 km) ranges 502.7–517.8 km, and the
  osculating semi-major axis 495.5–514.4 km, **mean 504.9 km**.
  - The ripple is J2 acting on a circular polar orbit, not eccentricity left by the guidance.
  - The ~5 km offset of the mean comes from circularizing the osculating orbit. Targeting mean elements would remove
    it.
- **Control:**
  - gimbal under 0.8° throughout;
  - attitude error under 1° in steady flight;
  - a 23° step at PEG start: the first PEG solution wants a much flatter attitude than the gravity turn left. The
    vehicle slews over in ~5 s at 5°/s;
  - a 4.6° step at kick ignition.

### 7.3 Earlier results that shaped the design

| Run | Result | Lesson |
|---|---|---|
| Stage 2 straight to 500 km, payload 250 kg, kick 2.5° | Propellant ran out; perigee deep inside the Earth | The vehicle cannot do 500 km without a kick stage (energy: needs ~29 MJ/kg, has ~28) |
| Kick angle sweep 2.5–7° (500 km) | Stage-1 cutoff from 98 km/44° (2.5°) to 52 km/11° (7°); max q 33 → 42 kPa | Flatter is better for orbit energy but costs structural load. 4° chosen |
| 250 km circular, no kick stage | 248.6 x 250.7 km, 97.394°, 7 kg left (payload 250 kg) | First closed-loop orbit |
| Kick stage without the J2 correction | Circular at 518 km | J2 shifts the apogee by ~18 km over the coast. Hence the on-board prediction |
| 250 km, no kick stage, current vehicle (`--peri 0`) | 249.3 x 251.1 km, 42 kg left | Still works; more margin, as the payload is lighter |

---

## 8. Things that went wrong along the way (and what they teach)

- **The rocket exploded off the pad.** It reached 950 m and 120 kPa two seconds after release, which is impossible.
  - JSBSim's initial altitude refers to the **CG**, not the base. Set to 0.5 ft, it put the pad contacts 8.4 m
    underground.
  - The ground springs then launched the vehicle like a catapult.
  - Fix: compute the initial height from the CG so the contacts start 3 cm above the pad.
- **Geodetic vs geocentric latitude.** Converting JSBSim's local NED frame to ECEF needs **geodetic** latitude (the
  local vertical of the ellipsoid). Geocentric latitude gave 2 ft/s errors, which the frame check caught.
- **Inclination 97.07° instead of 97.40°.** The target plane had been fixed through the pad at T+0. The Earth's
  rotation carries the vehicle sideways out of that plane, so cancelling the velocity alone is not enough.
  Redefining the plane every cycle through the current position fixed it.
- **PEG diverges when the target is impossible.** When stage 2 lacked the energy, PEG asked for more burn time than
  the propellant allowed. Its solution then went wild (attitude errors over 100°). Real implementations guard
  against this (section 9).
- **J2 matters for a coast of half an orbit** (section 3.8).

---

## 9. Known limits and next steps

| Area | Status | Next |
|---|---|---|
| Navigation | Truth from the simulator | IMU model (gyro and accelerometer errors), navigation filter, GNSS |
| Throttling | None: 5.6 g (stage 1), 5.3 g (stage 2) | Acceleration limit, max-q throttle bucket |
| Robustness | PEG diverges on infeasible targets | Burn-time guard, graceful degradation |
| Transients | 23° step at PEG start | Pre-point on the first PEG solution during staging |
| Environment | No wind, no gusts | Wind profiles, gust response, α·q margins |
| Structure | Rigid vehicle, no propellant slosh | Bending modes and slosh: the classic TVC design problems |
| Targeting | Osculating circularization (≈5 km mean offset) | Mean-element targeting |
| Dropped stages | Disappear at separation | Fly them on (debris, recontact checks) |
| Vehicle data | Approximate public figures | Better aero tables, engine data |

Downstream: hand the injection state to SatObject (astrogator), and possibly reuse the CesiumJS viewer from
`~/rocket-simulation` for 3D replay.

---

## 10. Step 1: the J246 example

    PYTHONPATH=.pylib python3 fly_j246.py               # the stock script (ends at T+420 s)
    PYTHONPATH=.pylib python3 fly_j246.py --end 1200    # past its end: it falls back (impact about T+648 s)

Outputs: `results/j246/trajectory.csv` (SI units) and `overview.png`.

The J246 model is described by its authors as "rough, educational, ALPHA". It shows the JSBSim machinery we then
reused:
- ignition sequence and hold-down release;
- booster, escape-tower and core staging by dropping point masses;
- gimballed engines;
- guidance modes.

It does not reach orbit:
- its pitch program is horizontal by T+250 s at only 2.2 km/s;
- the core burns out at 5.0 km/s;
- the upper stage (0.6 MN on 220 t) can't make up the rest before it falls back.

That is a property of the example, not of JSBSim. The Electron-class work above reaches orbit with the same
simulator.

Main J246 results:
- lift-off T+12.5 s;
- max q 34 kPa at T+61 s (8.8 km, Mach 1.24);
- staging: boosters T+134 s, escape tower T+172 s, core T+398 s.
