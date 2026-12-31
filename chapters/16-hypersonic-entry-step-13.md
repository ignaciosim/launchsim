*launchsim · [Contents](../README.md#contents) · [← 15. Terminal-area energy management (step 12)](15-terminal-area-energy-management-step-12.md) · [17. The whole return: from orbit to the runway (step 14) →](17-the-whole-return-from-orbit-to.md)*

## 16. Hypersonic entry (step 13)

Entry is the phase that starts the whole return. After the deorbit burn the vehicle coasts for about half an orbit to
the **entry interface** (120 km). It arrives there at 7.9 km/s inertial, about 7.5 km/s relative to the rotating
Earth, more than 12,000 km from the runway. About half an hour later it must be at the **TAEM interface**: Mach 2.5,
near 29 km, about 110 km from the end of the heading-alignment circle, heading for it. Chapter 15 takes over from
there.

On the way it must:
- shed about 97 % of its kinetic energy;
- keep the nose below the heating its material can take;
- keep the load and the dynamic pressure within the structure's limits;
- fly a ground track that is known only roughly when it starts.

It does all this unpowered, in plasma blackout for most of the time, with control effectors that change as the air
thickens. The flight software is a third program, `fsw/sp_ent.c`. It is built into the same library as TAEM and
landing (`libsp_alg.so`), and hands over to them in the same simulation.

The entry is a **generic demonstrator**, built from public data: the HL-20's published lines (chapter 13), and the
Shuttle's published entry-guidance concept. The framing is a civil one: returning experiments or products from orbit
to a runway.

### 16.1 What changes from the capsule

Chapter 12's capsule and this vehicle steer the same way, by banking the lift about the velocity vector (12.1, idea 5).
Four things are different:

| | Capsule (chapter 12) | Spaceplane |
|---|---|---|
| Hypersonic L/D | 0.25 | 1.4 |
| Range from entry interface | ~2,000 km | 7,000 to 12,000 km (a quarter of the way round the Earth) |
| Crossrange | ~100 km | ~1,000 km |
| Trim | Fixed by the CG offset; only bank is controlled | Angle of attack is flown (elevons, body flaps); bank, α and sideslip are all controlled |
| Effectors | Jets throughout | Jets, then surfaces as the air thickens |
| Guidance | Numerical predictor-corrector | Drag tracking against an on-board reference (16.4) |

**Why drag tracking here.** A predictor-corrector would work too, and most modern designs use one. But a lifting
entry's range comes almost entirely from one quantity, the drag history, and that leads to a guidance law with a
closed-form range and constraints written directly into the reference. That law is the Shuttle's. It is short enough
to read in full (16.4), every constraint in it is visible as a line on a chart (16.3), and it says a lot about how
the vehicle flies.

### 16.2 The entry interface: what the deorbit burn sets

The orbit is 400 km circular (chapter 13). A retrograde burn of Δv lowers the far side of the orbit. Half an orbit
later the vehicle crosses 120 km with a speed and flight-path angle that follow from Δv alone (Kepler, `ei_from_deorbit`
in `lv/sp_entry.py`):

| Deorbit burn | Inertial speed at 120 km | Flight-path angle | What happens |
|---|---|---|---|
| 90 m/s | 7910 m/s | −0.78° | Skips: bottoms out at 96 km wings level and climbs back out of the atmosphere |
| 95 m/s | 7906 m/s | −0.98° | Skips |
| 105 m/s | 7896 m/s | −1.29° | Flies: nose peak 109 W/cm² |
| **115 m/s (nominal)** | 7886 m/s | −1.54° | Flies: 125 W/cm² |
| 130 m/s | 7872 m/s | −1.85° | Flies: 158 W/cm² |
| 150 m/s | 7853 m/s | −2.21° | Too steep: the first pull-up reaches 191 W/cm² at the nose, and the guidance cannot win back the energy lost (it lands 3.5 km short of the runway) |

The usable corridor in burn size is about 100 to 130 m/s; the nominal sits in the middle of it. A real burn is
accurate to a fraction of a metre per second. The ±3 m/s cases of the campaign are a large error.

**The Earth turns underneath.** The vehicle's speed relative to the air is its inertial speed minus the Earth's
rotation at that latitude: up to 465 m/s at the equator, about 400 m/s here when flying east. Two consequences:

- **Lift is needed for less than it seems.** What holds a vehicle up at 7.5 km/s relative to the ground is not
  7.5 km/s but its inertial speed: centrifugal relief comes from the inertial horizontal velocity. At 7.9 km/s inertial
  at 60 km the vehicle is just above circular speed (7.85 km/s there). Gravity less centrifugal relief starts near
  zero, not near 1 m/s² as the Earth-relative speed would suggest. The first 6-DOF flight's guidance used the
  Earth-relative speed: its lift demand was wrong by exactly that much, and it overshot.
- **The direction of approach matters.** The same entry flies farther heading east than west. The planner (below)
  accounts for this, so the campaign's approach azimuths all arrive.

**The ground plans the entry interface.** The entry interface is placed on the great circle through the HAC exit
that arrives with the wanted approach azimuth (60° nominally, from the south-west on an ascending pass of the 45°
orbit). How far out to put it is the ground's choice, made as the capsule's deorbit planning was (12.5), with the
flight software's own prediction:

1. Fly the vehicle from a trial distance through the pre-entry phase (16.5), to the start of the drag-tracking glide.
2. At that point, add the flight software's own range prediction at range factor 1 (16.4).

The sum is the distance that puts the vehicle in the middle of its range envelope: 12,040 km for the nominal
case. In real operations the same calculation would pick the deorbit-burn time; here the entry interface is placed
directly, and the orbit phase is left to step 14.

### 16.3 The corridor

![The nominal entry](../docs/entry_nominal.png)

*The nominal entry. Top left: the ground track from the entry interface to the runway, with the bank reversals. Top
right: altitude against Earth-relative speed with the corridor's walls. Middle: drag against speed, with the
reference the guidance tracks; bank angle and heading error against time. Bottom: heating, dynamic pressure and load;
angle of attack, sideslip and body flap; the hand-over from jets to surfaces.*

The top-right panel is the most useful chart in entry. Every constraint becomes a line in the altitude–speed plane:

- **Nose heating.** The Sutton–Graves relation (12.1, idea 3), q̇ = K·√(ρ/R<sub>n</sub>)·V³, with R<sub>n</sub> 0.10 m.
  At each speed there is a density, and so an altitude, below which the nose sees more than the limit (110 W/cm²
  here). That altitude is the **heating wall**.
- **Dynamic pressure** (8 kPa) and **load** (2.5 g): two more walls, lower down and at lower speed.
- **Equilibrium glide.** At each speed there is an altitude where lift, wings level, just balances gravity less the
  centrifugal relief. Above it the vehicle cannot stay up: it sinks into denser air until the lift is enough. This is
  the corridor's **ceiling**. With bank, the vehicle flies below it.

The flight is a path between the ceiling and the walls. Its first minutes, the **first pull-up**, are where it comes
closest to the heating wall: the vehicle falls into the atmosphere at −1.6° until the lift can stop the fall. The
deeper the entry angle, the deeper the dip (16.2).

**Why a lifting body's nose runs hot.** This vehicle's wing loading (mass over reference area) is 1.3 kPa, a
quarter of the Shuttle's. A light vehicle slows higher up, in thinner air, which is good for the belly. But the nose
radius is small (0.10 m against the Shuttle's ~0.6 m), and the stagnation heating goes as 1/√R<sub>n</sub>. The
nose cap is the hot part, at 110–140 W/cm² in the campaign (158 W/cm² with the steepest planned burn): an
ultra-high-temperature ceramic or an ablator (13.2 already said so).

The nominal flight shows one more feature of the pull-up: the vehicle **overshoots**. Pulled up wings level from
−1.6°, it climbs from 77 km back to 89 km before the guidance's 80° of bank brings it down again (the bump near
7300 m/s). Lifting entries all have this long-period oscillation (a phugoid in altitude); the drag-tracking law
damps it within one cycle.

### 16.4 Guidance: drag is range

Along the flight path, the drag acceleration D is what slows the vehicle: dV/dt ≈ −D. The distance flown while
slowing from V to V<sub>end</sub> is therefore

  range = ∫ V dt = ∫ V dV / D.

**If the vehicle can be made to fly a drag profile D(V), the range is known in advance, with no prediction.** This is
the Shuttle's entry guidance in one line. It has three parts.

**1. The reference drag profile.** It is a function of speed, built from the corridor:

  D<sub>ref</sub>(V) = min( D<sub>heat</sub>(V), D<sub>qbar</sub>(V), D<sub>load</sub>(V), k · min( D<sub>eq</sub>(V, σ₀ = 40°), 6 m/s² ) )

- D<sub>heat</sub>, D<sub>qbar</sub> and D<sub>load</sub> are the drag the vehicle would have on each wall. Never
  asking for more keeps it inside the corridor.
- D<sub>eq</sub> is the drag of an equilibrium glide at 40° of bank: a comfortable middle of the corridor.
- The 6 m/s² cap is a constant-drag segment at lower speeds.
- **k, the range factor**, is the one free parameter. A larger k means more drag at every speed, so less range.

The range of a profile is the integral above. It is evaluated on board by a 40-point trapezoid
(`SE_RangePredict`, about 100 operations). Once per second the software finds the k that makes the predicted range
equal to the range to go, by bisection within 0.3–3. This is the "predictor", and it needs no integration of the
equations of motion: the profile is the trajectory.

**2. The transition.** Below 1500 m/s the profile changes shape: drag falls linearly with kinetic energy to the TAEM
interface's drag (at 6 kPa of dynamic pressure, Mach 2.5). For a drag linear in energy the range integral has a
closed form, so the software solves for the drag *now* that covers the remaining range exactly, each cycle. The
solution is bounded to 0.6–1.5 × the TAEM drag (16.7, lesson 2).

**3. Tracking the profile.** The vehicle's drag is changed through its altitude. Bank changes the vertical lift, which
changes the sink rate, which changes the density, which changes the drag. Drag goes roughly as e<sup>−h/H</sup>
(H ≈ 7.2 km), so a sink rate ḣ changes it at a rate Ḋ/D = −ḣ/H. Differentiating twice gives a second-order
system in drag, with the vertical lift L·cos σ as its input. The tracking law places its poles:

  (L/D)·cos σ = g<sub>eff</sub>/D + (ω²H/D²)(D − D<sub>ref</sub>) − (2ζω/D)(ḣ − ḣ<sub>ref</sub>) + k<sub>i</sub>∫(D − D<sub>ref</sub>)/D<sub>ref</sub> dt

- g<sub>eff</sub> is gravity less the centrifugal relief of the *inertial* speed (16.2).
- ḣ<sub>ref</sub> = −H·(Ḋ<sub>ref</sub>/D<sub>ref</sub> − 2V̇/V) is the sink rate the profile itself asks for.
- The natural frequency is ω = 0.04 rad/s (a period of about 2½ minutes) and the damping ζ = 0.7.
- The integral term (16.7, lesson 3) removes the error left standing by the approximations.

The bank magnitude is then acos((L/D)<sub>cmd</sub> / (L/D)<sub>measured</sub>), limited to 80°. The measured L/D comes
from the accelerometers, which measure lift and drag directly: the specific force along and across the velocity.

**4. The sign: bank reversals.** Any bank turns the vehicle as well as lowering it. The software keeps the heading
error to the target within a deadband: 10° at high speed, widening to 17.5° at 1000 m/s (the turn rate for a given
bank grows as the vehicle slows). When the heading error leaves the deadband on the side the bank is pushing it, the
bank is reversed through wings level. The bank-angle panel of the figure shows the zigzag, and the ground track
marks each reversal.

**The angle of attack is not a guidance variable here.** It follows an I-load against speed: 26° above 4.5 km/s
(high drag and the lowest heating on the belly), falling linearly to 16° at 760 m/s, where TAEM picks up. The Shuttle
modulated α a few degrees around its schedule to track drag faster. That is not done here (16.11).

### 16.5 The phases

| # | Mode | What the software does | Leaves when |
|---|---|---|---|
| 2 | PRE | Wings level at the α profile, on jets; waits for the air | Drag > 0.5 m/s² and the sink rate has been stopped (ḣ > −20 m/s) |
| 3 | GLIDE | Drag tracking against the reference profile, range factor once per second, bank reversals | V < 1500 m/s |
| 4 | TRANS | Drag tracking against the transition profile, solved each cycle from the range to go | V < 760 m/s (Mach 2.5) |
| 5 | DONE | Jets off; hands over to TAEM (`sp_alg`) | |

Modes 0 and 1 (ORBIT, BURN) fly the deorbit when a burn is uplinked (17.3); from the entry interface the software starts in PRE.

**Pre-entry.** At 120 km the drag is a few thousandths of a metre per second squared. Tracking a drag profile would be
meaningless, and banking would only waste lift that is needed to stop the fall. So the vehicle holds wings level at
26° until the first pull-up is over: about four minutes and 1,900 km. Starting to track early was the first mistake
made (in the 3-DOF prototype): the guidance saw too little drag, banked 80° to get more, and dived through the
heating wall.

### 16.6 Attitude control at hypersonic speed

The guidance asks for a bank about the velocity vector and an angle of attack. The control turns them into body-rate
commands, moments, and then jets and surfaces.

**Rate commands.** Three parts are added:
- the bank rate (proportional to the bank error, limited to 5°/s), about the **velocity vector** expressed in body
  axes;
- pitch: k<sub>α</sub>·(α<sub>cmd</sub> − α) plus an integral of it; yaw: k<sub>β</sub>·β, to keep the sideslip at zero;
- the velocity vector's own turn rate, so that the body follows the flight path as it curves.

Rolling about the velocity vector, not about the body x-axis, matters at 26° of angle of attack. A body-axis roll
there trades angle of attack for sideslip: at 26°, 44 % of the roll rate becomes sideslip rate. TAEM learned the same
lesson at 16° (15.5).

**Moments, then effectors.** The moment demand is the inertia times a rate-error gain on each axis. It is split
between jets and surfaces by the estimated dynamic pressure, separately per axis:

| Axis | Jets | Surfaces | Hand-over (dynamic pressure) |
|---|---|---|---|
| Roll | Four jets per direction (3.6 N·m a pair) | Elevons, differentially (as ailerons) | 300 → 700 Pa |
| Pitch | Four jets per direction (8.1 N·m a pair) | Elevons, collectively, about the trim table | 700 → 1300 Pa |
| Yaw | Two jets per direction (8.4 N·m a pair) | None | Jets to the end of entry |

**Why yaw stays on jets.** At entry angles of attack the rudder sits in the body's shadow (13.4). The ailerons make
yaw as well as roll, and at α 26° the yaw is the larger: about −0.0010 per degree against +0.0008 per degree of roll
(the **adverse yaw** of a hypersonic aileron). The yaw jets therefore do two jobs: they keep the sideslip at zero,
and they cancel the ailerons' yaw. This is how the Shuttle flew, with its aft yaw jets active down to Mach 1.

**Trim comes from tables.** Elevon and body-flap trim against α, computed on the ground from the vehicle model
(`entry_tables` in `lv/spfsw.py`). The body flap follows a schedule, 0° at α 26° up to 20° at 16°, and the elevon
trims what is left. The pitch control adds its increment to the trim elevon. As in TAEM, these tables are a
configuration file in a real system, not code.

**The jets.** The demand on each axis goes through the same select-and-modulate scheme as the launcher's (6.13):
- **Selection:** a table of jet groups per axis and direction, using the primary pair first and the second pair only
  when one pair is not enough.
- **Pulse modulation:** a sigma-delta modulator per axis, with a 4 ms minimum on-time and a 0.3°/s rate deadband,
  so the jets fire in short pulses.

In JSBSim the twelve jets are twelve external forces at their places on the body (`rcs_xml` in `lv/spaceplane.py`),
so the moments, and the couplings between axes, come out of the geometry.

### 16.7 Lessons from getting it to fly

The 3-DOF prototype flew within days. The 6-DOF flight took longer. Five things went wrong, each instructive:

1. **The Earth's rotation is not a detail.** The first 6-DOF entry stopped closing on range. Its guidance computed
   the centrifugal relief from the Earth-relative speed, missing the ~400 m/s the Earth adds when flying east. The
   lift demand was wrong by up to 1 m/s², about 20 % of the drag. Fixed in the tracking law (inertial speed) and in
   the predictor (the Earth's rotation along the track).
2. **A range-solved transition can ask for a dive.** Close to the end, a small range error makes the closed-form
   transition ask for enormous drag (28 m/s² against 7 m/s² flown). The bank went to 80°, and the vehicle reached the
   TAEM interface at −19° of flight-path angle. The remaining range error is TAEM's to absorb (it has S-turns and a
   choice of circle). Bounding the transition drag to 0.6–1.5 × the TAEM drag fixed it.
3. **The linear law leaves a standing error.** The drag stayed 5–10 % below the reference for minutes: H and the
   exponential atmosphere are approximations. An integral on the relative drag error removed it.
4. **Below Mach 3 the trim moves.** The vehicle lost pitch control at Mach 2.7 and tumbled. The trim tables are
   computed at Mach 10. Below Mach 3 the aerodynamic model blends from the Newtonian to the supersonic model (13.4).
   There the lower body flaps, at 20° for α 16°, give a growing nose-down moment, which the elevons could not
   cancel. Two changes fixed it. The body flaps now open as a **speedbrake**: the upper pair opposite the lower pair.
   The upper pair has no effect in the hypersonic shadow, and below Mach 3 it balances the lower pair's moment. And an
   integrator on the pitch moment demand tracks the trim change. TAEM's speedbrake-as-trimmer (15.5) is the same idea,
   arrived at from the other end.
5. **A predictor fixed at one entry is not a plan.** The prototype's entry ranges (7,000–7,600 km) were wrong in 6-DOF
   by thousands of kilometres. Once the Earth's rotation was in, the profile's equilibrium drag near orbital speed
   became tiny, and the predicted range enormous (17,000 km). The pull-up leaves the vehicle well below that
   equilibrium; it would have to climb to fly it. The profile's gravity term is therefore floored at 1 m/s². And the
   entry interface is now planned for each approach (16.2), as it would be in operations.

### 16.8 Results

The nominal return, from the entry interface to the stop:

| Event | Time | Altitude | Speed | Range to the TAEM interface |
|---|---|---|---|---|
| Entry interface | 0 s | 120 km | 7541 m/s (Earth-relative) | 12,040 km |
| Glide (drag tracking) starts | 259 s | 77 km | 7478 m/s | 10,112 km |
| Peak nose heating, 125 W/cm² | 263 s | | | |
| Transition | 2047 s | 38 km | 1496 m/s | 114 km |
| TAEM interface | 2157 s | 29 km | 760 m/s, Mach 2.5 | 6 km past it |
| Stop on the runway | about 7½ min later | | | 992 m past the threshold |

Along the way:
- Load stays below 1.4 g, and dynamic pressure below 6.6 kPa (both peak at the end of entry).
- Sideslip stays below 0.07°.
- The bank was reversed 4 times.
- The jets used 353 N·s of impulse: 0.16 kg of hydrazine at a specific impulse of 220 s.

![The spaceplane at peak heating, in the CesiumJS viewer](../docs/cv_sp_peakheat.jpg)

*The nominal return at peak heating in the CesiumJS viewer (chapter 21): 76.7 km, Mach 26.1, nose high at α 26°.*

![The first bank reversal, in the CesiumJS viewer](../docs/cv_reversal.jpg)

*The first bank reversal, at Mach 17 and 65 km over South Australia.*

![Every case](../docs/entry_cases.png)

*Twenty cases. Top left: drag against speed. Each case flies its own drag level, set by the range factor; the
spikes on the left are the first pull-up, before tracking starts. Top right: range to go against time. Bottom: range
left and heading error at the TAEM interface, peak nose heating, and the touchdown sink rate after TAEM and the
landing.*

![The nominal entry in 3D](../docs/entry_3d.png)

*The nominal entry over the globe, with the altitude exaggerated 25 times. Most of the 12,000 km is the drag-tracking
glide.*

`lv/sp_entry_campaign.py` flies twenty cases, each from the entry interface to a stop on the runway. Two kinds of
case:
- **Planned:** the ground plans the entry interface for them (16.2): other approach directions, other burn sizes.
- **Dispersed:** they fly the nominal plan, with something wrong.

| Case | Entry interface | Peak heating | Peak load | Reversals | Jet impulse | At the TAEM interface: range left, heading error | Touchdown sink | Stop past the threshold |
|---|---|---|---|---|---|---|---|---|
| **Nominal** | 12,040 km | 125 W/cm² | 1.33 g | 4 | 353 N·s | −6.0 km, −19° | 0.88 m/s | 992 m |
| *Planned:* | | | | | | | | |
| Approach from the south (az 30°) | 12,353 km | 131 | 1.38 | 3 | 362 | −7.6, −13° | 0.84 | 992 |
| Approach from the west (az 100°) | 11,932 km | 125 | 1.35 | 4 | 338 | −5.6, −22° | 0.86 | 992 |
| Approach from the north-west (az 150°) | 12,323 km | 137 | 1.38 | 3 | 362 | −7.5, −17° | 1.19 | 992 |
| Deorbit burn 105 m/s | 12,626 km | 109 | 1.26 | 3 | 452 | −8.7, +10° | 1.19 | 992 |
| Deorbit burn 130 m/s | 11,357 km | 158 | 1.27 | 3 | 362 | −7.4, +10° | 1.19 | 992 |
| *Dispersed (nominal plan):* | | | | | | | | |
| Entry interface 200 km long | 12,240 km | 125 | 1.29 | 3 | 358 | −8.1, −13° | 1.19 | 992 |
| Entry interface 200 km short | 11,840 km | 125 | 1.38 | 4 | 350 | −5.3, −20° | 1.19 | 992 |
| Heading error +1° | | 125 | 1.35 | 4 | 340 | −6.0, −20° | 1.19 | 992 |
| Heading error −1° | | 125 | 1.33 | 4 | 342 | −6.7, −19° | 1.19 | 992 |
| Burn 3 m/s under | | 117 | 1.37 | 4 | 372 | −5.1, −21° | 1.19 | 992 |
| Burn 3 m/s over | | 133 | 1.28 | 3 | 352 | −8.5, −9° | 1.19 | 992 |
| Density −15 % | | 124 | 1.36 | 4 | 354 | −6.7, −20° | 1.30 | 1153 |
| Density +15 % | | 126 | 1.32 | 4 | 345 | −6.3, −18° | **2.55** | 788 |
| Axial force −10 % | | 125 | 1.46 | 4 | 374 | −6.7, −5° | 0.71 | 1167 |
| Axial force +10 % | | 126 | 1.25 | 3 | 334 | −6.6, +17° | 1.67 | 831 |
| Normal force −10 % | | 132 | 1.24 | 3 | 374 | −5.9, +19° | 1.83 | 961 |
| Normal force +10 % | | 120 | 1.45 | 4 | 343 | −5.9, −7° | 0.91 | 1019 |
| Pitching moment +0.002 | | 123 | 1.33 | 3 | **1634** | −8.1, −16° | 1.01 | 1001 |
| Pitching moment −0.002 | | 128 | 1.58 | 3 | **1547** | −6.7, −17° | 0.95 | 983 |

What the table says:

- **Every case reaches the TAEM interface 5–9 km past its nominal point, at Mach 2.5 and 29 km.** It then lands.
  The 6 km bias is the predictor's. Its range integral ignores the gravity component along the path, which adds a
  little speed on the way down. A real system would fold it into the I-loads; here TAEM absorbs it (it is 5 % of
  TAEM's own range).
- **The heading error at hand-over is 5–22°,** well inside what TAEM's circle acquisition handles (the TAEM campaign
  started from other bearings, 15.8).
- **The dispersions barely change the entry.** ±200 km of entry-interface range, ±15 % density and ±10 % in either
  force coefficient change the range factor, and the drag tracking absorbs them. A 3 m/s burn error, which is large
  for a real burn, changes the peak heating by ±8 W/cm².
- **The peak heating is set by the first pull-up, not by the guidance.** It depends on the entry angle (burn size)
  and slightly on the approach direction. The guidance holds the rest of the flight below its 110 W/cm² reference.
- **A pitching-moment error costs jet propellant, not control.** An error of 0.002 in the pitching-moment coefficient
  is small, the kind of error a wind-tunnel database carries at Mach 10. Until the elevons take over pitch (at 700–1300 Pa) the jets
  must hold it against the error. That takes 1,550–1,630 N·s instead of 350 N·s, or 0.75 kg of hydrazine. This is
  how the Shuttle's first flight found its famous body-flap surprise: the hypersonic pitching moment was off, and the
  body flap had to deflect about twice as far as predicted. Pitching-moment uncertainty is what sizes the entry RCS
  propellant.
- **The landings differ in sink rate and stopping point, not in whether they land.** The sink rate is set in the
  last seconds, by the flare (chapter 14), so by the air and the aerodynamic dispersions there: the factors apply all
  the way to the ground. Density +15 % gives a hard landing, at 2.55 m/s. It is the worst result of the campaign, and
  it belongs to the landing, not to entry. The landing campaign (14.7) did not disperse density or aerodynamics, and
  the flare's on-board lift model assumes the nominal vehicle in standard air. The cause has not been traced yet; it is
  an open item for chapter 14's laws, where an air-data-based flare (13.6) would see the density directly.

### 16.9 The flight software

`fsw/sp_ent.c` (with `fsw/sp_ent.h`), about 400 lines of C99:

| Part | What it does |
|---|---|
| Interface | **In:** time; latitude, longitude, altitude; Earth-relative velocity (north, east, down); Euler angles; body rates; specific force (accelerometers). **Out:** seven surface commands and twelve jet on-times per cycle, plus a telemetry set: mode, α, β, σ, drag, reference drag, range factor, range to go, heading error, the blending weights, jet impulse |
| Derived quantities | α and β from the velocity in body axes. Drag and lift from the specific force along and across the velocity. Bank σ: the lift direction (body −z) measured against the vertical plane through the velocity. Dynamic pressure estimated as m·D/(S·C<sub>D</sub>(α)); heating from it |
| Range and heading | Target: the HAC exit, from the runway's position and heading. Great-circle range to it less `r_taem`; heading error = azimuth to the target − ground track |
| Reference profile, predictor | `d_shape` (16.4); `SE_RangePredict` (40-point trapezoid, exported so the ground uses the same code); range factor by bisection, once per second |
| Transition | Closed-form drag-in-energy solution, bounded about the TAEM drag |
| Tracking law and reversals | The law of 16.4 with inertial g<sub>eff</sub> and the drag-error integral; bank magnitude from the measured L/D; reversal deadband against speed |
| Control | Bank rate about the velocity vector, α loop with integral, β loop, the velocity vector's turn rate; moments from the rate errors; pitch moment integrator |
| Blending | Weights per axis from the estimated dynamic pressure (smoothstep between the two values of 16.6) |
| Surfaces | Trim tables against α (elevon, body flap) plus the pitch and roll increments; body flaps as a speedbrake |
| Jets | Group table per axis and direction, sigma-delta modulation per axis, minimum on-time; the aileron's adverse yaw added to the yaw demand; all jets off in DONE |

**Parameters** (`SE_Defaults`, overridable from Python, as a configuration file would be): the profile constants
(σ₀ 40°, 6 m/s², 110 W/cm², 8 kPa, 2.5 g, 1500 m/s, 760 m/s, 6 kPa); the tracking gains (ω 0.04 rad/s, ζ 0.7,
H 7.2 km); the reversal deadband (10° to 17.5°); the control gains and blending ranges. The tables of the vehicle (α
profile, L/D and C<sub>D</sub> against speed, trim and control derivatives against α) are filled from the vehicle
model by `entry_tables` in `lv/spfsw.py`, and cached.

**The hand-over.** At DONE the harness sets up the TAEM software (`sp_alg`) with the vehicle's current surfaces as
its starting trim, and switches to it in the same JSBSim run. In a real vehicle both would be modes of one program,
or two partitions of one flight computer, with the same hand-over of state.

### 16.10 Running it

```bash
./build.sh
PYTHONPATH=.pylib python3 lv/sp_entry.py                          # nominal: deorbit burn 115 m/s, approach 60 deg; entry, TAEM, landing (about 1 min)
PYTHONPATH=.pylib python3 lv/sp_entry.py --entry-only             # stop at the TAEM interface
PYTHONPATH=.pylib python3 lv/sp_entry.py --az 150 --dv 130        # another approach, a steeper entry (planned for)
PYTHONPATH=.pylib python3 lv/sp_entry.py --rho 1.15 --dcm 0.002   # denser air and a pitching-moment error (on the nominal plan: use --range)
PYTHONPATH=.pylib python3 lv/sp_entry_campaign.py                 # the twenty cases, the table and the figures (about 30 min)
PYTHONPATH=.pylib python3 lv/sp_entry_campaign.py --replot        # redraw the figures from the saved CSVs
```

The outputs go to `results/sp_entry/`: `entry.csv` (entry interface to the TAEM interface, every 0.5 s) and
`terminal.csv` (TAEM to the stop, as in chapter 15).

The model's dispersion factors are JSBSim properties of the vehicle (`sp/rho-k` on the density seen by the
aerodynamics, `sp/k-cx` and `sp/k-cz` on the axial and normal forces, `sp/dcm` added to the pitching moment), so any
harness can set them.

### 16.11 What is simplified, and what comes next

- **Truth navigation.** The flight software is given the true state. In flight, entry is where navigation is hardest:
  about 40 minutes on the IMU alone since the last star-tracker fix (13.6), through blackout. The IMU's errors become
  entry dispersions. That is the next avionics step, together with flush air data from Mach 3 down.
- **Angle of attack is not used to track drag.** The Shuttle modulated α a few degrees about its schedule, which acts
  faster than bank; here bank does it all.
- **No winds aloft, and a standard atmosphere scaled by a constant.** Real density errors vary with altitude, and
  there are density waves at 60–80 km.
- **The heating is the nose's stagnation point only.** No surface heating, no heat load into the structure, no thermal
  protection model.
- **The planner places the entry interface directly.** In operations the ground chooses the orbit and the time of the
  deorbit burn, and the entry interface follows. Step 14 closes that loop: from the orbit of chapter 13, a deorbit
  burn, the coast, this entry, TAEM and the landing, in one run.
- **The predictor's 6 km bias** is left for TAEM to absorb (16.8).
- **The landing in denser air** is hard (16.8); the flare should use air data.

---

*[Contents](../README.md#contents) · [← 15. Terminal-area energy management (step 12)](15-terminal-area-energy-management-step-12.md) · [17. The whole return: from orbit to the runway (step 14) →](17-the-whole-return-from-orbit-to.md)*
