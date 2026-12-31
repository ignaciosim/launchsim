*launchsim · [Contents](../README.md#contents) · [← 16. Hypersonic entry (step 13)](16-hypersonic-entry-step-13.md) · [18. The flight software as a flight program: cFS (step 15) →](18-the-flight-software-as-a-flight.md)*

## 17. The whole return: from orbit to the runway (step 14)

Chapters 14 to 16 built the return backwards from the runway: landing, then TAEM, then entry. Each started from a
state handed to it. This chapter joins them to the orbit the launch left (chapter 13), and adds the missing pieces
at the front: the ground's deorbit planning, and the flight software that turns the vehicle round and fires the
engine. One run of `lv/sp_mission.py` now flies, in 6-DOF and with one flight-software library:

1. the last 15 minutes in orbit, including a slew to the burn attitude;
2. the deorbit burn;
3. the half-hour coast to the entry interface, including a slew to the entry attitude;
4. the entry (chapter 16);
5. TAEM (chapter 15);
6. the approach, landing and rollout (chapter 14), to a stop.

### 17.1 The mission, end to end

![The whole return](../docs/mission_overview.png)

*Top: the ground tracks of the first five passes used by the campaign, from 15 minutes before the burn to the runway.
The red segments are the burns, and the dots are the entry interfaces. Middle left: the nominal return's altitude and
speed against time. Middle right: the two slews and the burn. Bottom: for every case, the heading error at the entry
interface, how far the actual entry interface fell from the planned one, the range left at the TAEM interface, and
the touchdown sink rate.*

![The return in 3D](../docs/mission_3d.png)

*The nominal return over the globe, with altitude exaggerated four times: the end of the orbit, the burn, the coast
down to 120 km, and the entry to the runway.*

The nominal return, on the first usable pass (the burn 57 minutes after the end of the launch):

| Event | Time from the burn | Altitude | Earth-relative speed | What happens |
|---|---|---|---|---|
| 6-DOF simulation starts | −15:00 | 412 km | 7319 m/s | Nose forward, belly down (as the launch left it); the slew to the burn attitude takes 2 minutes |
| Deorbit burn | 0:00 – 2:29 | 405 km | | 115.0 m/s measured; attitude held within 1.5° |
| Coast | 2:29 | 404 km | 7215 m/s | Slew to the entry attitude (about 150°, 2 minutes); then 28 minutes of coast, jets holding attitude |
| Entry interface | 30:55 | 120 km | 7561 m/s | 4 s and about 26 km from the plan; heading error −6.4° |
| Glide starts | 35:12 | 77 km | 7496 m/s | Pre-entry over (the first pull-up, peak nose heating 130 W/cm²); drag tracking |
| Transition | 64:24 | 38 km | 1498 m/s | |
| TAEM interface | 66:15 | 29 km | 756 m/s, Mach 2.5 | 7.5 km past the nominal point, heading error −11° |
| Outer glideslope | 72:01 | 3.5 km | 128 m/s | 43 m off the centreline, 29 m above the glideslope |
| Touchdown | about 73:31 | 0 | 70 m/s | 164 m past the threshold, 1.15 m/s sink |
| Stop | 73:57 | | | 1034 m past the threshold |

Jet impulse: 7 N·s for the slew and the burn, 16 N·s for the coast, 349 N·s for the entry. That is 0.17 kg of
hydrazine at a specific impulse of 220 s, from the 4 kg on board. The orbital engine used 7.1 kg, leaving 8.9 kg.

### 17.2 The ground segment: deorbit planning

The flight software does not decide when to come home: the ground does, and uplinks a handful of numbers. Here the
ground is the first half of `lv/sp_mission.py`:

1. **The orbit.** The launch (`lv/fly.py --alt 400 --incl 45`) writes the state at its end: inertial position and
   velocity, the Earth's rotation angle, and the orbital-engine propellant left (16.0 kg of 28.5 after
   circularising). The ground propagates it with J2 gravity.
2. **The passes.** Every pass that comes within 1,500 km of the runway in the next two days. Passes come in groups:
   here the ignition times of the first five usable ones fall 1.0, 4.5, 6.1, 7.7 and then 22.7 hours after the end
   of the launch, as the Earth turns under the 45° orbit (top of the figure).
3. **The ignition time, for each pass.** The burn is fixed at 115 m/s, the middle of the corridor (16.2). Its time
   sets where the entry interface falls along the track: one second later moves it about 7 km. The ground solves for
   the ignition time that puts the flight software's own range to go at the entry interface equal to what the vehicle
   can fly from there. That target comes from `sp_entry.plan_range`, for the pass's arrival direction and heading
   error (16.2). A secant on the ignition time converges in 3–5 steps, each a propagation through the burn and the
   coast.
4. **The choice.** The first pass whose heading error at the entry interface is within 10°. The heading error measures
   the crossrange: how far the target lies off the plane the vehicle arrives in. Chapter 16's campaign only tried ±1°.
   This campaign flies passes up to −16°.
5. **The uplink.** The ignition time, the Δv, and the vehicle's mass (`t_ig`, `dv_burn`, `mass`).

The burn is modelled in the planner the way the flight software executes it: thrust held against the inertial
velocity, ended when the measured velocity change reaches 115 m/s. A plan that assumed an impulsive or fixed-direction
burn would not match the flight by tens of kilometres.

**Orbit determination.** A real ground knows the orbit from tracking (radar, or the vehicle's own GNSS, which this
vehicle does not have, 13.6), to some hundreds of metres. Here the 6-DOF simulation starts 15 minutes before the burn
from the ground's propagated state: the ground's knowledge is perfect at that moment. From there JSBSim's own gravity
model flies the orbit, which is not the ground's J2 model, so the actual entry interface differs from the planned one
by 5–80 km (17.4). Two campaign cases offset the true orbit from the ground's by 2 km or 0.5 m/s along the track.

**What is not simulated in 6-DOF** is the coast from the end of the launch to the chosen pass (1 to 23 hours here).
The vehicle does nothing in it but hold attitude, and a day at 120 Hz would take about an hour to compute. It is
propagated.

### 17.3 The flight software: deorbit modes

`fsw/sp_ent.c` gained two modes ahead of entry. They are active only when a burn has been uplinked (`dv_burn > 0`).
Without one, the software starts at the entry interface as in chapter 16.

| # | Mode | What the software does | Leaves when |
|---|---|---|---|
| 0 | ORBIT | Slews on the jets to the burn attitude and holds it: nose against the inertial velocity (the engine thrusts along +x), belly down | Time of ignition |
| 1 | BURN | Engine on; attitude held; integrates the accelerometers along the thrust axis | Measured Δv reaches the uplinked value |
| 2 | PRE | Slews to the entry attitude (α from the profile, wings level about the Earth-relative velocity), then as in 16.5 | Drag > 0.5 m/s², sink stopped, **and below 100 km** |
| 3–5 | GLIDE, TRANS, DONE | As in 16.5 | |

**The slew controller.** Both slews are large: a 180° turn to fly backwards for the burn, then about 150° back to the
entry attitude. Rotating the Euler angles one at a time would wander. The software computes the single rotation that
takes the present attitude to the target attitude: the eigenaxis, from the quaternion of the error rotation. It
commands a body rate about that axis, proportional to the angle left (0.2 /s) and limited to 2°/s. The rate loop and
the jets of 16.6 do the rest. Near 180° the usual quaternion extraction loses precision, so the axis is taken from the
largest diagonal term of the rotation matrix. This is the standard spacecraft slew, the same eigenaxis rotation a
satellite's attitude control uses. The slews and the coast cost 20–25 N·s of jet impulse; the entry costs 350.

**The burn ends on the accelerometers, not on a clock.** The software integrates the measured specific force along
+x and stops at 115 m/s. A weaker engine burns longer, a stronger one shorter, and the velocity change is right
either way. Accelerometer errors would go straight into it: a 100 ppm scale-factor error is 1 cm/s, nothing; a
1 mg bias over 150 s is 1.5 m/s, half of the "burn 3 m/s under" case of 16.8. This is where the IMU's quality enters the
return, before any navigation (16.11).

**The mass estimate.** After the burn, the software updates its mass with the rocket equation, from the measured Δv
and the engine's specific impulse: 197.5 kg × e<sup>−115/(320·g₀)</sup> = 190.4 kg. That matches the plant to 0.1 kg.
The mass matters downstream: it sets the drag the profile asks for at each wall (16.4), and the dynamic pressure
estimated from the measured drag (16.6).

**A trap found on the way.** The first end-to-end flight went straight from the burn to the drag-tracking glide, at
404 km. In the cycle in which the burn ended, the accelerometers still saw the engine's thrust, 0.79 m/s² against
the velocity, which is exactly what drag looks like. Pre-entry's exit test (drag > 0.5 m/s², sink stopped) passed,
and the first pull-up was flown at 80° of bank instead of wings level, with the nose peaking at 143 W/cm² instead of
130. The test now also requires the vehicle to be below 100 km, where drag can be drag. This kind of bug never
shows when phases are tested one at a time from hand-crafted starting states. It is the argument for end-to-end
simulation.

### 17.4 Results

`lv/sp_mission_campaign.py` flies eleven returns, each from 15 minutes before the burn to a stop on the runway:

| Case | Ignition after the launch | Heading error at the entry interface | Entry interface: actual − planned range | Peak heating | Peak load | Jets: orbit, coast, entry | At the TAEM interface: range left, heading error | Touchdown sink | Stop |
|---|---|---|---|---|---|---|---|---|---|
| **Nominal (pass 0)** | 0.96 h | −6.4° | +26 km | 130 W/cm² | 1.55 g | 7, 16, 349 N·s | −7.5 km, −11° | 1.15 m/s | 1034 m |
| Pass 1 | 4.51 h | −16.3° | +27 km | 124 | 1.43 | 7, 15, 355 | −5.0, +17° | 0.89 | 1034 |
| Pass 2 | 6.14 h | −9.9° | −4 km | 119 | 1.49 | 7, 15, 359 | −5.6, −21° | 0.90 | 1034 |
| Pass 3 | 7.74 h | +2.1° | +10 km | 117 | 1.38 | 7, 16, 373 | −8.3, −2° | 1.11 | 1034 |
| Pass 4 | 22.72 h | +9.1° | +79 km | 127 | 1.30 | 7, 16, 363 | −8.7, +4° | 1.15 | 1034 |
| Orbit 2 km ahead of the ground's | 0.96 h | −6.4° | +18 km | 132 | 1.54 | 7, 15, 349 | −7.7, −11° | 1.05 | 1034 |
| Orbit 2 km behind | | | +20 km | 128 | 1.53 | 7, 16, 355 | −7.0, −11° | 0.86 | 1034 |
| Orbit 0.5 m/s fast | | | −46 km | 129 | 1.56 | 7, 15, 345 | −7.0, −15° | 0.83 | 1034 |
| Orbit 0.5 m/s slow | | | +81 km | 131 | 1.50 | 7, 16, 355 | −7.6, −8° | 1.16 | 1034 |
| Density −15 % | | | +26 km | 129 | 1.54 | 7, 16, 347 | −8.1, −11° | 1.90 | 1154 |
| Density +15 % | | | +26 km | 131 | 1.52 | 7, 16, 353 | −6.9, −11° | **2.42** | 827 |

What the table says:

- **Every return lands,** on any of the five passes, from heading errors of −16° to +9° at the entry interface. The
  bank reversals absorb the heading error; the TAEM interface is reached 4–9 km past its nominal point, as in
  chapter 16.
- **The plan is good to tens of kilometres at the entry interface,** without any correction in flight. The planned
  and actual entry interfaces differ by −4 to +79 km. The differences come from JSBSim's gravity model against the
  ground's J2 model over the 45 minutes from hand-over, and from the slew and burn. The guidance's range factor
  absorbs them: chapter 16's campaign showed ±200 km to be harmless.
- **An orbit-determination error in velocity matters more than one in position.** 0.5 m/s along the track moves the
  entry interface by 46–81 km; 2 km in position moves it by only 6–8 km against the nominal. A velocity error changes the
  orbit's period, and so where the vehicle is half an orbit later; a position error just shifts it. This is why orbit
  determination before a deorbit burn is about velocity.
- **The burn is accurate and cheap to point.** The attitude error during the burn stays within 1.5–2.2°: the jets'
  rate deadband. A 2° pointing error wastes 0.06 % of the burn.
- **The density cases land hard again** (1.90 and 2.42 m/s), as in 16.8. That is the landing's open item, not the
  return's.

### 17.5 One flight from liftoff to the stop

![The whole chain](../docs/chain.png)

*One simulation from liftoff to the stop. Top: the ground track. The launch climbs from the launch site and coasts
half an orbit to circularise (black); then the spaceplane holds attitude in orbit (grey), burns over South America
(red), coasts down to the entry interface (purple), and flies the entry across Africa and the Indian Ocean (blue)
to the runway (orange). Middle and bottom: altitude and speed against time from liftoff.*

The same flight in the CesiumJS viewer (chapter 21):

![Lift-off from Mahia](../docs/cv_liftoff.jpg)

*Lift-off from Mahia, T+6 s.*

![Stage-2 ignition](../docs/cv_staging.jpg)

*Stage-2 ignition at 80 km and Mach 9.9 (T+2:37), stage 1 gone: the plume is the second stage's.*

![Fairing jettison over New Zealand](../docs/cv_fairing.jpg)

*Fairing jettison at 115 km over New Zealand (T+3:12): the spaceplane, folded, on top of stage 2. The blue line is
the path from the pad.*

![The launch track](../docs/cv_track.jpg)

*Stage-2 separation at 210 km (T+7:20), seen from far above: the launch track from New Zealand.*

Everything above flew the return from a state handed to it. With `--launch --from-launch`, `lv/sp_mission.py` does
it all in one command, and **propagates nothing**:

1. `lv/fly.py` flies the launch: the Electron-class launcher with the spaceplane as its payload, from the pad to a
   402 × 403 km orbit at 45° (13.7). Its final state, the moment the kick stage (the spaceplane's own orbital engine,
   13.3) has circularised, is the separation.
2. The ground plans the deorbit from that state (17.2). The first usable pass has its burn 57 minutes later.
3. The spaceplane's model takes over in JSBSim at the separation state: same position, velocity and propellant
   (16.0 kg). It flies the whole orbit phase in 6-DOF, then the return as in 17.1.

The timeline from liftoff, as printed by the run:

| Time from liftoff | Event |
|---|---|
| 0:00:00 | Liftoff |
| 0:02:34 | Staging |
| 0:07:02 | Stage-2 cutoff, separation of the kick stage on a 200 × 399 km transfer orbit |
| 0:51:20 | Circularisation burn (kick stage, which is the spaceplane's engine) |
| 0:53:43 | Separation: the spaceplane on its own; slew to the burn attitude |
| 1:51:09 | Deorbit burn, 149 s |
| 2:22:04 | Entry interface, 120 km |
| 2:26:21 | Drag-tracking glide |
| 2:57:26 | TAEM interface, Mach 2.5 |
| 3:03:12 | Outer glideslope |
| 3:04:43 | Touchdown, 165 m past the threshold, 0.97 m/s |
| 3:05:08 | Stop, 1035 m past the threshold |

It takes 2½ minutes to compute: 3 hours of flight, two vehicle models, three flight-software programs in two
libraries (the launcher's; the spaceplane's entry, and its TAEM and landing), at 120 Hz. The return is identical to the one in 17.1 (the same pass, burn and entry
interface, within 2 km), which confirms that propagating the orbit phase there changed nothing that mattered.

**What the hand-over at separation is, and is not.** In JSBSim the launcher and the spaceplane are two models, so the
chain switches models at the separation state, as a real separation switches vehicles. The spaceplane starts nose
forward, belly down, at rest relative to that attitude. The launcher's own attitude at the end of its flight is not
carried over, nor is any separation impulse: the slew that follows (2 minutes, 7 N·s of jets) would absorb either.

### 17.6 Planning on board: the vehicle finds its own way home

Everything so far had the ground plan the deorbit. Nothing in that plan needs the ground, though: it is an orbit
propagation, a pass search and a one-dimensional root search, all small enough for a flight computer. With
`--onboard`, the flight software plans for itself (`fsw/sp_deorbit.c`, `SE_PlanDeorbit`). Its only inputs are the
runway (in its parameters, as before), its own navigation input and its mass estimate:

1. **The state, inertial.** The navigated position and Earth-relative velocity, turned into an inertial frame that
   coincides with the Earth-fixed one at the moment of planning.
2. **The passes.** A J2 propagation over two days at 30 s steps, keeping a checkpoint every 300 s. A pass is a
   closest approach of the ground track to the HAC exit within 1500 km: 11–12 of them in two days.
3. **The ignition time for a pass,** by secant, as the ground does. But each evaluation is a small simulation of what
   the flight software itself will do:
   - propagate from the nearest checkpoint to the trial ignition;
   - fly the burn as BURN flies it: thrust against the inertial velocity, ended when the integrated acceleration
     reaches 115 m/s, mass by the rocket equation;
   - coast to 120 km;
   - fly the pre-entry as a point mass, wings level, with the software's own drag and L/D tables and its own
     atmosphere table (12 values of density from 40 to 150 km), until the glide-start conditions of 16.5 are met;
   - there, compare the range to go with the guidance's own range prediction at range factor 1.

   The ground needed a JSBSim trial entry for the pre-entry distance (17.2); on board, the point mass does it.
4. **The choice:** the first pass whose heading error at the entry interface is within 10°, as the ground's rule.
   ORBIT and BURN then fly that ignition time exactly as they fly an uplinked one.

It costs 3–4 trajectory evaluations and about 1.2 ms of this computer's time; a LEON3 flight computer is roughly a hundred
times slower, so well under a second. In a real flight program it would be a background task, run once in orbit;
in cFS, a low-priority application. Here the harness calls it once at the start of the 6-DOF run, from the same
navigation input the flight software sees at its first cycle.

**How good is the on-board plan?** Better than the ground's, because it models its own pre-entry rather than a
generic one. On the nominal pass:

| | On-board prediction | Flown |
|---|---|---|
| Entry interface | T+2736.0 s, 35.85°, 43.67° | T+2734.5 s, 35.89°, 43.57° |
| Glide start | T+2989.0 s, 7505 m/s | T+2991.0 s, 7497 m/s |
| Range factor needed at the glide start | 1 (by construction) | 0.995 (with the ground's plan: 1.009) |

The on-board plan ignites 22 s earlier than the ground's and aims the entry interface 155 km further out. Both are
within the guidance's margin; the on-board one is closer to what the guidance needs.

**The campaign with on-board planning** (`lv/sp_mission_campaign.py --onboard`). For the orbit-determination cases
the on-board planner is given the same error as the ground had (it plans from the orbit the ground believed in), so
the comparison is fair: an on-board planner is exactly as good as the navigation it is fed.

| Case | Ignition, on board − ground | Entry interface: actual − on-board prediction | At the TAEM interface: range left, heading error | Touchdown sink | Stop |
|---|---|---|---|---|---|
| **Nominal (pass 0)** | −21.9 s | +10 km | −8.1 km, −7° | 1.11 m/s | 1034 m |
| Pass 1 | −48.4 s | −11 km | −5.1 km, +19° | 1.16 | 1034 |
| Pass 2 | −46.9 s | −19 km | −7.0 km, −16° | 1.04 | 1034 |
| Pass 3 | −20.1 s | −20 km | −8.3 km, −6° | 1.11 | 1034 |
| Pass 4 (23 h) | −2.0 s | +64 km | −8.3 km, +3° | 0.95 | 1035 |
| Orbit 2 km ahead of the believed one | −21.9 s | +2 km | −7.9 km, −6° | 0.89 | 1035 |
| Orbit 2 km behind | −21.9 s | +8 km | −8.0 km, −10° | 1.16 | 1034 |
| Orbit 0.5 m/s fast | −21.9 s | −62 km | −7.1 km, −10° | 0.93 | 1034 |
| Orbit 0.5 m/s slow | −21.9 s | +68 km | −7.8 km, −4° | 0.88 | 1035 |
| Density −15 % | −21.9 s | +10 km | −8.3 km, −6° | 1.61 | 1154 |
| Density +15 % | −21.9 s | +10 km | −7.4 km, −6° | 2.42 | 828 |

All eleven land. On the first four passes the entry interface comes within 20 km of the on-board prediction, against
up to 27 km for the ground's. Pass 4 is planned 23 hours ahead: there the difference between the planner's J2 gravity
and the simulator's gravity model has had a day to grow, hence 64 km. A real planner would replan after a few orbits
anyway, with a fresher state. The velocity-knowledge cases still move the entry interface by 60–70 km, as in 17.4:
planning on board does not remove the need to know the orbit. It moves that need into the vehicle's navigation.

**A bug the end-to-end runs found.** The first on-board run of pass 1 drifted to 7° of attitude error during the
burn. During the burn the accelerometers measure the engine's thrust, and the flight software estimated dynamic
pressure from the measured "drag", as it does in the atmosphere. So the blending of 16.6 handed roll and pitch to the
elevons, in vacuum, and the jets fired only when the aileron command saturated. The fix: in ORBIT and BURN, and
anywhere above 100 km, there is no air to use, and the dynamic-pressure estimate is zero. Earlier runs had hidden it,
because the roll rate left over from the slew happened to be small. The burn attitude errors in 17.4 are from the
corrected software. This is the second time the thrust has been mistaken for drag (the first gave the 100 km gate on
pre-entry, 17.3). An accelerometer cannot tell thrust from drag; the software has to know which one it is looking at.

**What it means.** The ground no longer has to plan the deorbit, only to give the runway, and the go-ahead if it
wants one. What it cannot yet hand over is the orbit knowledge: here the navigation is truth. Without GNSS, which
launchsim leaves out on purpose, the vehicle would need either occasional state-vector uplinks from ground tracking
(the ground supplies a fix, not a decision) or autonomous optical navigation: the Earth's horizon and landmarks.
That is a navigation step of its own.

### 17.7 Running it

```bash
./build.sh
python3 lv/fly.py --alt 400 --incl 45 --out results/spaceplane_launch   # the launch (13.7), if not done yet
PYTHONPATH=.pylib python3 lv/sp_mission.py                              # plan and fly the first usable pass (about 1 min)
PYTHONPATH=.pylib python3 lv/sp_mission.py --launch --from-launch --orbit results/sp_chain/launch/final_state.json --out results/sp_chain
                                                                        # the whole chain from liftoff, nothing propagated (about 3 min)
python3 lv/sp_chain_plot.py                                             # its figure (docs/chain.png)
PYTHONPATH=.pylib python3 lv/sp_mission.py --pass 4                     # a later pass (here 23 h after the launch)
PYTHONPATH=.pylib python3 lv/sp_mission.py --od-dr 2000 --rho 1.15      # an orbit-determination error and denser air
PYTHONPATH=.pylib python3 lv/sp_mission_campaign.py                     # the eleven cases, the table and the figures (about 12 min)
PYTHONPATH=.pylib python3 lv/sp_mission.py --onboard                    # the flight software plans the deorbit itself (17.6)
PYTHONPATH=.pylib python3 lv/sp_mission.py --onboard --from-launch --orbit results/sp_chain/launch/final_state.json --out results/sp_chain_onboard
                                                                        # the whole chain, planned on board from the separation
PYTHONPATH=.pylib python3 lv/sp_mission_campaign.py --onboard --out results/sp_mission_campaign_onboard
```

`results/sp_mission/` holds `mission.csv` (from 15 minutes before the burn to the TAEM interface, every 0.5 s),
`terminal.csv` (TAEM to the stop) and `plan.json` (the uplink, the planned and actual entry interfaces, the burn).

### 17.8 What is simplified, and what comes next

- **Navigation is still truth,** from orbit to the stop. The obvious next step: star tracker and IMU in orbit
  (chapter 6's stellar-inertial filter, here on the spaceplane's own units, 13.6), the IMU alone through the burn and
  blackout, then flush air data and the landing aid in the atmosphere. The burn's accelerometer cutoff and the entry's
  drag tracking both run on the IMU, so its errors become the return's dispersions.
- **The orbit knowledge is perfect** (truth navigation), whether the ground plans or the vehicle does (17.6).
- **Perfect orbit determination at hand-over.** The coast to a later pass is propagated rather than flown (17.2);
  on the first pass the whole chain is flown (17.5).
- **No phasing.** The ground waits for a pass; it does not change the orbit to make one come sooner. With 16 kg of
  propellant before the burn, there is room for a few tens of m/s of phasing.
- **No ground-station visibility.** The uplink is assumed to happen whenever it is needed. A real plan also needs a
  station in view for the uplink, and tracking for the orbit determination.
- **The engine is ideal:** constant thrust through the CG, no start-up or shutdown transients, no misalignment. The
  attitude error during the burn (1.5°) comes from the jets' rate deadband alone.
- **One vehicle configuration:** the remaining propellant (9 kg after the burn) is carried to the runway. A real
  vehicle might dump it, or burn it as part of the deorbit, to land lighter and with no hazardous propellant on board.

---

*[Contents](../README.md#contents) · [← 16. Hypersonic entry (step 13)](16-hypersonic-entry-step-13.md) · [18. The flight software as a flight program: cFS (step 15) →](18-the-flight-software-as-a-flight.md)*
