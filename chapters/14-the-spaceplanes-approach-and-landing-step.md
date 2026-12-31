*launchsim · [Contents](../README.md#contents) · [← 13. A spaceplane demonstrator: launch, entry, energy management, runway landing (step 10)](13-a-spaceplane-demonstrator-launch-entry-energy.md) · [15. Terminal-area energy management (step 12) →](15-terminal-area-energy-management-step-12.md)*

## 14. The spaceplane's approach and landing (step 11)

This chapter is the last minute and a half of the mission: from 3 km above the ground, on the way down to the runway,
to a stop. It is the first phase the flight software flies end to end, so it comes first. Energy management (TAEM)
and entry come later, flown backwards from here. Navigation is truth for now; the sensors of 13.6 come next.

### 14.1 Why an unpowered landing is its own problem

An airliner on approach has an engine: if it is low or slow it adds thrust; if anything looks wrong it goes around. This
vehicle has neither. It arrives with the energy it has, and it lands at the first attempt.
- **Excess energy is easy; missing energy is not.** Being too fast or too high can be fixed with drag (the speedbrake).
  Being too slow or too low cannot be fixed at all. So the approach is designed to arrive with energy to spare and burn
  off the excess in a controlled way.
- **It is a poor glider.** Clean, the best L/D is 3.2. With the gear down and the speedbrake partly open it is about
  2.8, which means a glide angle of about 20°. An airliner glides at about 3°.
- **Every second of floating costs speed.** On a near-level path the vehicle decelerates at g/(L/D), about 3.5 m/s².
  The flare (the final pull to a gentle touchdown) must therefore be short and well timed. A flare that levels off too
  early leaves the vehicle floating a metre up while it slows, until it drops onto the runway.
- **The touchdown attitude is close to the limit.** The tail strikes the runway at 18.6° of pitch. Touching down at 70
  to 75 m/s needs 13 to 15° (13.5). There is little room for error.

### 14.2 The approach geometry

![The nominal approach](../docs/landing_nominal.png)

*The nominal approach from 3 km. The vehicle holds the steep outer glideslope at constant speed, then the pre-flare
circle bends it towards the runway, then the flare puts it down. Bottom: speed, attitude and sink rate from 8 s before
the pre-flare to the nose wheel coming down.*

![The approach in the CesiumJS viewer](../docs/cv_approach.jpg)

*The same approach seen in the CesiumJS viewer (chapter 21), at the end of the full return of chapter 17: the
spaceplane at 1.1 km on the outer glideslope to Woomera; the orange line is the path flown from orbit.*

The geometry is the Space Shuttle's, scaled to this vehicle's speeds:

| Segment | What | Why |
|---|---|---|
| Outer glideslope (OGS) | A straight line at 22° through the air, aimed 400 m before the threshold. Speed held at 105 m/s equivalent airspeed by the speedbrake | Steeper than the vehicle's natural glide, so there is always drag to give back. The speedbrake is the energy control; the elevator flies the path |
| Pre-flare | A circle of 2.5 km radius, tangent to the OGS and to a 1.5° line beyond it | Turns 20° of path into almost level flight at about 1.6 g, ending a few metres up |
| Flare | An exponential decay of main-gear height to a 0.4 m/s sink. The time constant is set at flare entry so the commanded sink starts equal to the actual sink | A smooth arrival with no step in the command |
| Touchdown, derotation | Main gear first, then the nose lowered at 5°/s | The wing unloads and the wheels take the weight |
| Rollout | Elevator down, speedbrake fully open, autobrake to 3 m/s², nose-wheel steering and rudder | A stop with most of the runway left |

The gear comes down at 40 m. It adds drag and a large nose-down moment (−0.007 in Cm, worth 5° of elevator).
Extending it at 90 m, as first tried, put that disturbance into the middle of the pull-up.

### 14.3 The pitch control: from flight-path loop to attitude command

Pitch is controlled by a **pitch-rate loop**: the elevator command is a PI on the pitch-rate error. Its gains are
scheduled by dynamic pressure and by the elevator's effectiveness Cmδe(α), which falls by 30 % from α 0 to 15°. That
part never changed. What sits above it changed twice, and the reasons are the most instructive part of this step.

1. **First version: flight-path angle feedback** (as in autoland's flight software). The guidance computes the
   commanded flight-path angle γ; the pitch-rate command is the path curvature (feedforward) plus a gain times the γ
   error. On the straight glideslope this works well. In the pre-flare the vehicle fell up to 30 m below the arc.
   - **The cause: the path lags the attitude.** Pitch up and α rises at once, but the extra lift bends the path only
     over the next second or so (the time constant 1/T_θ2). A low lift-curve slope, as on a lifting body, makes that
     lag longer. A curvature command that steps from zero to V/R at the start of the arc is therefore followed late.
   - **The tempting fixes failed.** A higher γ gain oscillated against the short period. Looking ahead along the
     profile (a lead) helped the arc but floated the flare.
2. **Final version: command the pitch attitude from a lift model.** Below the outer glideslope the guidance asks what
   lift the commanded path needs. From that, it computes the α that gives that lift and commands the pitch attitude
   that puts that α on the path:

       n_req   = cos γ + V γ̇_cmd / g                        (load factor the path needs)
       α_req   = α0 + m g n_req / (q̄ S CLα)                 (CLα 2.4 /rad, α0 2.4° in landing configuration)
       θ_cmd   = γa_cmd + α_req + k_γ (γa_cmd − γa)         (γa: the flight path through the air)
       q_cmd   = γ̇_cmd + k_θ (θ_cmd − θ)

   The attitude loop is fast, and the path follows through α without waiting for an error to build. Two things fall
   out of this law:
   - As the vehicle slows in the flare, q̄ falls and α_req rises automatically. A path loop would only respond once γ
     had sagged.
   - The path angle in it must be the one through the **air**. In a headwind the path over the ground is steeper than
     the path through the air, and using it under-pitched the vehicle at touchdown.

   This is nonlinear dynamic inversion in a simple form. The aerodynamic model inside the flight software is a few
   numbers (CLα, α0, Cmδe(α)), and the feedback terms absorb what they get wrong.

### 14.4 The lateral control and the crosswind

The lateral control is a track loop (cross-track error and rate → bank command), a roll-rate loop, and a yaw damper
with turn coordination. Their outputs are roll and yaw moment demands, which a **weighted least-norm allocation**
shares between ailerons, rudder and differential body flaps (13.4: the ailerons yaw the vehicle the wrong way almost as
much as they roll it; the differential flaps roll it almost cleanly). Calm-air landings land on the centreline to
within 0.1 m. The crosswind taught four lessons:

1. **Decrab, and its limit.** In a crosswind the vehicle flies crabbed, nose into the wind, to hold the runway track.
   Before touchdown it must yaw the nose onto the runway heading (decrab), or the tyres meet the runway sideways.
   Decrabbing builds sideslip, and the airframe answers sideslip with large moments of its own: dihedral effect
   (Clβ = −0.0079/°) rolls it away from the wind, and weathervane stability (Cnβ) yaws it back.
   - With 8 m/s of crosswind at 74 m/s, cancelling 5° of sideslip took 19° of aileron and 25° of rudder. The
     touchdown came at 6° of bank, and the vehicle rolled over its narrow gear.
   - The software now decrabs only until the sideslip reaches 3° and lands with the rest of the crab, as the Shuttle
     did.
   - The bank limit shrinks to 2° at touchdown.
2. **Cancel the airframe's own moments.** The roll loop is proportional and knew nothing of Clβ·β, so it settled with
   bank 8° short of the command, in the wrong direction. The allocation demand now subtracts the moments the airframe
   makes from the measured sideslip: Cl,demand −= Clβ·β, Cn,demand −= Cnβ·β. This is the same model-based idea as the
   pitch law.
3. **Roll before yaw.** When the effectors cannot meet both demands, the allocation keeps roll and gives up yaw: it
   halves the yaw demand and retries. Bank keeps the vehicle over the runway; heading is a refinement.
4. **"Saturated" must mean "the demand is not met".** The allocation first reported saturation whenever any effector
   sat on a limit. With the speedbrake closed the differential flaps always do, since their range is zero. The flag
   was always set, and with the roll priority on top of it the decrab never ran. A flag that is always true carries
   no information; it is easy to write and hard to see.

### 14.5 On the runway

![On Woomera's runway, in the CesiumJS viewer](../docs/cv_runway.jpg)

*The rollout at Woomera in the CesiumJS viewer, gear down.*

- **Derotation:** after the main gear touches, the nose comes down at 5°/s. The wing still carries most of the weight
  then, so the tyres have little grip against the crosswind's side force. The rudder steers for the centreline from
  this moment, not only once the nose wheel is down. Before that change, the crosswind cases slid 13 m sideways during
  a 4 s derotation.
- **Nose-wheel steering limited by speed:** the main wheels are 0.6 m apart under a CG about 0.4 m up, so the vehicle
  tips over at about 0.7 g sideways. A steering law that went to full lock at 52 m/s rolled it over (a ground loop).
  Steering is now limited to about 0.15 g of turn; at high speed the rudder does the work.
- **Autobrake:** a PI on the deceleration (3 m/s²), engaged a second after the nose wheel is down. The elevator is
  held down and the speedbrake fully open.
- **Yaw on the wheels:** once the main wheels touch, the tyres add a lot of yaw stiffness. The airborne yaw-rate gain
  then drove the rudder into a limit cycle against its rate limit: ±37°/s of yaw rate and 13° of bank in the 8 m/s
  crosswind case. The ground phases now use their own, lower gain (`k_rg`). For the same reason the sideslip
  moment is cancelled only in roll once the wheels are down (14.4): the tyres already hold the weathervane moment,
  and cancelling it too set the rudder against them.
- **Headwind limit:** with 20 m/s of headwind down to the ground the tail touches at the flare. The approach speed
  rises with the headwind (14.6), but the flare still slows the vehicle to a high angle of attack. About 15 m/s
  (30 kt) is this landing's headwind limit, close to the Shuttle's 25 kt.

### 14.6 Wind: choosing the glideslope through the air

A headwind steepens the path over the ground relative to the path through the air. On a 22° line over the ground in a
10 m/s headwind, the path through the air is only 19.7°. That is shallower than the vehicle's natural glide, so it
slowed down with the speedbrake already closed, and touched down slow and tail-low. The Shuttle carried two outer
glideslopes and picked one for the day's wind and weight. The flight software here does the continuous version: at
the start it measures the headwind (horizontal airspeed minus ground speed) and steepens the line over the ground so
that the path through the air is 22°:

    tan γ_ground = tan 22° · V_h / (V_h − headwind)

The harness starts the vehicle on that line, as energy management would deliver it, with the wind applied at
initialisation so that the start is in equilibrium with the air.

### 14.7 Results

![Every case](../docs/landing_cases.png)

*Top: the track down the runway for every case, from 300 m before the threshold to the stop. Dots mark the touchdown;
the shaded band is a 45 m wide runway. Bottom: sink rate and airspeed at touchdown, and runway left at the stop.*

`lv/land_campaign.py` flies eleven cases:

| Case | Touchdown past the threshold | Off the centreline | Sink | Airspeed | Pitch | Runway left | Max off the centreline |
|---|---|---|---|---|---|---|---|
| Nominal | 174 m | 0.1 m | 1.06 m/s | 74.8 m/s | 13.8° | 1337 m | 0.1 m |
| Headwind 10 m/s | 181 m | 0.1 m | 1.20 m/s | 71.7 m/s | 14.9° | 1633 m | 0.1 m |
| Tailwind 5 m/s | 167 m | 0.1 m | 0.91 m/s | 76.2 m/s | 13.4° | 1178 m | 0.1 m |
| Crosswind 5 m/s | 170 m | 4.0 m | 1.05 m/s | 73.9 m/s | 14.2° | 1383 m | 8.5 m |
| Crosswind 8 m/s | 166 m | 6.0 m | 1.29 m/s | 73.6 m/s | 14.4° | 1403 m | 16.2 m |
| Head 8 + cross 6 m/s | 173 m | 5.3 m | 1.36 m/s | 71.1 m/s | 15.2° | 1624 m | 9.2 m |
| Start 300 m high / low | 169 / 164 m | 0.1 m | 1.07 / 0.98 m/s | 74 m/s | 14.1 / 14.3° | 1356 / 1376 m | 0.1 m |
| Start 300 m off the centreline | 173 m | 0.1 m | 1.07 m/s | 74.8 m/s | 13.9° | 1339 m | 0.1 m |
| Start 12 m/s fast / slow | 172 / 174 m | 0.1 m | 1.08 / 1.07 m/s | 74.7 m/s | 13.9° | 1342 / 1337 m | 0.1 m |

- Every case touches down 160 to 180 m past the threshold, sinking at 0.9 to 1.4 m/s. The Shuttle's gear was designed
  for about 3 m/s.
- Pitch at touchdown is 13 to 15°, at least 3.3° clear of a tail strike.
- Peak load factor is 1.5 to 1.8 g, all cases stop with at least 1.1 km of runway left, and there are no tail
  contacts.
- **Known weakness: crosswind.** The vehicle touches down 4 to 6 m off the centreline and wanders up to 16 m during the
  rollout. Within a 45 m runway, but not good. The cause is the bank limit near the ground together with the partial
  decrab. Better crosswind handling (a sideslip-based final alignment, differential braking) is left for later.

### 14.8 The flight software

`fsw/sp_alg.c` (C99) is a separate program from the launcher's and the capsule's. It is built into
`build/mil/libsp_alg.so` and called from Python through `lv/spfsw.py` at 60 Hz, while JSBSim runs at 120 Hz. One call
does the following:

| Part | What it does |
|---|---|
| Hand-over | At the first call (since step 12: on entering OGS from TAEM, 15.9): measure the headwind, choose the glideslope over the ground, build the pre-flare circle; start the pitch integrator at the elevator the vehicle arrives with (`de0`), or the first cycle would kick it |
| Mode logic | OGS → PREFLARE (at the arc) → IGS (past it) → FLARE (main-gear height below 15 m and below τ × sink) → DEROTATE (main wheels) → ROLLOUT (nose wheel) → STOPPED |
| Vertical guidance | Profile height, path angle and curvature; then the path loop (OGS) or the attitude command from the lift model (below it) |
| Pitch | Pitch-rate PI, gains scheduled by q̄ and Cmδe(α); pitch limited to 16° |
| Speed | Speedbrake PI on equivalent airspeed with the wind additive (OGS); fixed below it; fully open on the runway |
| Lateral | Track, roll-rate and yaw laws; decrab in the flare; sideslip-moment cancellation; weighted least-norm allocation with limits and roll priority |
| Ground | Derotation, rollout steering (rudder fading with q̄, nose-wheel steering limited by speed), autobrake |

The parameters are all in one structure (`SpParams`), and their defaults are in `SP_Defaults`. The binding fills the
aerodynamic tables (Cmδe, Clδa, Cnδa, Clδr, Cnδr, Clδf, Cnδf, Clβ, Cnβ and the lift coefficient, over α 0..30° and
Mach 0.6..3.0 since step 12) from the vehicle model at start-up, by finite differences of the model about the trim
deflections, as an on-board configuration file would. Since step 12 the sideslip derivatives are tables too, no
longer two constants. The flight software's state is opaque to Python; only sensors in and commands plus
telemetry out cross the interface, as they would across the vehicle's bus. Credit: the mode structure and the autobrake
follow autoland's `al_law.c`, rewritten for this vehicle.

### 14.9 Running it

```bash
./build.sh                                  # builds libsp_alg.so with the other flight software
python3 lv/land.py                          # the nominal landing; results/land/nominal/land.csv
python3 lv/land.py --wind-cross -8          # one case: crosswind from the left
python3 lv/land.py --set v_ref=110          # any flight-software parameter
python3 lv/land_campaign.py                 # the eleven cases, the table, and the two figures (about 4 minutes)
```

### 14.10 What is simplified, and what comes next

- **Navigation is truth.** The flight software reads exact position, velocity, attitude and air data. Next: the IMU,
  flush air data, radar altimeters and the landing aid (13.6), with a navigation filter that blends them.
- **Steady wind only**, no gusts or turbulence. Gusts will test the flare most.
- **The runway** is flat and dry, and the tyre model is JSBSim's.
- **The start** is a hand-over on the outer glideslope at 3 km. Energy management (TAEM), which delivers the vehicle
  there from Mach 3, is the next phase.

---

*[Contents](../README.md#contents) · [← 13. A spaceplane demonstrator: launch, entry, energy management, runway landing (step 10)](13-a-spaceplane-demonstrator-launch-entry-energy.md) · [15. Terminal-area energy management (step 12) →](15-terminal-area-energy-management-step-12.md)*
