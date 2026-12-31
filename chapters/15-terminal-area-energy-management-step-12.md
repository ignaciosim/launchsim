*launchsim · [Contents](../README.md#contents) · [← 14. The spaceplane's approach and landing (step 11)](14-the-spaceplanes-approach-and-landing-step.md) · [16. Hypersonic entry (step 13) →](16-hypersonic-entry-step-13.md)*

## 15. Terminal-area energy management (step 12)

TAEM is the phase between entry and the approach. It starts where entry ends: Mach 2.5, about 29 km up and roughly
100 km from the runway, heading somewhere near it. It ends lined up with the runway on the outer glideslope at
3.5 km, at the speed the approach wants (chapter 14). For about six minutes it flies a 6-degree-of-freedom vehicle from
supersonic to subsonic speed, with no engine. The flight software is the same program as the landing's
(`fsw/sp_alg.c`): TAEM is three more modes ahead of the outer glideslope.

### 15.1 What "energy management" means

An unpowered vehicle has one budget: its **energy height**, E = h + V²/2g. This is the altitude it would reach if
it traded all its speed for height. Every kilometre flown costs some of it, about 1/(L/D) km of energy height per km
of ground at a given lift-to-drag ratio. The vehicle arrives at the start of TAEM with whatever energy entry left
it, and must reach the outer glideslope with a fixed amount. TAEM's job is to spend exactly the difference over the
distance it has.

It has four ways to do that:

| Lever | What it changes | When it is used |
|---|---|---|
| Altitude profile (angle of attack) | Flying lower means higher dynamic pressure and a lower angle of attack, so a different L/D | Always: the vehicle follows a reference altitude for the range to go |
| Speedbrake | Drag | Subsonic only. Supersonic, the body flaps are needed to trim pitch (15.5) |
| Path length (S-turns) | Distance flown | Too much energy: turn away from the runway and back |
| Maximum-L/D glide | The least energy per kilometre | Too little energy: stretch the glide |

The first is continuous and fine; the others take over when the error is too large for it. The Shuttle's TAEM had
the same four levers. It is the scheme here, scaled to this vehicle.

### 15.2 The geometry: the heading-alignment circle

![TAEM geometry](../docs/taem_geometry.png)

*TAEM seen from above. The vehicle flies to the tangent point of a circle whose far side is lined up with the runway.
It flies around the circle, leaves it on the extended centreline, and the landing takes over.*

The vehicle can arrive from any direction, so TAEM ends on a **heading-alignment circle** (HAC):
- **The circle:** radius 4 km, placed so that leaving it puts the vehicle on the runway centreline 9 km out, at the
  top of the outer glideslope.
- **The tangent point:** the vehicle first flies straight to the point where its track touches the circle
  (acquisition, mode ACQ).
- **Around the circle:** it banks for the circle's radius at its current ground speed (mode HAC), so a tailwind
  segment needs more bank than a headwind one.
- **The exit:** where its heading matches the runway's, the landing takes over (mode OGS).

**Range to go** is what the energy is measured against: the tangent leg plus the arc left on the circle plus the 9 km
final leg. It changes every cycle as the tangent point moves.

There are two circles, one on each side of the centreline. At the start the software computes the range to go via
each and picks the one whose range best matches the energy on board. A vehicle with energy to spare takes the
longer way round. In the "35 km too close" case of the campaign below, this choice alone absorbs most of the
excess.

### 15.3 The reference profile: computed on the ground

The software needs to know how much energy and altitude it should have at each range to go. That reference is
computed before flight from the vehicle model and loaded as tables. The Shuttle called these **I-loads**: mission
constants, not software. Here `lv/taem.py` computes it:
1. Trim the full aerodynamic model over Mach and angle of attack. Above Mach 1.3 the speedbrake is set to trim the
   elevons near neutral, as the trim loop will do in flight; below that the speedbrake sits at its nominal 15°.
2. Fly a point mass from Mach 2.5 at a constant dynamic pressure of 6 kPa (equivalent airspeed about 99 m/s), the
   Shuttle's TAEM strategy. Near the end the dynamic pressure rises to the outer glideslope's 105 m/s. The banked
   turn on the circle costs extra lift, which is included.
3. Record altitude and energy height against range to go: 16 points, sent to the flight software as `ref_r`, `ref_h`,
   `ref_e`.

The nominal profile covers 119 km in about 6 minutes. Gliding at maximum L/D the whole way would cover about 146 km:
the margin is about 20 %. The nominal speedbrake setting (15° rather than closed) is margin as well. Too little
energy can be met by closing it; too much, by opening it further.

### 15.4 Vertical guidance: altitude, then angle of attack

Each cycle the guidance does the following:
1. **Sink rate:** it reads the reference altitude and its slope at the current range to go, and forms a commanded
   sink rate: the slope times the ground speed, plus a correction for the altitude error (limited to 40 m/s).
2. **Dynamic-pressure guards:** if dynamic pressure is above 10 kPa it biases the command upward, and below 3 kPa
   downward.
3. **Lift needed:** it turns the commanded sink rate into a flight-path angle, and that into the load factor the path
   needs. In a bank the lift must be larger by 1/cos φ to hold the same vertical path.
4. **Angle of attack:** it reads, from the on-board lift table, the angle of attack that gives that lift at this Mach
   number and dynamic pressure. This is the same model-inversion idea as the landing's flare (14.3), now with a
   table over α and Mach instead of a line.
5. **Pitch rate:** it commands the pitch rate that turns the path at that lift, plus a term on the α error. The pitch
   rate loop below it is the landing's.

The angle of attack is limited to a band. Above 22° there is little L/D and little pitch control. Below, a floor
rises with Mach: 3° subsonic, 14° at Mach 2.5. The floor is a stability limit, explained next.

### 15.5 Supersonic flight: four lessons

The first TAEM flights lost control. Each fix below is a piece of real high-speed flight
control.

1. **The airframe is directionally unstable above Mach 2.** The static weathervane stability Cnβ turns negative
   above Mach 2.5: the fins lose effectiveness at high Mach and high α. The vehicle stays manageable only through the dihedral
   effect. The quantity that matters is the dynamic directional stability, Cnβ,dyn = Cnβ cos α − (Iz/Ix) Clβ sin α.
   At Mach 2.5–3 it is positive only above about α 14°, and negative at low α.
   Hence the α floor. The Shuttle had the same kind of limit.
2. **Sideslip comes before roll.** The ailerons' adverse yaw at Mach 2.5 is larger than their roll, and the rudder
   is weak. When the first S-turn asked for 45° of bank at once, the allocation could not meet both demands. Its
   roll-priority rule (the landing's, 14.4) gave up yaw. Sideslip then built up, and the dihedral effect turned it into
   a 300°/s roll the wrong way.
   - **The fix:** in TAEM yaw has priority, and roll gives way when the demands do not fit.
   - **Also:** TAEM rolls at 10°/s at most.
3. **Weak elevons need slow loops.** At Mach 2.5 the elevons have a quarter of their subsonic pitch power. The pitch
   loop scales its gain by the inverse of that power, so it asked for four times the deflection per degree per
   second of error. That outran the actuators' 60°/s rate limit, and the resulting phase lag drove a growing pitch
   oscillation: elevons slamming ±30°, α swinging 5–30°. The scaling is now capped (`g_max`). Where the surfaces are
   weak the loop accepts less bandwidth rather than command what the actuators cannot follow.
4. **The speedbrake trims pitch.** Supersonic, opening the body flaps shifts the pitch trim by up to 30° of elevon:
   the lower flaps are in the flow, the upper ones in the body's shadow. Left alone, the elevons would sit near a
   limit and have nothing left for roll. Above Mach 1.3 a slow integrating loop therefore drives the speedbrake to
   bring the elevons back towards neutral, as the Shuttle's body-flap trim did. Below Mach 1.3 the speedbrake
   returns to energy control.
   - **A bug worth knowing:** the first version of this loop added its correction every 60 Hz cycle without the time
     step. Its real gain was 60 times the intended value, and it chattered against the pitch loop. Reducing the gain
     seemed to help a little, which hid the bug for a while.

### 15.6 Energy control and its thresholds

- **Energy error:** E − E_ref(range to go), in metres of energy height.
- **Subsonic:** the speedbrake runs at its nominal 15° plus 0.02° per metre of energy error.
- **Supersonic:** only the altitude profile acts, through the angle of attack.
- **S-turn:** above a threshold of excess energy (mode STURN) the vehicle flies 80° off its course to the tangent
  point, away from the circle's turn, until the excess falls below a lower threshold.
- **Low-energy glide:** below a threshold of deficit, the vehicle flies at the angle of attack of maximum L/D, from a
  table by Mach. It returns to the profile when half the deficit is gone.

**The thresholds widen with range to go.** At first they were fixed at 1.5 km of energy height. One case started
1.5 km short, entered the maximum-L/D glide, and out-glided the reference: the glide is more efficient than the
6 kPa profile. Seventy kilometres out, it was 1.7 km long. That triggered an S-turn that threw the extra energy away.
Far out there is time to correct by the profile alone, so the thresholds now scale with range to go beyond 40 km. The
Shuttle's limits widened with range too.

### 15.7 Wind

The reference was computed in still air, but energy buys range **through the air**. In a 20 m/s headwind each
kilometre of ground costs more energy, and a guidance comparing energy with ground range thinks it is fine until it
is not: the first headwind case reached the outer glideslope 770 m low and did not reach the runway. The flight
software now does three things:

1. **Estimates the wind** as ground velocity minus air velocity, filtered over 10 s. The air velocity comes from
   airspeed, α and β, rotated by the attitude.
   - **Why the rotation matters:** the first version used heading plus sideslip as the air's direction. That holds
     only wings level: in a 45° bank at 16° α the velocity is 11° off the nose's heading. At Mach 2.5 that error
     reads as a 100 m/s "wind", which triggered S-turns.
2. **Stretches the range to go** by airspeed over ground speed: the tangent leg by the wind along it, the final leg
   by the wind along the runway. The turn on the circle roughly averages out.
3. **Adds the headwind speed allowance** that the outer glideslope will ask for (14.6) to the energy reference, so
   TAEM delivers the speed as well as the energy.

### 15.8 Results

![The nominal TAEM](../docs/taem_nominal.png)

*The nominal flight. Top left: the ground track in the runway frame; the vehicle starts 104 km out and 55 km to the
side. Top right: altitude and energy height against range to go, against the reference; they lie almost on it. Bottom:
Mach and dynamic pressure, angle of attack and bank, speedbrake and elevon against time. Note the speedbrake working
as a trimmer above Mach 1.3: it moves to keep the elevon near neutral.*

![Every case](../docs/taem_cases.png)

*Thirteen cases. Top left: ground tracks; S-turns where there is too much energy, and either circle. Top right: energy
error against range to go, with the S-turn and low-energy thresholds; every case converges by the circle. Bottom:
height above the glideslope and airspeed at the hand-over, and the touchdown sink rate.*

![TAEM in 3D](../docs/taem_3d.png)

*Three of the trajectories in 3D, from Mach 2.5 to the runway.*

`lv/taem_campaign.py` flies thirteen cases from the TAEM interface to a stop on the runway:

| Case | S-turn | Largest energy error | Dynamic pressure | Largest bank | Hand-over: off the centreline, above the glideslope, EAS | Touchdown sink | Runway left |
|---|---|---|---|---|---|---|---|
| Nominal | | 0.4 km | 6.1–7.3 kPa | 21° | 3 m, 29 m, 109 m/s | 0.81 m/s | 1335 m |
| 35 km too close | yes | 6.1 km | 4.9–7.1 kPa | 45° | 37 m, 19 m, 107 m/s | 1.06 m/s | 1338 m |
| 25 km too far | | 15.7 km | 3.1–7.3 kPa | 21° | 4 m, 29 m, 109 m/s | 1.03 m/s | 1335 m |
| From the north-east | | 0.3 km | 6.1–7.3 kPa | 30° | 37 m, 20 m, 107 m/s | 1.06 m/s | 1337 m |
| From the south-west | | 0.5 km | 6.1–7.3 kPa | 23° | 20 m, 25 m, 108 m/s | 1.06 m/s | 1336 m |
| Headwind 15 m/s | | 2.2 km | 5.7–7.2 kPa | 17° | 10 m, 101 m, 106 m/s | 1.31 m/s | 1789 m |
| Tailwind 15 m/s | | 1.7 km | 6.1–7.8 kPa | 26° | 5 m, −39 m, 113 m/s | 0.85 m/s | 837 m |
| Crosswind 8 m/s | | 0.7 km | 6.1–7.4 kPa | 22° | 4 m, 24 m, 109 m/s | 1.21 m/s | 1403 m |
| Head 10 + cross 8 m/s | | 2.0 km | 5.7–7.2 kPa | 17° | 14 m, 63 m, 106 m/s | 1.29 m/s | 1686 m |
| Start 2 km high | yes | 4.0 km | 4.5–7.3 kPa | 45° | 11 m, 31 m, 109 m/s | 1.02 m/s | 1335 m |
| Start 2 km low | | 4.1 km | 5.1–8.3 kPa | 21° | 4 m, 30 m, 109 m/s | 1.06 m/s | 1335 m |
| Start at Mach 2.8 | | 11.8 km | 2.9–7.7 kPa | 45° | 37 m, 19 m, 107 m/s | 0.87 m/s | 1338 m |
| Start at Mach 2.2 | | 6.4 km | 4.7–7.3 kPa | 21° | 4 m, 30 m, 109 m/s | 1.06 m/s | 1335 m |

- Every case reaches the outer glideslope within 40 m of the centreline, within 101 m of its height, and at 106 to
  113 m/s (target 105). It then lands as in chapter 14.
- The energy errors at the start range from −16 km to +6 km of energy height. The flight software absorbs them by the
  choice of circle, S-turns and the maximum-L/D glide.
- Dynamic pressure stays at 2.9–8.3 kPa and sideslip below 0.5°.
- **The hand-over is always a little high and fast** (by 20–30 m and 4 m/s). The reference ends at the glideslope's
  height and speed, but the vehicle exits the circle with the energy it had at the last correction. The outer
  glideslope absorbs this in its first kilometre.

### 15.9 The flight software

What step 12 added to `fsw/sp_alg.c`:

| Part | What it does |
|---|---|
| On-board tables over α and Mach | Control derivatives, sideslip derivatives (Clβ, Cnβ), lift coefficient, and the α of maximum L/D, at α 0..30° × Mach 0.6..3.0. Filled by `lv/spfsw.py` from the vehicle model by finite differences (cached), as a configuration file would be on board |
| Modes ACQ, STURN, HAC | Ahead of the outer glideslope; the landing's set-up (wind-adapted glideslope, pre-flare circle) now happens at OGS entry instead of at start |
| Range to go | Tangent point and arc for the chosen circle; each leg stretched by the estimated wind |
| Side choice | At start: the circle whose range best matches the energy |
| Vertical | Reference lookup with blended slopes (a step in slope at each breakpoint kicked α by 2–3°), sink-rate command, dynamic-pressure guards, α from the lift table, α band with the Mach-dependent floor |
| Speedbrake | Trim loop above Mach 1.3, energy below; zero in the low-energy glide |
| Lateral | Course to the tangent point; bank for the circle (ground speed); S-turn course; coordinated turns about the velocity vector (a body-axis roll at 16° α turns α into sideslip) |
| Allocation | Yaw priority in TAEM, roll priority near the ground |
| Pitch loop | Effectiveness scaling capped (`g_max`) |

### 15.10 Running it

```bash
./build.sh
python3 lv/taem.py                              # the nominal flight from Mach 2.5 to the stop; results/taem/nominal/taem.csv
python3 lv/taem.py --dr -35                     # start 35 km closer than the energy suits (S-turns)
python3 lv/taem.py --bearing 60 --wind-head 15  # from the north-east, in a headwind
python3 lv/taem_campaign.py                     # the thirteen cases, the table and the figures (a few minutes)
```

The first run builds the trimmed-aerodynamics cache for the reference (about a minute).

### 15.11 What is simplified, and what comes next

- **Steady, uniform wind.** Real winds change with altitude (a jet stream at 10–12 km can be 50 m/s), and the wind
  estimate's 10 s filter would lag through shear.
- **Truth navigation,** as in chapter 14. TAEM is where the Shuttle first trusted air data (from Mach 3.5) and TACAN
  ranges (a radio range and bearing from a ground beacon); here the sensors of 13.6 come next.
- **One circle radius.** The Shuttle shrank the HAC as a spiral and could move it closer (the "minimum entry point")
  when very low on energy. Neither is here.
- **The start state** was, when this chapter was written, a hand-over from an entry not yet flown. Chapter 16 flies the
  entry and hands over to TAEM in the same run.

**Changes made during the entry work (step 13).**
- **A capture when already on the circle.** At the landing mass (below) the "30 km too close" case circled the HAC
  in acquisition mode, chasing a tangent point that moved as fast as it flew, until its range jumped by 40 km and it
  ran out of energy. ACQ and S-turn now hand over to HAC as soon as the vehicle is within 15 % of the circle's radius
  and heading along it (within 0.5 rad).
- **The landing mass.** The campaign above flies at 210 kg, with full orbital-engine tanks. After the deorbit burn
  3 kg are left: 184.5 kg. TAEM and landing were rechecked at that mass: the nominal, 30 and 35 km too close, 20 km too far
  and north-east cases all land (sink 0.9–1.2 m/s). The headwind-15 m/s case lands hard, at 2.0 m/s. `lv/taem.py` and
  `lv/land.py` take the remaining propellant as an option (`prop`).
- **`lv/land.py` split** into `make_plant` (JSBSim set-up) and `fly` (the loop), so that the entry harness can hand
  its running simulation to the TAEM and landing software. The landing results are unchanged.

---

*[Contents](../README.md#contents) · [← 14. The spaceplane's approach and landing (step 11)](14-the-spaceplanes-approach-and-landing-step.md) · [16. Hypersonic entry (step 13) →](16-hypersonic-entry-step-13.md)*
