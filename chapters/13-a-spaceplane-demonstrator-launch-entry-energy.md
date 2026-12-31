*launchsim · [Contents](../README.md#contents) · [← 12. Coming home: a guided entry capsule (step 9)](12-coming-home-a-guided-entry-capsule.md) · [14. The spaceplane's approach and landing (step 11) →](14-the-spaceplanes-approach-and-landing-step.md)*

## 13. A spaceplane demonstrator: launch, entry, energy management, runway landing (step 10)

Chapter 12 brought a capsule home under parachutes, landing within a few kilometres of a point. This chapter starts
a longer chain: a small winged vehicle that rides our launcher to orbit, does its own orbit changes, flies back
through entry and lands on a runway like an aircraft. The model is the US Air Force's X-37B and Sierra Space's Dream
Chaser, shrunk to fit the launcher's fairing. Step 10 is the first piece: the vehicle, its aerodynamics, its flying
qualities, its avionics architecture, and the launch to its new orbit. The later steps add the flight software one
phase at a time, starting at the end:
- approach and landing, adapted from the autoland project;
- energy management (TAEM);
- hypersonic entry;
- then the whole flight end to end.

The reader this chapter is written for knows attitude control, avionics and flight software, but not winged entry
vehicles. The new ideas are introduced where they are needed. They are mainly aerodynamic trim, static and dynamic
stability, the "modes" of an aircraft, and why a vehicle that is easy to control at Mach 20 is hard to control at
Mach 0.5, and the reverse.

![The whole mission](../docs/spaceplane_chain.png)

*The mission, launch to rollout, as a schematic flight profile (range not to scale). Seven phases, each with its own
control problem:*
1. *Launch: the launcher's guidance and control (chapters 5–6) fly; the spaceplane is cargo.*
2. *Orbit: it separates, unfolds its fins, circularises with its own engine and flies its mission, holding attitude
   with jets and a star tracker like a satellite.*
3. *Deorbit: a retro burn of about 110 m/s, then a flip to fly nose first at 25° angle of attack.*
4. *Entry, Mach 25 to 3: steering by bank angle, as the capsule does (12.1), while the jets hand over to the
   aerodynamic surfaces as the air thickens.*
5. *TAEM (terminal area energy management), Mach 3 to 0.5: arrive over the runway with the right energy, at the right
   place and heading.*
6. *Approach and landing: a steep glide, a flare, touchdown at about 65 m/s.*
7. *Rollout: brakes and nose-wheel steering.*

### 13.1 Why a lifting body, and why this one

**Capsule, winged vehicle, lifting body.** A capsule has an L/D of about 0.25 (12.1): enough to steer its
landing point by tens of kilometres, too little to land on a runway. Its final descent needs parachutes. A winged
vehicle like the Space Shuttle has a subsonic L/D near 5, glides to a runway and can be reused, but its wings must
survive entry heating and they are heavy. A **lifting body** sits in between: the fuselage itself is shaped to make
lift, with small fins instead of wings. Hypersonic L/D is about 1.4 (crossrange of over 1000 km), and subsonic L/D is
about 3–4. That is enough for a runway landing, but only on a steep glide with a well-timed flare. The NASA lifting
bodies of the 1960s (M2-F2, HL-10, X-24) proved the idea in flight. Lifting bodies are compact and stow well, which is
why one fits in our fairing.

**Why the HL-20.** The HL-20 was NASA Langley's 1990s Personnel Launch System concept: an 8.8 m lifting body for eight
people. Dream Chaser is its direct descendant. It matters here because its aerodynamics were **published in full,
in simulation-ready form**:
- **NASA TM-4302** (Jackson and Cruz, 1992) gives a complete six-degree-of-freedom subsonic model. It covers the
  basic coefficients vs angle of attack and sideslip, seven control surfaces, damping derivatives, the landing gear and
  ground effect, all as polynomials and tables fitted to two wind tunnels.
- Other reports cover the hypersonic end: NASA/TM-1999-209357 at Mach 10, AIAA 91-3215 for the trimmed hypersonic
  L/D of 1.4, and NASA TM-101641 from Mach 0.05 to 20.3.

The X-37B is a military programme; nothing here uses or reproduces its data.

**Scaling.** Our vehicle has the HL-20's lines at **0.2265 scale: 1.95 m long**, 0.94 m wide, 1.6 m across the
fins. Aerodynamic coefficients are dimensionless, so a scaled shape keeps them, apart from Reynolds-number effects
(viscous effects that depend on size and speed). A model 23 % of the full size flies in thicker boundary layers.
The effect on lift and moments is small, on drag a few percent; it is ignored here.

### 13.2 Does it close? The feasibility check

Before modelling anything in detail, three questions decide whether the idea is worth pursuing:
1. Does a lifting body fit in the fairing?
2. Can the launcher carry it?
3. Can it survive entry?

**It fits, with the fins folded flat.** The fairing is 1.2 m outside; allowing for the wall and clearance, about
1.06 m is usable (ASSUMED: the model only defines the outside). The body fits that circle at 1.95 m length, but the
fins do not: folded upright, their tips would stick 19 cm out. They have to fold flat across the vehicle's back, one
above the other, with the small centre rudder folded sideways. The fins unfold in orbit and latch: a mechanism, and
a sequencing event the flight software must confirm before entry. The Space Shuttle's payload bay had nothing of
the kind, but deployable aerosurfaces are common on smaller vehicles, and X-37B-class vehicles fold their wings.

![The vehicle, and how it rides to orbit](../docs/spaceplane_vehicle.png)

*Left: the vehicle deployed, with its surfaces colour-coded. The fins are canted outward at 50° and carry the wing
flaps (blue), which act as elevons. At the base sit two lower body flaps (orange, they deflect down only), two upper
ones (green, up only) and the all-movable rudder on top (purple). The red dot is the CG, which is also the
aerodynamic reference point. Right: folded inside the launcher's fairing, sitting on stage 2 in place of the payload
and the kick stage.*

**The launcher has margin, if the orbit is chosen well.** The spaceplane takes the place of the payload and the kick
stage: 150 + 60 = **210 kg**, the same mass the launcher already carries. Two orbits were compared, with
`lv/fly.py --payload` (payload mass in kg, on top of the 60 kg kick stage):

| Orbit | Mass on stage 2 | Result |
|---|---|---|
| 500 km sun-synchronous (97.4°), today's mission | 210 kg | Closes, 45 kg of stage-2 propellant to spare |
| 500 km sun-synchronous | 260 kg | Fails: only a 200 × 292 km transfer orbit |
| **45°, 400 km** (chosen) | **210 kg** | **Closes with 114.6 kg to spare**: 402 × 403 km at 44.99° |
| 45°, 400 km | 320 kg | Closes, 12 kg to spare |
| 45°, 400 km | 380 kg | Fails |

The difference is the Earth's rotation. A sun-synchronous orbit is slightly retrograde: from Mahia the launcher
heads south and gives up some of the 360 m/s the Earth's rotation offers at that latitude. A 45° orbit launches
east-south-east and keeps most of it, worth about 100 kg of payload here. A low, moderate-inclination orbit also
suits a spaceplane: it passes over more landing sites, and a lower orbit needs a smaller deorbit burn. The ~100 kg
of headroom absorbs the mass growth every new vehicle suffers.

**The mass budget.** For a first estimate, each subsystem is sized from areas or mass fractions of similar vehicles
(all ASSUMED):

| Item | kg | Basis |
|---|---|---|
| Primary structure | 46.0 | Aluminium-lithium and CFRP shell and frames; ~8 kg/m² over the 5.4 m² of body and fins |
| Thermal protection | 29.0 | Tiles or ablator on the windward side, blankets on the leeward side, nose cap |
| Landing gear | 8.5 | Tricycle; 4 % of landing mass (the Shuttle's ratio) |
| Surface actuators, fin fold and latch | 10.0 | 7 electromechanical actuators |
| Avionics | 10.0 | See 13.6 |
| Power and harness | 16.0 | Li-ion battery for hours to two days; no solar arrays |
| Reaction control, dry | 5.0 | 12 × 5 N thrusters, tank |
| Orbital engine, dry | 8.0 | 150 N (the kick stage's engine class), tanks, pressurant |
| Margin | 13.0 | 10 % of the dry items |
| **Payload** | **32.0** | What is left: a small experiment or a returned sample |
| RCS propellant | 4.0 | |
| Engine propellant | 28.5 | 458 m/s at Isp 320 s: circularise (57 m/s) and deorbit (~110 m/s) need 170; the rest is for the mission (phasing, orbit raising) and reserve |
| **Total** | **210.0** | The launcher's payload plus kick stage |

A 15 % payload fraction is low but typical of a small recoverable vehicle: everything that brings it back (heat
shield, gear, surfaces) is mass a disposable satellite does not carry. In the launch simulation the spaceplane is
represented by the old payload and kick-stage masses (210 kg in all). The kick stage's engine plays the spaceplane's
own engine for the circularisation, using 4 kg of propellant.

**Entry heating is manageable, at the nose.** The capsule's heating law (12.1: heat flux ∝ √(ρ/R_n) · V³) penalises
small noses: our vehicle's nose radius is about 0.12 m, against the capsule's 0.22 m. A quick 2D trajectory
estimate at the HL-20's entry attitude gives a stagnation heat flux of 115–185 W/cm², depending on angle of attack
and bank. The surface temperature at which a nose cap radiates that heat away is about 2200–2500 K. This is above
the ~1900 K the Space Shuttle's reusable carbon-carbon nose was rated for. A demonstrator would use one of:
- an ablative nose cap, replaced after each flight;
- an ultra-high-temperature ceramic (UHTC);
- a slightly blunter nose.

The rest of the body runs much cooler. The deceleration peaks at 1.5–2.6 g, a third of the capsule's 4.3 g, because
the vehicle can fly a shallow, lifting trajectory.

So the numbers close: the vehicle fits, the launcher carries it with ~100 kg to spare at 45°, and entry heating
needs nothing exotic.

### 13.3 The vehicle

| Property | Value |
|---|---|
| Length, width, span over the fins | 1.95 m, 0.94 m, 1.59 m |
| Reference area S, length c̄, span b | 1.366 m², 1.95 m, 0.959 m (the HL-20's reference values × scale) |
| Mass, inertia (roll, pitch, yaw) | 210 kg; 13, 48, 55 kg·m² (ASSUMED: box estimates; products of inertia neglected) |
| CG | On the aerodynamic reference point, 54 % of the length behind the nose (as in the HL-20 data) |
| Wing loading | 154 kg/m² of reference area (a light aircraft is ~70, an airliner ~600) |
| Surfaces | Wing flaps on both fins (±30°); lower body flaps (0 to +30°); upper body flaps (−30° to 0); all-movable rudder (±30°) |
| Actuators | Rate limit 60°/s, first-order lag 25 ms (ASSUMED) |
| Landing gear | Tricycle; nose gear steerable ±10°; electric brakes on the mains; tail strike at 18.6° of pitch, tip-back at 20.1° |
| Engine | 150 N, Isp 320 s, 28.5 kg propellant in tanks at the CG |

**Control surfaces: one actuator, several jobs.** A satellite has one actuator per axis, or an allocation over
reaction wheels or jets that is linear and fixed. An aircraft's surfaces are coupled, and their effectiveness
changes with flight condition (an actuator whose gain depends on the vehicle's state). The HL-20 data names
combinations rather than surfaces:
- **elevator** δe: both wing flaps together;
- **aileron** δa: the wing flaps in opposition;
- **positive and negative body flaps** δf+ and δf−: the lower and upper pairs moved together;
- **differential body flap** δΔf;
- **rudder** δr.

The model takes the seven physical positions and forms these combinations itself. Each wing flap sits on a fin
canted 50° from horizontal, so it makes a force both up and sideways: a symmetric deflection pitches, a differential
one rolls *and* yaws. Opening the upper and lower body flaps together (they move in opposite directions) adds drag
with little net lift or moment: that is the **speedbrake**.

**The landing gear** is lowered by spring and gravity once an uplock releases, and is never retracted in flight.
Real vehicles do the same (the Shuttle's gear dropped by gravity): one-way mechanisms are lighter and more reliable.
Lowering it adds drag and a nose-down moment, both in the data.

### 13.4 The aerodynamic model: two regimes

An aerodynamic model gives the force and moment on the vehicle as dimensionless coefficients. The force along body
X is F_X = q̄ · S · C_X, where q̄ = ½ρV² is the dynamic pressure; the moments are M = q̄ · S · (length) · C_m. For an
attitude-control engineer: it is a disturbance-torque model like the gravity-gradient or aerodynamic torque on a
satellite, except that here it dominates everything, and the actuators work through it too.

The coefficients depend on:
- the angle of attack α (the angle between the nose and the air velocity, in the vehicle's plane of symmetry);
- the sideslip angle β (the sideways angle);
- the surface deflections;
- the body rates, through the damping derivatives;
- the Mach number: how the air behaves changes completely between subsonic and hypersonic flight.

The model has two parts, blended by Mach number.

**Subsonic (below Mach 0.9): the HL-20 wind-tunnel model, transcribed in full.** TM-4302 fits polynomials in α (and
|β|) to wind-tunnel data from two tunnels: a 1.5 m model at Mach 0.08 and a 0.52 m model at Mach 0.6. The pieces:

| Piece | Form in TM-4302 | In our model |
|---|---|---|
| Normal force, axial force, pitching moment, basic configuration | 6th-order polynomial in α with \|β\| terms (eq. 13–14) | Table α −10…30°, \|β\| 0…10° |
| Side force and rolling moment vs sideslip | Constants: CY_β = −0.0124/°, Cl_β = −0.0079/° | Same |
| Yawing moment, basic configuration | A table "by engineering judgement" (A4) | Same table |
| Elevator, aileron, body flaps, differential flap, rudder | 4th-order polynomials in α, per degree of deflection (eq. 17–28) | Tables vs α, × deflection |
| Damping: Cm_q, Cl_p, Cl_r, Cn_p, Cn_r | Predicted by NASA's APAS code (A11) | Tables vs α |
| Landing gear | Scaled from the Space Shuttle, vs α and gear position (A12–A14) | Same tables |
| Ground effect | Scaled from the Space Shuttle, vs α and height/span (A15–A17) | Same tables |

The transcription was checked against the report's appendix tables, which list the same functions evaluated: every
coefficient agrees to three digits. One subtlety caught on the way: the report's normal and axial forces are
**body-axis** forces (along −Z and −X of the vehicle), not lift and drag. So C_Z = −C_N and C_X = −C_A with no
rotation by α. The model reproduces the report's maximum L/D, 3.17 at α = 13.5° (the report quotes 3.2). TM-4302
itself warns that the data are preliminary and suited to control-law studies rather than absolute performance:
exactly our use. Its simplifications carry over: control effects linear in deflection and independent of sideslip;
no Mach effects up to 0.6.

**Hypersonic (above Mach 3): Newtonian theory on the vehicle's surface.** The capsule's tool (12.1): air hitting a
surface element at angle θ loses its normal momentum, giving a pressure coefficient Cp = Cp_max · sin²θ; surfaces
facing away from the flow get nothing. Here it runs on a mesh of about 5000 panels describing the body, plus the fins,
flaps and rudder as hinged flat plates. One addition matters for a winged shape: **shadowing**. A surface behind the
body, out of the flow's line of sight, gets no pressure even if it faces the flow. Each plate panel is checked by
tracing a ray upstream; if the ray passes through the body, the panel is in the shadow. A skin-friction term
(friction coefficient 0.002 on the 4.07 m² wetted area, ASSUMED) adds drag. The result is tabulated vs α (0–60°) and
deflection, with sideslip and damping derivatives from finite differences, for JSBSim.

![Hypersonic pressure on the vehicle](../docs/spaceplane_newtonian.png)

*Newtonian surface pressure at α = 25° (Cp / Cp_max). The nose and the flat belly carry the load; the top is in the
lee. The rudder and the upper body flaps sit in the body's shadow (outlined in green): at entry attitudes they do
nothing at all.*

The hypersonic model gives two checks against published data:
- **The L/D**: Newtonian theory gives a peak of 1.42 near α = 20°, against the published trimmed hypersonic L/D of
  1.4 (AIAA 91-3215).
- **The trim range**: the rudder and upper flaps are shadowed, so only two controls act in pitch. The lower body flaps
  push the nose down; the wing flaps on the canted fins, deflected trailing edge up, push it up, but weakly. Together
  they can trim the vehicle between α ≈ 13° and α ≈ 29°, and no higher. NASA's Mach 10 study of the HL-20 found the
  same limit: "the fin elevons could not trim the vehicle to 30°." The entry will fly at about 25°.

**In between (Mach 0.9 to 3): a smooth blend.** The weight of the hypersonic model rises from 0 at Mach 0.9 to 1 at
Mach 3 (a smoothstep). This is the weakest part of the model (ASSUMED). Transonic flight is where shocks form on the
body and move as Mach changes, and moments change sharply. Real data exist (TM-101641 covers Mach 0.05–20.3) and
should replace the blend before the TAEM step relies on it.

![The two regimes](../docs/spaceplane_aero.png)

*The two aerodynamic regimes vs angle of attack.*
- *Left: lift. The hypersonic vehicle needs about twice the angle of attack for the same lift coefficient.*
- *Centre: L/D. 3.17 at 13.5° subsonic, 1.42 near 20° hypersonic.*
- *Right: pitching moment about the CG.*
  - *Subsonic (blue): trimmed with the elevons neutral at α ≈ 11.5°; ±10° of elevon moves trim across the flying
    range. The curve bends back up near 25°: a pitch-up tendency the report points out.*
  - *Hypersonic (orange): the shaded band is everything the surfaces can do; the trim range is where the band crosses
    zero.*

**All of it runs inside JSBSim.** The tables are written into the JSBSim XML as functions (`lv/spaceplane.py` →
`aircraft/spaceplane/spaceplane.xml`), so JSBSim evaluates the aerodynamics on the current state at every step. That
was the lesson of chapter 9: forces computed outside the simulator act one step late and pump energy into stiff
oscillations. The same tables drive a Python version of the model, used for trim and stability analysis. The two
agree to 1e-7 subsonic and to 5e-4 hypersonic (JSBSim interpolates the Mach dependence linearly).

### 13.5 Flying qualities: trim, stability, modes

**Trim and the glide.** An unpowered vehicle in a steady glide balances three things:
- lift against the weight's component across the path;
- drag against the weight's component along it;
- zero pitching moment.

The unknowns are α, the elevon setting and the flight-path angle. Solved for a range of speeds (sea level, gear up):

| Airspeed | α | Elevon | Glide angle | L/D |
|---|---|---|---|---|
| 60 m/s | 20.2° | −11.8° | −19.8° | 2.78 |
| 70 m/s | 14.7° | −3.3° | −17.7° | 3.13 |
| **75 m/s** | **12.8°** | **−1.1°** | **−17.6°** | **3.16 (best)** |
| 90 m/s | 9.0° | +3.3° | −19.1° | 2.89 |
| 110 m/s | 6.1° | +6.6° | −24.0° | 2.24 |
| 140 m/s | 3.6° | +9.4° | −36.4° | 1.35 |

At best L/D the vehicle comes down at 18°, against an airliner's 3°. Lifting bodies, and the Shuttle (−20° outer
glideslope), approach steeply and fast. They store energy in speed and convert it into a flatter path in the flare
just before touchdown. That trade between speed and path angle is what the landing law (next step) controls.
Faster means steeper, which also makes energy easy to dump. The speedbrake adds little on top: at 110 m/s and 3 km,
opening it 30° steepens the glide from −20.0° to −24.5°.

**Static stability.** A disturbance that raises the nose should produce a moment that lowers it: Cm decreasing with
α. The **static margin** expresses this as the distance from the CG back to the neutral point (where the lift
increment acts), here 3.8–5.2 % of the length. It is positive: stable but not stiff, typical of a vehicle designed
to be flown by a computer. Directionally, Cn_β = +0.003/° (the nose swings back into the wind). The dihedral effect
is Cl_β = −0.008/° (sideslip rolls the vehicle away from it). That is strong, as on every lifting body, and it shapes
the lateral modes.

**The modes.** Linearise the six-degree-of-freedom equations about a trimmed glide and the eigenvalues fall into the
classic aircraft modes. For an attitude-control engineer: a satellite's attitude has no natural frequency unless a
controller gives it one. An aircraft has built-in springs (static stability) and dampers (the damping derivatives),
so it oscillates on its own. Five modes matter:
- **Short period:** a fast pitch oscillation, α and pitch rate at nearly constant speed.
- **Phugoid:** a slow exchange of speed and height at nearly constant α.
- **Dutch roll:** a coupled yaw-roll wobble.
- **Roll subsidence:** how fast a roll rate dies out.
- **Spiral:** a slow tendency to tighten or straighten a turn.

![Modes vs speed](../docs/spaceplane_modes.png)

*Left: eigenvalues from 70 m/s (purple) to 170 m/s (yellow), at 1.5 km. Right: damping ratios vs airspeed, with the
trim angle of attack on the top axis.*

| Mode | Result (gear up) |
|---|---|
| Short period | 0.74–0.99 Hz, damping ratio 0.07–0.11 |
| Phugoid | 0.01–0.03 Hz, damping 0.3–0.4 |
| Dutch roll | 1.1–1.6 Hz, damping 0.08–0.19 |
| Roll and spiral | Merge into one slow oscillation, the **lateral phugoid**: 0.03–0.07 Hz; **unstable below α ≈ 5.5°** (above ~125 m/s near the ground) |

Three conclusions, each a requirement on the flight software:
1. **The fast modes are lightly damped.** The short period and the Dutch roll have damping ratios near 0.1: after a
   gust the vehicle rings for several cycles. A piloted aircraft needs about 0.35 for good handling; an autopilot
   needs it to track commands without overshoot. The control laws must add damping: rate feedback through the
   elevons (pitch) and the rudder and ailerons (yaw and roll). This is the stability augmentation every lifting body
   flew with.
2. **The lateral phugoid goes unstable at low α.** The strong dihedral effect and the small roll inertia couple roll
   and spiral into one slow oscillation. Above about 125 m/s near the ground (α below 5.5°) it diverges, with a
   period of about 14 s. Lifting bodies were known for lateral trouble at low angle of attack: the M2-F2's 1967
   crash began with a lateral oscillation. Either the control laws stabilise it, or guidance keeps α above 6° (fly
   the steep glide no faster than ~120 m/s), or both.
3. **The trim α moves a lot with speed** (17° at 70 m/s, 4° at 140 m/s), and the mode frequencies and damping move
   with it. The control-law gains will need scheduling with dynamic pressure, as on any aircraft.

**JSBSim agrees with the linear analysis.** A free glide was flown in JSBSim from the Python trim (110 m/s, 3 km):
- it holds α = 8.16° for 10 s;
- a 2° elevon pulse rings at 0.96 Hz with damping 0.10 (prediction 0.95 Hz, 0.09);
- a 3° aileron pulse rings at 1.25 Hz with damping 0.09 (prediction 1.24 Hz, 0.09).

The same check found one trap: JSBSim starts with the landing gear down unless told otherwise, adding a nose-down
moment the Python trim did not have. In an earlier run, the vehicle trimmed lower and faster with the gear down. After
the aileron pulse it then entered the unstable lateral phugoid and rolled into a spiral dive. The lesson about the
lateral phugoid applies to the real vehicle as much as to the simulation.

### 13.6 The avionics architecture

A launcher's avionics live a few minutes in a benign box under a fairing. This vehicle's have to survive and keep
working through **entry**: about 20 minutes inside a plasma sheath, with the nose at ~2100 K, no radio, no way of
stopping to think, and a sensor set that changes every few minutes. Most of the architecture follows from that, so this
section starts with the entry environment and works inwards.

**The entry environment, estimated.** The entry is not flown yet (that is a later step), but a first estimate is
enough to place the avionics. `sp.entry_environment()` assumes an equilibrium glide at α 30: lift plus the centrifugal
term balances weight. It applies the Sutton–Graves stagnation-point formula at the nose cap (radius 0.10 m) and a
swept-cylinder version at the fin leading edges (radius 15 mm, 50° sweep). Each heat flux is turned into the
radiative-equilibrium temperature the surface would reach. Expect accuracy within about 30 %. The small vehicle has a
low wing loading (~1.3 kPa), so it glides high and slows down early:

| | Estimate | Consequence |
|---|---|---|
| Peak heat flux at the nose | ~95 W/cm² at 6.4 km/s, 74 km | ~2100 K: beyond silica tiles (~1530 K). Nose cap and fin leading edges in C/SiC-class material. |
| Windward belly | ~1300 K | Tiles or ablator |
| Leeward top and sides | < 1000 K | Blankets |
| Plasma blackout | ~90 to ~45 km, ~10 min | No telemetry, no commands: the entry must be fully autonomous |
| Mach 5, where air data starts | ~45 km | Above this, nothing but the IMUs measures the flight |
| Dynamic pressure | 0.1 kPa at entry interface, ~1 kPa at peak heating, ~2.5 kPa by Mach 3 | Sets when each surface starts to work and each jet can stop |

![The avionics architecture, drawn around the heat shield](../docs/spaceplane_avionics.png)

*The architecture drawn around the heat shield (dashed red). Inside: the computers, IMUs and battery, kept cool.
Astride the line: every unit that needs an opening in the heat shield. Every unit sits on both buses. Each box says
when the unit works.*

**What entry does to the avionics, one effect at a time:**

1. **Heat, and where it goes.** The avionics sit in an insulated bay in the middle of the vehicle, under the coolest
   skin, and must stay below ~60 °C. Even so, the hottest moment inside comes **after landing**. Heat absorbed by the
   heat shield keeps soaking inwards for up to an hour, and the structure peaks then. The Shuttle had ground cooling
   connected on the runway for this reason. With no cooling loop at this size, the design relies on thermal mass,
   insulation, and switching off what is not needed once the vehicle has stopped.
2. **Every opening in the heat shield is a design problem.** Sensors have to see out; actuators have to move surfaces
   or vent gas. Each such unit needs a hole, and each hole is a place where hot gas can get in.
   - Air data: pressure ports drilled through the C/SiC nose cap. This is why a flush system is used rather than a
     probe, which would burn off.
   - Radar altimeters and the landing aid: antennas behind RF-transparent windows in the tiles.
   - Star tracker: a door in the leeward skin, closed before entry.
   - Gear: doors sealed through entry and opened by springs below 90 m. They are the biggest openings of all; a
     Shuttle gear door seal was a known risk.
   - Surface hinges: sealed gaps. Jets: nozzles flush with the skin.
3. **Blackout makes the vehicle autonomous.** From ~90 to ~45 km the plasma blocks the radio. Nobody on the ground
   can intervene; the flight software decides everything, and the recorder keeps what telemetry would have sent. There
   are two S-band antennas. The top one, in the thinner leeward plasma, regains contact first. (The Shuttle shortened
   its blackout by relaying upwards through data-relay satellites; a demonstrator would not.)
4. **The sensors change with the phase.** This is the biggest difference from a launcher or a satellite, and it is
   what the next figure shows. The IMUs are the only sensor working throughout:
   - **Star tracker:** orbit only. It gives a fresh absolute attitude before the deorbit burn, then its door closes.
   - **No external position fix at all** from the deorbit burn to the last ~30 km. Navigation is purely inertial for
     roughly 40 minutes: the burn, the coast to entry interface, and the entry itself. The error accumulated in that
     time has to fit inside what the energy management (TAEM) can absorb and what the landing aid can capture. This
     makes the IMU's quality an entry-dispersion parameter, not just a navigation one. (Satellite navigation removes
     most of this problem and is what modern vehicles carry. It is not in launchsim, and adding it is a decision for
     later.)
   - **Flush air data:** from Mach 5. It gives α, β and q̄, which the control law's gain scheduling needs, but no
     position.
   - **Landing aid:** angle and range to the runway, in the last ~30 km.
   - **Radar altimeters:** below ~1.5 km, for the flare.
5. **The effectors change too.** Above about 0.1 kPa of dynamic pressure the surfaces do nothing, so the vehicle is
   flown on jets, like a satellite. As q̄ builds, each axis hands over to the surfaces:
   - roll at ~0.5 kPa, when the wing flaps have the authority;
   - pitch at ~1 kPa, when the body flaps and elevons trim it;
   - **yaw last, near Mach 1.** At high α the rudder sits in the body's shadow (13.4), so jets have to provide yaw
     until α drops and the rudder clears the shadow. The Shuttle flew its yaw jets to Mach 1 for the same reason.

   So the RCS is not only for orbit: it is a flight-control effector through most of entry, and its propellant is sized
   for that.
6. **Fail-operational from the deorbit burn.** In orbit the vehicle can stop, hold a safe attitude and wait for the
   ground (fail-safe). From the deorbit burn on there is no safe state until it stops on the runway. Whatever fails, it
   must keep flying (fail-operational), and during blackout the ground cannot help.

![Which sensors and effectors work when](../docs/spaceplane_avionics_phases.png)

*From orbit to the stop (schematic in time). Top: the estimated nose heat flux and the blackout. Below: when each
sensor, link and effector is usable. Hatched means present but unusable (the radio in the blackout, the rudder in the
body's shadow). Dashed outline means not fitted.*

**Redundancy, sized for fail-operational:**
- **Flight control computers:** two, each a self-checking pair.
  - Each computer has a command lane and a monitor lane on separate processors. The lanes compare outputs every cycle;
    on any disagreement the computer takes itself offline.
  - The other computer runs the same software on the same inputs in hot standby, and takes over within one 60 Hz
    cycle. A cross-channel link exchanges state and health.
  - Two self-checking computers survive one computer failure. The Shuttle used four voting computers plus a backup,
    for a crewed vehicle; a demonstrator can accept less.
- **Buses:** two (MIL-STD-1553B class), every unit on both. Either computer can fly with either bus.
- **IMUs:** three, voted as on the launcher (6.9–6.12). With only two, a disagreement can be seen but the wrong unit
  cannot be identified.
- **Actuators:** electromechanical, each with two motors on one output, one motor driven by each computer. No
  hydraulics at this size.
- **Radar altimeters:** two, cross-checked against the landing aid's height. The other sensors exist singly because
  each phase has a fallback: before air data is available, the IMU plus a model of the trim α; on final approach, the
  landing aid's height.
- **Power:** one Li-ion battery feeding two power buses through solid-state switches. With no solar arrays, the
  mission lasts hours up to a couple of days, enough for a demonstrator.

![Where the avionics sit](../docs/spaceplane_avionics_layout.png)

*Where each unit sits, against the heat. The skin is coloured by its estimated peak temperature and drawn
transparent. Choices worth noticing:*
- *The IMUs sit on one stiff plate next to the CG, so lever-arm and flexing errors are smallest.*
- *The orbital-engine tank sits at the CG, so emptying it does not move the CG.*
- *The heavy, cool items (battery, computers) sit forward. This helps the static margin of 13.5.*
- *Everything that sees out (ports, windows, door, antennas) is placed where the heat is lowest that still lets it do
  its job.*

**What is simulated, and when:**

| Item | Step |
|---|---|
| Vehicle, aerodynamics, gear, actuators (rate limit, lag) | 10 |
| The entry environment estimate (`sp.entry_environment`) | 10 |
| The approach and landing flight software; then IMU, air-data, radar-altimeter and landing-aid models | 11 (next) |
| Energy management (TAEM) software, the speedbrake | After that |
| Entry guidance, RCS-to-surface blending, the star tracker in orbit, the entry heating along the flown trajectory | Entry |
| Two computers, voting, failure cases | With the FSW deep dive, once the phases fly |

#### Effectors in detail: the seven surfaces and the twelve jets

![Control surfaces](../docs/spaceplane_surfaces.png)

*Top left: the seven surfaces, deflected as on the approach. Top right: how the flight software's five commands
(pitch, roll, speedbrake, differential flap, yaw) are mixed onto them. Bottom: what one degree of each command does
across the angle-of-attack range, subsonic and hypersonic.*

The vehicle has the HL-20's set of surfaces:
- **Two wing flaps** on the trailing edges of the canted fins. They work as elevons: together they pitch, and
  opposed they roll.
- **Four body flaps** at the base. The upper pair only deflects up and the lower pair only down, so opening both
  pairs makes a speedbrake that adds drag with little net pitch.
- **A rudder** on the small centre fin.

Three lessons from the bottom panels shaped the flight software:

1. **The ailerons yaw the vehicle as much as they roll it, and the wrong way.** Subsonic, one degree of aileron gives
   Cl 0.0025 and Cn −0.0028. Hypersonic, the adverse yaw grows to more than the roll. A pilot would fight this with
   the rudder. The flight software instead gives the allocation the full 2 × 3 effectiveness table, so the right mix
   of aileron, rudder and differential flap comes out of one least-norm solution (14.4).
2. **The differential body flaps are the clean roll effector**, but they exist only while the speedbrake is open:
   with the flaps closed there is nothing to split. This is why the approach flies with the speedbrake partly open,
   and why the allocation's limits change with the speedbrake setting.
3. **At entry angles of attack (20–40°) the rudder is useless.** It sits in the body's shadow, where Newtonian flow
   puts no pressure on it. The elevons also lose most of their pitch power. Yaw at hypersonic speed must therefore
   come from the jets, or from the ailerons' adverse yaw used on purpose. That is the Shuttle's trick, and the reason
   the jets stay on in yaw until about Mach 1.

![Reaction control jets](../docs/spaceplane_rcs.png)

*The 12 jets in two aft pods: which way each one pushes, the moment each one makes about the CG, and which jets fire
together for each axis.*

The jets are sized from three demands:
- **Attitude control in orbit and before entry:** tens of seconds per manoeuvre is fine.
- **Holding attitude in the thin air of early entry** (q̄ around 0.1 kPa), against aerodynamic moments the surfaces
  cannot yet overcome.
- **Single-fault tolerance:** every sense of every axis has two jets.

Five newtons per jet gives 0.15 to 0.28 rad/s², enough for a 90° turn in about 6.5 s. The aerodynamic moments at
0.5 kPa, where roll hands over to the surfaces (above), are of the same order as the jet moments.

The layout follows the Shuttle's aft pods, without the forward jets:
- **Why no forward jets:** the nose is the hottest part of the vehicle and has no room.
- **What that costs:** every jet also translates the vehicle a little, which attitude control does not mind.
- **The weakest axis is roll**, on a 0.36 m lever.

The jet selection, pulse modulation and jet FDIR would reuse `fsw/lv_rcs.c` (6.13), as the capsule does. The layout is
assumed and not yet simulated: the jets fly in the entry step.

### 13.7 The launch to the new orbit

`lv/fly.py --alt 400 --incl 45 --out results/spaceplane_launch` flies the launcher with the spaceplane's 210 kg:

| | Result |
|---|---|
| Stage-2 cutoff | Transfer orbit 200.0 × 399.0 km, 44.987° |
| Circularisation (the kick stage standing in for the spaceplane's own engine) | 402.2 × 403.3 km, 44.986° (target 400 km, 45.00°); 4.0 kg of propellant |
| Stage-2 propellant at separation | 114.6 kg (45 kg on the sun-synchronous mission) |
| Peak acceleration | 4.5 g (the cap) |

Nothing changed in the launcher or its software; only the target. The launcher's guidance chooses the launch
azimuth from the target inclination.

### 13.8 Running it

```bash
python3 lv/spaceplane.py              # writes aircraft/spaceplane/spaceplane.xml, prints the vehicle report
python3 docs/spaceplane_sketches.py   # the figures of this chapter
python3 lv/glide_check.py             # free glide in JSBSim from the trim; pulse responses vs the linear modes (13.5)
python3 lv/fly.py --alt 400 --incl 45 --out results/spaceplane_launch   # the launch (13.7)
python3 lv/fly.py --payload 260 ...   # performance sweeps: payload mass [kg] on top of the 60 kg kick stage
```

The first run of `lv/spaceplane.py` takes about 20 s, mostly building the Newtonian tables; they are cached in
`aircraft/spaceplane/hypersonic.npz` (gitignored) until the file changes. The report lists:
- the mass budget;
- the glide table;
- static margins;
- the modes at three flight conditions;
- the hypersonic coefficients and control increments.

### 13.9 What is simplified

- **The shape** is approximated by analytic cross-sections matching the HL-20's proportions (a rounded top, a flatter
  bottom, fins canted at 50°). It drives only the hypersonic model and the figures; the subsonic model is the HL-20's
  own data.
- **Transonic aerodynamics** are a blend between two models valid only at the ends (13.4).
- **Reynolds-number effects** of the 0.2265 scale are ignored.
- **Inertia** is a box estimate and products of inertia are zero. The HL-20's real Ixz would couple roll and yaw a
  little more.
- **Mass budget** is first-order; the payload (32 kg) is what is left.
- **Hypersonic damping** comes from Newtonian theory, like the static coefficients. Real vehicles have extra damping
  effects that Newtonian theory misses.
- **The launch** carries the spaceplane as the old payload and kick-stage masses. Its folded shape does not change the
  launcher's aerodynamics (it is inside the fairing) and its CG is close enough.
- **The deployment** of the fins is not simulated yet.

---

*[Contents](../README.md#contents) · [← 12. Coming home: a guided entry capsule (step 9)](12-coming-home-a-guided-entry-capsule.md) · [14. The spaceplane's approach and landing (step 11) →](14-the-spaceplanes-approach-and-landing-step.md)*
