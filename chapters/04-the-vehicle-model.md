*launchsim · [Contents](../README.md#contents) · [← 3. Rocket primer: the ideas behind every piece](03-rocket-primer-the-ideas-behind-every.md) · [5. The flight software →](05-the-flight-software.md)*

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

**What the simulation does.** Since step 7, the 16 jets designed below are in the vehicle model, each one a JSBSim
`external_reactions` force at its place, pushing in its direction: 8 × 15 N on stage 2's aft skirt (set A) and
8 × 5 N on the kick stage's aft ring (set B). JSBSim works out each jet's moment about the CG of the moment,
including the sideways push a jet makes. The flight software fires them as on/off pulses (6.13). Stage 1 keeps
three pure moments, `rcs_roll`, `rcs_pitch` and `rcs_yaw`, as a stand-in for rolling a cluster by differential
gimbal (below). Until step 6 those pure moments, limited to ±50 N·m, did everything; `--set rcs_ideal=1` brings
that back.

**How the jets were designed.** The rest of this section shows how such a design is reached. The numbers come from
the vehicle model and the reference flight (flown with the ideal moments, before the jets existed).

#### Where the jets are needed

A reaction-control system (RCS) steers wherever the main engine can't:

| Phase | Who steers pitch and yaw | Who steers roll | Jet moment used in the reference flight |
|---|---|---|---|
| Stage 1 (0–154 s) | Engine gimbal | Jets in launchsim (see below) | Roll up to 3.7 N·m |
| Staging gap (3 s) | **Jets**: no engine is burning | Jets | Pitch saturates the 50 N·m limit (the stage-1 → stage-2 attitude blend) |
| Stage 2 (157–432 s) | Engine gimbal | Jets | Roll under 0.1 N·m |
| Coast (44 min) | **Jets** | Jets | Pitch up to 5.7 N·m (following the orbit as it curves) |
| Kick burn (2 min) | **Jets**: the kick engine is fixed | Jets | Pitch up to 3.8 N·m |

The vehicle the jets turn changes a thousandfold through the flight (from JSBSim's mass model):

| Configuration | Mass | CG (from the nose) | Roll inertia | Pitch/yaw inertia |
|---|---|---|---|---|
| Lift-off | 12 860 kg | 9.61 m | 465 kg·m² | 174 800 kg·m² |
| Stage 2 at ignition | 2 660 kg | 3.86 m | 123 kg·m² | 2 160 kg·m² |
| Stage 2 at cutoff | 460 kg | 3.20 m | 105 kg·m² | 930 kg·m² |
| Kick stage + payload, full | 210 kg | 1.90 m | 15 kg·m² | 88 kg·m² |
| Kick stage + payload, empty | 190 kg | 1.83 m | 15 kg·m² | 77 kg·m² |

So a launcher like this carries **two jet sets**: a larger one on stage 2 for the staging gap and roll in powered
flight, and a small one on the kick stage for the coast and the kick burn. On stage 1, a cluster of engines rolls
the vehicle by gimballing its outer engines in opposite directions. Launchsim models stage 1 as one engine, so the
same pure roll moment stands in.

#### How the layout and the jet size are chosen

```
 1 requirements        2 moment budget         3 geometry               4 jet size           5 checks
 which axes, which  ─► M = I·α + disturbance ─► longest lever arms,   ─► F = M / (2·arm),  ─► impulse bit and
 phases, how fast      × margin, per phase      couples, plumes away     pulse length          limit cycle; one-jet-
 (slew, settling),     (inertia table above)    from payload, sensors                          out redundancy;
 disturbances                                   and structure                                  propellant budget
```

The process for the kick-stage set:
1. **Requirements.** Three axes, coast and kick burn. Turn at up to 2°/s (the flight software's limit), and settle
   well within the 10–20 s attitude manoeuvres of the coast. Hold the burn against the kick engine's
   misalignment: a 2 mm offset and 0.1° tilt of its 150 N thrust, 1 m behind the CG, make about 0.6 N·m.
2. **Moment budget.** The full stack has 88 kg·m² in pitch. An angular acceleration of 5°/s² (2°/s reached in
   0.4 s) needs 7.7 N·m. Plus the 0.6 N·m disturbance, with margin, that's about 10 N·m. Roll needs less: 15 kg·m²
   and the same acceleration take 1.3 N·m.
3. **Geometry.** A jet's moment is its force times its lever arm, so the jets go where the arms are longest:
   - *Pitch and yaw:* as far from the CG as possible along the vehicle. The payload fills the front, so the jets go
     on the kick stage's aft ring, 3.1 m from the nose: an arm of **L = 1.2 m** from the full stack's CG (1.27 m
     empty; the arm changes as the CG moves).
   - *Roll:* as far from the axis as possible, at the skin: **R = 0.6 m**.
   - *Facing:* every jet fires tangentially to the skin, along the vehicle's y or z axis. Fired in pairs, the jets
     make **couples**: two equal and opposite forces whose moment needs no net force, so the stage turns without
     being pushed off its path.
   - *Plumes:* none points forward, so no exhaust reaches the payload, the star trackers (which look along −z and
     +y, 6.4) or the separation plane.
4. **Jet size.** Two jets fire together for pitch or yaw: 2·L·F = 10 N·m gives F ≈ 4 N, rounded up to **5 N**
   (12 N·m). The same jets give 2·R·F = 6 N·m in roll, more than needed.
5. **Checks.**
   - *Impulse bit and limit cycle.* A jet can't fire for less than its minimum pulse, about 10–20 ms. A pair
     fired for 20 ms changes the stage's rate by 2·5 N·0.02 s·1.2 m / 88 kg·m² = 0.16°/s. Attitude hold then
     becomes a **limit cycle**: the stage drifts across a deadband, a pulse turns it back, and so on. Finer
     pointing needs shorter pulses or smaller jets. That trade often leads to two jet sizes on one stage.
   - *One jet out.* With four pods of two, each axis has a second way to be controlled (below). This is the
     actuator side of the redundancy that 6.9 applies to sensors.
   - *Propellant.* The reference flight's coast, kick burn and first minute in orbit use about 95 N·m·s of jet
     moment. Over the arms, that's about 80 N·s of jet impulse. Cold nitrogen (specific impulse about 70 s) needs
     0.12 kg for it; hydrazine (about 220 s) needs 0.04 kg. Real budgets multiply this several times: pulsing
     wastes impulse that the simulation's ideal moment doesn't, and a real mission adds payload deployment and a
     collision-avoidance manoeuvre. That still makes a kilogram or two against the kick stage's 20 kg of main
     propellant.

![Reaction-jet layout](../docs/sketch_rcs_layout.png)

*The kick-stage jet set: four pods at 90° on the aft ring, two 5 N jets each, all firing tangentially. The blue
cones are the exhaust plumes, so each jet pushes the opposite way. Pitch and yaw act about the CG (dot), 1.2 m
ahead of the ring. Roll acts at the 0.6 m ring radius.*

| Jet | Pod | Push direction | Moment from one jet (roll, pitch, yaw), in units of F |
|---|---|---|---|
| J1 | +y | +z | (+R, +L, 0) |
| J2 | +y | −z | (−R, −L, 0) |
| J3 | −y | +z | (−R, +L, 0) |
| J4 | −y | −z | (+R, −L, 0) |
| J5 | +z | +y | (−R, 0, −L) |
| J6 | +z | −y | (+R, 0, +L) |
| J7 | −z | +y | (+R, 0, −L) |
| J8 | −z | −y | (−R, 0, +L) |

Firing pairs:
- **Roll:** J1 + J4 or J6 + J7 for +roll; J2 + J3 or J5 + J8 for −roll. These are pure couples: the forces cancel.
- **Pitch:** J1 + J3 for +pitch, J2 + J4 for −pitch.
- **Yaw:** J6 + J8 for +yaw, J5 + J7 for −yaw.
- Pitch and yaw pairs push the stage sideways too (10 N). Over a coast of corrections it adds a few cm/s, which
  guidance absorbs. A layout with forward pods would make pure couples for pitch and yaw as well, but the front
  of the kick stage belongs to the payload.

![Which jets fire for each axis](../docs/sketch_rcs_firing.png)

*Which jets fire for +roll, +pitch and +yaw, and the moment they make (orange, drawn at the CG).*

**The stage-2 set**, by the same process:
- *Requirement:* the staging gap, where the flight software asks for its full 50 N·m to turn the 2.6 t upper stack
  (2 160 kg·m²: 1.3°/s² of angular acceleration), and roll in powered flight.
- *Geometry:* the stage's aft skirt, 5.9 m from the nose, about 2.0 m behind the CG. These jets sit inside the
  interstage until stage separation, which is exactly when they're first needed.
- *Size:* 2·2.0 m·F = 50 N·m gives F = 12.5 N; 15 N jets, again 8 of them in 4 pods.

**From design to flight software.** Ideal moments hide what makes RCS an avionics subject: turning a requested
moment into on/off pulses, minimum impulse bits, the limit cycle, jets that fail closed or stuck open, and the
propellant actually used. Step 7 models all of these; 6.13–6.15 describe how.

### 4.6 The vehicle as a system: what is inside

Launchsim models the vehicle as point masses, tanks and engines (4.1, 4.2). A real launcher is a machine full of
tanks, pipes, valves, pumps, wires and boxes. Sections 4.6–4.11 describe what that machine looks like and how it is
built, using launchsim's vehicle as the example. Where a choice depends on the design, they say so: Electron-class
vehicles use carbon composite and printed engines; most larger launchers use aluminium-lithium alloy and welding.
Both routes are described.

![System schematic](../docs/struct_schematic.png)

*The whole vehicle as a system (not to scale). Colours show what flows: liquid oxygen (blue), kerosene (orange),
helium and cold gas (aqua), data (dotted). Each stage is a complete propulsion system with its own tanks, pressurant,
valves, engines and stage avionics. The flight computer sits in the kick stage's avionics bay and reaches the other
stages through connectors that open at separation.*

Every stage carries the same building blocks:
- **Tanks.** One for liquid oxygen (LOX), one for kerosene, usually sharing a wall (4.7). LOX is 1.4 times as dense
  as kerosene, and the engines burn 2.4 kg of it per kg of fuel, so the LOX tank holds about 1.7 times the volume.
- **Pressurant.** Helium in high-pressure bottles, often submerged in the LOX: at −183 °C a bottle holds much more
  gas. A **regulator** lets it into the tanks as they empty, keeping them at 2–4 bar. That pressure does three jobs:
  it pushes propellant into the pumps without boiling at the inlet (cavitation), it stiffens the tank walls (4.8),
  and it fills the space the propellant leaves.
- **Feedlines and valves.** A feedline from each tank to the engines. With LOX on top, its line must pass through or
  around the kerosene tank (a tunnel or "downcomer"). **Prevalves** at the tank outlets isolate the engines;
  **fill/drain** valves load propellant on the pad; **vent and relief** valves let boil-off out and protect the
  tank from over-pressure.
- **Engines.** Pump-fed on stages 1 and 2: Electron-class engines drive their pumps with electric motors and
  batteries; most others burn a little propellant in a gas generator to drive a turbine. Each engine has its own
  main valves and a gimbal with two actuators (thrust-vector control, 3.5). The kick stage's small engine is
  pressure-fed: tank pressure alone pushes the propellant, so the tanks must be stronger, but there is no pump.
- **Reaction jets** (4.5, 6.13): a cold-gas bottle, latch valves and four pods on stage 2; small thrusters on the
  kick stage.
- **Avionics.** The flight computer and navigation sensors once, in the stage that reaches orbit; on each stage,
  engine controllers, power, sensors, and a **flight-termination system** that can end a flight that goes wrong.
- **Structure.** The tank walls themselves, plus skirts, the interstage, the intertank (if any), the thrust
  structure, separation rings and the fairing.

![Avionics block diagram](../docs/struct_avionics.png)

*The avionics as blocks. Filled boxes are modelled in launchsim (sensors and flight software from chapter 6,
actuators through the harness). Dashed boxes are not. Flight termination is kept apart from the flight computer on
purpose: it must work when everything else has failed, so it has its own receivers (or, on newer vehicles, its own
navigation, deciding by itself), its own battery and its own wiring.*

### 4.7 The stack, inside out

![The stack, cut away](../docs/struct_stack.png)

*Launchsim's vehicle drawn to scale from its propellant masses. Each tank is a 1.14 m barrel closed by elliptical
domes (height = radius ÷ √2, the classic proportion: shallow, but with even stresses). With common bulkheads the
stack comes to 18 m, the length of the vehicle model; with four separate tanks it would be about 19 m.*

| Station (m from the nose) | Item |
|---|---|
| 0 – 3.2 | Fairing (two halves) over the payload (1.0–2.0) and the kick stage (2.0–3.2) |
| 3.2 – 6.1 | Stage 2: forward skirt, LOX and kerosene sharing a common bulkhead, aft skirt with the engine and jets |
| 6.1 – 7.3 | Interstage: stays with stage 1; hides stage 2's nozzle |
| 7.3 – 16.6 | Stage 1 tanks: 5.5 m of LOX tank, common bulkhead, 3.7 m of kerosene tank |
| 16.6 – 18 | Engine section: thrust plate, nine engines, aft skirt; the T-0 umbilical plugs in here |

How the pieces are arranged, and why:
- **LOX forward, kerosene aft.** The denser propellant on top puts the CG further forward, which helps
  aerodynamic stability (3.5). The price is the LOX feedline running through the kerosene tank. Some vehicles do
  the opposite to keep the cold line short.
- **Common bulkhead.** One dome separates the two propellants instead of two domes and a dry intertank between them.
  It saves length and mass (here about 0.6 m per stage). It is harder to make: the dome has LOX at −183 °C on one side
  and kerosene, which must not freeze, on the other, so it needs insulation (often a sandwich with a foam or
  honeycomb core). It must also hold the pressure difference both ways. Saturn V's second and third stages, Centaur
  and Falcon 9 use one; others keep separate domes with an intertank between them.
- **Skirts.** The short cylinders beyond the domes carry the load from one tank to the next and give a place for
  rings, connectors and equipment.
- **Interstage.** It belongs to stage 1 and is dropped with it. Inside sit stage 2's nozzle and, on stage 2's aft
  skirt, the cold-gas jets.
- **Engine section.** Nine engines (eight round one) push on a **thrust plate**, which spreads 200 kN into the aft
  skirt and the tank wall. Gimbals let each engine (or the cluster) tilt for steering.

![Stage 1's engine section](../docs/struct_engines.png)

*The engine section seen from aft. The LOX downcomer ends in a ring manifold, the kerosene feed in another; each
engine hangs from the thrust plate on its gimbal.*

### 4.8 What the structure must carry

A launcher's structure is designed by a handful of load cases. Launchsim's own numbers give a feel:
- **Thrust, pushing the stack from below.** At lift-off stage 1 makes 183 kN. Spread around the circumference
  (2π × 0.6 m) that is a compressive **line load** of 49 kN per metre at the aft end, falling towards the top as less
  mass remains above. Near burnout the acceleration reaches 4.5 g (5.5), and the stage above presses down 4.5 times
  its weight.
- **Bending.** Wind and angle of attack make a side force on the nose, which bends the vehicle. The bending moment
  adds compression on one side and subtracts it on the other. Launchsim's no-wind flight peaks at 17 deg·kPa of
  α·q, small; real design cases include strong winds and gusts and are several times that. Bending is usually what
  sizes the upper part of the first stage.
- **Pressure.** At 3 bar inside a 0.6 m radius, the wall carries a **hoop** load of p·R = 180 kN/m and an **axial**
  load of p·R/2 = 90 kN/m, in tension. That axial tension is larger than the 49 kN/m of thrust compression: while
  pressurized, the tank wall is pulled, not crushed. This is **pressure stabilization**, and why tanks are pressurized
  before the vehicle is lifted vertical or loaded. Taken to the limit it gives a **balloon tank**: the original
  Atlas and the Centaur upper stage have stainless-steel walls so thin that they collapse unless pressurized.
- **Buckling.** A thin cylinder under compression doesn't crush; it buckles at a fraction of the stress the metal
  could take. The classical formula overestimates real shells (they have imperfections), so designers multiply it
  by a **knockdown factor**, often 0.3 or less. The answer is to stiffen the wall without making it thick: a grid of
  ribs (isogrid, orthogrid), stringers and rings, or a sandwich (two skins on a core).
- **Other cases:** transport and lifting on the ground; the pad, standing fuelled in the wind; sloshing propellant;
  the shock of stage separation and fairing jettison; acoustic and vibration loads near lift-off and max q;
  cryogenic shrinkage (aluminium shrinks about 0.4 % from room temperature to LOX temperature).

From pressure alone the wall would be thin: an aluminium-lithium wall with a working stress of 400 MPa needs
p·R/σ = 0.3e6 × 0.6 / 400e6 ≈ 0.5 mm. Real walls of a 1.2 m vehicle are a few millimetres. The rest is set by
buckling when unpressurized, by the weld lands (thicker strips where welds go), by handling, and by the minimum a
factory can make. The **safety factors** are small compared with aircraft, because every kilogram of structure is a
kilogram less payload: typically 1.1 on yield and 1.25–1.4 on ultimate. Tanks are **proof-tested** above their
flight pressure before they fly.

Stage 1's dry mass in the model is 950 kg, including the interstage and nine engines, for 9.25 t of propellant: a
structural ratio of about 10 %. The tank walls are a few hundred kilograms of that, which is why the material and the
way the wall is stiffened matter so much.

### 4.9 How the cylinders are made

**Metal: aluminium alloys, machined and welded.** Most launch vehicles build their tanks this way, from classic
weldable aluminium (2219, used for the SLS core stage) or aluminium-lithium (2195, 2198: Falcon 9, the Space
Shuttle's later external tanks). Aluminium-lithium is a few percent lighter and stiffer than classic alloys, and
stays tough at cryogenic temperatures.

![Making a metal tank](../docs/struct_metal_tank.png)

*From plate to tank, in four steps (the ribs are drawn about ten times their real size).*

1. **Machine the grid, flat.** A thick plate, often 10–20 mm, goes onto a large gantry mill. The cutter pockets it
   down to a skin of 1–3 mm and leaves ribs standing, in triangles (**isogrid**, Atlas V) or rectangles
   (**orthogrid**, the SLS core stage). Around 90 % of the plate ends up as chips, which are recycled. Thick
   lands are left where welds and fittings will go. Large flat areas can also be thinned by **chemical milling**:
   the parts to keep are masked, and the rest is etched away in a bath.
2. **Form it to the radius.** The machined panel is rolled or brake-formed into a curved sector, ribs on the inside.
   Forming a ribbed panel without cracking the ribs is an art; some makers form first and machine the curved panel
   on a five-axis machine instead. Others skip ribs and use separate **stringers** (stiffeners running
   lengthwise) and **rings**, riveted or welded to a plain skin.
3. **Weld the panels into a barrel.** Three or four panels make a barrel; barrels make a tank. The seams are joined
   by **friction-stir welding** (FSW): a spinning tool with a pin plunges into the joint and travels along it,
   stirring the two edges together hot but solid. Nothing melts, so the alloys that crack in fusion welding (most
   aluminium-lithium) join cleanly, with fewer defects and less distortion. The welds are then inspected
   (ultrasound, X-ray) and the tank is pressure-tested.
4. **Domes and Y-rings.** Domes are made of **gores** (petal-shaped pieces stretch-formed over a die) welded together
   with a polar cap. More and more often they are **spin-formed** in one piece: a disc spun on a lathe and pushed
   over a mandrel by rollers, like pottery in metal. The **Y-ring**, a machined forged ring with a Y cross-section,
   joins dome, barrel and skirt where the three meet; it is one of the most loaded parts of the tank.

**Composite: carbon fibre, laid up and cured.** Rocket Lab builds Electron's structure, tanks included, in carbon
composite. Composite is lighter for the same stiffness, and the shape is made in one piece rather than welded. It
is harder in other ways: a LOX tank must not react with liquid oxygen even when hit, and it must not leak through
micro-cracks when it shrinks at −183 °C.

![Laying up a composite barrel](../docs/struct_composite.png)

*Left: a fibre-placement head lays bands of carbon tows on a turning mandrel. Right: what a laminate is.*

1. **Lay-up.** Carbon fibres, pre-impregnated with resin (**prepreg**), are laid on a **mandrel**, the inside shape
   of the part, by a robot head that places and compacts narrow tows (**automated fibre placement**), or by hand. Each
   layer (**ply**) is 0.1–0.2 mm thick, its fibres running one way. The **laminate** stacks plies at chosen
   angles: 0° along the vehicle for thrust and bending, ±45° for shear and torsion, 90° around for pressure.
   Strength is put where the load is, in the direction it acts.
2. **Inserts and joints.** Metal rings and fittings (bosses for valves, attachment rings) are laid in or bonded on.
   Plies are added locally where loads concentrate and dropped off gradually elsewhere.
3. **Cure.** The part is bagged under vacuum and heated, in an autoclave (an oven under pressure) or in an oven
   with resins made for curing without one. The resin flows, wets the fibres and hardens.
4. **Mandrel out, inspect, test.** The mandrel is pulled out, dissolved or taken apart in segments. The part is
   inspected by ultrasound for voids and delaminations, then pressure-tested, often cryogenically.

Sandwich panels, made of two thin composite skins bonded to an aluminium honeycomb or foam core, make stiff, light
parts that carry no pressure: **fairings**, **interstages**, payload adapters.

### 4.10 How the other parts are made

- **Engines.** Combustion chambers and nozzles are increasingly **3D printed** in metal: a laser or electron beam
  melts powder layer by layer. Rocket Lab prints most of the Rutherford engine. Printing lets the **regenerative
  cooling channels** run inside the chamber wall, where the fuel flows before burning and keeps the wall from
  melting, in a single piece instead of hundreds of brazed parts. Printed parts are then heat-treated, machined at
  their interfaces and pressure-tested. Turbopumps and electric pumps have precision-machined impellers, housings and
  bearings.
- **Rings and fittings.** Separation rings, Y-rings, gimbal mounts and the thrust structure start as **forgings**:
  seamless rolled rings or forged billets, with the metal's grain following the shape. They are machined to final
  size on five-axis machines, often removing most of the forging.
- **Pressurant bottles (COPVs).** Composite-overwrapped pressure vessels: a thin metal liner (aluminium or titanium)
  wound with carbon fibre on a filament-winding machine. They hold helium at 300 bar or more and weigh a fraction of an
  all-metal bottle.
- **Feedlines.** Aluminium or stainless tubes with **bellows** and gimbal joints that let them flex as tanks shrink
  when cold, and as the engines gimbal. Valve bodies are machined from forgings and sealed for cryogenic service.
- **Separation systems.** **Frangible joints**, a grooved ring broken by a confined explosive cord, give a clean cut
  without debris. Others use pyrotechnic bolts, or pneumatic pushers that work without explosives. Springs or gas
  pistons push the parts apart.
- **Harnesses and boxes.** Wiring harnesses are built on full-size boards. Avionics boxes are machined aluminium
  housings with circuit boards that must survive vibration, shock, vacuum and radiation.
- **Thermal protection.** Spray-on foam insulation on cryogenic tanks (less on small, fast vehicles), cork or
  ablative coatings where engines and plumes heat the base.

### 4.11 From parts to a vehicle

Each tank and stage goes through **acceptance tests** before flight: proof pressure (above the flight pressure),
leak checks, and for cryogenic tanks often a cold test with liquid nitrogen. Engines are hot-fired on a test stand.
Complete stages are often fired on the stand too (a "stage test" or static fire).

Integration then happens vertically, building the stack up on the pad or in a tower, or horizontally, as Electron and
Falcon 9 do: the stages are joined lying down on a transporter-erector, rolled to the pad and raised. The payload,
already encapsulated in its fairing, joins last.

**What launchsim keeps of all this.** The vehicle model treats the structure as rigid point masses with the right
masses, CGs and inertias. That is good enough for guidance, navigation and control of a rigid vehicle. It leaves out
what structures add to the control problem: **bending modes** (the vehicle flexes; a gyro on a flexing body measures
the flexing too), **slosh** (propellant moving in the tanks pushes the vehicle around) and the loads themselves (α·q
is reported but not checked against a structural limit). Since step 8, bending and slosh are modelled (4.12); the
loads are still not checked.

### 4.12 Bending and slosh (step 8)

Until step 7 the vehicle was rigid. A real launcher bends, and its propellant moves. Neither matters much for the
trajectory, but both matter a lot for the control loop. They are where classic TVC designs go wrong: a gyro on a
bending stack measures the bending too, and a control loop that reacts to it can pump energy into the structure.
Step 8 adds both to the plant (`lv/flex.py`, `--struct both`) and gives the flight software the filter that keeps
them apart.

![Bending and slosh](../docs/struct_flex.png)

*Left: the stack's first two bending modes at lift-off (deflection exaggerated about 150 times). The arrows show the
local axis at the IMU and at the engine: in mode 2 the IMU's slope is about twice mode 1's. Right: slosh. The liquid's
free surface rocks in the tank; the standard model replaces the liquid by a fixed mass and a sloshing mass on a spring
whose stiffness is set by the thrust acceleration.*

**Bending: the stack as a beam.** The vehicle is modelled as a free-free beam along its length:
- *Mass:* rebuilt from JSBSim's live masses every half second. Dry masses are spread over their stations (4.7); each
  liquid is a column at the aft end of its tank, so the distribution changes as the tanks drain.
- *Stiffness:* one bending stiffness EI = 1.4·10⁸ N·m² for the whole stack, that of a 3 mm carbon-composite wall
  of 0.6 m radius (E ≈ 70 GPa, EI = E·π·R³·t). Joints and skirts are softer in reality; `--EI` changes it.
- *Modes:* a finite-element model (40 beam elements) gives the frequencies and shapes. The first two are kept, in
  pitch and in yaw, with 1 % structural damping. Each is a mass on a spring in its own coordinate q:
  `q'' + 2ζω q' + ω² q = Q`, where Q is the work the lateral forces do through the mode shape.

![Mode shapes and frequencies](../docs/struct_modes.png)

*Left: the two mode shapes at lift-off and near stage-1 burnout. Right: the frequencies rise as stage 1 burns,
because the beam keeps its stiffness but loses most of its mass: mode 1 from 6.3 to 13 Hz, mode 2 from 18 to 33
Hz. Once stage 1 is gone, stage 2's short, stiff stack bends at 76 Hz, above what the 60 Hz software can see; the
model leaves such modes out (a real IMU filters them before sampling).*

What bending does, in the model:
- **It tilts the engine.** The engine mount turns with the local slope of the stack. The thrust points a little off,
  and that pushes the rigid vehicle and excites the modes in turn.
- **It reaches the sensors.** The IMU, in the kick stage near the nose, turns with the local slope there. Its
  gyros measure that rotation rate on top of the vehicle's, and its accelerometers the local lateral acceleration.
  Navigation and attitude control see a vehicle that oscillates.
- **The engine's side force excites it,** and so does slosh.

**Slosh: a mass on a spring.** In each of the four main tanks, the liquid's first lateral sloshing mode is
replaced by the standard **equivalent mechanical model**: a fixed mass that moves with the tank, and a sloshing mass
m₁ on a spring near the free surface. For a cylindrical tank of radius R filled to depth h, with thrust acceleration a:

    m₁ = m_liquid · 2R / (ξ (ξ² − 1) h) · tanh(ξ h / R),     ω² = (a ξ / R) · tanh(ξ h / R),     ξ = 1.841

| Tank | Liquid depth | Sloshing mass m₁ | Slosh frequency |
|---|---|---|---|
| Stage-1 LOX, at lift-off | 5.6 m | 300 kg of 6 529 kg (5 %) | 1.1 Hz at 1.4 g, 1.9 Hz at 4.5 g |
| Stage-1 kerosene, at lift-off | 3.3 m | 210 kg of 2 721 kg (8 %) | the same: once h > R it depends only on R and a |
| Stage-2 LOX, full | 1.3 m | 300 kg of 1 518 kg (20 %) | the same |
| Stage-2 LOX, near cutoff | 5 cm | 50 kg of 60 kg (83 %) | 0.4–0.8 Hz: a shallow puddle rocks slowly |

Two consequences stand out. The slosh frequencies, 1–2 Hz, sit close to the attitude loop's 0.4 Hz, much closer
than bending does. And as a tank drains, more and more of what is left sloshes. Bare tank walls damp slosh very
little (ζ ≈ 0.005, the default); ring **baffles** raise that to 0.02–0.05 at the price of their mass (`--slosh-zeta`).
Below about 1 m/s² of thrust acceleration (coasts) the model doesn't apply: the liquid floats rather than sloshes,
and the model lets the motion settle.

**How it is coupled to JSBSim.** JSBSim still flies a rigid vehicle that carries all the propellant. The harness adds:
- *Slosh forces:* the force each sloshing mass exerts, as an external force at its station (`slosh_*` in
  `electron.xml`). The sloshing masses' accelerations and the vehicle's response to their forces are solved together
  each step; a lagged coupling ran away in stage 2 near cutoff, where the sloshing liquid is a large part of the
  stage (9).
- *Engine tilt:* the local slope at the gimbal, added to the engine angles JSBSim receives.
- *Sensors:* the flex rotation and lateral velocity at the IMU, added to the IMU's increments (`--nav inertial` or
  `stellar`) or to the sensed rates and specific force (truth navigation).

**Why a control loop can shake its own vehicle.** Follow the signal around the loop:
1. Mode 2 vibrates at 19 Hz. At the IMU the stack's slope swings back and forth, so the gyros read a 19 Hz rate
   that the vehicle as a whole doesn't have.
2. The attitude loop takes it for a real rate and commands a moment against it: a 19 Hz gimbal command.
3. The gimbal swings the engine at 19 Hz. Its side force pushes on the beam where mode 2 has a large shape, and the
   mode is driven again.

Whether step 3 adds energy to the mode or takes it away depends on the **phase** of the whole chain at 19 Hz. That
phase includes the gyro's position on the mode shape, the 60 Hz sampling, the actuator's 40 ms lag and the computing
delay, and it is very hard to know well. If the loop's gain at 19 Hz is high enough and the phase is wrong, each cycle
adds more energy than the 1 % structural damping removes, and the mode grows. Here it grew until the gimbal reached
its rate limit: 30°/s is only 0.25° of amplitude at 19 Hz. The result was a **limit cycle**: 9 mm at the nose,
7.7°/s at the gyros, and the gimbal shaking at 19 Hz by about 0.25° on top of slower swings of up to 1.4° (8.8). On a real vehicle that means an actuator worn out within
minutes, fatigue in the structure, and an attitude estimate polluted by vibration. In the worst case the structure
fails.

**The flight software's answer: a bending filter.** The moment commands for pitch and yaw go through a filter before
they become gimbal angles while stage 1 steers. The filter has to do two things at once:
- **reduce the loop's response at the bending frequencies,** 6 to 33 Hz as stage 1 burns, and
- **barely touch it at the rigid-body frequency,** 0.4 Hz. Phase lag there eats into the stability margin the loop
  needs against the vehicle's aerodynamic instability (3.5) and against slosh, whose 1–2 Hz sits just above.

`bend_filt` chooses the sections (bits, which can be combined):
- **Low-pass** (bit 1, the default): second order, ζ 0.7, corner at 9 Hz. It costs about 4° of phase at 0.4 Hz and
  takes 13 dB off at mode 2, together with about 140° of extra phase, which changes the sign of the feedback there.
  It doesn't need to know where the modes are.
- **Notches** (bits 2 and 4): a narrow cut at each mode's predicted frequency, moved as propellant burns. The
  prediction is a table of frequency against stage-1 propellant, computed from the structural model and loaded as
  mission data (`bend_tab_m`, `bend_tab_f`, `bend_tab_f2`). Notches cost almost no phase at low frequency, but they
  are narrow: they work only if the structure is where the model says it is.

![Bending filter frequency response](../docs/struct_bend_filter.png)

*Gain and phase of the filter options. Shaded: where modes 1 and 2 travel during stage 1. A low-pass must sit
between the rigid loop (0.4 Hz) and slosh (1–2 Hz) on one side and the first bending mode on the other: at 9 Hz it
leaves the low frequencies almost untouched. At 2 Hz it puts 16° of lag on the rigid loop and far more on slosh,
and the slosh became unstable (8.8).*

That squeeze, between slosh and the attitude loop below and bending above, is the core of launcher TVC design.
Real programmes handle it with stability analysis (Nichols charts, gain and phase margins) at many points along the
flight, with the structural frequencies dispersed by ±20–30 % because test data on a full stack only arrives late.
launchsim checks by flying instead: 8.8 flies the filter options against a stack 25 % softer and 30 % stiffer than
the model the notches were tuned on.

---

*[Contents](../README.md#contents) · [← 3. Rocket primer: the ideas behind every piece](03-rocket-primer-the-ideas-behind-every.md) · [5. The flight software →](05-the-flight-software.md)*
