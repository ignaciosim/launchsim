*launchsim · [Contents](../README.md#contents) · [← 26. Bringing the waverider in from orbit: hypersonic entry (step 22)](26-bringing-the-waverider-in-from-orbit.md)*

## 27. From sketch to solid: the waverider's mechanical design (step 23)

Chapters 22 to 26 designed and flew the waverider as **surfaces and numbers**: a panel mesh for the aerodynamics, a
list of masses at stations, hinge lines, jet positions. None of it has to be physically buildable for the
simulation to run. A panel mesh can overlap itself, a control surface can be hinged where the body is 1 cm thick,
and the flight software never notices.

Mechanical design is where that stops. This chapter follows the waverider from those surfaces to a **solid model**:
a CAD model with real volumes, parts, gaps and mechanisms. It grows in steps, each ending in a model you can open in
FreeCAD and a set of checks against the simulation. Step 1, the outer shape, and step 2, the inside (which turned
into a redesign: skids, a smaller tank, a CG further aft, a rebuilt vehicle model), are done. As everywhere in this README,
the thread is control: what each mechanical decision does to the plant that chapters 24 to 26 controlled.

### 27.1 How a vehicle like this comes together

Aerospace vehicles are designed **outside in**, and in loops.

1. **The outer mould line (OML)** is the surface the air sees. For a waverider it comes straight out of the
   aerodynamic design (chapter 22): the shape *is* the aerodynamics. On a hypersonic vehicle the OML is also the
   outer face of the thermal protection, so it is the one surface nobody may move without redoing the aerodynamics
   and the heating.
2. **The inner mould line (IML)** is the OML moved inward by the thermal protection's thickness. The load-carrying
   structure lives inside it. Where the tiles are thick, the structure loses depth. On a body that is 14 cm deep at
   the avionics bay (26.9), that is not a detail.
3. **The internal arrangement** ("packaging") places everything inside the IML: tanks, avionics, battery, gear, and
   the actuators behind the hinge lines. The question is whether it fits, with room for access, cabling and plumbing,
   and where the centre of gravity ends up.
4. **Structure and thermal protection** are sized on the loads the flight produces: the heat flux and heat load
   along the entry (chapter 26), the dynamic pressure, the normal load factor, landing loads.
5. **Mechanisms**: the hinges and actuators of the control surfaces (sized on the hinge moments and rates the
   flights logged), the gear's retraction, the doors and their thermal seals, the separation from the launcher.
6. **The loop closes**: the mass, centre of gravity and inertias of the real design go back into the simulation,
   and the campaigns are flown again. The design converges when the vehicle the controllers fly is the vehicle the
   CAD describes.

Each step can push back on an earlier one. A gear well that does not fit moves the gear, which moves the CG, which
changes the trim and the elevon deflections. That changes the hinge moments, and so the actuators.

**The tools.** The model is written as Python code with CadQuery, on the OpenCASCADE geometry kernel (the kernel
FreeCAD uses). It is **code CAD**: `lv/wr_cad.py` reads the very arrays the aerodynamics uses (`lv/wr_vehicle.py`),
so when the shape changes, the CAD regenerates. It lives in git with everything else. The output is **STEP**
(`cad/waverider_oml.step`), the neutral exchange format every CAD tool reads, so the model can be inspected,
measured and sectioned interactively in FreeCAD (27.5). The pictures in this chapter are rendered from the same
solids with VTK (`lv/cad_render.py`).

### 27.2 Step 1: the outer mould line

![From the aerodynamic panel mesh to a solid](../docs/wr_cad_steps.png)

*The four stages of step 1. (a) The starting point: the 5,360-triangle panel mesh the aerodynamic tables were computed
on (chapter 23). (b) The body cut at 48 stations; each station has an upper curve (blue) and a lower curve (orange)
meeting at the leading edge (black). (c) The solid: one B-spline surface through all the upper curves, one through
all the lower ones, sewn along the leading edges and closed by the flat base. (d) The control surfaces cut out and
pulled apart.*

**Why not convert the mesh?** A triangle mesh is a good enough description for computing pressures, but a poor one
for design. Its surfaces are faceted, so offsetting them inward by a tile thickness, cutting a hinge line or
intersecting a gear well gives ragged results. CAD works on exact surfaces (B-splines here) and builds everything
else from them.

**How the body is built.** The waverider's two surfaces are of different kinds (chapter 22). The **upper surface** is
a free-stream surface: it runs straight back from the leading edge, so its height depends only on the spanwise
position. The **lower surface** is made of streamlines of the design cone's flow. At each of 48 stations (closer
together at the nose, where the sections grow fastest), `lv/wr_cad.py` samples both: 31 points on each curve,
clustered towards the leading edges where the curvature is. Two B-spline surfaces are then fitted through the
grids, each collapsing to a point at the nose. Sewn together (0.05 mm tolerance), they leave a single open
boundary at the base. A flat face on the plane of the base closes it, and the closed shell becomes a solid.

**What did not work first.** The obvious construction, a *loft* through the 48 section wires, produced an invalid
solid. A single cut on it took 81 s, against 6 s for the fitted surfaces. The first elevons were lofted
as slabs between the lower surface and a copy raised by 3 cm. Their tops only approximated the body's surface, and
the coves they left were ragged (50 faces where 15 are needed). Both failures teach the same thing: in CAD,
**surface quality decides everything downstream**. Every later cut, offset and intersection inherits it.

**The control surfaces** follow the aerodynamic model, where the elevons and the body flap are the lower-surface
panels behind the hinge line (22 cm chord, 23.2). In the solid they are the body's lower skin behind the hinge, 3 cm
deep (ASSUMED: a stiffened panel with its tiles). The skin is the body minus a copy of itself raised 3 cm, so the
flaps are bounded by exactly the body's own surface. Cutting them out leaves a **cove** behind each hinge line:
the recess the flap sits in. The fins are 16 mm thick plates with a wedge leading edge, cut square at the rudder
hinge line. The rudders are wedges (ASSUMED sections; the aerodynamic model has the fins as flat plates).

![The outer mould line as a CAD solid](../docs/wr_cad_oml.png)

*The solid model of the fold-free waverider (27.4) from four sides. From below (top right) the lower surface is a
shallow keel and the three coves are visible, with the 2 cm gaps between neighbouring surfaces. The small orange
triangle near each tip, on the upper surface, is the outboard end of an elevon breaking through the body (27.3).*

**The checks.** The first job of an OML model is to prove it is the same vehicle the simulation flies
(`python3 lv/wr_cad.py` prints this):

| | Aerodynamic mesh | CAD solid | Difference |
|---|---|---|---|
| Length | 2.850 m | 2.850 m | 0 |
| Span | 0.998 m | 0.998 m | 0 |
| Depth at x = 0.30 / 0.85 / 1.45 / 2.10 m | 5.07 / 14.86 / 25.79 / 37.77 cm | 5.08 / 14.86 / 25.80 / 37.77 cm | ≤ 0.04 % |
| Base depth on the centreline | 51.66 cm | 51.62 cm | −0.07 % |
| Wetted area (base excluded) | 3.727 m² | 3.727 m² | 0.01 % |
| Volume centroid x | 2.091 m | 2.091 m | −0.01 % |
| Volume | 0.2942 m³ | 0.2945 m³ | +0.1 % |

Everything agrees to a fraction of a millimetre, and the volume to 0.1 %. It did not the first time. The first solid
was built on the step-18 shape that chapters 22 to 26 flew: its dimensions agreed just as well, but its volume came
out 3.7 % below the aerodynamic module's, and the search for the reason found the next section's problems.

### 27.3 What the first solid model found

Three things the simulation could not see. The first two were found on the step-18 shape and led to the redesign of
27.4; the third is still there.

**1. The volume was counted 4 % high.** Chapter 22 computed the volume from the panel mesh with the divergence
theorem (V = ⅓ Σ r·n A over the panels). That formula is exact only for a *closed* surface. The step-18 mesh was
not closed: its panel normals did not sum to zero (Σ n A left 0.014 m² along x), and its "volume" changed with the
origin it was computed about, from 0.354 to 0.341 m³. A third, independent calculation settled it: integrating the
section areas along the body gave **0.339 m³** for the surfaces as they were, the same as the CAD solid. The cause
was in how the mesh's normals were oriented: triangle by triangle, on the sign of their vertical component, which
flipped the steep panels near the tips the wrong way. Each surface is now oriented as a whole, and the mesh closes.
Two things had used the 0.354: the transonic wave drag (23.3), which goes as the volume squared (about 8 % high, a
conservative error), and the packaging, with 15 litres less room than counted.

**2. The surface folded near the tips.**

![The fold near the tips](../docs/wr_cad_fold.png)

*The step-18 shape. (a) The leading edge seen from the design cone's axis: its angle from the vertical rises to 38.0°
at 0.35 m from the centreline, then turns back to 35.0° at the tip. (b) Sections near the right tip at three
stations: inboard, the lower surface (dashed) is below the upper one (solid), as it must be. Near the edge it rises
above it (red). The dotted line is the trimmed solid. (c) The fold along the body: it starts 1.5 m from the nose and
grows to a strip 3.7 cm wide at the base, where the lower surface is up to about 7 cm above the upper.*

In a cone-derived waverider, each lower-surface streamline stays in its own **meridional plane**, the plane through
the cone's axis and its starting point on the leading edge (conical flow has no swirl). Seen from the axis, the
streamline keeps the angle of its leading-edge point and moves outward as it goes aft. For the lower surface to stay
under the upper one, that angle must **increase** all the way to the tip. Panel (a) shows that the step-18 shape's
did not: it peaked at 38° and came back to 35°. Streamlines leaving the leading edge around the peak ran outboard of
the tip's leading edge and came out *above* the upper surface. The panel mesh simply overlapped itself there. A
solid cannot, so the first CAD model trimmed it: the lower surface kept at least 5 mm below the upper one, tapering to
zero at the edge (`trim_fold`, still in `lv/wr_cad.py` as a check).

What it meant for the flight model: the aerodynamic tables included pressures on panels that cannot exist. At the
design point (Mach 14, α 0°) they carried 3.8 % of the planform and of the lift. Along the entry, computed with the
same panel method as the tables:

| Flight condition | Fold's share of lift | Fold's pitching moment about the CG | Extra flap to trim it out |
|---|---|---|---|
| Mach 20, α 26° | 1.9 % | −0.0038 | 2.0° |
| Mach 10, α 20° | 1.7 % | −0.0027 | 1.7° |
| Mach 5, α 12° | 1.5 % | −0.0016 | 1.2° |

The lift error was well inside the campaign's ±10 % normal-force cases (26.8). The pitching moment was not small:
the fold panels sat aft (their centroid 2.34 m from the nose, against the CG's 1.65 m), so they pushed the nose
down by up to **twice the ±0.002 pitching-moment dispersion** the entry campaign flew. A trim bias of about 2° of
flap, not a control problem, but the kind of error the model uncertainty must cover.

**3. The elevons reach into a body too thin for them.** The elevons run out to 0.43 m from the centreline (23.2).
Near the tips the body is thinner than the 3 cm flap: at the hinge line (x = 2.63 m) it is 2.0 cm thick at 0.43 m,
and thinner than 3 cm from 0.420 m outward. That is why each elevon breaks through the upper surface in the pictures,
on the step-18 shape and on the fold-free one alike. A hinge, its fitting and an actuator need depth, so the
mechanisms step (27.12, step 4) will have to pull the elevon's outer end inboard, or taper the flap. Either way that changes
the elevon's area and moment arm, so it changes Lδa and Nδa, the two derivatives chapter 26 was built around (26.5).

### 27.4 The redesign: a waverider without the fold

**The rule.** For the power-law leading edge of 22.3, the meridional angle increases all the way to the tip only if
the centre depth satisfies hc ≥ (1 − 1/n)·cos φ<sub>tip</sub> (hc as a fraction of the shock radius, n the curve's
exponent, φ<sub>tip</sub> the tip's angle). The step-18 shape (n = 2.5, φ<sub>tip</sub> 35°) would have needed
hc ≥ 0.49; it had 0.30. So did every shape of the step-18 refinement, which looked only at n = 2.5 to 5 with
hc ≤ 0.3: the search could not have found a buildable shape there. The shape generator (`lv/waverider.py`) now reports
for every shape whether its angle turns back, and the search records it.

**The price is volume.** The search was run again with the check and the closed mesh: the 704 shapes of the
original grid and 1,035 new ones aimed at thick, fold-free shapes (centre depths 0.06 to 0.26, exponents 0.8 to 1.4).
The largest fold-free shape that fits the fairing holds **0.293 m³**, 15 % less than the HL-20's 0.343. The step-18
shape had reached its volume only by folding. The new shape is that largest one: design Mach 18, 12° shock,
φ<sub>tip</sub> 40°, hc 0.22, n = 1.4. Chapter 22's requirement, "hold the HL-20's volume", cannot be met by a
fold-free shape of this family in this fairing, so it is relaxed: the 210 kg mass budget has to fit in 0.29 m³,
which step 2 will check.

![The step-18 shape and the fold-free one](../docs/wr_cad_redesign.png)

*(a) The base seen from behind: the step-18 lower surface (dashed orange) curls up past the upper one near the tips;
the fold-free one stays below everywhere. (b) The leading edge's meridional angle: the new one rises to the tip.
(c) The centreline profile: the new body is slightly deeper. (d) The planform: the new body is more slender.*

| | Step 18 | Fold-free (step 23) |
|---|---|---|
| Length, span | 2.82 m, 0.98 m | 2.85 m, 1.00 m |
| Planform, base depth | 1.82 m², 0.49 m | 1.62 m², 0.52 m |
| Volume (closed mesh) | 0.339 m³ (0.354 as counted then) | 0.294 m³ |
| Best L/D of the bare shape, Mach 15, 50 km, 40 mm edges | 2.87 | 3.17 |
| Neutral point, subsonic / hypersonic | 52–53 % / 60 % of the length | 59–60 % / 63 % |
| Chosen CG | 58.5 % | 61.5 % |
| Nose ballast, payload | 4.4 kg, 25.7 kg at 1.45 m | none, 30.1 kg at 1.77 m |
| Inertias Ixx, Iyy, Izz, Ixz | 7.8, 90.8, 93.9, −9.3 kg m² | 6.9, 81.0, 83.2, −8.5 kg m² |
| Subsonic pitch stiffness, α 8° (Cmα per degree) | +0.0019 (unstable) | +0.0008 (unstable) |
| Pitch divergence at 110 m/s, 3 km (time to double) | 0.15 s | 0.24 s |
| Hypersonic trim, Mach 10–25, α 25° (elevons, body flap −15°) | −10.5 to −11.1° | −9.7 to −10.5° |
| Cnβ,dyn, Mach 15, α 25° (per degree) | +0.0093 | +0.0067 |
| LCDP, Mach 15, α 25° | −0.0030 | −0.0015 |
| Sea-level glide, best L/D | 3.82 at 80 m/s | 3.93 at 90 m/s |

**The CG, chosen again.** The new body's neutral points are further aft. With the CG left at 58.5 %, the vehicle would be stable subsonically, but at entry angle of attack so nose-heavy
that the elevons could not trim it inside their ±30° (the vehicle report shows it). Chapter 23's criterion was kept
(23.4): elevons near −10° at Mach 12–25 and α 25° with the body flap at −15°, leaving room for control both ways. That
puts the CG at 61.5 %, again 1.5 % of the length ahead of the hypersonic neutral point. The mass budget then wants
**negative** nose ballast (−10.6 kg): the items alone sit too far forward. So the ballast goes, the payload moves aft
to 1.77 m where it balances, and the propellant tanks move to the new CG so the CG still does not move as they empty.

**What it means for control.** The plant the flight software meets changes in three ways:

- **Subsonic pitch is less unstable**: static margin about −2.5 % (was about −6 %), the divergence doubling in
  0.24 s instead of 0.15 s at 110 m/s. Chapter 24's partial dynamic inversion cancels whatever its onboard model says,
  and the onboard tables are generated from the vehicle model, so the law carries over unchanged.
- **The adverse yaw of the ailerons is halved** at entry (LCDP −0.0015 against −0.0030). Chapter 26's problem is
  still there, smaller.
- **Directional stability is lower** at entry (Cnβ,dyn +0.0067 against +0.0093) but still clearly positive.

**How it sits in the fairing.** The length was not chosen; it came out of the fit. The search (step 18) grows each
candidate shape until it touches the fairing's usable volume, with the vehicle nose-up on the launcher's axis and its
base on the payload adapter at station 3.10 m. The fairing is 1.2 m in diameter with a 1.5 m elliptical nose; 7 cm of
wall and acoustic blankets leave a usable radius of 0.53 m.

![The waverider in the fairing](../docs/wr_cad_fairing.png)

*The fold-free waverider in the fairing (`lv/wr_cad.py`, from the solid). (a) The vehicle inside the fairing's outer
surface. (b) The vehicle's largest radius at each station against the usable radius: the shape touches it at two
places, the nose (6 mm) and the body's tips at the base (4 mm). The fins have 76 mm and do not need to fold. (c) The
view along the axis.*

Two things set the size, and they pull against each other:

- **The nose.** The cross-section is centred on the launcher's axis, so the nose, at the top of the flat upper
  surface, sits 0.26 m off the axis. That puts it where the fairing's nose is still narrow: a longer vehicle pushes
  the nose forward into a thinner part of the ogive.
- **The base.** The tips of the base, 1.0 m apart, reach almost the full usable radius. A wider shape would not fit
  however short it was.

Both margins are millimetres, as the search intended. A real design would keep more, for the vehicle's motion on
its separation springs and in the launch vibration, for the fairing's own deflection, and for manufacturing
tolerances. It would also make the fit against a dynamic envelope rather than the static one. Each 10 mm of margin
costs about 2 % of the length, which is about 6 % of the volume.

**Re-flying chapters 22 to 26.** Everything downstream regenerates from the vehicle model.

- **Landing (24).** It flies unchanged: touchdown 432 m past the threshold at 1.37 m/s, stop at 1005 m. The campaign
  repeats its pattern: 18 of 20 cases land, and the same two slow-actuator cases (30°/s and 20°/s) depart, as the
  linear analysis predicts.
- **TAEM (25).** One retune. The "pitching moment −0.005" case departed in pitch at Mach 2.5. The floor on the
  elevon power that the pitch gains are scheduled with (25.2) went from 0.15 to 0.20 rad/s² per degree, which trades
  a little bandwidth (crossover 11.9 instead of 15.1 rad/s at Mach 2.5, phase margin 57°) for actuator rate. Every
  case then lands except "30 km too far, MEP disabled", which is meant to fail. "30 km too far" reaches the hand-over
  250 m low and lands hard (5.1 m/s): the new vehicle's energy reach ends near 30 km.
- **Entry (26).** It flies unretuned from orbit to a stop on the runway: 11,914 km from the entry interface, peak
  nose heating 155 W/cm², peak load 1.79 g, seven bank reversals, the TAEM interface 3.6 km long, touchdown 433 m
  past the threshold at 1.37 m/s. All 20 cases of the campaign land.
- **The chapter 22 comparison and the chapters' own numbers** are still to be updated.

### 27.5 Opening the model in FreeCAD

`cad/waverider_oml.step` holds six solids: `body` (with the fixed fins), `bf`, `elr`, `ell`, `rur` and `rul`,
coloured as in the pictures. Units are millimetres, in launchsim's structural frame: x aft from the nose, y right,
z up (z = 0 is the design cone's axis, above the vehicle). To look at it on another machine, pull the repository
there and open the file in FreeCAD (File → Open). Things worth doing with it:

- **Part → Cross-sections** along x shows the stations' shape, including the thin tips near the base.
- **Measure** the depth at the avionics bay (x = 850 mm: 148.6 mm) or the elevon's outer end.
- Hide `body` to see the flaps as the slabs of lower skin they are.

### 27.6 Step 2: what goes inside

Step 1 gave the outside. Step 2 asks whether the equipment in the mass budget (23.4) actually fits inside. It does
this in two parts: first the **inner mould line** (IML), then the **arrangement** of the units inside it. Step 2 is still
in progress. What follows is the first look, and it already changes the vehicle.

**The inner mould line.** The skin and the thermal protection are taken out of the solid, station by station: each
section's upper and lower curves move inward by their own thickness. The thicknesses below are ASSUMED; step 3 sizes them on the entry's heat:

| Where | Thermal protection | Skin and frames | Total |
|---|---|---|---|
| Lower surface | 40 mm tiles | 12 mm | 52 mm |
| Upper surface | 20 mm blankets | 12 mm | 32 mm |
| Base | | 30 mm bulkhead | 30 mm |

What is left is a solid of **0.166 m³, 56 % of the outside** (`lv/wr_layout.py`, valid OpenCASCADE solid). The
inside does not start until **x = 0.49 m**. Ahead of that point the two skins meet.

![The inner mould line inside the outer](../docs/wr_layout_iml.png)

*The inner mould line (orange) inside the outer (grey lines). The inside is a thin wedge at the front and a deep
triangle at the back. From behind (bottom right) the cross-section is close to a triangle with its point up: the
roof is the flat upper surface and the floor is the compression surface.*

**Where the volume is.** The pictures say it, but the numbers say it more sharply. Of 167 litres:

| Band (x from the nose) | 0.40–1.00 m | 1.00–1.50 m | 1.50–2.00 m | 2.00–2.50 m | 2.50–2.82 m |
|---|---|---|---|---|---|
| Volume inside | 2 l | 14 l | 33 l | 60 l | 57 l |
| Of which at least 16 cm deep | 0 l | 1 l | 21 l | 50 l | 52 l |

Seventy percent of the inside lies aft of x = 2.0 m, which is aft of the CG at 1.75 m. The centroid of the volume is
at **x = 2.20 m**. Counting only the volume deep enough for a tank or a wheel (12 cm or more), it is at 2.30 m. At the
avionics bay of the mass budget (x = 0.85 m) the inside is a lens 6.4 cm deep and 20 cm wide.

![Cross-sections and the depth map](../docs/wr_layout_sections.png)

*Top: cross-sections at five stations, the outer mould line in grey and the inner in orange. Bottom: the depth of
the inside seen from above, the volume of each band, and the outlines of the units of layout 1 (red: does not fit).
The dashed line is the CG.*

**Layout 1: the units where the budget put them.** The mass budget (23.4) gave every item a position, chosen to
balance the vehicle at 61.5 % with no ballast. Turned into boxes, cylinders and spheres of plausible size, **not one
of them fits**:

| Unit (ASSUMED size) | Budget position | Result |
|---|---|---|
| Flight computers, IMU, radio (10 kg) | x 0.85 m | No inside at all at the flight computers' front end; the IMU sticks out 43 mm |
| Battery, 11 kg Li-ion (30 × 20 × 8 cm) | x 1.05 m | Sticks out 37 mm |
| Bipropellant tanks (2 × Ø 18 cm × 65 cm) | x 1.75 m, side by side | Stick out 45 mm through the roof |
| Payload (40 × 25 × 15 cm) | x 1.77 m | Sticks out 24 mm |
| Nose gear, leg about 0.55 m | x 0.85 m | Nowhere to stow it: the body is 6 cm deep there |
| Main gear, wheels at y = ±0.30 m | x 2.10 m | Outside the inside: at y = 0.30 m the body is 1.4 cm deep |

![Layout 1](../docs/wr_layout_first.png)

*Layout 1, every unit where the mass budget put it. All of them are red. The main gear legs (outboard boxes) are
below the body: at their span station there is no depth left.*

The tank sizes come from the propellant. The orbital engine is the kick stage's 150 N engine at Isp 320 s. As a
bipropellant at mixture ratio 1.65, the 28.5 kg is 10.8 kg of MMH and 17.7 kg of NTO, which is 12.3 litres of each.
With 10 % ullage that makes two tanks of about 13.5 litres. The jets' 4 kg of hydrazine needs 4.6 litres.

**What this does to the CG.** The deep volume is aft, so the equipment will end up aft. 118 kg of the vehicle's
210 kg is equipment inside the IML (gear, actuators, avionics, power, propulsion, propellant, payload). The rest is
structure and thermal protection, whose position the shape fixes. If the equipment's centroid moves aft from 1.75 m,
the CG follows it:

| Equipment centroid | CG | Tungsten in the nose (x 0.40 m) to bring the CG back to 61.5 % |
|---|---|---|
| 1.75 m (the budget) | 61.9 % | 2 kg |
| 1.85 m | 63.9 % | 11 kg |
| 1.95 m | 65.8 % | 20 kg |
| 2.05 m | 67.8 % | 28 kg |

The CG cannot simply move aft. At 61.5 % the vehicle is already slightly unstable in pitch below Mach 1, where the
neutral point is at 59–60 % (27.4). Every percent further aft makes it more unstable and shortens the time to double,
and the pitch loops of chapters 24 and 25 have to make that up with bandwidth. The CG was also chosen to trim the
elevons near −10° at entry (27.4), and it is only 1.5 % of the length ahead of the hypersonic neutral point. So the
bill for the aft volume is paid in ballast, dead mass that comes out of the payload. A packed layout is likely to put the equipment between 1.95 and 2.05 m, which would make it **20–28 kg
of tungsten, most of the 30 kg payload**. This is a common result for vehicles shaped for hypersonic flight: their
depth, and so their volume, is at the back, while stability wants the mass forward.

**The landing gear is the hardest part.** The gear came from the landing chapter (24): wheels at x 2.10 m and
y ±0.30 m, the nose wheel at x 0.85 m, legs long enough to clear the base at 14.7° of pitch. A body that is 6 cm deep
cannot hold a 0.55 m leg. Three findings:

- **The main wheels have to swing out.** Stowed at y = ±0.30 m they are outside the body. The legs can pivot
  inboard, at about y = ±0.19 m where the floor is deep enough, and be canted out about 15° so the wheels still touch
  at ±0.30 m.
- **The nose gear has to move aft.** The first station deep enough to stow a 15 cm wheel is about x = 1.45 m. There
  the leg folds back along the centreline floor, into the same space the propellant tank wants. The first attempt at
  arranging the units around wheeled gear fails for exactly this reason: no tank arrangement
  tried (side by side, in tandem, or one common-bulkhead tank) fits between the nose-gear well, the main-gear wells
  and the engine.
- **The gear is already too narrow.** For tipping over sideways in a turn on the ground, the angle between the
  vertical and the line from the CG to the line through the nose and one main wheel should stay below about 63°. The
  current gear gives **68.5°**, because the CG is 0.54 m above the ground and only 0.21 m inside that line. Moving the
  nose wheel to x 1.45 m makes it **77°**, and puts **53 %** of the weight on the nose wheel (28 % now). That gear
  would need a new derotation and rollout law (24).

**Where this leaves the design.** The first look says the vehicle as specified does not close. Its equipment list,
its gear and its CG cannot all be had in this shape. The ways out are architectural, and each one ripples back into
the earlier chapters:

- **Leave the orbital engine, its tanks and its 28.5 kg of propellant behind**, in a service module jettisoned
  before entry, as the European Space Rider does. This frees about 30 litres in the middle of the aft volume and
  takes about 36 kg off the entry mass. The entry, TAEM and landing (chapters 22–26) would fly a lighter vehicle.
- **A different landing system**: a nose skid instead of a nose wheel (as Dream Chaser has), or skids all round, so
  less depth is needed for stowage.
- **Accept the ballast** and a smaller payload.
- **Scale the vehicle up.** Volume grows with the cube of the length, the planform with the square. The fairing set
  the size (27.4).

### 27.7 The landing gear: skids instead of wheels

**The decision: skids instead of wheels.** The first look left four ways out, all of them architectural. Two more
came up while weighing them. They were compared on three things: what each does to the packaging, to the chain this
sandbox flies (launch, entry, TAEM, autoland), and to the control problem:

| Option | Packaging | The flight chain | Verdict |
|---|---|---|---|
| Service module: the orbital engine, its tanks and 28.5 kg of propellant jettisoned before entry (as Space Rider does) | Frees about 30 l aft, 36 kg off the entry mass | Entry onward flies a lighter vehicle; the gear problem stays | Solves the tank, not the gear |
| A nose skid, wheels kept on the mains | Nose stowage solved | Unchanged | The main wheels still need wells 20 cm deep, which exist only aft of x ≈ 2.5 m, where the actuators are |
| Accept the ballast, smaller payload | Unchanged | Unchanged | Does not make the gear fit |
| Scale the vehicle up | Volume grows as length cubed | Every chapter | Breaks the fairing fit that set the size (27.4) |
| Slide to a stop on the belly | No gear at all | Rollout changes | No: the belly is the heat shield, and the base hits the ground first |
| Splash down under parachutes (as ESA's IXV did in 2015) | No gear; about 65 m² of canopy, 5–8 kg and 12–15 l packed | Removes TAEM and autoland (chapters 24–25); seawater in the hot structure, avionics and toxic propellant system; a recovery ship | Works, but cuts the end off the chain |
| **Skids at all three points** (as the X-15 had aft) | A skid is a shoe on a strut: it stows in a slot about 5 cm deep | Approach, flare and TAEM unchanged; the rollout changes | **Chosen** |

The first idea was a nose skid with wheeled mains. Laying out the main wheels showed the wells were the real problem,
so the skid went to all three points. The reasons:

- **Stowage depth, the root of the problem.** A wheel needs a well as deep as its diameter, about 20 cm for this
  vehicle. The depth table above says that much depth exists at the gear's span station only near the base. A skid
  folds flat: the nose skid's bay is 5 cm deep and each main skid's slot is 6 cm. Those fit in the shallow volume no
  other unit can use.
- **Stopping distance is not a problem.** The vehicle touches down at about 55 m/s. With pure sliding friction it
  stops in v²/2μg:

  | Friction coefficient μ | Stopping distance | Deceleration |
  |---|---|---|
  | 0.25 | 620 m | 0.25 g |
  | 0.35 | 440 m | 0.35 g |
  | 0.50 | 310 m | 0.5 g |

  The wheeled rollout of chapter 24 takes about 570 m, so a steel or composite shoe on a dry lakebed or a graded
  strip (μ around 0.3) does as well with no brakes. No special surface is needed. The 320 kJ of kinetic energy
  goes into the shoes as heat and wear; they are replaceable parts, as the X-15's were.
- **It keeps the whole chain.** Everything down to touchdown flies as before. Only the ground run is new.

**What skids do to the geometry.** The main skids move aft, from x 2.10 to 2.40 m. For the same 14.7° tail clearance
at touchdown the struts shrink from 0.37 to 0.23 m. They pivot inboard (|y| = 0.19 m, where the floor is deep
enough), are canted out so the shoes touch at |y| = 0.30 m, and fold forward into their slots, so air load and gravity
help them down. The nose skid sits at x = 1.00 m on a 0.34 m strut that folds aft. On the ground the vehicle rests
5° nose-down, so after main touchdown at about 11° of pitch it derotates through about 16°. (The first landings
showed that this rotation is what hurts: the nose skid moved to x = 1.30 m and 4° nose-up, see 27.10.)

**What skids do to the control problem.** A tyre grips sideways, but a sliding shoe does not: its friction simply
opposes the velocity of the contact point. That makes the ground run a different plant:

- Friction behind the CG acts like the feathers of a dart and pulls the vehicle straight. It is stabilising.
- Friction at the nose skid, ahead of the CG, tries to swing the vehicle round. It is destabilising.
- So the weight should ride mostly on the main skids. With the mains at x 2.40 m the nose skid carries about
  45 % of the weight, which is on the high side.
- There is no nose-wheel steering and no differential braking. The rudders steer while the air is fast enough; below
  about 30 m/s heading is set only by the skids' geometry. Chapter 24's rollout law is replaced by a new question:
  is the sliding vehicle directionally stable, and how far off the centreline does it stop? That is for step 5, when
  the skids go into the JSBSim model.

### 27.8 Closing the layout: the CG, the propulsion and the payload

**Layout 2: packing around the skids.** With wheels out of the way, the units were placed again. Fixed first:

- the gear slots;
- the actuators under the hinge lines and the fins;
- the engine at the base;
- the propellant.

The propellant needs the deepest volume there is. A search over tank diameters at a constant 31 litres found only one
shape that fits: **one common-bulkhead tank of Ø 0.22 × 0.89 m** (MMH ahead of the bulkhead, NTO behind it), riding
against the roof on the centreline from x 1.77 to 2.65 m, over the engine. Thicker tanks (0.24 m and up) stick out of
the inside anywhere they are put. Then a placement search (`place_one()` in `lv/wr_layout.py`) put each remaining
unit at the free position nearest to where it wants to be: against the floor or the roof, with 10 mm of clearance
to the inner mould line and 10 mm to its neighbours. The heaviest units were placed first, because they matter most
for the CG.

It does not close. The tank leaves only small pockets:

- 5–6 litres ahead of it;
- about 2 litres on each side;
- a 5–9 cm gap underneath;
- a few corners aft.

The nose-skid bay takes the only space ahead of x = 1.4 m. The payload, the battery and four of the avionics boxes
found no place in any order tried.

![Layout 2](../docs/wr_layout_skids.png)

*Layout 2: skids, and the orbital propulsion on board. The common-bulkhead tank (orange, long) rides over the engine.
The units that found no place are not drawn: the payload, the battery and four avionics boxes.*

**Layout 2b: the propulsion in a service module.** The service module is the option weighed before (it takes the
engine, the tank and the helium away before entry, and the jets keep a small blowdown hydrazine supply). Without
them, **everything fits**: the payload goes on the centreline at x ≈ 1.8–2.2 m, the battery aft at 2.37 m, and the
avionics behind the skid bay.

![Layout 2b](../docs/wr_layout_module.png)

*Layout 2b: skids, the orbital propulsion left behind in a service module. Every unit fits.*

![Layout 2b in sections](../docs/wr_layout_module_sections.png)

*Layout 2b in cross-sections and from above; all outlines are blue (fit).*

**But the CG is worse.** Layout 2b's CG is at **68.6 %** of the length. Getting back to 61.5 % would take 36 kg of
tungsten, more than the whole payload. Even with the propulsion on board (layout 2, with the units that did fit) the
CG was already at 65–67 %. The reason is not in the packing; it is in the shape:

- **The mass the shape fixes is already aft.** Structure, thermal protection and margin are 92 kg, 44 % of the
  vehicle, and their centroid is at **62.5 %**. That is behind the 61.5 % target before any equipment is installed.
- **To balance them, the 118 kg of equipment would need its centroid at x = 1.73 m.** Nothing fits ahead of
  x ≈ 1.4 m, and the deep volume is aft of 2.0 m. The layouts put the equipment centroid near 1.95–2.1 m.
- **Ballast is no cheap fix.** The inside starts at x = 0.49 m and the first 40 cm of it hold about 2 litres. Twenty
  kilograms of tungsten (1 litre) fill the nose to x ≈ 0.86 m with their centroid at 0.77 m, not at the 0.40 m the
  budget assumed. The lever arm to the CG shrinks from 1.35 to 0.98 m, so about 40 % more ballast is needed.

The mass budget of 23.4 balanced the vehicle by putting the avionics and the battery at x 0.85–1.05 m. The solid
model says there is no room for them there. That is the mass budget's central assumption failing, which is exactly
what this step is for.

**What a CG further aft means for control.** The 61.5 % target is not arbitrary (27.4). It trims the elevons near
−10° at entry, and it keeps the vehicle statically stable hypersonically (the neutral point is at 63 %). What happens
if the CG goes where the equipment puts it (`trim_elevon` and `static_derivs` in `lv/wr_vehicle.py`):

| CG | Entry trim (Mach 15, α 25°) | Cmα at Mach 15, per degree | Cmα at Mach 0.3, α 8°, per degree |
|---|---|---|---|
| 61.5 % (the target) | elevons −9.8°, body flap −15° | −0.0003 (stable) | +0.0008 (unstable) |
| 63 % | elevons +0.9°, body flap −15° | 0.0000 (neutral) | +0.0013 |
| 65 % | elevons +13.3°, body flap −15° | +0.0013 (unstable) | +0.0020 |
| 67 % | elevons +14.6°, body flap +15° | +0.0023 (unstable) | +0.0027 |
| 68.5 % (layout 2b) | no trim within the surfaces' travel | | |

Aft of 63 % the vehicle is **statically unstable in pitch at every speed**, hypersonic included. Up to about 67 % it
can still be trimmed, using the body flap, but the elevons sit at +13 to +15° and leave less travel for control in
the nose-down direction. Subsonically the instability roughly triples between 61.5 % and 67 %. The divergence time
shrinks as the square root of that, back to the 0.13–0.15 s of chapter 24's first airframe. The flight software would
have to stabilise pitch during the entry as well, where today it only shapes the response of a stable airframe.

**The decision: a CG further aft, stabilised actively.** Of the three ways out, ballast would have spent the
payload on tungsten, and a new shape search would have reopened chapters 22 to 27. The choice was to let the CG go
where the equipment puts it and let the flight software stabilise pitch through the whole flight. For this sandbox
that is also the most instructive: an airframe unstable at every speed, the flight-control problem the 61.5 % CG was
chosen to avoid. It set a target band of **64–66 %**, where the surfaces still trim the vehicle with travel to spare (66 %: body
flap at 0°).

**Layout 3: the propulsion on board, the units reshaped.** The first try kept everything on board and reshaped
what did not fit:

- the battery as two half-packs;
- the jets' hydrazine as two spheres;
- the payload as the largest canister that still fitted, placed last;
- the placer now allowed to turn each box into any of its orientations.

It still did not close. Not even a 2-litre canister found a place, and neither did the hydrazine, the radio or the
helium bottle. The units that did fit put the CG at **69.4 %**, aft of where the surfaces can trim the vehicle at
all. The 31-litre propellant tank was taking the whole deep centreline.

**What is the payload for, anyway?** The question led back to the start. The payload was never a designed item. In
chapter 13 it was "what is left: a small experiment or a returned sample", 32 kg out of the 210 kg the launcher
lifts. In chapter 23 `mass_budget()` solved for it: whatever mass made the total 210 kg, wherever it balanced the CG.
The 40 × 20 × 15 cm box of layout 1 was an assumption of this step. For a civil product-return mission (material
made in microgravity, biological samples) the payload is a thermally controlled canister of a few litres. So it is a
free parameter, and it can be small. But shrinking it did not rescue layout 3: the propellant was the problem.

**Is the propellant load right?** The 28.5 kg of MMH/NTO came from the kick stage the spaceplane replaced, not from a
requirement. It gives 458 m/s at Isp 320 s. The mission needs about 170 m/s: 57 m/s to circularise after separation
and about 110 m/s for the deorbit burn (chapter 13's budget). More than half the tank was reserve without a defined
use. Three questions narrowed it down:

- **Can drag replace the deorbit burn?** Physically yes, and attitude gives a real lever: flat-on, the vehicle has
  about six times the drag it has edge-on. But decay from 400 km takes months or more. The final revolutions depend
  on an atmospheric density uncertain by tens of percent, so the entry cannot be aimed at one runway pass days
  ahead. And an untimed entry of an intact vehicle with toxic propellant on board is not acceptable. The burn stays.
  Drag modulation is kept in mind as a backup, if the engine fails, and as a later study.
- **Can the jets do the burns instead of the engine?** They could, with aft-facing thrusters added, but hydrazine's
  lower Isp (220 s against 320 s) makes the propellant bigger, not smaller. It would take about 22 kg in about
  27 litres, against about 12 kg in about 12 litres with the engine. The engine stays.
- **A suborbital launch** would remove the orbital propulsion altogether. It was set aside because the mission
  returns products made in orbit, which needs days to weeks there.

**Direct insertion by the launcher.** Since the launcher is part of the sandbox, it can place the vehicle in its
final orbit, as a second stage does without a kick stage. Then the vehicle needs only its deorbit burn. Flown with
`lv/fly.py --peri 0 --incl 45 --payload 200`:

| Target orbit (45°) | Result | Stage-2 propellant left (10 kg is its reserve) |
|---|---|---|
| 400 km | Out of reach: stage 2 runs dry on a suborbital arc | — |
| 300 km | 299.6 × 302.6 km | 16.9 kg |
| 250 km | 249.3 × 250.8 km | 55.6 kg |

The flights are conservative: the model still carries the old kick stage's mass, which the spaceplane replaces. The
vehicle's orbit moves from 400 to **300 km**. That also shortens its natural decay, a safety gain if it fails in orbit.

**Sizing the deorbit propellant.** The burn chapter 26 flew was 115 m/s; with 20 % reserve, 138 m/s. At Isp 320 s
and mixture ratio 1.65, for the final entry mass of 184 kg that is **8.3 kg of MMH/NTO, 7.1 litres**. It goes in one
common-bulkhead tank of Ø 0.17 × 0.42 m (8.3 litres, with 10 % ullage), against 31 litres before. The pressurant
bottle shrinks to Ø 0.12 m, and the tanks' dry mass to an ASSUMED 2.5 kg.

**Layout 4: it closes.** With the small tank placed first and the payload canister next, the placer found room for
every unit. The payload took the largest canister that left room for the rest. Bigger ones (13.6, 11.2, 9.2 l) each
pushed out the power distribution unit or the air-data electronics. The result is a **7.4 l canister**
(Ø 0.16 × 0.42 m) on the centreline at x = 2.16 m. At an ASSUMED 2 kg per litre of packed product and container,
that is about 15 kg.

**The ballast.** Without ballast, layout 4's CG at entry is at **70.2 %**. The vehicle is lighter, and the heavy
propellant that sat near the middle is gone, so the aft equipment and the fixed structure weigh more in the
balance. The layout search estimated **17.6 kg of tungsten** to bring it to 66 %; the vehicle model built from the
layout needs **20.1 kg** (27.9 explains why). No box fits ahead of x = 1.0 m, where the inside
is a lens 2 to 9 cm deep, so the ballast is a casting machined to the inner mould line, filling the nose from its
start at 0.49 m to about 0.86 m (1.04 litres, centroid at x ≈ 0.765 m). Tungsten alloy is the usual choice for a trim mass
where space is short, because it is more than twice as dense as steel.

![Layout 4](../docs/wr_layout_final.png)

*Layout 4: skids; the deorbit propellant tank (orange, long, at the front of the stack); the payload canister
(purple); battery half-packs (yellow); the jets' hydrazine spheres and the helium bottle (orange); avionics (blue);
the gear slots and actuators (dark and grey); and the tungsten casting in the nose (dark, far left).*

![Layout 4 in sections](../docs/wr_layout_final_sections.png)

*Layout 4 in cross-sections and from above.*

**The design that goes forward:**

| | Step 18 vehicle (mass budget, 23.4) | Layout 4 |
|---|---|---|
| Orbit | 400 km, the spaceplane circularises itself | 300 km, inserted directly by the launcher |
| Orbital propellant | 28.5 kg MMH/NTO (458 m/s) | 8.3 kg (138 m/s: the deorbit burn + 20 %) |
| Landing gear | wheels (nose x 0.85 m, mains x 2.10 m) | skids (nose x 1.30 m, 4° nose-up on the ground; mains x 2.40 m) |
| Payload | 30.1 kg, no defined volume | 7.4 l canister, about 15 kg |
| Nose ballast | none | 20.1 kg of tungsten |
| Mass at launch / at entry | 210 / 183.5 kg | 191.7 / 183.5 kg |
| CG at entry | 61.5 % | 66 % |
| Pitch, about the CG | stable hypersonically, slightly unstable subsonically | unstable at every speed: Cmα +0.0015/deg at Mach 15, +0.0023/deg at Mach 0.3 |
| Entry trim (Mach 15, α 25°) | elevons −9.8°, body flap −15° | elevons +14.1°, body flap 0° |

The vehicle carries more tungsten than payload. That is the honest price of this shape: a waverider sized for L/D
inside a fairing has its volume at the back, where a cargo carrier cannot use it. The sandbox keeps the result
because the control problem it creates is the interesting one.

```
python3 lv/wr_layout.py                                       # the IML, layout 1, the checks and the first figures of 27.6 (layouts 2-4 of 27.8: layout_2(), layout_2b(), layout_3(), layout_4(payload_first=True))
```

### 27.9 The vehicle rebuilt from the layout

`lv/wr_vehicle.py` now builds the layout-4 vehicle by default (`DESIGN = "layout4"`; the
step 18–26 vehicle is still there as `"budget"`). Every inside item sits where layout 4 put it, each group's mass
shared among its units by volume. The structure, the heat shield and the leading edges keep their distributions over
the surface. Then:

- **The margin follows the units.** The 10 % mass margin sits at the CG of the items it covers. The layout search
  had left it where the old mass budget put it, about 0.2 m further forward. Moving 13 kg aft by 0.2 m is what
  raises the tungsten from 17.6 to **20.1 kg** (the longer casting's centroid, x 0.766 m, and the nose skid bay of the derotation fix, 27.10, included). The model's figure is the consistent one: a margin is growth of the
  items, so it grows where they are.
- **The payload** is the 7.4 l canister at 14.7 kg (ASSUMED 2 kg/l).
- **The tungsten** is solved for a CG at 66 % at entry, at the casting's centroid (x 0.766, z −0.232 m).
- **The deorbit propellant** follows from the entry mass with the rocket equation: 8.25 kg. In the JSBSim model it is
  two tanks either side of the common bulkhead at x 1.65 and 1.85 m. The entry starts with the 2 kg the 105 m/s burn
  leaves.

| | Step 18–26 vehicle | Layout-4 vehicle |
|---|---|---|
| Mass at entry | 181.5 kg (+2 kg propellant) | 183.5 kg (+2 kg propellant) |
| CG at entry | x 1.753 m (61.5 %) | x 1.881 m (66.0 %), z −0.375 m |
| Inertia about the CG, Ixx / Iyy / Izz / Ixz | 6.9 / 81.0 / 83.2 / −8.5 kg m² | 7.4 / 97.0 / 100.0 / −10.8 kg m² |
| Subsonic pitch (about the CG, 70 m/s, sea level) | slightly unstable | divergent, doubling in 0.20 s (0.13 s at 160 m/s, 8 km) |

The pitch inertia grows by 20 %: mass moves to both ends, the tungsten to the nose and the equipment to the back.
The doubling time is the control number. An airframe that doubles its pitch error in 0.13–0.20 s needs a pitch loop
several times faster than that divergence, and actuators faster still. The X-29, the classic unstable demonstrator,
doubled in about 0.12 s.

**The orbit.** The entry (`lv/wr_ent.py`) now starts from 300 km. To keep the same entry flight-path angle (−1.55° at
120 km), the deorbit burn drops from 115 to **105 m/s**. The entry speed is 47 m/s lower (7839 against 7886 m/s
inertial). The burn is within the 138 m/s the propellant was sized for.

**The skids in JSBSim.** Each skid is a JSBSim gear contact with no brake and no steering. Along its axis the
friction coefficient is μ = 0.30 (ASSUMED: a steel or composite shoe on a dry lakebed or graded strip). Across it, a
cornering table μ·sin(slip) makes the friction a single force against the contact point's velocity, as a sliding
shoe's is. The gear-down drag halves to ΔCD 0.010 (ASSUMED). A ground test, releasing the vehicle onto the runway
with the gear down:

| Start | Result |
|---|---|
| 10 m/s, aligned | 0.30 g deceleration (μ exactly); stops in 17 m |
| 10 m/s, body yawed 10° off its velocity | 0.30 g; the heading turns back toward the velocity, 10° → 8.6°: the main skids' friction aft of the CG wins over the nose skid's |
| 50 m/s, aligned | stops in 380 m (pure friction would take 425 m; the 5° nose-down attitude adds negative lift, so more normal force, plus drag) |

While sliding, the nose skid (at x 1.00 m in this first design) carries 47 % of the weight, against 37 % at rest. The friction acts 0.39 m below the
CG and pitches the vehicle nose-down, the load transfer a braking car shows.

### 27.10 Touchdown on skids: the derotation

**The first landing.** The landing flight software of chapter 24 flew the rebuilt vehicle
unchanged, from 3000 m on the outer glideslope. The approach, flare and touchdown were good: 484 m past the
threshold at 0.71 m/s sink, stopped at 978 m. The pitch law inverts the on-board aerodynamic model, which now holds
the unstable airframe, so it needed no retuning in the air. The derotation failed. The instant the main skids
touched, the nose fell. Pitch rate reached −82°/s, the elevons saturated at full nose-up (−30°) within 0.05 s, and
the nose skid hit at 4.9 g about 0.3 s later.

**The derotation: why no control law can hold the nose.** The first guesses were friction and the struts. The experiments ruled both
out:

| Change (first skid design otherwise) | Peak nose-down pitch rate |
|---|---|
| none | −82°/s |
| skid friction 0.02, as a rolling wheel, instead of 0.30 | −71°/s |
| main struts much softer (damping 600 instead of 1800 N s/m, spring 20 instead of 30 kN/m) | −71°/s |
| main skids forward to x 2.10 m, where the wheels were | −67°/s |
| elevons held at their touchdown value instead of driven by the pitch law | −83°/s |
| touchdown sink target 0.2 instead of 0.5 m/s | −81°/s |

An open-loop drop test, logging the gear's and the air's pitching moments separately, showed what happens:

1. **The impulse.** The main skids meet the runway at 0.7 m/s. Their dampers push up with about 3000 N, 0.52 m aft
   of the CG. That is a nose-down moment of about 1700 N m, and in 0.01 s the nose is already pitching down at
   16°/s.
2. **The pivot is unstable.** Once on its main skids, the vehicle rotates about them, not about its CG. About that
   pivot, the weight pitches the nose down (W × 0.52 m) and the lift, acting ahead of it, holds it up. As the nose
   drops, α and lift drop, so the nose drops faster. This is an inverted pendulum with its own spring pointing the
   wrong way: it loses about 90 N m of nose-up moment per degree of nose-down.
3. **The controls act on the pivot line.** About the CG, full up-elevon gives 590 N m nose-up. But an elevon makes
   its moment by changing lift at the trailing edge, and the main skids are almost under the trailing edge too. Up
   elevon removes about half the vehicle's lift, and that weight lands on the main skids and pitches the nose down.
   About the skid contact, full up-elevon nets about **80 N m**, roughly 2 N m per degree against the pivot's
   90 N m per degree. The body flap nets about 27 N m. The reaction jets give 2 N m.

So the derotation is not controllable with this geometry, and the pitch law saturating its elevons makes no
difference. It is a question of gear design, the **nose slap-down** of vehicles that land on aft skids; the X-15
lived with it. One more finding: the step 20–26 vehicle on wheels also slapped its nose down, at −55°/s (the grey
curve below). Chapter 24 reported a good landing, and it was, but the derotation there was never really controlled
either. It only looked gentle because the wheeled vehicle rested nearly level on the ground, so its nose had less far
to fall.

**What can be changed is how far the nose falls.** The nose's speed when it meets the runway grows with the angle
it rotates through, from about 9° at touchdown to the ground attitude. Rotation is the one thing the gear geometry
sets:

| Ground attitude (nose skid strut) | Pitch rate when the nose hits | Nose skid meets the runway at | Peak load factor |
|---|---|---|---|
| 5° nose-down, nose skid x 1.00 m (0.34 m) | −73°/s | ≈ 1.8 m/s | 4.9 g |
| level, nose skid x 1.00 m (0.46 m) | −55°/s | ≈ 1.3 m/s | 3.7 g |
| 2° nose-up, nose skid x 1.00 m (0.51 m) | −42°/s | ≈ 1.0 m/s | 3.3 g |
| 4° nose-up, nose skid x 1.00 m (0.56 m) | −41°/s | ≈ 1.0 m/s | 3.0 g |
| **4° nose-up, nose skid x 1.30 m (0.48 m)** | **−42°/s** | **≈ 0.8 m/s** | **2.3 g** |

The nose skid moves to **x 1.30 m** and holds the vehicle **4° nose-up** on the ground. Moving the skid aft shortens
its strut and its lever from the main skids, so the nose arrives more slowly. The costs:

- **Stowage.** The skid folds forward into a bay from x 0.90 to 1.30 m, between the tungsten casting and the first
  flight computer; the check against the inner mould line leaves 4 mm. The 0.48 m strut must shorten by about 8 cm
  as it folds, with a shrink link of the kind retractable gears use when the well is short (ASSUMED, not designed).
- **More weight on the nose skid.** At rest it now carries 47 %, against 37 %, and its sliding friction, ahead of
  the CG, is the destabilising one. It shows in a crosswind (below).
- **The slide is a little longer.** At 4° nose-up the vehicle keeps some lift while sliding, so the skids press
  less: 1024 m to the stop instead of 978 m.

What the nose skid must absorb is modest: about 0.8 m/s of sink on an effective mass of about 90 kg, some 30 J.
A shock absorber with a few centimetres of stroke handles it. Aircraft gear is designed for 3 m/s.

![Derotation](../docs/wr_derotation.png)

*Pitch attitude and pitch rate after the main gear touches: the first skid design (blue), the step 20–26 vehicle
on wheels (grey) and the final skid design (orange). In all three the nose falls freely within 0.05 s of
touchdown; the ground attitude decides where the fall ends.*

**The flight software.** It needs no change for the derotation: it cannot help, and it does not harm. Its derotation
mode still commands −4°/s and saturates the elevons for the 0.15 s the fall lasts. That is now documented in
`lv/wr_vehicle.py` with the gear. The landing with the final gear, with the approach and the chapter 24 rollout law
unchanged:

| Case | Stop | Largest distance off the centreline |
|---|---|---|
| Calm | 1024 m | 0.29 m |
| 5 m/s crosswind | 1033 m | **8.1 m** |
| 8 m/s crosswind | 1031 m | **14.9 m** |

### 27.11 The crosswind on skids (parked)

A tyre resists sideways motion; a sliding shoe does not. Its friction opposes the contact point's velocity, whatever
its direction, so in a crosswind the vehicle drifts downwind as it slides: about 2 m per m/s of crosswind. An attempt
at a skid rollout law showed why no control law fixes it, and the problem is parked until the design returns to the
ground run.

**First, a model fix.** JSBSim's "rolling" friction of a gear contact is a constant. With the cornering table
μ·sin(slip) that made the skid friction μ along the skid and μ·sin(slip) across it. That is right at small slip, but
at 20° of crab it pushes sideways about 14 N more than a real shoe, as much as the aerodynamic forces in play. The
plant loop (`lv/wr_land.py`, `skid_friction`) now sets the along-skid part to μ·cos(slip) every step, so the friction
is exactly μN against the contact point's velocity at any angle.

**The lateral plant.** Sideways, the sliding vehicle obeys m·v̇y = Y − μN·vy/V. Friction only damps sideways velocity,
with a lag m·V/(μN) of about 17 s at 50 m/s. It gives no force to steer with. The steering force must be aerodynamic.

**The law that was tried.** The skids do not care where the nose points. So instead of holding the heading on the
runway, as a wheel law must, the law commanded the sideslip, and the vehicle crabbed into the wind:

- zero sideslip, plus a correction from the distance and speed off the centreline;
- no decrab before touchdown;
- the speedbrake shut at touchdown. Its drag acts along the air-relative velocity, which a crosswind tilts sideways.

The law did no better than the heading law (10–11 m in 5 m/s). Doubling its gains, or widening its sideslip limit,
changed nothing.

**Why.** A sideways force needs sideslip, and sideslip needs the rudders to hold it against the vehicle's
weathervane stability. The rudders sit on the fins, so their own side force opposes the sideslip's. That leaves
about 28 % of CYβ. Then turning the vehicle to make that force turns its drag too, and resolved along the runway the
two cancel. Computed with the yaw trimmed by the rudders, at 45 m/s in 5 m/s of crosswind:

| Commanded sideslip | −12° | −9° | −6° | −3° | 0° | +3° |
|---|---|---|---|---|---|---|
| Lateral force along the runway (negative: downwind) | −12.4 N | −10.5 N | −9.7 N | −10.0 N | −10.9 N | −12.1 N |

Whatever the sideslip, about 10 N pushes downwind. That is the drag times the crosswind angle, D·wc/V. It is the same
at 25 m/s (about 6 N). Friction settles the drift speed at vy ≈ D·wc/(μN), close to 1 m/s at high speed, and the
drift accumulates over the 18 s slide. **This vehicle has no aerodynamic lateral authority on the ground.** The
rudders can set its heading, but not push it sideways.

**Runner skids do not fix it alone.** A skid with a keel, like a sled runner, grips harder sideways (0.7) than along
(0.3). Tried: 12–16 m of drift in 5 m/s with either law. A runner makes the skids track their own axis, but the
vehicle still has no way to steer that axis against the drift without a steerable contact.

**The ways out, for later:**

- **Operational.** Land into the wind, with a crosswind limit. A lakebed offers any direction and hundreds of metres
  of width, as at Edwards. This is how the X-15 and the early lifting bodies landed.
- **A steerable contact.** A nose wheel, as on the X-15 (skids aft, wheels forward), or a steerable nose runner, gives
  the cornering force aerodynamics cannot. Its well needs depth the nose does not have, which is why the nose skid
  was chosen.
- **The side jets.** The four outboard-firing jets give 10 N sideways, as much as the drag's push at 45 m/s and more
  than it below that. They would cost about 0.1 kg of the 4 kg of hydrazine. But firing hydrazine thrusters on a
  runway is a ground-safety question.

### 27.12 Step 3a: the skid gear as parts

27.7 put three skids on the vehicle and 27.10 moved the nose skid to x 1.30 m, 4° nose-up. Until now those skids
were points with a spring and a damper in the JSBSim model, and boxes in the layout. This step turns them into
parts. `lv/wr_gear.py` builds each leg in CadQuery. It weighs every part from its CAD volume and its material, and it
checks three things: the stowed leg stays inside the inner mould line, it misses the units of layout 4, and it
clears them along the whole fold. It also writes `cad/wr_gear_deployed.step` and `cad/wr_gear_stowed.step`.

![The skid gear deployed](../docs/wr_gear_deployed.png)

**What a leg is made of.** Each of the three legs has the same parts:

| Part | What it does | Material, process |
|---|---|---|
| Trunnion fitting | Carries the leg's pivot on a frame of the structure | Ti-6Al-4V, machined from plate and pocketed (40 % of its envelope is metal, ASSUMED) |
| Pivot pin | The hinge; double shear through the fitting | 17-4PH steel, ground |
| Shock strut (oleo) | A short oil-and-gas shock absorber: the spring and damper of the JSBSim model (k 30 kN/m, c 1800 N s/m on a main) | Cylinder: 7075-T7351 aluminium, anodised. Piston: 300M steel, hard-chromed |
| Shoe | The sliding part. It sits on a pitch pin over its centre, so it lies flat on the ground whatever the strut's angle, and its toe is turned up so it rides over bumps instead of digging in | Body: Ti-6Al-4V. Wear strip: Inconel 718, replaceable, bolted. The rollout's energy goes into the strips as heat (27.7), so the strip is a nickel alloy that stays hard when hot |
| Lock strut | A telescoping gas spring from the structure to a collar on the strut. It pushes the leg down when the uplock lets go, and locks mechanically at full stroke: it is the downlock and the drag brace in one part | Ti-6Al-4V tubes |
| Uplock | A hook that holds the leg stowed. A solenoid releases it, with a pyrotechnic cutter as the backup | Aluminium housing, steel hook |
| Door | A piece of the lower surface, skin and tiles, on a hinge along one edge. The stowed leg holds it shut against the seal | The panel counts as structure and tiles (23.4); its hinges, latch and seal are ASSUMED at 0.12 kg |

There is **no retraction actuator**. The gear goes down once per flight, at the end, and the ground crew resets it.
The Shuttle worked the same way: gravity and springs pulled its gear down, and a pyrotechnic backup was there for an
uplock that stuck. For the avionics this is one discrete output per leg (uplock release), one pyro channel per leg,
and two discrete inputs per leg (uplocked, downlocked). Deploying the gear is a sequenced command, not a servo loop.
The avionics step takes these up as interfaces.

**How the mains fold.** A main skid stands canted out: its pivot is at |y| 0.19 m on the floor and its shoe is
at |y| 0.30 m, 0.33 m lower. Stowed, it has to lie along the floor, pointing forward, in a slot 0.40 m long between the
tank and the outer units. Two hinges (fold forward, then swing in) would mean two mechanisms. One hinge is enough
if its axis is **skewed**: the axis perpendicular to both the deployed and the stowed strut directions,
`n = d_deployed × d_stowed`. A rotation of 105° about that one axis takes the strut from one direction to the other.
The axis comes out as (0.07, 0.94, 0.34), almost the y axis tilted 20° down outboard. The shoe swings on its pitch pin
to lie flat under the strut. This is the way retracting gear usually lands in an odd-shaped bay: a single skewed
pivot, not a chain of hinges.

![Right main skid folding](../docs/wr_gear_main_fold.png)

**How the nose skid folds.** The nose skid's pivot is at x 1.32 m and its strut is 0.54 m long. The bay ahead of the
pivot stops at the tungsten casting (x 0.864 m, 27.8). A rigid 0.54 m strut plus half a shoe does not fit, so as the
leg folds a link pulls the oleo shut by 0.18 m. The stowed strut is 0.36 m long. The shoe came down from 0.24 to
0.20 m to stay clear of the casting. The bay runs from x 0.87 to 1.35 m, a little longer than the 0.90–1.30 m box of
27.10. The fold check finds no clash.

![The gear stowed](../docs/wr_gear_stowed.png)

**Fit.** Stowed, every part of the three legs stays inside the inner mould line: 1.3 mm at the closest point on the
mains and 8.7 mm on the nose. It also misses every unit of layout 4 and the casting. Eight intermediate poses along
each fold find no clash either. Getting there took three changes, and each is a real design result:

- The first main trunnion sat on top of a star tracker. The pivot moved forward to x 2.37 m and the bay to 1.975 m.
- The uplocks first hung from the roof, 55 mm outside the body. They now sit on the bay floor, where the stowed
  strut's end lands.
- The nose shoe first reached into the casting. Its pitch pin had been placed ahead of the shoe's centre, to make the
  shoe trail like a castor. That was wrong twice over. A pin that lets the shoe pitch freely puts the load straight
  under the pin, so the contact point was no longer the x of the vehicle model. And a pitch pin does not line the
  shoe up in yaw anyway. The pin went back to the centre, and the nose shoe got shorter.

**Loads.** The limit cases are ASSUMED, since nothing has been drop-tested:

- a main skid takes 1.5 times the vehicle's weight (a touchdown on one skid at a load factor of 3);
- the nose skid takes 2.5 kN, the slap-down of 27.10;
- friction adds 0.3 of the vertical load, pushing aft;
- a side case adds another 0.3 sideways.

Ultimate loads are 1.5 times limit. The leg is a strut and a lock strut meeting at the pivot, so the statics are a
moment balance about the skewed axis:

| Leg, case | Foot force [N] | Lock strut [N] | Pivot pin [N] | Strut bending [N m] | Cylinder [MPa] (7075 yields at 390) |
|---|---|---|---|---|---|
| Main, vertical + friction | 2849 | 3190 | 4649 | 288 | 140 |
| Main, + side | 2964 | 3436 | 4970 | 224 | 112 |
| Nose, vertical + friction | 2610 | 3256 | 4503 | 277 | 173 |
| Nose, + side | 2716 | 3256 | 4565 | 421 | 256 |

The nose cylinder, bent sideways, is the part with the least margin: 256 MPa ultimate against 390 MPa yield. The first
nose cylinder (Ø36×2.2 mm) came out at 354 MPa, so it went up to Ø40×2.5 mm. The lock struts (about 70 MPa in
Ti-6Al-4V) and the pins (about 23 MPa shear) are sized by stiffness and by the smallest part anyone would machine,
not by strength. These are hand calculations on the CAD geometry, not finite-element results. They size the tubes and
they find the critical part, nothing more.

**Mass.** Each part's mass is its CAD volume times its material's density. The machined fittings are pocketed: only
40–55 % of their envelope is metal (ASSUMED).

| | Main skid (each) [kg] | Nose skid [kg] |
|---|---|---|
| Trunnion fitting + pivot pin | 0.27 | 0.27 |
| Shock strut (cylinder + piston) | 0.59 | 0.70 |
| Shoe (body + wear strip + pitch pin and clevis) | 1.37 | 0.82 |
| Lock strut (tubes, collar, anchor) | 0.30 | 0.32 |
| Uplock | 0.05 | 0.05 |
| Door hardware (ASSUMED) | 0.12 | 0.12 |
| **Total** | **2.73** | **2.19** |
| Budget (`LAYOUT_4_MASS`, kept from the wheeled legs) | 3.0 | 2.5 |

The gear comes in at 7.6 kg against the 8.5 kg budget. The shoes dominate: the wear strip alone is 0.39 kg per main.
The 0.9 kg margin is kept, not spent. The oleo's internals (seals, the metering pin, the oil), the wiring and the pyro
cutters are not modelled yet, and they will use part of it.

**What this step does not do yet.**

- The oleo's stroke and its spring curve are not derived from the geometry. The JSBSim model keeps its linear
  spring and damper (27.9).
- The frames the trunnions sit on are step 3b, the structure.
- The door seal's thermal design is not done. It is the hardest part of a door on the windward side of an entry
  vehicle, and it belongs with the thermal protection.

```
PYTHONPATH=.cadlib python3 lv/wr_gear.py     # parts, masses, loads, fit and fold checks, cad/wr_gear_*.step, docs/wr_gear_*.png
```

### 27.13 Step 3b: the structure, and how it is built

**The concept: a cold structure under a heat shield.** There are two ways to build an entry vehicle:

- **A hot structure** (X-15, Dyna-Soar) carries its loads at the temperature the surface reaches. That means
  nickel alloys, titanium or ceramic composites for the whole airframe.
- **A cold structure** (the Shuttle, the X-37B, the HL-20) keeps the load-carrying parts below the temperature their
  material can stand. Tiles, blankets and leading-edge parts keep the heat out.

The waverider is a cold structure. Carbon-fibre laminate in a bismaleimide (BMI) resin works up to about 175–200 °C,
and the 40 mm of tiles assumed in 27.6 is there to keep it below that. Only the parts that cannot be insulated are hot
structure: the nose and the leading edges, in C/SiC (carbon fibre in a silicon carbide matrix). `lv/wr_struct.py`
builds the parts, weighs them, and runs three checks: the frames against the units, the gear-bay walls against the
folding legs, and the skin against the flight loads.

| Part | Construction |
|---|---|
| Skin | CFRP sandwich, 12 mm: two 0.5 mm faces (4 plies of IM7/BMI) on 11 mm of aluminium honeycomb. The lower skin is one piece, because it is the tiles' substrate and must have no fastener heads or joints under them. The upper skin is three bolted access panels. |
| Frames F2–F4 | CFRP ring frames, an I section 25 × 35 mm, cut back around the units they cross |
| F1 and the base | Sandwich bulkheads. F1 is the tungsten nose mass's aft face. The base carries the launch-adapter ring. |
| Gear-bay walls | 3 mm CFRP laminate, 75 mm tall, either side of each stowed leg. With the lower skin they form a box beam (the gear well) that takes the trunnion loads to the frames. |
| Nose assembly | The body ahead of the inner mould line (x < 0.49 m) is too thin for tiles and skin, so it is a C/SiC hot structure with a ZrB₂-SiC tip (27.6) |
| Leading edges | 16 C/SiC segments, 50 mm wide spanwise and up to 0.30 m long, with 2 mm expansion gaps, bolted to the skin's edge closeout |

![Build sequence](../docs/wr_struct_build.png)

**Frames and the packing.** Layout 4 put every unit 10 mm above the inner mould line, before there was any structure.
A ring frame is 35 mm deep, so wherever a frame crosses a unit it is cut back to a few millimetres. The first main-skid
frame sat at the bays' aft end, x 2.42 m. There the battery, the IMU and the star trackers all cross it, leaving
**12 mm of frame at the floor, exactly where the skids' trunnions load it**. Lifting the battery and the IMU 30 mm onto a
shelf would have worked. The star trackers cannot move: they are already against the roof.

The frame moved instead, to x 2.35 m, just forward of the skids' pivots (x 2.37). The trunnion fittings now bolt to
its aft face, the usual arrangement for a gear frame. Nothing else crosses it there. Each frame now keeps its full
35 mm depth where its gear loads it:

| Frame | x [m] | Full depth kept on | At its skid |
|---|---|---|---|
| F2, nose skid | 1.36 | 90 % of the perimeter | 35 mm |
| F3, mid | 1.90 | 76 % | 34 mm |
| F4, main skids | 2.35 | 95 % | 35 mm |

The lesson for the layout step: reserve the frame stations before packing the units. Here the layout came first, and
the frames had to find the gaps.

**The gear bays, checked against the structure.** The bay walls found one more thing. At 83 % of its fold, the main
skid's lock-strut collar (Ø 55 mm) swept into the 70 mm bay's wall. The main bays went to 80 mm, and no part now
touches a wall along the fold. The check uses twelve poses per leg, with the legs of `lv/wr_gear.py` (27.12) and not the
layout's bay boxes, which were sized for the wheeled legs and then the first skids and are now out of date.

![Section at the main-skid frame, and the lower wall](../docs/wr_struct_section.png)

**Loads.** The skin is a thin-walled beam: the two faces carry bending and axial load, the core keeps them apart.
Section properties come from the inner mould line at each station, and the masses from the vehicle model's mass budget
(`V.mass_budget()`, 191.7 kg at launch). The cases are:

- **launch:** mounted at the base, nose up, 4.5 g axial (the launcher's acceleration cap, 5.5) and 1.5 g lateral,
  × 1.25 for the dynamic part (ASSUMED);
- **landing:** 3 g, reacted by the nose skid and the mains in proportion to the CG;
- **panel pressure:** the largest lower panel, 0.54 × 0.30 m between F2, F3 and the bay walls, at 1.5 × 7.4 kPa,
  TAEM's peak dynamic pressure with a pressure coefficient of 1 as an upper bound.

Ultimate is 1.5 × limit. The face allowable is 300 MPa, a quasi-isotropic IM7/BMI laminate at 150 °C after impact
damage (ASSUMED).

| Check | Result (ultimate) | Allowable | Where |
|---|---|---|---|
| Launch, face stress (axial + bending) | 43 MPa | 300 MPa | At the base, 3.3 kN m of bending |
| Landing, face stress (bending) | 58 MPa | 300 MPa | Just aft of F1: the tungsten nose hangs ahead of the nose skid |
| Panel, face stress under pressure | 16 MPa | 300 MPa | |
| Panel deflection at limit | 0.37 mm | a fraction of a mm, for the tiles | |
| Panel compression buckling | 725 MPa | | |
| Face wrinkling | 855 MPa | | |

Every number has a margin of five or more. **The structure is minimum gauge**: the faces are as thin as anyone would
lay up and handle (4 plies), and the core as thick as the inner mould line allows. Nothing here is strength-critical.
What would size a real airframe of this size is stiffness, handling damage, the tiles' need for a flat and stiff
substrate, and local details: fittings, cutouts, door edges. Ahead of F1 the tungsten fills the section and carries
its own load, so the check starts at F1. F1 takes the nose mass's inertia: 20 kg × 5.6 g at launch, 1.1 kN.

**Mass.** The parts are weighed from their CAD volumes with a smeared density for each construction (ASSUMED,
`MAT`). Then a 20 % non-optimum factor covers joints, doublers, inserts and fasteners, a list of fittings not yet in
CAD is added, and a 25 % growth allowance goes on top (AIAA S-120A suggests 20–35 % at this maturity).

| Structure | kg |
|---|---|
| Skin, upper and lower (the CAD's 30.3 l of sandwich) | 9.08 |
| Base bulkhead | 0.96 |
| Frames F1–F4 | 0.97 |
| Gear-bay walls (6) | 0.89 |
| Non-optimum, 20 % | 2.38 |
| Launch-adapter ring (Ti, 8 bolts) | 2.00 |
| Surface hinge fittings and fin attachments (Ti, 10) | 1.70 |
| Hoist and handling points | 0.40 |
| Equipment brackets and shelves (8 % of 75 kg of units) | 6.00 |
| Access-panel edge members and fasteners | 1.50 |
| **Total** | **25.9** |
| **With 25 % growth** | **32.3** (budget 48.0) |

| Thermal protection | kg |
|---|---|
| Tiles, 1.45 m² at 7 kg/m² | 10.1 |
| Blankets, 1.78 m² at 2 kg/m² | 3.6 |
| Leading-edge segments, 0.40 m² of 3 mm C/SiC | 2.4 |
| Leading-edge fittings and insulation, 5.8 m of edge at 0.25 kg/m | 1.5 |
| Nose assembly | 0.8 |
| **Total** | **18.3** (budget 30.5) |

**Why these are so far under budget.** Neither budget line was ever sized for this vehicle:

- The 48 kg of structure is the HL-20 demonstrator's 46 kg, carried over in 23.4.
- The 30.5 kg of thermal protection was an area estimate. The lower surface is 1.69 m², not 2.0, and the C/SiC at
  1.8 kg/m of edge was twice what 3 mm segments weigh.

Together with the gear (7.65 kg against 8.5), the detailed parts come in about **29 kg under** the budget. Most of
that mass is spread along the body near the CG, so taking it out barely moves the CG. It can become payload,
propellant margin or a slower, cooler entry. That trade belongs to step 5, when the CAD's mass properties go back into
the vehicle model.

Two caveats before spending any of it:

- The tile mass is still 7 kg/m² over the whole lower surface. The thermal sizing (step 3c) will thin the tiles
  where the heating is low and may thicken them near the nose.
- The C/SiC thickness (3 mm) is ASSUMED.

**How it is built.** The process follows the material:

| Part | Material | Process |
|---|---|---|
| Skin panels | IM7 carbon fibre, BMI resin (service to about 200 °C); 5052 aluminium honeycomb, 50 kg/m³ | Hand lay-up of prepreg on CFRP tools moulded from a machined master of the inner mould line; face sheets co-cured to the core with film adhesive in an autoclave (about 190 °C, 6 bar), then post-cured free-standing (about 230 °C); potted inserts for every fastener; ultrasonic C-scan of every panel |
| Frames | IM7/BMI | Prepreg laid on machined aluminium mandrels (an I section is two C sections back to back plus cap strips), cured, trimmed and drilled on a 5-axis router |
| Bulkheads, bay walls | IM7/BMI sandwich; flat laminate | Bulkheads like the skin; walls cut from flat laminate by waterjet, bonded to the skin and frames with paste adhesive and titanium angle clips |
| Fittings (trunnions, hinges, adapter ring) | Ti-6Al-4V | 5-axis machined from plate; or laser powder-bed fusion, hot isostatic pressing and machining of the bores and faces |
| Nose mass | Tungsten heavy alloy (W-Ni-Fe, 95–97 % W, about 18.5 kg/l) | Pressed and liquid-phase sintered, then machined to the inner mould line. "Casting" in 27.8 is loose: tungsten melts at 3422 °C and is not cast. The heavy alloy is less dense than the pure metal 27.8 assumed (19.3 kg/l), so 20.1 kg needs 1.09 l, about 5 mm more nose. |
| Tiles | Silica-fibre tile, LI-900 class (144 kg/m³), black borosilicate coating | Each tile machined on a 5-axis mill from a block to its own piece of the outer mould line (about 65 tiles at 150 mm, each its own part number); coating sprayed and fired at about 1200 °C; waterproofed; bonded with RTV silicone onto a Nomex felt strain-isolation pad, which lets the skin stretch and bend under the rigid tile; gap fillers between tiles |
| Blankets | Quilted silica-fabric insulation | Cut to pattern, bonded with RTV |
| Leading edges, nose | C/SiC; ZrB₂-SiC tip | Carbon-fibre preform shaped on a tool, then either chemical vapour infiltration of SiC, or liquid silicon infiltration (CFRP cured, pyrolysed to carbon/carbon, machined at that stage, infiltrated with molten silicon); oxidation-protection coating; attached with C/SiC bolts through slotted holes so the part can grow relative to the colder structure. The tip is hot-pressed and diamond-ground. |

The assembly sequence is in the figure above:

1. The frames, bulkheads and bay walls go on a master jig, located on index pins.
2. The lower skin is bonded and fastened to them with flush titanium fasteners, which the tiles later cover.
3. The equipment and the gear go in from above.
4. The upper panels close the body on nutplates. The tiles, the blankets and the leading edges go on last.

A laser tracker checks the outer mould line at each stage. The tiles are fitted to the surface as built, not as
drawn.

[Chapter 28](28-building-the-waverider-the-factory.md) follows these processes through a factory: the machines, the
rooms, the tooling, each part's routing, and the schedule of the first vehicle.

**What the structure asks of the rest.**

- **Venting.** The body is closed. In the fairing it sees the pressure fall from 1 bar to near vacuum in a couple of
  minutes, then rise again during entry. It needs filtered vents sized for that rate, or the skin panels see the
  difference.
- **Stiffness of the lower skin.** A tile cannot follow the skin's strain: that is why the Shuttle's sat on a felt
  pad. The pad takes the skin's stretching, not large curvature. The 0.37 mm panel deflection is small, but the tile design has to
  confirm it.
- **Thermal sizing.** The 40 mm tile and 20 mm blanket thicknesses are still the 27.6 assumption. Step 3c sizes them
  from the entry's heating history, zone by zone.

```
PYTHONPATH=.cadlib python3 lv/wr_struct.py   # parts, masses, loads, frame and fold checks, cad/wr_structure.step, docs/wr_struct_*.png
gunzip -k cad/wr_structure.step.gz           # the committed copy (17 MB uncompressed: the lofted skin); opens in FreeCAD
```

### 27.14 What comes next

| Step | What | What it gives the simulation |
|---|---|---|
| 1 (done) | Outer mould line as a solid, checked against the aerodynamics | The volume correction, the fold and the redesign, the elevon span problem |
| 2 (done, 27.6–27.10) | Inner mould line and internal arrangement: thermal protection thickness inward, tanks, avionics, battery, gear bays; interference checks; the gear changed to skids; the layout closed; the vehicle model rebuilt from it | It did not fit as specified: skids, direct insertion to 300 km, a deorbit-only tank, a 7.4 l payload, 20 kg of tungsten, CG 66 %; mass properties from real positions (27.9) |
| 3 (gear and structure done, 27.12–27.13; thermal sizing next) | The skid gear as parts (27.12); the structure as parts, its loads and its construction (27.13); thermal protection sized on the entry's heat and loads: leading-edge parts at 40 mm radius, tiles and blankets, expansion gaps, hot or cold structure | The mass of the structure; where the IML loses depth |
| 4 | Mechanisms: hinges, coves and gap seals, actuators sized on the logged hinge moments and rates, gear retraction and doors | Actuator bandwidth and rate limits, surface areas that changed |
| 5 | Close the loop: CAD mass properties into `lv/wr_vehicle.py` (begun in 27.9 from the layout), campaigns flown again | What the mechanical design costs the control system |

What step 1 assumes:

- **Sharp leading edges.** The heating model blunts them to 40 mm (chapter 22). The blunt nose cap and leading-edge
  parts come in step 3, as separate parts.
- **No gaps** at the hinge lines and no seals. The coves are exactly the flaps' size.
- **Flap and fin thicknesses** (3 cm and 16 mm) and the fin and rudder sections are ASSUMED.

```
python3 -m pip install --target .cadlib cadquery              # once: CadQuery, OpenCASCADE and VTK (about 1.1 GB, gitignored)
python3 lv/waverider.py --search                              # the design search with the fold check (results/waverider/search*.npy)
python3 lv/wr_vehicle.py                                      # the vehicle on the fold-free shape: tables, JSBSim model, report
python3 lv/wr_cad.py                                          # the solid, the checks, cad/waverider_oml.step and the figures of 27.2-27.4
```

---

*[Contents](../README.md#contents) · [← 26. Bringing the waverider in from orbit: hypersonic entry (step 22)](26-bringing-the-waverider-in-from-orbit.md) · [28. Building the waverider: the factory →](28-building-the-waverider-the-factory.md)*
