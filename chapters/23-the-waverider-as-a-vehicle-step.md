*launchsim · [Contents](../README.md#contents) · [← 22. A waverider instead of a lifting body? (step 18)](22-a-waverider-instead-of-a-lifting.md) · [24. Flying an unstable airframe: the waverider's approach and landing (step 20) →](24-flying-an-unstable-airframe-the-waveriders.md)*

## 23. The waverider as a vehicle (step 19)

Chapter 22 found a waverider that would fit the HL-20's place on the launcher, and compared the two as point masses:
shapes with a lift and a drag, nothing more. A vehicle needs much more than that. It needs control surfaces and a
reason for each one, a mass budget that fits inside the shape, a centre of gravity in the right place, aerodynamics
at every speed from Mach 28 to touchdown (not only at the hypersonic design point), landing gear, and a JSBSim model
that flies all of it. This chapter builds those, in `lv/wr_vehicle.py`. It is the first of the waverider's steps; the
next ones give it flight software (landing, TAEM, entry, the whole chain, cFS), as the HL-20 got in chapters 14–18.

Waveriders are less familiar than winged or lifting-body vehicles, so the chapter starts from what makes them
different to fly (23.1), then goes through the design one choice at a time: surfaces (23.2), aerodynamics (23.3),
mass and balance (23.4), and what the result says about how it will fly (23.5). Every number is from
`python3 lv/wr_vehicle.py --jsbsim`, which prints them all.

![The waverider as a vehicle](../docs/waverider_layout.png)

*Top: the vehicle from above and from below, with the surfaces deflected to show them. Bottom left: the centreline
section with every item of the mass budget as a dot (area proportional to mass), the centre of gravity (CG) and the
two neutral points (23.4). Bottom right: the plan view.*

### 23.1 What is different about flying a waverider

**The shape.** Recall chapter 22: the waverider is carved out of the flow around a cone at Mach 14. The result is a
thin, flat-bottomed arrowhead, 2.82 m long and 0.98 m across, with sharp (40 mm) leading edges running all the way
from the nose to the wing tips, and a tall flat base at the back. Seen from behind, the upper surface is a gull-wing
arch and the lower surface a shallow keel. Compared with the HL-20 it is longer (2.82 against 1.95 m), has a third
more planform area (1.82 against 1.37 m²) and the same volume (0.354 m³; 0.339 m³ with the mesh closed, 27.3).

**Two kinds of air.** Every entry vehicle crosses two very different flow regimes, and the waverider is an extreme
example of each.

- *Hypersonic* (above about Mach 4): the air cannot get out of the way. It slams into whatever faces it, and the
  pressure on each piece of surface depends almost only on how steeply that piece faces the oncoming flow: each panel
  behaves like a little wedge of its own. Surfaces facing away from the flow see almost a vacuum. Anything in that
  shadow, such as a fin standing on the upper surface while the vehicle flies nose-high, is inert: it might as well
  not be there.
- *Subsonic* (below about Mach 0.8): the air feels the vehicle coming and flows around it. A thin wing swept as
  sharply as this one (its leading edges are swept 65–78° over most of their length) does something special: the
  air cannot follow the sharp edge, and it rolls up into two cone-shaped vortices lying on top of the wing, one along each leading edge. The low
  pressure in their cores adds lift, more and more of it as the angle of attack grows. This **vortex lift** is how
  Concorde and delta-winged fighters land. At low speed the waverider is, aerodynamically, a slender delta wing.

**Stability, and the neutral point.** An aircraft is statically stable in pitch if, when a gust raises its nose, the
extra lift pushes the nose back down. That happens when the extra lift acts behind the centre of gravity. The point
where the extra lift acts is the **neutral point**; the distance from the CG back to it, as a fraction of the length,
is the **static margin**. A weathervane is stable because its tail puts the neutral point behind the pivot.

The difficulty with an entry vehicle is that its neutral point moves with Mach number, and the waverider's moves a
lot. At hypersonic speed every windward panel pushes in proportion to its area, so the neutral point sits at the
centroid of the planform: **60 %** of the length from the nose. At low speed, a slender wing makes most of its lift
where its span grows, near the front (slender-wing theory puts it at 50 % for this planform), and the vortex lattice
below puts it at **52–53 %**. A CG that suits one regime does not suit the other (23.4).

### 23.2 Control surfaces and fins

**Elevons and body flap, on the lower trailing edge.** At hypersonic speed only the windward side has pressure to
work with, so the pitch and roll surfaces go on the lower surface, at the back, where they have the longest lever
arm about the CG. There are three, each a 22 cm strip of the lower skin hinged across the vehicle at 2.60 m:

- two **elevons**, one each side (0.077 m² each): deflected together they pitch the vehicle, deflected opposite they
  roll it (as elevator plus ailerons, hence the name);
- a **body flap** in the middle (0.048 m²), the Shuttle's arrangement: it trims the vehicle in pitch, so the elevons
  stay near the middle of their travel and keep their range for control.

Each sits in a cove under the aft skin, so it can swing up as well as down: ±30° for the elevons, −20 to +30° for the
body flap (positive is trailing edge down).

**Two fins with rudders, on the upper surface.** At low speed the vehicle needs directional stability, a tendency to
turn its nose back into the wind when it slips sideways. That takes fins. They stand on the upper surface, 25 cm
either side of the centreline, canted 15° outward (0.139 m² each). Each carries a rudder over the aft 35 % of its
chord. The two rudders turn together to yaw the vehicle; turned apart (the left one's trailing edge left, the right
one's right) they become a **speedbrake**, as the Shuttle's split rudder did. The fins clear the fairing's usable
radius by 31 mm, so unlike the HL-20's they need no folding mechanism.

At hypersonic speed and high angle of attack those fins sit in the vacuum behind the upper surface. They lose almost
all their power above about 10° at Mach 15 (23.5). This is expected and is what happened on the Shuttle: directional
control during entry comes from the **reaction jets**. There are twelve 5 N jets in two pods in the base, up, down and
outboard as on the HL-20 (chapter 13), so every axis has two jets per sense.

**Avionics windows.** The upper surface is the cool side during entry (it faces away from the flow), so the star
trackers look up through windows there, ahead of the payload bay. The air-data probe and the radar altimeter go where
the HL-20 has them (chapter 13).

### 23.3 The aerodynamic database: two models and a bridge

The flight software and JSBSim need the six forces and moments at any Mach number, angle of attack, sideslip, rotation
rate and surface deflection. No single method covers that range, so there are two, blended through the transonic
range as the HL-20's were.

**Supersonic and hypersonic: the panel method of chapter 22, extended.** The vehicle's surface is cut into about 5,400
triangles, and the pressure on each comes from its angle to the flow: the oblique-shock (tangent-wedge) formula on
windward panels, a Prandtl-Meyer expansion on leeward ones, and −1/M² on the base. For a vehicle, the method gains:

- the surfaces as hinged panels: a deflected elevon is just a set of panels turned about its hinge;
- sideslip, and the rotation rates. A rolling, pitching or yawing vehicle meets the air at a slightly different
  angle on each panel, and that gives the damping;
- the fins in the flow the upper surface hands them: expanded (faster, thinner air) as the angle of attack rises,
  which is why they fade;
- skin friction as a table over Mach and Reynolds number, and the drag of the 40 mm blunt edges (chapter 22);
- a fix for steep panels at low supersonic speed. Beyond a certain angle the oblique shock detaches, and the
  tangent-wedge formula has no answer. The step-18 code then switched to the Newtonian formula, which at Mach 2 is
  half as large: the lift jumped down by a third as the angle of attack passed 15°. The pressure now rises smoothly
  from the detachment value to the stagnation value.

**Subsonic: a vortex lattice, with the vortices added.** A vortex-lattice method replaces the wing by a mesh of small
vortex rings, here 288 on the vehicle's mean surface (half-way between upper and lower skins) and 24 on each fin.
Each ring is a small whirl of air. The strength of every ring is chosen so that, at a control point in each panel,
the air flows along the surface and not through it. That is one linear equation per panel. From the strengths
follow the forces (the Kutta-Joukowski law: a whirl in a stream feels a force across it, as a spinning ball curves).
A deflected surface changes which way its panels face, sideslip and rotation change the oncoming flow, and the ground
is modelled by a mirror image of the whole lattice below the runway. All of those come out of the same equations.

The vortex-lattice method assumes the flow stays attached, so it misses the leading-edge vortices of 23.1. They are
added by **Polhamus's suction analogy** (1966): with attached flow, the air racing round a sharp leading edge would
pull the wing forward (leading-edge suction); when it separates into a vortex instead, that same force turns to act
upward, as vortex lift. The lattice computes the suction along each piece of leading edge; the model removes it and
adds the same force normal to the surface. That gives the vortex lift's size, where it acts and its asymmetry in
sideslip.

Because the wing is so slender (aspect ratio 0.53), slender-wing theory says its lift barely changes with Mach number
below the speed of sound, so the subsonic tables have no Mach dimension (ASSUMED). Added to them: skin friction from
the same table, base drag (base pressure coefficient −0.14, falling to −0.35 transonic; ASSUMED, typical of
blunt-based bodies), transonic wave drag (1.5 times the Sears-Haack minimum for this volume and length; ASSUMED),
gear drag, and the profile drag of deflected surfaces, which an attached-flow method cannot see (each surface treated
as a flat plate; ASSUMED). The last one is what makes the split rudders a speedbrake.

**Checking the lattice.** Flat delta wings are the textbook case: Polhamus fitted his theory to wind-tunnel data for
them, and expressed the lift as CL = Kp sin α cos²α + Kv cos α sin²α (potential plus vortex lift). Our lattice on
flat deltas of aspect ratios 1, 1.5 and 2 gives Kp = 1.33, 1.83, 2.26 and Kv = 2.96, 3.05, 3.13. The values read
from Polhamus's charts (NASA TN D-3767) are about 1.45, 1.95, 2.3 and 3.2–3.3. The lattice comes out about 8 % low,
which is within the scatter between methods for these wings.

![How the subsonic model works](../docs/waverider_lattice.png)

*Left: the vortex rings on the mean surface and the fins; dots are the control points; the leading edge, where the
suction is computed, in red. Middle: the check on flat deltas, our lattice (solid) against curves from Polhamus's
constants (dotted). Right: the waverider's lift with attached flow only, and with the leading-edge vortices. By 25°
the vortices carry half of it.*

**The bridge.** Between Mach 1.2 and 3 the two models are blended smoothly (ASSUMED). Neither is good there. The
panel method assumes each panel meets the free stream on its own. On a wing swept like this one, though, the flow
normal to the leading edge is still subsonic below about Mach 2.9 (the edges are "subsonic leading edges"), and the
air still feels the whole wing. The lattice, for its part, is a subsonic theory. As for the HL-20, this transonic
range is the weakest part of the model, and real data would replace it first.

**The tables.** Subsonic: angle of attack −6 to 30° by 2°; each surface at 9 deflections; ground effect at 7 heights
from 0.45 to 3 spans. Panel: Mach 1.5 to 28 at 10 points, angle of attack −4 to 44° by 4°; each surface at 9
deflections. Also sideslip derivatives and rate derivatives (pitch, roll and yaw damping and the cross terms) in
both. Every surface is computed on its own: the left elevon is its own set of panels, not the right one mirrored.
Building them takes 6 minutes. They are cached in `aircraft/waverider/aero.npz` (gitignored) and rebuilt whenever the
geometry or the grids change. `make_xml()` writes them into `aircraft/waverider/waverider.xml` (650 kB; three-dimensional JSBSim
tables for the surfaces in the panel model). JSBSim evaluating that XML agrees with the Python model to 6 × 10⁻⁵ in
every coefficient, at test points from Mach 0.25 to 25 (`--jsbsim`).

### 23.4 Mass, balance and where things go

**The packaging problem.** The waverider's volume is all at the back: the body is 6 cm deep at 0.3 m from the nose,
20 cm at 1.2 m, and 49 cm at the base. The centroid of its volume is 72 % of the length back, well behind both
neutral points. Fill it evenly and it is badly unstable at every speed. So the dense items go forward, as far as the
body is deep enough to take them:

| Group | Waverider [kg] | Where (x from the nose) | HL-20 demonstrator [kg] |
|---|---:|---|---:|
| Primary structure (CFRP shell, frames, base bulkhead) | 48.0 | spread over the skin | 46.0 |
| Thermal protection: tiles below, blankets above, ceramic nose cap, C/SiC leading edges (5.9 m of them) | 30.5 | skin; edges | 29.0 |
| Landing gear | 8.5 | 0.85 m and 2.10 m | 8.5 |
| Surface actuators (5) | 8.0 | 2.55–2.60 m | 10.0 |
| Avionics | 10.0 | 0.85 m | 10.0 |
| Power: battery; distribution and harness | 16.0 | 1.05 m; 1.70 m | 16.0 |
| Reaction jets and orbital engine, dry | 13.0 | base; tanks 1.70 m | 13.0 |
| Margin, 10 % | 13.4 | | 13.0 |
| Propellant (orbital engine 28.5, jets 4.0) | 32.5 | 1.70 m (at the CG) | 32.5 |
| Nose ballast (tungsten) | 4.4 | 0.40 m | — |
| Payload | 25.7 | 1.45 m | 32.0 |
| **Total** | **210.0** | | **210.0** |

The tanks sit at the CG, so the CG does not move as the propellant burns (58.2 % empty, 58.5 % full). The ballast and
the payload are what `mass_budget()` solves for: whatever the rest weighs and wherever it sits, they make the total
210 kg (the launcher's payload plus kick stage, as for the HL-20) and put the CG where it was chosen. The waverider
pays for its shape with 6.3 kg of payload: 4.4 kg of tungsten in the nose, and the rest in structure and protection
for its larger skin and its 5.9 m of hot leading edges.

The inertias about the CG are 7.8 (roll), 90.8 (pitch) and 93.9 kg m² (yaw), with a product of inertia of 9.3 kg m²
(the mass sits lower towards the base). The HL-20's are 13, 48 and 55. A long, flat vehicle is easy to roll and hard
to pitch or yaw, and that difference shapes the lateral stability below.

**Choosing the CG.** With the neutral point at 52–53 % subsonic and 60 % hypersonic, no CG is stable in both. Three
candidates (the body flap at −15° hypersonic):

| CG (% of length) | Subsonic: pitch stability (dCm/dα per degree) | Hypersonic: elevons to trim at Mach 12–25, α 25° |
|---|---|---|
| 57.0 | +0.0016 (unstable) | −27 to −28° (near the −30° stop: no margin left for control) |
| **58.5** | **+0.0022 (unstable)** | **−10 to −11°** |
| 60.0 | +0.0027 (unstable) | about 0° (and neutral stability) |

Making the vehicle stable at low speed would take the CG ahead of 52 %. That would take 41 kg of tungsten in
the nose, more than the whole payload, and the vehicle could not be trimmed at all at hypersonic speed (not even
with the body flap at −20°). The choice is **58.5 %**. Hypersonically the vehicle is stable (the
neutral point 1.5 % of the length behind the CG) and trimmed with the surfaces mid-travel. Subsonically it is
unstable, with a static margin of about −6 %, and the flight control has to hold it, as on a fly-by-wire fighter with
relaxed static stability. That moves the problem from the airframe into the avionics, which is where launchsim puts
its realism. Chapter 24 (landing) will have to close a fast pitch loop: the divergence doubles in 0.13–0.21 s (23.5).

**Landing gear.** The keel gets deeper towards the base, which is bad for tail clearance. The main legs (at 2.10 m,
45 cm behind the CG, 60 cm track) are 32 cm long so that the base clears the runway up to **14.7°** of pitch. The nose
leg (at 0.85 m) sets the vehicle level on the ground and carries about a third of its weight.

### 23.5 What the numbers say about flying it

![The aerodynamic database at work](../docs/waverider_aero.png)

*Top: L/D against angle of attack (surfaces neutral); the neutral point against Mach for two angles of attack, with
the CG (the shaded band is the blend between the two models); elevons needed to trim. Bottom: the yawing moment of
both rudders at 10°, against angle of attack; the two lateral departure parameters explained below; the subsonic
glide, clean and with the speedbrake.*

**Hypersonic.** At Mach 15 and 50 km the vehicle's best L/D is **2.84**, against the bare shape's 2.87 in chapter 22:
the fins and surfaces cost 1 %. Trimmed (body flap −15°, elevons −7°) it is 2.78. At the 25° of the entry's high-α
phase, trimmed L/D is 1.40 with elevons at −10 to −11° from Mach 10 to 25.

Two numbers decide whether a vehicle at high angle of attack is safe from **lateral departure** (an uncommanded,
divergent yaw and roll):

- **Cnβ,dyn**, the "dynamic" directional stability: the weathervane tendency (Cnβ) combined with the roll that
  sideslip causes (Clβ) as the vehicle actually rotates nose-high. Positive means it recovers from a sideslip.
  Mach 15, α 25°: **+0.0093** per degree. Subsonic, α 8°: +0.0054.
- **LCDP**, the lateral control departure parameter: whether rolling with the ailerons (here, the elevons deflected
  opposite) also yaws the vehicle the way that helps. Positive is good. Subsonic: **+0.0047**. Hypersonic:
  **−0.0030**. The down-going elevon adds drag on its side, which yaws the nose away from the turn, and the fins are
  too blanked to fight it.

So at hypersonic speed the waverider is directionally stable on its own (Cnβ +0.0015 per degree, Cnβ,dyn positive),
but rolling it with the elevons alone would make it depart. The roll must be coordinated with the yaw jets. This is
the same situation the Shuttle was in, and the reason it kept its yaw jets active far into the descent. Chapter 26's
entry flight software meets the requirement (26.4), and 26.5 flies what happens without it: a departure in 15 s.

The rudders, at 10° on one fin: −0.0073 in yawing-moment coefficient at Mach 0.3, −0.0037 at Mach 4 and α 0°, and
−0.0016 at Mach 15 and α 0°. At Mach 15 they are worth essentially nothing above 10° of angle of attack.

**Subsonic.** The sea-level glide, trimmed by the elevons:

| Airspeed | 55 | 60 | 70 | 80 | 90 | 110 | 130 m/s |
|---|---|---|---|---|---|---|---|
| Angle of attack [deg] | 13.0 | 10.9 | 7.9 | 5.6 | 4.0 | 1.7 | 0.2 |
| Elevons [deg] | 15.1 | 13.2 | 10.3 | 8.2 | 6.7 | 4.7 | 3.4 |
| Glide angle [deg] | −18.6 | −17.2 | −15.4 | −14.7 | −14.7 | −16.4 | −19.7 |
| L/D | 2.97 | 3.24 | 3.62 | 3.82 | 3.81 | 3.40 | 2.80 |

- **Best L/D 3.8 at 80 m/s.** The HL-20 demonstrator's is 3.1 at 70 m/s. Treat that comparison as optimistic for the
  waverider: the HL-20's numbers are wind-tunnel data, the waverider's are theory with assumed drag.
- **The speedbrake works:** at 110 m/s the rudders split 20° and 30° bring L/D from 3.4 to 3.1 and 2.5.
- **It lands slower than the HL-20, not faster.** Chapter 22 expected a slender delta to land fast and nose-high.
  Nose-high, yes: at 12.7° of angle of attack (2° short of the tail strike) with the gear down, in ground effect, the
  lift coefficient is 0.69, so the 182 kg vehicle touches down at **48 m/s** (54 m/s out of ground effect). The HL-20
  touches down at about 65 m/s. The waverider's larger planform and its vortex lift outweigh its slenderness.
- **Modes**, trimmed, without control. Pitch: a divergence doubling in **0.21 s at 70 m/s, 0.15 s at 110 m/s, 0.13 s
  at 160 m/s** (the unstable static margin), and a slow phugoid. Lateral: a Dutch roll at 0.8–0.9 Hz with damping of
  only 0.02–0.04 (a yaw damper is needed), roll subsidence 0.8–1.2 s, and a stable spiral.

**JSBSim flies it.** Started trimmed at Mach 15, 62 km and α 25° (body flap −15°, elevons −10.7°), with no control,
the vehicle holds its angle of attack between 24.6 and 25.0° for 20 s: hypersonically it is stable in pitch, as
designed. It drifts slowly in bank (7.7° in 20 s), which the attitude control will handle. A second check confirms
JSBSim's sign convention for the product of inertia: in vacuum, with a roll rate only, the pitch rate grows at
0.1017 rad/s², against 0.1020 expected from the inertia tensor.

### 23.6 What is assumed, and what comes next

Everything here is engineering estimate, flagged ASSUMED in the code. In order of importance:

- **The subsonic aerodynamics are theory only.** Vortex lattice plus suction analogy is good for the lift of sharp,
  slender wings at moderate angles of attack. It does not model **vortex breakdown**: above roughly 25–35° on wings
  like this, the vortices burst over the wing and lift falls, so the tables stop at 30°. Drag is assumed: base
  pressure, surface profile drag, friction form factor. The real low-speed L/D could be 10–20 % lower.
- **The transonic bridge** (Mach 1.2–3) is a blend of two models that are both outside their range.
- **The panel method** is the one chapter 22 checked: 10–15 % off the design point, perfect gas, no real-gas or
  viscous interaction effects, transition at a guessed Reynolds number.
- **Mass and gear are estimates** (area- and fraction-based, as for the HL-20); the coves the flaps swing into and
  the gear bays are not subtracted from the volume.

Next is the waverider's own flight software, starting where the HL-20's did, with **approach and landing** (step 20,
chapter 24). It needs a pitch control loop that makes the unstable airframe fly like a stable one, a yaw damper, and
a flare and touchdown inside 14.7° of pitch. The flight software keeps the HL-20's architecture and shares what does
not depend on the vehicle (navigation, jet selection, slews, the deorbit burn and planner). Control, allocation,
TAEM, landing and entry guidance are the waverider's own.

```
python3 lv/wr_vehicle.py                           # tables (cached), aircraft/waverider/waverider.xml, the report
PYTHONPATH=.pylib python3 lv/wr_vehicle.py --jsbsim  # the same, plus the JSBSim checks of 23.3 and 23.5
python3 docs/wr_vehicle_sketches.py                # the chapter's figures
```

---

*[Contents](../README.md#contents) · [← 22. A waverider instead of a lifting body? (step 18)](22-a-waverider-instead-of-a-lifting.md) · [24. Flying an unstable airframe: the waverider's approach and landing (step 20) →](24-flying-an-unstable-airframe-the-waveriders.md)*
