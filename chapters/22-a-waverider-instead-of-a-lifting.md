*launchsim · [Contents](../README.md#contents) · [← 21. Seeing it on the globe: a CesiumJS viewer (step 17)](21-seeing-it-on-the-globe-a.md) · [23. The waverider as a vehicle (step 19) →](23-the-waverider-as-a-vehicle-step.md)*

## 22. A waverider instead of a lifting body? (step 18)

> **Note (step 23).** Chapters 22 to 26 describe the waverider as first designed (step 18). Building it as a solid
> (chapter 27) showed that its surface folds through itself near the tips. The vehicle has been redesigned on a
> fold-free shape (27.4), and these chapters are being re-flown with it; until they are updated, their numbers are the
> step-18 vehicle's.

Our spaceplane has the HL-20's lines: a blunt lifting body. Hypersonic aerodynamics has a second family of lifting
shapes, the **waveriders**, slender vehicles with sharp edges that ride on their own shock wave and reach two to
three times the lift-to-drag ratio. This chapter asks whether one would serve our mission better: designed from
first principles, sized to the same fairing and the same contents, and flown through the same entry as the HL-20
of chapter 17. It is a study (point-mass flights, no flight software yet); the waverider becomes a vehicle of its
own in the next steps.

### 22.1 The idea, and why entry vehicles are blunt anyway

A waverider is designed backwards from a flow. Take a cone flying at a chosen Mach number: it carries a conical
shock, and the flow between shock and cone is known exactly (the Taylor-Maccoll solution, 1933). Draw a curve on
the shock and call it the leading edge. Let the upper surface run from it straight back, parallel to the free stream:
it does not disturb the air. Let the lower surface be made of the streamlines of the cone flow that start on that
edge. At the design Mach number the shock then sits exactly on the leading edges, and the high-pressure air behind
it stays trapped under the vehicle instead of spilling round the edges as it does on any other body. The lower surface
feels the cone's high pressure, the upper surface feels nothing, and the lift-to-drag ratio is high.

The catch is the edges. The heat flux at a stagnation point goes as **1/√(radius)** (Allen and Eggers' finding of
the 1950s, the reason every vehicle that comes back from orbit is blunt): a large radius pushes the shock away from
the surface and spreads the heat. A waverider needs sharp edges. Its natural home is hypersonic cruise and
boost-glide at Mach 5–10, not a Mach 27 return from orbit. The question is how much of its advantage survives once
the edges are made blunt enough to live.

![How a cone-derived waverider is carved out of a cone's flow](../docs/waverider_concept.png)

*The chosen design: a cone flying at Mach 14 with a 12° shock (the cone itself is 10.3°). The leading edge (red) lies
on the shock cone (blue wireframe); the lower surface is made of the cone flow's streamlines, coloured by the exact
pressure. Right: the base plane; the wing tips touch the shock.*

### 22.2 The tools, and how far to trust them

`lv/waverider.py` builds the shape and its aerodynamics:

- **The conical flow** (`taylor_maccoll`): the Taylor-Maccoll equation integrated inward from the shock to the cone
  surface. Checked on the textbook case: a 10° cone at Mach 2 gives a 31.21° shock and a surface pressure coefficient
  of 0.1045, the values of the NACA 1135 charts.
- **The geometry** (`Waverider`): the leading edge as the intersection of a power-law curve with the shock cone,
  the upper surface straight back from it, the lower surface traced along the streamlines in each meridional plane;
  a closed triangle mesh (5,500 triangles) in the spaceplane's structural frame.
- **Off the design point** (`pressure`): a panel method. Each panel facing the flow gets the pressure of a wedge
  (oblique shock) or a cone at its inclination, falling back to Newtonian theory beyond shock detachment; each panel
  facing away gets a Prandtl-Meyer expansion, down to vacuum; the base −1/M². At the design point the exact flow is
  known, so the methods can be checked against it:

  | Chosen shape, design point (Mach 14, α 0) | L/D | Lift | Drag |
  |---|---|---|---|
  | Exact cone flow | 5.53 | | |
  | Tangent wedge | 5.26 | +7 % | +13 % |
  | Tangent cone | 5.17 | −14 % | −8 % |
  | Newtonian | 5.09 | −27 % | −20 % |

  On a first trial shape (Mach 8) the tangent wedge came within 6 % of the exact lift and 4 % of the drag; tangent
  cone was 33 % low on lift. A waverider's lower surface is wing-like, not cone-like: the tangent wedge is the
  method used from here on, with **an uncertainty of 10–15 %** off design. Newtonian theory, right for the blunt
  HL-20 at high angle of attack (chapter 13), is the worst choice for a slender body at low angle.
- **Skin friction** (`friction_cd`): flat-plate friction from each panel's distance to the leading edge, at Eckert's
  reference temperature; laminar, turbulent beyond a Reynolds number of 10⁶ (ASSUMED). It matters for a slender body
  and more for a small one: our 2.8 m vehicle flies at Reynolds numbers below 10⁶ over most of the entry.
- **Blunted edges** (`blunt_cd`): the leading edges as swept Newtonian cylinders (only the velocity component normal
  to the edge counts) and the nose as a hemisphere, of a radius that is a design parameter.
- **Heating** (`heating`): Sutton-Graves at the nose, the swept-cylinder value along the edges (as for the HL-20's
  fins in chapter 16), and the radiative-equilibrium temperature each would reach (emissivity 0.85).

Perfect gas throughout (γ = 1.4): at Mach 20 and beyond, real-gas effects shift shock angles and pressures by a few
per cent and heating by more. Both vehicles are compared with the same tools, untrimmed.

### 22.3 Fitting it into the fairing

The HL-20 demonstrator encloses 0.343 m³, which is what holds its 210 kg of structure, tanks, avionics, gear and
payload. The waverider has to hold the same and fit the same fairing: about 1.06 m of usable diameter, and up to 3.1 m
of length above the adapter, nose up into the ogive. `design_search` builds 704 cone-derived shapes (design Mach
6–14, shock 8–18°, four tip angles, four centre depths, two curve exponents), scales each to the longest length that
fits, and scores each by its best L/D at Mach 15 and 50 km with friction and 10 mm edges; 243 more refine the best
region.

![The design space](../docs/waverider_design.png)

*Left: every shape that fits. **Thin is efficient**: the best reach L/D 5.2, but enclose 0.07–0.13 m³; at the
HL-20's volume the best is 3.85 (the star). Right: best L/D along the entry. The waverider's falls at high Mach
because it flies higher there, where the Reynolds number is low and laminar friction is large; the HL-20's
Newtonian model gives an L/D that does not depend on Mach above about 3.*

The chosen shape: **design Mach 14, 12° shock, 2.82 m long, 0.98 m span, 0.49 m deep at the base, 1.82 m² of
planform, 0.354 m³** (0.339 m³ with the panel mesh closed, 27.3). A
shape designed for Mach 18 gains 4 %. It stands in the fairing nose up, its base on the
adapter at 3.1 m. Unlike the HL-20 it needs no folding fins, but it has no fins at all yet (22.6).

![The waverider and the HL-20 at the same scale, and in the fairing](../docs/waverider_vehicle.png)

### 22.4 The edges: how blunt is blunt enough

The radius of the nose and the leading edges is the central trade. Each radius below flies the same entry to the
same landing distance as the 6-DOF return (11,988 km; the method is 22.5):

| Edge and nose radius | Best L/D, Mach 15 | Nose peak | Leading-edge peak | Max load |
|---|---|---|---|---|
| 5 mm | 4.09 | 3,049 K | 2,364 K | 1.63 g |
| 10 mm | 3.84 | 2,798 K | 2,169 K | 1.60 g |
| 20 mm | 3.44 | 2,569 K | 1,992 K | 1.60 g |
| **40 mm** | **2.87** | **2,362 K** | **1,831 K** | 1.63 g |
| 80 mm | 2.19 | 2,180 K | 1,691 K | 1.50 g |
| 150 mm | 1.59 | 2,058 K | 1,596 K | 1.52 g |
| HL-20 (0.10 m nose, 15 mm fin edges) | 1.43 | 2,277 K | 2,318 K | 1.75 g |

![The leading-edge radius trade](../docs/waverider_radius.png)

Sharp edges would melt anything: 3,000 K is beyond every reusable material. The nose stays under about 2,400 K, the
limit of ultra-high-temperature ceramics (zirconium and hafnium diborides), from about **40 mm**; the leading edges,
swept at least 55° outboard, stay under the 1,920 K of the Shuttle's reinforced carbon-carbon at the same radius.
At 40 mm the waverider keeps an L/D of 2.87 at Mach 15, **twice the HL-20's**, but has given up a quarter of what
the sharp shape had: at its best L/D at Mach 15 and 50 km the blunted edges make 26 % of its drag (pressure on the
shape 67 %, skin friction 7 %; with 10 mm edges, 10 %). By 150 mm the advantage is gone. The study takes **40 mm**: the waverider with ceramic edges.

### 22.5 The entry compared

`lv/wr_entry.py` flies both vehicles as point masses from the 6-DOF return's entry interface (119.99 km, 7,561 m/s
relative to the ground, −1.62°, heading 121.7°, over 35.2° N, 190 kg) to the TAEM interface (Mach 2.5), over a
rotating spherical Earth in the US 1976 atmosphere. Both fly the same guidance:

- **vertical: drag tracking**, the Space Shuttle's idea. The reference drag is the drag of the wings-level
  equilibrium glide (lift plus centrifugal force balancing weight) times a factor f; the bank angle's cosine puts
  enough lift in the vertical plane to track it, with damping on the sink rate. f = 1 flies wings level, as high as
  the vehicle can: the longest glide. f > 1 flies lower and banked, shorter, with lift to spare for turning;
- **lateral:** the bank's sign steers along the entry interface's great circle, or toward a heading offset from it,
  with reversals in a 2° deadband;
- **angle of attack:** the HL-20 flies the 6-DOF return's schedule (26° down to Mach 15, easing to 16° at Mach 3);
  the waverider pulls out at a high angle and eases to its best L/D below Mach 12–6.

**Checking the tool against the 6-DOF.** With f = 1.3, the HL-20 flies 12,232 km in 2,174 s, its nose peaking at
130 W/cm² and the load at 1.76 g; the 6-DOF return of chapter 17 flew 11,988 km in 2,120 s, 130 W/cm², 1.55 g. Two
things had to be right first. The **Earth's rotation**: the vehicle enters eastward at 7,894 m/s relative to the
stars, 330 m/s more than relative to the ground and even above local circular speed; a non-rotating model loses that
centrifugal support, flies 4 km lower and comes up 40 % short. And the **reference**: a first guidance law aimed at
the equilibrium sink rate computed from the actual drag; once below the glide it demanded an even steeper sink and
spiralled in at 4.4 g. The reference has to come from the equilibrium glide itself.

**How to land short with a long glider.** The waverider's natural glide is far longer than 11,988 km, so it has to
throw energy away. Doing it the HL-20's way, by diving into denser air (f ≈ 2.2), costs it dearly: with 10 mm edges
the nose reaches 473 W/cm² and the load 2.7 g. Flying at a high angle of attack while fast and high, at the HL-20's
drag factor, sheds the same energy with less heat: 295 W/cm² and 1.60 g. All waverider results here use that range
control: the angle flown down to Mach 12 (26° for the 40 mm vehicle) is solved for the landing distance.

| Same entry interface, same landing distance (11,988 km) | HL-20 demonstrator | Waverider, 40 mm | Waverider, 10 mm |
|---|---|---|---|
| Time to the TAEM interface | 2,174 s | 2,348 s | 2,417 s |
| Nose: peak heat flux, temperature | 130 W/cm², 2,277 K | 150 W/cm², 2,362 K | 295 W/cm², 2,798 K |
| Leading edges: peak heat flux, temperature | 139 W/cm², 2,318 K (fins) | 54 W/cm², 1,831 K | 107 W/cm², 2,169 K |
| Nose heat load | 1,620 MJ/m² | 1,840 MJ/m² | 3,673 MJ/m² |
| Peak load, peak dynamic pressure | 1.75 g, 8.8 kPa | 1.63 g, 7.7 kPa | 1.60 g, 10.4 kPa |

**Where each can get to.** The footprint is outlined by the endpoints over drag factors (1 to 2.6) and heading
offsets (0 to 100°). At its best L/D after a 20° pull-out, the waverider reaches **19,200 km** downrange and
**2,660 km** crossrange, against 15,700 km and 1,790 km for the HL-20 at its best L/D: half again as much crossrange,
which is what a waverider buys: more landing opportunities per day from any orbit, and more choice of runway. Both
footprints have hot corners: the flights at their edges heat the waverider's nose to 2,630 K and the HL-20's to
2,480 K, beyond their nominal flights, so the full footprint would need guidance that limits the heat rate.

![The entry compared](../docs/waverider_entry.png)

*Top: altitude against speed, and the nose heating, for the three flights of the table. The waverider glides
higher than the HL-20 for most of the entry; the 10 mm nose shows the price of sharpness. Bottom left: deceleration.
Bottom right: the footprints (endpoints, mirrored left and right).*

### 22.6 What it means, and what is not modelled

- **A waverider can replace the HL-20**, with the same volume in the same fairing, and with ceramic edges of about
  40 mm it enters as gently as the HL-20 does (similar nose temperature, lower load) while its L/D is twice as high.
  What that buys on a return from orbit is reach: half again as much crossrange, and a longer glide.
- **It is not a free lunch**: most of the sharp waverider's advantage is spent on surviving the heat; the remaining
  margin depends on materials (ultra-high-temperature ceramics, a technology still maturing, against the flight-proven
  carbon-carbon of the Shuttle) and on numbers this study holds to 10–15 %.
- **Not modelled yet:** trim and stability (both vehicles are compared untrimmed; with its centre of gravity at the
  volume centroid, 72 % of the length back, the waverider is statically unstable in pitch: the pitching moment grows
  nose-up with angle of attack, so the CG must move forward or the flight control must stabilise it); control
  surfaces and fins; the subsonic and landing aerodynamics (a slender delta lands nose-high; chapter 23 finds it lands
  slower than the HL-20, thanks to its larger planform and its vortex lift); packaging and
  mass properties; real-gas effects; heat conduction (radiative equilibrium is conservative for a small nose that
  soaks heat into its structure, optimistic for a long exposure); boundary-layer transition (a guess at 10⁶);
  rarefied flow above about 90 km.

These open items are the next steps: **the waverider becomes a vehicle of its own**, with its own aerodynamic
database, surfaces, mass properties and flight software. The flight software keeps the HL-20's architecture and
shares what does not depend on the vehicle (navigation, jet selection, slews, the deorbit burn and its planner);
entry guidance (range controlled by angle of attack, edge heat-rate limits), control and allocation, TAEM and landing
are its own.

```
python3 lv/waverider.py --search        # the design search (results/waverider/search*.npy) and the report of 22.2-22.4
python3 lv/wr_entry.py                  # the entry comparison: results/waverider/comparison.json (about 40 minutes)
python3 docs/waverider_sketches.py      # the chapter's figures
```

---

*[Contents](../README.md#contents) · [← 21. Seeing it on the globe: a CesiumJS viewer (step 17)](21-seeing-it-on-the-globe-a.md) · [23. The waverider as a vehicle (step 19) →](23-the-waverider-as-a-vehicle-step.md)*
