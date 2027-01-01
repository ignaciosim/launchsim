*launchsim · [Contents](../README.md#contents) · [← 27. From sketch to solid: the waverider's mechanical design (step 23)](27-from-sketch-to-solid-the-waveriders.md)*

## 28. Building the waverider: the factory, its machines and its schedule

Chapter 27 ended with parts: a CAD model of every structural piece, the materials, and one paragraph per process.
This chapter follows those parts through a factory. It covers:

- the rooms and the machines that work each material, and the conditions each room must hold;
- the tooling that has to exist before the first part;
- the steps each part goes through, with the quantities the design implies;
- how the vehicle comes together in its jig, and how it is tested before it ships;
- how long the first one takes, and what sets that time.

The quantities are computed from the design by `lv/wr_mfg.py`. The ply areas come from the inner mould line, the tile
catalogue from the outer mould line, and the titanium stock and spindle hours from the gear parts (27.12). The process
times, machine sizes and rates are **ASSUMED**: typical of a small aerospace prototype shop building one or two
vehicles by hand. Each is a named constant in the script, so any of them can be changed and the schedule re-run.

For the reader coming from avionics and software, the useful analogy is a board build. There is a bill of materials;
there are long-lead parts that set the schedule whatever the factory does; there is a routing (a traveller) per part;
and there are inspection gates. The difference is that most of these parts are made here, from raw material, in
processes that cannot be undone. A cured laminate with a void in it is scrap, or a deviation for the material review
board, not a rework ticket.

```
PYTHONPATH=.cadlib python3 lv/wr_mfg.py      # bill of materials, tile catalogue, titanium, routings, schedule; docs/wr_mfg_*.png
```

### 28.1 What is built, and what is bought

The build is one flight vehicle, with the option of a second one. Nothing here justifies production equipment: there
is no automated fibre placement, no matched-die tooling, no robotic drilling. Everything is laid up, drilled and
bonded by hand, with machines for cutting, curing, machining and measuring.

| Made in house | Bought in | Why bought |
|---|---|---|
| CFRP skins, frames, bulkheads, bay walls | Prepreg, honeycomb, film adhesive | Materials |
| Titanium fittings, shoes, pins; Inconel wear strips | Oleo struts (cylinder, 300M piston, seals) and gas-spring lock struts | A gear supplier's forging, heat-treatment and plating processes, qualified for landing gear |
| Silica tiles, machined, coated and fired from blocks | Tile blocks (sintered silica fibre), felt pads, RTV | Block-making is a specialist process: a fibre slurry, cast, dried and sintered |
| Assembly, harness, integration, tests | C/SiC nose and leading edges; tungsten nose mass | C/SiC takes furnaces and weeks-long cycles only a few firms have. Tungsten heavy alloy is pressed and sintered. |
| | Deorbit tank, hydrazine tanks, helium bottle | Pressure vessels: qualified designs, proof-tested by their maker |
| | Avionics, battery, actuators, RCS valves | Outside this chapter |

A real programme also builds a **structural test article**, a second airframe loaded to ultimate and beyond on a test
rig, and spares of the long-lead parts. This chapter schedules the flight vehicle only.

### 28.2 The factory

![The factory](../docs/wr_mfg_factory.png)

About 2400 m² on one floor, in zones that follow the materials. Each zone exists because of a property of what it
handles:

| Zone | Size [m] | Why it is separate | What it holds |
|---|---|---|---|
| Goods in, stores | 10 × 14 | Incoming inspection and quarantine: nothing enters production without its certificates checked | Racks; a bonded store for certified material; the freezer door opens from here |
| Composites clean room | 22 × 14 | Uncured prepreg must stay free of dust, oil mist and silicone (a trace of silicone ruins a bond). ISO 8, 20 °C, 40–65 % relative humidity, slight overpressure | Walk-in freezer (−18 °C), CNC ply cutter, two lay-up stations under laser projectors |
| Autoclave and oven bay | 12 × 14 | Heat, pressure vessels, nitrogen supply | Autoclave, post-cure oven, tool trolleys on rails |
| Trim and drill | 10 × 14 | Cutting cured carbon makes conductive, abrasive dust: enclosed, with extraction | 5-axis gantry router |
| NDT | 10 × 10 | Water (ultrasonics) and quiet | Ultrasonic C-scan, tap-test and thermography bench |
| Metal shop | 24 × 12 | Coolant, chips, noise | Two 5-axis machining centres, waterjet, penetrant line, CMM in a 20 ± 1 °C room |
| Tile shop | 20 × 12 | Machining silica tile makes fine fibre dust. The room is sealed, under negative pressure, with HEPA extraction, and the operators wear respirators | Tile mill, spray booth, kiln, waterproofing and bonding benches |
| Assembly hall | 34 × 18, high bay | The vehicle, its jig, a crane, a tent | Assembly jig, laser tracker, ISO 8 tent for integration and tile bonding, harness bench, tool crib |
| Test, QA, shipping | 20 × 18 | | Mass-properties machine, gear deploy rig, QA and material review, the shipping door |

**The machines:**

| Machine | Typical specification | Used for |
|---|---|---|
| Walk-in freezer | −18 °C, 3 × 4 m | Prepreg and film adhesive. Each roll has a log of its time out of the freezer: the resin slowly cures at room temperature, and past its out-life the roll is scrap. |
| CNC ply cutter | Oscillating knife on a 1.8 × 3.6 m vacuum bed | Cuts each ply's flat pattern from the roll, nested to waste as little as possible, and labels it with its ply number |
| Laser projectors | Over each lay-up table, fed from the CAD ply book | Draw the next ply's outline and orientation on the tool, so each ply goes down in the right place and the right direction |
| Autoclave | Working envelope 1.5 m diameter × 4.0 m; 10 bar, 260 °C; vacuum ports and thermocouples to every tool | Curing laminates under heat and pressure. The longest part, the lower skin at 2.8 m on its tool, sets the length. |
| Post-cure oven | 2 × 2 × 4 m, 300 °C, nitrogen purge | BMI needs a second, hotter cure free-standing, off the tool |
| 5-axis gantry router | 4 × 2 m bed, 0.8 m Z, diamond-coated tools | Trimming and drilling cured parts; carving honeycomb to contour; machining the tooling-board master |
| Ultrasonic C-scan | Water-jet (squirter) through-transmission, 3 × 1.5 m | Finding voids, porosity and disbonds inside the laminates and sandwich panels |
| 5-axis machining centres (2) | Trunnion table, 0.6 m, 20 000 rpm, 70 bar through-tool coolant | Titanium fittings and shoes |
| Abrasive waterjet | 3 × 1.5 m | Flat laminates (bay walls) and the Inconel wear strips: no heat, no delamination |
| Coordinate measuring machine | In a room held at 20 ± 1 °C | Dimensional inspection of every flight metal part |
| Fluorescent penetrant line | Dip, dwell, rinse, developer, UV booth | Surface cracks in the titanium |
| Tile mill | 5-axis, 0.5 m cube, enclosed, HEPA extraction | Tiles, from blocks to their shape |
| Spray booth and kiln | Down-draught booth; electric kiln to 1300 °C | The tiles' glass coating, sprayed then fired |
| Assembly jig | Welded steel frame on levelling feet | Holds the frames in position while the skins go on; the vehicle stays in it until its thermal protection is on |
| Laser tracker | About 0.05 mm at 5 m | Setting the jig, measuring the skins as built, checking the outer mould line |
| Mass-properties machine | Spherical air bearing; mass, CG to about 0.5 mm, inertia tensor | The numbers the flight software needs (28.9) |

**One vehicle does not fill this factory.** The schedule (28.10) uses the autoclave 11 days in a year, the C-scan 6 and
the kiln 6. The only stations busy for more than a month are the assembly jig (76 days) and the lay-up stations
(32). For one or two vehicles the honest answer is not to build this factory. A programme this size buys autoclave,
C-scan and tile-kiln time from subcontractors, keeps the clean room, the metal shop and the assembly hall, and moves
its tools between them. The layout above is what those subcontractors have, and it is what the parts must travel
through either way.

### 28.3 Tooling: what must exist before the first part

The tooling comes before any part, and it is a fifth of the labour (28.10).

- **The master model.** A block of high-temperature tooling board (an epoxy or polyurethane board that machines like
  wood and stays stable to about 200 °C), bonded up from slabs and machined on the gantry router to the skin's outer
  surface. That surface is the OML offset 40 mm inward for the tiles below and 20 mm for the blankets above (27.6).
  Accuracy is about ±0.1 mm, checked with the laser tracker. 15 days, about 160 hours.
- **The lay-up tools.** They are moulded from the master, in a high-temperature carbon-fibre tooling prepreg. A CFRP
  tool expands with heat almost exactly as the CFRP part does. An aluminium tool would grow about ten times more at
  190 °C and distort the part as it cools. Invar, a nickel-iron alloy, is the metal alternative: stable, but heavy
  and expensive to machine from welded plate, and worth it only for production. There is one tool for the lower skin
  and three for the upper panels. Each is cured on the master at a low temperature the board can take, then post-cured free-standing to its full
  temperature, machined at its edges and
  leak-checked: a tool that leaks under the bag makes porous parts.
- **Frame mandrels.** Machined aluminium blocks the frame channels are laid over, in two halves so the cured part can
  come off. Aluminium is acceptable here because the frames are flat in their plane and their flanges are trimmed
  after cure.
- **The assembly jig.** A welded steel frame with a pick-up for every frame and bulkhead: a machined pad with a
  locating hole that matches a hole drilled in the part. The pick-ups are set with the laser tracker, then pinned. The
  jig is bought from a fabricator, 35 days.

### 28.4 The composites shop: the lower skin, step by step

The lower skin is the most demanding composite part. It is the substrate the tiles bond to, so its outer surface must
be the tool surface, smooth, accurate, and without a fastener head or a joint under a tile. It is built in two cures,
not one.

| # | Step | Station | Detail |
|---|---|---|---|
| 1 | Receive, freeze | Stores, freezer | Certificates checked; samples cured and tested for each batch; the roll goes into the freezer with its out-time log |
| 2 | Thaw | Clean room | In its sealed bag, to room temperature, about 8 h, so that no moisture condenses on cold prepreg |
| 3 | Cut | Ply cutter | 10.0 m² of plies (two faces of 4 plies, with 15 % doublers), nested and labelled |
| 4 | Lay up the outer face | Lay-up station | Release agent on the tool; plies 0°, +45°, −45°, 90° placed under the laser outline; the doublers at the frames, inserts and fittings; a vacuum debulk after the third ply to squeeze out air |
| 5 | Bag | Lay-up station | The stack in the figure below; vacuum held and checked for leaks before the tool moves |
| 6 | Cure the outer face | Autoclave | 190 °C, 6 bar, about 10 hours (figure below). Pressure is what keeps the laminate free of voids. |
| 7 | Carve the core | Router | 11 mm aluminium honeycomb machined to the contour with an ultrasonic knife; spliced where a sheet ends with a foaming adhesive; solid potting where the inserts will go |
| 8 | Lay up the inner face | Lay-up station | Film adhesive on the cured face, the core, film adhesive, the inner face's four plies (90°, −45°, +45°, 0°, mirroring the outer face so the sandwich does not warp) |
| 9 | Co-bond cure | Autoclave | 190 °C at 3 bar: at 6 bar the honeycomb would crush |
| 10 | Post-cure | Oven | 230 °C for 6 hours, free-standing. BMI reaches its full temperature capability only after this. |
| 11 | Trim and drill | Router | Edges trimmed; pilot holes where the skin meets the frames (full size later, through both parts, in the jig) |
| 12 | Inspect | NDT | C-scan of the whole panel. Voids, delaminations and disbonds are accepted only below the sizes the damage-tolerance analysis allows. Anything else goes to the material review board: accept as is, repair, or scrap. |
| 13 | Pot inserts | Clean room | Threaded inserts bonded into drilled core for the equipment brackets |

![Bagging and cure](../docs/wr_mfg_bagging.png)

Why two cures: curing everything at once (co-curing) is cheaper, but the face against the core then cures on an
uneven support and dimples into the cells. The outer face, cured alone on the tool, comes out as smooth as the tool.
The inner face, against the core, is allowed to be imperfect.

The upper panels follow the same route with an edge close-out: the core is chamfered and the faces meet in solid
laminate where the panels bolt to the frames and to each other. The frames are laid up as two C channels on their
mandrels, with cap strips, and cured together with the flat bulkhead and bay-wall laminates in one autoclave run.

**What the shop buys for one vehicle** (`wr_mfg.py`):

| Material | Quantity |
|---|---|
| Skin area (inner mould line) | Lower 1.08 m², upper 1.33 m² |
| Ply area laid up | Skins 22.2 m², frames 9.8 m², bulkheads and walls about 9.6 m² |
| Prepreg bought | 58 m², about 17 kg (with 40 % nesting scrap) |
| Honeycomb | 3.0 m² (with 25 % carving waste) |
| Film adhesive | 4.8 m² |

The nesting scrap is high because doubly curved plies cannot be cut flat and laid without darts. A cone unrolls; this
surface only almost does. The ply book marks where each ply is slit and overlapped.

### 28.5 The metal shop

**The titanium parts.** Each fitting is machined from plate (Ti-6Al-4V, annealed) on the 5-axis centres, in three
setups. Titanium machines slowly: it is stiff, conducts heat badly, and work-hardens. Roughing uses trochoidal paths
(the tool moves in small loops, so only a small arc of it cuts at a time) at low surface speed with high-pressure
coolant through the tool. The script assumes 25 cm³/min of metal removal.

| Part | Count | Stock [mm] | Buy-to-fly | Hours each |
|---|---|---|---|---|
| Trunnion fitting | 3 | 60 × 80 × 40 | 4.6 | 6.4 |
| Lock-strut anchor fitting | 3 | 40 × 50 × 30 | 6.2 | 5.2 |
| Pitch-pin clevis | 3 | 50 × 54 × 34 | 4.3 | 5.5 |
| Shoe body, main | 2 | 310 × 70 × 55 | 6.2 | 9.3 |
| Shoe body, nose | 1 | 210 × 60 × 46 | 6.6 | 7.1 |
| Surface hinge fittings and fin attachments | 10 | 60 × 50 × 40 | 2.9 | 5.8 |
| Launch-adapter ring segments | 4 | 320 × 80 × 30 | 4.3 | 8.9 |
| **Total** | **26** | | | **170 h of spindle time** |

*Buy-to-fly* is the mass of stock bought per mass of finished part. At 4 to 6, most of the titanium leaves as
chips. Additive manufacturing (laser powder-bed fusion) gets close to 1.5. But each part then needs hot isostatic
pressing to close internal pores, heat treatment, machining of every bore and face anyway, and a qualification
programme for the process. For 26 parts, machining from plate is cheaper and already qualified. In production, the
trunnions and the shoes would be the first candidates for printing.

After machining, every titanium part goes through penetrant inspection (a fluorescent dye that seeps into surface
cracks and glows under UV light) and is anodised, which stops titanium galling against itself at the pins. Every
flight part is then measured on the CMM. The first of each part gets a **first-article inspection**: every dimension
on the drawing measured and recorded, proving that the process makes what the drawing says.

**The pins** are 17-4PH stainless steel, heat-treated after rough machining, then ground. The **Inconel wear strips**
are waterjet-cut from sheet, their faces ground flat, their bolt holes drilled. The **oleo struts** come from a gear
supplier: the 300M piston is forged, quenched and tempered to very high strength, shot-peened, hard-chromed and
ground, then baked to drive out the hydrogen the plating puts in (hydrogen embrittles high-strength steel). The
7075-T7351 cylinder is machined from bar and anodised. The supplier fills, tests and delivers each strut with its
seals, gas charge and test report.

**The gear is assembled and tested on the bench before it meets the vehicle.** Each leg is mounted on a rig that
represents its frame. The uplock is released, the leg falls and locks, the downlock is checked, the leg is reset. This
is repeated at the extremes of temperature the leg will see, with the release timed. These are the numbers the
avionics needs for the deploy sequence.

### 28.6 The tile shop

![Tile catalogue](../docs/wr_mfg_tiles.png)

**The catalogue.** The lower surface behind the C/SiC nose, inside the leading-edge strips, cut into 150 mm tiles,
comes to **72 tiles**, 36 on each side. 20 of each side's tiles are full squares and 16 are cut at the edges. The two
sides mirror, so there are 36 different shapes. The Shuttle had about 24,000 tiles, nearly every one a unique part.

Each tile's outer face is a piece of a curved surface. The sag is how far that face curves out of the plane through it:
up to 6.3 mm, highest along the keel between x 0.9 and 1.5 m, where the lower surface is most curved across. The
raw block must hold the tile's 40 mm plus its sag plus a machining allowance: **blocks up to 50 mm thick**.

**Making a tile:**

1. **Machine.** The block is held by vacuum on a soft fixture (the material is 144 kg/m³ and crushes under a clamp)
   and milled dry, with extraction, in two setups: the bond face and edges, then the outer face. The edges are cut
   at the angle the joints need, which is not square to the surface.
2. **Coat.** A black borosilicate glass slurry, with an additive that raises the surface's emittance, is sprayed on the
   outer face and the edges, then fired in the kiln at about 1200 °C in batches of 12. The coating seals the surface,
   and its high emittance radiates most of the entry's heat back out. It is what lets the tile reach 1200 °C at its
   surface while staying cool inside.
3. **Waterproof.** Silica fibre soaks up water like a sponge, and water in a tile freezes in orbit and adds mass. A
   waterproofing agent is injected through a small hole; the Shuttle used a silane (DMES) and re-waterproofed its
   tiles before every flight.
4. **Densify the bond face.** A colloidal silica is brushed into the inner face so that it spreads the bond's load
   instead of peeling off in a thin layer of fibres.
5. **Bond the felt pad.** The strain-isolation pad (Nomex felt, 4 mm) is bonded to the tile with RTV silicone.

**Fitted to the vehicle as built, not as drawn.** After the lower skin is on (28.8), the laser tracker measures it. The
skin is within its tolerance, but not exactly the drawing. Each tile's bond face is then re-machined so the tile sits
flush with its neighbours on the real skin. This is why the tiles are machined early but finished late: the 6 days of
the `as_scan` operation in the schedule.

**Bonding.** RTV on the skin, the tile placed with a fixture that sets its position and its gaps, pressure from a
vacuum cup or weights, and 24 hours of cure. The script assumes 10 tiles a shift. Gap fillers (ceramic-cloth strips)
go between tiles where the gaps open or close with temperature. The **steps and gaps** are then measured. On the
windward side, a tile standing proud of its forward neighbour trips the boundary layer into turbulence, and turbulent
heating is several times laminar heating. The step tolerance is a fraction of a millimetre, and it is a
heating requirement, not a cosmetic one. Each tile is then **proof-tested**: pulled with a calibrated load through a
temporary fixture, to show its bond holds.

### 28.7 The bought-in hot structure and nose mass

**C/SiC nose and leading edges.** Two industrial routes:

- **Chemical vapour infiltration (CVI).** A carbon-fibre preform, woven or needled to shape, sits in a furnace while a
  gas (methyltrichlorosilane) decomposes in its pores and deposits SiC. It takes weeks of furnace time, in several
  cycles with machining between them to reopen the surface.
- **Liquid silicon infiltration (LSI).** The preform is moulded as a CFRP part, pyrolysed in inert gas (the resin
  turns to carbon, leaving carbon/carbon), machined at that stage while it is still soft, then infiltrated with
  molten silicon in a vacuum furnace above 1400 °C. The silicon reacts with the carbon to form SiC. It is faster and
  cheaper, with a little free silicon left in the part.

Either way the parts get an oxidation-protection coating and a final diamond grinding of their attachment faces. They
attach with C/SiC bolts through slotted holes, so each segment can grow relative to the colder structure without
loading it. The schedule gives the supplier **120 working days**. The first article would take longer.

**Tungsten nose mass.** Tungsten heavy alloy (tungsten with a few percent of nickel and iron) is pressed from powder
and sintered above the binder's melting point. The nickel-iron melts, pulls the tungsten grains together, and the part
comes out near full density. It is then machined to the inner mould line, with trim-plate pockets (28.9).
45 days.

### 28.8 The assembly hall

The vehicle stays in its jig from the first frame until its thermal protection is on. The sequence is the build figure
of 27.13, one step at a time:

1. **Frames and bulkheads into the jig.** Each part is pinned to its pick-ups. The bay walls are bonded to the frames
   with paste adhesive and titanium angle clips. The tungsten nose mass is bolted to F1. 6 days.
2. **Lower skin.** Lowered onto the frames. Where the gap between skin and frame flange is over about 0.1 mm, it is
   filled with liquid shim (a filled epoxy that cures in place) and never pulled closed by the fasteners: pulling a
   cured laminate into place leaves a stress in it. Holes are drilled full size through skin and flange together, with
   a polycrystalline-diamond drill and a back-up block so the exit ply does not splinter. They are countersunk, and
   titanium fasteners go in wet with sealant. Countersunk, flush: the tiles go over them. 8 days.
3. **Vents, brackets, bonding straps.** The vents the body needs for ascent (27.13) and the equipment brackets go in.
   So do the bonding straps that tie every metal part and connector back to one electrical ground, because CFRP
   conducts poorly and unevenly.
4. **Harness.** Built on its own bench from the wiring drawings, tested for continuity and insulation, then laid into
   the vehicle and tested again. 8 days.
5. **Equipment.** Tanks, battery, avionics, actuators. The propulsion lines are welded or fitted, then proof-tested and
   helium leak-tested. 10 days.
6. **Gear.** The three legs and their doors, rigged: door gaps, uplock engagement, deploy tests in the jig. 4 days.
7. **Upper panels** close the body on nutplates. 3 days.
8. **Thermal protection.** The skin is scanned and the tiles re-cut (28.6). Then the tiles are bonded, proof-tested
   and the gaps filled, the blankets go on, and the nose and leading edges are bolted on and their gaps set.

Throughout, **foreign object control**: every tool is signed out and back in from the tool crib, and the vehicle is
inspected for loose objects before every closure. A forgotten washer inside a vehicle that tumbles during entry is a
failure mode with a long history.

### 28.9 Test and acceptance: mass properties and the flight software

The control system cares most about the **mass-properties measurement**. Chapters 24 to 27 flew a vehicle whose CG at
entry sits at 66 % of the length, an aft CG stabilised actively in pitch (27.8). The pitch law's margins depend on how
far the real CG is from that number. The mass-properties machine gives mass, CG and the full inertia tensor.

Then the vehicle is **trimmed**. Tungsten trim plates bolt into pockets in the nose mass: a few hundred grams moves the
CG by millimetres. The vehicle is re-measured and the plates adjusted until the CG is within its tolerance. The
measured inertia tensor, not the CAD one, goes into the flight software's parameters: the inertia the rate loops
scale with (chapters 24–26), and the jets' torque-to-rate calibration. This is the point where the plant model in the
simulation is replaced by a measurement of the actual plant.

Then the **functional tests**: power on, every sensor read and checked for polarity, every actuator driven through its
travel against the commands, RCS valves clicked, the gear released and reset through the avionics. The vehicle then
goes to a test house for **vibration acceptance** at the launcher's levels, comes back, and is inspected again: every
tile looked at, every bond re-checked, the gear re-deployed. Only then is it weighed a last time and shipped.

### 28.10 The schedule

![The schedule](../docs/wr_mfg_schedule.png)

`lv/wr_mfg.py` lists 61 operations, each with its station, duration, labour hours and predecessors. A list scheduler
starts each one as soon as its inputs exist and a unit of its station is free: two lay-up stations, one autoclave,
one jig, and so on. The result, for one shift, five days a week:

- **247 working days, 11.8 months**, from the first orders to shipping.
- **The critical path runs through a purchase, not the factory.** The pressure vessels take 180 days. The airframe
  is closed and harnessed by about day 85 and then waits three months for its tanks. Everything after them is in
  series in the jig: equipment, gear, upper panels, tiles, leading edges, mass properties, tests.
- **Sequence B** bonds the tiles while the vehicle waits: scan the lower skin, re-cut and bond the tiles before the
  harness and equipment go in, with the tiles under protective covers. That takes **227 days**, 20 fewer. The price is
  risk: every operation afterwards happens next to bonded tiles, which a dropped tool can crack. Many programmes take
  the earlier date and the risk. The tanks remain the critical path either way. The way to shorten the schedule is
  to order them earlier.
- **Labour in house: about 2900 hours, 1.8 person-years.** Assembly 1020 h, tooling 710 h, test 350 h, metal 320 h,
  composites 340 h, tiles 150 h. The parts themselves are cheap in hours. The jig, the tooling and the careful series
  work of integration are not.

What these numbers leave out, and what a real programme would add on top:

- engineering and drawings;
- the quality paperwork (each operation signed off on its traveller);
- rework and scrap (a first tile batch rarely passes whole);
- the structural test article;
- the learning curve: the second vehicle reuses the tooling and costs perhaps 80–85 % of the first's hours per
  doubling of quantity.

The 11.8 months is therefore a floor for a competent, well-supplied shop, not a programme schedule.

### 28.11 The quality system that runs through all of it

Every part carries a **traveller**: its routing, one line per operation, signed by the operator and by the inspector at
each gate. The material certificates, the prepreg's out-time, the autoclave's recorded temperatures and pressures, and
the C-scan images are filed against the part's serial number. If a problem is found in flight data years later, the
question "which parts came from that prepreg batch?" has an answer.

When a part does not meet its drawing, a **nonconformance report** goes to the **material review board**: design,
quality and manufacturing engineers together. The board decides to use the part as is (with analysis), repair it (to
an approved procedure), or scrap it. Nothing is fixed quietly on the shop floor. Configuration control ties each
serial number to the drawing revision it was built to. It is the same discipline as software configuration
management, applied to atoms.

### 28.12 What is assumed

- **Every rate and duration** in `wr_mfg.py`: lay-up at 1 m² of ply an hour, titanium removal at 25 cm³/min,
  0.9 h to machine a tile, 10 tiles bonded a shift, the suppliers' lead times. Typical of a prototype shop, and each
  is one constant to change.
- **The tile thickness** is the uniform 40 mm of 27.6. Step 3c will zone it, and the block sizes with it.
- **The factory** is drawn, not designed: the zones are sized to hold their machines with working room. A real layout
  would follow utilities (nitrogen, compressed air, three-phase power for the autoclave, extraction ducts) and fire
  separation around the autoclave and kiln.
- **No cost.** Hours are given instead. Rates differ too much by country and by company for a number to mean anything.

---

*[Contents](../README.md#contents) · [← 27. From sketch to solid: the waverider's mechanical design (step 23)](27-from-sketch-to-solid-the-waveriders.md) · [29. The waverider's avionics: power and interfaces →](29-the-waveriders-avionics-power-and-interfaces.md)*
