# launchsim

Launcher flight simulation and flight control on [JSBSim](https://github.com/JSBSim-Team/jsbsim).

JSBSim provides the 6-DOF plant:
- rocket engines, propellant tanks and engine gimbals;
- a rotating WGS84 Earth with J2 gravity;
- an atmosphere that thins out into space.

Our own guidance, navigation and control software, written in C, flies the vehicle. This repo is a companion of
astrogator: JSBSim takes the vehicle up to orbit injection, and SatObject takes over from there. Chapter 12 brings
something back: a guided entry capsule, from the deorbit burn to the parachute landing. Chapter 13 starts a longer
chain: a small spaceplane that rides the launcher to orbit and comes back to land on a runway.

This README explains what has been built, how to run it, and enough rocket dynamics to follow why each piece is
there. A reader who knows flight dynamics or attitude control but not launchers is the intended audience.

| Step | What | Result |
|---|---|---|
| 1 | Fly JSBSim's stock J246 launcher example | Flies, but does not reach orbit (by design of the example) |
| 2 | Electron-class two-stage launcher, our own vehicle model and flight software, closed loop to a 250 km orbit | 249 x 251 km, inclination 97.39 deg |
| 3 | Kick stage added: 500 km sun-synchronous orbit | 498 x 503 km, inclination 97.39 deg (target 500 km, 97.40 deg) |
| 4 | Hardening: throttling (4.5 g cap, 30 kPa max-q limiter), propellant guard in the stage-2 guidance, smooth stage-1 → stage-2 hand-over | Same orbit (498 x 503 km); max q 35.6 → 30.4 kPa, peak 5.6 → 4.5 g, attitude step at stage-2 start 23° → 1°, and an impossible target now fails gracefully |
| 5 | Avionics: IMU and star tracker modelled as real units (raw messages, mountings, time tags, status), sensor processing, strapdown navigation with a 15-state stellar-inertial Kalman filter; guidance flies on the estimate | Inclination error 0.004° mean (navigation-grade IMU + star tracker) against 0.019° with the IMU alone (5 draws each) |
| 6 | Redundancy and FDIR: three IMUs, two star trackers, fault injection on any unit; checks, a two-level cross-channel vote, mid-value selection, tracker-to-tracker arbitration, degraded mode, event log | 15 injected faults: every single-unit fault handled with the orbit unchanged (within 0.6 km); undetectable ones flown through; the single-tracker case shows the single-string risk |
| 7 | Reaction jets modelled individually: 16 jets as forces at their places, jet selection, pulse modulation, latch valves, jet faults; jet FDIR by momentum residuals, and a latch-valve isolation search on stage 2 | Same orbit (499.2 × 501.5 km) with no false alarms; 6 jet faults all isolated to the right jet (within 1–4 s, or when first needed) with the orbit unchanged; jet propellant 0.09 kg cold gas + 0.03 kg hydrazine |
| 8 | Bending modes and propellant slosh: the stack as a flexible beam (first two modes, frequencies rising as stage 1 burns), spring-mass slosh in the four main tanks; a bending filter in the flight software | Without the filter, the attitude loop excites the second bending mode (19 Hz) into a limit cycle (9 mm at the nose, 7.7°/s at the IMU); a 9 Hz low-pass cures it, also with the stack 25 % softer or 30 % stiffer than predicted, where tuned notches fail. Same orbit, 499.3 × 501.6 km with stellar navigation |
| 9 | Entry capsule: deorbit from the 500 km orbit with the kick stage, a 150 kg lifting capsule with its own flight software (predictor-corrector entry guidance, bank reversals, density estimation, IMU navigation), drogue and main parachutes (chapter 12) | Lands 0.4 km from the target (4.3 g, 150 W/cm²); with the air 20 % off, or the burn 2 % short, still within 2 km where an unguided capsule misses by 34–396 km; 4–8 km on its own IMU; the remaining errors are navigation and the wind drift under the parachutes |
| 10 | Spaceplane demonstrator, step 1: a 210 kg, 1.95 m lifting body with the HL-20's lines in place of the payload and kick stage; the HL-20's published subsonic aerodynamics transcribed in full, a Newtonian hypersonic model on the surface mesh, landing gear and actuators in JSBSim; flying qualities; avionics architecture; launch to a 45°, 400 km orbit (chapter 13) | Fits the fairing with the fins folded flat; reaches 402 × 403 km with 115 kg of stage-2 propellant to spare. Best glide L/D 3.16 at 75 m/s on an 18° glide; short period and Dutch roll lightly damped (ζ ≈ 0.1), roll and spiral merged into a slow mode that turns unstable below α ≈ 5.5°; hypersonic trim range 13–29°, matching NASA's Mach 10 finding. JSBSim reproduces the linear modes to 0.01 Hz |
| 11 | Spaceplane approach and landing: C99 flight software (`fsw/sp_alg.c`) from a 22° outer glideslope at 3 km through pre-flare, flare, derotation and rollout; attitude-command flare from an on-board lift model, wind-adapted glideslope, partial decrab, speed-limited nose-wheel steering (chapter 14) | Eleven cases (headwind, tailwind, crosswind to 8 m/s, ±300 m height, 300 m lateral, ±12 m/s): touchdown 160–180 m past the threshold, sink 0.9–1.3 m/s, pitch 13–15° (tail strike 18.6°), ≥ 1.1 km of runway left |
| 12 | Spaceplane TAEM: from Mach 2.5, 29 km, ~100 km out to the outer glideslope; heading-alignment circle with energy-based side choice, S-turns, maximum-L/D glide, reference profile as ground-computed I-loads, α command from Mach-dependent on-board tables, speedbrake as supersonic pitch trim, yaw-priority allocation, wind-corrected range to go (chapter 15) | Thirteen cases (±35/25 km of range, other bearings, 15 m/s winds, ±2 km, Mach 2.2–2.8) all reach the glideslope within 40 m of the centreline and 101 m of its height at 106–113 m/s, then land (sink 0.8–1.3 m/s) |
| 13 | Spaceplane hypersonic entry: from the deorbit burn's entry interface (120 km, 7.9 km/s inertial, ~12,000 km out) to Mach 2.5; C99 flight software (`fsw/sp_ent.c`) with Shuttle-style drag-tracking guidance (heating, load and dynamic-pressure limits in the reference, range factor, range-solved transition, bank reversals), bank/α/sideslip control with jets handing over to the surfaces by dynamic pressure; the ground plans the entry interface with the flight software's own predictor; then TAEM and the landing in the same run (chapter 16) | Twenty cases (approach directions, burns 105–130 m/s, ±200 km, ±1° heading, ±15 % density, ±10 % forces, pitching-moment errors) all reach the TAEM interface 5–9 km past the nominal point at Mach 2.5 and then land; nose 109–158 W/cm², under 1.6 g; 0.16 kg of jet propellant nominally, 0.75 kg with a pitching-moment error |
| 14 | The whole return from orbit: the ground plans the deorbit from the launch's final orbit (passes, ignition time solved with the flight software's own range prediction); the flight software slews to the burn attitude, fires the orbital engine until the accelerometers have measured the Δv, updates its mass, slews to the entry attitude; then entry, TAEM and landing in the same 6-DOF run (chapter 17) | Eleven returns (the first five passes, 1 to 23 h after the launch, heading errors −16° to +9°; orbit errors of 2 km and 0.5 m/s; ±15 % density) all land; the entry interface within −46 to +81 km of the plan; 74 minutes from the burn to the stop; jets 0.17 kg, orbital engine 7.1 kg. **And the whole chain in one simulation: liftoff, orbit, burn, entry, TAEM, landing; stopped 3 h 05 min after liftoff, 1035 m past the threshold.** With the deorbit planned on board (1 ms, no ground plan) the eleven cases also land, the entry interface within 20 km of the vehicle's own prediction on the first four passes |
| 15 | The spaceplane's deorbit and entry flight software as cFS applications (NASA core Flight System v7.0.1): an I/O application in lock-step with the simulator over UDP, the flight software with its parameters as a validated cFE table, mode changes as events (chapter 18) | The return flown under cFS is byte-identical to the in-process run (292 483 cycles), once both are compiled at the same optimisation level. **And on an emulated LEON3 under RTEMS 5 (chapter 19):** the same return lands identically to the printed digit (stop 1034 m, sink 1.16 against 1.15 m/s); the runs part from last-bit differences in the maths library, 0.4 km apart at the TAEM interface |
| 16 | Replay in FlightGear: a 30 Hz replay log recorded from JSBSim's own properties (`--replay`), FlightGear models generated from the simulation's geometry (launcher stages, fairing and plumes appearing and going; the spaceplane's seven surfaces and gear animated), and a native-FDM stream to FlightGear on the Mac; the runway placed on Woomera's 18/36 | The return's logs unchanged with the recorder (byte-identical); the logged touchdown lands 164 m down Woomera's runway 36, 0.08 m off its centreline |
| 17 | CesiumJS viewer in the browser: the launch and the return on Cesium's globe (terrain and imagery from Cesium ion) on one UTC timeline, models generated from the simulation's geometry with stages, plumes, surfaces and gear animated from the replay logs, flight events to jump to, chase/far/free cameras (chapter 21) | Both flights play end to end; heights matched to Cesium's terrain, so the launcher stands 18.0 m (CG) above the pad and the spaceplane's CG rolls 0.40 m above Cesium's runway, as in the simulation |
| 18 | Waverider study: a cone-derived waverider designed from the exact conical flow (Taylor-Maccoll), sized to the HL-20's fairing and volume by a search over 947 shapes; panel aerodynamics checked against the exact flow, skin friction, blunt edges and heating; both vehicles flown as point masses from the 6-DOF return's entry interface (the tool reproduces the 6-DOF HL-20 within 2 % in range and exactly in peak heating) (chapter 22) | Thin is efficient: L/D 5.2 at a fifth of the volume, 3.85 at the HL-20's (0.354 m³, 2.82 m). Sharp edges melt (3,000 K); with 40 mm ceramic edges the waverider keeps L/D 2.87 at Mach 15 (HL-20 1.43), enters as gently as the HL-20 to the same landing distance (nose 2,362 K against 2,277 K, 1.63 against 1.75 g) and reaches 19,200 km downrange and 2,660 km crossrange (HL-20 15,700 and 1,790 km) |
| 19 | The waverider as a vehicle: elevons and body flap on the lower trailing edge, twin fins with rudders (split: speedbrake), jets, gear; an aerodynamic database at every speed: the panel method extended (surfaces, sideslip, damping, fins in the upper surface's flow, friction, blunt edges) and a vortex lattice with Polhamus vortex lift and ground effect, blended Mach 1.2–3; mass budget placed in the body, CG trade, inertias; JSBSim model (chapter 23) | JSBSim matches the Python model to 6e-5. Neutral point 52–53 % subsonic, 60 % hypersonic: CG at 58.5 % (4.4 kg of nose ballast, payload 25.7 kg) is hypersonically stable and trimmed at mid-travel, subsonically unstable (doubling 0.13–0.21 s: fly-by-wire). Best L/D 2.84 at Mach 15 (trimmed 2.78), 3.8 subsonic; touchdown about 48 m/s (HL-20 ~65); fins blanked above ~10° hypersonic and LCDP negative: yaw jets needed |
| 20 | The waverider's approach and landing: new C99 flight software (`fsw/wr_alg.c`) flying a statically unstable airframe. Pitch-rate PI plus angle-of-attack feedback that cancels the airframe's instability from an onboard model (partial dynamic inversion) plus a command model; stability-axis roll, turn coordination, inertia-coupled moment demands and a prioritised allocation; HL-20 guidance re-shaped for a draggy glider (18° / 4.5° glideslopes, speed profile on the speedbrake); castor-emulated nose wheel. Linear analysis (`lv/wr_control.py`): pitch phase margin 47–54°, delay margin about 60 ms. 18 of 20 JSBSim cases land, and the two with 30°/s and 20°/s actuators depart, as the linear rate-limit analysis predicts |
| 21 | The waverider's terminal-area energy management, from Mach 2.5 at 32.5 km to the outer glideslope: HL-20-style guidance (heading-alignment circle, altitude and energy I-loads, speedbrake, S-turns) in the same flight software, with the geometry moved to a shared `fsw/taem_geo.c` (HL-20 run bit-identical). The reference flies at 3.5 kPa for a 20 % range margin over a max-L/D glide; energy-short descents keep their speed, glide at max L/D and, as a last resort, move to a minimum entry point. Chapter 24's pitch law holds the whole envelope (pitch phase margin 49–57° from Mach 2.8 to 0.5) with a floor on the elevon power above Mach 2.6. 20 of 21 JSBSim cases land; the one that does not is the comparison with the minimum entry point disabled |
| 22 | The waverider's hypersonic entry, from the entry interface (120 km, 7.5 km/s) to the TAEM interface, then TAEM and landing in the same simulation: new flight software (`fsw/wr_ent.c`) with the HL-20's drag-tracking guidance re-shaped (a high α profile, a drag-coefficient term in the sink-rate reference, an energy-linear transition, range measured around TAEM's circle), one rate loop about the velocity vector shared between jets, elevons and rudders, and ailerons whose adverse yaw (2.4 × their roll, LCDP < 0) the yaw jets cancel; jet selection moved to a shared `fsw/ent_common.c` (HL-20 entry bit-identical). Phase margins ≥ 49° along the entry, closed-loop Dutch-roll damping 0.29–0.34 (open loop ≈ 0). TAEM's roll gain now scheduled on Mach (roll phase margin 42–51° above Mach 2, from 40–41°). 20 of 20 JSBSim cases land from orbit; the avionics of a waverider described unit by unit. The CesiumJS viewer shows the flight |
| 23 | The waverider's mechanical design, step 1: the outer mould line as a CAD solid (CadQuery on OpenCASCADE, `lv/wr_cad.py`), built from the same surface arrays as the aerodynamics, checked against them, exported as STEP for FreeCAD; elevons, body flap and rudders as separate parts in their coves (chapter 27) | The dimensions agree to 0.07 %. The solid found three things the simulation could not: the volume is 0.341 m³, not 0.354 (the panel mesh is not closed); the surface folds near the tips (the leading edge's meridional angle turns back), and the panels that cannot exist push the nose down by up to Cm −0.0038 at entry, twice the campaign's dispersion (about 2° of flap); the elevons' outer ends sit where the body is 1 cm thick |

![Reference mission](docs/electron_500km_overview.png)

*Reference mission with the step-6 avionics: guidance flies on stellar-inertial navigation, three IMUs and two
star trackers, FDIR on, no faults (`lv/fly.py --nav stellar`). It ends in a 499 × 501 km orbit at 97.39°. The panels
are nearly identical to a flight on true navigation: stage 2's attitude error settles at the same 0.07°, and the
spike at T+184 s is the fairing jettison in both. Eight panels cover the ascent (0–460 s):*
- *blue: stage 1;*
- *orange: stage 2;*
- *grey: unpowered coasting;*
- *dotted lines: stage separation, stage-2 ignition, stage-2 cutoff;*
- *dashed lines: the dynamic-pressure limit (30 kPa) and the acceleration cap (4.5 g);*
- *shaded band (angle-of-attack panel): the stage-1 → stage-2 attitude blend.*

*The throttle panel shows the two throttle-downs of stage 1 (the max-q dip around T+55 s, then the acceleration cap
before burnout) and the one at the end of stage 2.*

*The ninth panel (bottom right) covers the whole mission: perigee and apogee of the orbit as the vehicle climbs onto
the 200 x 500 km transfer orbit, coasts, and circularizes with the kick stage (green).*

---

## Contents

1. [Quick start](#1-quick-start)
2. [Repository layout](#2-repository-layout)
3. [Rocket primer: the ideas behind every piece](#3-rocket-primer-the-ideas-behind-every-piece)
4. [The vehicle model](#4-the-vehicle-model)
   - [Reaction jets: where they go and how they are sized (4.5)](#45-reaction-jets)
   - [How the vehicle is built: system schematic, structure, manufacturing (4.6–4.11)](#46-the-vehicle-as-a-system-what-is-inside)
   - [Bending and slosh, and the bending filter (4.12)](#412-bending-and-slosh-step-8)
5. [The flight software](#5-the-flight-software)
6. [Avionics: sensors, navigation, FDIR and reaction jets](#6-avionics-sensors-navigation-fdir-and-reaction-jets)
7. [The simulation harness](#7-the-simulation-harness)
8. [Results of the reference mission](#8-results-of-the-reference-mission)
9. [Things that went wrong along the way (and what they teach)](#9-things-that-went-wrong-along-the-way-and-what-they-teach)
10. [Known limits and next steps](#10-known-limits-and-next-steps)
11. [Step 1: the J246 example](#11-step-1-the-j246-example)
12. [Coming home: a guided entry capsule (step 9)](#12-coming-home-a-guided-entry-capsule-step-9)
    - [Entry physics in six ideas (12.1)](#121-entry-physics-in-six-ideas)
    - [The flight software: modes, predictor-corrector guidance, bank reversals (12.4)](#124-the-flight-software)
13. [A spaceplane demonstrator: launch, entry, energy management, runway landing (step 10)](#13-a-spaceplane-demonstrator-launch-entry-energy-management-runway-landing-step-10)
    - [Does it close? The feasibility check (13.2)](#132-does-it-close-the-feasibility-check)
    - [The aerodynamic model: two regimes (13.4)](#134-the-aerodynamic-model-two-regimes)
    - [Flying qualities: trim, stability, modes (13.5)](#135-flying-qualities-trim-stability-modes)
    - [The avionics architecture (13.6)](#136-the-avionics-architecture)
14. [The spaceplane's approach and landing (step 11)](#14-the-spaceplanes-approach-and-landing-step-11)
    - [The pitch control: from flight-path loop to attitude command (14.3)](#143-the-pitch-control-from-flight-path-loop-to-attitude-command)
    - [The lateral control and the crosswind (14.4)](#144-the-lateral-control-and-the-crosswind)
    - [Results (14.7)](#147-results)
15. [Terminal-area energy management (step 12)](#15-terminal-area-energy-management-step-12)
    - [The geometry: the heading-alignment circle (15.2)](#152-the-geometry-the-heading-alignment-circle)
    - [Supersonic flight: four lessons (15.5)](#155-supersonic-flight-four-lessons)
    - [Results (15.8)](#158-results)
16. [Hypersonic entry (step 13)](#16-hypersonic-entry-step-13)
    - [The entry interface: what the deorbit burn sets (16.2)](#162-the-entry-interface-what-the-deorbit-burn-sets)
    - [The corridor (16.3)](#163-the-corridor)
    - [Guidance: drag is range (16.4)](#164-guidance-drag-is-range)
    - [Attitude control at hypersonic speed (16.6)](#166-attitude-control-at-hypersonic-speed)
    - [Lessons from getting it to fly (16.7)](#167-lessons-from-getting-it-to-fly)
    - [Results (16.8)](#168-results)
17. [The whole return: from orbit to the runway (step 14)](#17-the-whole-return-from-orbit-to-the-runway-step-14)
    - [The ground segment: deorbit planning (17.2)](#172-the-ground-segment-deorbit-planning)
    - [The flight software: deorbit modes (17.3)](#173-the-flight-software-deorbit-modes)
    - [Results (17.4)](#174-results)
    - [One flight from liftoff to the stop (17.5)](#175-one-flight-from-liftoff-to-the-stop)
    - [Planning on board (17.6)](#176-planning-on-board-the-vehicle-finds-its-own-way-home)
18. [The flight software as a flight program: cFS (step 15)](#18-the-flight-software-as-a-flight-program-cfs-step-15)
19. [Processor in the loop: the flight software on an emulated LEON3 (step 15)](#19-processor-in-the-loop-the-flight-software-on-an-emulated-leon3-step-15); [its execution budget](#197-the-execution-budget-how-much-of-the-leon3-does-a-cycle-take)
20. [Seeing it: replay in FlightGear (step 16)](#20-seeing-it-replay-in-flightgear-step-16)
21. [Seeing it on the globe: a CesiumJS viewer (step 17)](#21-seeing-it-on-the-globe-a-cesiumjs-viewer-step-17)
22. [A waverider instead of a lifting body? (step 18)](#22-a-waverider-instead-of-a-lifting-body-step-18)
23. [The waverider as a vehicle (step 19)](#23-the-waverider-as-a-vehicle-step-19)
24. [Flying an unstable airframe: the waverider's approach and landing (step 20)](#24-flying-an-unstable-airframe-the-waveriders-approach-and-landing-step-20)
    - [The plant (24.1)](#241-the-plant-what-the-control-has-to-deal-with)
    - [The pitch law (24.2)](#242-the-pitch-law)
    - [The lateral law (24.3)](#243-the-lateral-law)
    - [Guidance and energy (24.4)](#244-guidance-and-energy-what-a-draggy-glider-needs)
    - [On the runway (24.5)](#245-on-the-runway)
    - [Results (24.6)](#246-results)
    - [What is assumed, and what comes next (24.7)](#247-what-is-assumed-and-what-comes-next)
25. [Bringing the waverider down from Mach 2.5: terminal-area energy management (step 21)](#25-bringing-the-waverider-down-from-mach-25-terminal-area-energy-management-step-21)
    - [The plant across Mach (25.1)](#251-the-plant-across-mach)
    - [One law for the whole envelope (25.2)](#252-one-law-for-the-whole-envelope-margins-along-taem)
    - [The reference, and why 3.5 kPa (25.3)](#253-the-reference-and-why-35-kpa)
    - [The geometry and the lateral loops (25.4)](#254-the-geometry-and-the-lateral-loops)
    - [Vertical guidance (25.5)](#255-vertical-guidance-from-an-altitude-error-to-the-elevons)
    - [Energy management (25.6)](#256-energy-management-three-ways-to-fix-an-energy-error)
    - [Results (25.7)](#257-results)
    - [What is assumed, and what comes next (25.8)](#258-what-is-assumed-and-what-comes-next)
26. [Bringing the waverider in from orbit: hypersonic entry (step 22)](#26-bringing-the-waverider-in-from-orbit-hypersonic-entry-step-22)
    - [What the entry asks of the vehicle (26.1)](#261-what-the-entry-asks-of-the-vehicle)
    - [The plant at hypersonic speed (26.2)](#262-the-plant-at-hypersonic-speed-what-the-control-has-to-deal-with)
    - [Guidance (26.3)](#263-guidance-the-hl-20s-drag-tracking-re-shaped)
    - [Attitude control (26.4)](#264-attitude-control-one-rate-loop-four-kinds-of-effector)
    - [The ailerons that yaw the wrong way (26.5)](#265-the-ailerons-that-yaw-the-wrong-way-a-reversal-flown-four-ways)
    - [Margins along the entry (26.6)](#266-margins-along-the-entry)
    - [The hand-over to TAEM (26.7)](#267-the-hand-over-to-taem-and-a-margin-that-was-too-thin)
    - [Results (26.8)](#268-results)
    - [The avionics of a waverider (26.9)](#269-the-avionics-of-a-waverider)
    - [Lessons from getting it to fly (26.10)](#2610-lessons-from-getting-it-to-fly)
    - [What is assumed, and what comes next (26.11)](#2611-what-is-assumed-and-what-comes-next)
27. [From sketch to solid: the waverider's mechanical design (step 23)](#27-from-sketch-to-solid-the-waveriders-mechanical-design-step-23)
    - [How a vehicle like this comes together (27.1)](#271-how-a-vehicle-like-this-comes-together)
    - [Step 1: the outer mould line (27.2)](#272-step-1-the-outer-mould-line)
    - [What the first solid model found (27.3)](#273-what-the-first-solid-model-found)
    - [The redesign: a waverider without the fold (27.4)](#274-the-redesign-a-waverider-without-the-fold)
    - [Opening the model in FreeCAD (27.5)](#275-opening-the-model-in-freecad)
    - [Step 2: what goes inside, first look (27.6)](#276-step-2-what-goes-inside-first-look)
    - [What comes next (27.7)](#277-what-comes-next)

---

## 1. Quick start

### Setup

This machine has no Python virtual environments (`python3-venv` is not installed). JSBSim therefore goes into a local
folder `.pylib/`, which is gitignored. numpy and matplotlib come from the system Python.

    python3 -m pip install --target .pylib jsbsim==1.3.3 --no-deps

The solid models of chapter 27 need CadQuery, installed the same way into `.cadlib/` (about 1.1 GB with
OpenCASCADE and VTK; also gitignored):

    python3 -m pip install --target .cadlib cadquery

JSBSim's automatic lookup of its data folder fails with this kind of install. The scripts pass the folder explicitly:
the data ship next to the Python module.

### Build the flight software and fly

    ./build.sh                                   # C flight software -> build/mil/liblv_gnc.so
    PYTHONPATH=.pylib python3 lv/fly.py          # reference mission: 500 km, 97.4 deg, about 35 s of computing
    python3 lv/plot.py                           # -> results/electron/overview.png

The flight prints a short report:

    events: PAD T+0.0, VERTICAL T+0.0, KICK T+8.0, GRAVITY_TURN T+16.3, STAGING T+153.6, PEG T+156.6, SEP2 T+431.6, COAST T+432.6, CIRC T+3076.1, ORBIT T+3202.5
    max q 30.4 kPa at T+60 s; max alpha*q 17.1 deg*kPa; max gimbal 0.36 deg; max attitude error (guided phases) 10.78 deg
    max acceleration 4.50 g at T+421 s; lowest throttle 0.80 at T+154 s; attitude error in the first 20 s of stage-2 guidance 1.90 deg (T+157.0 s)
    stage-2 cutoff: transfer orbit 200.0 x 487.3 km, inclination 97.392 deg
    final: perigee 500.0 km, apogee 502.9 km, inclination 97.393 deg (target 500 km circular, 97.40 deg); propellant left: stage 2 45.5 kg (at separation), kick stage 13.96 kg

The "max attitude error" of about 10.8° is the last fraction of a second of the kick-stage burn, where the direction of the
remaining velocity to gain becomes noisy (5.3); in steady flight the error stays under 2°. If stage 2 cannot reach
its target, the third line ends with `PEG WAS PROPELLANT-LIMITED (target out of reach)`.

### Other ways to run it

    PYTHONPATH=.pylib python3 lv/fly.py --coast 5800                # also fly one full orbit after the last burn
    PYTHONPATH=.pylib python3 lv/fly.py --alt 250 --peri 0 --out results/direct   # no kick stage: stage 2 straight to 250 km
    PYTHONPATH=.pylib python3 lv/fly.py --alt 450 --incl 45 --set kick_deg=5 wn=3 --out results/x
    PYTHONPATH=.pylib python3 lv/fly.py --set g_max=0 q_max=0 q_blend=0 --out results/step3   # step 3 behaviour: no throttling, no blend
    PYTHONPATH=.pylib python3 lv/fly.py --alt 500 --peri 0 --out results/short   # an impossible target: watch the guard
    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar                  # fly on IMU + star tracker instead of truth (chapter 6)
    PYTHONPATH=.pylib python3 lv/fly.py --struct both                  # flexible stack and sloshing propellant (4.12)
    PYTHONPATH=.pylib python3 lv/fly.py --struct both --set bend_filt=0 --tmax 30 --rec 0.004   # watch the bending instability
    python3 lv/plot.py results/x

| Option | Default | Meaning |
|---|---|---|
| `--alt` | 500 | Target circular orbit altitude [km] |
| `--peri` | 200 | Perigee of the transfer orbit that stage 2 delivers [km]. 0 means no kick stage: stage 2 goes directly to the circular orbit |
| `--incl` | 97.4 | Target inclination [deg] (97.4 deg at 500 km is sun-synchronous) |
| `--coast` | 60 | Keep simulating this long after the final burn [s]. With 5800 (one orbit) it also reports the altitude range over that orbit |
| `--tmax` | 12000 | Hard stop [s] |
| `--rec` | 0.5 | CSV record interval [s] (0.05 for a close look at a transient) |
| `--struct` | rigid | Structural dynamics (4.12): `rigid`, `slosh`, `bending` or `both`. Rigid by default; `both` costs about a third more run time. The flight software's bending filter is on either way; `--set bend_filt=0` reproduces steps 1–7 exactly |
| `--EI`, `--bend-zeta`, `--slosh-zeta` | 1.4e8, 0.01, 0.005 | Bending stiffness [N·m²], bending-mode damping, slosh damping (0.03 for baffled tanks) |
| `--set name=value ...` | | Override any flight-software parameter (see [5.6](#56-parameters)) |
| `--out` | results/electron | Output folder (`trajectory.csv`, `summary.txt`) |

Whenever you change the C code, rebuild with `./build.sh`. The harness refuses to start if the library is missing,
and it stops with an error if the library's data structures no longer match the Python copy.

---

## 2. Repository layout

| Path | What it is |
|---|---|
| `aircraft/electron/electron.xml` | The vehicle for JSBSim: masses, tanks, engines, aerodynamics, pad contacts, reaction jets |
| `engine/*.xml` | Engine and nozzle definitions: the stage-1 cluster, the stage-2 vacuum engine, the kick-stage engine |
| `fsw/lv_gnc.h`, `fsw/lv_gnc.c` | The flight software (C99): sequencing, guidance, attitude control, throttle; the top-level `LV_Step` |
| `fsw/lv_sp.h`, `fsw/lv_sp.c` | Sensor processing: raw IMU and star-tracker messages into navigation inputs; J2000 → launch frame (chapter 6) |
| `fsw/lv_nav.h`, `fsw/lv_nav.c` | Navigation: strapdown inertial navigation and the 15-state Kalman filter with star-tracker updates (chapter 6) |
| `fsw/lv_fdir.h`, `fsw/lv_fdir.c` | Sensor FDIR: unit checks, the cross-channel vote, mid-value selection, tracker arbitration, the event log (6.9–6.12) |
| `fsw/lv_rcs.h`, `fsw/lv_rcs.c` | The reaction-jet subsystem: jet selection, pulse modulation, jet FDIR and the latch-valve isolation search (6.13–6.15) |
| `build.sh` | Compiles the flight software into a shared library with strict warnings-as-errors flags |
| `lv/fsw.py` | Python binding of the library (ctypes): the C structures mirrored in Python |
| `lv/fly.py` | The simulation harness. It runs JSBSim, models the avionics units (IMU, star tracker, reaction jets), feeds the flight software and applies its commands, then records and reports |
| `lv/flex.py` | Structural dynamics for the harness: the stack's bending modes (a beam finite-element model rebuilt from the live masses) and spring-mass slosh in each tank (4.12) |
| `lv/plot.py` | The overview plot |
| `fsw/cap_gnc.h`, `fsw/cap_gnc.c` | The entry capsule's flight software (C99): sequencing, strapdown navigation, the entry guidance (predictor-corrector, bank reversals, density estimate), attitude control; reuses `lv_rcs.c` (chapter 12) |
| `aircraft/capsule/capsule.xml` | The capsule (and its bus) for JSBSim: masses, the kick engine, 16 jets, aerodynamics and parachutes as XML functions. Generated by `lv/capsule.py` |
| `lv/capsule.py` | The capsule's physics: shape, Newtonian aerodynamics, trim, heating, parachutes; writes `capsule.xml` |
| `lv/capfsw.py` | Python binding of the capsule flight software |
| `lv/entry.py` | The entry harness: deorbit planning (the ground segment), JSBSim, the IMU, jets and parachutes, the report |
| `lv/spaceplane.py` | The spaceplane's physics (step 10): shape, mass budget, the HL-20 subsonic data, the Newtonian hypersonic model, gear, actuators; trim and linear-mode analysis; writes `spaceplane.xml` and prints the vehicle report |
| `aircraft/spaceplane/spaceplane.xml` | The spaceplane for JSBSim: masses, engine, gear, actuators, both aerodynamic models as XML functions. Generated by `lv/spaceplane.py` |
| `lv/glide_check.py` | Step-10 check: a free glide in JSBSim from the trim, with elevon and aileron pulses compared with the linear modes |
| `docs/spaceplane_sketches.py` | The figures of chapter 13 |
| `fsw/sp_alg.h`, `fsw/sp_alg.c` | The spaceplane's flight software from Mach 2.5 to the stop (C99, steps 11–12): TAEM (heading-alignment circle, S-turns, energy control, supersonic trim), approach-and-landing mode logic, glideslope and flare guidance, attitude-command pitch law, lateral laws with decrab and moment allocation, rollout and autobrake |
| `lv/spfsw.py` | ctypes binding for `libsp_alg.so`: the sensor, command and parameter structures; fills the on-board aerodynamic tables from the vehicle model |
| `lv/land.py` | Step-11 harness: JSBSim flies the spaceplane, the flight software flies JSBSim, from 3 km to a stop; wind and initial offsets |
| `lv/land_campaign.py` | The eleven landing cases, the summary table and the chapter-14 figures |
| `lv/taem.py` | Step-12 harness: the TAEM reference profile (I-loads) from the trimmed vehicle model, and a flight from Mach 2.5 to the stop |
| `lv/taem_campaign.py` | The thirteen TAEM cases, the summary table and the chapter-15 figures |
| `fsw/sp_deorbit.c` | On-board deorbit planning (step 14, 17.6): pass search, ignition time by secant over its own burn, coast and point-mass pre-entry |
| `fsw/sp_ent.h`, `fsw/sp_ent.c` | The spaceplane's deorbit and entry flight software (C99, steps 13–14): eigenaxis slews, the accelerometer-terminated deorbit burn and the mass update; drag-tracking guidance with the on-board range predictor, transition, bank reversals; bank/α/sideslip control, jets-to-surfaces blending, jet selection and pulse modulation. Built into `libsp_alg.so` with TAEM and landing |
| `lv/sp_entry.py` | Step-13 harness: entry interface from the deorbit burn, the ground's entry-interface planning, JSBSim with the twelve jets as forces, the hand-over to TAEM and landing in the same run |
| `lv/sp_entry_campaign.py` | The twenty entry cases, the summary table and the chapter-16 figures |
| `lv/sp_mission.py` | Step-14 harness: the ground segment (orbit from the launch, pass search, ignition-time solution, uplink) and the 6-DOF return from 15 minutes before the burn to the stop; `--launch` flies the launch first |
| `lv/sp_mission_campaign.py` | The eleven returns, the summary table and the chapter-17 figures |
| `build_cfs.sh` | Fetches cFS v7.0.1 (into `cfs/bundle`, not in the repository) and cmake, builds the spaceplane's cFS executive (chapter 18) |
| `cfs/sp_defs/` | The cFS mission configuration: targets, startup script, OSAL and PSP options |
| `cfs/apps/sp_io/`, `cfs/apps/sp_gnc/` | The cFS applications: the I/O card (with the wire ICD `sp_icd.h` and the bus messages `sp_msgs.h`) and the deorbit and entry flight software |
| `build_pil.sh`, `cfs/pil/`, `cfs/psp/net_leon3_rtems/` | The LEON3 build (RCC, RTEMS 5), the Renode machine script and the run script (private network namespace, no root), the network module (chapter 19) |
| `lv/pil_compare.py` | The LEON3 run against the in-process run: the divergence figure (19.4) |
| `lv/pil_budget.py` | The execution budget from the flight computer's own clock: instructions per cycle on the LEON3, the guidance spike, the planner (19.7) |
| `lv/replay.py` | The replay recorder: wraps the JSBSim object and logs position, attitude, stages, plumes, surfaces and gear at 30 Hz (`--replay` in `fly.py` and `sp_mission.py`; chapter 20) |
| `lv/fg_models.py`, `fg/LaunchSim/` | The FlightGear models of the launcher and the spaceplane, generated from the simulation's geometry, and the generated aircraft package |
| `lv/fg_replay.py` | Streams replay logs to FlightGear (native FDM over UDP), with the runway placed on Woomera's 18/36 |
| `lv/cesium_view.py`, `lv/cesium_view.html` | The CesiumJS viewer: builds a web page from the replay logs (glTF models, time-sampled flights, events) and serves it, with the Cesium ion token handed over at run time only (chapter 21) |
| `lv/ue_export.py` | The models and flights exported for Cesium for Unreal (glTF parts, CSVs with East-South-Up quaternions), kept for an Unreal-capable machine (chapter 21) |
| `lv/waverider.py` | The waverider study: Taylor-Maccoll conical flow, oblique shocks and Prandtl-Meyer expansions; the cone-derived geometry; off-design panel aerodynamics, skin friction, blunt-edge drag and heating; the design search over shapes that fit the fairing (chapter 22) |
| `lv/wr_entry.py` | The entry compared, HL-20 against waverider, as point masses over a rotating Earth: drag-tracking guidance, range control by angle of attack, footprints, the leading-edge radius trade (chapter 22) |
| `docs/waverider_sketches.py` | The figures of chapter 22 |
| `lv/wr_vehicle.py` | The waverider as a vehicle: control surfaces and fins, the panel method with surfaces, sideslip and damping, the vortex lattice with Polhamus vortex lift and ground effect, the table build (cached in `aircraft/waverider/aero.npz`), mass budget, CG and inertias, gear and jets, trim and modes, the JSBSim model and its checks (chapter 23) |
| `aircraft/waverider/waverider.xml` | The waverider's JSBSim model (generated by `lv/wr_vehicle.py`) |
| `docs/wr_vehicle_sketches.py` | The figures of chapter 23 |
| `fsw/wr_alg.c`, `fsw/wr_alg.h` | The waverider's TAEM, approach and landing flight software (C99): guidance, pitch and lateral laws, allocation, ground modes (chapters 24, 25) |
| `lv/wrfsw.py` | Its ctypes binding, the onboard aerodynamic tables (cached) and the vehicle constants it is loaded with |
| `lv/wr_control.py` | The linear analysis: the vehicle linearised with the control law closed around it (poles, margins, steps, the rate-limit check); `--taem` along the TAEM reference |
| `lv/wr_land.py` | One approach and landing in JSBSim with the flight software in the loop (winds, offsets, model errors, actuator limits) |
| `lv/wr_land_campaign.py` | The landing campaign and the figures of chapter 24 |
| `fsw/taem_geo.c`, `fsw/taem_geo.h` | TAEM geometry shared by the HL-20 and the waverider: range to go around the heading-alignment circle, reference look-up, air velocity (chapter 25) |
| `lv/wr_taem.py` | The waverider's TAEM reference (computed on the ground, loaded as I-loads) and one TAEM descent in JSBSim to the stop |
| `lv/wr_taem_campaign.py` | The TAEM campaign and the figures of chapter 25 (`--replot` redraws them from the logged runs) |
| `fsw/wr_ent.c`, `fsw/wr_ent.h` | The waverider's entry flight software (C99): drag-tracking guidance, rate loops about the velocity vector, allocation to jets, elevons, body flap and rudders (chapter 26) |
| `fsw/ent_common.c`, `fsw/ent_common.h` | Entry code shared by the HL-20 and the waverider: jet selection and pulse modulation, frames, the Earth model (chapter 26) |
| `lv/wr_ent.py` | One waverider flight in JSBSim from the entry interface through TAEM and landing to the stop (`--replay`: the viewers' log) |
| `lv/wr_ent_campaign.py`, `lv/wr_ent_figs.py` | The entry campaign and its figures (chapter 26) |
| `lv/wr_ent_control.py` | The linear analysis along the entry: margins loop at a time, Dutch roll, LCDP |
| `lv/wr_ent_reversal.py` | One bank reversal flown four ways: what each part of the allocation is for (26.5) |
| `docs/wr_entry_sketches.py` | The waverider's avionics figures (26.9) |
| `lv/wr_cad.py` | The waverider as a solid model (CadQuery): the outer mould line from the aerodynamic surfaces, its checks against them, `cad/*.step`, the figures of chapter 27 |
| `lv/cad_render.py` | Off-screen VTK renders of the CAD models for the README |
| `lv/wr_layout.py` | The waverider's inside (27.6): inner mould line, unit layouts, fit, clash and CG checks, figures |
| `cad/` | STEP files of the waverider (open in FreeCAD or any CAD tool; millimetres, structural frame) |
| `lv/spcfs.py` | The simulator's side of the cFS link: a drop-in replacement for the in-process flight software (`--cfs`) |
| `lv/sp_chain_plot.py` | The figure of the whole chain from liftoff to the stop (17.5) |
| `fly_j246.py` | Step 1: flies JSBSim's J246 example |
| `docs/` | Images used by this README; `sketches.py` draws the 3D sketches (and, with `--latch CSV`, the isolation-search chart); `structure.py` draws the structure and system figures of 4.6–4.10 and the bending and slosh figures of 4.12; `entry_sketches.py` draws chapter 12's |
| `results/` | Outputs (gitignored) |

This structure follows the autoland project's MIL ("model in the loop") pattern. The flight software is plain C with
no dependency on the simulator, compiled into a library. A Python harness calls it once per control cycle with
sensor data and gets actuator commands back. The same C could later run on an embedded target or in a
hardware-in-the-loop rig unchanged.

---

## 3. Rocket primer: the ideas behind every piece

### 3.1 Orbit is about speed, not height

Reaching 500 km altitude is the easy part. The hard part is going sideways fast enough to keep falling around the
Earth instead of back onto it.
- At 500 km a circular orbit needs **7.61 km/s** of horizontal speed relative to the non-rotating ("inertial")
  frame.
- A rocket that went straight up to 500 km and stopped would just fall back.

So an ascent is shaped like this:
- it climbs steeply at first, to get out of the dense air quickly;
- then it tilts over until, near the end, it thrusts almost horizontally.

### 3.2 The rocket equation, specific impulse, and why rockets have stages

A rocket speeds up by throwing mass backwards. The ideal speed change ("delta-v") is given by the
Tsiolkovsky rocket equation:

    delta_v = ve * ln(m_start / m_end)

- **ve** is the exhaust velocity: how fast the engine throws the propellant.
- **Specific impulse (Isp)** is ve divided by g0 (9.81 m/s²), in seconds. Our stage-2 engine has Isp 343 s, so
  ve = 3364 m/s.
- The logarithm is the problem. To double delta-v you must square the mass ratio.

A single stage carrying all its empty tanks to orbit cannot reach the needed ratio with realistic structures. The
solution is **staging**: drop the big empty stage once it is used up, so the rest no longer has to accelerate it.

| | Mass at ignition | Mass at burnout | Ideal delta-v |
|---|---|---|---|
| Stage 1 | 12.86 t | 3.61 t | ≈ 4.1 km/s (with the vacuum Isp; less near the ground, see 3.3) |
| Stage 2 | 2.66 t | 0.50 t | ≈ 5.6 km/s |
| Kick stage | 0.21 t | 0.20 t | ≈ 0.09 km/s used (0.3 km/s available) |

The ideal total is about 9.8 km/s, against 7.6 km/s of orbital speed. The difference goes into **losses**:
- **Gravity loss:** while the rocket thrusts upward, part of its thrust only holds it up against gravity. This is
  the biggest loss.
- **Drag** through the atmosphere.
- **Steering:** thrust spent in directions other than the velocity.

The pad's own speed also matters. The Earth turns eastward, and at Mahia (39°S) the pad moves 360 m/s east. That is
a free gift for eastward launches. For our nearly polar, slightly westward orbit it is a small penalty of about
60 m/s.

### 3.3 Thrust, back-pressure, and thrust-to-weight

A rocket engine's thrust is lower at sea level than in vacuum. The surrounding air pushes back on the nozzle exit
(ambient pressure × exit area).
- Our stage-1 cluster gives 183 kN at sea level and 200 kN in vacuum.
- The thrust-to-weight ratio at lift-off is about 1.45 (183 kN against a 12.86 t × 9.81 m/s² weight). The rocket
  starts slowly, and that slow start is exactly where gravity losses build up.
- As propellant burns the vehicle gets lighter, so acceleration climbs. At full thrust it would reach 5.6 g at
  stage-1 burnout and 5.2 g at stage-2 burnout. Real launchers throttle back to limit this, and since step 4 ours
  does too (3.10).

### 3.4 The atmosphere: dynamic pressure, max q, and the gravity turn

Aerodynamic forces scale with the **dynamic pressure** `q = ½ ρ v²`, where ρ is the air density.
- On the way up, speed grows while density falls.
- So q rises, peaks, and falls again. The peak is **max q**. At full thrust it would be 35.6 kPa at T+62 s,
  10.9 km altitude, Mach 1.5. Since step 4 the flight software throttles down to hold it near 30 kPa (3.10).

Max q is when the structure is loaded the most. A rocket is a long thin tube that tolerates **axial** load (along
its length) well and **side** load badly. The side load grows with q times the **angle of attack** α (the angle
between the vehicle axis and the oncoming air), so launchers watch the product **α·q**. Ours peaks at 17 deg·kPa.

This is why the ascent through the atmosphere uses a **gravity turn**:
1. The rocket rises vertically for a few seconds.
2. It is tipped over slightly in the direction of the orbit: the "pitch kick", 4° here.
3. From then on it keeps its nose exactly along the airflow (zero angle of attack).

Gravity then bends the trajectory over naturally: the velocity vector droops, and the vehicle follows it. There is no
side load, and the tilt-over comes "for free".

The kick angle is the one knob that sets how fast the trajectory flattens. A sweep (section 8.3) showed:
- 2.5° is too steep: stage 1 burns out at 98 km going up at 44°;
- 4° gives a good balance;
- larger kicks raise max q and α·q.

### 3.5 Stability and thrust-vector control (TVC)

An arrow flies straight because its feathers put the **centre of pressure** (CP, where the aerodynamic force acts)
**behind** the **centre of gravity** (CG). Any wobble then creates a restoring moment.

Electron has no fins. Its CP sits ahead of the CG, so the vehicle is **aerodynamically unstable**: left alone, any
small angle of attack grows. In our model the CP is at 6 m from the nose and the CG starts at 9.6 m.

The rocket is kept straight by **thrust-vector control**:
- the engines swivel on gimbals by a few degrees;
- the thrust then pushes sideways at the tail and creates a turning moment about the CG.

A 1° gimbal deflection on 183 kN at 8.4 m from the CG gives about 27 kN·m of moment. In the reference flight the
gimbal never needs more than 0.75°.

Gimballing only steers pitch and yaw. **Roll** (spin about the long axis) needs something else: we use small
**reaction jets** (thrusters that produce a pure turning moment). When no gimballed engine is firing, reaction jets
also control pitch and yaw. That covers coasts and the kick stage, whose engine is fixed.

### 3.6 Orbits: perigee, apogee, inclination, sun-synchronous

- An orbit is in general an **ellipse**. Its lowest point is the **perigee** and its highest the **apogee**. We
  quote both as altitudes, for example 200 x 500 km. A circular orbit has perigee = apogee.
- **Inclination** is the tilt of the orbit plane against the equator:
  - 0° means it follows the equator;
  - 90° means it crosses the poles;
  - above 90° means it travels slightly westward ("retrograde").
- A **sun-synchronous orbit (SSO)** is a near-polar orbit whose plane turns once per year. It keeps the same angle to
  the Sun all year, which is why Earth-observation satellites use it. At 500 km that needs an inclination of about
  97.4°.

From Mahia, reaching 97.4° means launching almost due south, about 9.5° west of south. The launch direction
("azimuth") follows from spherical trigonometry: `sin(azimuth) = cos(inclination) / cos(latitude)`.

The orbit plane must contain the Earth's centre and the vehicle. Any sideways speed left at the end tilts the orbit.
The guidance therefore also steers out-of-plane ("plane steering", see 5.3).

### 3.7 The kick stage and the transfer orbit

Stage 2 alone cannot reach 500 km circular with useful payload. The vehicle model has about 28 MJ/kg of energy
capability, against about 29 needed.

The cheap way up is a **two-burn transfer**, the same idea as a Hohmann transfer:
1. Stage 2 places the stack at the **perigee** of an ellipse whose **apogee** is at the target altitude: a
   200 x 500 km "transfer orbit".
2. The kick stage, a small third stage with a 150 N engine, separates and **coasts for half an orbit** (44 minutes)
   up to apogee.
3. At apogee it fires once to add the missing ~90 m/s of horizontal speed, which turns the ellipse into a circle.

The real Electron does the same with its Curie kick stage.

The coast is long and the burn is short compared with an orbit, so the burn is **centred on apogee**. It starts half
a burn-time before the apogee passage.

![The mission in 3D](docs/sketch_mission.png)

*The reference mission seen from space, drawn from a flown trajectory. Altitudes are exaggerated six times;
otherwise the ascent would be a smudge on the Earth's surface.*
- *The ascent (solid blue) from Mahia ends at stage-2 cutoff, 200 km up: the perigee of the transfer orbit.*
- *The kick stage coasts half an orbit (dashed) to apogee on the far side of the Earth.*
- *There it burns for two minutes and enters the final 500 km orbit (orange), which crosses near the poles at
  97.4°.*

### 3.8 J2: the Earth is not a sphere

The Earth bulges at the equator (it is about 21 km wider than it is tall). Its gravity therefore differs slightly from
a perfect sphere's. The main term of that difference is called **J2**. JSBSim includes it.

The textbook orbit (perigee, apogee, ellipse) assumes a perfect sphere. With J2, the ellipse computed from the
current position and velocity changes continuously as the satellite moves. That instantaneous ellipse is the
**osculating** orbit.

In a polar orbit at 500 km the osculating apogee swings by ±15 km over half an orbit. That is large enough to matter:
- Our first kick-stage flight aimed the transfer orbit at a 500 km apogee using sphere formulas.
- The vehicle actually arrived 18 km too high.
- The flight software now predicts the coast with J2 on board and adjusts its aim (section 5.3).

Even a "perfect" circular orbit shows J2 ripples of a few km in altitude. Precise mission design therefore uses
**mean** elements, which average the ripples out.

### 3.9 Reference frames

| Frame | Origin and axes | Used for |
|---|---|---|
| Body | Vehicle CG. x forward (nose), y right, z down | Engine angles, reaction-jet moments, rates, accelerometers |
| NED (local) | Below the vehicle on the ellipsoid. North, East, Down, using **geodetic** latitude | JSBSim's attitude angles (roll φ, pitch θ, heading ψ) |
| ECEF | Earth's centre, turning with the Earth. z to the North Pole | Positions on the ground |
| ECI | Earth's centre, not rotating. Coincides with ECEF at t = 0; z to the North Pole | **All guidance**: orbits live here |

The harness converts JSBSim's state into ECI for the flight software:
`C_body→ECI = Rz(earth angle) · C_NED→ECEF(geodetic lat, lon) · C_body→NED(φ, θ, ψ)`.
A frame-consistency check against JSBSim's own ECEF and ECI velocities matched to 1e-9 ft/s.

One consequence shows up in the CSV:
- The atmosphere turns with the Earth. For a westward-tilted orbit the speed relative to the **air** is higher than
  the inertial speed: 7.93 vs 7.87 km/s at stage-2 cutoff.
- On an eastward launch it is the other way round.

---

### 3.10 Throttling, and handing over from stage 1 to stage 2

**Why a liquid engine can throttle.** All three of our stages burn liquid propellants, pumped from tanks into the
combustion chamber. Pump less, and the engine makes proportionally less thrust at about the same specific impulse.
A solid motor, once lit, burns as its grain was cast. Real engines throttle only down to a point, below which
combustion becomes unstable. We ASSUME 50 % for our engines (`thr_min`); the real Rutherford figure isn't published.

**Acceleration cap.** As the tanks drain, the same thrust pushes less mass, so acceleration climbs toward burnout.
Payloads, and the structure carrying them, are specified for a maximum g. The cure is to throttle down so that
thrust ÷ mass stays at the cap (4.5 g here). It costs a little performance: the burn lasts longer, and every second
of burning while climbing is spent partly holding the vehicle up against gravity ("gravity loss"). In our mission
the cost was too small to measure (8.4).

**Max-q throttling (the "throttle bucket").** Through the densest air, many launchers throttle down for a few
seconds so that dynamic pressure, and with it the side load α·q, stays under the structure's limit. Ours does it in
closed loop: it predicts q a few seconds ahead from its rate of change and throttles down by as much as the
prediction exceeds 30 kPa. The bucket lasts from T+45 s to T+64 s and goes down to 86 % throttle.

This has a side effect worth understanding. A slower vehicle in the gravity turn is bent over sooner by gravity, so
the whole trajectory ends up flatter, which is better for orbit energy (the kick-angle sweep in 8.3 showed the same
thing). In our case this left 10 kg more stage-2 propellant. It is not free performance from throttling: flattening
the trajectory with a bigger kick would raise max q, and the limiter gets the flatter path while keeping the load
capped.

**The hand-over between stages.** Stage 1 flies at zero angle of attack (the gravity turn). Stage 2's guidance (PEG,
5.3) computes the best direction for reaching orbit. In our mission that is flatter than the flight path: about 6°
below the velocity at stage-2 ignition. If
stage 2 simply starts guiding, the vehicle must swing over right at ignition, and in step 3 that was a 23° swing.
Launchers avoid this by starting the swing during the last seconds of stage 1. By then the air is so thin that
leaving zero angle of attack costs almost no load: at q = 0.1 kPa, 6° of α is 0.6 deg·kPa, against 17 at max q. Our
flight software does this once q falls below 1 kPa. It asks PEG what it would command for stage 2 (using stage 2's
mass and thrust) and turns toward that, with α limited both by α·q ≤ 5 deg·kPa and by a 1°/s ramp from the start.
Stage 2 then starts within 1° of its first command.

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

![Reaction-jet layout](docs/sketch_rcs_layout.png)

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

![Which jets fire for each axis](docs/sketch_rcs_firing.png)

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

![System schematic](docs/struct_schematic.png)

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

![Avionics block diagram](docs/struct_avionics.png)

*The avionics as blocks. Filled boxes are modelled in launchsim (sensors and flight software from chapter 6,
actuators through the harness). Dashed boxes are not. Flight termination is kept apart from the flight computer on
purpose: it must work when everything else has failed, so it has its own receivers (or, on newer vehicles, its own
navigation, deciding by itself), its own battery and its own wiring.*

### 4.7 The stack, inside out

![The stack, cut away](docs/struct_stack.png)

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

![Stage 1's engine section](docs/struct_engines.png)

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

![Making a metal tank](docs/struct_metal_tank.png)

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

![Laying up a composite barrel](docs/struct_composite.png)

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

![Bending and slosh](docs/struct_flex.png)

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

![Mode shapes and frequencies](docs/struct_modes.png)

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

![Bending filter frequency response](docs/struct_bend_filter.png)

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

---

## 5. The flight software

Files: `fsw/lv_gnc.h` (the interface, documented field by field) and `fsw/lv_gnc.c`. It is C99, has no dynamic
memory, and depends on nothing but `math.h`. It compiles cleanly with `-Wall -Wextra -Werror -pedantic`.

### 5.1 Interface

```c
LV_DefaultParams(&p);                 // fill the parameter block with defaults (overridable)
LV_Init(state, &p, &sensors);         // once, on the pad
LV_Step(state, &p, &sensors, &cmd);   // every control cycle (60 Hz)
```

| Inputs (`LvSensors`) | Outputs (`LvCommands`) |
|---|---|
| Time; inertial position and velocity; attitude matrix (body→ECI); body rates; air-relative velocity in body axes; accelerometer specific force; dynamic pressure; altitude; mass, CG, inertia; engine thrusts; usable propellant left per stage (tank gauging) | Throttle per engine (0–1); gimbal pitch and yaw for stages 1 and 2; reaction-jet moments (roll, pitch, yaw: applied as ideal moments on stage 1 only), and from step 7 the on-time of each of the 16 jets and the pod latch-valve commands; discrete events (release, stage-1 separation, fairing jettison, stage-2 separation); telemetry: mode, commanded direction, attitude error, time to go, guidance coefficients, out-of-plane speed, "PEG propellant-limited" flag, "blending" flag |

For now the "sensors" are the simulator's true values. Mass, CG, inertia and thrust are also truth; a real vehicle
would estimate them. Replacing truth with sensor and navigation models is a planned next step.

### 5.2 The flight sequence (modes)

The software is a state machine. Each mode sets a throttle, a **commanded thrust direction** (a unit vector in ECI),
and events. The attitude controller (5.4) then turns the vehicle toward that direction.

| # | Mode | What happens | Leaves when |
|---|---|---|---|
| 0 | PAD | Stage-1 ignition, held down, pointing straight up | Thrust > 1.1 × weight, then release |
| 1 | VERTICAL | Vertical rise, clears the pad. Throttle law active (5.5) from here to stage-1 burnout | 8 s after release |
| 2 | KICK | Tilts 4° (at 1°/s) toward the launch direction | The velocity vector has followed the tilt |
| 3 | GRAVITY_TURN | Nose along the air-relative velocity (zero α). Below q = 1 kPa, blends toward stage 2's first command (5.3) | Stage-1 thrust falls below 5 % of its full-throttle peak (propellant out) |
| 4 | STAGING | Holds attitude; stage 1 separates after 1 s; stage 2 ignites after 3 s | Stage-2 ignition |
| 5 | PEG | Closed-loop guidance to the target (5.3). Acceleration cap (5.5). Fairing jettison above 110 km | Target orbital energy reached; or the propellant reserve reached (target out of reach); or 5 s past the predicted cutoff (backstop); or propellant out |
| 6 | SEP2 | Stage-2 cutoff; kick stage separates after 1 s | Separation (only with a kick stage; otherwise straight to ORBIT) |
| 7 | COAST | Half an orbit on reaction jets, nose along the local horizontal. Pre-aligns on the burn direction during the last 60 s | Time of ignition = apogee time − half the burn time |
| 8 | CIRC | Kick-stage burn, steered toward circular velocity | Speed still to gain < 0.1 m/s, or overshoot, or propellant out |
| 9 | ORBIT | Engines off, attitude hold | — |

The launch direction for the kick uses the **ground-track** azimuth, not the inertial one. The pad is already moving
east at 360 m/s, so the direction to push in relative to the ground differs slightly from the desired inertial
direction.

### 5.3 Guidance: where to point

**Gravity turn (stage 1).** Point along the air-relative velocity: it needs no computation beyond the frame change.
This is open loop with respect to the target orbit. Stage 1 doesn't know where it is going; it just flies a
structurally benign path. All the targeting happens on stage 2.

**Blend toward stage 2 (end of stage 1).** Below q = 1 kPa (`q_blend`; about 57 km and T+135 s), each second the
software runs the stage-2 guidance below (PEG) as if stage 2 were already burning: from the current state, with
stage 2's ignition mass (`m2_ign`, 2662 kg) and vacuum thrust (`thrust2`, 25.8 kN). It then turns the commanded
direction from the velocity toward that answer by an angle limited to the smaller of:
- `aq_blend / q`: an α·q limit of 5 deg·kPa (5° at 1 kPa, 50° at 0.1 kPa);
- `blend_rate × (time since the blend began)`: a 1°/s ramp, so the blend starts gently.

The angle of attack therefore moves smoothly, by ±6° at most, while q is tiny. Stage 2 inherits both an attitude
close to its first command and the PEG solution itself, as the starting guess for its first iteration.

One limitation: the prediction ignores the stage-1 burn still to come. Early in the blend it asks for a slightly
steeper attitude (α up to +6°), and later for a flatter one (−6° at burnout), so the blend swings through zero.
Predicting the state at stage-1 burnout first would remove the swing.

**PEG (stage 2): Powered Explicit Guidance.** This is the family of algorithms used from the Space Shuttle onwards.
The idea:

- *Steering law.* The radial (up/down) share of the thrust direction varies linearly in time,
  `f_r(t) = A + B·t + C(t)`. The term C(t) cancels gravity minus the centrifugal effect of the horizontal speed. This
  "linear tangent" form is close to the optimal (minimum-propellant) steering for a burn in a vacuum.
- *Targets.* At cutoff the stack must be at the target radius r_T, with zero vertical speed, at the target
  horizontal speed v_T.
  - With a kick stage, r_T is the transfer-orbit perigee (200 km) and v_T is the perigee speed of the 200 x 500 km
    ellipse.
  - Without one, both describe the circular orbit.
- *Solution.* Given the current state, the acceleration and the exhaust velocity, the rocket equation gives
  closed-form integrals of thrust over the remaining burn. Two linear equations then yield A and B: one for "vertical
  speed zero at cutoff", one for "radius r_T at cutoff".
- *Time to go.* The remaining burn time T comes from the angular momentum still to be gained
  (`r_T·v_T − r·v_t`), converted into a delta-v and then into a burn time with the rocket equation. A, B and T are
  iterated together.
- *Closed loop.* The solution is recomputed every second from the current state. Any error so far (thrust
  dispersion, trajectory deviation) is corrected automatically. During the last 8 s the coefficients are frozen,
  because the equations become ill-conditioned as T → 0.

**PEG with an acceleration cap.** The burn integrals above assume constant thrust, so acceleration grows as
`a(t) = v_e / (τ − t)`, where `τ = v_e / a` is the time it would take to burn the whole current mass. With the 4.5 g
cap, the burn has two phases instead:
1. full thrust, until acceleration reaches the cap at `T1 = τ (1 − a / a_max)`;
2. constant acceleration `a_max`, the throttle easing back as the mass drops.

The integrals `b_n = ∫ a(t) tⁿ dt` (n = 0, 1, 2) are summed over the two phases, both of which have closed forms.
The linear equations for A and B keep the same form: `c0 = b0·T − b1`, `c1 = b1·T − b2`. The time to go now comes
from solving the steering-loss condition `∫ a (f_t + f_t'·t + f_t''·t²) dt = Δh / r̄` for T by Newton iteration. Its
derivative with respect to T is just the integrand at T, so the iteration is cheap. Without a cap (`g_max = 0`) all
of this reduces exactly to the constant-thrust formulas. This is how the Space Shuttle's PEG handled its 3-g
phase.

**Propellant guard.** The flight software reads the stage-2 propellant left (tank gauging). It converts the
propellant above a 10 kg reserve (`prop_reserve`) into the velocity it can still give:
`Δv_avail = v_e ln(m / (m − m_p))`. This value doesn't depend on the throttle profile. If the target needs more than
that:
- PEG raises the "propellant-limited" flag;
- it keeps steering with the burn time the target needs, so the trajectory keeps its nominal shape;
- the burn ends when the propellant reaches the reserve, short on speed.

The alternative is to clamp the burn time to the propellant and still demand the target radius and zero vertical
speed in that shorter time. It was tried first, and it fails badly: it pitches the vehicle 40° below the flight
path (section 9).

**Energy cutoff.** Stage 2 cuts off when the specific orbital energy `v²/2 − μ/r` reaches the target orbit's (the
transfer orbit's, with a kick stage), anticipating half a control cycle. Energy only grows while the engine pushes
forward, and unlike a predicted cutoff time it stays right when the throttle changes. The predicted time remains as
a backstop: cutoff no later than 5 s after it.

**Plane steering.** PEG works in the plane of the target orbit. Each cycle, the flight software redefines that
plane as "through the current position with the target inclination". The orbit's orientation around the Earth's axis
(its RAAN) is left free, which is normal for an SSO launch at a chosen time.

An out-of-plane thrust share `f_n = −v_n / (a · t_go)` (limited to 30 %) removes any sideways speed by cutoff. At the
pad, the Earth's rotation gives an out-of-plane speed of ~90 m/s.

**J2 apogee correction (kick-stage missions).** Every PEG cycle, the software:
1. estimates the insertion state: target perigee, ahead along the plane by the distance still to fly;
2. propagates it on board with J2 gravity (RK4 integration with 10 s steps; about 300 steps, trivial for a CPU)
   until the vertical speed turns negative, which is the apogee actually reached;
3. moves its aim point by the miss and rebuilds v_T.

In the reference mission the aim converges to a sphere-formula apogee of 487 km, which J2 then brings to 500 km.

**Coast timing.** From the current state the software computes the time to apogee, using Kepler's equation for the
osculating ellipse. From the speed change needed there (circular speed minus apogee speed) it computes the burn time
with the rocket equation. Ignition is at apogee time minus half the burn time.

**Circularization: velocity-to-be-gained steering.** The kick stage thrusts along
`v_g = (circular speed at the current radius, along the local horizontal) − (current velocity)`. As the burn
proceeds, v_g shrinks and turns. The vehicle follows it, and cutoff comes when |v_g| < 0.1 m/s.

It is simple and robust:
- if the burn starts slightly before apogee, the remaining climb rate is part of v_g and gets cancelled too;
- near the end the direction of v_g becomes noisy, so the last 0.2 m/s are flown on a held attitude.

### 5.4 Attitude control: how to point

The attitude controller receives the commanded thrust direction d and makes the body x-axis (the nose) point along
it.

1. **Error.** The rotation vector from the nose to d is converted into body axes. Its y and z components are the
   pitch and yaw errors.
2. **Rate command.** `ω_cmd = (ωn / 2ζ) · error`, limited to 5°/s on TVC and 2°/s on reaction jets. This "rate
   limited PD" means large errors produce a steady slew rather than a violent one.
3. **Acceleration and moment.** `α_cmd = 2ζωn · (ω_cmd − ω)`, then `M = I · α_cmd`, using the current inertia. The
   loop natural frequency is ωn = 2.5 rad/s on TVC (0.5 rad/s on jets), and the damping ζ = 0.8.
4. **Actuator allocation.**
   - *TVC* (stage 1 or 2 burning): the engine must produce M = −T · l · sin(δ). Here T is the thrust and l the
     distance from the CG to the gimbal, which shrinks as propellant drains. Solve for the gimbal angle δ and clip it
     to ±6°.
   - *Reaction jets* (coasts, kick stage): apply M directly, clipped to ±50 N·m.
   - *Roll* always uses the jets. They keep the body y-axis aligned with the orbit-plane normal, so the vehicle does
     not spin.

Because the gains are expressed as a natural frequency and the moment is computed from the actual inertia, thrust
and lever arm, the same loop works from lift-off to kick stage. This is "scheduling" on the vehicle's own physical
parameters, with no gain tables.

The aerodynamic instability (3.5) acts as a disturbance that the TVC loop rejects.

While stage 1 steers, the pitch and yaw moment commands go through the **bending filter** (4.12) before they become
gimbal angles, so the loop doesn't feed the bending modes that the gyros pick up.

### 5.5 Throttle control

One function serves stages 1 and 2. Each control cycle it takes the lowest of three throttle values and clips the
result to `[thr_min, 1]` = [0.5, 1]:
- **1**: full thrust;
- **the acceleration cap**: `g_max · g0 · m / T_full`. The full-throttle thrust `T_full` is estimated as the sensed
  thrust divided by the previous throttle command, so the engine's real (nonlinear) throttle response is followed
  without a model;
- **the max-q limiter** (stage 1 only): `1 − k · (q_pred − q_max) / q_max`, with `q_pred = q + q̇ · t_lead`. The
  rate q̇ is a 0.5 s filtered difference. With k = 8 and t_lead = 3 s, the throttle comes down before q arrives
  instead of after.

  Being proportional, the limiter settles slightly above its set point: 30.4 kPa for a 30 kPa limit. A gain of 4
  gave 30.9 kPa, and a 5 s lead 30.7 kPa.

Stage 1's burnout detection ("thrust below 5 % of its peak") compares against the full-throttle peak, so a
throttled engine isn't mistaken for an empty one.

### 5.6 Parameters

All are in `LvParams` (see `lv_gnc.h`). Override any of them from the command line with `--set name=value`.

| Parameter | Default | Meaning |
|---|---|---|
| `target_alt` | 500 km | Final circular altitude (`--alt`) |
| `insert_peri` | 200 km | Transfer-orbit perigee; the kick stage is used when it is below target_alt (`--peri`) |
| `target_incl` | 97.4° | Inclination (`--incl`) |
| `southward` | 1 | Launch toward the south (1) or north (0) |
| `kick_t`, `kick_deg`, `kick_rate` | 8 s, 4°, 1°/s | Pitch kick: delay after release, angle, rate |
| `wn`, `zeta`, `rate_max` | 2.5 rad/s, 0.8, 5°/s | TVC attitude loop |
| `wn_rcs`, `rate_max_rcs`, `rcs_max_py` | 0.5 rad/s, 2°/s, 50 N·m | Reaction-jet pitch and yaw loop |
| `wn_roll`, `rcs_max` | 1 rad/s, 50 N·m | Roll loop |
| `gimbal_max` | 6° | Gimbal travel |
| `fairing_alt`, `fairing_qbar` | 110 km, 50 Pa | Fairing jettison conditions |
| `sep_delay`, `ign_delay` | 1 s, 3 s | After a cutoff: separation, next ignition |
| `peg_cycle`, `peg_freeze` | 1 s, 8 s | PEG update interval; stop updating below this time to go |
| `fn_max` | 0.3 | Maximum out-of-plane thrust share |
| `kick_thrust`, `circ_tol` | 150 N, 0.1 m/s | Kick-stage thrust (for the timing); circularization cutoff |
| `ve[3]`, `x_eng[2]` | Isp × g0; 18 m, 5.8 m | Exhaust velocities; gimbal positions |
| `g_max` | 4.5 g | Acceleration cap, stages 1 and 2 (0 disables it) |
| `q_max`, `q_lead`, `q_gain` | 30 kPa, 3 s, 8 | Max-q limiter: limit (0 disables it), prediction time, gain |
| `thr_min` | 0.5 | Lowest throttle (ASSUMED) |
| `prop_reserve` | 10 kg | Stage-2 propellant the guidance leaves unburnt |
| `m2_ign`, `thrust2` | 2662 kg, 25.8 kN | Stage-2 ignition mass and vacuum thrust, for the blend's prediction |
| `q_blend`, `aq_blend`, `blend_rate` | 1 kPa, 5 deg·kPa, 1°/s | Blend: start below this q; α·q limit; ramp rate (`q_blend = 0` disables it) |
| `bend_filt` | 1 | Bending filter sections on stage 1's pitch and yaw commands (4.12), bits: 1 low-pass, 2 notch on mode 1, 4 notch on mode 2; 0 disables it |
| `bend_fc`, `bend_zeta` | 9 Hz, 0.7 | Low-pass corner and damping |
| `bend_zz`, `bend_zp` | 0.1, 0.5 | Notch zero damping (depth) and pole damping (width) |
| `bend_tab_m[8]`, `bend_tab_f[8]`, `bend_tab_f2[8]` | from `lv/flex.py` | Mission data for the notches: predicted mode-1 and mode-2 frequency [Hz] against stage-1 propellant [kg] |

---

## 6. Avionics: sensors, navigation, FDIR and reaction jets

Up to step 4, the flight software read the simulator's true position, velocity and attitude. A real launcher has
no such thing. It knows where it is only through its sensors, and everything it does (guidance, control,
sequencing) runs on an *estimate*. Step 5 replaces truth with a realistic avionics chain. The aim is a didactic
sandbox: each unit behaves as a real one does, and the flight software does what real flight software must do with
it.

### 6.1 Inertial navigation in one page

An **inertial measurement unit (IMU)** has three gyros and three accelerometers, fixed to the vehicle
("strapdown").
- **Gyros** measure the rotation rate relative to inertial space. Integrating them keeps track of attitude.
- **Accelerometers** measure **specific force**: everything that pushes on the vehicle (thrust, drag, the pad's
  reaction), but *not* gravity. An accelerometer in free fall reads zero; one standing on the pad reads +1 g
  upward. So the navigation adds gravity from a model, then integrates twice: specific force + gravity →
  velocity → position.

Each step amplifies the sensors' errors:
- A **gyro bias** of 0.01°/h (navigation grade) tilts the computed attitude by 0.003° in 20 minutes.
- An **accelerometer bias** of 30 µg (about 0.0003 m/s²) is 0.8 m/s of velocity error after 45 minutes.
- An **attitude error** φ turns into a velocity error while thrusting, at the rate `f × φ`. At 4 g, 0.01° of
  misalignment is 0.007 m/s² of acceleration pushed in the wrong direction.

**Alignment on the pad.** Before lift-off the navigation needs an initial attitude.
- *Tilt* comes from the accelerometers, which see gravity's direction (to about bias ÷ g, 30 µrad).
- *Azimuth* (which way is north) comes from **gyrocompassing**: the gyros sense the Earth's rotation, whose
  horizontal component points north. Its accuracy is limited to gyro bias ÷ (Earth rate × cos latitude). At Mahia,
  that is 0.05° for a navigation-grade gyro. A cheaper "tactical" gyro (1°/h) can't gyrocompass at all, and the
  azimuth then comes from an optical transfer on the pad (theodolite to a mirror on the IMU).

**Why azimuth matters to a launcher.** An azimuth error rotates the whole computed frame about the vertical. The
vehicle then steers the orbit plane by that angle, and the inclination is off by about the same amount. 0.05° is
already 50 times our inclination accuracy with perfect navigation.

### 6.2 Stellar-inertial navigation

A **star tracker** is a camera that matches the star pattern it sees against a catalogue. It returns its own
attitude relative to the stars (the J2000 frame), to a few arcseconds, with no drift. It cannot tell position or
velocity.

The trick that made it attractive for submarine-launched ballistic missiles, the SR-71 and launchers: during the
boost, the attitude error and the velocity error it causes grow *together* (`f × φ`). A navigation filter that
models this keeps track of how they are correlated. When the first star fix arrives after the boost, it measures
the attitude error, and through the correlation the filter also corrects much of the velocity error that the
misalignment caused. A missile launched from a submarine, whose initial azimuth is poor, recovers most of its
accuracy this way.

In our launcher:
- the tracker sits under the fairing, so the first fix comes at fairing jettison (T+184 s, 110 km);
- from then on it locks the attitude, including the pad azimuth error and the gyro drift;
- through the correlation, it trims the velocity error from the stage-1 boost.

**Is this how real launchers navigate?** Partly, and it is worth being clear about where launchsim sits.
- *Where stellar-inertial guidance really lives.* The classic user is the submarine-launched ballistic missile:
  a submarine knows its launch position and heading only roughly, so the missile corrects its navigation with a
  star sighting once it is above the atmosphere. The star sensor sits on the guidance system in the upper part of
  the missile, protected by the nose shroud during the boost, and takes its sightings after the shroud is gone.
  Some solid-propellant satellite launchers derived from missiles inherited that guidance. So do some upper stages
  and space tugs that coast for hours between burns, where a star fix resets the gyros' drift cheaply.
- *Where launchsim's tracker sits.* On the kick stage, under the fairing, with the first fix after fairing
  jettison: the same arrangement as the missile's. The kick stage is the part that reaches orbit and makes the
  long coast, and the fairing protects the optics during the climb through the atmosphere. Another arrangement
  seen on real designs is a tracker on a stage's outer wall behind a door that is ejected once the air is thin.
  For navigation the effect is the same: no fixes until the cover is gone.
- *What most orbital launchers do instead.* An IMU corrected by a satellite-navigation (GNSS) receiver, as on
  Electron, Falcon 9 and most modern vehicles. GNSS measures position and velocity, which a star tracker cannot,
  so it also removes the orbit-energy error that star fixes leave behind (section 8.5). Stellar-inertial matters
  where GNSS cannot be relied on: military use, jamming, or independence from another nation's satellites.
- *Why launchsim uses it anyway.* It is the richer teaching case. It shows the attitude/velocity correlation of
  the boost, time-tagged fixes, frames (J2000, precession, nutation), mounting knowledge and blinding by the Sun
  and the Earth. A realistic Electron-class set would be IMU + GNSS, with a tracker optional. Adding a GNSS
  receiver model is listed in section 10.

These remarks come from general knowledge of published launcher and missile designs, not from a survey of
specific vehicles; treat the examples as indicative.

### 6.3 The architecture as modelled

```
   devices (harness, lv/fly.py)        flight computer (C, fsw/), every 1/60 s frame
  ┌───────────────────────┐ counts  ┌───────────────┐ body Δθ, Δv ┌────────────┐ r, v, attitude, ┌──────────┐ throttle
  │ IMU (case frame)      ├────────►│ sensor        ├────────────►│ navigation ├───────────────►│ guidance,├──► gimbals
  │ star tracker (J2000)  ├────────►│ processing    ├────────────►│ (lv_nav)   │ rates, accel.   │ control, │   jets
  └───────────────────────┘ quat +  │ (lv_sp)       │ body att. + └────────────┘                 │ sequence │   events
                            status, │ mission data: │ time tag                                   │ (lv_gnc) │
                            time tag│ mountings,    │                                            └──────────┘
                                    │ pulse weights,│
                                    │ launch epoch  │
                                    └───────────────┘
```

![Avionics bay](docs/sketch_avionics.png)

*The avionics bay, in the kick stage: the part of the vehicle that reaches orbit, which is where navigation has
to live. It shows the redundant set of step 6 (6.9). Three IMUs (blue) sit side by side on one plate, each drawn with its own case axes: x along the nose,
y and z opposite to the body's. Two star trackers (orange) look out from under the fairing: A along
body −z, B along body +y. Until the fairing is dropped at 110 km, they see nothing.*

Real units do not deliver "the attitude" or "the acceleration" in vehicle axes:
- **The IMU** sends *pulse counts* (Δθ, Δv per frame), in its own **case frame**. Ours is mounted upside down on its
  shelf (case y, z = body −y, −z). The flight software turns counts into physical units with the pulse weights and
  applies the nominal mounting from the **mission data load**: the vehicle-specific constants loaded before flight.
- **The star tracker** sends the attitude of *its own* frame relative to J2000, as a quaternion. It comes with a
  **time tag**: the moment of the exposure, 0.1 s before the message arrives (integration plus image processing).
  It also sends a **status**: valid, or why not (no stars seen with the fairing on, Sun or Earth in the field of
  view, rates too high to track).
- **Frames.** The flight software navigates in its own inertial frame: the Earth-fixed frame frozen at T0 (the same
  as JSBSim's). To use a J2000 attitude it needs the rotation from J2000 to that frame at T0: precession since 2000
  (0.38° by 2027), nutation (17″ main term) and the Earth's rotation angle (sidereal time). These come from the
  launch epoch in the mission data. Leaving precession out would put a 0.38° error into every fix.
- **Mounting knowledge.** Each unit's true mounting differs from its nominal by what the ground alignment couldn't
  measure: 20″ per axis here. The filter cannot separate that from its own error, so it is told about it (6.6).

### 6.4 The units

**IMU** (`IMU` in `lv/fly.py`; 1σ values, drawn once per flight with `--seed`):

| | Navigation grade (default) | Tactical grade (`--imu tactical`) |
|---|---|---|
| Typical technology | Ring-laser or fibre-optic gyros, launcher class | Small fibre-optic or MEMS unit |
| Gyro bias | 0.01°/h | 1°/h |
| Angle random walk | 0.003°/√h | 0.1°/√h |
| Gyro scale factor | 5 ppm | 100 ppm |
| Accelerometer bias | 30 µg | 300 µg |
| Velocity random walk | 0.01 m/s/√h | 0.05 m/s/√h |
| Accelerometer scale factor | 50 ppm | 300 ppm |
| Pad alignment: tilt / azimuth | 30 µrad / 0.9 mrad (gyrocompassing) | 300 µrad / 1.7 mrad (optical transfer) |
| Pulse weights | 1″, 0.5 mm/s | same |

How the harness makes the IMU's output:
1. **The true increments come from the motion itself:** the inertial velocity change minus gravity, rotated into
   body axes, which is exactly what an accelerometer senses. JSBSim's force sum leaves out the hold-down reaction,
   which would make a pad accelerometer read zero.
2. They are turned into the case frame through the *true* mounting.
3. The errors are added: biases and scale factors, plus white noise every frame.
4. The result is quantized into pulses. The fraction of a pulse carries over to the next frame, as in a real pulse
   counter, so no velocity is lost to rounding.

**Star tracker:**

| Item | Value |
|---|---|
| Accuracy (1σ) | 5″ across the boresight, 35″ about it (a camera sees roll about its axis worse) |
| Output | Every 0.2 s; quaternion tracker → J2000; exposure 0.1 s before delivery |
| Mounting | Two trackers (step 6). A: boresight along body −z, the zenith side of the vehicle in the coast, which keeps the Earth out of view. B: along body +y, the orbit-normal side, so that the Sun or the Earth rarely blinds both. Their messages are staggered by 0.1 s |
| Exclusions | Fairing on; Sun within 30° of the boresight; Earth's limb within 15°; body rate above 2°/s |

![Tracker exclusions](docs/sketch_trackers.png)

*The sky as seen from the vehicle in the coast, drawn as a sphere of directions. The vehicle flies nose along the
velocity with body z at the Earth. From 480 km the Earth fills a disc 68° in radius around nadir (dark grey), and
the 15° limb margin (dashed) keeps the trackers off its bright edge. Tracker A looks at the zenith and tracker B
at the orbit normal. Each has a 20° field of view (orange). A tracker gives no fix while its field of view
touches the Sun's 30° exclusion (aqua) or the Earth's margin. In the reference flight, B is blinded by the Earth
for about 12 minutes in all; A never is.*

### 6.5 Sensor processing (`fsw/lv_sp.c`)

Every frame:
- `SP_Imu`: check the status bit; pulses × pulse weight; case → body with the nominal mounting.
- `SP_Star`: check the status; quaternion → matrix; J2000 → launch frame (the rotation `W`, computed once at
  initialization by `SP_FrameJ2000` from the launch epoch); tracker → body with the nominal mounting. The result is
  the body attitude the tracker implies, at the exposure time.

### 6.6 Navigation (`fsw/lv_nav.c`)

**Strapdown propagation** (each 1/60 s frame):
1. Subtract the estimated gyro and accelerometer biases from the increments.
2. Update the attitude quaternion with the rotation Δθ.
3. Rotate Δv into the inertial frame with the mid-frame attitude.
4. Add gravity (J2 model, at the mid-frame position).
5. Integrate velocity and position (trapezoid).

**The filter** is an error-state Kalman filter with 15 states:

| States | Meaning |
|---|---|
| δr, δv (6) | Position and velocity error, inertial |
| φ (3) | Attitude error, inertial (`C_est = (I − [φ×]) C_true`) |
| δb_g, δb_a (6) | Gyro and accelerometer bias errors, body |

Error dynamics:
- `δṙ = δv`;
- `δv̇ = G δr + [f×] φ − C δb_a`, where G is the gravity gradient;
- `φ̇ = C δb_g`;
- biases constant (with a small random walk).

The `[f×] φ` term is the stellar-inertial coupling of 6.2. The covariance is propagated every frame with a
second-order transition matrix.

**Process noise** (how fast the filter's uncertainty grows):
- angle and velocity random walk, from the IMU grade;
- a **rotation-dependent attitude noise**: 20″ per radian of rotation. This stands for the IMU's residual
  misalignment and scale-factor error, which turn every rotation of the vehicle (the 70° pitch-over, above all)
  into attitude error.

**Star-tracker update:**
- *Residual:* the difference between the estimated attitude *at the fix's time tag* and the measured one. A 64-frame
  attitude history makes the time-tag lookup possible.
- *Noise model:* 5″ across the boresight and 35″ about it, plus the 20″ mounting knowledge.
- *Correction:* the Kalman gain spreads the correction over all 15 states, then the estimate is corrected. The
  Joseph form keeps the covariance positive.

**Consistency check and re-acquisition:**
- *Gating:* each fix's normalized residual is checked against a chi-square gate of 25 (3 degrees of freedom).
  Outliers are rejected.
- *The trap:* if the filter is over-confident about its own attitude, it rejects every good fix for ever.
- *Recovery:* when FDIR decides that the navigation, not the tracker, is wrong (6.11), it orders a
  **re-acquisition**: the attitude uncertainty is reset to the residual, the attitude correlations are cut, and the
  fix is used. The count is reported. In step 5, with one tracker, the decision was simply "25 rejections in a
  row"; with two trackers FDIR can do better.

**Coast mode.** In unpowered flight (the 44-minute coast and after orbit insertion), the navigation stops
integrating the accelerometers and propagates on gravity alone. Free fall reads zero, so the only thing the
accelerometers would add is their bias, 0.8 m/s over the coast for navigation grade. Real launchers do the same,
switching on the flight phase or on an acceleration threshold.

### 6.7 What guidance now sees, and what is still truth

`LV_Step` runs sensor processing and navigation, then builds a **navigated sensor set** for guidance and control:
- position, velocity, attitude;
- body rates and specific force (bias-compensated);
- air-relative velocity, assuming no wind (velocity minus the Earth's rotation);
- altitude, from the estimated position.

Still truth, and the next candidates for models:
- dynamic pressure, which a launcher computes from navigation and an atmosphere model;
- mass, CG and inertia, which it estimates from the thrust model and measured acceleration;
- thrust;
- the propellant gauge.

Two places needed real-world robustness once guidance ran on sensor data instead of truth:
- **"Thrust OK" before closed-loop guidance.** At stage-2 ignition, the attitude is held until the filtered measured
  acceleration has settled at 95 % of the expected value (3 s timeout).
- **Filtered acceleration for PEG.** PEG plans with a 0.1 s filtered acceleration and re-plans every 0.1 s for the
  first 2 s.

Section 9 tells why.

### 6.8 Running it

    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar                  # IMU + star tracker (navigation-grade IMU)
    PYTHONPATH=.pylib python3 lv/fly.py --nav inertial                 # IMU only
    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar --imu tactical --seed 3
    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar --set nav_coast=0 nav_nutation=0   # see what each does

| Option / parameter | Default | Meaning |
|---|---|---|
| `--nav` | truth | `truth` (steps 1–4), `inertial` (IMU only), `stellar` (IMU + star tracker) |
| `--imu` | nav | IMU grade (6.4); also sets the filter's model of it |
| `--seed` | 1 | The draw of unit errors, alignment errors, mountings and noise |
| `--utc` | 2027-03-20T22:00:00Z | Launch time: the Sun direction and the J2000 → launch-frame rotation |
| `C_bc`, `C_bt` | IMU upside down; tracker boresight −z | Nominal mountings (mission data) |
| `imu_lsb_th`, `imu_lsb_dv` | 1″, 0.5 mm/s | Pulse weights (mission data) |
| `jd0`, `nav_nutation` | from `--utc`, 1 | Launch epoch; include the main nutation term |
| `nav_sig_mis`, `st_sig_mount` | 20″, 20″ | Rotation-dependent attitude noise; tracker mounting knowledge |
| `st_period`, `st_gate`, `st_rej_max` | 0.2 s, 25, 25 | Fix interval used; chi-square gate; consecutive rejections before re-acquisition |
| `nav_coast` | 1 | Coast mode |

The printed report adds a navigation block: fixes used and rejected, re-acquisitions, the tracker's messages by
status, and the navigation error (estimate − truth) at stage-1 cutoff, stage-2 cutoff, kick ignition and orbit.


### 6.9 Redundancy and FDIR: why and how

A launcher has no second chance: a sensor that fails during the ten minutes of ascent must not lose the mission.
Avionics designers answer with **redundancy** (more than one of each critical unit) and **FDIR**: *fault
detection, isolation and recovery*, the flight-software logic that notices a fault, works out which unit has it,
and carries on without it.

The vocabulary:
- **Detection:** something is wrong. Checks on each message (status, range, a frozen output), and comparisons
  between units that should agree.
- **Isolation:** *which* unit is wrong. Two units that disagree show that one has failed, but not which one. Three
  can vote: the odd one out is isolated. This is why inertial systems for launchers come in threes (or in fours,
  with skewed axes).
- **Recovery** (or reconfiguration): carry on with what is left, and tell the rest of the software (the navigation
  filter's bias estimate belonged to the old set of units).
- **Hard and soft faults.** A hard fault is large and sudden (a dead unit, an output stuck, a big bias jump) and is
  easy to see in a short time. A soft fault is small or slow (a bias shift of a few degrees per hour, a drift).
  It hides in the units' normal differences, and needs a long look to see. Below some size a fault cannot be told
  from normal error at all; the system must then be good enough to fly with it.
- **Thresholds** trade missed faults against false alarms. They are set from the *healthy* differences between
  units (mounting errors, scale factors, biases, noise), with margin.
- **Persistence:** a test must fail several times in a row before acting, so that one glitch does not isolate a
  good unit.
- **Event log:** every decision goes into telemetry with its time, unit and value. After a flight, this is how
  engineers reconstruct what the software saw and why it acted.

### 6.10 The redundant set and fault injection

Fitted by default (`--imus`, `--trackers` change it):
- **three IMUs** of the same grade, side by side on one plate (no lever arm between them), each with its own errors
  and its own mounting error;
- **two star trackers**, A and B (6.4).

Faults are injected per unit from the command line, at a time, with a size:

    --fault UNIT:KIND@T[=VALUE]       e.g.  --fault imu1:bias_g@200=50   --fault st0:bad@600=0.2

| Kind | Unit | What happens | Value |
|---|---|---|---|
| `dead` | IMU, tracker | IMU: status "invalid"; tracker: no messages | |
| `stuck` | IMU | Repeats its last message for ever, status valid | |
| `zero` | IMU | Outputs zero pulses, status valid | |
| `bias_g` | IMU | Gyro bias step on all axes | deg/h |
| `bias_a` | IMU | Accelerometer bias step on all axes | mg |
| `drift_g` | IMU | Gyro bias growing linearly | deg/h per s |
| `noise` | IMU | Noise multiplied | × |
| `stale` | tracker | Repeats its last message (same time tag) | |
| `bad` | tracker | Attitude off by a fixed rotation (a bad star match, a corrupted catalogue) | deg |
| `tag` | tracker | Time tag late (a clock fault) | s |

### 6.11 The FDIR logic (`fsw/lv_fdir.c`)

Each frame, between sensor processing and navigation:

```
 IMU 0..2 ─► sensor processing ─► message checks ─► cross-channel vote ─► selection ─► navigation
                                  (status, range,   (short + long window,  (median of 3,     ▲  │ residual
                                   frozen output)    median reference)      mean of 2)        │  ▼
 tracker A,B ─► sensor processing ─► message checks ─────────────────────────────────► gated fix ─► verdict:
                                     (status, stale tag, age)                                    isolate tracker
                                                                                                 or re-acquire
```

**IMU checks.**
- *Message:* status bit; range (a rate above 1 rad/s or a specific force above 150 m/s² is not a launcher);
  frozen output (identical non-zero pulse counts for 2 s). An invalid message is skipped; one invalid for 0.5 s
  isolates the unit.
- *Cross-channel vote:* each unit's increments, in body axes, are summed over a window and compared with the
  median of the healthy units. A unit off by more than the threshold in two windows in a row is isolated. Two
  windows run side by side:

| Window | Navigation grade: gyro / accelerometer | Tactical grade | Catches |
|---|---|---|---|
| Short, 0.5 s | 5e-5 rad (a 20°/h difference) / 0.02 m/s (4 mg) | 1.5e-4 rad / 0.05 m/s | Hard faults, within a second |
| Long, 10 s | 2e-4 rad (4°/h) / 0.15 m/s (1.5 mg) | 6e-4 rad / 0.5 m/s | Soft faults, within half a minute |

  The healthy differences set those numbers: two 20″ mounting errors acting on a 10 s window's rotation (up to
  0.5 rad) and velocity gain (450 m/s at 4.5 g), plus scale-factor and bias differences.
- *Selection:* with three healthy units, the **median** of the three, component by component ("mid-value
  select"). A failed unit cannot pull the output, even in the second before it is isolated. With two units, their
  mean.
- *Two units left:* a disagreement is detected but cannot be isolated. FDIR declares the configuration
  **degraded**. It tells navigation to treat the blended gyro and accelerometer bias as unknown and wandering
  (bias uncertainty reopened to the detection threshold, bias random walk × 100). The star fixes then estimate
  the fault's effect: the trackers become the arbiter.
- *Recovery:* after an isolation, navigation reopens its bias uncertainty (the blend changed) and carries on.

**Tracker checks.**
- *Message:* status (a "no fix" status is not a fault: fairing, Sun, Earth or rate); a stale message (time tag not
  advancing, or older than 0.5 s) is rejected, and a tracker that stays stale is isolated.
- *After navigation's gate:* 25 rejections in a row of one tracker call for a verdict. The test is
  **tracker-to-tracker**, and does not depend on navigation. Each fix's residual is "navigation minus tracker". If
  navigation is wrong, both trackers see the *same* residual. If one tracker is wrong, their residuals *differ*:

| Situation | Verdict |
|---|---|
| The other tracker's recent residual agrees (within 200″) | Navigation is wrong: re-acquire the attitude |
| The residuals differ | The tracker with the larger residual is faulty: isolate it |
| The other tracker is silent (blinded by the Sun or the Earth) | Suspect: keep rejecting this tracker and wait for a second opinion (at most 30 min), coasting on the gyros |
| No other healthy tracker | Re-acquire |

  The last line is the **single-string risk**: one tracker cannot tell its own fault from a navigation fault, and
  a bad tracker then drags the navigation with it (8.6 shows it).

### 6.12 Running it

    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar --fault imu1:bias_g@100=100
    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar --fault imu0:dead@100 --fault imu1:bias_g@200=100
    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar --trackers 1 --fault st0:bad@600=0.2

The report adds the FDIR block: healthy units at the end, and the event log (time, event, unit, value):

| Event | Meaning |
|---|---|
| `IMU_INVALID`, `IMU_STUCK` | Message checks isolated the unit |
| `IMU_ISOLATED`, `IMU_SOFT` | Short-window or long-window vote isolated the unit (value: deviation ÷ threshold) |
| `IMU_DISAGREE`, `NAV_DEGRADED` | Two units left, and they disagree |
| `NAV_RECONFIG` | Navigation told the IMU set changed (value: units left) |
| `ST_STALE`, `ST_SUSPECT`, `ST_ISOLATED` | Tracker stale, under suspicion, isolated |
| `ST_XCHECK` | Tracker-to-tracker check (value: residual difference, arcsec) |
| `NAV_REACQ` | Attitude re-acquired from a tracker |

The trajectory CSV adds `imu_ok`, `st_ok` (healthy units, bit k = unit k) and `imu_used`. The navigation block of
the report lists each tracker's messages by status.

| Parameter | Default | Meaning |
|---|---|---|
| `n_imu`, `n_st` | 3, 2 | Units fitted (also `--imus`, `--trackers`) |
| `fd_win` | 30, 600 frames | Short and long vote windows |
| `fd_thr_g`, `fd_thr_a` | see 6.11 | Vote thresholds (the harness sets the tactical ones with `--imu tactical`) |
| `fd_persist`, `fd_stuck_n` | 2, 120 | Windows over threshold before isolation; identical frames for "frozen" |
| `fd_rate_max`, `fd_acc_max` | 1 rad/s, 150 m/s² | Range check |
| `st_age_max`, `st_rej_max` | 0.5 s, 25 | Oldest usable fix; rejections before a verdict |
| `st_xgate`, `st_hold` | 200″, 1800 s | Tracker-to-tracker agreement; longest wait for a second opinion (try 60 s: 8.6) |

### 6.13 Reaction jets as an avionics subsystem (`fsw/lv_rcs.c`)

Attitude control (5.4) works out a moment: so many N·m about roll, pitch and yaw. Until step 6 the harness applied
that moment directly. A real vehicle can't: it has valves that are either open or shut, in fixed places. Turning
the moment into valve commands is a subsystem of its own, and a classic piece of launcher and spacecraft avionics:

```
attitude control ──moment──► jet selection ──duty per jet──► pulse modulator ──on-times──► valve drivers ──► jets
     (5.4)                    which jets,                     on/off pulses,                (16 + 8 latch    (harness:
                              how hard                        ≥ 10 ms each                   valves)          JSBSim forces)
                                  ▲                                                                              │
                                  └───────── jet FDIR: the impulse commanded vs the rate change the gyros saw ◄───┘
```

**Which jets are active.** Stage 1 keeps the ideal roll moment. From the staging gap until stage-2 separation, set
A flies (staging gap, roll during the stage-2 burn, the separation second). From then on, set B (coast, kick burn,
orbit). Set A leaves with stage 2: the harness stops applying its forces at separation.

**Jet selection.** Each jet's moment per newton follows from its position and direction (mission data, the tables
in 4.5) and the CG of the moment. The flight software reads the CG from the vehicle's mass-properties model; in
launchsim, JSBSim's, as with the gimbal (5.1). Selection then asks: which jets, each on for what fraction of the
frame, give the demanded moment? It is a small non-negative least-squares problem. Every subset of up to four
available jets is solved; subsets needing a negative duty (a jet "pulling") are discarded; the best match wins. The
cost also counts the net force, weighted by 0.1 m, so a couple (pure moment) beats a pair that pushes the stage
sideways. Among equals, fewer jets win. If a jet would need more than 100 %, every duty is scaled down together, so
the moment keeps its direction. Many flight systems use a fixed **jet-select table** instead: for each sign
combination of roll, pitch and yaw demand, which jets fire. A table is simpler to verify. The solver adapts by
itself to the CG moving and to jets taken out by FDIR; a table needs a version for every failure case.

**Pulse modulation.** The frame is 16.7 ms (60 Hz). A valve can't usefully open for less than 10 ms (`jet_tmin`):
below that the thrust never builds up, and the impulse is unrepeatable. Each jet has an accumulator. Every frame
the wanted on-time (duty × frame) is added. Once the accumulator reaches 10 ms, the jet fires for what it holds (up
to the whole frame), and the rest carries over. With no demand, a leftover fades by 20 % per frame. A small demand
becomes sparse 10 ms pulses (pulse-frequency modulation); a large one, long or continuous firing (pulse-width
modulation). The average impulse is what attitude control asked for. Attitude hold in the coast becomes a limit
cycle of small pulses, the effect sized in 4.5.

**The jets as hardware** (harness, class `Jets`). Each jet's real thrust differs from its nominal by a random 3 %
(1σ, drawn once per flight); the flight software assumes nominal. The impulse of each 120 Hz plant step is exact: a
10 ms pulse is full thrust for the first 8.3 ms step and 20 % thrust for the second. Each pod of two jets sits
behind a latch valve the flight software can close. Faults: a valve stuck open (fires all the time, whatever is
commanded) or failed closed (never fires). The harness counts impulse and pulses per set, and converts the impulse to
propellant mass with assumed specific impulses of 70 s (cold nitrogen, set A) and 220 s (hydrazine, set B).

**What it changes for navigation.** In the coast, navigation ignores the accelerometers (6.6): in free fall they
read only their noise and bias. But jets push the stage. A pitch pair pushes 10 N on 210 kg; over a coast of
corrections that adds up to centimetres per second. So frames whose IMU data contains a jet pulse are integrated,
and the rest still skipped.

### 6.14 Jet FDIR: finding a jet that misbehaves

A failed jet is dangerous in two ways. One **stuck open** pushes all the time: the stage turns, the remaining jets
fight it, and the propellant drains. Without FDIR, a stuck-open stage-2 jet burns 10.5 kg of cold gas in the
remaining 230 s of the stage-2 burn (8.7); the budget is a fraction of a kilogram. One **failed closed** quietly
removes control authority, which matters when the stage has to turn. The one cure for a stuck valve is the
**latch valve** upstream of the pod: closing it also takes out the pod's healthy jet. The layout keeps every axis
controllable with any one pod closed.

The physics behind detection: over a short window, the change in the stage's angular momentum equals the moments
that acted on it. If the jets are the only significant moment, the gyros can check the jets.

**Method 1, the kick stage (coast, kick burn, orbit).** Nothing else turns the stage: gravity gradient is about
10⁻⁴ N·m; the kick engine's misalignment about 0.6 N·m. Every 0.5 s window the flight software computes
- the momentum change measured: `ΔH = I · (ω_end − ω_start)`, from the navigated (bias-corrected) gyro rates;
- the momentum change expected: `Σ t_j · F_j · m_j`, the commanded on-times times thrust times each jet's moment per
  newton;
- the residual between them.

Each jet's moment points in its own direction (the 4.5 table: eight different directions), so the residual's
direction says which jet:
- *stuck open:* a residual above 2 N·m (a stuck 5 N jet makes about 6.7) pointing within about 25° of one jet's
  moment. The latch valve of its pod closes; both jets of the pod leave selection.
- *failed closed:* the jet was asked for impulse and the residual takes at least 60 % of it back, in the opposite
  direction. The jet leaves selection.

A verdict needs two windows in a row (1 s). The rates are small (2°/s at most), so the gyroscopic term ω × Iω is
negligible.

![Jet signatures in moment space](docs/sketch_jet_signatures.png)

*Each kick-stage jet's moment direction, its "signature" (unit length; J1–J8 as in 4.5, `jetB1`–`jetB8` in the
software). They lie in two planes: J1–J4 turn in roll and pitch, J5–J8 in roll and yaw. Any two are at least 53°
apart, so a 26° acceptance cone (aqua, around J1) names one jet without ambiguity. The orange residual, what the
gyros saw minus what the jets were told to do, falls in J1's cone: J1 is stuck open.*

**Method 2, stage 2 during its burn.** Here the gimbal makes most of the pitch and yaw moment. The flight software
knows that moment only roughly, through the thrust, the lever arm and the gimbal's lag, so pitch and yaw residuals
say little: method 1 there raises false alarms (9). Roll is clean: a single engine makes no roll moment. A roll
residual alone can't name the jet, though. It only says "one of the jets that push this way is stuck open". In
this layout there are four such jets, and each sits in a different pod. Real systems handle exactly this with a
**latch-valve isolation search**:

```
roll residual > 2 N·m for 1 s ──► candidates: the 4 jets whose roll moment has the residual's sign (one per pod)
       │
       ▼
close the first candidate's pod ──► skip one window (the valve change disturbs it) ──► residual still there?
       ▲                                                                                │           │
       │                                                                              yes          no
       └──────────────────────── reopen it, close the next candidate's pod ◄───────────┘           │
                                                                                                    ▼
                                                    found: the pod stays closed (JET_OPEN, RCS_LATCH)
                                                    all four tried and still there: RCS_NOTFOUND, all reopened
```

Each test takes about 1 s, so the worst case is four seconds. Meanwhile the attitude loop keeps flying on whatever
jets are open.

![Latch-valve isolation search](docs/chart_latch_search.png)

*Jet A6 sticks open at T+300 s, in the stage-2 burn. Attitude control fights it at once: the roll moment it
demands saturates near −11 N·m, the most the remaining jets can give against the stuck one. The roll rate still
reaches 2.2°/s. After 0.7 s of persistent residual, the search closes pod 0 (A6's roll sign points to four jets,
one per pod), then pod 1: the residual stays, so each is reopened. Closing pod 2 clears it. A6 is found 3.8 s after
the fault, and the stage settles back in limit-cycle steps. The attitude error never exceeds 0.2°.*

**What is not covered.**
- *Set A failed closed in the burn:* roll keeps going on the other pairs (8.7).
- *Set A in the 3 s staging gap:* too short to decide.
- *Stage-1 roll:* still the ideal moment.
- *A jet whose thrust is merely low or high:* it reads as a small residual, absorbed by the attitude loop.

### 6.15 Running it

    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar --fault jetB1:open@1000       # kick-stage jet stuck open in the coast
    PYTHONPATH=.pylib python3 lv/fly.py --nav stellar --fault jetA6:open@300        # stage-2 jet stuck open: the latch search
    PYTHONPATH=.pylib python3 lv/fly.py --set rcs_ideal=1                           # the ideal moments of steps 1-6

Jets are named `jetA1`…`jetA8` (stage 2) and `jetB1`…`jetB8` (kick stage), numbered as in the 4.5 table. Kinds:
`open` (stuck open) and `closed` (failed closed). The report adds a jet line: impulse, pulses and propellant per set,
then any jets out of selection and closed latches. New events:

| Event | Meaning |
|---|---|
| `JET_OPEN` | Jet stuck open (unit: jet 0–15, A1 = 0, B1 = 8; value: residual, N·m) |
| `JET_CLOSED` | Jet failed closed (value: residual, N·m) |
| `RCS_LATCH` | Pod latch valve closed for good (unit: pod 0–7; value: the jet that caused it) |
| `RCS_TEST` | Isolation search: pod closed to test it (value: roll residual, N·m) |
| `RCS_NOTFOUND` | Isolation search: no candidate pod cleared the residual |

The trajectory CSV's `rcs_*` columns now hold the moment attitude control asked for. New columns: `jets_on` (jets
firing in the frame), `jet_ok` (jets available, bit j) and `jet_latch` (closed latches, bit = pod).

| Parameter | Default | Meaning |
|---|---|---|
| `rcs_ideal` | 0 | 1: ideal moments throughout (steps 1–6) |
| `jet_pos`, `jet_dir`, `jet_F` | 4.5 | Jet positions (structural frame), push directions (body), thrusts |
| `jet_tmin` | 10 ms | Minimum on-time |
| `rcs_wf` | 0.1 m | Weight of the net force in selection |
| `fd_jet`, `fd_jet_win`, `fd_jet_persist`, `fd_jet_thr` | 1, 30 frames, 2, 2 N·m | Jet FDIR on; window; windows to a verdict; stuck-open threshold |

---

## 7. The simulation harness

File: `lv/fly.py` (with `lv/fsw.py` for the binding).

**Loop.** JSBSim integrates at 120 Hz. Every second step (60 Hz) the harness does the following:
1. builds the sensor structure from JSBSim's state (converting feet, pounds and slugs to SI, and NED angles to the
   ECI attitude matrix; the propellant gauge sums each stage's fuel and oxidizer tanks). With `--nav inertial` or
   `stellar` it also produces the raw IMU and star-tracker messages (class `Devices`, chapter 6). The IMU's true
   increments are accumulated over every 120 Hz plant step;
2. calls `LV_Step`;
3. applies the commands:
   - throttles;
   - gimbal angles through the actuator model;
   - reaction jets: on stage 1 the ideal moments; afterwards each jet's force for this plant step, from its
     commanded on-time, its own thrust, its pod's latch valve and any injected fault (class `Jets`, 6.13);
   - discrete events, by zeroing point masses and tanks, or releasing the hold-down.

**Binding.** The C structures are mirrored as ctypes structures. At load time their sizes are compared with
`LV_*Size()` functions exported by the library. A mismatch, for example after editing the header without updating
Python, stops the run instead of silently corrupting data.

**Stop.** The run ends at ground impact, at `--tmax`, or `--coast` seconds after the final burn.

**Outputs** in `--out`:
- `trajectory.csv`: every 0.5 s, SI units (km, m/s, kPa, deg, N·m, kg, kN). Columns:

| Column | Meaning |
|---|---|
| `t_s`, `mode` | Time since ignition; flight mode number (5.2) |
| `alt_km` | Altitude above the WGS84 ellipsoid (geodetic) |
| `r_alt_km` | Distance from the Earth's centre minus 6378.137 km: the "altitude" orbits are quoted in |
| `downrange_km` | Great-circle distance from the pad (it folds back after half a revolution) |
| `v_inertial_mps`, `v_air_mps`, `mach`, `qbar_kpa` | Speeds, Mach, dynamic pressure |
| `alpha_deg`, `beta_deg`, `theta_deg` | Angle of attack, sideslip, pitch attitude above the local horizontal |
| `att_err_deg` | Angle between the nose and the commanded direction |
| `gimbal_pitch_deg`, `gimbal_yaw_deg` | Actual gimbal angles of the burning stage-1 or stage-2 engine |
| `rcs_roll_nm`, `rcs_pitch_nm`, `rcs_yaw_nm` | Reaction-jet moment demanded by attitude control (the jets' pulses deliver it on average) |
| `roll_rate_dps`, `mass_kg`, `thrust_kn`, `accel_g` | Roll rate, mass, total thrust, total specific force |
| `tgo_s` | Time to go: PEG cutoff, kick ignition (during the coast), or burn end (during the kick burn) |
| `vn_mps` | Out-of-plane inertial speed |
| `perigee_km`, `apogee_km`, `sma_alt_km`, `incl_deg` | Osculating orbit (sphere formulas, altitudes above 6378.137 km) |
| `throttle` | Throttle command of the burning stage-1 or stage-2 engine |
| `blend`, `peg_limited` | 1 while stage 1 blends toward stage 2's command; 1 while PEG finds the target out of reach |
| `nav_pos_err_m`, `nav_vel_err_mps`, `nav_att_err_deg` | Navigation error, estimate − truth (empty with `--nav truth`) |
| `nav_sig_pos_m`, `nav_sig_vel_mps`, `nav_sig_att_deg` | The filter's own 1σ for the same (RSS of three axes): compare with the actual errors to judge its consistency |
| `st_status`, `nav_fixes` | Star-tracker message status on the frames one arrived (−1: no message), fixes used so far |

- `summary.txt`: events, final orbit, propellant left, max q.
- The printed report adds: peak acceleration, lowest throttle, the attitude error over the first 20 s of stage-2
  guidance (the hand-over transient), and the propellant-limited warning when the flag is still set at cutoff.
- `lv/plot.py <folder>` → `overview.png` (the figure at the top of this README).
- `docs/sketches.py [trajectory.csv]` → the 3D sketches in `docs/` (vehicle and avionics bay, mission in space,
  tracker exclusions). The mission sketch is drawn from the trajectory given (default `results/electron`).

---

## 8. Results of the reference mission

### 8.1 Timeline

Defaults: 500 km, 97.4°, from Mahia. About 40 s of computing (90 s with `--coast 5800`).

| T+ (s) | Event | Altitude | Inertial speed | Notes |
|---|---|---|---|---|
| 0 | Ignition, release | 0 | 361 m/s | The pad's own speed from the Earth's rotation |
| 8 | Pitch kick starts | 0.3 km | | |
| 16 | Gravity turn | 0.7 km | 369 m/s | 83 m/s relative to the air |
| 45–64 | Max-q throttle bucket | 5.5–11.5 km | | Down to 86 % throttle at T+54 s |
| 60 | Max q, 30.4 kPa | 10.0 km | | α·q 17 deg·kPa at most (35.6 kPa at T+62 s without the limiter) |
| 135 | Blend toward stage 2 begins | 57 km | 2.00 km/s | q = 1 kPa |
| 138–154 | Acceleration cap, 4.5 g | 60–77 km | | Throttle from 100 % down to 80 % |
| 154 | Stage-1 cutoff | 77 km | 2.75 km/s | Pitch 19°, 106 km downrange |
| 155 / 157 | Stage-1 separation / stage-2 ignition | 81 km | | Within 1° of the first PEG command |
| 184 | Fairing jettison | 110 km | | |
| 422–432 | Acceleration cap, 4.5 g | | | Throttle down to 87 % |
| 432 | Stage-2 cutoff | 213 km geodetic (200 km radius) | 7.86 km/s | Transfer orbit 200 x 487 km (aimed low for J2), 45.5 kg propellant left, 1294 km downrange |
| 433 | Kick-stage separation, coast | | | 44 min |
| 3076–3202 | Kick burn, 126 s | ≈513 km geodetic | 7.52 → 7.61 km/s | 6 kg of 20 kg propellant used |
| 3202 | Orbit | | | **497.9 x 503.1 km, 97.393°** |

The geodetic altitude in the plot (≈213 km at stage-2 cutoff) is higher than the orbit altitude (200 km). At about
50°S the ellipsoid surface lies ~13 km closer to the Earth's centre than the equatorial radius used for orbit
altitudes.

### 8.2 Accuracy

- **Inclination:** 97.393° against 97.40° (0.007°).
- **Orbit shape:** right after the burn the osculating orbit is 497.9 x 503.1 km (eccentricity 0.0004).
- **Over the following orbit** (`--coast 5800`): the altitude (radius − 6378 km) ranges 502.7–518.0 km, and the
  osculating semi-major axis 495.6–514.5 km, **mean 505.0 km**.
  - The ripple is J2 acting on a circular polar orbit, not eccentricity left by the guidance.
  - The ~5 km offset of the mean comes from circularizing the osculating orbit. Targeting mean elements would remove
    it.
- **Control:**
  - gimbal under 0.35° throughout (0.75° in step 3, mostly the PEG-start slew);
  - attitude error under 1° in steady flight, 1.7° at most during the blend;
  - stage 2 starts within 1° of its command (step 3: a 23° step, flown over ~5 s at 5°/s). Since step 5 the
    "thrust OK" hold (6.7) adds about 0.3 s of attitude hold at ignition, and the figure is 1.6–1.9°;
  - a 4.6° step at kick ignition (unchanged: the coast's pre-alignment, 5.2).

### 8.3 Earlier results that shaped the design

| Run | Result | Lesson |
|---|---|---|
| Stage 2 straight to 500 km, payload 250 kg, kick 2.5° | Propellant ran out; perigee deep inside the Earth | The vehicle cannot do 500 km without a kick stage (energy: needs ~29 MJ/kg, has ~28) |
| Kick angle sweep 2.5–7° (500 km) | Stage-1 cutoff from 98 km/44° (2.5°) to 52 km/11° (7°); max q 33 → 42 kPa | Flatter is better for orbit energy but costs structural load. 4° chosen |
| 250 km circular, no kick stage | 248.6 x 250.7 km, 97.394°, 7 kg left (payload 250 kg) | First closed-loop orbit |
| Kick stage without the J2 correction | Circular at 518 km | J2 shifts the apogee by ~18 km over the coast. Hence the on-board prediction |
| 250 km, no kick stage, current vehicle (`--peri 0`) | 249.3 x 251.1 km, 42 kg left | Still works; more margin, as the payload is lighter |

### 8.4 Step 4: what each change did

Each run is the reference mission with one feature or a combination switched on (`--set`). "Propellant left" is
stage 2's at separation: the performance margin.

| Run | Max q | Peak acceleration | Attitude error at stage-2 start | Stage-2 propellant left | Final orbit |
|---|---|---|---|---|---|
| Step 3 behaviour (`g_max=0 q_max=0 q_blend=0`) | 35.6 kPa | 5.64 g | 23.2° | 35.9 kg | 499.9 x 502.9 km |
| Acceleration cap only | 35.6 kPa | 4.50 g | 22.2° | 35.9 kg | 500.2 x 503.1 km |
| Max-q limiter only | 30.9 kPa | 5.64 g | 7.7° | 45.7 kg | 500.2 x 503.2 km |
| Blend only | 35.6 kPa | 5.64 g | 0.3° | 40.5 kg | 498.6 x 501.5 km |
| **All (defaults)** | **30.4 kPa** | **4.50 g** | **1.0°** | **45.5 kg** | **497.9 x 503.1 km** |

The max-q and blend runs above used the earlier limiter gain of 4 and no blend ramp. The defaults row is the final
setting.

Reading the table:
- **The acceleration cap costs nothing measurable here.** The cap engages only in the last ~15 s of each stage, where
  the vehicle is fast and nearly horizontal, so the extra burn time costs little against gravity.
- **The max-q limiter leaves 10 kg *more* propellant.** As explained in 3.10, it makes the gravity turn flatter.
  That is also why stage 2's first command is closer to the stage-1 attitude (7.7° instead of 23°).
- **The blend saves about 5 kg** and removes the hand-over transient. A slew at ignition spends thrust in directions
  that don't help.
- The final orbits differ by 1–2 km. That is the scatter of the kick-stage circularization (osculating elements
  plus J2), not the ascent.

**An impossible target** (`--alt 500 --peri 0`: stage 2 straight to 500 km circular without the kick stage):

| | Step 3 | Step 4 |
|---|---|---|
| Stage-2 guidance | Burn-time estimate collapses; attitude errors over 100°; the vehicle pitches tens of degrees off the flight path | Flag raised from the first cycle; nominal-shaped steering; attitude under 6.5° |
| Cutoff | Erratic | At the 10 kg reserve |
| Result | Suborbital | Suborbital (605 km apogee): the honest answer, flown sanely |

The same check on a feasible direct insertion (`--alt 250 --peri 0`) gives 247.7 x 250.3 km with 42 kg left.

---

### 8.5 Step 5: navigation accuracy

A campaign of 20 flights, with step 5's single IMU and single tracker (since step 6, `--imus 1 --trackers 1`):
two IMU grades × {IMU only, IMU + star tracker} × 5 random draws (`--seed 1..5`: unit
errors, alignment, mountings, noise). The reference mission throughout, coast mode on. "Inclination error" is
against the 97.393° that the same guidance reaches on truth. The navigation errors are estimate − truth.

| | Nav-grade, IMU only | Nav-grade, + star tracker | Tactical, IMU only | Tactical, + star tracker |
|---|---|---|---|---|
| Attitude error at stage-2 cutoff, mean / worst | 95″ / 163″ | 29″ / 65″ | 737″ / 1193″ | 34″ / 58″ |
| Velocity error at stage-2 cutoff | 3.8 / 6.0 m/s | 1.5 / 2.5 m/s | 19 / 32 m/s | 4.4 / 7.4 m/s |
| Position error at stage-2 cutoff | 0.7 / 1.1 km | 0.3 / 0.4 km | 2.8 / 4.6 km | 1.0 / 1.5 km |
| **Inclination error** | 0.019° / 0.033° | **0.004° / 0.007°** | 0.064° / 0.105° | **0.007° / 0.010°** |
| Transfer-orbit apogee (aim 487 km) | 481.8–488.9 km | 481.4–487.1 km | 472.0–502.6 km | 460.2–500.7 km |
| Final orbit, perigee / apogee range | 496.6–500.7 / 500.1–504.3 km | 496.7–498.6 / 500.2–503.4 km | 468.8–503.3 / 501.9–518.1 km | 474.7–503.4 / 497.8–516.4 km |

No fix was rejected in any flight, and no re-acquisition was needed. Each stellar flight used about 15 400 fixes.

What the table teaches:
- **The star tracker fixes the attitude, and with it the orbit plane.** Inclination error falls 5× with the
  navigation-grade IMU and 9× with the tactical one. With star fixes, the cheap IMU reaches a better plane than the
  expensive one alone. The pad azimuth error (0.05–0.1°) is removed at the first fix, and so is the gyro drift.
- **The attitude floor is the mounting knowledge, not the tracker.** Stellar attitude errors are 30–60″, not the
  tracker's 5″. The filter converges to the tracker's view of the body, and that view is off by the tracker's
  20″-per-axis mounting error. On real vehicles this is why the tracker and the IMU share a rigid, carefully
  aligned bracket.
- **It also trims the velocity error, through the boost correlation:** from 3.8 to 1.5 m/s for navigation grade,
  and 19 to 4.4 m/s for tactical. What remains is mostly accelerometer error (bias, and scale factor × the
  7.5 km/s gained), which star fixes cannot observe.
- **So stellar-inertial does not fix the orbit's energy.** With the tactical IMU, the transfer-orbit apogee still
  scatters by ±20 km and the final orbit by ±25 km. Fixing that needs a position and velocity measurement: GNSS
  on today's launchers, or a much better accelerometer.
- **Coasting magnifies velocity errors into position errors.** At kick ignition, 44 minutes later, the position
  error is 7–15 km (navigation grade) even with coast mode on. That is mostly *along-track*: the vehicle is a little
  ahead of or behind where the navigation thinks, on almost the same orbit. Kepler's laws turn a small velocity
  error into a growing phase error. Orbit-shape errors matter far more for the circularization, and they stay
  small, as the final orbits show.

With one draw, coast mode made a large difference (seed 1, stellar):

| | Kick-ignition navigation error |
|---|---|
| Accelerometers integrated through the coast (`nav_coast=0`) | 1751 m, 2.46 m/s |
| Coast mode (default) | 271 m, 0.26 m/s |

### 8.6 Step 6: the fault campaign

Each flight is the reference mission (stellar navigation, navigation-grade IMUs, seed 1) with one or two faults
injected. IMU faults start at T+100 s, in the middle of the stage-1 boost, where an IMU fault hurts most. Tracker
faults start at T+600 s, in the coast.

| Fault (`--fault`) | FDIR events | Nav error at kick ignition | Final orbit, inclination |
|---|---|---|---|
| None (reference) | none | 326 m, 0.42 m/s | 499.2 × 501.5 km, 97.391° |
| IMU 1 dead (`imu1:dead@100`) | `IMU_INVALID` at T+100.5 s | 993 m, 1.21 m/s | 499.5 × 501.3 km, 97.391° |
| IMU 1 stuck (`stuck`) | `IMU_ISOLATED` at T+101.0 s (vote) | 1235 m, 1.50 m/s | 499.7 × 501.4 km, 97.391° |
| IMU 1 outputs zero (`zero`) | `IMU_ISOLATED` at T+101.0 s | 1336 m, 1.62 m/s | 499.7 × 501.3 km, 97.391° |
| Gyro bias +100°/h (`bias_g=100`) | `IMU_ISOLATED` at T+101.0 s | 1096 m, 1.33 m/s | 499.5 × 501.3 km, 97.391° |
| Gyro bias +10°/h (`bias_g=10`) | `IMU_SOFT` at T+120 s (long window) | 981 m, 1.20 m/s | 499.5 × 501.3 km, 97.391° |
| Gyro bias +2°/h (`bias_g=2`) | none: below both thresholds | 352 m, 0.49 m/s | 499.2 × 501.4 km, 97.391° |
| Gyro drift 0.2°/h per s (`drift_g=0.2`) | `IMU_SOFT` at T+130 s | 911 m, 1.12 m/s | 499.4 × 501.3 km, 97.391° |
| Accelerometer bias 10 mg (`bias_a=10`) | `IMU_ISOLATED` at T+101.0 s | 1116 m, 1.35 m/s | 499.5 × 501.3 km, 97.392° |
| Accelerometer bias 1 mg (`bias_a=1`) | `IMU_SOFT` at T+180 s | 2131 m, 2.45 m/s | 499.8 × 501.5 km, 97.392° |
| Noise × 30 (`noise=30`) | `IMU_ISOLATED` at T+302 s | 502 m, 0.53 m/s | 499.2 × 501.4 km, 97.392° |
| IMU 0 dead, then IMU 1 gyro +100°/h at T+200 s | `IMU_INVALID`; `IMU_DISAGREE` + `NAV_DEGRADED` at T+201 s | 5515 m, 5.79 m/s | 499.6 × 504.1 km, 97.388° |
| Tracker A stale (`st0:stale@600`) | `ST_STALE`, `ST_ISOLATED` at T+605 s | 350 m, 0.46 m/s | 499.2 × 501.5 km, 97.391° |
| Tracker A off by 0.2° (`st0:bad@600=0.2`) | `ST_SUSPECT` at T+605 s (B blinded); `ST_XCHECK`, `ST_ISOLATED` A at T+927 s | 338 m, 0.43 m/s | 499.2 × 501.5 km, 97.391° |
| Same, `--set st_hold=60` | `NAV_REACQ` from A at T+665 s; `ST_XCHECK` isolates **B** at T+875 s | 997 m, attitude **0.20°** off | 499.3 × 501.6 km, 97.391° |
| One tracker only, off by 0.2° (`--trackers 1`) | `NAV_REACQ` at T+605 s | 894 m, attitude **0.20°** off | 499.2 × 501.6 km, 97.391° |
| IMU only (`--nav inertial`), no fault | none | 1708 m, 4.23 m/s | 499.5 × 501.0 km, 97.414° |
| IMU only, gyro bias +10°/h | `IMU_SOFT` at T+120 s | 2862 m, 5.24 m/s | 499.8 × 501.0 km, 97.416° |

What the table teaches:
- **Every single IMU fault was handled, and the orbit didn't notice.** Hard faults were isolated within a
  second, soft ones within 20–80 s. Thanks to mid-value selection, the failed unit never reached the navigation,
  even before isolation: the final orbits agree with the reference to 0.6 km and 0.001°. The navigation error at kick ignition grows
  from 0.3 to 1–2 km. That is the price of two IMUs instead of three for the rest of the flight (less averaging),
  and of the bias uncertainty reopened at reconfiguration.
- **The 2°/h fault was never detected, and didn't need to be.** It sits below what the vote can separate from the
  units' normal differences. Mid-value selection kept it out anyway, and the star fixes would have estimated it. A
  fault below the detection threshold must be one the system can fly with: that is how the thresholds are judged.
- **Noise is the hardest fault to see.** Thirty times the noise took 200 s to be voted out, because noise
  averages down over a window while biases add up.
- **Two IMUs left, then a second fault: degraded, not lost.** The disagreement was detected at once but could not
  be pinned on either unit. Navigation treated the blended bias as unknown, and the star fixes estimated it: no fix
  was rejected, and the orbit is 4 km off in apogee instead of being lost. In step 6's first version, without
  degraded mode, the same case rejected 19 972 fixes and re-acquired 389 times.
- **A bad tracker with no second opinion is caught by waiting.** Tracker A failed while B was blinded by the
  Earth. FDIR saw A rejected but had no way to tell "A is wrong" from "navigation is wrong". It kept rejecting A
  and coasted on the gyros for five minutes, until B came back. The tracker-to-tracker check then showed A's
  residual differing from B's, and A was isolated.
- **Impatience turns one fault into two.** With a 60 s wait, FDIR re-acquired its attitude from the bad tracker.
  When B came back, B now disagreed with a navigation that followed A, and the check isolated the *good* tracker.
  The 0.2° error stayed for the rest of the flight. This cascade is a classic FDIR failure mode: a recovery action
  taken on too little evidence corrupts the reference that later decisions use.
- **One tracker is a single string.** With only one, FDIR can't tell a tracker fault from a navigation fault, and
  trusts the tracker. A 0.2° tracker fault becomes a 0.2° navigation error. It happened in the coast, so the orbit
  survived. During a burn it would not.
- **IMU only, a soft fault costs nothing extra.** With three IMUs and no tracker, the 10°/h fault ends at
  97.416° against 97.414° without it. The inclination error itself is the IMU-only accuracy of step 5.

### 8.7 Step 7: the jet campaign

Stellar navigation, three IMUs, two trackers, FDIR on. Each run injects one jet fault (`--fault`). Orbits are read
60 s after kick cutoff (later, J2 makes the osculating perigee swing by several km, the same in every run).

| Case | Fault | Detected | Attitude transient | Jet propellant (A cold gas / B hydrazine) | Orbit |
|---|---|---|---|---|---|
| Nominal | — | No events | — | 0.091 / 0.030 kg | 499.2 × 501.5 km, 97.391° |
| `b1_open` | jetB1 stuck open in the coast, T+1000 s | `JET_OPEN` B1, pod latch closed, after 0.9 s | 1.0°, roll rate 4°/s | 0.091 / 0.081 kg | same |
| `b3_closed` | jetB3 failed closed in the coast, T+1000 s | `JET_CLOSED` B3 at T+3023 s, in the pre-burn slew | none until the slew | 0.091 / 0.036 kg | same |
| `b5_open_circ` | jetB5 stuck open in the kick burn, T+3120 s | `JET_OPEN` B5, latch closed, after 0.8 s | 0.7°, roll rate 4°/s | 0.091 / 0.038 kg | same |
| `a1_open` | jetA1 stuck open in the stage-2 burn, T+200 s | Search: first pod, after 2.1 s | 0.2°, roll rate 2.3°/s | 0.172 / 0.030 kg | same |
| `a6_open` | jetA6 stuck open in the stage-2 burn, T+300 s | Search: third pod, after 3.8 s | 0.2°, roll rate 2.2°/s | 0.250 / 0.030 kg | same |
| `a1_closed` | jetA1 failed closed in the stage-2 burn, T+200 s | Not detected (not covered, 6.14) | 0.1° | 0.086 / 0.030 kg | same |

The nominal flight's navigation errors match step 6's (0.34 km and 0.45 m/s at kick ignition): integrating the
accelerometers in jet frames costs nothing.

What the table teaches:
- **The jets cost little, and the design budget holds.** The whole flight uses 62 N·s from set A and 64 N·s from set
  B, close to the 80 N·s estimated in 4.5 from the ideal moments. The kick set fires 1 100 pulses, nearly all of
  them the coast's limit cycle.
- **A stuck-open jet is loud and quick to find.** It makes several times the detection threshold, so the residual
  names it within a second. The pod's healthy jet goes with it, and the stage flies on three pods. That costs
  propellant: after B1's pod closed, the rest of the coast used 2.7 times as much, because every correction now
  drags along side moments that other jets cancel.
- **A failed-closed jet is quiet until it is needed.** For 2 000 s of coast the other jets did B3's job without
  anyone noticing. The first real demand, the 9° slew before kick ignition, exposed it in 3 s. Real systems test
  for this on purpose, with a short firing check of every jet before the phases that need them.
- **The isolation search trades a few seconds for certainty.** Stage 2's roll residual could only say "one of
  four". Testing pods one at a time found the jet in 1–4 s, while the attitude loop held the stage to 0.2°. Without
  FDIR, the same stuck jet burns 10.5 kg of cold gas fighting itself until stage-2 cutoff: the harness has no tank
  limit, but a real tank would be empty long before.
- **Some faults are accepted, on purpose.** A stage-2 jet that fails closed costs roll authority the other pairs
  have in plenty: undetected, and harmless.

### 8.8 Step 8: bending and slosh

Every run flies the full mission with `--struct both` unless noted (truth navigation unless noted; orbits read 60 s
after kick cutoff). "Nose" and "IMU" are the peak bending deflection at the nose and the peak flex rate the gyros
see; slosh is the peak amplitude of the sloshing mass, S1 LOX / S1 kerosene / S2 LOX / S2 kerosene.

| Case | Stack | Filter | Max gimbal | Nose / IMU | Slosh peaks | Orbit |
|---|---|---|---|---|---|---|
| Rigid, stellar navigation | — | 9 Hz low-pass | 0.32° | — | — | 499.4 × 501.7 km, 97.391° |
| **Flexible, stellar navigation** | EI 1.4·10⁸ | 9 Hz low-pass | 0.32° | 0.3 mm / 0.11°/s | 98 / 104 / 9 / 17 mm | 499.3 × 501.6 km, 97.391° |
| No filter | nominal | none | 1.43° | **9.3 mm / 7.7°/s** | 91 / 135 / 104 / 66 mm | 499.2 × 502.1 km |
| Low-pass, soft stack | EI −25 % (mode 1 at 5.5 Hz) | 9 Hz low-pass | 0.38° | 0.4 mm / 0.12°/s | 87 / 104 / 8 / 15 mm | 499.3 × 502.3 km |
| Low-pass, stiff stack | EI +30 % (7.2 Hz) | 9 Hz low-pass | 0.37° | 0.2 mm / 0.07°/s | 88 / 104 / 8 / 15 mm | 499.4 × 502.3 km |
| Mode-2 notch, soft stack | EI −25 % | notch tuned on the nominal model | 0.80° | **12.2 mm / 9.2°/s** | 78 / 98 / 24 / 14 mm | 499.8 × 502.8 km |
| No slosh damping | nominal | 9 Hz low-pass | 0.37° | 0.3 mm / 0.11°/s | 91 / 109 / 11 / 21 mm | 499.4 × 502.3 km |
| Baffled tanks (ζ 0.03) | nominal | 9 Hz low-pass | 0.37° | 0.3 mm / 0.11°/s | 74 / 81 / 4 / 9 mm | 499.4 × 502.3 km |

Shorter runs (stage 1 only, to T+160 s), to place the filter corner:

| Filter | Result |
|---|---|
| Low-pass 9 Hz or 4 Hz | Stable: nose 0.3 mm |
| Low-pass 2 Hz, rigid vehicle | Stable: the rigid loop alone tolerates its 16° of lag |
| Low-pass 2 Hz, bending only | Stable |
| Low-pass 2 Hz, slosh only | **Slosh unstable**: the gimbal saturates at 6°, 19° attitude error, slosh "amplitudes" of metres |
| Notches on modes 1 and 2 (lift-off tuning), nominal stack | Stable: nose 0.3 mm |
| Notches on modes 1 and 2, soft stack | Unstable: nose 10 mm |

![The bending instability](docs/struct_flex_instability.png)

*The first 25 s without and with the filter (sampled every 4 ms). Without it, the flex rate at the gyros grows from
T+3 s and settles into a limit cycle at about 6°/s within 10 s. With it, nothing is visible at this scale.*

What the tables teach:
- **Bending and slosh barely change the trajectory.** The orbit stays within 0.6 km in every case, and navigation
  is unaffected: stellar navigation used 27 118 star fixes, rejected none, and ended with the same errors as on
  the rigid vehicle (0.32 km and 0.46 m/s at orbit). Their importance is all in the control loop and the
  structure.
- **An unfiltered loop shakes the vehicle.** The second mode, at 19 Hz, entered a limit cycle within 10 s of
  lift-off and stayed in it until about T+90 s, when the mode's rising frequency took it out of reach. Nothing in the trajectory shows it, so it would go unnoticed in
  a rigid-body simulation and appear only in flight, which is why real programmes study it early.
- **The low-pass is robust; the notches are not.** With the stack 25 % softer than predicted, the mode-2 notch alone
  let the mode run (12 mm at the nose), and the mode 1 + mode 2 pair let it reach 10 mm. The 9 Hz low-pass held with
  the stack softer or stiffer. Notches are the right tool once ground vibration tests have measured the
  frequencies, and they keep more phase margin.
- **The filter corner sits in a window.** Above it is bending (6 Hz and up). Below it, a 2 Hz corner put enough lag
  on the 1–2 Hz slosh modes to destabilize them, though not the rigid vehicle. Where that window is narrow (long,
  thin vehicles: low bending frequencies; big tanks: high slosh mass), designers add phase-stabilized notches,
  baffles, or blend rate gyros at two stations, chosen so that a mode's slope cancels between them.
- **Slosh is moderate here, and baffles help.** Peaks of 80–100 mm appear in the last seconds of stage 1 (T+150–153 s),
  when the tanks are nearly empty, most of what is left sloshes, and the throttle changes. Baffles (ζ 0.03) cut them by about 20 % in stage
  1 and by half in stage 2; with no damping at all, they grew only slightly.
- **The linear slosh model has limits.** Above about a third of the tank radius, real slosh breaks into swirl and
  wave breaking. The harness warns when a run goes there; the 2 Hz case went far beyond it, a sign of instability,
  not a prediction of metre-high waves.

## 9. Things that went wrong along the way (and what they teach)

- **The rocket exploded off the pad.** It reached 950 m and 120 kPa two seconds after release, which is impossible.
  - JSBSim's initial altitude refers to the **CG**, not the base. Set to 0.5 ft, it put the pad contacts 8.4 m
    underground.
  - The ground springs then launched the vehicle like a catapult.
  - Fix: compute the initial height from the CG so the contacts start 3 cm above the pad.
- **Geodetic vs geocentric latitude.** Converting JSBSim's local NED frame to ECEF needs **geodetic** latitude (the
  local vertical of the ellipsoid). Geocentric latitude gave 2 ft/s errors, which the frame check caught.
- **Inclination 97.07° instead of 97.40°.** The target plane had been fixed through the pad at T+0. The Earth's
  rotation carries the vehicle sideways out of that plane, so cancelling the velocity alone is not enough.
  Redefining the plane every cycle through the current position fixed it.
- **PEG diverges when the target is impossible** (step 3). When stage 2 lacked the energy, PEG asked for more burn
  time than the propellant allowed, and its solution went wild (attitude errors over 100°). Step 4 added the guard
  (5.3). Building it taught three more lessons:
  - **Don't clamp the burn time.** The first guard limited the burn time to the propellant and still demanded the
    target radius and zero vertical speed. In that shorter time, the only way to meet them is to point the thrust
    far from the flight path: 40° below it. Steering with the time the target needs, and simply stopping at the
    reserve, flies a sensible trajectory that ends short on speed.
  - **A fixed-point iteration can look right and still be wrong.** The first two-phase time-to-go update was a
    plain fixed-point iteration. It converged on the reference mission, where the cap engages only in the last
    15 s. It diverged on a steeper direct insertion (65 s predicted to go for a 280 s burn). Solving the same
    equation by Newton's method fixed it.
  - **Sentinel values meet new code paths.** Stage 2 starts with "last update at t = −10⁹ s" to force an immediate
    re-plan. Once the blend handed over a valid solution, the freeze test ("don't re-plan with less than 8 s to go")
    read that sentinel as "past the freeze". PEG then never re-planned and flew `A + B·(t + 10⁹)`, i.e. saturated
    steering, into the ground. The fix was one condition. It was found by switching features on one at a time:
    only the blend broke the mission.
- **J2 matters for a coast of half an orbit** (section 3.8).
- **FDIR lessons (step 6).**
  - **Mid-value selection must be done on accumulated outputs.** The first version took the median of the three
    IMUs' pulse counts frame by frame. Each unit rounds to whole pulses and carries the fraction to the next frame,
    so only its *running total* is exact. A frame-by-frame median mixes three rounding sequences, and the selected
    output gains a false rotation rate of a few degrees per hour, depending on how fast the vehicle turns. With no
    fault at all, the filter then rejected 3 475 star fixes and re-acquired 41 times. The fix is to take the median of
    each unit's accumulated output, and use the change of that median as the increment.
  - **Averaging lets a failed unit in.** Before that, the three units were averaged. An IMU that dropped to zero
    output fed a third of its error into navigation during the second before it was isolated. The orbit ended at
    496 × 547 km. Mid-value selection keeps one bad unit out from the first frame.
  - **Recovery actions need evidence.** A timed-out wait for a second opinion followed a bad tracker, then
    isolated the good one (8.6). Coasting on the gyros was the safer choice.
  - **A fault you can't isolate still needs a plan.** Two disagreeing IMUs made the filter reject every star fix
    until it was told to treat the blended bias as unknown: the trackers then became the arbiter.
- **Navigation lessons (step 5).** Moving guidance from truth to sensors exposed problems that truth had hidden:
  - **An over-confident filter locks itself out.** The first stellar run rejected all 1078 star fixes. The filter's
    model had no mounting errors and no rotation-dependent attitude noise, so after the pitch-over it believed its
    attitude to 10″ about one axis. Its actual error was 70–100″. Every good fix then looked like an outlier, and
    with gating alone nothing would ever have brought it back. The cure is honest error modelling (6.6), plus the
    re-acquisition hook as a safety net.
  - **Data latency at a discontinuity.** The IMU message carries the *previous* frame's increments. At stage-2
    ignition the thrust appears in one plant step, and JSBSim's multistep integrator overshoots that step by 25 % in
    the first frame's velocity change, which the sensed acceleration inherits. PEG planned on that single frame
    and kept the plan for its one-second cycle: a 10° command error at ignition. Truth sensors had masked both
    effects. The fix is what real flight software does: confirm thrust ("thrust OK") before closing the guidance
    loop, plan with a filtered acceleration, and re-plan fast while it settles.
  - **The accelerometers lie quietly in free fall.** With nothing to measure, they still add their bias, and over
    a 44-minute coast that dominated the navigation error until coast mode was added.
  - **One build-script slip.** A `git checkout` used to undo a temporary debug change also reverted the new source
    files out of `build.sh`. The library then failed to load (`undefined symbol`). The size check between C and
    Python structures catches layout mistakes, not missing files.
- **Step 7 (reaction jets)**
  - **A false alarm that looked like success.** The first stuck-open stage-2 run ended well, with the right pod
    closed. The event log showed why: the isolation happened at T+186 s, 14 s *before* the fault. A one-line hold-off
    after staging (`fdir = fdir && …`) had turned "method 2" into "method 1", and method 1 took the gimbal's
    moment, which it doesn't model, for a stuck jet. The false alarm happened to close the pod that later failed.
    Lessons: check FDIR outcomes against the event *times*, not just the end state; and a residual is only as good
    as the model of everything else that makes a moment.
  - **Osculating orbits drift.** The first jet runs ended 9 km lower in perigee than step 6. They were read 300 s
    after cutoff instead of 60 s, and J2 swings the osculating perigee by several km within an orbit. Compare orbits
    at the same time, or use mean elements.
- **Step 8 (bending and slosh)**
  - **A coupling that ran away.** The first full flight with slosh lost the orbit: stage 2's slosh grew to
    kilometres near cutoff. Each sloshing mass's force had been computed from the vehicle's acceleration of the
    step before. That is harmless while the sloshing mass is small next to the stage. Near cutoff, though, 50 of the
    last 60 kg of LOX slosh, and the one-step lag became an unstable numerical feedback. Solving the sloshing
    masses and the vehicle's response together, as one small linear system per step, fixed it. Lesson: an explicit
    coupling between two bodies is only safe while one is much heavier than the other.
  - **The filter that destabilized something else.** The first bending filter was a 2 Hz low-pass. It killed the
    bending, and the vehicle tumbled anyway: its lag at 1–2 Hz destabilized slosh. Lesson: a filter added for one
    mode moves the phase of every other mode near it, and each must be checked again.
  - **A frequency that wasn't there.** The flex-rate column showed 38–41 Hz, above the second mode's 19–20 Hz. The
    column is the magnitude of the pitch and yaw rates, and |sin| oscillates at twice the frequency of sin. Check
    what a logged signal is before reading its spectrum.
- **Step 9 (the entry capsule)**
  - **A capsule that would not fly straight.** The first passive entries (no control at all) tumbled, although the
    capsule is statically stable by a wide margin. Two causes, each enough on its own:
    - The aerodynamic forces were computed in Python from the state just read and handed to JSBSim, which integrates
      at the **start** of its next step with the accelerations it already has. Every force acted one step late. On a
      stiff restoring moment a delay is negative damping, about ω²·Δt/2, and the capsule's pitch oscillation at peak
      dynamic pressure is stiff. Fix: the aerodynamics evaluated inside JSBSim, as XML functions and tables of the
      current state (`aero_xml()` in `lv/capsule.py`).
    - JSBSim's default rotational integrators (rectangular Euler, for both the rates and the attitude) also pump
      energy into an oscillation. The trapezoidal option was not enough either. Fix: Adams–Bashforth
      (`simulation/integrator/rate/rotational = 4`, same for `position/rotational`), set after `run_ic`.
    - The test itself misled for a while: its own attitude update was a crude Euler step, and it printed the angle
      every 5 s for a 2.7 s oscillation. Sampled like that, an oscillation can look like anything (aliasing).
    - With both fixes the passive capsule entered at −1.6° and held its 16° trim to within ±2°.
    Lesson: before blaming the physics, check *when* each force acts and what the integrator does to an undamped
    oscillator; and sample at least several times per period.
  - **A parachute is not a spring.** The first drogue was a force along −V fixed at the back shell. That is a pure
    restoring spring with no damping, and the capsule swung up to 70° under it. A real canopy trails metres behind
    on its riser: as the capsule rotates, the canopy is dragged sideways and the pull's direction lags, which damps
    the swing. Modelling the pull along the air's velocity at the canopy (v + ω × r) settled the capsule within
    seconds. The same model under the 40 m² main was a 6 Hz oscillator with a damping far beyond what a 120 Hz
    explicit integrator can carry, and the flight blew up 6 s after the main opened. There the honest model is a
    second body (the canopy and the capsule swing together as a slow pendulum); since the attitude under the main
    matters to nothing studied here, the main pulls through the CG. Lesson: a modelling choice can be right for one
    phase and numerically impossible in the next.
  - **Measuring crossrange from the wrong plane.** The first bank-reversal logic measured the target's offset in
    the **inertial** orbit plane. Seen from the rotating Earth, the target drifts across that plane by tens of km
    during the entry; the logic reversed the bank 99 times, then, with another definition, not at all, and missed
    by 23 km. Measured from the plane of the **Earth-relative** velocity, one reversal does the job. Lesson: guidance
    that steers relative to the ground must measure relative to the ground.
  - **The backward trim.** The capsule's moment curve has a second stable trim at 162°, heat shield backward. It
    is not a model artefact: real blunt capsules have it, and a capsule that starts the entry tumbling can settle
    into it. This is why the flight software turns the capsule to its entry attitude half an orbit before the air
    builds up.

---

## 10. Known limits and next steps

| Area | Status | Next |
|---|---|---|
| Navigation | Done (step 5): IMU and star tracker as units, sensor processing, stellar-inertial Kalman filter, coast mode | GNSS receiver (position and velocity: fixes the orbit's energy); IMU lever arm and vibration; tracker blinding studies across launch times (`--utc`) |
| Reaction jets | Done (step 7): 16 jets at their places, selection, pulse modulation, latch valves, jet FDIR with the isolation search | Valve dynamics (rise and tail-off, impulse-bit spread); tanks that run dry and pressure that falls (blow-down); plume impingement; pre-phase jet firing checks; the stage-2 failed-closed case; jet-select tables for comparison |
| Avionics architecture | Done (step 6): three IMUs, two trackers, fault injection, FDIR with event log | Arbitration of two disagreeing IMUs by the trackers (isolate, not only degrade); skewed-axis IMU sets; faults in the flight computer and the data bus; a data-bus model with timing and message loss; FDIR for the engine gimbals |
| Throttling | Done (step 4): 4.5 g cap, 30 kPa max-q limiter | Throttle response lag and dispersion; deep-throttle limit from real data |
| Robustness | Done (step 4): propellant guard, graceful under-performance | Choose what to sacrifice when short (e.g. keep perigee, give up apogee), abort modes |
| Transients | Done (step 4): blend gives < 1° at stage-2 start | Predict the state at stage-1 burnout for the blend (removes the ±6° swing) |
| Sensors | Dynamic pressure, mass, thrust and propellant are truth | q from navigation + atmosphere model; mass from thrust and acceleration; gauge errors |
| Environment | No wind, no gusts | Wind profiles, gust response, α·q margins |
| Structure | Built as described in 4.6–4.11; bending (first two modes, one uniform stiffness) and slosh (one linear mode per tank) modelled in 4.12, with a bending filter in the flight software | A loads check (line loads against buckling allowables along the flight); stiffness varying along the stack (joints, skirts); torsion and the longitudinal (pogo) mode; the second slosh mode and nonlinear slosh; a stability-margin (Nichols) analysis to go with the flights |
| Targeting | Osculating circularization (≈5 km mean offset) | Mean-element targeting |
| Dropped stages | Disappear at separation | Fly them on (debris, recontact checks) |
| Vehicle data | Approximate public figures | Better aero tables, engine data |
| Entry capsule | Done (step 9): deorbit planning, guided lifting entry with a numerical predictor-corrector and bank reversals, density estimation, IMU navigation, drogue and main parachutes | Heat-shield sizing (ablation, temperature in depth); a second body for the parachute (canopy pendulum, swing at touchdown); GNSS after the blackout; wind estimation and a steerable (parafoil) final descent; jet failures and the guidance with one roll direction lost; a planner that flies the guidance itself to accept a pass (the shallow case, 12.8); a deceleration limit in the guidance; the capsule's FDIR (IMU vote, parachute backup timers); the bus's disposal burn; booster return (next) |
| Spaceplane | Step 10 done: vehicle, aerodynamics (subsonic HL-20 data, Newtonian hypersonic), gear, actuators, flying qualities, avionics architecture, launch to 45°/400 km | Approach and landing (control laws with stability augmentation, the flare, adapted from autoland); TAEM; hypersonic entry with RCS-to-surface blending; end to end and Monte Carlo; transonic data (TM-101641) in place of the blend; fin deployment; the FSW deep dive (two computers, voting) |

Downstream: hand the injection state to SatObject (astrogator), and possibly reuse the CesiumJS viewer from
`~/rocket-simulation` for 3D replay.

---

## 11. Step 1: the J246 example

    PYTHONPATH=.pylib python3 fly_j246.py               # the stock script (ends at T+420 s)
    PYTHONPATH=.pylib python3 fly_j246.py --end 1200    # past its end: it falls back (impact about T+648 s)

Outputs: `results/j246/trajectory.csv` (SI units) and `overview.png`.

The J246 model is described by its authors as "rough, educational, ALPHA". It shows the JSBSim machinery we then
reused:
- ignition sequence and hold-down release;
- booster, escape-tower and core staging by dropping point masses;
- gimballed engines;
- guidance modes.

It does not reach orbit:
- its pitch program is horizontal by T+250 s at only 2.2 km/s;
- the core burns out at 5.0 km/s;
- the upper stage (0.6 MN on 220 t) can't make up the rest before it falls back.

That is a property of the example, not of JSBSim. The Electron-class work above reaches orbit with the same
simulator.

Main J246 results:
- lift-off T+12.5 s;
- max q 34 kPa at T+61 s (8.8 km, Mach 1.24);
- staging: boosters T+134 s, escape tower T+172 s, core T+398 s.

---

## 12. Coming home: a guided entry capsule (step 9)

Everything so far went up. This chapter brings something back down: a small capsule that leaves the 500 km orbit,
survives the plunge through the atmosphere, steers itself to a landing zone, and lands under a parachute. The
mission in mind is a **civil product return**: material made in orbit (crystals, fibres, pharmaceuticals) or samples
coming home, the business that companies flying small return capsules today are after. No real vehicle's figures
are used: there are no reliable public specifications for these capsules, so the capsule here is generic and every
number in it is stated (and marked ASSUMED where it is a guess).

This is written for a reader who knows spacecraft and attitude control but has never looked closely at entry. It
first explains the physics in six ideas (12.1), then what is on board and how the flight software flies the
return (12.2–12.5), how the simulation models it (12.6), how to run it (12.7) and what came out (12.8).

![The capsule on its bus, cut open, and its avionics](docs/entry_inside.png)

*Left: the capsule (150 kg, 0.9 m across) still mounted on its bus, cut open. The bus is the launcher's kick stage:
it reached orbit with 14 kg of propellant left, and it keeps its star tracker, its navigation and its engine for the
deorbit burn. Right: the avionics. Until separation the bus navigates and burns (blue); after separation the
capsule is on its own with an IMU, a pressure sensor, eight small jets and the pyrotechnics that fire its
parachutes.*

### 12.1 Entry physics in six ideas

**1. The problem is energy.** In a 500 km orbit every kilogram carries about 30 MJ of kinetic energy, about 7 kg of
TNT's worth. A landing needs nearly all of it gone. A rocket could do it, but it would need about as much propellant
as it took to get up. Instead entry vehicles let the air do it: the capsule pushes air out of the way, the air heats
up into a shock layer a few centimetres in front of the heat shield, and almost all of that energy is carried away by
the air. Only a few percent reaches the vehicle as heat, and the heat shield's job is to absorb or reject that.

**2. Leaving orbit is cheap; aiming is the hard part.** Getting into the atmosphere takes only a small push: 141 m/s
here, 2 % of the orbital speed, enough to lower the far side of the orbit into the air. The deorbit burn is done
**against** the direction of motion (retrograde) about half an orbit before the entry. What matters is the **entry
angle**: how steeply the path crosses the "entry interface", the conventional 120 km altitude where the air starts to
count.

![The entry corridor](docs/entry_corridor.png)

*The same capsule at three entry angles (point-mass flights over a spherical, non-rotating Earth, from the same
density table the simulation uses). Too shallow (−0.6° with the lift up) and the capsule grazes the top of the
atmosphere and leaves again on an orbit nobody planned. Steeper entries come down sooner and harder. Right: peak
deceleration against entry angle. With its lift pointed up the capsule glides, and the peak stays near 3 g over a
wide range of angles; with its lift pointed down there is no glide and the peak is over 20 g at any angle. The
band of angles between skipping out and exceeding what the payload, or the heat shield, can take is the
**entry corridor**.*

The ballistic coefficient β = m / (C<sub>D</sub>·S) says how much a vehicle is slowed for a given amount of air.
The capsule's β is 161 kg/m²: a heavy, small vehicle (higher β) penetrates deeper before it slows, and is hotter and
harder on the payload.

**3. Heating: the peak and the total are two different problems.** The heat flux at the stagnation point (the
centre of the heat shield) follows the Sutton–Graves relation, q̇ = K·√(ρ/R<sub>n</sub>)·V³ with
K = 1.74·10⁻⁴ kg<sup>0.5</sup>/m and R<sub>n</sub> the nose radius (0.225 m here). It grows with the cube of the
speed and the square root of the density, so it peaks high up, where the capsule is still fast: 150 W/cm² at 66 km
in this flight. The **peak** heat flux sets the heat shield's material (how hot its surface gets). The **integral**,
the heat load (28 kJ/cm² here), sets its thickness (how much ablator must char away before the heat soaks through). A
shallower entry lowers the peak but lengthens the flight, so the total grows: the corridor is a compromise between
the two, and the g limit.

**4. A capsule makes lift by flying tilted, and it flies tilted because its CG is off the axis.** A symmetric
capsule flying straight into the air makes no lift. Moving its centre of gravity 27 mm off the symmetry axis makes it
settle at an angle, here 16°: where the aerodynamic moment about the CG becomes zero. Tilted, the flat heat shield
deflects the air to one side and the capsule gets a sideways force, the **lift**, about a quarter of the drag
(L/D = 0.25).

![The capsule, its offset CG, and its trim](docs/entry_capsule.png)

*Left: the capsule at its 16° trim, cut open, in the air flowing from the right. The drag acts against the motion;
the lift is perpendicular to it (drawn 2.5 times longer). Right: the pitching-moment coefficient about the CG.
With the CG on the axis (grey) the moment is zero at 0° and the capsule makes no lift; with the CG 27 mm off it
(blue) it is zero at 16°. Where the curve crosses zero going downward the capsule is stable: tilt it further and the
moment pushes it back.*

![The capsule's aerodynamics](docs/entry_aero.png)

*The capsule's aerodynamics from a Newtonian model (12.6). Left: the moment over the whole range of angles. There
are two stable trims: 16°, heat shield forward, and 162°, **heat shield backward**. A blunt capsule that starts
the entry tumbling can settle backward, back shell into the flow, and burn up: this is why the attitude must be
right before the air builds up (12.4, mode EXO), and why real designs shape the back shell to make the backward trim
weak or unstable. Middle and right: the lift-to-drag ratio grows with angle and the drag falls slightly.*

**5. Steering by banking.** The lift cannot be made bigger or smaller in flight: the trim angle is fixed by where
the CG is. What the capsule can change is the **direction** of the lift, by rolling about its velocity. The roll
angle measured from "lift up" is the **bank angle σ**. Lift up (σ = 0) holds the capsule up and makes it fly
farthest; lift down (σ = 180°) pulls it in and makes it land shortest; anything in between splits the lift: cos σ
of it controls the range, and sin σ of it pushes the capsule sideways.

![Steering by bank angle](docs/entry_bank.png)

*Left: looking along the flight path. The capsule rolls about the airflow, so the lift vector turns around it on a
cone. At σ = 60° half the lift holds the capsule up and 87 % of it pushes it sideways. Right: the sideways part
would steer the capsule off to one side, so the bank is reversed each time the target's offset from the flight plane
reaches the edge of a corridor; the corridor narrows as the capsule slows, so the zigzag converges on the target.
This is how Apollo, Soyuz, Shenzhou and Dragon steer.*

The guidance chooses the bank magnitude for the **range** and its sign for the **crossrange**.

**6. Blackout, then parachutes.** Between about 90 and 40 km, while the capsule is faster than about 5 km/s, the
air around it is hot enough to ionize: the plasma reflects radio, and the capsule can neither receive nor transmit
(**blackout**, about 3½ minutes here; this window is a rule of thumb, marked ASSUMED in the code). Nothing can
be uplinked, no GNSS can be received: the capsule navigates on its IMU alone through the hardest part of the flight.
At the end the air has done its work: below Mach 1.6 at 28 km the capsule is falling at 480 m/s and it fires a small
**drogue** parachute, which steadies it through the transonic region (where blunt bodies tend to oscillate) and
slows it. At 2.5 km above the ground the **main** parachute opens in stages (reefed, then full) and the capsule lands
at 7.7 m/s.

### 12.2 The mission, start to finish

![The return mission](docs/entry_mission.png)

*The return, from the deorbit burn to the landing, drawn over the Earth with the altitude exaggerated four times.
The burn (orange) happens over the tropical Atlantic; the capsule coasts half an orbit southward over Antarctica
with its heat shield already facing forward (blue), crosses the entry interface over the Southern Ocean south of
Australia and flies the guided entry northward (green); the blackout (violet) covers most of the hot part. The landing zone is in the South Australian desert (illustrative).*

The flight starts from where the launch of chapter 8 left off (`results/electron/final_state.json`, else a nominal
500 km sun-synchronous orbit):

1. **Planning (on the ground).** Mission planning picks the pass, the burn and the timing (12.5) and uplinks them.
2. **Coast on the bus.** The simulation starts 75 minutes before the pass over the target. The capsule is still on
   the bus; the bus's navigation (stellar-inertial, chapter 6) knows where it is.
3. **Deorbit burn.** 15 minutes before ignition the stack turns its engine forward (retrograde). The kick engine
   burns 141 m/s in 187 s; the flight software cuts it off by integrating what the accelerometers sense.
4. **Separation.** 3 s after cutoff the bus lets the capsule go and the capsule's jets wake up (the bus backs away;
   in the real thing it would make its own disposal burn).
5. **Coast, heat shield first (EXO).** The capsule turns to its entry attitude: nose (heat shield) along the velocity
   at 16°, lift at the planned bank. 31 minutes of coasting follow.
6. **Entry (ENTRY).** At 0.05 g of sensed deceleration (92 km) the guidance takes over (12.4). Peak heat flux at 66 km,
   blackout from 89 to 57 km, peak deceleration 4.3 g at 45 km.
7. **Terminal (TERMINAL).** Below 900 m/s the lift is turned up (σ = 0) and left there: the remaining range is short
   and the capsule is near its subsonic oscillations.
8. **Drogue (DROGUE).** At Mach 1.6 (28 km) the drogue is fired.
9. **Main (MAIN).** When the static pressure says the capsule is 2.5 km above the landing site, the drogue is cut away
   and the main opens, reefed for 4 s to soften the shock, then fully.
10. **Landing,** 7.7 m/s vertically, about 17 minutes after the entry interface.

### 12.3 What is on board, and why

The capsule is small, so its avionics are few, and each piece is there for a reason:

| Unit | Used for | Why it is there |
|---|---|---|
| **IMU** (gyros + accelerometers), at the CG | Navigation from separation to landing; the sensed deceleration for the mode switches and the density estimate | Nothing else works in the blackout, and a capsule's IMU is its one indispensable sensor |
| **Static-pressure sensor**, a port on the back shell | Main-parachute trigger | A barometric altitude is independent of the IMU's drift, and the pressure at the target's altitude is known: the classic main-chute trigger (and backup to timers) |
| **Flight computer** (`fsw/cap_gnc.c`) | Sequencing, navigation, guidance, attitude control, jet selection | |
| **8 jets of 10 N** in 4 pods, hydrazine, one latch valve | Turning to the entry attitude in space; rolling to the bank angle in the air; damping the oscillations | The aerodynamics hold the 16° pitch by themselves (the capsule is statically stable); the jets only need to roll it and damp it |
| **Pyrotechnics** | Separation from the bus, drogue mortar, drogue cut and main release | |
| **Battery, beacon, telemetry** | Power after separation; recovery | |

What it does **not** have is as instructive. No star tracker: the bus's navigation at separation, carried on by the IMU for the 50 minutes to the landing, is good to a few km (12.8). No GNSS
(it would be useful after the blackout, but is left out here; GNSS is not part of this sandbox yet). No aerodynamic
surfaces: the capsule steers only by rolling.

The bus is the launcher's kick stage (4.1), turned into a service module: it provides the **navigation** at the start
(its stellar-inertial solution is handed to the capsule at separation; `--nav imu` models that hand-over with the
bus's error), the **deorbit engine**, and power. Before separation the flight software drives the bus's eight
5 N jets (set A); after separation, the capsule's own (set B). The jet-selection code is the launcher's (6.13),
configured for each set.

### 12.4 The flight software

`fsw/cap_gnc.c` is a separate program from the launcher's, built into its own library (`build/mil/libcap_gnc.so`),
reusing the reaction-jet module (`fsw/lv_rcs.c`) unchanged. It runs at 60 Hz and its modes are:

| # | Mode | What the software does | Leaves when |
|---|---|---|---|
| 0 | COAST | 15 min before ignition, points the engine along the planned burn direction | Time of ignition |
| 1 | BURN | Kick engine on; integrates the sensed acceleration | Planned Δv reached (or propellant out) |
| 2 | SEP | Engine off; after 3 s fires the separation; the capsule's jets wait 1 s more | 5 s after cutoff |
| 3 | EXO | Turns to the entry attitude and holds it: heat shield along the velocity at the trim angle, lift at the planned bank | Sensed deceleration > 0.05 g |
| 4 | ENTRY | Guidance once per second (bank magnitude for range, sign for crossrange); rolls to the commanded bank, damps pitch and yaw | Air-relative speed < 900 m/s |
| 5 | TERMINAL | Bank 0 (lift up) | Mach < 1.6 |
| 6 | DROGUE | Drogue fired; jets off | Static pressure > the pressure 2.5 km above the target |
| 7 | MAIN | Drogue cut, main fired | (lands) |

**Navigation.** Before separation the software uses the bus's solution. After it, a strapdown integration of the
capsule's own IMU (the same mathematics as 6.1): the gyro increments turn the attitude, the accelerometer increments,
rotated to the inertial frame, plus gravity (with J2) move the velocity and position. With `--nav truth` (default)
the software is given the true state instead, to separate guidance from navigation.

**The entry guidance: predict, then correct.** Every second, the guidance asks a question: *if I fly from here with
this bank profile, where do I land?* It answers by integrating the equations of motion forward to the ground: a
point-mass model of the capsule (its drag and lift tables, J2 gravity, the rotating atmosphere, the drogue phase)
from the current navigated state, a few hundred integration steps: cheap enough to repeat several times a second. The bank profile is
parametrized by one number, the bank σ₀ now, which ramps linearly with speed to 65° at 900 m/s, then lift up. The
guidance finds the σ₀ that makes the predicted landing fall on the target along the track (a secant search,
2–4 predictions per second). This **numerical predictor-corrector** is the modern way: Apollo had to fly reference
trajectories and gains computed beforehand; a flight computer today can afford to simulate its own future in real
time, and the method adapts to whatever happens.

Two details make it work:

- **The density estimate.** The atmosphere on the day is not the standard one: ±20 % at 60 km is ordinary. The
  software compares the deceleration it measures with what its model predicts for its speed and altitude, and
  filters the ratio (K<sub>ρ</sub>, time constant 5 s) into the predictor. A denser day is then seen and flown, not
  discovered at the end.
- **The crossrange logic.** The predictor gives the bank magnitude; the sign is chosen separately. The software
  computes the target's distance from the plane of its current motion (relative to the Earth) and reverses the bank
  when the target lies outside a corridor on the **opposite** side from the current bank. The corridor is
  1 km + 3.3 s × V: 27 km at entry speed, 4 km at the end. A reversal costs a little range (the lift swings through
  vertical and the predictor compensates for it).

**Attitude in the air.** The aerodynamics do the hard part: the capsule is statically stable at 16°, with a stiff
oscillation (about 1 Hz at peak dynamic pressure). The software controls **only the roll about the airflow**: it
measures the bank (the lift direction around the velocity, from the navigated attitude), commands a roll rate
proportional to the error (at most 15°/s), and drives the body rates toward it with the jets. Pitch and yaw rates
are only damped. The 10 N jets are far too weak to fight the aerodynamics (at peak dynamic pressure the air pushes
back with about 11 N·m for each degree off trim; a jet gives 2 N·m in pitch), and they don't have to.

**Parachutes.** The drogue fires on navigated Mach number (speed from the IMU, speed of sound from the onboard
atmosphere table at the navigated altitude); the main fires on the measured static pressure, compared with the
standard pressure 2.5 km above the landing site.

### 12.5 The ground segment: deorbit planning

The deorbit burn is computed on the ground (in `lv/entry.py`, as mission planning would) **with the flight
software's own predictor**, so the plan and the flight agree:

1. **Which pass?** The orbit is propagated with J2 for up to 3 days and every pass within 600 km of the target is
   listed. For each, a plan is made, and the first pass whose plan lands within 25 km across the track with a
   constant 60° bank is taken, leaving the rest of the crossrange to the guidance. For this launch the first three
   passes are too far off; the fourth, 2.6 days after launch, is taken.
2. **How much Δv?** A bisection on the burn size for the wanted entry angle (−1.6° at 120 km): 141 m/s.
3. **When?** A secant on the ignition time until the predicted landing, at 60° bank, is on the target along the track;
   both bank sides are tried and the one that leaves the smaller crossrange is chosen.

The result is a handful of numbers uplinked to the capsule: time of ignition, Δv, burn direction, initial bank side.

### 12.6 How the simulation models it

| Piece | Model | File |
|---|---|---|
| Shape | 70° sphere-cone heat shield, nose radius 0.225 m, 0.9 m across; back shell closing at 30° to a 0.36 m flat end; 0.62 m long | `lv/capsule.py` |
| Mass | Capsule 150 kg (of it, 60 kg payload: illustrative), inertia 12 / 9.5 / 9.5 kg·m²; CG 0.21 m behind the nose and 26.8 mm off the axis. Bus 40 kg dry plus its leftover propellant, until separation | `lv/capsule.py`, `aircraft/capsule/capsule.xml` |
| Aerodynamics | **Newtonian**: each panel of the heat shield facing the flow gets a pressure C<sub>p,max</sub>·sin²θ (θ the angle between the flow and the surface), nothing in its shadow. C<sub>p,max</sub> from the Rayleigh pitot formula (1.84 hypersonic), isentropic below Mach 1. Tables against total angle of attack 0–180°, rotated into the plane of the crossflow. Damping in pitch and yaw from an ASSUMED C<sub>mq</sub> table: damping hypersonic, **anti-damping** between Mach 3 and 0.8, as measured for blunt capsules | `lv/capsule.py` |
| Heating | Sutton–Graves at the stagnation point (convective only; radiative heating is small below about 10 km/s) | `lv/capsule.py` |
| Parachutes | Drogue: 1.6 m, drag area 1.1 m², fills in 1 s. Main: 8 m, drag area 40 m², reefed to 12 % for 4 s, then 3 s to full. The drogue pulls at the back-shell end along the air's velocity **at its canopy**, 6 m behind: as the capsule swings, the canopy lags, and that is what damps the swing. The main pulls through the CG (its swing would need the canopy as a second body; chapter 9) | `lv/capsule.py` |
| Atmosphere | JSBSim's standard atmosphere (to 130 km), scaled by a true-density factor for dispersions (`--rho-bias`, `--rho-wave`); steady wind below 30 km (`--wind`) | JSBSim, `lv/entry.py` |
| Plant | JSBSim 6-DOF on the rotating WGS84 Earth with J2, 120 Hz; the aerodynamics and parachute forces evaluated by JSBSim itself (XML functions); the jets as individual forces; the kick engine | `aircraft/capsule/capsule.xml` |
| IMU | Navigation or tactical grade, the error figures of 6.4 (bias, scale factor, noise, drawn once per flight) | `lv/entry.py` |
| Ground segment | Pass search with J2, burn sizing and ignition time with the flight software's predictor | `lv/entry.py` |

Newtonian aerodynamics is crude for a subsonic capsule, and good at hypersonic speeds, where the entry is decided:
for blunt bodies like this one it gets the drag and the trim angle roughly right, typically within 5–10 % of
wind-tunnel data. Where the
model is weakest (transonic and subsonic, the damping) the capsule is under its parachutes, or about to be.

Two numerical lessons came out of building this plant (both in chapter 9): forces computed outside JSBSim act
one step late, and JSBSim's default rotational integrator pumps energy into a stiff oscillation. A capsule held at
16° by its own aerodynamics is exactly such a stiff oscillator, and both had to be fixed before it would fly
straight.

### 12.7 Running it

    ./build.sh                                              # also builds build/mil/libcap_gnc.so
    PYTHONPATH=.pylib python3 lv/capsule.py                 # regenerate the capsule's JSBSim model (after edits)
    PYTHONPATH=.pylib python3 lv/fly.py                     # a launch: writes results/electron/final_state.json
    PYTHONPATH=.pylib python3 lv/entry.py                   # the return, from that orbit (about 8 min)

Options of `lv/entry.py`:

| Option | Default | What it does |
|---|---|---|
| `--target LAT,LON[,H]` | −30.9, 135.0, 120 m | Landing site |
| `--gamma` | −1.6 | Planned entry angle at 120 km [deg] |
| `--sigma-ref` | 60 | Bank the ground plans with [deg] (use 90 to plan a ballistic return) |
| `--nav truth/imu`, `--imu nav/tactical` | truth | Navigation: true state, or the bus's solution then the capsule's IMU |
| `--rho-bias`, `--rho-wave` | 0 | True density = model × (1 + bias) × (1 + wave · sin(2πh / 25 km)) |
| `--wind` | 0 | Wind from the west below 30 km [m/s] |
| `--dv-err` | 0 | Deorbit burn error (a fraction; the burn ends short or long) |
| `--set name=value` | | Any flight-software parameter, e.g. `guid_on=0` (hold the planned bank: unguided), `guid_on=2` (roll steadily: ballistic), `db0=`, `db1=` (crossrange corridor) |

Outputs in `results/entry/`: `trajectory.csv` (every 0.5 s: mode, altitude, speed, Mach, deceleration, heat flux,
bank flown and commanded, guidance internals, navigation errors, jets, parachute) and `summary.txt` (the report
printed at the end). `python3 docs/entry_sketches.py RESULTS_DIR` redraws this chapter's figures from a campaign.

### 12.8 Results

#### The nominal return

![The nominal entry](docs/entry_timeline.png)

*The nominal flight from the entry interface (120 km) to the landing, 17½ minutes. Shaded: the blackout. Left
column: altitude, deceleration, bank angle (commanded dashed, flown solid). Right column: speed relative to the air,
stagnation-point heat flux, and the target's crossrange from the flight plane against the reversal corridor. The two
spikes in the deceleration after the entry are the parachute shocks: 3.5 g when the drogue opens at Mach 1.6, 2.0 g
when the reefed main opens.*

| Time (from the simulation start) | Event | Altitude | Speed | Notes |
|---|---|---|---|---|
| T+0 | Start, capsule on the bus | 511 km | 7.69 km/s | 75 min before the pass over the target |
| T+2003 | Deorbit burn | 512 km | | 141 m/s in 187 s; bus has 5.0 kg of propellant left |
| T+2190 | Separation | 510 km | | |
| T+2225 | EXO: entry attitude | | | Turned within 57 s; held within 1.1° |
| T+4055 | Entry interface | 120 km | 7.93 km/s | −1.634° (planned −1.632°) |
| T+4173 | ENTRY: guidance starts | 92 km | 8.01 km/s air-relative | 0.05 g |
| T+4182–4384 | Blackout | 89 → 57 km | | 202 s |
| T+4309 | Peak heat flux | 66 km | 7.0 km/s | 150 W/cm² |
| T+4450 | Bank reversal; peak deceleration | 45 km | 2.6 km/s | The target crossed the corridor edge; 4.3 g |
| T+4500 | TERMINAL: lift up | 33 km | 0.9 km/s | |
| T+4524 | Drogue | 28 km | Mach 1.6 | 3.5 g opening shock; the capsule swings 12°, settles in seconds at 5° (its offset CG) |
| T+4815 | Main | 2.6 km | 43 m/s | Reefed 4 s, then full; 2.0 g |
| T+5108 | Landing | 120 m | 7.7 m/s | **0.40 km from the target** |

The heat load is 28 kJ/cm² at the stagnation point. Through the whole entry the capsule holds its trim angle to
within 0.1° of 16°: the aerodynamics do that, not the jets. The capsule's jets use 179 N·s (0.08 kg of
hydrazine) from separation to the drogue, a fiftieth of its 4 kg.

#### The campaign: what the guidance buys

Each case changes one thing from the nominal. The capsule does not know about the change: the guidance has to find
out in flight.

| Case | Miss | Peak deceleration | Peak heat flux | Heat load | Notes |
|---|---|---|---|---|---|
| **Nominal** (guided) | **0.4 km** | 4.3 g | 150 W/cm² | 28.4 kJ/cm² | 1 reversal |
| Unguided (holds the planned 60° bank) | 33.5 km | 4.0 g | 149 W/cm² | 28.6 kJ/cm² | Never reverses: its sideways lift keeps pushing |
| Air 20 % denser, guided | 1.7 km | 4.1 g | 148 W/cm² | 28.7 kJ/cm² | Density estimate 1.20: the guidance saw it |
| Air 20 % denser, unguided | 39.5 km | 3.8 g | 151 W/cm² | 28.4 kJ/cm² | 52 km from where the unguided nominal landed |
| Air 20 % thinner, guided | 1.0 km | 4.6 g | 152 W/cm² | 27.8 kJ/cm² | |
| Density waves ±15 % (25 km wavelength), guided | 2.5 km | 4.7 g | 153 W/cm² | 28.0 kJ/cm² | A single density factor cannot follow them |
| Deorbit burn 2 % short, guided | 1.9 km | 6.7 g | 171 W/cm² | 25.4 kJ/cm² | Entry at −1.55°; the guidance banks steeply, lift sideways to down |
| Deorbit burn 2 % short, unguided | 396 km | 4.1 g | 144 W/cm² | 29.3 kJ/cm² | |
| IMU navigation, navigation grade | 3.9 km | 4.3 g | 151 W/cm² | 28.2 kJ/cm² | Navigation 3.3 km off at the entry |
| IMU navigation, tactical grade | 7.6 km | 4.3 g | 149 W/cm² | 28.5 kJ/cm² | Navigation 5.3 km off at the entry |
| Wind 15 m/s from the west | 8.5 km | 4.4 g | 150 W/cm² | 28.2 kJ/cm² | Drift under the parachutes (10 min) |
| Steep entry, −2.5° | 9.3 km | 5.1 g | 194 W/cm² | 22.6 kJ/cm² | Less time to steer: 8.6 km of crossrange left |
| Shallow entry, −1.2° | 34 km | 4.4 g | 112 W/cm² | 37.1 kJ/cm² | A pass at the edge of the reachable area (see below) |
| Ballistic (rolling at 10°/s), same burn | 400 km short | 8.3 g | 179 W/cm² | 24.5 kJ/cm² | Without lift it falls short of the lifting plan |
| Ballistic, planned for a 90° bank | 97 km | 8.4 g | 179 W/cm² | 24.4 kJ/cm² | |
| Ballistic, planned for 90°, air 20 % denser | 117 km | 8.1 g | 181 W/cm² | 24.2 kJ/cm² | 41 km from the ballistic nominal |

![Where each case landed](docs/entry_footprint.png)

*Landing points of the guided cases. Unguided and ballistic cases land 33–400 km away and are off this chart.*

What the table teaches:

- **Guidance is what makes a lifting capsule accurate.** The same air that moves an unguided capsule's landing by
  50 km moves the guided one by about a kilometre; a deorbit burn 2 % short (3 m/s) moves it by 396 km unguided,
  2 km guided. Before the entry the error is in the orbit; after it, almost all is the parachutes' and the
  navigation's.
- **The density estimate is half of the guidance.** In the ±20 % cases it converges to the true factor about 12 s
  after the guidance starts (at 90 km, long before the peak deceleration), and the predictions from then on use the
  right air.
  Waves in the density (what the real atmosphere has) are harder: the estimate lags them, and the miss doubles.
- **Guidance can also spend the margin on the loads.** With the short burn, the entry is shallower and the capsule
  would fly too far; the guidance banks to around 90°, at times to 180° (lift down), to come down sooner, and the peak deceleration rises from 4.3 to
  6.7 g. The corridor and the guidance are coupled: a guidance that hits the target at any price can break the
  payload, which is why real entry guidance also limits the deceleration.
- **Navigation errors pass straight into the landing, and an estimate hides one of them.** The capsule leaves the bus
  with the bus's navigation error (300 m, 0.4 m/s), and 33 minutes of coasting on its own IMU grow it to 3–5 km by
  the entry. The density estimate then reads 0.70–0.75 instead of 1.0: the navigated altitude is too high, so the
  model's density there is too low, and the estimator scales it up to match the measured drag. The predictor ends up
  using the right air at the wrong altitude, which is nearly as good, and the miss stays near the navigation error.
  Lesson: an estimator can absorb another subsystem's error silently. Telemetry should show both.
- **After the guidance is done, the wind takes over.** Ten minutes under parachutes drift the capsule with the wind:
  8.5 km in a 15 m/s wind. The guidance cannot see it (the capsule does not measure the wind). Recovery teams use
  the wind forecast to aim the landing point upwind; a steerable parafoil can remove this error entirely.
- **The entry angle is a trade.** Steeper: 194 W/cm² peak but only 22.6 kJ/cm² of heat load, and less time for the
  sideways lift to work (8.6 km of crossrange could not be closed). Shallower: 112 W/cm² but 37 kJ/cm². This is the
  corridor of 12.1 again, now with steering in it.
- **The ground can over-promise.** The shallow case's planner chose an earlier pass, where the target lay 174 km from
  the flight plane at the entry. The plan (crossrange at a constant 60° bank) said it was reachable. In flight the
  capsule needed both more range and more crossrange at the end, and lift spent on one is lost to the other. It ran
  out, and missed by 34 km. A better acceptance test would fly the guidance itself in the planning, with margins.
- **Ballistic capsules are simple and inaccurate.** Rolling steadily averages the lift to zero. The capsule cannot
  correct anything: +20 % density moves it by 41 km. It also comes down harder (8.4 g against 4.3) and hotter at the
  peak, but with less total heat. Without lift it also cannot reach this target, 127 km to the side of the best pass's
  ground track; it would have to wait for a pass right over it. (The "planned for a 90° bank" cases use the lifting
  planner with the lift turned sideways; that is not a true ballistic plan, so look at how far the landing moves,
  not at the 97 km.)

### 12.9 What is simplified

- The heat shield is not modelled as a material: the heat flux and load say what it must take, not whether it does.
- Newtonian aerodynamics: good at hypersonic speed, rough at low speed; the damping table is assumed.
- The drogue's pull follows its canopy's air velocity, but the canopy has no inertia or dynamics of its own; the main
  pulls through the CG, so the capsule's swing under it is not modelled.
- The capsule has no FDIR: one IMU, no backup timers for the parachutes, no jet fault handling (the launcher's jet FDIR
  is in the code but off).
- The bus's disposal after separation is not flown.
- The blackout window is a rule of thumb, and nothing in the flight depends on it (no uplink is used).

---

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

![The whole mission](docs/spaceplane_chain.png)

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

![The vehicle, and how it rides to orbit](docs/spaceplane_vehicle.png)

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

![Hypersonic pressure on the vehicle](docs/spaceplane_newtonian.png)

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

![The two regimes](docs/spaceplane_aero.png)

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

![Modes vs speed](docs/spaceplane_modes.png)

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

![The avionics architecture, drawn around the heat shield](docs/spaceplane_avionics.png)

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

![Which sensors and effectors work when](docs/spaceplane_avionics_phases.png)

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

![Where the avionics sit](docs/spaceplane_avionics_layout.png)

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

![Control surfaces](docs/spaceplane_surfaces.png)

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

![Reaction control jets](docs/spaceplane_rcs.png)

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

![The nominal approach](docs/landing_nominal.png)

*The nominal approach from 3 km. The vehicle holds the steep outer glideslope at constant speed, then the pre-flare
circle bends it towards the runway, then the flare puts it down. Bottom: speed, attitude and sink rate from 8 s before
the pre-flare to the nose wheel coming down.*

![The approach in the CesiumJS viewer](docs/cv_approach.jpg)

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

![On Woomera's runway, in the CesiumJS viewer](docs/cv_runway.jpg)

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

![Every case](docs/landing_cases.png)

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

![TAEM geometry](docs/taem_geometry.png)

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

![The nominal TAEM](docs/taem_nominal.png)

*The nominal flight. Top left: the ground track in the runway frame; the vehicle starts 104 km out and 55 km to the
side. Top right: altitude and energy height against range to go, against the reference; they lie almost on it. Bottom:
Mach and dynamic pressure, angle of attack and bank, speedbrake and elevon against time. Note the speedbrake working
as a trimmer above Mach 1.3: it moves to keep the elevon near neutral.*

![Every case](docs/taem_cases.png)

*Thirteen cases. Top left: ground tracks; S-turns where there is too much energy, and either circle. Top right: energy
error against range to go, with the S-turn and low-energy thresholds; every case converges by the circle. Bottom:
height above the glideslope and airspeed at the hand-over, and the touchdown sink rate.*

![TAEM in 3D](docs/taem_3d.png)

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

![The nominal entry](docs/entry_nominal.png)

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

![The spaceplane at peak heating, in the CesiumJS viewer](docs/cv_sp_peakheat.jpg)

*The nominal return at peak heating in the CesiumJS viewer (chapter 21): 76.7 km, Mach 26.1, nose high at α 26°.*

![The first bank reversal, in the CesiumJS viewer](docs/cv_reversal.jpg)

*The first bank reversal, at Mach 17 and 65 km over South Australia.*

![Every case](docs/entry_cases.png)

*Twenty cases. Top left: drag against speed. Each case flies its own drag level, set by the range factor; the
spikes on the left are the first pull-up, before tracking starts. Top right: range to go against time. Bottom: range
left and heading error at the TAEM interface, peak nose heating, and the touchdown sink rate after TAEM and the
landing.*

![The nominal entry in 3D](docs/entry_3d.png)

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

![The whole return](docs/mission_overview.png)

*Top: the ground tracks of the first five passes used by the campaign, from 15 minutes before the burn to the runway.
The red segments are the burns, and the dots are the entry interfaces. Middle left: the nominal return's altitude and
speed against time. Middle right: the two slews and the burn. Bottom: for every case, the heading error at the entry
interface, how far the actual entry interface fell from the planned one, the range left at the TAEM interface, and
the touchdown sink rate.*

![The return in 3D](docs/mission_3d.png)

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

![The whole chain](docs/chain.png)

*One simulation from liftoff to the stop. Top: the ground track. The launch climbs from the launch site and coasts
half an orbit to circularise (black); then the spaceplane holds attitude in orbit (grey), burns over South America
(red), coasts down to the entry interface (purple), and flies the entry across Africa and the Indian Ocean (blue)
to the runway (orange). Middle and bottom: altitude and speed against time from liftoff.*

The same flight in the CesiumJS viewer (chapter 21):

![Lift-off from Mahia](docs/cv_liftoff.jpg)

*Lift-off from Mahia, T+6 s.*

![Stage-2 ignition](docs/cv_staging.jpg)

*Stage-2 ignition at 80 km and Mach 9.9 (T+2:37), stage 1 gone: the plume is the second stage's.*

![Fairing jettison over New Zealand](docs/cv_fairing.jpg)

*Fairing jettison at 115 km over New Zealand (T+3:12): the spaceplane, folded, on top of stage 2. The blue line is
the path from the pad.*

![The launch track](docs/cv_track.jpg)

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

## 18. The flight software as a flight program: cFS (step 15)

Until now the spaceplane's flight software has been a C library that the Python harness calls once per cycle: the
right algorithms, but not a flight program. A flight program has a framework around the algorithms: tasks and
priorities, a message bus between them, commands and telemetry, parameter tables that are loaded, validated and
dumped, events that tell the ground what happened. This chapter puts the spaceplane's flight software into NASA's
**core Flight System (cFS)**, the open-source framework of many NASA and other missions. The next chapter runs the
same build on an emulated LEON3 processor under RTEMS.

The steps:

| Level | Where the flight software runs | Here |
|---|---|---|
| MIL (model in the loop) | the C library, called from Python each cycle | chapters 11–17 |
| **SIL (software in the loop)** | **the cFS executive with the flight software as applications, a separate process on the same Linux machine** | **this chapter** |
| PIL (processor in the loop) | the same sources cross-compiled for a LEON3, on RTEMS, in an emulator | chapter 19 |
| HIL (hardware in the loop) | a real board with real I/O | not here |

The approach, and parts of the configuration, are adapted from the autoland project, which did the same for a
JSBSim airliner (a lock-step UDP bridge into an I/O application, cFS v7.0.1, then RCC and Renode for the LEON3).

### 18.1 cFS in one page

cFS has three layers:

- **OSAL** (operating system abstraction layer): tasks, queues, semaphores, sockets, files, the same API on Linux,
  RTEMS or VxWorks.
- **PSP** (platform support package): what depends on the board, such as memory areas, resets and the boot sequence.
- **cFE** (core Flight Executive): the services every application uses.
  - **ES** (executive services) starts the applications listed in a startup script, each as a task with its own
    priority and stack.
  - **SB** (software bus) carries every message: CCSDS packets, identified by a message ID. Applications subscribe
    to the IDs they want; a sender does not know who receives.
  - **EVS** (event services) sends numbered, typed text events (information, error) to the ground.
  - **TBL** (table services) manages parameter tables: registered by the application, loaded from a file or from
    memory, validated by the application's own function, and dumped back.
  - **TIME** keeps spacecraft time.

Applications are the mission's code. The cFS distribution comes with "lab" applications for a test bench: CI_LAB
receives commands over UDP, TO_LAB sends telemetry over UDP, SCH_LAB sends scheduled messages (for example the
requests for housekeeping telemetry).

### 18.2 The spaceplane's applications

```mermaid
flowchart LR
  subgraph SIM["Simulator (Python, JSBSim)"]
    H["lv/sp_mission.py --cfs<br/>lv/spcfs.py"]
  end
  subgraph CFS["cFS executive (build/cfs/exe/cpu1/core-cpu1)"]
    IO["SP_IO<br/>the I/O card"]
    GNC["SP_GNC<br/>deorbit and entry<br/>(fsw/sp_ent.c, sp_deorbit.c)"]
    TBL[("SP_GNC.PARAMS<br/>table")]
    LAB["CI_LAB, TO_LAB, SCH_LAB"]
  end
  H -- "UDP: sensors / table image / reset" --> IO
  IO -- "UDP: commands / acknowledgement" --> H
  IO -- "SB: SP_IO_SENS_MID<br/>SB: LOAD_PARAMS, RESET commands" --> GNC
  GNC -- "SB: SP_GNC_OUT_MID<br/>SB: SP_GNC_ACK_MID" --> IO
  GNC --- TBL
```

- **SP_IO** plays the avionics interface unit: it turns the simulator's packets into software-bus messages and
  back. The exchange is **lock-step**: the simulator sends the sensors of one cycle and waits for the commands, so
  the closed loop is deterministic and runs as fast as the two processes allow (about 120 µs per cycle here).
- **SP_GNC** is the deorbit and entry flight software. Its algorithms are `fsw/sp_ent.c` and `fsw/sp_deorbit.c`,
  **compiled in unchanged**: the same files as the library the harness calls. The application adds what a flight
  program needs around them: the parameter table, one `SE_Step` per sensor message, mode changes as events,
  housekeeping telemetry.
- **The parameters are a cFE table,** `SP_GNC.PARAMS` (2040 bytes: the I-loads, the target, the uplinked burn). The
  ground side prepares it as before and uploads the image. SP_GNC checks it before it accepts it: positive mass and
  inertia, increasing table breakpoints, jet-select entries that name real jets, slew gains if a burn is uplinked.
  Only then does it load it (`CFE_TBL_Load`). Until a valid table is loaded, SP_GNC refuses to fly. The deorbit
  uplink (the ignition time and Δv) is an update of this table, as deorbit targets were loads for the Space Shuttle.
- **The wire carries the flight computer's own structures,** in its own byte order, behind a 16-byte header
  (`cfs/apps/sp_io/fsw/inc/sp_icd.h`). The ground side adapts to the target, as ground systems do from their
  telemetry database; the flight software copies bytes and has no conversion code. (autoland chose the other way:
  little-endian on the wire, converted on board. Both are common.)

The run prints the mode changes as cFS events:

```
SP_IO 1: SP_IO initialized: UDP 50200 (ICD v1; SeSensors 128, SeCommands 384, SeParams 2040 bytes)
SP_GNC 6: SP_GNC: state reset
SP_GNC 3: SP_GNC: parameters loaded (2040 bytes; burn 115.0 m/s at t 900.0 s)
SP_GNC 4: SP_GNC: mode ORBIT at t 0.0 s, h 411.9 km
SP_GNC 4: SP_GNC: mode BURN at t 900.0 s, h 404.7 km
SP_GNC 4: SP_GNC: mode PRE at t 1048.7 s, h 404.0 km
SP_GNC 4: SP_GNC: mode GLIDE at t 3011.7 s, h 76.6 km
SP_GNC 4: SP_GNC: mode TRANS at t 4764.7 s, h 38.3 km
SP_GNC 4: SP_GNC: mode DONE at t 4875.7 s, h 28.7 km
```

### 18.3 The test: the same flight, bit for bit

The nominal return (17.1), flown once with the library in the harness's process and once with SP_GNC under cFS,
gives **byte-identical logs**: the 9750 rows of the return to the TAEM interface, the 6427 rows of TAEM and landing,
and the plan. 292 483 cycles, each one a UDP round trip and two software-bus messages.

It was not identical at the first try. The first 1160 s matched exactly, then values began to differ in their last
bit, and the closed loop amplified the difference (the flight ended one second later). The cause: cFS builds in debug
mode without optimisation, the harness's library with `-O2`, and at different optimisation levels gcc evaluates some
expressions differently (for example, it fuses `sin` and `cos` of the same angle into one `sincos` call, whose last
bit can differ). Compiling SP_GNC with `-O2` made the runs identical. The lesson is general: a "same source" claim
must include the compiler, its flags and the maths library, or the comparison has to allow for differences in the
last bits. On the LEON3 (chapter 19) the compiler and the maths library both change.

### 18.4 Running it

```bash
./build_cfs.sh                                          # cmake (pip, no root) and cFS v7.0.1, then the build (about 1 min the first time)
(cd build/cfs/exe/cpu1 && ./core-cpu1)                  # the executive alone: boots, waits for the simulator (Ctrl-C to stop)
PYTHONPATH=.pylib python3 lv/sp_mission.py --cfs        # the return with the flight software under cFS (about 2 min)
```

`--cfs` starts the executive itself and stops it at the end (`--pil` instead talks to the LEON3 of chapter 19); its console, with the events, goes to
`build/cfs/run.log`.

### 18.5 What is next

- **TAEM and landing into SP_GNC.** The harness still switches to the TAEM and landing library (`sp_alg`) in Python
  at the TAEM interface, and computes the TAEM reference profile there. In a flight program the application makes
  that hand-over itself, with the reference profile as an I-load.
- **The planner as its own application,** SP_PLAN, at low priority, delivering the ignition time to SP_GNC on the
  bus: the on-board planning of 17.6 without the ground in the loop.
- **The scheduler.** In lock-step the simulator's packets set the pace. A real flight computer runs from its own
  clock (SCH, a 60 Hz major frame) and reads its sensors through drivers; with the LEON3, timing starts to matter.
- **Processor in the loop:** done in chapter 19.

---

## 19. Processor in the loop: the flight software on an emulated LEON3 (step 15)

Chapter 18 ran the flight software as cFS applications on the development machine. This chapter runs the **same
sources** on the kind of processor a European spacecraft would fly: a **LEON3** (SPARC V8, big-endian), under the
**RTEMS 5** real-time operating system, in an emulator. Nothing in the flight software changes. What changes is
everything around it: the processor, its byte order, the compiler and its maths library, the operating system, the
boot sequence, the network driver.

The recipe is the autoland project's (its README, chapter 11), which did this for the same cFS version; launchsim
reuses its configuration files, adapted and credited in each file.

### 19.1 The pieces

| Piece | What | Here |
|---|---|---|
| Processor | LEON3: SPARC V8 from Gaisler (GRLIB VHDL), the basis of radiation-tolerant parts such as the GR712RC. Big-endian; its peripherals (UART, timers, interrupt controller, GRETH Ethernet) sit on an AMBA bus with a plug-and-play area | emulated |
| Operating system | RTEMS 5: open source, used on many missions; cFS's OSAL and PSP already support it | `leon3_bsp_rtems_cfg.h`: tasks, queues, semaphores, the GRLIB drivers |
| Toolchain | Gaisler's RCC 1.3.3: GCC 10.5 cross compiler with RTEMS 5.3 and the LEON drivers pre-built | `~/vp/rcc-1.3.3-gcc`, `toolchain-leon3-rtems5.cmake` |
| Emulator | Renode 1.17.1 (Antmicro): a LEON3 board with GRETH Ethernet, described in text files, with virtual time (the emulated clock advances with the executed instructions). It executes every instruction exactly but does not model pipeline cycles or caches. (QEMU also emulates a LEON3, but without Ethernet.) | `~/vp/renode`, `cfs/pil/leon3.resc` |
| Network | the emulated GRETH on a virtual switch, bridged to a TAP device on the host, inside a private user and network namespace, so no root is needed. LEON3 10.0.2.2, simulator 10.0.2.1 | `cfs/pil/run_pil.sh`, `cfs/psp/net_leon3_rtems` |

What the build does differently from chapter 18 (`build_pil.sh`, mission configuration `sp_pil` in
`cfs/sp_defs/targets.cmake`):

- **One static image.** RTEMS has no dynamic loader here, so RTEMS, cFE and the five applications are linked into one
  executable: 904 KB of code, of which the spaceplane's applications are 15 KB (`SE_Step` alone 9 KB). The
  applications need a static symbol table under the names the startup script uses.
- **`/cf` in PROM.** The startup script and tables are a tar image that Renode loads into the PROM area, separately
  from the code, as a real board keeps its configuration separate from its program.
- **A PSP module brings up the network** (the RTEMS BSD stack on the GRETH controller) before cFE starts, so SP_IO
  finds a working socket as it does on Linux. SP_IO itself is unchanged: it replies to whoever sent the packet.
- **Boot PROM duties** are done by the Renode script: the stack pointer at the top of RAM (RTEMS sizes its heap from
  it), the timer prescaler, the UART.

The boot, on the emulated UART:

```
rtems-5.0.0 (SPARC/w/FPU-detect/leon3)
Populating Root file system from TAR file.
CFE_PSP: Host CPU Endian=BIG
CFE_PSP: LEON3 network: GRETH, 10.0.2.2/24, gateway 10.0.2.1
greth: driver attached
SP_GNC 1: SP_GNC initialized: deorbit and entry flight software; waiting for the parameter table (2040 bytes)
SP_IO 1: SP_IO initialized: UDP 50200 (ICD v1; SeSensors 128, SeCommands 384, SeParams 2040 bytes)
CFE_ES_Main: CFE_ES_Main entering OPERATIONAL state
```

The structure sizes the LEON3 reports are the same as on x86-64 (128, 384 and 2040 bytes): with doubles aligned to
8 bytes on both, the layouts are identical, and only the byte order differs.

### 19.2 Byte order: the ground adapts

The wire carries the flight computer's own structures (18.2). For the LEON3 the simulator's side (`lv/spcfs.py`)
builds the same ctypes layouts as big-endian structures (`ctypes.BigEndianStructure` with the same field list) and
copies field by field; the header becomes big-endian too. Nothing changes on board. A round trip through the
big-endian image returns the parameter table byte for byte. autoland took the other route, a little-endian wire
with byte-by-byte conversion on board, and its first PIL flight found a byte-order bug there (its 11.4). Either way,
one side has to know the other's byte order; here it is the ground, which already has the structure definitions.

### 19.3 The flight

```bash
cfs/pil/run_pil.sh python3 lv/sp_mission.py --pil
```

The nominal return of 17.1, from 15 minutes before the burn to the stop, flown by cFS on the emulated LEON3 in
lock-step with JSBSim: 292 483 cycles, about 1.3 ms of wall time each (the emulator, the virtual network and the
simulator together), so 6 minutes of exchanges for 81 minutes of flight software.

| | x86, in-process (MIL) | x86, cFS (SIL) | LEON3, cFS (PIL) |
|---|---|---|---|
| Burn | 115.0 m/s, 1.51° | identical (bit for bit) | 115.0 m/s, 1.51° |
| Entry interface | T+2755 s, 35.23°, 44.90°, 11 981 km to go | identical | T+2755 s, 35.23°, 44.90°, 11 981 km |
| Peak heating, load, jets | 130 W/cm², 1.55 g, 372 N·s | identical | 130 W/cm², 1.54 g, 369 N·s |
| Bank reversals | T+4221, 4505, 4702 s | identical | T+4220, 4503, 4700 s |
| TAEM interface | range left −7.5 km, heading error −11° | identical | −7.1 km, −13° |
| Touchdown | 164 m past the threshold, 1.15 m/s | identical | 164 m, 1.16 m/s |
| Stop | 1034 m | identical | 1034 m |

### 19.4 Why the LEON3 run is not bit-identical, and why that is fine

![MIL against PIL](docs/pil_divergence.png)

*The position difference between the LEON3 run and the x86 run, and when each kind of output first differs.*

On x86, SIL was bit-identical to MIL once both were compiled alike (18.3). On the LEON3 the compiler and, above all,
the maths library are different (RTEMS's newlib against Linux's glibc): `sin`, `cos`, `atan2`, `exp` and `pow` may
round their last bit differently. From there, the story of the run:

1. **From the first cycle** the navigation-derived angle of attack differs in its last bit (trigonometry).
2. **9 s:** the moment demand to the jets differs in the 16th digit. **101 s:** one jet pulse is a little longer or
   shorter: the jets are on-off actuators with a minimum impulse, so a last-bit difference in the demand eventually
   tips a threshold.
3. **964 s:** the trajectory itself parts, during the burn, by 10⁻⁹ m.
4. **1655 s:** the jets fire in a different pattern; the difference grows to 10⁻⁵ m.
5. **The first pull-up (about 47 min)** amplifies it a thousandfold, and the drag-tracking glide grows it to kilometres
   (an entry is sensitive to its initial conditions: that is why it needs closed-loop guidance).
   **3045 s:** the bank command differs. **4220 s:** the bank reversals come 1 to 2 s earlier.
6. **The guidance absorbs it:** the TAEM interface is 0.4 km from the x86 run's, and the landing is the same.

This is the normal result of a processor-in-the-loop test, and what it is for: the flight software does the same
thing on the flight processor, within the differences that its arithmetic allows, and the closed loop does not care.
The test of "the same" is then a tolerance on the outcome, not bit equality. (autoland saw differences of 10⁻¹² in
an approach of 6.5 minutes; this flight is 81 minutes long, through an entry and with on-off jets, so the same
last-bit differences have far more time and far more thresholds to grow through.)

### 19.5 Running it

```bash
./build_cfs.sh                                    # once: cFS and cmake (chapter 18)
./build_pil.sh                                    # cross-compile for the LEON3 (needs RCC in ~/vp/rcc-1.3.3-gcc, or RCC_DIR)
cfs/pil/run_pil.sh                                # boot the LEON3 alone (console: build/pil/uart.log; Ctrl-C to stop)
cfs/pil/run_pil.sh python3 lv/sp_mission.py --pil --out results/cfs_pil    # fly the return on it (about 8 min)
python3 lv/pil_compare.py                         # the comparison with an in-process run (results/cfs_ref)
```

`run_pil.sh` creates the TAP device inside a private user and network namespace (`unshare -rn`), boots Renode with
the image, waits for SP_IO, runs the command in the same namespace, and stops the emulator.

### 19.6 The deorbit planner on the flight computer

Until now `--onboard` (17.6) ran the planner in the simulator's process, even when the rest of the flight software
ran under cFS. Now it runs where it belongs: with `--cfs` or `--pil`, the simulator sends a plan request (wire type
`SP_W_PLAN`, ICD version 2, carrying the navigation state and the planner's settings), SP_IO hands it to SP_GNC as a
command (`SP_GNC_PLAN_CC`), SP_GNC runs `SE_PlanDeorbit` against its parameter table and publishes the plan
(`SP_GNC_PLAN_MID`), with an event (`deorbit plan found: pass 0, ignition t 878.1 s, 4 evaluations`), and SP_IO
returns it. The planner runs inside SP_GNC's task, between two cycles: lock-step allows it; a flight program would
give it a background task (19.7). SP_IO waits up to 60 s for it instead of the usual 3 s.

The plan computed on the LEON3 gives the same ignition time as the in-process one (878.1 s after the start of the
simulation), and the return flown with it lands as before: touchdown 164 m past the threshold, sink 1.15 m/s, stop
1034 m. The ICD change leaves the cFS-on-x86 run byte-identical to the in-process one (18.3).

### 19.7 The execution budget: how much of the LEON3 does a cycle take?

Chapter 19 so far showed that the flight software computes the same things on the LEON3. A flight computer also has
to compute them **in time**: 60 cycles a second, each finished well within its 16.7 ms frame, alongside everything
else the processor does.

**Measuring on board.** The flight software times itself with its own clock (`OS_GetLocalTime`, 1 µs):

- SP_GNC around `SE_Step`: the algorithm alone;
- SP_IO from the moment the sensor packet is received to the moment the commands leave: the whole frame, including
  the software bus, two task switches, and whatever interrupts ran meanwhile.

Both numbers travel back with the commands (ICD version 2: a `SpTiming_t` after `SeCommands`), and the simulator
logs them per cycle (`timing.csv`). The same code measures on x86 and on the LEON3.

**What the LEON3's clock measures.** In Renode, time is *virtual*: it advances with the executed instructions, at
the CPU model's nominal 100 MIPS. One microsecond on the LEON3's clock is therefore **100 instructions**. That makes
the clock an instruction counter, which is what is wanted. It is not a cycle counter: Renode executes every
instruction exactly but models no pipeline, caches or memory waits (19.1).

One catch, found on the first try: Renode advances its timers once per **global quantum**, 100 µs by default, so
every measurement came out as 0, 100, 200 µs and so on. The run script now takes the quantum as a setting
(`PIL_QUANTUM=1e-6`, in `leon3.resc`). At 1 µs the clock resolves 100 instructions, and the emulation runs 3.5 times
slower: 22 minutes for the return instead of 6. (autoland used Renode hooks on instruction addresses instead: exact,
but at 8 hours per 6-minute approach it would take days here.) The clock calls themselves cost a few hundred
instructions, in the noise.

**The result,** the whole on-board-planned return (burn, entry, glide, TAEM, landing):

![The execution budget on the LEON3](docs/pil_budget.png)

*Instructions per `SE_Step` on the LEON3, cycle by cycle. The lines are a whole 60 Hz frame at two processor speeds.*

| | Median | 99th percentile | Largest |
|---|---:|---:|---:|
| `SE_Step`, a 60 Hz cycle (navigation, attitude control, surface and jet commands) | 8 500 to 9 200 instructions, by mode | 9 400 to 10 900 | 56 300 |
| `SE_Step`, a 1 Hz guidance cycle before the glide | 11 000 | | |
| `SE_Step`, a 1 Hz guidance cycle in the glide | **about 970 000** | 988 700 | 1 010 600 |
| The whole frame, sensor packet in to commands out | 40 300 | 63 900 | 1 066 300 |
| The deorbit planner, once (17.6) | 14.4 million | | |

Four things stand out.

1. **cFS is most of an ordinary frame.** `SE_Step` is about 9 000 of the frame's 40 000 instructions; the other
   31 000 are the software bus, the pipes and the task switches of 18.2. autoland found the same (33 000 per frame,
   its control law 6 % of it). The middleware sets the floor of the budget.
2. **The trigonometry dominates `SE_Step`.** The LEON3 has a hardware FPU (the image uses `fmuld`, `fdivd`, and an
   inline `fsqrtd`), but `sin`, `cos`, `atan2`, `asin` and `acos` are software routines in RTEMS's maths library,
   newlib: 31 `sin` and `cos` call sites in `SE_Step` alone, each of order a hundred instructions or more.
3. **The clock interrupt shows up.** About 0.8 % of the steps take about 17 000 instructions instead of about
   9 000. That matches the chance that RTEMS's 100 Hz tick falls inside a 90 µs step (0.9 %): the tick costs about
   8 000 instructions. Rarer steps of 30 000 to 56 000 instructions catch other system activity (the 1 Hz cFE
   time and housekeeping messages, the network task). A per-task measurement always includes what preempted it.
4. **The glide guidance is the budget's problem.** Once a second in the glide, guidance finds the range factor by
   bisection: 30 halvings, each evaluating the range prediction, a 41-point integration over velocity (17.2). That
   is about 1 230 drag-profile evaluations, about a million instructions, a hundred times an ordinary cycle.

**From instructions to time** (the bracket of autoland's 11.7, since the emulator has no cycle model: a real LEON3
needs 1 to 2 cycles per instruction, and runs at 50 to 100 MHz):

| Instructions | 100 MHz, 1 cycle per instruction | 50 MHz, 2 cycles per instruction |
|---|---:|---:|
| An ordinary frame, 40 300 | 0.4 ms (2 % of 16.7 ms) | 1.6 ms (10 %) |
| A glide-guidance frame, about 1 020 000 | 10.2 ms (61 %) | **41 ms (2.4 frames)** |
| The deorbit planner, 14.4 million | 0.14 s | 0.58 s |

On a fast LEON3 the flight software as written fits, with 39 % left in its worst frames. On a slow one, the glide
guidance overruns its frame by more than two frames, once a second: the 60 Hz attitude control would stall for
40 ms every second during the most demanding phase of the flight. In lock-step simulation that is invisible (the
simulator waits for the flight computer); on a flight computer it is a missed deadline. This is what a PIL budget
is for. The algorithm is right, and the MIL, SIL and PIL runs all land, yet the software is not flyable on a slow
processor as structured.

The two classic remedies, both for a later step:

- **Take guidance out of the 60 Hz task.** Real flight software runs its loops in rate groups: the Shuttle's
  entry guidance ran at about 0.5 Hz, below the flight control at 25 Hz, in a lower-priority task that can be
  preempted. Guidance then has a whole second (or two) to finish, and the attitude loop keeps its deadline. The
  cFS shape is a separate application or task, scheduled by SCH, publishing the bank command on the software bus.
- **Make it cheaper.** Bisection to 30 halvings resolves the range factor to one part in a billion; the range
  prediction is smooth and nearly proportional to 1/k, so a secant or Newton step from last second's k would
  converge in 2 to 3 predictions, a tenth of the cost. (Any change to guidance changes the trajectory, so the
  campaigns of 17.4 would be rerun.)

The planner, at 0.6 s even on a slow LEON3, is no problem: it runs once, minutes before the burn, and belongs in a
background task (here it runs inside SP_GNC between two cycles, which lock-step allows).

```bash
PIL_QUANTUM=1e-6 cfs/pil/run_pil.sh python3 lv/sp_mission.py --pil --onboard --out results/cfs_pil_ob   # about 25 min
python3 lv/sp_mission.py --cfs --onboard --out results/cfs_sil_ob     # the same on x86 (cFS), for comparison
python3 lv/pil_budget.py                                              # the tables above and docs/pil_budget.png
```

### 19.8 What is next

- **Guidance out of the 60 Hz task** (19.7): a guidance task or application at 1 Hz, below the attitude loop, or a
  cheaper range-factor solver. Then the budget closes on a slow LEON3 too.
- **TAEM and landing into SP_GNC**, and the planner as a background task (18.5): then the whole return, from the burn
  to the stop, runs on the LEON3.
- **A real scheduler.** In lock-step the simulator sets the pace; a flight computer runs from its own clock (SCH at
  60 Hz), and the budget of 19.7 becomes deadlines that can be missed.

---

## 20. Seeing it: replay in FlightGear (step 16)

Every result so far is a log and a plot. [FlightGear](https://www.flightgear.org), the open-source flight
simulator, can turn a log back into a flight to watch: the launcher climbing out of Mahia and dropping its
stages, the spaceplane gliding in over the South Australian desert and touching down at Woomera. It helps
intuition, it shows things a plot hides (how violent the bank reversals look, what 40° of angle of attack means),
and it is a good way to show the work. The autoland project built the same thing for its airliner and drone (its
chapter 12); launchsim reuses its approach, adapted and credited in each file.

### 20.1 How it works

FlightGear can run **without its own flight model** (`--fdm=null`) and take the vehicle's state from outside, over
UDP, in its *native FDM* format: one C structure, `FGNetFDM` (version 24, 408 bytes, big-endian), carrying position,
attitude, rates, speeds, engine data, gear and control surfaces. FlightGear moves the 3D model, animates it from
those fields and draws the world around it. Three pieces make it work here:

| Piece | What it does |
|---|---|
| `lv/replay.py` | A **recorder** that wraps the JSBSim object: the simulators use it as before (`f[...]`, `f.run()`), and it records a row every 1/30 s of simulated time, straight from JSBSim's properties: geodetic position, Euler angles, airspeed, the stages still attached (the point masses of 4.1), each engine's thrust and the CG station for the launcher; the seven surfaces, the gear and the jets for the spaceplane. `fly.py --replay` and `sp_mission.py --replay` write `replay.npz`. The flight is unchanged: with the recorder, the return's logs are byte-identical to the reference |
| `lv/fg_models.py` | **The 3D models**, generated from the geometry the simulation itself uses: the launcher from the stations of 4.7 (`docs/structure.py`), the spaceplane from `lv/spaceplane.py` (body, canted fins, the seven surfaces hinged on their real hinge lines, the gear). One FlightGear aircraft package, `fg/LaunchSim`, holds both, so one FlightGear session replays the launch and then the return |
| `lv/fg_replay.py` | **The stream:** packs one `FGNetFDM` per logged frame and sends it at the logged pace (real time, or `--speed`), with an automatic speed-up (`--warp`, ×20) above 130 km, where long coasts show little |

![The FlightGear models](docs/fg_models.png)

*The generated models, drawn from the AC3D file FlightGear loads: the launcher at lift-off (in a replay, the plumes,
the fairing and the stages appear and disappear as they do in flight); the top of stage 2 after the fairing has gone,
with the spaceplane folded on it; the spaceplane, gear down.*

**The payload.** In the simulation of the spaceplane's launch (13), the spaceplane is represented by the masses of
the old payload and kick stage (210 kg together), and the kick stage's 150 N engine plays the spaceplane's own
engine for the circularisation. The picture follows the mission, not the stand-in: the launcher carries the
spaceplane folded in its fairing (fins flat over its back, rudder folded sideways, as in 13's fairing sketch), and
the circularisation plume comes from the spaceplane's base. The replay chooses the payload by itself (the spaceplane
when a spaceplane log is played too, or when the launch went to 45°; otherwise the 500 km launch's satellite on its
kick stage), and `--payload` overrides it.

**One model, many states.** The native-FDM structure was made for aeroplanes: it has no field for "stage 1 has
separated". It does have fields that FlightGear writes into properties a model can animate on, so the replay uses
them as carriers, and the model's animations read them back:

| Field (FlightGear property) | Carries |
|---|---|
| fuel tank 3 (`/consumables/fuel/tank[3]/level-lbs`) | which vehicle: 0 the launcher, 1 the spaceplane. FlightGear takes the tank fields as gallons of fuel and stores their weight, so a 1 arrives as 6.3 lb: found on the first replay, by reading FlightGear's properties back over its web interface |
| fuel tanks 0, 1, 2 | launcher: stage 1, stage 2, the fairing: 1 while attached |
| engines 0, 1, 2, rpm | launcher: thrust of stage 1, stage 2 and the kick stage [kN]: each plume shows while its engine burns |
| engine 3, exhaust-gas temperature | launcher: the CG station [m from the nose] |
| engine 0, cylinder-head temperature | launcher: the payload, 0 a satellite on its kick stage (the 500 km launch), 1 the spaceplane folded in the fairing (the 400 km launch of chapter 13) |
| surface positions (elevator, trim tab, flaps, ailerons, rudder) | spaceplane: the upper and lower body flaps, the elevons and the rudder, in degrees |
| gear position, weight on wheels | spaceplane: the landing gear |

The CG needs the extra field because FlightGear places a model by its origin, and JSBSim's position is the CG's.
In a launcher the CG travels: from 10 m behind the nose at lift-off to near the kick stage at orbit. The model is
drawn from the nose and slid by the CG station every frame (a `translate` animation), so the vehicle sits where
JSBSim says while its parts come and go.

### 20.2 Places

**The pad is real.** Launch Complex 1 at Mahia, New Zealand (fly.py's `PAD`): the log's latitude and longitude are
used as they are. FlightGear's ground at the pad is at 85.2 m (read over its web interface with the rocket parked
there), against the 30 m the simulation assumes, so the replay raises the launch by 55.2 m (`--pad-dh`, the
default): the rocket's base stands on FlightGear's ground.

**The runway is moved onto a real one.** launchsim's runway (land.py) is a generic 2.5 km strip at 31.0° S,
136.8° E, heading 000°, at sea level: a sensible spot for a return site, in the South Australian desert, but in
FlightGear's scenery just ground. 17 km to the south is a real runway of the same kind: **Woomera's 18/36**,
2372 m by 45 m, 006° true (from the public OurAirports data). Its elevation came from FlightGear itself: on the
first replay the spaceplane rolled out 2.9 m under the runway, because the published 548 ft (167.0 m) is not what
FlightGear's scenery has. Reading `/position/ground-elev-m` back over FlightGear's web interface while the
spaceplane rolled out gave 169.06 m at the threshold and 168.93 m at 1034 m. The wheels still dipped into the
surface by up to 0.25 m: FlightGear's runway is not straight but has a 0.35 m hump 400 m in. A survey taken the same
way through a whole touchdown and rollout (every 0.25 s) is now the profile the replay follows
(`fg/terrain_YPWR36.csv`). The replay places
launchsim's runway frame on runway 36: within 50 km of it, moved and turned by 6°; beyond 300 km only moved (17 km
makes no visible difference to an entry from orbit); in between, blended. The logged touchdown lands 164 m past
the threshold of Woomera's 36, 0.08 m off its centreline. As in autoland, only the picture moves; the flight is
what was logged.

### 20.3 Running it

On the simulation side:

```bash
python3 lv/fg_models.py                                                        # the model package (also in the repo: fg/LaunchSim)
PYTHONPATH=.pylib python3 lv/fly.py --alt 400 --incl 45 --replay --out results/replay_launch    # the launch
PYTHONPATH=.pylib python3 lv/sp_mission.py --replay --out results/replay_ret                    # the return
python3 lv/fg_replay.py results/replay_launch/replay.npz results/replay_ret/replay.npz          # both, in order
python3 lv/fg_replay.py results/replay_ret/replay.npz --start 4800    # the last nine minutes: TAEM, approach, landing
python3 lv/fg_replay.py results/replay_ret/replay.npz --start 2700 --speed 4                     # entry, 4x
```

On FlightGear's side (here on the Mac host; the VM reaches it at 10.211.55.2, Parallels' default host address,
the replay's default; `FG_HOST` or `--host` changes it), copy `fg/LaunchSim` into a folder and start FlightGear
with (in the launcher: Settings, Additional settings):

```
--aircraft=LaunchSim --fg-aircraft=<the folder holding LaunchSim/> --fdm=null
--native-fdm=socket,in,30,,5500,udp --lat=-31.156 --lon=136.811 --altitude=3000
--timeofday=noon --disable-real-weather-fetch
```

The chase view (`v` cycles the views) is set 30 m behind the vehicle; `x` and `X` zoom, which the 2 m spaceplane
needs. The replay holds the first frame for 8 s at each log's start while FlightGear loads the scenery around it.

### 20.4 Limits

- **FlightGear is a flight simulator, and it shows below about 30 km.** Watched in the replay, the entry (120 to
  28 km) came out as sky and atmospheric glow without terrain. FlightGear's weather had the visibility at altitude
  at 16 km, and it draws terrain only out to 30 km (its "bare" level of detail). Both can be raised: through its web
  interface during the replay, visibility 300 km and terrain to 160 km brought some ground back from 60 km, but
  low-detail and at a high cost on the Mac's GPU, so they went back to their defaults. FlightGear is the tool for
  the low and slow parts: TAEM, the approach and landing, the launch's first minutes. For the high parts (the
  orbit, the entry seen from afar, the ground track), the CesiumJS viewer of chapter 21 is the better
  tool; the replay logs are its input too.
- **One vehicle at a time.** Separated stages, the fairing halves and the spent kick stage simply disappear: the
  native-FDM stream carries one vehicle. Showing them tumble away would need FlightGear's multiplayer or AI objects,
  fed with their own trajectories (which launchsim does not compute yet).
- **The plumes are simple cones** with a fixed shape: a real plume widens enormously with altitude as the outside
  pressure drops.

## 21. Seeing it on the globe: a CesiumJS viewer (step 17)

FlightGear (chapter 20) is a flight simulator, and it shows it: above about 30 km its world fades to sky. The
launch's climb to orbit and the return's entry happen at 50–200 km, over thousands of kilometres, and seeing them
needs a globe. [Cesium](https://cesium.com) is built for exactly that: the whole Earth with real terrain and aerial
imagery streamed from its ion service, a time-tagged scene, and models moving on it. Its browser library,
CesiumJS, runs on any machine with a web browser, with nothing to install.

*Why not Unreal Engine?* The plan was Cesium for Unreal on the Mac host, for cinematic rendering. The Epic
launcher refuses to run on the host (an Intel MacBook Pro: "not supported on this Mac"), and an Intel laptop GPU
would struggle with Unreal and streamed terrain anyway. CesiumJS gives the same globe, terrain and imagery in a
browser page. `lv/ue_export.py` (the models as glTF parts with their hinge axes, the flights as CSVs with
attitude quaternions in Unreal's East-South-Up convention) stays in the repository for when an Unreal-capable
machine is available.

![The CesiumJS viewer](docs/cesium_view.jpg)

*Left to right, top to bottom: lift-off at Mahia (T+6 s); fairing jettison at 115 km over New Zealand, the
spaceplane folded on stage 2 (T+3:12); the launch track at stage-2 separation, 210 km (T+7:20); the first bank
reversal at Mach 17, 65 km over South Australia; the final approach to Woomera at 1.1 km; the stop on Woomera's
runway, gear down. Screenshots from the viewer itself (headless Chrome, the timeline hidden).*

### 21.1 How it works

`lv/cesium_view.py` builds a small web site from the replay logs of chapter 20 (`replay.npz`, recorded with
`--replay`) and serves it:

| Piece | What it does |
|---|---|
| `launcher.glb`, `spaceplane.glb`, `waverider.glb` | **The models**, from the same geometry as the FlightGear package (`lv/fg_models.py`: the launcher's stations, the spaceplane's mesh) and, for the waverider, from `lv/wr_vehicle.py`'s own surfaces (26). Each part is a node of one glTF file; the surfaces (the spaceplane's seven, the waverider's two elevons, body flap and two rudders) are nodes with their pivot on the real hinge line, so the page can rotate them about it |
| `flights.json` | **The flights**: time from lift-off, position, an attitude quaternion and the parts' state (stages attached, thrust, CG station; surface deflections, gear, weight on wheels), sampled at 30 Hz below 30 km, 10 Hz to 100 km and 1 Hz above (6,848 samples for the launch, 37,269 for the return, 39,308 for the waverider's flight of 21.4; 12.1 MB). The flight events come from the logs: stage cut-offs and separations, fairing jettison, the deorbit burn, entry interface (120 km), peak heating, the bank reversals, the TAEM interface, gear down, touchdown |
| `index.html` (`lv/cesium_view.html`) | **The page**: turns the samples into Cesium's time-sampled properties (position, orientation, and per-node scale and rotation), draws the ground track, a head-up readout (UTC, time from lift-off, height, airspeed, Mach, last event), event buttons, playback speeds and three cameras (chase, far, free) |

A few details carry the physics into the picture:

- **One timeline, real time.** The launch's epoch is the simulation's (lift-off at 2027-03-20 22:00 UTC, which
  also sets the Sun: 11:00 local time at Mahia, and the landing at Woomera at 10:35 local). The return starts where
  `sp_mission.py` started it, 15 minutes before the deorbit burn on the chosen pass, so the gap between the two
  flights on the timeline is the time spent in orbit.
- **Attitude.** The log's Euler angles (body to North-East-Down) become a quaternion from the glTF model frame to
  local East-North-Up; the page multiplies it by the East-North-Up frame at each position to get Cesium's
  Earth-fixed orientation. Cesium interpolates between samples on the unit sphere; the quaternions are normalised
  exactly, because a component a hair over 1 after rounding makes the interpolation return NaN and stops the
  renderer (this happened on the first try).
- **Parts.** Stages, the fairing and the plumes are shown or hidden by scaling their nodes, keyed only where the
  state changes; the launcher is drawn from its nose, so the whole model shifts with the CG station as propellant
  burns. The spaceplane's surfaces turn about their hinge axes with the logged deflections, and its gear appears
  when it is lowered.
- **Heights.** Cesium's terrain is not the simulation's ground: the pad is 30 m in the simulation and 122 m in
  Cesium's terrain model, and Cesium's runway at Woomera is not as flat as FlightGear's surveyed profile. The page
  samples Cesium's terrain at the pad and at the runway threshold and shifts each flight by the difference. Below
  100 m above the ground it uses the local difference instead, sampled under every point, so the wheels follow
  Cesium's runway: at touchdown and at the stop the CG is drawn 0.40 m above Cesium's terrain, as in the
  simulation (0.4 m); the launcher on the pad 18.0 m, as in the simulation.
- **The Cesium ion token** (for terrain and imagery) is never written into the built files. The server reads it
  from a token file when the page asks for `/config.js`. Without a token the page still works, on a plain globe
  without terrain.

### 21.2 Running it

```
python3 lv/cesium_view.py                            # build build/viewer from the replay logs, serve it on http://127.0.0.1:8770/
python3 lv/cesium_view.py --host 10.211.55.3         # serve on the VM's address, to open it from the Mac host
python3 lv/cesium_view.py --no-serve                 # build only
python3 lv/cesium_view.py --launch L.npz --ret R.npz # other replay logs
python3 lv/cesium_view.py --wr W.npz                 # the waverider's flight (default results/wr_ent/replay.npz, from lv/wr_ent.py --replay)
```

CesiumJS is served from a local copy (`CESIUM_DIR`, default the astrogator viewer's copy) and the token from
`CESIUM_TOKEN_FILE`. Anyone who can reach the server can read the token, so serve it only on an address the host
alone can reach (Parallels' shared network). On macOS, a browser needs the **Local Network** permission (System
Settings, Privacy & Security) to open a page on the VM's address; without it Chrome reports
`ERR_ADDRESS_UNREACHABLE` while `curl` from a terminal works. The page is light enough for an Intel MacBook's GPU.

In the page: the flight buttons jump to the start of the launch or the return, the event buttons to 10 s before
each event, the speeds run from 1× to 200×, and the timeline at the bottom scrubs. *Chase* follows the vehicle
from close behind, *Far* from about 800 km (the whole track), *Free* leaves the camera to the mouse.

### 21.3 Limits

- **The orbit between the two flights is not shown.** The launch log ends after the circularisation burn and the
  return log starts 42 minutes later; the readout says "in orbit (between the logs)". Propagating the orbit from
  the launch's final state would fill the gap.
- **One vehicle per flight**, as in FlightGear: separated stages and the fairing disappear rather than fall away.
- **The plumes are fixed cones**, as in chapter 20; at 115 km a real plume would be far wider.
- **Imagery and terrain resolution** are Cesium's: good for the coast at Mahia and the desert around Woomera, coarse
  at metre scale. The runway in the imagery and the simulation's runway agree to the survey of 20.2 (heading
  6.10°, threshold position), not to the metre.

### 21.4 The waverider (step 22)

The waverider's flight from orbit (chapter 26) is a third flight on the same timeline. It is not part of the launch
(the waverider has no launch of its own yet), so it starts ten minutes after the HL-20's stop. `lv/wr_ent.py
--replay` records it with the same recorder (`lv/replay.py`, kind `waverider`: two elevons, body flap, two rudders,
gear, weight on wheels, jets firing), from the entry interface to the stop. Its events come from the entry and
terminal logs next to the replay log: peak heating, peak dynamic pressure, the bank reversals, the TAEM interface,
the heading-alignment circle, the glideslope, pre-flare, flare, gear down and touchdown. Its path is drawn in yellow.

![The waverider's flight in the viewer](docs/cesium_view_wr.jpg)

*The waverider from orbit to the stop. Left to right, top to bottom: peak heating at 80.6 km and Mach 26.4; the first
bank reversal (Mach 23); the track across the Great Australian Bight (Mach 3.8); the transition (Mach 3.0); TAEM
(Mach 0.81); the heading-alignment circle (4 km); the outer glideslope with the speedbrake out (1.8 km); touchdown.
Each is shown full size in its chapter: 24 (glideslope, touchdown), 25 (the circle), 26 (the rest).*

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

![How a cone-derived waverider is carved out of a cone's flow](docs/waverider_concept.png)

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

![The design space](docs/waverider_design.png)

*Left: every shape that fits. **Thin is efficient**: the best reach L/D 5.2, but enclose 0.07–0.13 m³; at the
HL-20's volume the best is 3.85 (the star). Right: best L/D along the entry. The waverider's falls at high Mach
because it flies higher there, where the Reynolds number is low and laminar friction is large; the HL-20's
Newtonian model gives an L/D that does not depend on Mach above about 3.*

The chosen shape: **design Mach 14, 12° shock, 2.82 m long, 0.98 m span, 0.49 m deep at the base, 1.82 m² of
planform, 0.354 m³** (0.339 m³ with the panel mesh closed, 27.3). A
shape designed for Mach 18 gains 4 %. It stands in the fairing nose up, its base on the
adapter at 3.1 m. Unlike the HL-20 it needs no folding fins, but it has no fins at all yet (22.6).

![The waverider and the HL-20 at the same scale, and in the fairing](docs/waverider_vehicle.png)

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

![The leading-edge radius trade](docs/waverider_radius.png)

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

![The entry compared](docs/waverider_entry.png)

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

![The waverider as a vehicle](docs/waverider_layout.png)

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

![How the subsonic model works](docs/waverider_lattice.png)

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

![The aerodynamic database at work](docs/waverider_aero.png)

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

## 24. Flying an unstable airframe: the waverider's approach and landing (step 20)

Chapter 23 left the waverider with a problem it chose on purpose. To trim at hypersonic speed, its centre of gravity
sits at 58.5 % of the length, behind the subsonic neutral point (52–53 %). Below about Mach 2 the airframe is
**statically unstable in pitch**: disturb its angle of attack and the disturbance grows, doubling in 0.12 to 0.3 s on the approach.
No pilot could fly that by hand, and no fixed setting of the elevons holds it. The flight software has to fly it, all
the time, from the outer glideslope to the stop.

This chapter is about that control problem. It is the first time in launchsim that the flight control does more than
steer a vehicle that would fly on its own: here, the control law *is* what makes the vehicle fly. The approach is the
same as the HL-20's (chapter 14), so most of what is new is in the control laws, and in what the runs taught about
energy, the runway and the inertia of a flat vehicle. Navigation is truth, as it was for the HL-20's first landing.

The flight software is new: `fsw/wr_alg.c` (C99, the same structure and interfaces as `fsw/sp_alg.c`). The guidance
follows the HL-20's; the control laws are the waverider's own. Two Python tools go with it: `lv/wr_control.py`
linearises the vehicle with the control law closed around it, to get poles, margins and responses; `lv/wr_land.py`
flies it in JSBSim with the C flight software in the loop.

### 24.1 The plant: what the control has to deal with

A control engineer starts with the plant. Linearised about a trimmed glide at sea level, at the landing mass
(183.5 kg: the orbital engine's propellant burnt, 2 kg left), with no control:

| Airspeed | Unstable pitch pole | Doubling time | Elevon effectiveness | Dutch roll |
|---|---|---|---|---|
| 50 m/s | +2.3 s⁻¹ | 0.31 s | 0.19 rad/s² per degree | 0.71 Hz, damping 0.05 |
| 90 m/s | +4.0 s⁻¹ | 0.17 s | 0.51 rad/s² per degree | 0.84 Hz, damping 0.03 |
| 130 m/s | +5.5 s⁻¹ | 0.13 s | 1.02 rad/s² per degree | 1.01 Hz, damping 0.04 |

Four things in this table and in chapter 23 shape the whole design:

- **A real pole in the right half-plane, moving with speed.** The instability is aerodynamic: the pitching moment
  grows with angle of attack (Cmα > 0) and with dynamic pressure, so the pole moves from 2.3 to 5.5 s⁻¹ across the
  approach. A loop that stabilises it must cross over well above it. A common rule of thumb is a crossover at least
  two to three times the unstable pole. Here that means 11–17 rad/s at the fast end.
- **The actuators are not much faster than that.** The elevon actuators are a first-order lag at 40 rad/s with a rate
  limit of 60°/s (ASSUMED, as for the HL-20). The flight software runs at 60 Hz, so the commands are held for 16.7 ms
  (a zero-order hold, about half a frame of delay). At 15 rad/s the actuator lag alone costs 21° of phase and the hold
  another 7°. The loop has to be fast, and the hardware leaves little room to be fast in.
- **The Dutch roll is barely damped.** A damping ratio of 0.04 means an oscillation that takes a dozen cycles to die.
  Every aircraft with this needs a yaw damper.
- **The vehicle is flat, and that couples roll and yaw.** Its roll inertia is tiny (7.8 kg m²), and its product of
  inertia Ixz (9.3 kg m²) is larger than that. The mass sits lower towards the base, so the principal axes are tilted
  from the body axes. A pure yawing moment therefore produces a rolling acceleration 1.2 times the yaw acceleration.
  This turned out to matter more on the runway than in the air (24.5).

### 24.2 The pitch law

```
                       command model: alpha_m' = q_cmd - Z_alpha alpha_m
                              +--------------------------------+
                              |                                v
 guidance --> q_cmd --+-->( k_q + k_i/s ) / M_de ----->(+)----->(+)----> elevon command --> actuator --> airframe
                      ^                                 ^        ^                                         |  |
                      |                                 |   -(M_a,model - M_a,des)/M_de * alpha <-- alpha --+  |
                      +--------------------- q (gyro) <------------------------------------------------------+
     M_de, M_a,model: onboard tables x dynamic pressure / Iyy      (scheduling: one division does it all)
```

The law has three parts. Each one answers a specific weakness of the plant.

**1. A pitch-rate loop (PI), as on the HL-20.** The elevon command is a proportional-plus-integral law on the
pitch-rate error. Its gains are written as angular accelerations (k_q in s⁻¹, k_i in s⁻²) and divided by the elevon
effectiveness M_δe, which the flight software computes each cycle from its onboard table Cmδe(α, Mach) and the
dynamic pressure. Because M_δe is proportional to dynamic pressure, that one division schedules every gain with speed.
The integrator holds the trim: whatever elevon the airframe needs to balance, it ends up there.

**2. Angle-of-attack feedback: cancel the instability, impose a stiffness.** The onboard model also knows the
airframe's pitch stiffness, M_α = q̄ S c Cmα / Iyy (positive: unstable). The law adds

    δe_α = −(M_α,model − M_α,des) / M_δe · α

which, if the model is right, removes the airframe's own stiffness and replaces it with one chosen by the designer,
M_α,des = −25 s⁻² (a "spring" of 5 rad/s in angle of attack). This is **dynamic inversion** in its simplest, partial
form: the model is inverted for one term only, the one that makes the vehicle unstable, and feedback handles the rest.
Fighters with relaxed static stability do the same in spirit: the F-16's flight control feeds back angle of attack
and pitch rate to make an airframe with a negative static margin fly like a stable one.

**3. A command model.** The first step response (below) showed a flaw. Asked for 5°/s of pitch rate, the vehicle
reached it, then sagged to 3°/s. The cause is part 2. A steady pull-up needs a *larger*
angle of attack: the extra lift is what curves the path, Δα = q/Z_α in steady state, where Z_α = q̄ S CLα/(m V).
The imposed spring resists exactly that change. The fix is to tell the spring where its new centre is. A small model,
α̇_m = q_cmd − Z_α α_m, predicts the angle of attack the command will build, and the law centres the spring on it
(δe += −M_α,des α_m / M_δe). The step now reaches 5°/s in 0.15 s, peaks at 5.8°/s and then stays between 4 and
5°/s (bottom left of the figure below). Applying the steady-state value at once would have been simpler, but it kicked the
elevons on every command change and overshot to 14°/s at 50 m/s. The model's lag is what makes it work. A command
model is a feedforward: it changes how the vehicle answers commands, not how it rejects disturbances, so it leaves the
margins exactly as they were.

![Linear analysis of the control laws](docs/waverider_control.png)

*The control laws closed around the linearised vehicle at six speeds (60 Hz, actuators included). Top left: the
airframe's poles (×) and the closed loop's (○); the unstable real poles at +2.3 to +5.5 s⁻¹ are gone. Top middle: the
pitch loop's open-loop gain and phase, broken at the elevon command. Top right: phase and delay margins, loop at a
time, against speed. Bottom: a 5°/s pitch-rate command; a 10° bank command (dotted: sideslip, which stays near zero);
and the largest angle-of-attack upset the pitch loop recovers from, against the actuators' rate limit.*

**How the gains were chosen: the story of the margins.** Margins are measured by breaking the loop at the actuator
command, injecting a signal and seeing what comes back: the *phase margin* is how much extra phase lag the loop
tolerates at crossover, the *delay margin* is the same thing as a pure time delay, and the *gain margins* are how
much the loop gain can grow or shrink before it goes unstable. An unstable plant has a **lower** gain margin as well as
an upper one: turn the gain down far enough and the airframe's own instability wins. The usual flight-control
requirement (from MIL-F-9490D) is 45° of phase margin and ±6 dB of gain margin.

1. *First try: a fixed static margin.* M_α,des was first set as a static margin (a Cmα of −0.10), so the imposed
   stiffness grew with dynamic pressure, as it would on a stable aircraft, with k_q = 8 s⁻¹. The phase margin fell from
   53° at 50 m/s to 22° at 130 m/s. Lowering the stiffness barely helped (28°).
2. *The diagnosis: crossover too close to the unstable pole.* A gain scan showed what limited the margin at high speed:
   the loop crossed over at 7–8 rad/s, only 1.2 times the unstable pole at 130 m/s. Raising k_q to 16 s⁻¹ moved the
   crossover to 13–15 rad/s and brought the phase margin back to about 50°.
3. *The lower gain margin.* It stayed at −4.3 dB at 50 m/s whatever the rate gains, which pointed at the imposed
   stiffness: at low speed the static-margin form imposed only a weak spring (−8.7 s⁻²). Making M_α,des the same at
   every speed, and stiffer, raised it.

The result, at the landing mass:

| Airspeed | Phase margin | Gain margin, lower / upper | Crossover | Delay margin |
|---|---|---|---|---|
| 50 m/s | 54° | −12.4 / +17.7 dB | 15.1 rad/s | 62 ms |
| 90 m/s | 51° | −9.4 / +17.6 dB | 14.3 rad/s | 62 ms |
| 130 m/s | 47° | −7.6 / +17.3 dB | 13.6 rad/s | 60 ms |

The pitch loop meets the 45° / 6 dB requirement across the approach, with least to spare at the fast end, where the
unstable pole is largest. The lateral loops have more: roll 52–63° of phase margin, yaw 51–99°; the smallest gain
margin is yaw's upper one at 130 m/s, +8.0 dB.

Two numbers deserve a comment:

- **The delay margin is about 60 ms**, a little under four frames at 60 Hz. The MIL runs here have no transport delay:
  the flight software sees the state and commands the actuators in the same step. A real computer reads the sensors,
  computes and writes the commands over part of a frame. On the emulated LEON3 (19.7) an ordinary frame of the HL-20's
  flight software took 0.4–1.6 ms, a few percent of this margin. A glide-guidance frame took up to 41 ms: two-thirds of
  it. On this vehicle, a guidance computation in the control task is a stability problem, not only a scheduling one.
  That is the strongest argument yet for moving the glide guidance out of the 60 Hz task.
- **The lower gain margin is a statement about the onboard model.** −7.6 dB at 130 m/s means the loop stays stable
  until the loop gain falls to 0.42 of its design value: for example, if the elevons turn out 2.4 times less effective
  than the onboard table says. Section 24.6 tests the airframe
  directly, with the plant made more and less unstable than the model knows.

**What the angle-of-attack feedback buys.** A surprising result of the analysis: the pitch-rate loop alone almost
stabilises the airframe. With the α feedback switched off, the closed loop is still unstable, but slowly: the
remaining pole doubles in 2.5 s at 130 m/s and in 23 s at 50 m/s, against the bare airframe's 0.13–0.31 s. High-gain
rate feedback buys time; the α feedback is what makes the loop stable, and gives it its margins.

![What the pitch law's parts do](docs/waverider_sas_off.png)

*The first 20 s of the nominal approach, flown three ways in JSBSim. Red: no control (elevons frozen at trim): the
nose pitches up and the vehicle departs in 1.0 s. Orange: the pitch-rate loop alone: the outer flight-path loop keeps
it from diverging, but it oscillates between −10° and +30° of angle of attack, with the elevons hitting their stops.
Blue: the full law.*

**The rate limit sets the size of upset it can survive.** A linear analysis assumes the actuators can follow any
command. They cannot: at 60°/s, a large correction takes time, and while the elevon slews, the airframe keeps
diverging. If it diverges faster than the elevon catches up, control is lost: the elevon stays at its rate limit, the
loop is effectively open, and the vehicle departs. The bottom-right panel above shows the largest angle-of-attack
disturbance the loop recovers from: about 10° at 60°/s (19° at 50 m/s, where the airframe diverges most slowly), but
only 5° at 30°/s and 2.5° at 15°/s. ("Recovers" means the disturbance has at least halved within 4 s and nothing
diverges. With attitude held, the angle of attack itself returns only at the rate Z_α, slowly.) The JSBSim
campaign (24.6) confirms it: with actuators limited to 30°/s or 20°/s the vehicle departs 1.7–2.0 s into the
pre-flare, the first large pull-up of the approach. Actuator
rate limiting has caused real accidents in unstable fly-by-wire aircraft (the YF-22 in 1992 and the Gripen
prototype in 1989 were both lost to pilot-induced oscillations made worse by rate-limited actuators). For this vehicle,
60°/s is the minimum actuator specification, not a comfortable one, and gusts would use part of that budget.

### 24.3 The lateral law

The lateral law has the HL-20's structure (14.4), with two things added for a flat, high-α vehicle.

- **Roll about the velocity vector.** The roll-rate loop works on the *stability-axis* roll rate, p cos α + r sin α.
  At 12–16° of angle of attack, a roll about the body's long axis would trade angle of attack for sideslip.
- **Yaw:** a coordinated turn rate for the bank angle (g sin φ cos θ / V), a yaw damper on the rate error, and a
  sideslip stiffness (k_β = 25 s⁻²).
- **Accelerations, then moments through the full inertia tensor.** The loops output demanded angular accelerations.
  The law turns them into moments with the inertia tensor, including Ixz:
  L = Ixx ṗ + Ixz ṙ, N = Ixz ṗ + Izz ṙ. With Ixz larger than Ixx, leaving the cross terms out would roll the vehicle
  whenever it yaws.
- **The airframe's own sideslip moments are cancelled** with the onboard model (Clβ, Cnβ), and the law imposes its
  own stiffness instead: dynamic inversion again.
- **Allocation.** The roll and yaw moments are solved for differential elevon ("aileron") and rudder. The elevons
  yaw the vehicle as well as rolling it, so solving the 2 × 2 system *is* the aileron-rudder interconnect that
  aircraft add by hand.
- **Priorities.** Pitch first: the ailerons only get the elevon travel the pitch loop leaves. Then roll near the
  runway, yaw higher up (at high angle of attack an unmet yaw demand becomes sideslip, and sideslip becomes roll).
  Then the speedbrake: the two rudders split outward as a speedbrake, and the split always gives way to yaw control.

The margins are comfortable in roll (52–63°) and in yaw (52–101°). The bank step (bottom middle of the analysis
figure) settles in about 1.2 s with almost no sideslip.

**The track loop needed different gains.** The HL-20's track loop (bank from cross-track error and rate) was carried
over unchanged at first. It has a natural frequency of only 0.2 rad/s (y'' = g φ, so ω = √(g k_y)), meaning about
30 s to correct an offset. In a crosswind the vehicle then drifted metres off the centreline during the pre-flare
and inner glideslope, where the crab angle the wind needs changes quickly as the vehicle slows. Doubling the frequency
to 0.4 rad/s, with the damping kept at 1, brings the 5 m/s crosswind touchdown within 1 m.

### 24.4 Guidance and energy: what a draggy glider needs

![The speedbrake on the outer glideslope, in the CesiumJS viewer](docs/cv_wr_speedbrake.jpg)

*The waverider on the outer glideslope in the CesiumJS viewer (21.4), at the end of its flight from orbit (chapter
26): 1.8 km up, 119 m/s, Woomera's runway below on the left. The two rudders are split outward: that is the
speedbrake, the approach's energy control.*

The approach geometry is the Shuttle's and the HL-20's, but the numbers had to change, and the reasons are about
energy rather than control:

| Segment | HL-20 (chapter 14) | Waverider | Why different |
|---|---|---|---|
| Outer glideslope | 22° at 105 m/s equivalent airspeed | **18° at 110 m/s** equivalent airspeed, aimed 500 m before the threshold | At 20° the speedbrake sat at its stop: the waverider glides better at these speeds |
| Pre-flare | 2.5 km circle onto a 1.5° line | 2.0 km circle onto a **4.5° inner glideslope**, ending at 68 m | The waverider loses speed quickly on any shallow path (lesson 1) |
| Speed after the pre-flare | not controlled | **a speed profile flown by the speedbrake** | Lesson 2 |
| Flare | exponential decay of gear height to 0.4 m/s of sink | the same, time constant 2.2 s, to 0.5 m/s, from about 12 m | |
| Touchdown pitch limit | | 12.5° commanded at most; the tail strikes at 14.7° | Lesson 3 |

Three lessons came out of getting there.

1. **On a shallow path this vehicle decelerates whatever the speedbrake does.** Its best L/D is 3.8. To hold speed
   it needs a glide of about 15°. On a 1.5° inner glideslope it lost 2.5 m/s every second with the speedbrake closed,
   so the speedbrake had nothing to modulate. A steeper inner glideslope lets gravity pay for part of the drag.
2. **After the pre-flare, speed must be managed, not set.** A fixed speedbrake setting after the pre-flare either
   arrived too fast or so slow that the vehicle had no lift left to flare with and hit the runway hard. The speedbrake now flies a constant-deceleration speed profile that ends at the touchdown
   point, as the Shuttle's speedbrake did after its pre-flare.
3. **The flare is limited by the tail, not by the elevons.** At 55 m/s the vehicle needs about 12° of angle of attack
   just to hold 1 g; the tail touches the runway at 14.7° of pitch. A flare needs lift *above* 1 g to curve the path,
   so it must start well above the minimum landing speed. With the energy delivered by the final geometry the flare
   starts at about 70 m/s, and the vehicle touches down at about 56 m/s, 10.7° of pitch and 1 m/s of sink.

The final geometry delivers the vehicle with energy to spare: the speedbrake is at its stop through the inner
glideslope. That is the safe side for an unpowered vehicle (missing energy cannot be recovered), and the model errors
in 24.6 show what it buys.

**A trim device is a disturbance to the fast loop.** The body flap moves slowly (3°/s at most) to bring the elevons
back towards a target (2°), keeping their travel for control. Two things were learned about it. In the flare it
fought the pitch-up (it moved nose-down while the vehicle was trying to rotate), so it is now frozen there. And a
body flap far down is a large drag source: trimming with it costs energy.

### 24.5 On the runway

![Touchdown, in the CesiumJS viewer](docs/cv_wr_touchdown.jpg)

*Touchdown at 58 m/s in the CesiumJS viewer, nose high, the gear down.*

The ground phase produced three problems, and all three were about physics the air phase never met.

**The nose comes down hard, and the elevons cannot stop it.** At touchdown the main wheels are 45 cm behind the CG.
At 1 m/s of sink the gear's dampers push up with about 4 kN, more than twice the weight, and that force, behind the
CG, pitches the nose down. That is about 1,900 N m, three times what the elevons can produce at 55 m/s. The nose wheel
meets the runway 0.2 s after the mains, at about 1.5 m/s, which a nose gear can take. Moving the main gear forward
does not help: it reduces the tail clearance (11–12°, tail strikes) and the derotation stays just as fast. The levers
are a softer touchdown and the gear's dampers, not the control law. This is left as is, flagged.

**The inertia coupling, on the ground.** The lateral law converts demanded angular accelerations into moments
through the inertia tensor, so every yaw demand also asks the ailerons for Ixz ṙ of rolling moment. On the runway the
tyres make the yawing moment, not the rudders, and that cross term rocked the vehicle on its 0.6 m track: a growing
roll-yaw oscillation, then a roll-over at 50 m/s. On the ground the cross term now uses the *measured* yaw
acceleration (the yaw-rate gyro, differentiated and filtered), which is what the inertia actually couples into roll.
Using the measured response instead of the model's prediction of it is the idea behind incremental dynamic inversion.

**No directional stability on the runway, and an emulated castor.** In a crosswind the vehicle still turned on its
wheels after the touchdown, faster and faster, and tipped over on its narrow track. Logging the forces showed why.
A tyre's side force grows with its load. The nose wheel carries 36 % of the weight 0.80 m ahead of the CG; the main
wheels carry 64 % 0.45 m behind it. Their moments (0.36 × 0.80 and 0.64 × 0.45) cancel: the vehicle is directionally
neutral on its wheels, and the crosswind's weathervane moment starts a turn that the rudders cannot stop. (Tricycle
aircraft usually put 8–15 % of the weight on the nose wheel for this reason.) The fix is a castoring nose wheel at
speed, and the flight software emulates one: it steers the nose wheel along its own ground velocity, so it carries no
side force, and adds the steering command on top. Below 25 m/s the castor fades out. Its yaw-rate term has a gain
(0.8 m divided by the ground speed) that grows without bound as the vehicle slows, and the wheel shimmied.

What is left is a roll chatter below 15 m/s (bank within ±3.5°, roll rate up to 220°/s). It is unchanged with
the brakes, the steering and the ground roll loop all switched off, so it is in the plant: most likely JSBSim's tyre
friction at low speed acting on a vehicle with a very small roll inertia. It is a ground-model limit, not a flight
software one.

### 24.6 Results

![The nominal approach](docs/waverider_landing.png)

*The nominal approach from 3 km. Below the profile, from 8 s before the pre-flare to 4 s after the touchdown (dotted
line): speed and speedbrake; angle of attack, pitch, and the angle of attack the path needs; pitch rate and its
command; the three terms of the pitch law; the body flap and the onboard pitch stiffness M_α; main-gear height and
sink rate.*

The elevon panel shows the law at work. The α-feedback term (blue) grows from 3° to over 20° through the flare: it
is holding an airframe whose instability rises with angle of attack, while the integrator (green) moves the other way
to keep the total near trim. Until the touchdown, the total elevon (black) never goes beyond 11°.

Nominal: touchdown 437 m past the threshold and 0.03 m off the centreline at 0.77 m/s of sink, 55.1 m/s, 10.7° of
pitch and 11.9° of angle of attack. Peak load factor 1.73 g. It stops 1,008 m past the threshold with 1,492 m of
runway left.

![Every case at touchdown](docs/waverider_cases.png)

*Twenty cases: winds (blue), initial offsets (green), airframe errors the onboard model does not know about (orange),
slower actuators (yellow; their angle-of-attack bars are the departure). The red dashed lines are 3 m/s of sink (a
typical landing-gear design limit) and the 16° angle-of-attack limit.*

| Case | Touchdown past threshold | Off centreline | Sink | Airspeed | Pitch | Peak α | Peak elevon | Peak nz | Stop |
|---|---|---|---|---|---|---|---|---|---|
| nominal | 437 m | −0.03 m | 0.77 m/s | 55.1 m/s | 10.7° | 11.9° | 11.0° | 1.73 g | 1,008 m |
| headwind 10 m/s | 434 m | −0.03 m | 0.90 m/s | 59.9 m/s | 9.3° | 10.1° | 10.0° | 1.75 g | 900 m |
| tailwind 5 m/s | 463 m | −0.03 m | 1.00 m/s | 57.2 m/s | 10.2° | 11.3° | 10.0° | 1.79 g | 1,179 m |
| crosswind 5 m/s from the right | 438 m | −0.92 m | 1.00 m/s | 55.7 m/s | 10.8° | 11.8° | 10.8° | 1.73 g | 1,018 m |
| crosswind 8 m/s from the left | 435 m | 1.67 m | 1.02 m/s | 56.0 m/s | 10.8° | 11.7° | 12.1° | 1.73 g | 1,015 m |
| 200 m high | 437 m | −0.03 m | 1.04 m/s | 55.0 m/s | 10.8° | 12.0° | 10.0° | 1.74 g | 1,006 m |
| 200 m low | 435 m | −0.03 m | 1.06 m/s | 54.8 m/s | 10.8° | 12.0° | 10.0° | 2.15 g | 1,000 m |
| 150 m off the centreline | 438 m | −0.03 m | 0.81 m/s | 55.1 m/s | 10.7° | 11.9° | 12.0° | 1.73 g | 1,009 m |
| 10 m/s fast | 438 m | −0.03 m | 0.80 m/s | 55.1 m/s | 10.7° | 11.9° | 12.0° | 1.74 g | 1,009 m |
| 10 m/s slow | 438 m | −0.03 m | 1.02 m/s | 55.4 m/s | 10.7° | 11.9° | 10.0° | 1.74 g | 1,014 m |
| airframe 1.5 × as unstable | 469 m | −0.03 m | 0.86 m/s | 52.9 m/s | 11.0° | 12.0° | 11.5° | 1.85 g | 1,001 m |
| airframe 2 × as unstable | 503 m | −0.03 m | 0.66 m/s | 50.5 m/s | 11.1° | 12.1° | 15.1° | 2.01 g | 993 m |
| airframe half as unstable | 407 m | −0.03 m | 1.00 m/s | 57.0 m/s | 10.5° | 11.9° | 12.3° | 1.69 g | 1,012 m |
| pitching moment +0.005 (nose up) | 469 m | −0.03 m | 0.85 m/s | 54.0 m/s | 10.8° | 11.9° | 10.9° | 1.78 g | 1,019 m |
| pitching moment −0.005 (nose down) | 406 m | −0.03 m | 1.18 m/s | 55.9 m/s | 10.8° | 12.1° | 10.0° | 1.70 g | 992 m |
| lift 10 % low | 371 m | −0.03 m | 1.55 m/s | 56.1 m/s | 10.8° | 12.7° | 10.1° | 1.70 g | 958 m |
| drag 15 % high | 389 m | −0.03 m | 2.00 m/s | 50.4 m/s | 10.9° | 13.3° | 10.2° | 1.71 g | 871 m |
| drag 15 % low | 483 m | −0.03 m | 0.87 m/s | 61.4 m/s | 8.7° | 9.5° | 10.0° | 1.74 g | 1,185 m |
| actuators 30°/s | departure 1.7 s into the pre-flare | | | | | | | | |
| actuators 20°/s | departure 2.0 s into the pre-flare | | | | | | | | |

(The stop distance is measured from the threshold, on a 2.5 km runway.)

What the cases say, from a control point of view:

- **Model errors are where the law earns its keep.** The airframe was made 1.5 and 2 times as unstable as the onboard
  model thinks, and half as unstable. A pitching-moment offset of ±0.005 was added. Lift
  was made 10 % low and drag 15 % high or low. Every case lands. The pitch law cancels the stiffness its model
  predicts, and the rate loop and integrator absorb the rest. With the airframe twice as unstable as the model, the
  elevons reach 15° (against 11° nominal): the loop is working harder, but within its travel.
- **The energy errors show in the touchdown, not in the control.** Lift 10 % low and drag 15 % high land hardest
  (1.6–2.0 m/s of sink, against 0.8 m/s nominal). Both leave the vehicle with less energy than planned, and the flare
  then runs into the tail-clearance limit sooner. The excess energy in the final geometry is what keeps these cases
  safe.
- **The actuators' rate limit is a hard requirement.** At 30°/s and at 20°/s the vehicle departs on the approach,
  as the linear rate-limit analysis predicted.
- **Winds and offsets** (10 m/s headwind, 5 m/s tailwind, crosswinds of 5 and 8 m/s, 200 m high or low, 150 m to the
  side, 10 m/s fast or slow) all land within 1.7 m of the centreline and stop with more than 1.3 km of runway left.

### 24.7 What is assumed, and what comes next

- **Truth navigation.** The control laws use true α, β, rates and attitudes. The α feedback makes the pitch law depend
  on air data in a way the HL-20's did not: a biased or noisy α measurement is now a stability question, not only a
  guidance one. That is the first thing the sensors step should test.
- **No turbulence or gusts.** The rate-limit analysis says a vertical gust worth 8–9° of angle of attack is the limit
  at 60°/s (about 8 m/s at 55 m/s). A turbulence model would show how much of that budget calm-air margins leave.
- **Ideal actuators otherwise:** a first-order lag and a rate limit, no backlash, no hinge-moment limit, no failures.
  Chapter 6's FDIR is not yet applied to the surfaces.
- **The aerodynamics are chapter 23's theory**, with its uncertainties. The campaign's model errors cover the
  largest of them.
- **The derotation is uncontrolled**, and the low-speed ground chatter is most likely a ground-model artefact (24.5).
- **A bug found on the way.** `mass_properties()` in `lv/wr_vehicle.py` did not leave out the orbital engine's
  propellant when asked, so chapter 23's JSBSim model carried it twice: in its empty mass and again in its tanks
  (238.5 kg instead of 210). It is fixed, and the JSBSim model is regenerated (181.5 kg plus 28.5 kg in the tanks).
  Chapter 23's JSBSim checks were rerun on it and still pass: its coefficients match the database to 6 × 10⁻⁵, and
  it holds its hypersonic trim open loop.

Next for the waverider: terminal-area energy management (from Mach ~2.5 to the outer glideslope), where the pitch
law meets the transonic region and the hypersonic stability it was not designed for, then the entry.

```
./build.sh                                          # builds build/mil/libwr_alg.so with the rest
python3 lv/wr_control.py                            # the linear analysis and docs/waverider_control.png
PYTHONPATH=.pylib python3 lv/wr_land.py             # one landing (options: --wind-head, --wind-cross, --dh, --dy, --dv,
                                                    #   --sas 0, --k-cm, --dcm, --k-cz, --k-cx, --rate)
PYTHONPATH=.pylib python3 lv/wr_land_campaign.py    # the campaign and the chapter's other figures
```

## 25. Bringing the waverider down from Mach 2.5: terminal-area energy management (step 21)

Chapter 24 flew the waverider from 3 km to the stop. This chapter adds the leg before that: from **Mach 2.5 at 32 km
to the start of the outer glideslope**, 140 km of flight in nine minutes. It is the leg the HL-20 flew in chapter 15,
and the guidance is the same in structure: a heading-alignment circle, a reference altitude and energy for each
kilometre of range to go, the speedbrake for fine energy control, S-turns when there is too much energy.

What makes it a chapter of its own is the control problem underneath. Across these nine minutes the pitch plant
changes by more than an order of magnitude. At Mach 2.5 the airframe is nearly neutral in pitch and its elevons
have under half their subsonic power. Through Mach 1 it is unstable, doubling a disturbance in 0.17 s. The law of
chapter 24, designed on the approach, has to hold all of it with one set of gains. The guidance, in turn, is flying a
glider whose best lift-to-drag ratio dips to 1.9 through Mach 1. On the first flights the HL-20's energy reference
left this vehicle no margin at all.

The chapter is mostly about what the first flights taught, from a control point of view. Navigation is truth, as in
chapter 24.

The pieces:

- `fsw/wr_alg.c` gains the TAEM modes (acquisition, S-turn, heading-alignment circle) ahead of chapter 24's
  approach modes. It is the same library, and one `WR_Step` call flies the whole descent.
- `fsw/taem_geo.c` is new and shared. It holds the geometry both vehicles use: range to go around the circle,
  reference look-up, air velocity. It was moved out of the HL-20's `fsw/sp_alg.c` verbatim. The HL-20's TAEM run
  is bit-identical before and after the move (same CSV checksum).
- `lv/wr_taem.py` computes the reference on the ground and flies one TAEM descent in JSBSim.
- `lv/wr_taem_campaign.py` runs the campaign and draws the figures.
- `lv/wr_control.py --taem` runs the linear analysis along the reference.

### 25.1 The plant across Mach

The approach was linearised at three speeds. TAEM needs the whole envelope. Linearised along the reference
(constant dynamic pressure 3.5 kPa, at the landing mass, no control):

| Mach | Altitude | Airspeed | Trim α | Pitch pole | Doubling time | Elevon power |
|---|---|---|---|---|---|---|
| 2.8 | 34.1 km | 860 m/s | 3.7° | +0.06 s⁻¹ | 12 s | 0.10 rad/s² per degree |
| 2.5 | 32.5 km | 760 m/s | 3.0° | +0.12 s⁻¹ | 6 s | 0.18 rad/s² per degree |
| 2.2 | 30.8 km | 665 m/s | 3.0° | +1.5 s⁻¹ | 0.47 s | 0.25 rad/s² per degree |
| 2.0 | 29.6 km | 603 m/s | 3.2° | +2.4 s⁻¹ | 0.29 s | 0.30 rad/s² per degree |
| 1.4 | 24.9 km | 418 m/s | 4.4° | +4.2 s⁻¹ | 0.17 s | 0.36 rad/s² per degree |
| 1.0 | 20.6 km | 295 m/s | 5.1° | +4.2 s⁻¹ | 0.17 s | 0.39 rad/s² per degree |
| 0.5 | 11.8 km | 148 m/s | 5.5° | +3.9 s⁻¹ | 0.18 s | 0.39 rad/s² per degree |

Read it from a control engineer's side:

- **The instability is a subsonic and transonic matter.** The neutral point moves aft with Mach (chapter 23). Above
  Mach 2.3 the airframe is nearly neutral, and slightly stable by Mach 3. Below Mach 2 the pole sits at 2.4–4.3 s⁻¹,
  as on the approach. The vehicle crosses from one to the other in about 40 s.
- **The elevon power falls by a factor of four between Mach 1 and Mach 2.8.** Supersonic, a flap's lift falls off
  with Mach roughly as 1/√(M² − 1), and at constant dynamic pressure nothing compensates. The rate loop divides its
  gains by the onboard estimate of this power (24.2). The scheduling that kept the approach consistent now asks for
  four times the deflection per degree per second of error at Mach 2.8.
- **The dynamic pressure is constant, and that is chosen.** The HL-20 flew TAEM at constant dynamic pressure too.
  For a control engineer it has a pleasant side effect: the elevon power changes with Mach only, not with Mach *and*
  dynamic pressure. Why 3.5 kPa and not something else is a guidance question (25.3).
- **The Dutch roll** stays weakly damped (damping about 0.01 at Mach 2.5 and 2.5 kPa). The weathervane stability
  Cnβ, though, is positive everywhere in the onboard tables. The waverider has none of the HL-20's
  directional-stability hole above Mach 2 (15.5, lesson 1), and so needs no α floor for it.

### 25.2 One law for the whole envelope: margins along TAEM

![Linear analysis along TAEM](docs/waverider_taem_control.png)

*Left: the plant along the reference (pitch pole and elevon power). Middle: loop-at-a-time phase margins of the
three axes and the pitch delay margin; crosses: the pitch phase margin without the floor on the elevon power.
Right: the largest angle-of-attack disturbance the pitch loop recovers from, with 60°/s and 30°/s actuators.*

The pitch law is chapter 24's, unchanged in structure: pitch-rate PI, α feedback that cancels the onboard model's
pitch stiffness, and a command model. Because every gain is divided by the onboard elevon power, the loop seen at
the elevon command is nearly the same at every point:

| Mach | Pitch phase margin | Crossover | Delay margin | Gain margin (lower / upper) | Roll phase margin | Disturbance recovered (60°/s) |
|---|---|---|---|---|---|---|
| 2.8 | 57° | 11.3 rad/s | 89 ms | −15.2 / +21.1 dB | 40° | 14.7° |
| 2.5 | 53° | 15.1 rad/s | 61 ms | −14.4 / +18.0 dB | 41° | 14.5° |
| 2.2 | 52° | 15.1 rad/s | 60 ms | −12.1 / +17.7 dB | 47° | 16.5° |
| 2.0 | 52° | 14.4 rad/s | 63 ms | −11.1 / +18.1 dB | 48° | 15.4° |
| 1.4 | 49° | 14.4 rad/s | 60 ms | −10.4 / +17.5 dB | 52° | 8.4° |
| 1.0 | 50° | 14.0 rad/s | 62 ms | −10.2 / +17.7 dB | 53° | 8.7° |
| 0.5 | 50° | 14.5 rad/s | 61 ms | −10.0 / +17.6 dB | 54° | 9.3° |

This is what gain scheduling by dynamic inversion buys: a 4:1 change in actuator effectiveness and a pole that moves
from 0 to 4.3 s⁻¹, and the phase margin stays at 49–57°. The delay margin of about 60 ms is set by the actuator
lag and the zero-order hold, not by the airframe.

Two things in the figure are not flat:

- **The recoverable disturbance halves below Mach 2.** This is the rate limit (24.2): where the airframe is
  unstable, an upset grows while the elevons are still slewing. Supersonic the airframe barely pushes back, so the
  same actuators recover from twice as much. With 30°/s actuators the margin falls to 4–5° through the transonic
  region. That is where the hardware requirement of chapter 24 comes from, again.
- **The roll margin was 40–41° above Mach 2.4**, below the usual 45°. It comes from the same weak elevons (they also
  roll the vehicle) and from the roll-yaw coupling of a flat vehicle. The flights of this chapter roll at most
  10°/s in TAEM and showed no sign of it. Chapter 26's entry, handing over with a heading error, did: one case
  crashed 5 s into TAEM (26.7). The roll gain is now scheduled on Mach (10 below Mach 2.0, 7 above 2.4), and the
  roll margin is 42–51° above Mach 2. The figure above shows the scheduled law.

**The floor on the elevon power.** At Mach 2.8 the first flights departed. Above Mach 2.5 the scheduled gains asked
for more elevon rate than the actuators have. They commanded 170°/s against a 60°/s limit, and the rate-limited
loop went into a growing pitch limit cycle that took roll with it. This is the HL-20's lesson 3 (15.5) again.
The answer is the same too: the software stops believing the surfaces are weaker than a floor (`mde_min`, 0.15 rad/s²
per degree). Below it the loop accepts a lower crossover (11.3 rad/s at Mach 2.8, against 15.8 without the floor)
rather than demand what the actuators cannot deliver. It costs nothing here, because at Mach 2.8 the airframe is
stable on its own: the crossover was only there to beat a pole that does not exist at that Mach. The floor
binds only above Mach 2.6 at 3.5 kPa. It leaves the approach and the subsonic TAEM untouched, since the elevon power
there is 0.19 rad/s² per degree or more.

A side change worth noting: the command model's lift slope (Zα) now comes from the onboard lift table instead of a
fixed value, because across TAEM it varies by a factor of three.

### 25.3 The reference, and why 3.5 kPa

The reference is computed on the ground (`lv/wr_taem.py`), as for the HL-20 (15.3). The vehicle glides from the TAEM
interface at constant dynamic pressure, with the angle of attack that gives the lift it needs and the speedbrake at
its nominal 15°. In the last 6 km of height the dynamic pressure ramps up to 7.4 kPa, the approach's 110 m/s
equivalent airspeed. The result, altitude and energy height h + V²/2g against range to go, is loaded into the
flight software as 16-point tables (I-loads).

The first reference flew at 2.5 kPa, as the HL-20's did. It looked efficient: α 7–9° supersonic, close to the best
lift-to-drag ratio. That was the problem. A TAEM reference must leave the vehicle a way to fly *further* than
planned when it is short of energy, and the only way is a better glide than the reference. A reference at max L/D
has none. The "25 km too far" case crashed short of the runway.

The fix is to measure the margin and choose the dynamic pressure for it. For each candidate, compare the reference's
range with the range of a maximum-L/D glide (α of best L/D at each Mach, speedbrake closed) from the same
interface:

| Reference dynamic pressure | TAEM interface | Reference range | Max-L/D glide | Margin |
|---|---|---|---|---|
| 2.5 kPa | 34.8 km | 154 km | 175 km | 21 km (13 %) |
| **3.5 kPa** | **32.5 km** | **138 km** | **165 km** | **27 km (20 %)** |
| 4.5 kPa | 30.9 km | 120 km | 158 km | 38 km (31 %) |

3.5 kPa gives the 20 % the HL-20's reference had. The waverider then flies TAEM faster than its best glide, at α
3.8–6° supersonic, and keeps the difference as a reserve. Higher would add margin but shorten the reach: the reach is
what the entry has to deliver, and a shorter one makes the entry's targeting harder.

### 25.4 The geometry and the lateral loops

![On the heading-alignment circle, in the CesiumJS viewer](docs/cv_wr_hac.jpg)

*The waverider on the heading-alignment circle in the CesiumJS viewer (21.4): Mach 0.40 at 4 km, banked into the
turn over the salt lakes near Woomera. The yellow line behind is the path flown since the entry interface.*

The ground track is chapter 15's: fly to a tangent point of a 4 km heading-alignment circle (HAC), turn around it,
and leave it lined up with the runway 10 km out, 3.1 km up, on chapter 24's outer glideslope. The side of the circle
is chosen at the interface as the one whose range best matches the energy on board. Two control lessons came from
the circle:

- **Capturing the circle.** The HL-20's rule declared "on the circle" when the vehicle was within 15 % of the radius
  and flying within 0.5 rad of the circle's course. On the waverider's first flights that caught an ordinary
  tangent leg 2 km early, still crossing towards the centre at 28°, and the turn then cut 800 m inside the circle.
  The waverider uses 0.2 rad.
- **Holding the circle.** Around the circle, bank is commanded as the turn the circle needs at the current ground
  speed, atan(V²/(gR)), plus feedback on the radial error and its rate. The HL-20's gains gave a radial loop at
  0.03 rad/s, a 200 s period, longer than the turn itself. The error was never corrected, only carried round. The
  waverider's gains (1 × 10⁻³ rad/m, 0.016 rad/(m/s)) place it at 0.1 rad/s with damping 0.8. That is still far
  below the roll loop (about 6 rad/s), so the two loops stay separated.

Bank is limited to 45° and roll rate to 10°/s in TAEM. Turns are coordinated, with the yaw rate computed from bank
and speed, and the sideslip loop of chapter 24 keeps sideslip under 0.5° in every case but one.

### 25.5 Vertical guidance: from an altitude error to the elevons

The vertical guidance is a cascade. Each loop is slower than the one inside it:

```
 range to go --> reference altitude, slope --> sink-rate command --> path-angle command --> load factor --> angle of attack --> pitch-rate command --> pitch law (25.2)
                 (I-loads)                     (k_hh = 0.05 1/s)     (k_gt = 0.5 1/s,       (n = cos γ +     (onboard lift       (lift error +
                                                                      limited to 0.5 g)       V γ'/g)          table inverted)     α error)
```

- **Outer loop: altitude.** The sink rate commanded is the reference slope times the ground speed, plus 0.05 s⁻¹
  times the altitude error (a 20 s time constant). The correction is limited to ±40 m/s.
- **Path loop.** The path-angle error becomes a demanded rate of change of the flight-path angle, γ' = k_gt Δγ, and
  so a load factor n = cos γ + V γ'/g.
- **Angle of attack.** The load factor gives the lift coefficient, which the onboard lift table turns into an angle of
  attack. The pitch-rate command is the rate that turns the path at that lift, plus a term on the α error.

The lesson in this cascade is the **path loop's gain in g**. The demand V·k_gt·Δγ/g grows with speed. At 750 m/s,
k_gt = 0.5 s⁻¹ is 38 g per radian of path error, and the first supersonic flights pulled the elevons onto their stops
for a 2° path error. A loop with constant gain in path angle has a gain in load factor that scales with V. The fix
limits the demand to ±0.5 g. That is a rate limit on the path angle, which is ample far out (the path converges in
tens of seconds) and which TAEM can afford. The pitch-rate command is limited to 6°/s for the same reason.

Two guards ride on the sink-rate command: climb a little if the dynamic pressure exceeds 9 kPa, dive a little below
1.5 kPa (control authority). An α limiter keeps the angle of attack in 0–16°.

### 25.6 Energy management: three ways to fix an energy error

Energy height is E = h + V²/(2g): the height the vehicle would reach if it traded all its speed for altitude. The
flight software compares it with the reference energy for the range to go, corrected for the wind's effect on the
range through the air. It then acts in proportion to the error:

| Energy error | Action | Why |
|---|---|---|
| small (either sign) | speedbrake about its nominal 15°, 0.02° per metre of error | fine control, the speedbrake is fast and its range is ±15° around nominal |
| too much (> 1.5 km × range/40 km) | S-turn: turn away from the circle until the excess is gone | lengthen the path, as in 15.6 |
| too little (< −0.8 km × range/40 km) | maximum-L/D glide: speedbrake closed, α of best L/D | stretch the glide, using the 20 % margin (25.3) |
| still too little, inside 60 km | minimum entry point: move the circle 4 km closer | shorten the path, join the glideslope lower |

The thresholds grow with range to go, because far out an energy error can still be worked off.

Three lessons from the flights:

1. **When short of energy, keep the speed and accept being low.** The guidance tracks an altitude, and the
   vehicle's energy is altitude plus speed. Short of energy and tracking the reference altitude, the vehicle pulls
   up to it and pays with speed. The first "25 km too far" flight did this until it reached the 16° α limit at
   1.3 kPa. There it was on the back side of the drag curve, losing energy faster for every degree it pulled. The
   altitude target is now the reference altitude *minus the energy deficit*. With E = h + V²/2g, that holds the
   reference speed. Too much energy stays on the reference altitude, and the excess, which is speed, goes to the
   speedbrake.
2. **The threshold for the max-L/D glide was too high.** With a 15 % drag error the vehicle flew 1.2 km short all the
   way down, under the threshold (then 1.5 km). It stayed at the reference speed, at α 4° instead of the best-L/D
   5–6°, and the reference's final dive spent what was left. The threshold is now 0.8 km. The general point: an
   energy error that persists is a sign the plant differs from the reference. Waiting for it to grow before acting
   on it throws away range that cannot be recovered later.
3. **The minimum entry point** is the Shuttle's last resort, and the waverider has it too. When the energy is short by
   more than the max-L/D glide can make up (it beats the reference by about 20 % of the energy still to lose; the
   test counts on half of that), the circle's exit moves from 10 km to 6 km before the threshold. The vehicle then
   joins the 18° glideslope 1.3 km lower. The reference is still looked up as if the last leg were the nominal one,
   and both the energy and the altitude targets drop by the glideslope's 1.3 km. The decision is taken before the
   circle and latched: a guidance that changes its geometry back and forth is worse than either geometry. A first
   version lowered only the energy target, not the altitude. The vehicle then tracked an altitude 1.3 km too high,
   bled its speed to 46 m/s and crashed: the same trap as lesson 1, in another form.
4. **The max-L/D glide holds an angle of attack, not a path.** At the dynamic pressure of a low or fast interface,
   the best-L/D angle of attack gives more lift than weight, and the vehicle zooms. That is the phugoid, the slow
   exchange of speed and height, left to itself. The "2 km low" and "Mach 2.8" cases climbed until the dynamic
   pressure fell to 0.9 kPa and the angle of attack hit its 16° limit. The low-dynamic-pressure guard acted on the
   sink-rate command, which the max-L/D glide was ignoring. Now, below 1.5 kPa, the angle of attack is the lower
   of the best-L/D one and the one the path loop asks for, so the guard has the last word. The minimum dynamic
   pressure in those cases rose to 1.1–1.2 kPa, and the peak angle of attack fell from 16° to 13–14°.
   In control terms: a mode that opens an outer loop (the path) must keep the protections that loop carried.

### 25.7 Results

![The nominal TAEM](docs/waverider_taem_nominal.png)

*The nominal descent. Top: ground track with the heading-alignment circle, and altitude and energy height against
range to go, with the I-loads (dashed). Bottom, against time from the interface: Mach and dynamic pressure; angle of
attack (commanded dotted) and bank; the three pitch effectors; the onboard elevon power and pitch stiffness the law
divides by.*

The nominal descent follows its reference to within 650 m of energy height. It takes 497 s to the circle and 520 s to
the hand-over, at 3.5–7.5 kPa and α 0.4–6.1°, with at most 22° of bank. The elevons stay within 3.6° of
neutral. Below the plots, the pitch effectors tell the trim story. Supersonic, the body flap sits at its −20° limit
to trim the airframe (chapter 23). Through Mach 1.3 it travels to about +8°, as the centre of pressure moves, and back towards 0° by the hand-over. The elevons
meanwhile stay within a few degrees of neutral, keeping their travel for control. The onboard model's
pitch stiffness M_α (red) grows from about −2 s⁻² (stable) at the interface to +20 s⁻² transonic and +37 s⁻² at the
hand-over. The law cancels it in every cycle. The hand-over to chapter 24's outer glideslope is 22 m off the
centreline and 17 m above the glideslope at 111 m/s, against a target of 110. Touchdown follows 437 m past the
threshold at 0.97 m/s of sink.

![Every TAEM case](docs/waverider_taem_cases.png)

*Twenty-one cases: energy and interface errors (blue), approach direction (green), winds (purple), airframe errors
the onboard model does not know about (orange). Top right: the energy error against range to go, with the S-turn and
max-L/D thresholds (dashed). Bottom: height above the glideslope and equivalent airspeed at the hand-over, and the
touchdown sink rate.*

| Case | Energy actions | Peak energy error | Min q̄ | Peak α | Peak bank | Hand-over: height above glideslope, EAS | Touchdown sink | Stop |
|---|---|---|---|---|---|---|---|---|
| nominal | | 0.7 km | 3.5 kPa | 6.1° | 22° | +17 m, 111 m/s | 0.97 m/s | 1,010 m |
| 35 km too close | S-turn | 5.7 km | 2.2 kPa | 12.2° | 45° | +9 m, 110 m/s | 0.93 m/s | 1,009 m |
| 25 km too far | max L/D | 14.9 km | 1.3 kPa | 13.1° | 22° | −59 m, 110 m/s | 1.02 m/s | 1,012 m |
| 30 km too far | max L/D, MEP | 17.4 km | 1.3 kPa | 13.1° | 10° | +112 m, 75 m/s | 0.96 m/s | 1,050 m |
| 30 km too far, MEP disabled | max L/D | 17.4 km | 1.3 kPa | 13.1° | 10° | −304 m, 74 m/s | crashes short | |
| from the north-east (bearing 60°) | | 0.6 km | 3.5 kPa | 6.1° | 24° | +8 m, 110 m/s | 1.03 m/s | 1,009 m |
| from the south-west (bearing 240°) | | 0.7 km | 3.5 kPa | 6.1° | 23° | +13 m, 110 m/s | 1.03 m/s | 1,009 m |
| headwind 15 m/s | max L/D | 3.4 km | 2.1 kPa | 12.0° | 19° | +471 m, 114 m/s | 0.81 m/s | 751 m |
| tailwind 15 m/s | | 1.9 km | 3.5 kPa | 6.0° | 28° | −408 m, 115 m/s | 0.80 m/s | 1,544 m |
| crosswind 8 m/s | | 0.9 km | 3.5 kPa | 6.2° | 22° | +5 m, 111 m/s | 1.02 m/s | 1,016 m |
| headwind 10 + crosswind 8 m/s | max L/D | 2.8 km | 2.3 kPa | 12.1° | 20° | +351 m, 112 m/s | 0.92 m/s | 902 m |
| 2 km high | S-turn | 4.6 km | 2.4 kPa | 12.2° | 45° | +17 m, 111 m/s | 0.75 m/s | 1,010 m |
| 2 km low | max L/D | 6.8 km | 1.1 kPa | 13.0° | 22° | +17 m, 111 m/s | 0.98 m/s | 1,010 m |
| Mach 2.8 | max L/D | 7.6 km | 1.2 kPa | 14.0° | 24° | +9 m, 110 m/s | 0.88 m/s | 1,010 m |
| Mach 2.2 | max L/D | 7.6 km | 1.4 kPa | 13.0° | 22° | +17 m, 111 m/s | 0.95 m/s | 1,010 m |
| airframe 1.5 × as unstable | | 0.7 km | 3.5 kPa | 6.0° | 22° | +8 m, 111 m/s | 0.82 m/s | 1,003 m |
| pitching moment +0.005 | | 0.6 km | 3.4 kPa | 5.7° | 22° | +42 m, 111 m/s | 0.92 m/s | 1,020 m |
| pitching moment −0.005 | | 0.6 km | 3.5 kPa | 6.5° | 22° | −7 m, 110 m/s | 1.08 m/s | 995 m |
| lift 10 % low | | 0.7 km | 3.6 kPa | 6.5° | 21° | −17 m, 109 m/s | 1.61 m/s | 960 m |
| drag 15 % high | max L/D | 4.0 km | 1.7 kPa | 12.1° | 21° | −164 m, 107 m/s | 2.23 m/s | 851 m |
| drag 15 % low | | 1.8 km | 3.6 kPa | 5.4° | 25° | +20 m, 119 m/s | 0.87 m/s | 1,186 m |

(Peak energy errors far out are large by design: the thresholds grow with range to go. The stop is measured from the
threshold, on a 2.5 km runway.)

Twenty of the twenty-one cases land. The one that does not is the comparison case with the minimum entry point
switched off. What the cases say, from a control point of view:

- **The pitch law needed nothing new across the envelope.** The largest elevon deflection was 19° (the north-east
  approach), and most cases stay under 10°. The airframe errors that mattered on the
  approach, 1.5 times the instability and pitching-moment offsets, barely show in TAEM. The integrator takes the
  offset, and the α feedback cancels the stiffness the model predicts. The one place the law was in trouble, Mach
  2.8, was an actuator-rate problem, and the floor on the elevon power fixed it (25.2).
- **The energy cases exercise each mode.** S-turns take the excess in "35 km too close" and "2 km high", at the
  45° bank limit. Max-L/D glides recover the deficits of 25 km too far, the slow and fast interfaces, a 15 m/s
  headwind and 15 % more drag. At 30 km too far even the glide cannot. The minimum entry point lands it, by asking for a glideslope
  1.3 km lower. Without it, the same descent reaches the glideslope 304 m low at 74 m/s and does not make the runway.
- **Energy errors carried into the approach cost touchdown margin, not control.** Drag 15 % high hands over 164 m
  low and lands at 2.2 m/s of sink, the hardest touchdown, still under a typical 3 m/s gear limit. The same error
  cost 2.0 m/s in chapter 24's approach alone. Lift 10 % low lands at 1.6 m/s. The winds hand over high (headwind)
  or low (tailwind) by 400–470 m. Chapter 24's glideslope capture absorbs that, and the touchdowns are among the
  softest.
- **The max-L/D glide arrives slow.** In the 30 km case the vehicle reaches the glideslope at 75 m/s instead of 110.
  It flew the best-L/D speed to the end, because that is what stretches the glide. Chapter 24's approach trades
  the excess height for speed on the 18° glideslope. It is the one case where the hand-over speed is far from
  the target, and it still lands normally.

### 25.8 What is assumed, and what comes next

- **Truth navigation**, as in chapter 24. TAEM adds air data at Mach 2.5 to the sensor list: α, β and dynamic
  pressure feed the scheduling, the guidance and the wind estimate.
- **A steady wind, no turbulence**, constant with height. Real winds aloft at 20–30 km reach 50 m/s or more and
  change with height. The wind estimate (ground velocity minus air velocity, filtered over 10 s) would see that.
  Whether the energy margins hold is a question for a wind-profile study.
- **The reference is fixed at 3.5 kPa from Mach 2.5.** The interface state is chapter 24's landing mass and CG; the
  entry will hand over a slightly different vehicle (propellant used for attitude control in the entry).
- **The roll margin above Mach 2.4 was 40–41°** (25.2). Since chapter 26 the roll gain is scheduled on Mach, and
  the margin is 42° at Mach 2.8 and 48–51° from Mach 2.5 to 2.0 (26.7).
- **A bug found on the way.** The waverider's standard atmosphere in `lv/wr_vehicle.py` was isothermal above 11 km,
  which is correct only up to 20 km. Above that the real atmosphere warms. The density was off by up to 1.4 %
  (at 25 km). It now follows the US 1976 atmosphere to 47 km, unchanged below 20 km, so chapter 24's results are not
  affected.

Next for the waverider: the entry, from orbit to the TAEM interface, where the vehicle's hypersonic design point and
the onboard model's tables meet the HL-20's drag-tracking guidance. Chapter 26 flies it.

```
./build.sh                                              # builds build/mil/libwr_alg.so (with fsw/taem_geo.c)
python3 lv/wr_control.py --taem                         # the linear analysis along TAEM and docs/waverider_taem_control.png
PYTHONPATH=.pylib python3 lv/wr_taem.py                 # one TAEM descent and landing (options: --bearing, --dr, --dh, --dm,
                                                        #   --wind-head, --wind-cross, --q-taem, --ref-only, --set k=v)
PYTHONPATH=.pylib python3 lv/wr_taem_campaign.py        # the campaign and the chapter's figures
```

## 26. Bringing the waverider in from orbit: hypersonic entry (step 22)

Chapters 24 and 25 flew the waverider from Mach 2.5 to the stop. This chapter adds the start of the return: from the
**entry interface** (120 km, 7.5 km/s, 11,800 km from the runway) to the **TAEM interface** (Mach 2.5 at 33 km),
36 minutes of flight. Then chapter 25's TAEM and chapter 24's landing take over in the same simulation. For the first
time the waverider flies the whole way down, from the edge of space to the stop, on its own flight software.

![The waverider at peak heating, in the CesiumJS viewer](docs/cv_wr_peakheat.jpg)

*The nominal flight at peak heating (80.6 km, Mach 26.4, α 26°), in the CesiumJS viewer of chapter 21 (21.4). The lower
surface faces the flow, and the fins sit in the body's shadow. The orange line is the path flown so far. The head-up
readout is the simulation's.*

The guidance is the HL-20's (chapter 16): drag tracking, the Shuttle's concept. The new problem is underneath, in
attitude control. At entry angle of attack this airframe has a trait the HL-20 had in a milder form: **its
ailerons yaw it the wrong way, 2.4 times more than they roll it** (the HL-20's: 1.25 times, 16.6). A roll command on
the ailerons alone turns into sideslip and a departure in 15 seconds (26.5). The fins that would fix that are in the
body's shadow until Mach 6. So the entry's
control law is mostly about which effector may do what, when, and who cleans up after it.

Navigation is truth, as in chapters 24 and 25. Section 26.9 describes what a real waverider would carry to get it.

The pieces:

- `fsw/wr_ent.c` (new): the waverider's entry flight software, in C99. It holds guidance, the rate loops and the
  allocation to jets, elevons, body flap and rudders. It is built into the same library as chapters 24 and 25
  (`libwr_alg.so`).
- `fsw/ent_common.c` (new, shared): the jet selection and pulse modulation, frame helpers and the Earth model. They
  were moved out of the HL-20's `fsw/sp_ent.c`. The HL-20's entry is bit-identical before and after the move (same
  CSV checksum).
- `lv/wr_ent.py`: one flight in JSBSim, from the entry interface through TAEM and landing to the stop.
  `--replay` also writes the replay log the viewers read.
- `lv/wr_ent_campaign.py` runs the 20-case campaign and draws the figures (`lv/wr_ent_figs.py`).
- `lv/wr_ent_control.py`: the linear analysis along the entry.
- `lv/wr_ent_reversal.py`: the bank reversal flown four ways (26.5).
- `docs/wr_entry_sketches.py`: the avionics figures of 26.9.

### 26.1 What the entry asks of the vehicle

The job is the HL-20's (16.1): shed 97 % of the kinetic energy, keep the nose and the structure within their limits,
and arrive at the TAEM interface at the right energy, heading for the heading-alignment circle. The two vehicles
side by side, on their nominal flights:

| | HL-20 (chapter 16) | Waverider |
|---|---|---|
| Nose radius | 0.10 m | 40 mm (sharp: chapter 22) |
| Entry α, trimmed L/D | 26°, 1.4 | 26°, 1.35–1.40 |
| L/D at its best | 3.2 (subsonic, clean) | 2.8–2.9 at α 4–6° (hypersonic: its design point) |
| Peak nose heating | 125 W/cm² | 150 W/cm² (the profile is capped at 160) |
| Peak load, dynamic pressure | 1.33 g, 6.6 kPa | 1.91 g, 4.6 kPa (7.4 kPa in TAEM) |
| Entry interface to TAEM | 12,040 km, 36 min | 11,830 km, 36 min |
| Bank reversals | 4 | 7 |
| Jet impulse | 353 N·s (0.16 kg) | 672 N·s (0.31 kg) |
| At the TAEM interface | 6.0 km past the end point, heading 19° off | 3.9 km short, heading 1° off |

Two things in this table are worth a pause:

- **At entry angle of attack the waverider is no better than the lifting body.** Its L/D of 2.9 exists only at
  α 4–6°, near its design condition, where the shock sits on the leading edges and keeps the high pressure under
  the vehicle (22.1). At α 26° the shock no longer lies along the edges, the high-pressure air spills round them,
  and the vehicle is little more than a flat plate at incidence. The waverider flies the hot part of its entry like any other
  lifting body. Its shape pays off at the end, below Mach 5, as it pitches down to its design point: there it can
  stretch the glide by a factor of two (26.3).
- **A sharp nose runs hot.** Stagnation heating goes as 1/√(nose radius) (22.1). The 40 mm cap is 2.5 times
  sharper than the HL-20's nose, and the guidance profile is capped at what its ceramic takes.

### 26.2 The plant at hypersonic speed: what the control has to deal with

Linearised along the nominal flight (`lv/wr_ent_control.py`), the airframe alone:

| Speed | Altitude | Mach | α | q̄ | Dutch roll (open loop) | LCDP | Nδa/Lδa |
|---|---|---|---|---|---|---|---|
| 7,300 m/s | 87.5 km | 26.6 | 26° | 0.14 kPa | 1.5 rad/s, ζ 0.000 | −0.0023 | −2.4 |
| 5,500 m/s | 71.8 km | 18.7 | 26° | 0.97 kPa | 3.9 rad/s, ζ 0.000 | −0.0023 | −2.4 |
| 3,500 m/s | 62.5 km | 11.3 | 26° | 1.38 kPa | 4.7 rad/s, ζ 0.001 | −0.0023 | −2.4 |
| 1,800 m/s | 45.0 km | 5.5 | 16° | 3.18 kPa | 5.7 rad/s, ζ 0.003 | −0.0001 | −2.3 |
| 1,000 m/s | 34.8 km | 3.2 | 8° | 4.36 kPa | 5.9 rad/s, ζ 0.006 | +0.0038 | −2.2 |
| 800 m/s | 33.2 km | 2.6 | 5° | 3.61 kPa | 5.6 rad/s, ζ 0.008 | +0.0058 | −1.5 |

From a control engineer's side:

- **Pitch is easy.** Cmα is negative at every hypersonic Mach (23.5): the airframe is stable in pitch, unlike on the
  approach (chapter 24). The elevons trim it about a schedule from the onboard tables. The body flap stays at −20°:
  at every Mach and α of the entry it trims nose-up, so the elevons stay near the middle of their travel (23.2).
- **The trim jumps between Mach 2.8 and 2.5.** The onboard tables blend the hypersonic panel model into the
  supersonic one there (23.3). The elevon trim moves by 10° within a few seconds of flight. A coarse speed grid in the
  trim I-load made α diverge there on the first flights (26.10). The grid is now dense below 2 km/s.
- **The Dutch roll is undamped above Mach 4** (ζ 0.000 to 0.009). The directional stability is positive
  (Cnβ,dyn ≈ +0.01), so it oscillates rather than diverges. But nothing in the airframe damps it, and every
  disturbance stays. The yaw rate loop is what damps it (26.6).
- **The ailerons yaw it the wrong way, and more than they roll it.** Differential elevon deflection on a slender
  delta at high α makes a yawing moment 2.4 times the rolling moment, of the adverse sign (Nδa/Lδa ≈ −2.4). The
  lateral-control departure parameter combines this with the airframe's own lateral derivatives:

  LCDP = Cnβ − Clβ · Cnδa / Clδa

  If it is negative, a roll command on the ailerons alone produces a roll the *other way*: the adverse yaw makes
  sideslip, and the dihedral effect of the sideslip out-rolls the ailerons. It is −0.0023 above Mach 5, and turns
  positive only below Mach 5 as α comes down. Section 26.5 flies the consequence.
- **The rudders are blind.** At α 26° the fins on the upper surface are in the body's shadow. The panel model gives
  them almost no force, as Newtonian flow would (23.3). They come out of the shadow below about 1,800 m/s
  (Mach 6) as α falls.

For yaw above Mach 6, that leaves the jets: two 5 N jets each way, about 11 N·m on a vehicle with
I<sub>zz</sub> ≈ 94 kg m², or 0.12 rad/s² of yaw acceleration.

### 26.3 Guidance: the HL-20's drag tracking, re-shaped

The guidance follows 16.4 in structure. A summary for the reader who skipped chapter 16:

1. **Drag is range.** With the drag acceleration D known as a function of speed V, the range flown from V down to
   the end speed is ∫ V dV / D. Fly a drag profile and you fly a known range.
2. **The profile has walls** (16.3). At each speed there is a density, and so a drag, at which the nose reaches its
   heating limit, the structure its dynamic pressure or load limit, and below which the vehicle cannot hold
   itself up even banked level (the equilibrium glide, the ceiling). The reference drag stays inside them.
3. **The range factor.** Once a second the guidance scales the profile by a factor k, found by bisection, so that
   its predicted range equals the range to go.
4. **The bank sets the drag.** A drag-tracking law turns the drag error and the sink-rate error into a vertical L/D
   command, (L/D)·cos σ. The bank magnitude follows from it. The bank's *sign* turns the vehicle: it flips (a bank
   reversal) when the heading error to the target leaves a deadband.

![The nominal entry](docs/wr_entry_nominal.png)

*The nominal entry. Top left: the ground track, with the seven reversals. Top right: the flight in the corridor
(heating, dynamic pressure and load walls below, the equilibrium-glide ceiling above). Middle left: drag against its
reference. Middle right: bank and heading error. Bottom: heating, dynamic pressure and load; α against its profile
with the elevons and the sideslip; who flies each axis (the surfaces' shares) with the jet impulse.*

What had to change for the waverider:

- **The α profile stays high for long.** The waverider holds 26° to 3 km/s, comes down to 12° at 1.3 km/s, and only
  then goes to its design point (4.5° at the interface, 760 m/s). Pitching down earlier raises the L/D sooner, and
  near the end the guidance cannot bank enough of it away: on the first flights, with an earlier pitch-down, the
  vehicle overflew the interface by 23 km.
- **The reference sink rate knows the drag coefficient changes.** The bank law needs the sink rate that keeps the
  drag on its reference. With density exponential in altitude (scale height H),

  ḣ<sub>ref</sub> = −H · (dD/dV · V̇/D − 2V̇/V − dC<sub>D</sub>/dV · V̇/C<sub>D</sub>)

  The last term is new. The HL-20's C<sub>D</sub> hardly changed with speed. The waverider's halves as it pitches
  from 26° to 12°, and without the term the law asks for the wrong sink rate exactly where the range is decided.
- **The transition is linear in total energy.** Below 1.5 km/s the reference drag goes linearly from the glide's
  value to TAEM's, in specific energy E = V²/2 + g·h, not in kinetic energy alone. At 38 km and 1.5 km/s, the
  potential energy is a third of the total. The range of an energy-linear profile has a closed form,
  (E − E<sub>T</sub>) · ln(D/D<sub>T</sub>) / (D − D<sub>T</sub>), and the transition solves it for D.
- **The range is measured as TAEM measures it.** The entry's target is the start of chapter 25's reference, 137.9 km
  from the runway, measured around the heading-alignment circle. The vehicle is placed in the runway's frame by
  distance and bearing from the circle's exit point. Then TAEM's own range function (`taem_geo.c`) gives the range
  around the nearer circle, and the reference start is subtracted. With a great-circle range instead, the entry
  arrived at a different place from where TAEM thought it started. TAEM's peak energy error was 4.7 km. Measured
  TAEM's way it fell to 1.5 km (2.0 km in the final software).
- **A tighter heading deadband at the end** (10°, from 17.5° on the first flights). With the wider band the vehicle
  arrived with a 20–26° heading error, every time on the same side. TAEM can turn it, but the turn costs energy,
  and at Mach 2.5 it is the hand-over that hurts (26.7).
- **Faster reversals at low speed.** The bank rate limit is 5°/s above 3 km/s and 15°/s below 1.5 km/s. A reversal
  at 5°/s through ±50° takes 20 s, a long time with the lift vector pointing nowhere useful. In the transition
  the drag averaged about 6 m/s² against a reference of 9, and the vehicle overshot by up to 17 km across the
  campaign. Once the ailerons are strong and the yaw jets have help (rudders), the reversals can be
  faster.

![The transition, in the CesiumJS viewer](docs/cv_wr_transition.jpg)

*The transition in the CesiumJS viewer: Mach 3.0 at 34 km, just after the seventh and last reversal, the nose coming
down towards the design point. 25 seconds later the speed reaches 760 m/s and TAEM takes over.*

### 26.4 Attitude control: one rate loop, four kinds of effector

The structure is the HL-20's (16.6), with one more effector class to share the work:

```
 guidance                        rate command (about the velocity vector)          allocation
 σ_cmd ──► σ̇ = k·(σ_cmd − σ),      ω_c = σ̇·v̂ + [0, kα·eα + kiα·∫eα, kβ·β]     τ = I·k_w·(ω_c − ω)  ─┬─► pitch: elevons about the trim
 α_cmd     limited 5..15°/s               + the turn's own rate (feedforward)    (+ ∫ on pitch)       │          I-load, weight w_p(q̄)
 (I-load)                                                                                             ├─► yaw: rudders, weight w_y(V)
                                                                                                      ├─► roll: ailerons, weight w_r(q̄),
                                                                                                      │         limited by what yaw is left
                                                                                                      └─► jets: everything left over,
                                                                                                                incl. the ailerons' yaw
```

- **Roll about the velocity vector.** Banking at high α must turn the vehicle about its velocity, not about its
  body x axis. Otherwise α trades into sideslip during the roll. The rate command is σ̇ times the unit velocity
  vector in body axes. At α 26° that is 90 % body roll and 44 % body yaw.
- **Three rate loops with their own bandwidths**: k<sub>w</sub> = 2, 1, 3 rad/s (roll, pitch, yaw). They are
  proportional, with an integrator on pitch only, because pitch has a trim to hold. The yaw loop is the fastest
  because it is the one that damps the Dutch roll (26.6).
- **The torque demand is shared out.** Each surface takes the axis's demand times its weight. The weight rises from
  0 to 1 with dynamic pressure (pitch 0.3–0.7 kPa, roll 0.3–1.0 kPa) or, for the rudders, as the speed falls
  (1,800 to 1,200 m/s). The jets take what is left. Over the flight the work moves from the jets to the surfaces
  (bottom right of the figure above).
- **The jets clean up after the ailerons.** Whatever yaw the ailerons make is added to the yaw the jets must
  produce (τ<sub>jets,z</sub> = τ<sub>z</sub> − τ<sub>ailerons,z</sub> − τ<sub>rudders,z</sub>), as on the HL-20
  (16.6) and as the Shuttle flew. This line is what keeps the negative LCDP from mattering.
- **And the ailerons are limited to what can be cleaned up.** The aileron deflection is limited so that its
  adverse yaw stays within 60 % of the yaw jets' capacity, plus what the rudders can give.
- **The jets fire by pulse modulation** (`ent_common.c`, from the HL-20). Each cycle a jet group gets an on-time
  proportional to its axis's residual torque, with a 4 ms minimum on-time and a rate deadband of 0.3°/s.
- **Dynamic pressure is estimated from the drag.** The weights and the gain scheduling need q̄. There is no air data
  above Mach 5 (26.9). The accelerometers measure the drag, and q̄ = m·D / (S·C<sub>D</sub>(α)), with C<sub>D</sub>
  from the onboard tables. The first version used the hypersonic table alone and read q̄ twice too high near
  Mach 3. That doubled the loop gains (26.10). The table is now corrected by the Mach effect along the profile.
- **The speedbrake opens before TAEM.** Below 1,200 m/s the rudders split to 15°, so that TAEM starts with its
  speedbrake at the nominal setting.

### 26.5 The ailerons that yaw the wrong way: a reversal flown four ways

![A bank reversal at Mach 17, flown four ways](docs/wr_entry_reversal.png)

*One bank reversal from the same state of the nominal flight (V 5,000 m/s, 69 km, α 26°, q̄ 1.2 kPa, bank
flipped from +44° to −44°, so the guidance reverses at once). A: the nominal law. B: ailerons only (no jets, no
limit). C: three times the reversal rate (15°/s), ailerons unlimited. D: the same with the limit. Dashed lines in
the lower left: the aileron limit.*

`lv/wr_ent_reversal.py` asks what each part of the allocation is for:

| Case | Bank error after 30 s | Peak sideslip | Peak aileron | Jet impulse |
|---|---|---|---|---|
| A: nominal (5°/s, ailerons limited) | 3.2° | 0.1° | 1.3° | 17 N·s |
| B: ailerons alone (no jets, no limit) | departs at 14 s | 16.6° | 12.2° | 0 |
| C: 15°/s, ailerons unlimited | 1.5° | 0.7° | 3.9° | 38 N·s |
| D: 15°/s, ailerons limited | 1.5° | 0.7° | 3.1° | 38 N·s |

- **B is the negative LCDP, live.** The command asks for a roll from −44° to +44°. The ailerons deflect for it, and
  the bank goes the other way: past −90°, then −170°. The sideslip builds to 17° and the flight is lost. This is not
  an instability of the loop in the usual sense. The *sign of the plant's steady response* to the effector is the
  opposite of what the controller assumes. No gain fixes that, because a higher gain only drives the wrong way
  harder.
- **With the jets on, the ailerons hardly matter here.** C and D fly the same reversal three times faster with no
  trouble. In C the unlimited ailerons peak at only 3.9°: the rate loop's roll demand is small, and the jets carry
  much of it at this dynamic pressure. The limit binds only for an instant. Across the 20-case campaign the
  ailerons never exceed 2.1°, and the limit is reached in one sample out of 3,000. **What keeps the vehicle
  coordinated is the jets cancelling the aileron's yaw** (26.4). The limit is a guard, for flights where the roll
  demand is larger than any the campaign produced.
- **The price of speed is jet impulse.** Three times the reversal rate costs twice the impulse (38 N·s against 17).
  Seven reversals at 15°/s throughout the entry would cost about 150 N·s more of hydrazine. That is why the rate
  stays at 5°/s until the surfaces have help, and rises only in the transition, where the reversals decide the
  range (26.3).

![A bank reversal in the CesiumJS viewer](docs/cv_wr_reversal.jpg)

*The first reversal of the nominal flight in the CesiumJS viewer (Mach 23, 78.6 km), the vehicle rolling about its
velocity vector, nose high at α 26°.*

### 26.6 Margins along the entry

![Linear analysis along the entry](docs/wr_entry_control.png)

*Loop-at-a-time margins along the nominal flight, each loop broken at its axis's moment demand (jets as ideal torques,
a 60 Hz zero-order hold, a 40 rad/s actuator lag). Top: phase and delay margins. Bottom left: upper gain margins.
Bottom right: who flies each axis, and the LCDP.*

| | Range along the entry |
|---|---|
| Phase margin, pitch | 49–74° (lowest at 6,500 m/s, where the elevons are half in) |
| Phase margin, roll | 61–130° |
| Phase margin, yaw | 77–122° |
| Delay margin | ≥ 150 ms (yaw, once the rudders take over below Mach 4) |
| Upper gain margin | ×7.6 or more (yaw on the rudders), ×30 or more elsewhere |
| Closed-loop Dutch roll | damping 0.29–0.34 (open loop 0.000–0.008) |

- **The yaw bandwidth buys the Dutch-roll damping.** With k<sub>w</sub> = 1, 1, 1 rad/s the closed-loop Dutch roll
  was damped at only 0.14–0.19. Raising yaw to 3 rad/s brings it to 0.30–0.34. Roll went to 2 rad/s, and the
  margins stayed above 49° throughout.
- **A trap in reading the plots: the roll "crossover" at 4–5 rad/s is the Dutch-roll peak.** Loop-at-a-time, with
  the yaw loop closed, the roll loop's gain crosses 1 near the Dutch-roll frequency, where the yaw loop's response
  shapes the roll. The margin there is large (90°+), but it is the coupled mode's, not the roll loop's own.
- **Slow modes are left to guidance.** At 800 m/s the closed attitude loops leave two slow unstable roots
  (0.02 rad/s, time constants of about a minute). At that speed they belong to the path (the slow speed and
  flight-path dynamics every airframe has), which the guidance closes, as it closes the drag. The analysis judges
  the attitude loops only on modes faster than 0.2 rad/s.
- **The yaw gain margin falls to ×7.6 below Mach 4,** when the rudders take the yaw axis. Rudder power per degree is
  large there, and the yaw loop's gain is scheduled by the onboard rudder table. A factor of 7.6 still covers a
  generous table error.

### 26.7 The hand-over to TAEM, and a margin that was too thin

The entry ends when the speed reaches 760 m/s (Mach 2.5). Then chapter 25's software starts. On the first campaign
it crashed one case 5 seconds after the hand-over: normal force +10 %.

Finding why took one wrong guess and two measurements:

- **The guess: a body-flap trim mismatch.** The entry holds the body flap at −20°. TAEM schedules its own. A large
  jump at the hand-over would kick the pitch. The logs disproved this: TAEM's body-flap trim at the hand-over is
  −19.7° to −19.8°.
- **The first measurement: the entry handed over with a heading error.** TAEM rolled at once, at its roll-rate
  limit (bank command −7.4°, roll-rate command −0.17 rad/s), in the same second as its own first-cycle pitch kick.
  The standalone TAEM campaign (chapter 25) always started on heading, so it had never asked for this.
- **The second: TAEM's roll loop was at its thinnest exactly there.** Chapter 25 had flagged the phase margin,
  40–41° above Mach 2.4 (25.8). The delay margin at Mach 2.5 turned out to be 56 ms. A sharp roll command at the weakest point of
  the roll loop, together with the pitch transient, took the vehicle out.

The fix is the one 25.8 proposed: the roll gain is scheduled on Mach in `fsw/wr_alg.c`. It is 10 below Mach 2.0, as
before, and 7 above Mach 2.4, blended in between:

| Mach | Roll phase margin, before | Roll phase margin, after | Roll delay margin, before → after |
|---|---|---|---|
| 2.8 | 40° | 42° | → 129 ms |
| 2.5 | 41° | 50° | 56 → 118 ms |
| 2.2 | | 51° | |
| 2.0 | | 48° | |

Pitch and yaw are unchanged, and so is everything subsonic. The case now lands (515 m past the threshold, 0.61 m/s
sink, sideslip under 0.2°). Chapter 24's landing is unchanged (437 m, 0.77 m/s), and chapter 25's campaign gives
the same 20 of 21.

The lesson is a system one. **Two loops that each pass their own campaign can fail at the joint.** Each campaign
started the other phase from an idealised state. Flying the chain end to end found the case neither did.

![The waverider in TAEM, in the CesiumJS viewer](docs/cv_wr_taem.jpg)

*Three minutes after the hand-over, in TAEM: Mach 0.81 at 17.7 km, on its way to the heading-alignment circle.*

### 26.8 Results

![Every case of the campaign](docs/wr_entry_cases.png)

*The campaign. Top: drag against speed (each case flies its own profile, scaled by its range factor) and the range
to go. Bottom: range left at the TAEM interface, TAEM's peak energy error, peak nose heating and touchdown sink.*

The campaign (`lv/wr_ent_campaign.py`) flies 20 cases from the entry interface to the stop: approach directions,
deorbit burns, entry-interface offsets, burn errors, density and aerodynamic errors. **All 20 land.**

| | Nominal | Range over the campaign |
|---|---|---|
| Entry interface to TAEM interface | 11,830 km | 11,140–12,370 km |
| Peak nose heating | 150 W/cm² | 125–186 W/cm² |
| Peak dynamic pressure | 4.6 kPa | 4.2–5.0 kPa |
| Peak load | 1.91 g | 1.69–2.24 g |
| Peak sideslip | 0.3° | 0.2–0.4° |
| Bank reversals | 7 | 5–8 |
| Jet impulse | 672 N·s | 475–2,685 N·s |
| At the TAEM interface: range left | +3.9 km | +1.2 to +7.1 km (short) |
| Heading error | −1° | −8° to +6° |
| TAEM's peak energy error | 2.0 km | 1.8–3.7 km |
| Touchdown past the threshold | 437 m | 357–515 m |
| Sink at touchdown | 0.80 m/s | 0.62–1.75 m/s |
| Stop past the threshold | 1,010 m | 940–1,123 m |

What the cases teach:

- **The entry now always ends a few kilometres short,** never past the end point. Before the transition fixes (26.3)
  the cases overshot by 0.5–17 km. Short is the right side to miss on: TAEM can always fly a shorter way around the
  circle or S-turn, but it cannot make up energy it does not have. The remaining bias (+1 to +7 km, +4 nominal) is
  the next thing to remove.
- **Heating is set by the deorbit burn**, as for the HL-20 (16.8). A 130 m/s burn enters steeper and peaks at
  186 W/cm², above the profile's 160 cap. The cap governs the glide; the first pull-up comes before the guidance
  has control of the drag. A 105 m/s burn peaks at 125 W/cm².
- **Aerodynamic errors cost jets, not accuracy.** Normal force ±10 % and pitching moment ±0.002 land as accurately
  as the nominal, but use 1.6–2.7 kN·s of jet impulse, up to four times the nominal. 85–92 % of it is spent in the
  first 20 minutes, while the elevons are still weak: the jets hold the mistrim until the dynamic pressure gives
  the elevons their authority. 2.7 kN·s is 1.2 kg of hydrazine, still within the 4 kg tank.
- **The hardest touchdown comes from density, not the entry.** Density −15 % reaches the interface on range
  (+1.2 km) but low (31.8 km), hands over 19 m low to the glideslope, and lands at 1.75 m/s. That is under a typical
  3 m/s gear limit, and it is the same order as chapter 25's drag-high case.
- **The load limit is now respected everywhere.** Before the transition fixes, the pitching moment −0.002 case
  peaked at 2.79 g, above the profile's 2.5 g. It now peaks at 2.12 g.

![The track across the Great Australian Bight, in the CesiumJS viewer](docs/cv_wr_track.jpg)

*The nominal flight in the CesiumJS viewer, seen from far above: Mach 3.8 at 37 km, just after the fifth reversal,
coming in over the Great Australian Bight towards Woomera. Chapter 24 shows the same flight on its glideslope and at
touchdown, 47 minutes after the entry interface.*

### 26.9 The avionics of a waverider

Section 13.6 described the HL-20's avionics: what the entry does to the equipment, the units, their redundancy, and
the openings they need in the heat shield. A waverider carries the same kinds of equipment, for the same reasons.
What differs is where it can go and what it can see, because the shape is set by aerodynamics first.

Publicly, the avionics of real hypersonic gliders are thinly documented. X-51A (a scramjet demonstrator) and HTV-2
(a boost-glide test vehicle) were flown, but their equipment lists were not published in detail. What follows is the
general engineering of this class of vehicle, applied to this one. It is not a description of any flown system.

![The waverider's avionics, phase by phase](docs/wr_avionics_phases.png)

*Which sensors, links and effectors work in each phase, on the nominal flight's own timeline. Top: the nose heating
and the dynamic pressure from the logs. Effector rows: where the flight software's blend weights hand each axis from
the jets to the surfaces, and every jet firing of the flight as a tick. The sensor rows show what such a vehicle
carries. launchsim's waverider flies on the true state.*

**The equipment, unit by unit:**

| Unit | What it gives | Where | What is different on a waverider |
|---|---|---|---|
| 3 × IMU (gyros, accelerometers) | Attitude, rates, specific force: navigation from orbit to the stop, and the entry's drag measurement | Avionics bay, 0.9 m from the nose | The only sensor that works everywhere. The entry's q̄ comes from its accelerometers (26.4) |
| 2 × flight computer | Guidance, navigation, control; cross-strapped | Avionics bay, 0.6–0.8 m | None, but the bay is 10–14 cm deep (below) |
| 2 × star tracker | Inertial attitude, to align the IMUs before entry | Upper surface, behind windows | The upper surface is the leeward, cool side, so the windows are less of a problem than on the HL-20's top. Shutters close before entry |
| Satellite navigation | Position, velocity | Upper-surface antenna | Not fitted in launchsim. A real vehicle would carry it, mainly for the end of the flight. The plasma blocks it through most of the entry |
| Flush air data | α, β, q̄ from pressure ports | Lower forebody, behind the nose | The HL-20 puts its ports in the blunt nose cap. A 40 mm ceramic tip at 150 W/cm² has no room and no margin for holes. The ports move back onto the forebody ramp, where the local flow is still well behaved. They are useful from about Mach 5 |
| Landing aid | Angle and range to the runway | Lower forebody antenna | As the HL-20 |
| 2 × radar altimeter | Height above the ground below ~1.5 km | Lower surface, aft, behind RF windows in the tiles | As the HL-20 |
| S-band radio, recorder | Telemetry and command; the record of the blackout | Antennas on both surfaces | Blackout is long: 22 minutes assumed (below 90 km and faster than ~5 km/s). The upper-surface antenna, on the leeward side, may keep a link through part of it. That is not modelled |
| Reaction jets | Attitude above the air, yaw until Mach 4 | Two base pods | **More important than on the HL-20.** Yaw comes from the jets until the rudders unshadow at Mach 6. The jets also cancel the ailerons' adverse yaw (26.4). Losing a yaw jet pair above Mach 6 removes the vehicle's only yaw effector |
| Elevons, body flap, rudders (EMAs) | Pitch and roll; trim; yaw and speedbrake | Trailing edge, fins | The rudders take yaw at Mach 6–4, not at Mach 1 |
| Battery, power distribution | 28 V | Behind the avionics bay | As the HL-20 |

![Where the avionics go](docs/wr_avionics_layout.png)

*A proposed arrangement inside the mass budget (23.4 keeps the avionics as one 10 kg item at 0.85 m). Top: side view
on the centreline, at true scale, with the skin coloured by its thermal protection. Bottom left: plan view; triangles
mark apertures (pointing up: upper surface; down: lower). Bottom right: the body's depth along its length.*

**Packaging is the waverider's avionics problem.** A lifting body is fat everywhere. A waverider is a thin wedge:
5 cm deep at 0.3 m from the nose, 14 cm at the avionics bay, 48 cm only at the base. The heavy, deep items (tanks,
payload) go aft near the centre of gravity. The avionics would like to be near the CG too, because an IMU away from
the CG feels the rotation as acceleration. But aft is where the volume is. So the avionics take the forward bay, as
low-profile boxes, and share it with the nose gear. The nose ballast (4.4 kg of tungsten, 23.4) is the reminder that
the front of this shape is short of mass, never of heat.

**Failure tolerance is as the HL-20's.** From the deorbit burn on, there is no safe state until the vehicle stops.
The avionics must be fail-operational: three IMUs voted, two computers, two of each radio and radar. The one
vehicle-specific single point is the yaw jets above Mach 6. A real design would at least duplicate the yaw groups
on separate valves and tanks. Chapter 6 shows how launchsim treats jet faults on the launcher.

### 26.10 Lessons from getting it to fly

1. **A wrong onboard estimate doubles a gain.** α diverged near Mach 3–3.7 on the first flights. The dynamic-pressure
   estimate from the drag used the hypersonic C<sub>D</sub> table, which near Mach 3 is half the real value. q̄ read
   twice too high, and every gain scheduled on it halved. Two other causes compounded it: a speed grid too coarse at
   the trim jump (26.2), and a pitch integrator limit (100 N·m) that saturated. The fixes were a Mach correction of
   C<sub>D</sub> along the profile, a dense speed grid below 2 km/s, and the limit raised to 300 N·m.
2. **The range a guidance law predicts depends on the α it assumes.** With the α profile pitching down early, the
   vehicle overflew the interface by 23 km. An energy-based transition did not fix it. The fix was the α profile that
   stays high, together with the C<sub>D</sub>-rate term in the sink-rate reference (26.3).
3. **A deadband sized for one vehicle biases another.** The 17.5° heading deadband, inherited, left a 20–26° heading
   error at the interface, always on the same side. 10° removed it, at the cost of more reversals.
4. **Measure the target the way the next phase does.** A great-circle range to a fixed point 120 km out put the
   hand-over where TAEM did not expect it. Using TAEM's own range function cut TAEM's energy error by a factor of
   three (26.3).
5. **A reference held at its bound is not tracked.** In the transition the reference drag sat at its cap (9.1 m/s²),
   while the vehicle averaged about 6. Three causes: slow reversals, a drag loop too slow for a two-minute phase, and
   the reference's slope still feeding the sink-rate reference while the reference itself was clamped. The fixes were
   faster reversals at low speed, a faster drag loop in the transition (ω 0.08 rad/s, from 0.04), and a zero slope
   while clamped. Overshoot became a few kilometres short.
6. **Check a hypothesis against the log before writing the fix.** The TAEM crash (26.7) looked like a body-flap
   trim jump. The log said otherwise in one line, and the real cause was a margin chapter 25 had already measured.

### 26.11 What is assumed, and what comes next

- **Truth navigation**, as in chapters 24 and 25. The entry measures its drag from the true specific force. The
  stellar-inertial navigation of chapter 6, with IMU errors through a 36-minute blackout, is the obvious next step
  for the waverider's avionics.
- **No air data in the entry.** The flight software reads q̄ from the drag and has no measurement of α or β beyond
  the inertial ones (truth here). A flush air-data system from Mach 5 would give TAEM a wind estimate before the
  hand-over.
- **The blackout is assumed, not modelled**: below 90 km and faster than ~5 km/s.
- **Heating is the nose's stagnation point only.** The leading edges (C/SiC, 23.4) see their own peak, which is not
  computed. The temperatures in 26.9 are zone estimates from the material choice.
- **The entry ends 1–7 km short.** A small bias in the transition's range model; TAEM absorbs it.
- **TAEM's first-cycle pitch kick** is still there. A bumpless transfer (initialising TAEM's pitch integrator from
  the entry's last elevon command) is the clean fix.
- **The hydrazine budget is thin for model errors.** 2.7 kN·s in the worst case is 1.2 kg of 4. With a yaw-jet
  failure on top it would not be. A design would size the tank on these cases.
- **The aileron limit never bound in the campaign.** It is kept as a guard. Whether a real vehicle needs it depends
  on rolls larger than the campaign's, for example a reversal right after a gust.

```
./build.sh                                                   # builds build/mil/libwr_alg.so (with fsw/wr_ent.c, fsw/ent_common.c)
PYTHONPATH=.pylib python3 lv/wr_ent.py                       # one flight, entry interface to the stop (options: --dv, --az,
                                                             #   --range, --drange, --cross, --dgam, --rho, --kcx, --kcz, --dcm,
                                                             #   --set k=v, --entry-only, --replay results/wr_ent/replay.npz)
PYTHONPATH=.pylib python3 lv/wr_ent_campaign.py              # the campaign and the chapter's figures (--replot: figures only)
PYTHONPATH=.pylib python3 lv/wr_ent_control.py --run results/wr_ent_campaign/nominal/wr_entry.csv --fig docs/wr_entry_control.png
PYTHONPATH=.pylib python3 lv/wr_ent_reversal.py --fig docs/wr_entry_reversal.png
PYTHONPATH=.pylib python3 docs/wr_entry_sketches.py          # the avionics figures of 26.9 (from results/wr_ent)
python3 lv/cesium_view.py                                    # the viewer, now with the waverider's flight (--wr REPLAY)
```

---

## 27. From sketch to solid: the waverider's mechanical design (step 23)

Chapters 22 to 26 designed and flew the waverider as **surfaces and numbers**: a panel mesh for the aerodynamics, a
list of masses at stations, hinge lines, jet positions. None of it has to be physically buildable for the
simulation to run. A panel mesh can overlap itself, a control surface can be hinged where the body is 1 cm thick,
and the flight software never notices.

Mechanical design is where that stops. This chapter follows the waverider from those surfaces to a **solid model**:
a CAD model with real volumes, parts, gaps and mechanisms. It grows in steps, each ending in a model you can open in
FreeCAD and a set of checks against the simulation. Step 1, the outer shape, is done. As everywhere in this README,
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

![From the aerodynamic panel mesh to a solid](docs/wr_cad_steps.png)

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

![The outer mould line as a CAD solid](docs/wr_cad_oml.png)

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

![The fold near the tips](docs/wr_cad_fold.png)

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
mechanisms step (27.7) will have to pull the elevon's outer end inboard, or taper the flap. Either way that changes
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

![The step-18 shape and the fold-free one](docs/wr_cad_redesign.png)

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

**Re-flying chapters 22 to 26.** Everything downstream regenerates from the vehicle model. The first results: the
landing flies unchanged (touchdown 432 m past the threshold at 1.37 m/s, stop at 1005 m), and chapter 24's campaign
repeats its pattern, 18 of 20 cases landing, with the same two slow-actuator cases (30°/s and 20°/s) departing as the
linear analysis predicts. TAEM, the entry and the chapter 22 comparison are being re-flown; the chapters' numbers
will be updated with them.

### 27.5 Opening the model in FreeCAD

`cad/waverider_oml.step` holds six solids: `body` (with the fixed fins), `bf`, `elr`, `ell`, `rur` and `rul`,
coloured as in the pictures. Units are millimetres, in launchsim's structural frame: x aft from the nose, y right,
z up (z = 0 is the design cone's axis, above the vehicle). To look at it on another machine, pull the repository
there and open the file in FreeCAD (File → Open). Things worth doing with it:

- **Part → Cross-sections** along x shows the stations' shape, including the thin tips near the base.
- **Measure** the depth at the avionics bay (x = 850 mm: 148.6 mm) or the elevon's outer end.
- Hide `body` to see the flaps as the slabs of lower skin they are.

### 27.6 Step 2: what goes inside (first look)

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

![The inner mould line inside the outer](docs/wr_layout_iml.png)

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

![Cross-sections and the depth map](docs/wr_layout_sections.png)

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

![Layout 1](docs/wr_layout_first.png)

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
5° nose-down, so after main touchdown at about 11° of pitch it derotates through about 16°.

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

**Next: layout 2.** The units are now being packed around the skids. The propellant goes in one common-bulkhead tank
on the centreline in the deep aft volume (Ø 0.28 × 0.62 m, 32 litres, ending just ahead of the engine), and the rest
is placed around it. That arrangement, its interference checks, and the CG and nose ballast compared with the
budget's will be added here.

```
python3 lv/wr_layout.py                                       # the IML, layout 1, the checks and the figures of 27.6
```

### 27.7 What comes next

| Step | What | What it gives the simulation |
|---|---|---|
| 1 (done) | Outer mould line as a solid, checked against the aerodynamics | The volume correction, the fold and the redesign, the elevon span problem |
| 2 (in progress, 27.6) | Inner mould line and internal arrangement: thermal protection thickness inward, frames and spars, tanks, avionics, battery, gear wells; interference checks | Whether 210 kg fits in 0.29 m³; the CG and inertias from real geometry, compared with the mass budget's (23.4) |
| 3 | Structure and thermal protection sized on the entry's heat and loads: leading-edge parts at 40 mm radius, tiles and blankets, expansion gaps, hot or cold structure | The mass of the structure; where the IML loses depth |
| 4 | Mechanisms: hinges, coves and gap seals, actuators sized on the logged hinge moments and rates, gear retraction and doors | Actuator bandwidth and rate limits, surface areas that changed |
| 5 | Close the loop: CAD mass properties into `lv/wr_vehicle.py`, campaigns flown again | What the mechanical design costs the control system |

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
