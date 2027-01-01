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

> Chapters 3 to 27 are in [`chapters/`](chapters/), one file per chapter: GitHub stops rendering a markdown file past about 512 KB, and the single README had grown beyond that.


1. [Quick start](#1-quick-start)
2. [Repository layout](#2-repository-layout)
3. [Rocket primer: the ideas behind every piece](chapters/03-rocket-primer-the-ideas-behind-every.md#3-rocket-primer-the-ideas-behind-every-piece)
4. [The vehicle model](chapters/04-the-vehicle-model.md#4-the-vehicle-model)
   - [Reaction jets: where they go and how they are sized (4.5)](chapters/04-the-vehicle-model.md#45-reaction-jets)
   - [How the vehicle is built: system schematic, structure, manufacturing (4.6–4.11)](chapters/04-the-vehicle-model.md#46-the-vehicle-as-a-system-what-is-inside)
   - [Bending and slosh, and the bending filter (4.12)](chapters/04-the-vehicle-model.md#412-bending-and-slosh-step-8)
5. [The flight software](chapters/05-the-flight-software.md#5-the-flight-software)
6. [Avionics: sensors, navigation, FDIR and reaction jets](chapters/06-avionics-sensors-navigation-fdir-and-reaction.md#6-avionics-sensors-navigation-fdir-and-reaction-jets)
7. [The simulation harness](chapters/07-the-simulation-harness.md#7-the-simulation-harness)
8. [Results of the reference mission](chapters/08-results-of-the-reference-mission.md#8-results-of-the-reference-mission)
9. [Things that went wrong along the way (and what they teach)](chapters/09-things-that-went-wrong-along-the.md#9-things-that-went-wrong-along-the-way-and-what-they-teach)
10. [Known limits and next steps](chapters/10-known-limits-and-next-steps.md#10-known-limits-and-next-steps)
11. [Step 1: the J246 example](chapters/11-step-1-the-j246-example.md#11-step-1-the-j246-example)
12. [Coming home: a guided entry capsule (step 9)](chapters/12-coming-home-a-guided-entry-capsule.md#12-coming-home-a-guided-entry-capsule-step-9)
    - [Entry physics in six ideas (12.1)](chapters/12-coming-home-a-guided-entry-capsule.md#121-entry-physics-in-six-ideas)
    - [The flight software: modes, predictor-corrector guidance, bank reversals (12.4)](chapters/12-coming-home-a-guided-entry-capsule.md#124-the-flight-software)
13. [A spaceplane demonstrator: launch, entry, energy management, runway landing (step 10)](chapters/13-a-spaceplane-demonstrator-launch-entry-energy.md#13-a-spaceplane-demonstrator-launch-entry-energy-management-runway-landing-step-10)
    - [Does it close? The feasibility check (13.2)](chapters/13-a-spaceplane-demonstrator-launch-entry-energy.md#132-does-it-close-the-feasibility-check)
    - [The aerodynamic model: two regimes (13.4)](chapters/13-a-spaceplane-demonstrator-launch-entry-energy.md#134-the-aerodynamic-model-two-regimes)
    - [Flying qualities: trim, stability, modes (13.5)](chapters/13-a-spaceplane-demonstrator-launch-entry-energy.md#135-flying-qualities-trim-stability-modes)
    - [The avionics architecture (13.6)](chapters/13-a-spaceplane-demonstrator-launch-entry-energy.md#136-the-avionics-architecture)
14. [The spaceplane's approach and landing (step 11)](chapters/14-the-spaceplanes-approach-and-landing-step.md#14-the-spaceplanes-approach-and-landing-step-11)
    - [The pitch control: from flight-path loop to attitude command (14.3)](chapters/14-the-spaceplanes-approach-and-landing-step.md#143-the-pitch-control-from-flight-path-loop-to-attitude-command)
    - [The lateral control and the crosswind (14.4)](chapters/14-the-spaceplanes-approach-and-landing-step.md#144-the-lateral-control-and-the-crosswind)
    - [Results (14.7)](chapters/14-the-spaceplanes-approach-and-landing-step.md#147-results)
15. [Terminal-area energy management (step 12)](chapters/15-terminal-area-energy-management-step-12.md#15-terminal-area-energy-management-step-12)
    - [The geometry: the heading-alignment circle (15.2)](chapters/15-terminal-area-energy-management-step-12.md#152-the-geometry-the-heading-alignment-circle)
    - [Supersonic flight: four lessons (15.5)](chapters/15-terminal-area-energy-management-step-12.md#155-supersonic-flight-four-lessons)
    - [Results (15.8)](chapters/15-terminal-area-energy-management-step-12.md#158-results)
16. [Hypersonic entry (step 13)](chapters/16-hypersonic-entry-step-13.md#16-hypersonic-entry-step-13)
    - [The entry interface: what the deorbit burn sets (16.2)](chapters/16-hypersonic-entry-step-13.md#162-the-entry-interface-what-the-deorbit-burn-sets)
    - [The corridor (16.3)](chapters/16-hypersonic-entry-step-13.md#163-the-corridor)
    - [Guidance: drag is range (16.4)](chapters/16-hypersonic-entry-step-13.md#164-guidance-drag-is-range)
    - [Attitude control at hypersonic speed (16.6)](chapters/16-hypersonic-entry-step-13.md#166-attitude-control-at-hypersonic-speed)
    - [Lessons from getting it to fly (16.7)](chapters/16-hypersonic-entry-step-13.md#167-lessons-from-getting-it-to-fly)
    - [Results (16.8)](chapters/16-hypersonic-entry-step-13.md#168-results)
17. [The whole return: from orbit to the runway (step 14)](chapters/17-the-whole-return-from-orbit-to.md#17-the-whole-return-from-orbit-to-the-runway-step-14)
    - [The ground segment: deorbit planning (17.2)](chapters/17-the-whole-return-from-orbit-to.md#172-the-ground-segment-deorbit-planning)
    - [The flight software: deorbit modes (17.3)](chapters/17-the-whole-return-from-orbit-to.md#173-the-flight-software-deorbit-modes)
    - [Results (17.4)](chapters/17-the-whole-return-from-orbit-to.md#174-results)
    - [One flight from liftoff to the stop (17.5)](chapters/17-the-whole-return-from-orbit-to.md#175-one-flight-from-liftoff-to-the-stop)
    - [Planning on board (17.6)](chapters/17-the-whole-return-from-orbit-to.md#176-planning-on-board-the-vehicle-finds-its-own-way-home)
18. [The flight software as a flight program: cFS (step 15)](chapters/18-the-flight-software-as-a-flight.md#18-the-flight-software-as-a-flight-program-cfs-step-15)
19. [Processor in the loop: the flight software on an emulated LEON3 (step 15)](chapters/19-processor-in-the-loop-the-flight.md#19-processor-in-the-loop-the-flight-software-on-an-emulated-leon3-step-15); [its execution budget](chapters/19-processor-in-the-loop-the-flight.md#197-the-execution-budget-how-much-of-the-leon3-does-a-cycle-take)
20. [Seeing it: replay in FlightGear (step 16)](chapters/20-seeing-it-replay-in-flightgear-step.md#20-seeing-it-replay-in-flightgear-step-16)
21. [Seeing it on the globe: a CesiumJS viewer (step 17)](chapters/21-seeing-it-on-the-globe-a.md#21-seeing-it-on-the-globe-a-cesiumjs-viewer-step-17)
22. [A waverider instead of a lifting body? (step 18)](chapters/22-a-waverider-instead-of-a-lifting.md#22-a-waverider-instead-of-a-lifting-body-step-18)
23. [The waverider as a vehicle (step 19)](chapters/23-the-waverider-as-a-vehicle-step.md#23-the-waverider-as-a-vehicle-step-19)
24. [Flying an unstable airframe: the waverider's approach and landing (step 20)](chapters/24-flying-an-unstable-airframe-the-waveriders.md#24-flying-an-unstable-airframe-the-waveriders-approach-and-landing-step-20)
    - [The plant (24.1)](chapters/24-flying-an-unstable-airframe-the-waveriders.md#241-the-plant-what-the-control-has-to-deal-with)
    - [The pitch law (24.2)](chapters/24-flying-an-unstable-airframe-the-waveriders.md#242-the-pitch-law)
    - [The lateral law (24.3)](chapters/24-flying-an-unstable-airframe-the-waveriders.md#243-the-lateral-law)
    - [Guidance and energy (24.4)](chapters/24-flying-an-unstable-airframe-the-waveriders.md#244-guidance-and-energy-what-a-draggy-glider-needs)
    - [On the runway (24.5)](chapters/24-flying-an-unstable-airframe-the-waveriders.md#245-on-the-runway)
    - [Results (24.6)](chapters/24-flying-an-unstable-airframe-the-waveriders.md#246-results)
    - [What is assumed, and what comes next (24.7)](chapters/24-flying-an-unstable-airframe-the-waveriders.md#247-what-is-assumed-and-what-comes-next)
25. [Bringing the waverider down from Mach 2.5: terminal-area energy management (step 21)](chapters/25-bringing-the-waverider-down-from-mach.md#25-bringing-the-waverider-down-from-mach-25-terminal-area-energy-management-step-21)
    - [The plant across Mach (25.1)](chapters/25-bringing-the-waverider-down-from-mach.md#251-the-plant-across-mach)
    - [One law for the whole envelope (25.2)](chapters/25-bringing-the-waverider-down-from-mach.md#252-one-law-for-the-whole-envelope-margins-along-taem)
    - [The reference, and why 3.5 kPa (25.3)](chapters/25-bringing-the-waverider-down-from-mach.md#253-the-reference-and-why-35-kpa)
    - [The geometry and the lateral loops (25.4)](chapters/25-bringing-the-waverider-down-from-mach.md#254-the-geometry-and-the-lateral-loops)
    - [Vertical guidance (25.5)](chapters/25-bringing-the-waverider-down-from-mach.md#255-vertical-guidance-from-an-altitude-error-to-the-elevons)
    - [Energy management (25.6)](chapters/25-bringing-the-waverider-down-from-mach.md#256-energy-management-three-ways-to-fix-an-energy-error)
    - [Results (25.7)](chapters/25-bringing-the-waverider-down-from-mach.md#257-results)
    - [What is assumed, and what comes next (25.8)](chapters/25-bringing-the-waverider-down-from-mach.md#258-what-is-assumed-and-what-comes-next)
26. [Bringing the waverider in from orbit: hypersonic entry (step 22)](chapters/26-bringing-the-waverider-in-from-orbit.md#26-bringing-the-waverider-in-from-orbit-hypersonic-entry-step-22)
    - [What the entry asks of the vehicle (26.1)](chapters/26-bringing-the-waverider-in-from-orbit.md#261-what-the-entry-asks-of-the-vehicle)
    - [The plant at hypersonic speed (26.2)](chapters/26-bringing-the-waverider-in-from-orbit.md#262-the-plant-at-hypersonic-speed-what-the-control-has-to-deal-with)
    - [Guidance (26.3)](chapters/26-bringing-the-waverider-in-from-orbit.md#263-guidance-the-hl-20s-drag-tracking-re-shaped)
    - [Attitude control (26.4)](chapters/26-bringing-the-waverider-in-from-orbit.md#264-attitude-control-one-rate-loop-four-kinds-of-effector)
    - [The ailerons that yaw the wrong way (26.5)](chapters/26-bringing-the-waverider-in-from-orbit.md#265-the-ailerons-that-yaw-the-wrong-way-a-reversal-flown-four-ways)
    - [Margins along the entry (26.6)](chapters/26-bringing-the-waverider-in-from-orbit.md#266-margins-along-the-entry)
    - [The hand-over to TAEM (26.7)](chapters/26-bringing-the-waverider-in-from-orbit.md#267-the-hand-over-to-taem-and-a-margin-that-was-too-thin)
    - [Results (26.8)](chapters/26-bringing-the-waverider-in-from-orbit.md#268-results)
    - [The avionics of a waverider (26.9)](chapters/26-bringing-the-waverider-in-from-orbit.md#269-the-avionics-of-a-waverider)
    - [Lessons from getting it to fly (26.10)](chapters/26-bringing-the-waverider-in-from-orbit.md#2610-lessons-from-getting-it-to-fly)
    - [What is assumed, and what comes next (26.11)](chapters/26-bringing-the-waverider-in-from-orbit.md#2611-what-is-assumed-and-what-comes-next)
27. [From sketch to solid: the waverider's mechanical design (step 23)](chapters/27-from-sketch-to-solid-the-waveriders.md#27-from-sketch-to-solid-the-waveriders-mechanical-design-step-23)
    - [How a vehicle like this comes together (27.1)](chapters/27-from-sketch-to-solid-the-waveriders.md#271-how-a-vehicle-like-this-comes-together)
    - [Step 1: the outer mould line (27.2)](chapters/27-from-sketch-to-solid-the-waveriders.md#272-step-1-the-outer-mould-line)
    - [What the first solid model found (27.3)](chapters/27-from-sketch-to-solid-the-waveriders.md#273-what-the-first-solid-model-found)
    - [The redesign: a waverider without the fold (27.4)](chapters/27-from-sketch-to-solid-the-waveriders.md#274-the-redesign-a-waverider-without-the-fold)
    - [Opening the model in FreeCAD (27.5)](chapters/27-from-sketch-to-solid-the-waveriders.md#275-opening-the-model-in-freecad)
    - [Step 2: what goes inside (27.6)](chapters/27-from-sketch-to-solid-the-waveriders.md#276-step-2-what-goes-inside)
    - [The landing gear: skids instead of wheels (27.7)](chapters/27-from-sketch-to-solid-the-waveriders.md#277-the-landing-gear-skids-instead-of-wheels)
    - [Closing the layout: the CG, the propulsion and the payload (27.8)](chapters/27-from-sketch-to-solid-the-waveriders.md#278-closing-the-layout-the-cg-the-propulsion-and-the-payload)
    - [The vehicle rebuilt from the layout (27.9)](chapters/27-from-sketch-to-solid-the-waveriders.md#279-the-vehicle-rebuilt-from-the-layout)
    - [Touchdown on skids: the derotation (27.10)](chapters/27-from-sketch-to-solid-the-waveriders.md#2710-touchdown-on-skids-the-derotation)
    - [The crosswind on skids (parked) (27.11)](chapters/27-from-sketch-to-solid-the-waveriders.md#2711-the-crosswind-on-skids-parked)
    - [The skid gear as parts (27.12)](chapters/27-from-sketch-to-solid-the-waveriders.md#2712-step-3a-the-skid-gear-as-parts)
    - [The structure, and how it is built (27.13)](chapters/27-from-sketch-to-solid-the-waveriders.md#2713-step-3b-the-structure-and-how-it-is-built)
    - [What comes next (27.14)](chapters/27-from-sketch-to-solid-the-waveriders.md#2714-what-comes-next)
28. [Building the waverider: the factory, its machines and its schedule](chapters/28-building-the-waverider-the-factory.md#28-building-the-waverider-the-factory-its-machines-and-its-schedule)
    - [What is built, and what is bought (28.1)](chapters/28-building-the-waverider-the-factory.md#281-what-is-built-and-what-is-bought)
    - [The factory (28.2)](chapters/28-building-the-waverider-the-factory.md#282-the-factory)
    - [Tooling: what must exist before the first part (28.3)](chapters/28-building-the-waverider-the-factory.md#283-tooling-what-must-exist-before-the-first-part)
    - [The composites shop: the lower skin, step by step (28.4)](chapters/28-building-the-waverider-the-factory.md#284-the-composites-shop-the-lower-skin-step-by-step)
    - [The metal shop (28.5)](chapters/28-building-the-waverider-the-factory.md#285-the-metal-shop)
    - [The tile shop (28.6)](chapters/28-building-the-waverider-the-factory.md#286-the-tile-shop)
    - [The bought-in hot structure and nose mass (28.7)](chapters/28-building-the-waverider-the-factory.md#287-the-bought-in-hot-structure-and-nose-mass)
    - [The assembly hall (28.8)](chapters/28-building-the-waverider-the-factory.md#288-the-assembly-hall)
    - [Test and acceptance: mass properties and the flight software (28.9)](chapters/28-building-the-waverider-the-factory.md#289-test-and-acceptance-mass-properties-and-the-flight-software)
    - [The schedule (28.10)](chapters/28-building-the-waverider-the-factory.md#2810-the-schedule)
    - [The quality system that runs through all of it (28.11)](chapters/28-building-the-waverider-the-factory.md#2811-the-quality-system-that-runs-through-all-of-it)
    - [What is assumed (28.12)](chapters/28-building-the-waverider-the-factory.md#2812-what-is-assumed)
29. [The waverider's avionics in detail: power and interfaces](chapters/29-the-waveriders-avionics-power-and-interfaces.md#29-the-waveriders-avionics-in-detail-power-and-interfaces)
    - [The electrical architecture (29.1)](chapters/29-the-waveriders-avionics-power-and-interfaces.md#291-the-electrical-architecture)
    - [What the surfaces cost: hinge moments (29.2)](chapters/29-the-waveriders-avionics-power-and-interfaces.md#292-what-the-surfaces-cost-hinge-moments)
    - [The actuators (29.3)](chapters/29-the-waveriders-avionics-power-and-interfaces.md#293-the-actuators)
    - [The loads, phase by phase (29.4)](chapters/29-the-waveriders-avionics-power-and-interfaces.md#294-the-loads-phase-by-phase)
    - [The battery (29.5)](chapters/29-the-waveriders-avionics-power-and-interfaces.md#295-the-battery)
    - [How long in orbit (29.6)](chapters/29-the-waveriders-avionics-power-and-interfaces.md#296-how-long-in-orbit)
    - [The data architecture (29.7)](chapters/29-the-waveriders-avionics-power-and-interfaces.md#297-the-data-architecture)
    - [The links, timed (29.8)](chapters/29-the-waveriders-avionics-power-and-interfaces.md#298-the-links-timed)
    - [The pitch loop's transport delay (29.9)](chapters/29-the-waveriders-avionics-power-and-interfaces.md#299-the-pitch-loops-transport-delay)
    - [Flying it: delay at the pre-flare (29.10)](chapters/29-the-waveriders-avionics-power-and-interfaces.md#2910-flying-it-delay-at-the-pre-flare)
    - [What is assumed (29.11)](chapters/29-the-waveriders-avionics-power-and-interfaces.md#2911-what-is-assumed)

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
| `--set name=value ...` | | Override any flight-software parameter (see [5.6](chapters/05-the-flight-software.md#56-parameters)) |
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
| `lv/wr_layout.py` | The waverider's inside (27.6–27.8): inner mould line, unit layouts, fit, clash and CG checks, figures |
| `chapters/` | Chapters 3–27 of this documentation, one markdown file each (linked from the contents) |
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
