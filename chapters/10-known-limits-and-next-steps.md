*launchsim · [Contents](../README.md#contents) · [← 9. Things that went wrong along the way (and what they teach)](09-things-that-went-wrong-along-the.md) · [11. Step 1: the J246 example →](11-step-1-the-j246-example.md)*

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

*[Contents](../README.md#contents) · [← 9. Things that went wrong along the way (and what they teach)](09-things-that-went-wrong-along-the.md) · [11. Step 1: the J246 example →](11-step-1-the-j246-example.md)*
