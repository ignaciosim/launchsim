*launchsim · [Contents](../README.md#contents) · [← 8. Results of the reference mission](08-results-of-the-reference-mission.md) · [10. Known limits and next steps →](10-known-limits-and-next-steps.md)*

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

*[Contents](../README.md#contents) · [← 8. Results of the reference mission](08-results-of-the-reference-mission.md) · [10. Known limits and next steps →](10-known-limits-and-next-steps.md)*
