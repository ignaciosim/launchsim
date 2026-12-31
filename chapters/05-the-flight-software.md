*launchsim · [Contents](../README.md#contents) · [← 4. The vehicle model](04-the-vehicle-model.md) · [6. Avionics: sensors, navigation, FDIR and reaction jets →](06-avionics-sensors-navigation-fdir-and-reaction.md)*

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

*[Contents](../README.md#contents) · [← 4. The vehicle model](04-the-vehicle-model.md) · [6. Avionics: sensors, navigation, FDIR and reaction jets →](06-avionics-sensors-navigation-fdir-and-reaction.md)*
