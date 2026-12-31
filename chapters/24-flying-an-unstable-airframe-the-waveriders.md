*launchsim · [Contents](../README.md#contents) · [← 23. The waverider as a vehicle (step 19)](23-the-waverider-as-a-vehicle-step.md) · [25. Bringing the waverider down from Mach 2.5: terminal-area energy management (step 21) →](25-bringing-the-waverider-down-from-mach.md)*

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

![Linear analysis of the control laws](../docs/waverider_control.png)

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

![What the pitch law's parts do](../docs/waverider_sas_off.png)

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

![The speedbrake on the outer glideslope, in the CesiumJS viewer](../docs/cv_wr_speedbrake.jpg)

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

![Touchdown, in the CesiumJS viewer](../docs/cv_wr_touchdown.jpg)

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

![The nominal approach](../docs/waverider_landing.png)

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

![Every case at touchdown](../docs/waverider_cases.png)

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

---

*[Contents](../README.md#contents) · [← 23. The waverider as a vehicle (step 19)](23-the-waverider-as-a-vehicle-step.md) · [25. Bringing the waverider down from Mach 2.5: terminal-area energy management (step 21) →](25-bringing-the-waverider-down-from-mach.md)*
