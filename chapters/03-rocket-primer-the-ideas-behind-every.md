*launchsim · [Contents](../README.md#contents) · [4. The vehicle model →](04-the-vehicle-model.md)*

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

![The mission in 3D](../docs/sketch_mission.png)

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

---

*[Contents](../README.md#contents) · [4. The vehicle model →](04-the-vehicle-model.md)*
