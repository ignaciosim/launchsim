*launchsim · [Contents](../README.md#contents) · [← 28. Building the waverider: the factory](28-building-the-waverider-the-factory.md)*

## 29. The waverider's avionics in detail: power and interfaces

Chapter 26.9 listed the waverider's avionics unit by unit: what each one gives, where it sits, why it is there. The
simulation still flies on the true state, with surfaces that move as commanded and electricity that never runs out.
This chapter makes two of those abstractions physical:

- **Power.** Every unit draws current from one battery through a power distribution unit. The actuators draw in
  proportion to the aerodynamic load they hold and move. The battery's voltage falls as it empties, and falls further
  when it is cold. How long can the vehicle stay in orbit, and does the bus hold up through entry and landing?
- **Interfaces** (29.7 onward, next). Every sensor and actuator reaches the flight computer through a link with a rate,
  a latency and a failure mode. The baseline is an Ethernet backbone with RS-422, RS-485 and CAN at the edge.

Two decisions frame it. **Power in orbit is the battery alone**: no solar array and no host platform. The mission is
kept to about a day in orbit. The **data interfaces** are a scheduled, dual-plane Ethernet between the computers, the
recorder, the radio and the PDU, with the simpler point-to-point and multidrop links at the sensors and actuators.

```
python3 lv/wr_power.py          # hinge moments, actuator sizing, loads, battery, endurance, PDU channels; docs/wr_pwr_*.png
```

### 29.1 The electrical architecture

A 28 V unregulated bus, the usual choice for small spacecraft and launch vehicles:

- **The battery** is the bus. Its voltage runs from about 33.4 V full to about 24 V empty, and every unit has its own
  DC/DC converter that accepts that range. There is no central regulator to fail, and no regulator losses.
- **The power distribution unit (PDU)** switches and protects every load through a **latching current limiter
  (LCL)**. An LCL is a solid-state switch that limits the current to its class when a load shorts, holds that limit for
  a few milliseconds, then trips off and latches open until the flight software commands it on again. It is a
  circuit breaker, a current limiter and a power switch in one, with its current and its state reported as telemetry.
  A short in one unit cannot pull down the bus for the others.
- **The flight software owns the switches.** Which units are on in each phase is a table in the flight software, and
  the PDU obeys commands on the backbone (29.7). For control this is the first power interface: a unit that fails
  can be power-cycled, and a unit that is not needed can be off.

### 29.2 What the surfaces cost: hinge moments

An electromechanical actuator (EMA) draws power to hold its surface against the air and to move it. So the first
number is the **hinge moment**: the aerodynamic moment about the hinge line that the actuator must react.
`wr_power.py` estimates it for each surface, along the logged nominal return (entry at 2 Hz, TAEM and landing at
10 Hz), in three regimes:

- **Above Mach 3:** modified Newtonian pressure on the flap's windward face, Cp = 1.83 sin²θ. θ is the angle the flap
  meets the flow at: α plus the deflection, plus 10.8°. The lower surface at the flaps faces the flow at 10.8° even at
  zero angle of attack, because it is the waverider's compression surface. The pressure is taken as uniform over the
  flap, so the centre of pressure is at half chord.
- **Mach 1.2 to 3:** linear supersonic theory, Cp = 2θ/√(M² − 1), blended into Newtonian. Between Mach 0.8 and 1.2 the
  two models are blended linearly. **This transonic blend is the least certain part of the model**, and it is where
  the elevons' largest moment falls.
- **Below Mach 0.8:** plain-flap hinge coefficients, Cₕ = Cₕα α + Cₕδ δ, with the typical values −0.25 and
  −0.55 per radian (ASSUMED).
- **The rudders** see sideslip, not α. They are in the lee above Mach 6 and come out into the flow by Mach 4 (26.4),
  so their moment is ramped in over that range.

![Hinge moments and actuator power along the return](../docs/wr_pwr_return.png)

| Surface | Area [m²] | Largest moment, entry [N m] | Largest moment, TAEM and landing [N m] |
|---|---|---|---|
| Elevons (each) | 0.062 | 5.3 | 25.4 |
| Body flap | 0.057 | 1.5 | 19.3 |
| Rudders (each) | 0.049 | 2.5 | 18.7 |

**The surfaces work hardest at the end, not during entry.** Entry's dynamic pressure peaks at 4.7 kPa, but the flaps
are small and the flown deflections put them at modest angles to the flow. TAEM reaches 7.5 kPa through Mach 1 (the
elevon peak, at about 120 s). Later the rudders hold 10–12 N m for minutes at a time: they open outward together as the
speedbrake.

The entry here was flown with the body-flap schedule not yet re-tuned for the aft CG (27.9). The flap sits at −20°
throughout, in the shadow of the body. After the re-tune its entry moments will be larger.

### 29.3 The actuators

Each EMA is a brushless DC motor, a gearbox and a drive (the inverter with its current loop). The motor is a torque
source with a back-EMF. At bus voltage V, with winding resistance R and motor constant k (torque per amp, equal to
back-EMF per radian per second in SI):

    motor speed  ω = (V − I·R) / k          surface rate = ω / N
    motor torque T = k·I                    hinge moment = N · η_gear · T

That is the actuator as a control element: its **rate limit falls with the bus voltage and with the load**, and its
**stall moment is set by the drive's current limit**. `wr_power.py` sizes the motor constant and the gear ratio for
the smallest current that meets two requirements at the emptiest, coldest bus (24 V):

- it holds 1.5 × the largest hinge moment at stall;
- it moves at the flight model's 60°/s rate limit against half that moment.

| | Flap EMA (elevons, body flap) | Rudder EMA |
|---|---|---|
| Sized for | 25.4 N m | 18.7 N m |
| Gear ratio | 145 | 200 |
| Motor constant | 0.155 N m/A | 0.113 N m/A |
| Drive current limit | 2.3 A | 1.7 A |
| Stall moment at 24 V | 38 N m | 28 N m |
| No-load rate at 28 V / 24 V | 71 / 61 °/s | 71 / 61 °/s |

The power model adds three things:

- The motor **holds** the load with current (no brake), so a surface held against the air costs I²R continuously.
- The drive electronics draw 4 W whenever the EMA is powered.
- When the air drives the surface (moment and motion in the same direction) the power is dumped in the drive, not
  returned to the battery.

**They are small loads.** The five EMAs average 20 W through entry, almost all of it the drive electronics on standby.
During the landing they peak at 34 W. What the actuators ask of the power system is a current limiter that survives
a jam, not energy.

The result that matters for control is the voltage dependence. At the end of a long mission the bus is at about 28 V
and the no-load rate is 71°/s. A cold, empty battery near 24 V brings it to 61°/s, barely above the 60°/s the control
laws were tuned with. The rate limit in the flight model is therefore not a constant of the airframe but a function
of the battery's state. Section 29.8 puts this actuator model in the loop.

### 29.4 The loads, phase by phase

The unit powers are ASSUMED, typical of small-spacecraft equipment, measured at each unit's input:

| Unit | W |
|---|---|
| Flight computer (LEON-class board with its I/O), each | 12 (4 in low-power mode) |
| IMU (tactical fibre-optic gyros and accelerometers), each | 10 |
| Star tracker, each | 5 |
| S-band radio: receiver; transmitter | 4; 28 |
| Recorder: active; standby | 3; 1 |
| Air data and radar-altimeter electronics; the two radar altimeters; landing-aid receiver | 8; 16; 6 |
| PDU's own electronics | 6 |
| Heaters: propellant tanks, lines and valves; battery | 20; 5 |
| Payload conditioning | 10 |
| Catalyst-bed heaters, 12 jets (a hydrazine jet needs a hot catalyst to fire reliably); engine valve heater | 30; 5 |
| Engine valves (2), open; jet valves, each while open | 24; 8 |
| EMA drive electronics, each, powered | 4 |

The heaters deserve a note. Hydrazine freezes at 2 °C and NTO at −11 °C, and a frozen line is a failed deorbit. The
waverider is wrapped in tiles and blankets, which insulate it well. The 25 W of orbit heating is a placeholder for a
thermal model the vehicle does not have yet, and it is the largest single item in orbit.

| Mode | Units on | Load [W] |
|---|---|---|
| Pad and ascent | Computer A, three IMUs, receiver, recorder, PDU | 55 |
| Orbit, active | Computer A, one IMU, one star tracker, receiver, transmitter on 4 ten-minute passes a day, heaters, payload | 74 |
| Orbit, hibernating | Computer in low-power mode, IMU and star tracker off (the vehicle drifts), receiver listening 1 minute in 10, heaters, payload | 47 |
| Deorbit preparation (1 h) | Everything for the burn: both computers, three IMUs, both star trackers, transmitter, catalyst beds heating, EMAs powered | 175 |
| Deorbit burn (130 s) | As above, engine valves open | 194 |
| Coast to entry (25 min) | Star trackers off, shutters closed | 160 |
| Entry (37 min) | Jet valves as the log fires them | 112 + jets + EMAs |
| TAEM and landing (11 min) | Air data, landing aid, radar altimeters below 1.5 km | 119 + EMAs |
| After the stop (30 min) | Computer A, radio beaconing, recorder, payload | 63 |

**Hibernation is a flight-software mode, not a power setting.** The vehicle gives up its attitude knowledge and
drifts. Before the deorbit burn it must wake, start its IMUs, let the star tracker solve its attitude from a lost
state, align the IMUs, and point for the burn. That is the hour of deorbit preparation. In return the orbit load
drops by a third.

### 29.5 The battery

**Cells.** 18650 Li-ion cells, NCA chemistry, 3.4 Ah at 3.6 V nominal, 48 g each (ASSUMED, typical). Eight in
series make the 28 V bus: 33.4 V full, 24 V empty. The 11 kg of the mass budget holds 144 cells, 6.9 kg of them, as
**two half-packs of 8s9p**. The rest is structure, interconnects, the cell monitoring electronics and the heater. That
is 1763 Wh nominal, 160 Wh/kg at pack level. The two half-packs sit side by side aft (27.8), each on the bus through
its own switch, so a failed half-pack can be isolated and the mission finished on the other.

**The model.** Each cell is an equivalent circuit:

    V_cell = OCV(SOC) − I·R0 − V1          dV1/dt = (I·R1 − V1) / τ1

- OCV(SOC) is the open-circuit voltage against the state of charge, a typical NCA curve from 3.0 to 4.18 V.
- R0 (30 mΩ at 25 °C) is the instant drop.
- The R1–C pair (15 mΩ, τ = 30 s) is the slower polarisation that builds up under a sustained load.
- Both resistances grow as the cell cools: about double at 0 °C, four times at −20 °C.

The loads are constant-power: each unit's DC/DC draws more current as the voltage falls, so the current is solved
from P = V·I at each step. The pack's temperature follows its own heat (I²R) and its conductance to the structure.
20 mΩ of harness, connectors and LCL stand between the pack and the PDU.

### 29.6 How long in orbit

![The whole mission on one battery](../docs/wr_pwr_mission.png)

The return, from the start of the deorbit preparation to half an hour after the stop, costs **430 Wh**, a quarter of the
pack. Whatever is left above a 20 % reserve at the end is time in orbit:

| Case | Longest stay in orbit |
|---|---|
| Active in orbit (74 W) | 13.9 h (9 revolutions) |
| Hibernating in orbit (47 W) | 21.7 h (14 revolutions) |
| Active, with one wave-off (a deorbit preparation called off, one more revolution awake) | 11.0 h |
| Hibernating, with one wave-off | 17.2 h |

**"About a day" needs hibernation and a bigger battery.** With the wave-off reserve that any real return keeps (weather
at the runway, a ground-station problem, an anomaly found during the preparation), a full day hibernating needs 22 %
more capacity: **about 2.4 kg more pack**. Chapter 27.13 found the detailed structure, thermal protection and gear
about 29 kg under their budget, so the mass exists. It goes in with the rest of the mass properties in step 5 of
chapter 27.

**The bus holds up.** The lowest voltage, at the end of the landing with 20 % left, is 28.2 V. The loads are small
against a 1.7 kWh pack: the return's highest load, 220 W during the deorbit burn, is about 8 A, 0.1 V across the pack's
resistance. A cold case, with the return started at 35 % charge and the pack at −10 °C after a heater failure,
still holds 27.0 V. **For this vehicle, power is an energy problem, not a voltage one.** That changes only if
something draws large currents: the EMAs at their limits all together (29.3), or pyrotechnics.

**The PDU's channels** follow from the loads. Each limiter's class is the next standard one above 1.5 times its
channel's peak current at 24 V. Each EMA and each jet pod has its own LCL, so a jammed actuator or a shorted valve
trips its own channel and the others keep flying:

| LCL | Load | Peak [W] | Class [A] |
|---|---|---|---|
| 1, 2 | Flight computers A, B | 12 each | 1 |
| 3–5 | IMUs 1–3 | 10 each | 1 |
| 6, 7 | Star trackers 1, 2 | 5 each | 0.5 |
| 8 | S-band radio | 28 | 2 |
| 9 | Recorder | 3 | 0.5 |
| 10 | Air data, radar altimeters, landing aid | 16 | 1 |
| 11 | Propellant and battery heaters | 25 | 2 |
| 12 | Payload conditioning | 10 | 1 |
| 13 | Catalyst-bed and engine-valve heaters | 35 | 3 |
| 14 | Engine valves | 24 | 2 |
| 15–17 | Left elevon, right elevon, body-flap EMAs | 58 each (at the 2.3 A limit) | 5 |
| 18, 19 | Rudder EMAs | 44 each (at the 1.7 A limit) | 3 |
| 20, 21 | Jet valves, left pod, right pod | 48 each (6 open) | 3 |

The redundant units are on separate channels for the same reason: computer A and computer B, the three IMUs, the two
star trackers. One LCL trip never removes both halves of a redundant pair.

### 29.7 Interfaces (next)

The data side comes next: the backbone, the edge links, their rates and latencies, and the latency budget of the
pitch loop on an airframe whose divergence doubles in 0.13–0.20 s (27.9).

### 29.8 What is assumed

- **Every unit power**, the heater powers above all. A thermal model of the vehicle in orbit would replace the 25 W.
- **The hinge-moment model**: Newtonian and linear theory with a transonic blend, typical plain-flap coefficients
  below Mach 0.8. No gap or cove effects, no panel-method pressures on the flaps themselves.
- **The entry's surface history** comes from the entry as flown before the body-flap re-tune.
- **The cells** are a generic 18650 NCA; the equivalent circuit is one RC pair, with no ageing and no cell-to-cell spread.
- **The timeline**: 1 h of deorbit preparation, a 25 min coast, a 30 min safing after the stop, four 10-minute passes
  a day.

---

*[Contents](../README.md#contents) · [← 28. Building the waverider: the factory](28-building-the-waverider-the-factory.md)*
