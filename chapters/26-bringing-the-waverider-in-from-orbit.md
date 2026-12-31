*launchsim · [Contents](../README.md#contents) · [← 25. Bringing the waverider down from Mach 2.5: terminal-area energy management (step 21)](25-bringing-the-waverider-down-from-mach.md) · [27. From sketch to solid: the waverider's mechanical design (step 23) →](27-from-sketch-to-solid-the-waveriders.md)*

## 26. Bringing the waverider in from orbit: hypersonic entry (step 22)

Chapters 24 and 25 flew the waverider from Mach 2.5 to the stop. This chapter adds the start of the return: from the
**entry interface** (120 km, 7.5 km/s, 11,800 km from the runway) to the **TAEM interface** (Mach 2.5 at 33 km),
36 minutes of flight. Then chapter 25's TAEM and chapter 24's landing take over in the same simulation. For the first
time the waverider flies the whole way down, from the edge of space to the stop, on its own flight software.

![The waverider at peak heating, in the CesiumJS viewer](../docs/cv_wr_peakheat.jpg)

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

![The nominal entry](../docs/wr_entry_nominal.png)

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

![The transition, in the CesiumJS viewer](../docs/cv_wr_transition.jpg)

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

![A bank reversal at Mach 17, flown four ways](../docs/wr_entry_reversal.png)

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

![A bank reversal in the CesiumJS viewer](../docs/cv_wr_reversal.jpg)

*The first reversal of the nominal flight in the CesiumJS viewer (Mach 23, 78.6 km), the vehicle rolling about its
velocity vector, nose high at α 26°.*

### 26.6 Margins along the entry

![Linear analysis along the entry](../docs/wr_entry_control.png)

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

![The waverider in TAEM, in the CesiumJS viewer](../docs/cv_wr_taem.jpg)

*Three minutes after the hand-over, in TAEM: Mach 0.81 at 17.7 km, on its way to the heading-alignment circle.*

### 26.8 Results

![Every case of the campaign](../docs/wr_entry_cases.png)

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

![The track across the Great Australian Bight, in the CesiumJS viewer](../docs/cv_wr_track.jpg)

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

![The waverider's avionics, phase by phase](../docs/wr_avionics_phases.png)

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

![Where the avionics go](../docs/wr_avionics_layout.png)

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

*[Contents](../README.md#contents) · [← 25. Bringing the waverider down from Mach 2.5: terminal-area energy management (step 21)](25-bringing-the-waverider-down-from-mach.md) · [27. From sketch to solid: the waverider's mechanical design (step 23) →](27-from-sketch-to-solid-the-waveriders.md)*
