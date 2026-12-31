*launchsim · [Contents](../README.md#contents) · [← 11. Step 1: the J246 example](11-step-1-the-j246-example.md) · [13. A spaceplane demonstrator: launch, entry, energy management, runway landing (step 10) →](13-a-spaceplane-demonstrator-launch-entry-energy.md)*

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

![The capsule on its bus, cut open, and its avionics](../docs/entry_inside.png)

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

![The entry corridor](../docs/entry_corridor.png)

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

![The capsule, its offset CG, and its trim](../docs/entry_capsule.png)

*Left: the capsule at its 16° trim, cut open, in the air flowing from the right. The drag acts against the motion;
the lift is perpendicular to it (drawn 2.5 times longer). Right: the pitching-moment coefficient about the CG.
With the CG on the axis (grey) the moment is zero at 0° and the capsule makes no lift; with the CG 27 mm off it
(blue) it is zero at 16°. Where the curve crosses zero going downward the capsule is stable: tilt it further and the
moment pushes it back.*

![The capsule's aerodynamics](../docs/entry_aero.png)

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

![Steering by bank angle](../docs/entry_bank.png)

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

![The return mission](../docs/entry_mission.png)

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

![The nominal entry](../docs/entry_timeline.png)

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

![Where each case landed](../docs/entry_footprint.png)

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

*[Contents](../README.md#contents) · [← 11. Step 1: the J246 example](11-step-1-the-j246-example.md) · [13. A spaceplane demonstrator: launch, entry, energy management, runway landing (step 10) →](13-a-spaceplane-demonstrator-launch-entry-energy.md)*
