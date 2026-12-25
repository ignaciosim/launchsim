# launchsim

Launcher flight simulation and flight control, on JSBSim (6-DOF: rocket engines, tanks, engine gimbal, rotating
WGS84 Earth, atmosphere to space). Companion of astrogator: JSBSim up to orbit injection, SatObject from there.

## Setup

No virtual environment on this machine (no `venv`): JSBSim goes into `.pylib/` (gitignored); numpy and matplotlib
come from the system Python.

    python3 -m pip install --target .pylib jsbsim==1.3.3 --no-deps

JSBSim's automatic root-folder lookup fails with this kind of install; the scripts pass the folder explicitly (the
data ship next to the module).

## Step 1: the J246 example

    PYTHONPATH=.pylib python3 fly_j246.py               # the stock script (ends at T+420 s)
    PYTHONPATH=.pylib python3 fly_j246.py --end 1200    # past its end: it falls back (impact about T+648 s)

`results/j246/trajectory.csv` (SI units) and `overview.png`. The J246 model ("rough, educational, ALPHA") shows
the machinery: ignition sequence, hold-down release, booster / escape-tower / core staging by dropping point masses,
gimballed engines, guidance modes. It does not reach orbit: the pitch program is horizontal by T+250 s at only
2.2 km/s, the core burns out at 5.0 km/s, and the upper stage (0.6 MN on 220 t) can't make up the rest before it
falls back.

## Step 2: Electron-class launcher, closed loop to orbit

    ./build.sh                                   # flight software -> build/mil/liblv_gnc.so (strict C99)
    PYTHONPATH=.pylib python3 lv/fly.py          # 250 km circular, 97.4 deg (SSO-like) from Mahia
    python3 lv/plot.py                           # results/electron/overview.png
    PYTHONPATH=.pylib python3 lv/fly.py --alt 300 --incl 45 --set kick_deg=5 wn=3 --out results/x

| Piece | Where | What |
|---|---|---|
| Vehicle | `aircraft/electron/electron.xml`, `engine/` | 12.9 t, 1.2 m diameter, approximate public figures (not Rocket Lab data). Stage 1: nine-engine cluster as one gimballed engine, 183 kN at sea level / 200 kN vacuum, Isp 330 s vacuum, 9.25 t propellant. Stage 2: 25.8 kN, Isp 343 s, 2.15 t. Payload 250 kg, fairing 50 kg. No fins: aerodynamically unstable (centre of pressure ahead of the CG), flown on TVC; roll by a reaction-jet moment. Axial CA(Mach), normal CN_alpha 2/rad, pitch/yaw damping |
| Flight software | `fsw/lv_gnc.[ch]` | sequencing (pad, release at thrust > 1.1 weight, vertical rise, pitch kick, zero-alpha gravity turn, cutoff detection, separation, stage-2 ignition, fairing above 110 km), PEG (linear-tangent, time to go from the angular momentum still to gain), plane steering (target plane redefined each cycle through the current position, RAAN free), TVC attitude loop (rate-limited PD -> moment -> gimbal angle, scheduled on thrust, CG and inertia), roll loop |
| Harness | `lv/fly.py`, `lv/fsw.py` | JSBSim at 120 Hz, flight software at 60 Hz through ctypes (structure layouts checked against the library). Gimbal actuator: 40 ms lag, 30 deg/s, +/-6 deg. Sensors are truth for now |

First result (defaults): orbit 248.6 x 250.7 km, inclination 97.394 deg (target 250 / 97.40). Max q 35.7 kPa at
T+62 s, max alpha*q 19 deg*kPa, gimbal under 0.8 deg, attitude error under 3 deg in the guided phases. Stage-1
cutoff T+150 s at 79 km, 2.72 km/s inertial; stage-2 cutoff T+432 s with 7 kg of propellant left.

Known limits and next steps:
- The vehicle is marginal: 500 km circular is out of reach (Electron gets there with its kick stage); PEG diverges
  when the target is infeasible instead of degrading gracefully. Next: a kick stage (or an elliptic insertion
  target), PEG guard on remaining burn time, vehicle figures closer to published performance.
- No throttling: acceleration peaks at 5.6 g (stage 1) and 5 g (stage 2).
- After cutoff only roll is controlled (no 3-axis reaction jets yet).
- Navigation is truth; no wind, no slosh or flexible modes, stages don't fly on after separation.
