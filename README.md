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

## Step 2: Electron-class launcher, closed loop to orbit (kick stage to 500 km)

    ./build.sh                                   # flight software -> build/mil/liblv_gnc.so (strict C99)
    PYTHONPATH=.pylib python3 lv/fly.py          # 500 km circular, 97.4 deg (SSO) from Mahia, via the kick stage
    PYTHONPATH=.pylib python3 lv/fly.py --coast 5800     # ... and one orbit after (altitude / mean-SMA report)
    python3 lv/plot.py                           # results/electron/overview.png
    PYTHONPATH=.pylib python3 lv/fly.py --alt 250 --peri 0 --out results/direct      # stage 2 straight to orbit
    PYTHONPATH=.pylib python3 lv/fly.py --alt 450 --incl 45 --set kick_deg=5 wn=3 --out results/x

| Piece | Where | What |
|---|---|---|
| Vehicle | `aircraft/electron/electron.xml`, `engine/` | 12.86 t, 1.2 m diameter, approximate public figures (not Rocket Lab data). Stage 1: nine-engine cluster as one gimballed engine, 183 kN at sea level / 200 kN vacuum, Isp 330 s vacuum, 9.25 t propellant. Stage 2: 25.8 kN, Isp 343 s, 2.15 t. Kick stage: 150 N fixed engine, Isp 320 s, 40 kg dry + 20 kg propellant. Payload 150 kg, fairing 50 kg. No fins: aerodynamically unstable, flown on TVC; reaction-jet moments in roll always and in pitch / yaw for coasts and the kick stage. Axial CA(Mach), normal CN_alpha 2/rad, pitch/yaw damping |
| Flight software | `fsw/lv_gnc.[ch]` | sequencing (pad, release at thrust > 1.1 weight, vertical rise, pitch kick, zero-alpha gravity turn, cutoff detection, separations, fairing above 110 km); PEG (linear-tangent, time to go from the angular momentum still to gain) to the perigee of a 200 x 500 km transfer orbit, the apogee aim corrected every cycle by coasting the predicted insertion state with J2 on board; plane steering (target plane through the current position, RAAN free); coast with the time to apogee, kick burn centred on apogee with velocity-to-be-gained steering to circular; TVC attitude loop (rate-limited PD -> moment -> gimbal angle, scheduled on thrust, CG and inertia) or reaction jets |
| Harness | `lv/fly.py`, `lv/fsw.py` | JSBSim at 120 Hz (WGS84 gravity with J2), flight software at 60 Hz through ctypes (structure layouts checked against the library). Gimbal actuator: 40 ms lag, 30 deg/s, +/-6 deg. Sensors are truth for now |

Result (defaults, about 35 s to run): stage-2 cutoff T+428 s into 200.0 x 487.0 km (two-body elements; the aim
point is lowered so that J2 brings the apogee to 500 km), 36 kg of stage-2 propellant left. Coast 44 min, kick burn
T+3073..3200 s (6 kg). Final osculating orbit 497.8 x 503.0 km, inclination 97.394 deg. Over the next orbit the
altitude (radius minus 6378 km) runs 502.7..517.8 km and the osculating semi-major axis 495.5..514.4 km, mean
504.9 km: J2's short-period motion of a circular polar orbit (the burn circularizes the osculating orbit; targeting
mean elements would take the last 5 km out). Ascent: max q 35.6 kPa at T+62 s, max alpha*q 19 deg*kPa, gimbal under
0.8 deg; attitude error under 1 deg except steps at stage-2 PEG start (23 deg, slewed at 5 deg/s) and kick
ignition (4.6 deg). Without the kick stage (--peri 0) stage 2 makes 250 km circular with 42 kg to spare.

Known limits and next steps:
- PEG diverges when the target is infeasible instead of degrading gracefully (needs a burn-time guard).
- No throttling: acceleration peaks at 5.6 g (stage 1) and 5.3 g (stage 2).
- Steps in the commanded direction at PEG start: pre-point on the first PEG solution during staging.
- Navigation is truth; no wind, no slosh or flexible modes, stages don't fly on after separation.
