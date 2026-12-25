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

Next: a small two-stage launcher (Electron class) with closed-loop ascent guidance and a thrust-vector autopilot.
