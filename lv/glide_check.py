#!/usr/bin/env python3
"""Step 10 check: a free glide in JSBSim from the Python trim (lv/spaceplane.py), open loop. Does JSBSim hold the
trim, and do an elevon pulse and an aileron pulse ring at the frequencies and damping the linear analysis predicts?
(README 13.5)

  python3 lv/glide_check.py [--speed 110] [--alt 3000]
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import jsbsim  # noqa: E402
import spaceplane as sp  # noqa: E402

FT, HZ = 0.3048, 120


def ring(t, y):
	"""frequency [Hz] and damping ratio of a decaying oscillation, from zero crossings and half-period peaks"""
	y = y - np.mean(y[-HZ:])
	zc = np.where(np.diff(np.sign(y)) != 0)[0]
	f = 1 / (2 * np.mean(np.diff(t[zc])[:6]))
	pk = [abs(y[zc[k]:zc[k + 1]]).max() for k in range(min(6, len(zc) - 1))]
	d = np.mean([math.log(pk[k] / pk[k + 1]) for k in range(len(pk) - 1)])
	return f, d / math.sqrt(math.pi ** 2 + d * d)


def main():
	ap = argparse.ArgumentParser()
	ap.add_argument("--speed", type=float, default=110.0)
	ap.add_argument("--alt", type=float, default=3000.0)
	a = ap.parse_args()
	V, h = a.speed, a.alt
	al, de, gam, ld, ok = sp.trim_glide(V, h)
	print("Python trim at %.0f m/s, %.0f m: alpha %.2f deg, elevon %.2f deg, glide angle %.2f deg" % (V, h, al, de, gam))
	f = jsbsim.FGFDMExec(root_dir=sp.ROOT)
	f.set_debug_level(0)
	f.set_aircraft_path("aircraft")
	f.set_engine_path("engine")
	f.set_systems_path("systems")
	f.load_model("spaceplane")
	f.set_dt(1.0 / HZ)
	ar = math.radians(al)
	for k, x in {"ic/h-sl-ft": h / FT, "ic/terrain-elevation-ft": 0, "ic/u-fps": V * math.cos(ar) / FT, "ic/v-fps": 0,
	             "ic/w-fps": V * math.sin(ar) / FT, "ic/theta-deg": al + gam, "ic/psi-true-deg": 0}.items():
		f[k] = x
	for s in sp.SURF:
		f["fcs/%s-cmd-deg" % s] = de if s in ("wfl", "wfr") else 0.0
	f["gear/gear-cmd-norm"] = 0.0      # JSBSim starts with the gear down unless told otherwise
	f["gear/gear-pos-norm"] = 0.0
	f.run_ic()
	for s in ("wfl", "wfr"):
		f["fcs/%s-pos-deg" % s] = de
	f["gear/gear-pos-norm"] = 0.0
	f.run_ic()
	f["simulation/integrator/rate/rotational"] = 4
	f["simulation/integrator/position/rotational"] = 4
	log = []
	for i in range(40 * HZ):
		t = i / HZ
		pe = 2.0 if 10 <= t < 10.3 else 0.0         # elevon pulse
		pa = 3.0 if 25 <= t < 25.3 else 0.0         # aileron (differential wing flap) pulse
		f["fcs/wfl-cmd-deg"] = de + pe + pa
		f["fcs/wfr-cmd-deg"] = de + pe - pa
		f.run()
		vt = f["velocities/vt-fps"] * FT
		log.append((t, vt, f["aero/alpha-deg"], math.degrees(math.asin(-f["velocities/v-down-fps"] * FT / vt)),
		            f["velocities/q-rad_sec"], f["aero/beta-deg"]))
	L = np.array(log)
	for t in (0.5, 5.0, 9.9):
		r = L[int(t * HZ)]
		print("  T+%4.1f s: V %.1f m/s, alpha %.2f deg, glide angle %.2f deg" % tuple(r[:4]))
	lo, la = sp.modes(V, h)[3:]
	pred = lambda ev, a, b: [(e.imag / (2 * math.pi), -e.real / abs(e)) for e in ev if a < e.imag / (2 * math.pi) < b][0]
	s0, s1 = int(10.3 * HZ), int(16 * HZ)
	print("short period: JSBSim %.2f Hz, damping %.2f; linear %.2f Hz, %.2f" % (ring(L[s0:s1, 0], L[s0:s1, 4]) + pred(lo, 0.3, 3)))
	s0, s1 = int(25.3 * HZ), int(32 * HZ)
	print("Dutch roll:   JSBSim %.2f Hz, damping %.2f; linear %.2f Hz, %.2f" % (ring(L[s0:s1, 0], L[s0:s1, 5]) + pred(la, 0.3, 3)))


if __name__ == "__main__":
	main()
