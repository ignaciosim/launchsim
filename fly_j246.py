#!/usr/bin/env python3
"""Fly JSBSim's J246 example (a rough educational model of the DIRECT Jupiter-246 launcher) and plot its ascent.

  PYTHONPATH=.pylib python3 fly_j246.py [--script J2461] [--out results/j246]

Runs the stock script as shipped (scripts/J2461.xml: main engines at T+6 s, boosters at T+12 s, release when thrust
exceeds weight, booster jettison, escape-tower jettison, core separation, upper stage), records the state every 0.5 s
to CSV and writes an overview figure. JSBSim works in feet and pounds; the CSV and plots are in SI.
"""
import argparse
import csv
import math
import os

import jsbsim

FT = 0.3048
LB = 0.45359237           # lbm -> kg
LBF = 4.4482216           # lbf -> N
MILE = 1609.344           # the script's apoapsis / periapsis are in statute miles

# (column, property, factor to SI)
PROPS = [
	("t_s", "simulation/sim-time-sec", 1.0),
	("met_s", "guidance/executive/MET", 1.0),
	("alt_m", "position/h-sl-ft", FT),
	("lat_deg", "position/lat-geod-deg", 1.0),
	("lon_deg", "position/long-gc-deg", 1.0),
	("v_eci_mps", "velocities/eci-velocity-mag-fps", FT),
	("v_rel_mps", "velocities/vt-fps", FT),
	("mach", "velocities/mach", 1.0),
	("qbar_pa", "aero/qbar-psf", LBF / FT ** 2),
	("alpha_deg", "aero/alpha-deg", 1.0),
	("theta_deg", "attitude/theta-deg", 1.0),
	("psi_deg", "attitude/psi-deg", 1.0),
	("phi_deg", "attitude/phi-deg", 1.0),
	("q_dps", "velocities/q-rad_sec", math.degrees(1.0)),
	("mass_kg", "inertia/mass-slugs", 14.5939),
	("thrust_n", "forces/fbx-prop-lbs", LBF),
	("accel_g", "accelerations/n-pilot-x-norm", 1.0),
	("apo_km", "guidance/executive/apoapsis", MILE / 1000.0),
	("peri_km", "guidance/executive/periapsis", MILE / 1000.0),
	("ecc", "orbital/eccentricity", 1.0),
	("mode", "guidance/executive/current-mode", 1.0),
	("holddown", "forces/hold-down", 1.0),
]


def main():
	ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
	ap.add_argument("--script", default="J2461")
	ap.add_argument("--out", default="results/j246")
	ap.add_argument("--every", type=float, default=0.5, help="record interval [s]")
	ap.add_argument("--end", type=float, help="run until this time [s] instead of the script's own end (a copy of the script)")
	a = ap.parse_args()
	root = os.path.dirname(os.path.abspath(jsbsim.__file__))       # the data ship next to the module
	fdm = jsbsim.FGFDMExec(root_dir=root)
	fdm.set_debug_level(0)
	script = "scripts/%s.xml" % a.script
	if a.end:                                     # the stock script with another end time, written next to the results
		import re
		os.makedirs(a.out, exist_ok=True)
		txt = re.sub(r'(<run start="[^"]*" end=")[^"]*(")', r'\g<1>%g\2' % a.end, open(os.path.join(root, script)).read(), count=1)
		script = os.path.abspath(os.path.join(a.out, "%s_end%g.xml" % (a.script, a.end)))
		open(script, "w").write(txt)
	if not fdm.load_script(script):
		raise SystemExit("could not load %s" % script)
	fdm.run_ic()
	os.makedirs(a.out, exist_ok=True)
	rows, next_t, ok = [], 0.0, True
	staged = {}
	pm_names = {0: "SRB 1", 1: "SRB 2", 2: "core", 18: "escape tower"}
	while ok:
		ok = fdm.run()
		t = fdm["simulation/sim-time-sec"]
		for i, nm in pm_names.items():
			try:
				w = fdm["inertia/pointmass-weight-lbs[%d]" % i]
			except Exception:
				continue
			if nm not in staged and w == 0.0 and t > 1.0:
				staged[nm] = t
		if t > 30.0 and fdm["position/h-sl-ft"] < 0.0:   # back on the ground (or below): stop, the rest is meaningless
			print("ground impact at T+%.1f s" % t)
			break
		if t + 1e-9 >= next_t:
			rows.append([fdm[p] * k for _, p, k in PROPS])
			next_t += a.every
	path = os.path.join(a.out, "trajectory.csv")
	with open(path, "w", newline="") as f:
		w = csv.writer(f)
		w.writerow([c for c, _, _ in PROPS])
		w.writerows([["%.6g" % x for x in r] for r in rows])
	col = {c: i for i, (c, _, _) in enumerate(PROPS)}
	last = rows[-1]
	lift = next((r[col["t_s"]] for r in rows if r[col["holddown"]] == 0), None)
	top = max(range(len(rows)), key=lambda i: rows[i][col["alt_m"]])          # ascent only: up to the highest point
	qmax = max(rows[:top + 1], key=lambda r: r[col["qbar_pa"]])
	print("flew %s: %.0f s simulated, %d samples -> %s" % (a.script, last[col["t_s"]], len(rows), path))
	print("lift-off (hold-down released): T+%.1f s" % lift if lift is not None else "never lifted off")
	print("max dynamic pressure: %.1f kPa at T+%.0f s, %.1f km, Mach %.2f" % (qmax[col["qbar_pa"]] / 1e3, qmax[col["t_s"]], qmax[col["alt_m"]] / 1e3, qmax[col["mach"]]))
	print("staging (point masses dropped):", ", ".join("%s T+%.1f s" % (k, v) for k, v in sorted(staged.items(), key=lambda kv: kv[1])) or "none")
	print("at the end: altitude %.1f km, inertial speed %.0f m/s, apoapsis %.0f km, periapsis %.0f km, mass %.0f t, GNC mode %g" % (
		last[col["alt_m"]] / 1e3, last[col["v_eci_mps"]], last[col["apo_km"]], last[col["peri_km"]], last[col["mass_kg"]] / 1e3, last[col["mode"]]))
	plot(rows, col, staged, os.path.join(a.out, "overview.png"), a.script)


def plot(rows, col, staged, path, name):
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	t = [r[col["t_s"]] for r in rows]
	s = lambda c, k=1.0: [r[col[c]] * k for r in rows]
	panels = [("Altitude", "km", [("alt_m", 1e-3, None)]),
	          ("Speed", "m/s", [("v_eci_mps", 1, "inertial"), ("v_rel_mps", 1, "relative to the air")]),
	          ("Dynamic pressure", "kPa", [("qbar_pa", 1e-3, None)]),
	          ("Pitch attitude", "deg", [("theta_deg", 1, None)]),
	          ("Angle of attack", "deg", [("alpha_deg", 1, None)]),
	          ("Mass", "t", [("mass_kg", 1e-3, None)]),
	          ("Thrust", "MN", [("thrust_n", 1e-6, None)]),
	          ("Orbit", "km", [("apo_km", 1, "apoapsis"), ("peri_km", 1, "periapsis")])]
	fig, axs = plt.subplots(4, 2, figsize=(12, 11), sharex=True)
	for ax, (title, unit, series) in zip(axs.flat, panels):
		for c, k, lab in series:
			ax.plot(t, s(c, k), lw=1.6, label=lab)
		ax.set_title(title, fontsize=10, loc="left")
		ax.set_ylabel(unit)
		ax.grid(alpha=0.25)
		for nm, ts in staged.items():
			ax.axvline(ts, color="0.6", lw=0.8, ls="--")
		if any(lab for _, _, lab in series):
			ax.legend(fontsize=8, frameon=False)
	if staged:
		for nm, ts in staged.items():
			axs[0, 0].annotate(nm, (ts, axs[0, 0].get_ylim()[1]), rotation=90, va="top", ha="right", fontsize=7, color="0.4")
	axs[-1, 0].set_xlabel("time since script start [s]")
	axs[-1, 1].set_xlabel("time since script start [s]")
	ax = axs[-1, 1]
	ax.set_ylim(-6600, max(500, min(3000, max(s("apo_km")) * 1.2)))
	ax.axhline(0, color="0.3", lw=0.8)
	ax.text(t[0], 80, "periapsis < 0: falls back (−6378 km: the Earth's centre)", fontsize=7, color="0.35")
	fig.suptitle("JSBSim %s (J246 launcher, stock example): ascent" % name, fontsize=12)
	fig.tight_layout()
	fig.savefig(path, dpi=110)
	print("figure:", path)


if __name__ == "__main__":
	main()
