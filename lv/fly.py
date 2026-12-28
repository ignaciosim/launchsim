#!/usr/bin/env python3
"""Fly the Electron-class launcher: JSBSim (6-DOF plant) + the C flight software (MIL, build/mil/liblv_gnc.so).

  PYTHONPATH=.pylib python3 lv/fly.py [--out results/electron] [--alt 500] [--peri 200] [--incl 97.4] [--set kick_deg=3 ...]

Default: stage 2 inserts into a 200 x 500 km transfer orbit, the kick stage coasts to apogee and circularizes at
500 km (--peri 0: stage 2 straight to the circular orbit, as far as it can reach).

Pad: Mahia LC-1 (New Zealand). The harness turns the flight software's commands into the plant's inputs
(throttles; gimbal angles through an actuator model: lag, rate limit, travel limit; reaction-jet roll moment;
hold-down release; stage-1 and fairing jettison by dropping their point masses) and its state into the sensors
(truth for now: navigation and sensor models come later). Records every 0.5 s to CSV (SI) and prints the orbit.
"""
import argparse
import csv
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import jsbsim  # noqa: E402
from fsw import FlightSoftware, MODES, M  # noqa: E402

FT, LBF, SLUG, SLUGFT2, PSF = 0.3048, 4.4482216, 14.5939, 1.35582, 47.880259
MU, RE, OMEGA = 3.986004418e14, 6378137.0, 7.292115e-5
PAD = {"lat": -39.2615, "lon": 177.8649, "h_m": 30.0}     # Mahia LC-1 (approx.)
DT = 1.0 / 120.0          # plant step [s]
CTRL_EVERY = 2            # flight software at 60 Hz
GIMBAL = {"tau": 0.04, "rate": math.radians(30.0)}         # actuator: first-order lag [s], rate limit [rad/s]


def Rz(a):
	c, s = math.cos(a), math.sin(a)
	return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def body_to_ned(phi, th, psi):
	cf, sf, ct, st, cp, sp = math.cos(phi), math.sin(phi), math.cos(th), math.sin(th), math.cos(psi), math.sin(psi)
	return np.array([[ct * cp, ct * sp, -st],
	                 [sf * st * cp - cf * sp, sf * st * sp + cf * cp, sf * ct],
	                 [cf * st * cp + sf * sp, cf * st * sp - sf * cp, cf * ct]]).T


def ned_to_ecef(lat, lon):          # geodetic latitude (JSBSim's local frame; checked against its velocities)
	sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
	return np.array([[-sl * co, -so, -cl * co], [-sl * so, co, -cl * so], [cl, 0.0, -sl]])


def elements(r, v):
	"""(perigee alt km, apogee alt km, inclination deg, eccentricity) of an inertial state."""
	rn, vn = np.linalg.norm(r), np.linalg.norm(v)
	h = np.cross(r, v)
	energy = vn * vn / 2.0 - MU / rn
	if energy >= 0:
		return float("nan"), float("inf"), math.degrees(math.acos(h[2] / np.linalg.norm(h))), float("inf")
	a = -MU / (2.0 * energy)
	e = math.sqrt(max(0.0, 1.0 - np.dot(h, h) / (MU * a)))
	return (a * (1 - e) - RE) / 1e3, (a * (1 + e) - RE) / 1e3, math.degrees(math.acos(h[2] / np.linalg.norm(h))), e


class Plant:
	def __init__(self):
		self.f = f = jsbsim.FGFDMExec(root_dir=ROOT)
		f.set_debug_level(0)
		f.set_aircraft_path("aircraft")
		f.set_engine_path("engine")
		f.set_systems_path("systems")
		if not f.load_model("electron"):
			raise SystemExit("could not load aircraft/electron")
		f.set_dt(DT)
		# the initial altitude is the CG's: put the pad contacts (stage-1 base, x 18 m) 3 cm above the pad
		h_cg = 18.0 - f["inertia/cg-x-in"] * 0.0254 + 0.03
		for k, v in {"ic/lat-geod-deg": PAD["lat"], "ic/long-gc-deg": PAD["lon"], "ic/terrain-elevation-ft": PAD["h_m"] / FT,
		             "ic/h-agl-ft": h_cg / FT, "ic/theta-deg": 89.95, "ic/psi-true-deg": 190.0, "ic/phi-deg": 0.0,
		             "ic/u-fps": 0.0, "ic/v-fps": 0.0, "ic/w-fps": 0.0}.items():
			f[k] = v
		f.run_ic()
		f["forces/hold-down"] = 1
		self.gim = np.zeros((2, 2))      # actuator positions [rad]
		self.sep2 = False

	def sense(self, s):
		f = self.f
		lat, lon = math.radians(f["position/lat-geod-deg"]), math.radians(f["position/long-gc-deg"])
		Ce = Rz(f["position/epa-rad"])
		Cbi = Ce @ ned_to_ecef(lat, lon) @ body_to_ned(f["attitude/phi-rad"], f["attitude/theta-rad"], f["attitude/psi-rad"])
		m = f["inertia/mass-slugs"] * SLUG
		s.t = f["simulation/sim-time-sec"]
		s.r[:] = [f["position/eci-%s-ft" % a] * FT for a in "xyz"]
		s.v[:] = [f["velocities/eci-%s-fps" % a] * FT for a in "xyz"]
		s.Cbi[:] = Cbi.ravel().tolist()
		s.w[:] = [f["velocities/%s-rad_sec" % a] for a in "pqr"]
		s.vab[:] = [f["velocities/%s-aero-fps" % a] * FT for a in "uvw"]
		s.fb[:] = [f["forces/fb%s-total-lbs" % a] * LBF / m for a in "xyz"]
		s.qbar = f["aero/qbar-psf"] * PSF
		s.alt = f["position/h-sl-ft"] * FT
		s.mass = m
		s.cg_x = f["inertia/cg-x-in"] * 0.0254
		s.inertia[:] = [f["inertia/i%s-slugs_ft2" % a] * SLUGFT2 for a in ("xx", "yy", "zz")]
		s.thrust[:] = [f["propulsion/engine[%d]/thrust-lbs" % i] * LBF for i in (0, 1, 2)]
		s.lat0 = math.atan2(s.r[2], math.hypot(s.r[0], s.r[1]))
		s.prop[:] = [(f["propulsion/tank[%d]/contents-lbs" % i] + f["propulsion/tank[%d]/contents-lbs" % (i + 1)]) * 0.45359237 for i in (0, 2, 4)]

	def act(self, c, gimbal_max, dt):
		f = self.f
		f["fcs/throttle-cmd-norm[2]"] = c.throttle[2]
		for i in (0, 1):
			f["fcs/throttle-cmd-norm[%d]" % i] = c.throttle[i]
			for j, ax in ((0, "pitch"), (1, "yaw")):
				cmd = max(-gimbal_max, min(gimbal_max, c.gimbal[i][j]))
				rate = max(-GIMBAL["rate"], min(GIMBAL["rate"], (cmd - self.gim[i, j]) / GIMBAL["tau"]))
				self.gim[i, j] = max(-gimbal_max, min(gimbal_max, self.gim[i, j] + rate * dt))
				f["propulsion/engine[%d]/%s-angle-rad" % (i, ax)] = self.gim[i, j]
		for k, ax in enumerate(("roll", "pitch", "yaw")):
			f["external_reactions/rcs_%s/magnitude-lbsft" % ax] = c.rcs[k] / (LBF * FT)
		if c.release:
			f["forces/hold-down"] = 0
		if c.sep1:
			f["inertia/pointmass-weight-lbs[3]"] = 0.0
		if c.fairing:
			f["inertia/pointmass-weight-lbs[1]"] = 0.0
		if c.sep2 and not self.sep2:              # stage 2 leaves with its leftover propellant
			self.sep2 = True
			self.prop2_sep = (f["propulsion/tank[2]/contents-lbs"] + f["propulsion/tank[3]/contents-lbs"]) * 0.45359237
			f["inertia/pointmass-weight-lbs[2]"] = 0.0
			for i in (2, 3):
				f["propulsion/tank[%d]/contents-lbs" % i] = 0.0


COLS = ["t_s", "mode", "alt_km", "downrange_km", "v_inertial_mps", "v_air_mps", "mach", "qbar_kpa", "alpha_deg", "beta_deg",
        "theta_deg", "att_err_deg", "gimbal_pitch_deg", "gimbal_yaw_deg", "rcs_roll_nm", "rcs_pitch_nm", "rcs_yaw_nm", "roll_rate_dps", "mass_kg",
        "thrust_kn", "accel_g", "tgo_s", "vn_mps", "perigee_km", "apogee_km", "incl_deg", "r_alt_km", "sma_alt_km", "throttle", "blend", "peg_limited"]


def main():
	ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
	ap.add_argument("--out", default="results/electron")
	ap.add_argument("--alt", type=float, default=500.0, help="target circular orbit altitude [km]")
	ap.add_argument("--peri", type=float, default=200.0, help="transfer-orbit perigee [km] for the kick stage (0: no kick stage)")
	ap.add_argument("--incl", type=float, default=97.4, help="target inclination [deg]")
	ap.add_argument("--tmax", type=float, default=12000.0)
	ap.add_argument("--coast", type=float, default=60.0, help="keep flying this long after cutoff [s] (5700: one orbit at 500 km)")
	ap.add_argument("--set", nargs="*", default=[], help="flight software parameters, name=value")
	a = ap.parse_args()
	over = {"target_alt": a.alt * 1e3, "insert_peri": a.peri * 1e3, "target_incl": a.incl}
	for kv in a.set:
		k, v = kv.split("=", 1)
		over[k] = float(v)
	fsw = FlightSoftware(**over)
	plant = Plant()
	plant.sense(fsw.s)
	fsw.init()
	r0 = np.array(fsw.s.r)
	rows, events, step, next_rec, last_mode, t_cut, transfer = [], [], 0, 0.0, -1, None, None
	stats = {"qmax": (0.0, 0.0), "alpha_q": 0.0, "gimbal": 0.0, "att": 0.0, "g": (0.0, 0.0), "att2": 0.0, "limited": False, "thr": (1.0, 0.0)}
	t_peg = None
	c = fsw.c
	while True:
		f = plant.f
		if step % CTRL_EVERY == 0:
			plant.sense(fsw.s)
			c = fsw.step()
			if c.mode != last_mode:
				events.append((fsw.s.t, MODES[c.mode]))
				last_mode = c.mode
				if c.mode == M["ORBIT"]:
					t_cut = fsw.s.t
				if c.mode == M["PEG"]:
					t_peg = fsw.s.t
				if c.mode == M["SEP2"]:
					transfer = elements(np.array(fsw.s.r), np.array(fsw.s.v))
		plant.act(c, fsw.p.gimbal_max, DT)
		f.run()
		step += 1
		t = f["simulation/sim-time-sec"]
		alt = f["position/h-sl-ft"] * FT
		qbar = f["aero/qbar-psf"] * PSF
		if t > 20.0 and alt < 0.0:
			events.append((t, "IMPACT"))
			break
		if qbar > stats["qmax"][0]:
			stats["qmax"] = (qbar, t)
		if qbar > 5e3:
			stats["alpha_q"] = max(stats["alpha_q"], abs(f["aero/alpha-deg"]) * qbar / 1e3)
		stats["gimbal"] = max(stats["gimbal"], math.degrees(np.abs(plant.gim).max()))
		if c.mode in (M["GRAVITY_TURN"], M["PEG"], M["CIRC"]):
			stats["att"] = max(stats["att"], c.att_err_deg)
		if t_peg is not None and t - t_peg < 20.0:
			stats["att2"] = max(stats["att2"], c.att_err_deg)
		if c.mode == M["PEG"]:
			stats["limited"] = bool(c.peg_limited)       # as it stands at cutoff
		m_now = f["inertia/mass-slugs"] * SLUG
		g_now = math.sqrt(sum((f["forces/fb%s-total-lbs" % k] * LBF / m_now) ** 2 for k in "xyz")) / 9.80665
		if g_now > stats["g"][0] and c.mode != M["PAD"]:
			stats["g"] = (g_now, t)
		thr = c.throttle[1] if c.mode >= M["PEG"] else c.throttle[0]
		if c.mode in (M["VERTICAL"], M["KICK"], M["GRAVITY_TURN"], M["PEG"]) and thr < stats["thr"][0]:
			stats["thr"] = (thr, t)
		if t + 1e-9 >= next_rec:
			r = np.array([f["position/eci-%s-ft" % k] * FT for k in "xyz"])
			v = np.array([f["velocities/eci-%s-fps" % k] * FT for k in "xyz"])
			pe, apo, inc, _ = elements(r, v)
			eng = 1 if c.mode >= M["PEG"] else 0
			dr = RE * math.acos(max(-1.0, min(1.0, np.dot(r, r0) / (np.linalg.norm(r) * np.linalg.norm(r0))))) / 1e3
			m = f["inertia/mass-slugs"] * SLUG
			rows.append([t, c.mode, alt / 1e3, dr, np.linalg.norm(v), f["velocities/vt-fps"] * FT, f["velocities/mach"], qbar / 1e3,
			             f["aero/alpha-deg"], f["aero/beta-deg"], f["attitude/theta-deg"], c.att_err_deg,
			             math.degrees(plant.gim[eng, 0]), math.degrees(plant.gim[eng, 1]), c.rcs[0], c.rcs[1], c.rcs[2], math.degrees(f["velocities/p-rad_sec"]),
			             m, sum(f["propulsion/engine[%d]/thrust-lbs" % i] for i in (0, 1, 2)) * LBF / 1e3,
			             math.sqrt(sum((f["forces/fb%s-total-lbs" % k] * LBF / m) ** 2 for k in "xyz")) / 9.80665,
			             c.tgo, c.vn, pe, apo, inc, (np.linalg.norm(r) - RE) / 1e3, (pe + apo) / 2.0,
			             c.throttle[1] if c.mode >= M["PEG"] else c.throttle[0], c.blend, c.peg_limited])
			next_rec += 0.5
		if t >= a.tmax or (t_cut is not None and t >= t_cut + a.coast):
			break
	os.makedirs(a.out, exist_ok=True)
	path = os.path.join(a.out, "trajectory.csv")
	with open(path, "w", newline="") as fh:
		w = csv.writer(fh)
		w.writerow(COLS)
		w.writerows([["%.6g" % x for x in r] for r in rows])
	f = plant.f
	r = np.array([f["position/eci-%s-ft" % k] * FT for k in "xyz"])
	v = np.array([f["velocities/eci-%s-fps" % k] * FT for k in "xyz"])
	pe, apo, inc, e = elements(r, v)
	prop2 = plant.prop2_sep if plant.sep2 else (f["propulsion/tank[2]/contents-lbs"] + f["propulsion/tank[3]/contents-lbs"]) * 0.45359237
	propk = (f["propulsion/tank[4]/contents-lbs"] + f["propulsion/tank[5]/contents-lbs"]) * 0.45359237
	print("events:", ", ".join("%s T+%.1f" % (n, t) for t, n in events))
	print("max q %.1f kPa at T+%.0f s; max alpha*q %.1f deg*kPa; max gimbal %.2f deg; max attitude error (guided phases) %.2f deg" % (
		stats["qmax"][0] / 1e3, stats["qmax"][1], stats["alpha_q"], stats["gimbal"], stats["att"]))
	print("max acceleration %.2f g at T+%.0f s; lowest throttle %.2f at T+%.0f s; attitude error in the first 20 s of stage-2 guidance %.2f deg%s" % (
		stats["g"][0], stats["g"][1], stats["thr"][0], stats["thr"][1], stats["att2"],
		"; PEG WAS PROPELLANT-LIMITED (target out of reach)" if stats["limited"] else ""))
	if transfer:
		print("stage-2 cutoff: transfer orbit %.1f x %.1f km, inclination %.3f deg" % transfer[:3])
	print("final: perigee %.1f km, apogee %.1f km, inclination %.3f deg (target %g km circular, %.2f deg); propellant left: stage 2 %.1f kg%s, kick stage %.2f kg" % (
		pe, apo, inc, a.alt, a.incl, prop2, " (at separation)" if plant.sep2 else "", propk))
	post = [row for row in rows if row[1] == M["ORBIT"]]
	if post and post[-1][0] - post[0][0] > 5600.0:
		ra = [row[COLS.index("r_alt_km")] for row in post]
		sm = [row[COLS.index("sma_alt_km")] for row in post]
		print("one orbit after cutoff (radius - %.0f km): altitude %.1f .. %.1f km, osculating semi-major axis %.1f .. %.1f km, mean %.1f km" % (
			RE / 1e3, min(ra), max(ra), min(sm), max(sm), sum(sm) / len(sm)))
	print("trajectory:", path)
	with open(os.path.join(a.out, "summary.txt"), "w") as fh:
		fh.write("events: %s\nperigee_km %.3f\napogee_km %.3f\nincl_deg %.4f\necc %.6f\nprop2_left_kg %.1f\npropk_left_kg %.2f\nqmax_kpa %.2f\n" % (
			", ".join("%s T+%.1f" % (n, t) for t, n in events), pe, apo, inc, e, prop2, propk, stats["qmax"][0] / 1e3))


if __name__ == "__main__":
	main()
