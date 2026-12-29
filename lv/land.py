#!/usr/bin/env python3
"""Step 11 harness: the spaceplane's approach and landing. JSBSim flies the vehicle (aircraft/spaceplane), the flight
software (fsw/sp_alg.c) flies JSBSim, from the outer glideslope at ~3 km to a stop on the runway.

  python3 lv/land.py [--out results/land/nominal] [--wind-head M/S] [--wind-cross M/S] [--dh M] [--dy M] [--dv M/S]

Runway: a generic 2.5 km strip; the runway frame has x along the runway from the threshold, y right, h up.
Navigation: truth (the sensors and navigation come next).
"""
import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import jsbsim  # noqa: E402
import spaceplane as sp  # noqa: E402
from spfsw import MODES, LandingSoftware  # noqa: E402

FT, KTS = 0.3048, 0.514444
HZ, FSW_DIV = 120, 2                  # plant at 120 Hz, flight software at 60 Hz
RUNWAY = {"lat": -31.0, "lon": 136.8, "elev": 0.0, "heading": 0.0, "length": 2500.0}   # generic (ASSUMED)
RE = 6378137.0


class Runway:
	def __init__(self, rw=RUNWAY):
		self.rw = rw
		self.c, self.s = math.cos(math.radians(rw["heading"])), math.sin(math.radians(rw["heading"]))

	def to_rw(self, lat, lon, h):
		n = math.radians(lat - self.rw["lat"]) * RE
		e = math.radians(lon - self.rw["lon"]) * RE * math.cos(math.radians(self.rw["lat"]))
		return np.array([n * self.c + e * self.s, -n * self.s + e * self.c, h - self.rw["elev"]])

	def from_rw(self, x, y):
		n, e = x * self.c - y * self.s, x * self.s + y * self.c
		return (self.rw["lat"] + math.degrees(n / RE), self.rw["lon"] + math.degrees(e / (RE * math.cos(math.radians(self.rw["lat"])))))

	def vel_rw(self, vn, ve, vd):
		return np.array([vn * self.c + ve * self.s, -vn * self.s + ve * self.c, -vd])


def initial_state(rw, x, y, h, heading_deg, v_air, gam_air, alpha, wind_ne=(0.0, 0.0)):
	"""JSBSim initial conditions for wings-level flight at (x, y, h) in the runway frame, on a course through the air
	of heading_deg (true), with airspeed v_air, flight-path angle through the air gam_air [rad] (negative descending)
	and angle of attack alpha [rad], in a steady wind (north, east components of the air's velocity) [m/s]"""
	lat, lon = rw.from_rw(x, y)
	hd = math.radians(heading_deg)
	th = alpha + gam_air
	va_h, va_d = v_air * math.cos(gam_air), -v_air * math.sin(gam_air)
	vn, ve, vd = va_h * math.cos(hd) + wind_ne[0], va_h * math.sin(hd) + wind_ne[1], va_d
	ch, sh, ct, st = math.cos(hd), math.sin(hd), math.cos(th), math.sin(th)
	# body-axis velocity over the ground = velocity through the air + wind, rotated into the body (theta, psi; no bank)
	u = ct * (ch * vn + sh * ve) - st * vd
	v = -sh * vn + ch * ve
	w = st * (ch * vn + sh * ve) + ct * vd
	return {"ic/lat-geod-deg": lat, "ic/long-gc-deg": lon, "ic/h-sl-ft": (h + rw.rw["elev"]) / FT, "ic/terrain-elevation-ft": rw.rw["elev"] / FT,
	        "ic/psi-true-deg": heading_deg, "ic/theta-deg": math.degrees(th), "ic/phi-deg": 0.0,
	        "ic/u-fps": u / FT, "ic/v-fps": v / FT, "ic/w-fps": w / FT}


def wind_ne(wind_head, wind_cross, rw=RUNWAY):
	"""the air's velocity (north, east) for a wind from ahead of the runway (head) and from its right (cross) [m/s]"""
	hd = math.radians(rw["heading"])
	return (-wind_head * math.cos(hd) - wind_cross * math.cos(hd + math.pi / 2),
	        -wind_head * math.sin(hd) - wind_cross * math.sin(hd + math.pi / 2))


COLS = ["t", "x", "y", "h", "vx", "vy", "hdot", "vtas", "veas", "alpha", "beta", "phi", "theta", "psi", "p", "q", "r", "mode",
        *["d_" + n for n in sp.SURF], "sb", "de", "da", "dr", "ddf", "h_ref", "gam", "gam_cmd", "q_cmd", "phi_cmd", "h_mg", "brake",
        "steer", "gear", "wow_main", "wow_nose", "alloc_sat", "nz", "tail", "mach", "qbar", "rtg", "e_ref", "e_err", "alpha_cmd", "n_cmd"]


def simulate(fsw, ic, surf0, wind=(0.0, 0.0), t_max=200.0, quiet=False, rw=None, log_every=1, prop=None):
	"""JSBSim flies the spaceplane from the initial conditions ic (initial_state), the flight software flies JSBSim,
	until the stop, a crash or t_max. surf0: initial surface positions [deg] by name. prop: orbital-engine propellant
	left [kg] (None: full tanks, 28.5 kg). Returns rows, events."""
	f = make_plant(ic, surf0, wind, prop)
	return fly(f, fsw, 0.0, t_max, quiet, rw, log_every)


def make_plant(ic, surf0, wind=(0.0, 0.0), prop=None):
	"""JSBSim with the spaceplane at the initial conditions ic, surfaces at surf0, in a steady wind; one step run"""
	f = jsbsim.FGFDMExec(root_dir=sp.ROOT)
	f.set_debug_level(0)
	f.set_aircraft_path("aircraft")
	f.set_engine_path("engine")
	f.set_systems_path("systems")
	f.load_model("spaceplane")
	f.set_dt(1.0 / HZ)
	for k, x in ic.items():
		f[k] = x
	if prop is not None:
		for k in (0, 1):
			f["propulsion/tank[%d]/contents-lbs" % k] = prop / 2 / 0.45359237
	for s_ in sp.SURF:
		f["fcs/%s-cmd-deg" % s_] = surf0.get(s_, 0.0)
	f["gear/gear-cmd-norm"] = 0.0
	f["gear/gear-pos-norm"] = 0.0
	f.run_ic()
	for s_ in sp.SURF:
		f["fcs/%s-pos-deg" % s_] = surf0.get(s_, 0.0)
	f["gear/gear-pos-norm"] = 0.0
	f.run_ic()
	f["atmosphere/wind-north-fps"] = wind[0] / FT     # the steady wind for the flight (run_ic resets it)
	f["atmosphere/wind-east-fps"] = wind[1] / FT
	f["simulation/integrator/rate/rotational"] = 4
	f["simulation/integrator/position/rotational"] = 4
	f.run()                                           # one step so the air data reflect the wind before the first FSW cycle
	return f


def fly(f, fsw, t0=0.0, t_max=200.0, quiet=False, rw=None, log_every=1):
	"""the landing flight software (TAEM onwards) flies the plant f from time t0 to the stop, a crash or t0 + t_max"""
	rw = rw or Runway()
	hd = math.radians(rw.rw["heading"])
	rows, ev = [], {}
	mode_prev, k_fsw = -1, 0
	for i in range(int(t_max * HZ)):
		t = t0 + i / HZ
		if i % FSW_DIV == 0:
			s = fsw.s
			pos = rw.to_rw(f["position/lat-geod-deg"], f["position/long-gc-deg"], f["position/h-agl-ft"] * FT + rw.rw["elev"])
			vel = rw.vel_rw(f["velocities/v-north-fps"] * FT, f["velocities/v-east-fps"] * FT, f["velocities/v-down-fps"] * FT)
			s.t = t
			s.pos[:] = list(pos)
			s.vel[:] = list(vel)
			s.phi, s.theta = f["attitude/phi-rad"], f["attitude/theta-rad"]
			s.psi = math.atan2(math.sin(f["attitude/psi-rad"] - hd), math.cos(f["attitude/psi-rad"] - hd))
			s.w[:] = [f["velocities/p-rad_sec"], f["velocities/q-rad_sec"], f["velocities/r-rad_sec"]]
			s.vtas = f["velocities/vtrue-fps"] * FT
			s.qbar = f["aero/qbar-psf"] * 47.880259
			s.alpha, s.beta = f["aero/alpha-rad"], f["aero/beta-rad"]
			s.mach = f["velocities/mach"]
			s.h_radar = pos[2] if pos[2] < 1500.0 else -1.0     # radar altimeter range
			s.wow_main = int(f["gear/unit[1]/WOW"] > 0 or f["gear/unit[2]/WOW"] > 0)
			s.wow_nose = int(f["gear/unit/WOW"] > 0)
			c = fsw.step()
			for k, name in enumerate(sp.SURF):
				f["fcs/%s-cmd-deg" % name] = c.surf[k]
			f["gear/gear-cmd-norm"] = c.gear
			f["fcs/left-brake-cmd-norm"] = c.brake
			f["fcs/right-brake-cmd-norm"] = c.brake
			f["fcs/steer-cmd-norm"] = c.steer
			if c.mode != mode_prev:
				ev.setdefault(MODES[c.mode], t)
				if not quiet:
					print("T+%6.1f s  %-9s x %8.0f m  y %7.0f m  h %7.0f m  V %5.1f m/s  M %.2f" % (t, MODES[c.mode], pos[0], pos[1], pos[2], s.vtas, s.mach))
				mode_prev = c.mode
			k_fsw += 1
			if k_fsw % log_every == 0 or c.mode >= MODES.index("PREFLARE"):
				tail = f["contact/unit[5]/WOW"]
				rows.append([t, *pos, *vel, s.vtas, c.v_eas, math.degrees(s.alpha), math.degrees(s.beta), math.degrees(s.phi), math.degrees(s.theta),
				             math.degrees(s.psi), *[math.degrees(x) for x in s.w], c.mode, *list(c.surf), c.sb, c.de, c.da, c.dr, c.ddf, c.h_ref,
				             math.degrees(c.gam), math.degrees(c.gam_cmd), math.degrees(c.q_cmd), math.degrees(c.phi_cmd), c.h_mg, c.brake, c.steer,
				             f["gear/gear-pos-norm"], s.wow_main, s.wow_nose, c.alloc_sat, -f["accelerations/n-pilot-z-norm"], tail,
				             s.mach, s.qbar, c.rtg, c.e_ref, c.e_err, math.degrees(c.alpha_cmd), c.n_cmd])
			if c.mode == MODES.index("STOPPED"):
				break
		f.run()
		if f["position/h-agl-ft"] < -5 or f["velocities/vt-fps"] != f["velocities/vt-fps"]:
			ev["CRASH"] = t
			break
	return np.array(rows), ev


def write_csv(path, A, cols=COLS):
	os.makedirs(os.path.dirname(path), exist_ok=True)
	with open(path, "w", newline="") as fh:
		w = csv.writer(fh)
		w.writerow(cols)
		w.writerows(A.tolist())


def run(out=None, wind_head=0.0, wind_cross=0.0, dh=0.0, dy=0.0, dv=0.0, t_max=200.0, quiet=False, fsw_set=None):
	rw = Runway()
	fsw = LandingSoftware()
	fsw.load_vehicle(sp)
	if fsw_set:
		fsw.set(**fsw_set)
	p = fsw.p
	# initial condition: on the outer glideslope at 3 km, at the reference speed, in equilibrium with the air mass. The
	# glideslope over the ground is the one the flight software will choose for this wind (as energy management would
	# deliver the vehicle onto it): steeper in a headwind, so that the path through the air is gam_ogs.
	h0 = 3000.0 + dh
	rho, sos = sp.isa(h0)
	v0 = p.v_ref * math.sqrt(1.225 / rho) + dv
	vh = v0 * math.cos(p.gam_ogs)
	g1 = math.atan(math.tan(p.gam_ogs) * vh / (vh - wind_head))
	x0 = p.x_ogs - 3000.0 / math.tan(g1)
	a0, de0, _, _, _ = sp.trim_glide(v0, h0)
	fsw.p.de0 = de0                                  # hand-over: the elevator the vehicle arrives with
	wnd = wind_ne(wind_head, wind_cross)
	ic = initial_state(rw, x0, dy, h0, RUNWAY["heading"], v0, -p.gam_ogs, math.radians(a0), wnd)
	A, ev = simulate(fsw, ic, {"wfl": de0, "wfr": de0}, wnd, t_max, quiet, rw)
	cols = COLS
	res = summary(A, cols, ev)
	if out:
		write_csv(os.path.join(out, "land.csv"), A)
	if not quiet:
		report(res)
	return res, A, cols


def summary(A, cols, ev):
	C = {n: A[:, k] for k, n in enumerate(cols)}
	r = {"events": ev}
	td = np.where(C["wow_main"] > 0)[0]
	ogs = C["mode"] == MODES.index("OGS")
	if ogs.any():
		k = ogs & (C["t"] > 10)
		r["ogs_h_err"] = float(np.abs(C["h"][k] - C["h_ref"][k]).max()) if k.any() else float("nan")
		r["ogs_v_err"] = float(np.abs(C["veas"][k] - 105.0).max()) if k.any() else float("nan")
		r["ogs_sb"] = (float(C["sb"][k].min()), float(C["sb"][k].max())) if k.any() else (0, 0)
	air = C["wow_main"] == 0
	r["nz_max"] = float(C["nz"][air].max()) if air.any() else float("nan")
	r["theta_max"] = float(C["theta"].max())
	r["alloc_sat_frac"] = float(C["alloc_sat"][air].mean()) if air.any() else 0.0
	r["tail_strike"] = bool((C["tail"] > 0).any())
	if len(td):
		k = td[0]
		r["td"] = {"t": float(C["t"][k]), "x": float(C["x"][k]), "y": float(C["y"][k]), "sink": float(-C["hdot"][k]),
		           "vtas": float(C["vtas"][k]), "vg": float(math.hypot(C["vx"][k], C["vy"][k])), "theta": float(C["theta"][k]),
		           "alpha": float(C["alpha"][k]), "phi": float(C["phi"][k]), "psi": float(C["psi"][k])}
		gnd = np.arange(len(A)) >= k
		r["rollout"] = {"x_stop": float(C["x"][-1]), "y_max": float(np.abs(C["y"][gnd]).max()), "stopped": bool(C["mode"][-1] == MODES.index("STOPPED")),
		                "t_stop": float(C["t"][-1])}
	return r


def report(r):
	ev = r["events"]
	print("events: " + ", ".join("%s T+%.1f" % (k, v) for k, v in ev.items()))
	if "ogs_h_err" in r:
		print("outer glideslope: height error max %.1f m, speed error max %.1f m/s, speedbrake %.1f-%.1f deg"
		      % (r["ogs_h_err"], r["ogs_v_err"], r["ogs_sb"][0], r["ogs_sb"][1]))
	print("peak load factor %.2f g, peak pitch %.1f deg, allocation saturated %.1f %% of the flight%s"
	      % (r["nz_max"], r["theta_max"], 100 * r["alloc_sat_frac"], ", TAIL STRIKE" if r["tail_strike"] else ""))
	if "td" in r:
		d = r["td"]
		print("touchdown: %.0f m past the threshold, %.2f m off the centreline, sink %.2f m/s, airspeed %.1f m/s (ground %.1f), "
		      "pitch %.1f deg, alpha %.1f deg, bank %.1f deg, heading %.1f deg"
		      % (d["x"], d["y"], d["sink"], d["vtas"], d["vg"], d["theta"], d["alpha"], d["phi"], d["psi"]))
		ro = r["rollout"]
		print("rollout: %s at %.0f m past the threshold (%.0f m of runway left), max %.2f m off the centreline"
		      % ("stopped" if ro["stopped"] else "NOT STOPPED", ro["x_stop"], RUNWAY["length"] - ro["x_stop"], ro["y_max"]))
	else:
		print("NO TOUCHDOWN")


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--out", default="results/land/nominal")
	ap.add_argument("--wind-head", type=float, default=0.0, help="headwind [m/s]")
	ap.add_argument("--wind-cross", type=float, default=0.0, help="crosswind from the right [m/s]")
	ap.add_argument("--dh", type=float, default=0.0, help="initial height offset [m]")
	ap.add_argument("--dy", type=float, default=0.0, help="initial offset from the centreline [m]")
	ap.add_argument("--dv", type=float, default=0.0, help="initial speed offset [m/s]")
	ap.add_argument("--set", action="append", default=[], help="flight-software parameter NAME=VALUE")
	a = ap.parse_args()
	fs = {k: float(v) for k, v in (s.split("=") for s in a.set)}
	run(a.out, a.wind_head, a.wind_cross, a.dh, a.dy, a.dv, fsw_set=fs)


if __name__ == "__main__":
	main()
