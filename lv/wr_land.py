#!/usr/bin/env python3
"""Step 20 harness: the waverider's approach and landing. JSBSim flies the vehicle (aircraft/waverider), the flight
software (fsw/wr_alg.c) flies JSBSim, from the outer glideslope at 3 km to a stop on the runway.

  python3 lv/wr_land.py [--out results/wr_land/nominal] [--wind-head M/S] [--wind-cross M/S] [--dh M] [--dy M] [--dv M/S]
                        [--sas 0] [--k-cm F] [--dcm D] [--k-cz F] [--k-cx F] [--rate DEG/S]

The runway, its frame and the initial-condition helpers are the HL-20's (lv/land.py). Navigation: truth.
--sas 0 switches the angle-of-attack feedback off (the airframe's own instability appears within a second).
--k-cm / --dcm / --k-cz / --k-cx disturb the PLANT only (the onboard model stays nominal): the pitch stiffness
(dCm/dalpha scaled), a pitching-moment offset, lift and drag scale factors. --rate changes the actuators' rate limit.
"""
import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import jsbsim  # noqa: E402
import wr_vehicle as V  # noqa: E402
from land import RUNWAY, Runway, initial_state, wind_ne, FT  # noqa: E402
from wrfsw import MODES, TELEM, LandingSoftware  # noqa: E402

HZ, FSW_DIV = 120, 2                  # plant at 120 Hz, flight software at 60 Hz
PROP_LEFT = 2.0                       # orbital-engine propellant left at landing [kg] (a reserve)
COLS = ["t", "x", "y", "h", "vx", "vy", "hdot", "vtas", "alpha", "beta", "phi", "theta", "psi", "p", "q", "r", "mode",
        *["d_" + n for n in V.SURF], *["pos_" + n for n in V.SURF], *TELEM, "gear", "wow_main", "wow_nose", "alloc_sat", "nz", "tail",
        "tip", "mach", "qbar", "brake", "steer", "l_aero", "l_gear", "n_aero", "n_gear", "fy_gear"]
LBFT, LBF = 1.3558179, 4.4482216


def make_plant(ic, surf0, wind=(0.0, 0.0), plant_set=None):
	f = jsbsim.FGFDMExec(root_dir=V.ROOT)
	f.set_debug_level(0)
	f.set_aircraft_path("aircraft")
	f.set_engine_path("engine")
	f.set_systems_path("systems")
	f.load_model("waverider")
	f.set_dt(1.0 / HZ)
	for k, x in ic.items():
		f[k] = x
	for s_ in V.SURF:
		f["fcs/%s-cmd-deg" % s_] = surf0.get(s_, 0.0)
	for k in (0, 1):                                  # the orbital engine's propellant, mostly burnt by the deorbit burn
		f["propulsion/tank[%d]/contents-lbs" % k] = PROP_LEFT / 2 / 0.45359237
	f["gear/gear-cmd-norm"] = 0.0
	f["gear/gear-pos-norm"] = 0.0
	f.run_ic()
	for s_ in V.SURF:
		f["fcs/%s-pos-deg" % s_] = surf0.get(s_, 0.0)
	f["gear/gear-pos-norm"] = 0.0
	f.run_ic()
	f["atmosphere/wind-north-fps"] = wind[0] / FT
	f["atmosphere/wind-east-fps"] = wind[1] / FT
	for k, x in (plant_set or {}).items():
		f[k] = x
	f["simulation/integrator/rate/rotational"] = 4
	f["simulation/integrator/position/rotational"] = 4
	f.run()
	return f


def skid_friction(f):
	"""the skids' friction as one force SKID_MU N against the contact point's velocity: the XML gives the cornering part
	(SKID_MU sin(slip)); the along-axis part, SKID_MU cos(slip), is set here every step (JSBSim's rolling friction is a
	constant otherwise, which at 20 deg of crab pushes sideways as hard as the rudders' side force)"""
	for k in range(3):
		if f["gear/unit[%d]/WOW" % k] > 0:
			f["gear/unit[%d]/rolling_friction_coeff" % k] = V.SKID_MU * abs(math.cos(math.radians(f["gear/unit[%d]/slip-angle-deg" % k])))


def fly(f, fsw, t_max=200.0, quiet=False, rw=None, log_every=1, k_cm=1.0, rate=None, delay=0):
	"""the flight software flies the plant f to the stop, a crash or t_max. k_cm: plant pitch-stiffness scale (an
	extra pitching moment (k_cm - 1) * dCm/dalpha * (alpha - alpha_ref), applied through wr/dcm). rate: actuator rate
	limit [deg/s] enforced here on the commands (the XML actuators then follow within their own, faster limit).
	delay: whole flight-software frames between the software's surface commands and the plant (transport delay,
	chapter 29.9); the software keeps its own, undelayed commands."""
	import collections
	held = collections.deque()
	rw = rw or Runway()
	hd = math.radians(rw.rw["heading"])
	rows, ev = [], {}
	mode_prev, k_fsw = -1, 0
	dcm0 = f["wr/dcm"]
	cmd_prev = {s_: f["fcs/%s-pos-deg" % s_] for s_ in V.SURF}
	cma = None
	if k_cm != 1.0:
		cma = fsw.p                                   # the nominal onboard model gives dCm/dalpha for the plant disturbance
	for i in range(int(t_max * HZ)):
		t = i / HZ
		if cma is not None:
			from wr_control import tab
			a = f["aero/alpha-rad"]
			f["wr/dcm"] = dcm0 + (k_cm - 1.0) * tab(cma.cm_a, a, f["velocities/mach"]) * (a - math.radians(4.0)) * (f["wr/w-hyp"] < 0.5)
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
			s.h_radar = pos[2] if pos[2] < 1500.0 else -1.0
			s.wow_main = int(f["gear/unit[1]/WOW"] > 0 or f["gear/unit[2]/WOW"] > 0)
			s.wow_nose = int(f["gear/unit/WOW"] > 0)
			c = fsw.step()
			held.append(list(c.surf))
			surf = held.popleft() if len(held) > delay else held[0]
			for k, name in enumerate(V.SURF):
				u = surf[k]
				if rate is not None:
					u = cmd_prev[name] + max(-rate / 60.0, min(rate / 60.0, u - cmd_prev[name]))
					cmd_prev[name] = u
				f["fcs/%s-cmd-deg" % name] = u
			f["gear/gear-cmd-norm"] = c.gear
			f["fcs/left-brake-cmd-norm"] = c.brake
			f["fcs/right-brake-cmd-norm"] = c.brake
			f["fcs/steer-cmd-norm"] = c.steer
			if c.mode != mode_prev:
				ev.setdefault(MODES[c.mode], t)
				if not quiet:
					print("T+%6.1f s  %-9s x %7.0f m  y %6.1f m  h %6.0f m  V %5.1f m/s  alpha %5.1f  theta %5.1f" % (
						t, MODES[c.mode], pos[0], pos[1], pos[2], s.vtas, math.degrees(s.alpha), math.degrees(s.theta)))
				mode_prev = c.mode
			k_fsw += 1
			if k_fsw % log_every == 0 or c.mode >= MODES.index("FLARE"):
				rows.append([t, *pos, *vel, s.vtas, math.degrees(s.alpha), math.degrees(s.beta), math.degrees(s.phi), math.degrees(s.theta),
				             math.degrees(s.psi), *[math.degrees(x) for x in s.w], c.mode, *list(c.surf),
				             *[f["fcs/%s-pos-deg" % n] for n in V.SURF], *[getattr(c, n) for n in TELEM], f["gear/gear-pos-norm"],
				             s.wow_main, s.wow_nose, c.alloc_sat, -f["accelerations/n-pilot-z-norm"], f["contact/unit[5]/WOW"],
				             max(f["contact/unit[6]/WOW"], f["contact/unit[7]/WOW"]), s.mach, s.qbar, c.brake, c.steer,
				             f["moments/l-aero-lbsft"] * LBFT, f["moments/l-gear-lbsft"] * LBFT, f["moments/n-aero-lbsft"] * LBFT,
				             f["moments/n-gear-lbsft"] * LBFT, f["forces/fby-gear-lbs"] * LBF])
			if c.mode == MODES.index("STOPPED"):
				break
		skid_friction(f)
		f.run()
		airborne = f["gear/unit[1]/WOW"] == 0 and f["gear/unit[2]/WOW"] == 0
		if (f["position/h-agl-ft"] < -5 or f["velocities/vt-fps"] != f["velocities/vt-fps"] or (airborne and abs(f["aero/alpha-deg"]) > 60)
		        or abs(f["attitude/phi-rad"]) > 1.2):
			ev["CRASH"] = t
			break
	return np.array(rows), ev


_LM = V.mass_properties(("orbital-engine propellant",))
LAND_M, LAND_CG = _LM[0] + PROP_LEFT, _LM[1]            # the landing mass (as the flight software's load_vehicle)


def glide_trim(T, v, h, gam_target):
	"""speedbrake [deg], alpha, elevon [deg] for a steady glide at airspeed v down gam_target [deg] (bisection on the
	speedbrake; 0 if even the clean glide is steeper)"""
	lo, hi = 0.0, 30.0
	a, de, g, _, _ = V.trim_glide(T, v, h, mass=LAND_M, cg=LAND_CG, speedbrake=0.0)
	if g < gam_target:
		return 0.0, a, de
	for _ in range(25):
		m = 0.5 * (lo + hi)
		a, de, g, _, _ = V.trim_glide(T, v, h, mass=LAND_M, cg=LAND_CG, speedbrake=m)
		if g > gam_target:
			lo = m
		else:
			hi = m
	a, de, g, _, _ = V.trim_glide(T, v, h, mass=LAND_M, cg=LAND_CG, speedbrake=0.5 * (lo + hi))
	return 0.5 * (lo + hi), a, de


def run(out=None, wind_head=0.0, wind_cross=0.0, dh=0.0, dy=0.0, dv=0.0, t_max=200.0, quiet=False, fsw_set=None, plant_set=None,
        k_cm=1.0, rate=None, T=None, delay=0):
	rw = Runway()
	T = V.build_tables(False) if T is None else T
	fsw = LandingSoftware()
	fsw.load_vehicle(V, T)
	if fsw_set:
		fsw.set(**fsw_set)
	p = fsw.p
	h0 = 3000.0 + dh
	rho, sos = V.isa(h0)
	v0 = p.v_ref * math.sqrt(1.225 / rho) + dv
	vh = v0 * math.cos(p.gam_ogs)
	g1 = math.atan(math.tan(p.gam_ogs) * vh / (vh - wind_head))
	x0 = p.x_ogs - 3000.0 / math.tan(g1)             # dh puts the vehicle above (below) the glideslope
	sb0, a0, de0 = glide_trim(T, v0, h0, -math.degrees(p.gam_ogs))
	# hand-over: start the pitch integrator so that the law's first elevon command is the trim one
	mde, ma = fsw.schedule(0.5 * rho * v0 * v0, math.radians(a0), v0 / sos)
	p.de0 = de0 - (-(ma - p.ma_des) / mde * math.radians(a0) if p.sas > 0.5 else 0.0)
	wnd = wind_ne(wind_head, wind_cross)
	ic = initial_state(rw, x0, dy, h0, RUNWAY["heading"], v0, -p.gam_ogs, math.radians(a0), wnd)
	f = make_plant(ic, {"ell": de0, "elr": de0, "rul": sb0, "rur": -sb0}, wnd, plant_set)
	A, ev = fly(f, fsw, t_max, quiet, rw, 1, k_cm, rate, delay)
	res = summary(A, ev, p)
	if out:
		os.makedirs(out, exist_ok=True)
		with open(os.path.join(out, "wr_land.csv"), "w", newline="") as fh:
			w = csv.writer(fh)
			w.writerow(COLS)
			w.writerows(A.tolist())
	if not quiet:
		report(res)
	return res, A


def summary(A, ev, p):
	C = {n: A[:, k] for k, n in enumerate(COLS)}
	r = {"events": ev, "crash": "CRASH" in ev}
	td = np.where(C["wow_main"] > 0)[0]
	ogs = (C["mode"] == MODES.index("OGS")) & (C["t"] > 10)
	if ogs.any():
		r["ogs_h_err"] = float(np.abs(C["h"][ogs] - C["h_ref"][ogs]).max())
		r["ogs_v_err"] = float(np.abs(C["v_eas"][ogs] - p.v_ref).max())
		r["ogs_sb"] = (float(C["sb"][ogs].min()), float(C["sb"][ogs].max()))
	air = C["wow_main"] == 0
	r["nz_max"] = float(C["nz"][air].max()) if air.any() else float("nan")
	r["theta_max"] = float(C["theta"].max())
	r["alpha_max"] = float(C["alpha"][air].max()) if air.any() else float("nan")
	r["alloc_sat_frac"] = float(C["alloc_sat"][air].mean()) if air.any() else 0.0
	r["elevon_max"] = float(np.abs(np.r_[C["pos_ell"], C["pos_elr"]]).max())
	r["elevon_rate_max"] = float(np.abs(np.diff(C["pos_ell"]) / np.diff(C["t"]).clip(1e-6)).max()) if len(A) > 2 else 0.0
	r["tail_strike"] = bool((C["tail"] > 0).any())
	r["tip_strike"] = bool((C["tip"] > 0).any())
	if len(td):
		k = td[0]
		r["td"] = {"t": float(C["t"][k]), "x": float(C["x"][k]), "y": float(C["y"][k]), "sink": float(-C["hdot"][k]),
		           "vtas": float(C["vtas"][k]), "vg": float(math.hypot(C["vx"][k], C["vy"][k])), "theta": float(C["theta"][k]),
		           "alpha": float(C["alpha"][k]), "phi": float(C["phi"][k]), "psi": float(C["psi"][k]), "beta": float(C["beta"][k])}
		gnd = np.arange(len(A)) >= k
		r["rollout"] = {"x_stop": float(C["x"][-1]), "y_max": float(np.abs(C["y"][gnd]).max()),
		                "stopped": bool(C["mode"][-1] == MODES.index("STOPPED")), "t_stop": float(C["t"][-1])}
	return r


def report(r):
	ev = r["events"]
	print("events: " + ", ".join("%s T+%.1f" % (k, v) for k, v in ev.items()))
	if "ogs_h_err" in r:
		print("outer glideslope: height error max %.1f m, speed error max %.1f m/s, speedbrake %.1f-%.1f deg" % (
			r["ogs_h_err"], r["ogs_v_err"], r["ogs_sb"][0], r["ogs_sb"][1]))
	print("peak load factor %.2f g, peak pitch %.1f deg, peak alpha %.1f deg, elevons up to %.1f deg at up to %.0f deg/s, "
	      "lateral allocation saturated %.1f %% of the flight%s%s" % (
		      r["nz_max"], r["theta_max"], r["alpha_max"], r["elevon_max"], r["elevon_rate_max"], 100 * r["alloc_sat_frac"],
		      ", TAIL STRIKE" if r["tail_strike"] else "", ", WINGTIP STRIKE" if r["tip_strike"] else ""))
	if "td" in r:
		d = r["td"]
		print("touchdown: %.0f m past the threshold, %.2f m off the centreline, sink %.2f m/s, airspeed %.1f m/s (ground %.1f), "
		      "pitch %.1f deg, alpha %.1f deg, bank %.1f deg, heading %.1f deg, sideslip %.1f deg" % (
			      d["x"], d["y"], d["sink"], d["vtas"], d["vg"], d["theta"], d["alpha"], d["phi"], d["psi"], d["beta"]))
		ro = r["rollout"]
		print("rollout: %s at %.0f m past the threshold (%.0f m of runway left), max %.2f m off the centreline" % (
			"stopped" if ro["stopped"] else "NOT STOPPED", ro["x_stop"], RUNWAY["length"] - ro["x_stop"], ro["y_max"]))
	else:
		print("NO TOUCHDOWN" + (" (CRASH)" if r["crash"] else ""))


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--out", default="results/wr_land/nominal")
	ap.add_argument("--wind-head", type=float, default=0.0)
	ap.add_argument("--wind-cross", type=float, default=0.0)
	ap.add_argument("--dh", type=float, default=0.0)
	ap.add_argument("--dy", type=float, default=0.0)
	ap.add_argument("--dv", type=float, default=0.0)
	ap.add_argument("--sas", type=float, default=1.0)
	ap.add_argument("--k-cm", type=float, default=1.0, help="plant pitch stiffness scale")
	ap.add_argument("--dcm", type=float, default=0.0, help="plant pitching-moment offset")
	ap.add_argument("--k-cz", type=float, default=1.0)
	ap.add_argument("--k-cx", type=float, default=1.0)
	ap.add_argument("--rate", type=float, default=None, help="actuator rate limit [deg/s]")
	ap.add_argument("--t-max", type=float, default=200.0)
	a = ap.parse_args()
	run(a.out, a.wind_head, a.wind_cross, a.dh, a.dy, a.dv, a.t_max, fsw_set={"sas": a.sas},
	    plant_set={"wr/dcm": a.dcm, "wr/k-cz": a.k_cz, "wr/k-cx": a.k_cx}, k_cm=a.k_cm, rate=a.rate)


if __name__ == "__main__":
	main()
