#!/usr/bin/env python3
"""Step 22: the waverider's hypersonic entry, from the entry interface (120 km, 7.5 km/s) to the TAEM interface
(Mach 2.5). JSBSim (6-DOF, round rotating Earth, the 12 reaction jets as external forces) with the entry flight
software (fsw/wr_ent.c) in the loop; then, unless --entry-only, the TAEM and landing flight software (fsw/wr_alg.c)
in the same simulation, to the stop.

  PYTHONPATH=.pylib python3 lv/wr_ent.py [--dv 105] [--az 60] [--range KM] [--drange KM] [--cross 0] [--dgam 0]
                                         [--rho 1.0] [--kcx 1.0] [--kcz 1.0] [--dcm 0] [--set k=v ...] [--entry-only]
                                         [--replay results/wr_ent/replay.npz]

The entry interface follows from the orbit (V.H_ORBIT: 300 km since chapter 27.8, the launcher inserting the vehicle
directly; 400 km before) and the deorbit burn --dv, as for the HL-20 (lv/sp_entry.py): its
inertial speed and flight-path angle, less the Earth's rotation. It is placed on the great circle arriving at the HAC
exit with azimuth --az, as far out as the ground would plan it: the pre-entry flown, plus the flight software's own
range prediction at range factor 1 (--range overrides, --drange adds an error). Dispersions: --rho density factor,
--kcx/--kcz axial/normal force factors, --dcm a pitching-moment coefficient (the plant only).
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import land  # noqa: E402
import sp_entry as SPE  # noqa: E402
import wr_land as WL  # noqa: E402
import wr_vehicle as V  # noqa: E402
from wrfsw import EntrySoftware, ENTRY_MODES  # noqa: E402

FT, LBF, SLUG = SPE.FT, SPE.LBF, SPE.SLUG
HZ, DIV = 120, 2
RE_S, OMEGA = SPE.RE_S, SPE.OMEGA
K_SG = SPE.K_SG
COLS = ["t", "lat", "lon", "h", "v", "gam", "chi", "mach", "qbar", "qbar_est", "heat", "heat_est", "alpha", "beta", "sigma", "alpha_cmd",
        "sigma_cmd", "mode", "drag", "d_ref", "hdot", "hdot_ref", "ld_cmd", "k_range", "range", "dpsi", "reversals", "p", "q", "r",
        "ell", "elr", "bf", "rul", "rur", "da", "da_lim", "jet_imp", "w_roll", "w_pitch", "w_yaw", "nz", "tau_x", "tau_y", "tau_z", "jets_on",
        "mass"]


_TAEM_START = {}


def taem_start(T=None):
	"""the TAEM reference's start (wr_taem.reference): range to go via the HAC, height, speed (cached per process)"""
	if not _TAEM_START:
		import wr_taem as TA
		fsw, aero, st, traj, _ = TA.setup(None, TA.Q_TAEM, T)
		_TAEM_START.update(st, r_hac=fsw.p.r_hac, x_hx=fsw.p.x_hx)
	return _TAEM_START


def entry_software(T=None, fsw_set=None, mass=None):
	efs = EntrySoftware()
	m = mass if mass is not None else V.mass_properties(("orbital-engine propellant",))[0] + WL.PROP_LEFT
	efs.load_vehicle(V, m, land.RUNWAY, T)
	st = taem_start(T)
	efs.set(r_taem=st["range"], r_hac=st["r_hac"], x_hx=st["x_hx"], h_end=st["h"], v_end=st["V"])
	if fsw_set:
		efs.set(**fsw_set)
	return efs


def entry_interface(efs, rng, az_f, cross, dv, dgam=0.0, h=SPE.H_EI):
	"""JSBSim initial conditions at the entry interface (as lv/sp_entry.py), alpha from the top of the profile, wings
	level; returns them and (Earth-relative speed, flight-path angle [deg])"""
	p = efs.p
	lat_t = p.rw_lat + p.x_hx * math.cos(p.rw_hdg) / RE_S
	lon_t = p.rw_lon + p.x_hx * math.sin(p.rw_hdg) / (RE_S * math.cos(p.rw_lat))
	lat, lon = SPE.destination(lat_t, lon_t, math.radians(az_f) + math.pi, rng + p.r_taem)
	hdi = SPE.azimuth(lat, lon, lat_t, lon_t) + math.radians(cross)
	vi, gi = SPE.ei_from_deorbit(dv, V.H_ORBIT)
	gi = math.radians(gi + dgam)
	vn = vi * math.cos(gi) * math.cos(hdi)
	ve = vi * math.cos(gi) * math.sin(hdi) - OMEGA * (RE_S + h) * math.cos(lat)
	vd = -vi * math.sin(gi)
	speed = math.sqrt(vn * vn + ve * ve + vd * vd)
	g = math.asin(-vd / speed)
	hd = math.atan2(ve, vn)
	al = math.radians(p.alpha_tab[-1])
	th = al + g
	ch, sh, ct, st = math.cos(hd), math.sin(hd), math.cos(th), math.sin(th)
	u = ct * (ch * vn + sh * ve) - st * vd
	v = -sh * vn + ch * ve
	w = st * (ch * vn + sh * ve) + ct * vd
	return {"ic/lat-geod-deg": math.degrees(lat), "ic/long-gc-deg": math.degrees(lon), "ic/h-sl-ft": h / FT, "ic/terrain-elevation-ft": 0.0,
	        "ic/psi-true-deg": math.degrees(hd), "ic/theta-deg": math.degrees(th), "ic/phi-deg": 0.0,
	        "ic/u-fps": u / FT, "ic/v-fps": v / FT, "ic/w-fps": w / FT}, (speed, math.degrees(g))


def entry_plant(efs, ic, rho_k=1.0, k_cx=1.0, k_cz=1.0, dcm=0.0):
	p = efs.p
	de0 = p.de_trim[len(p.de_trim) - 1]
	f = WL.make_plant(ic, {"ell": de0, "elr": de0, "bf": p.bf_trim}, (0.0, 0.0),
	                  {"wr/rho-k": rho_k, "wr/k-cx": k_cx, "wr/k-cz": k_cz, "wr/dcm": dcm})
	return f


def plan_range(az_f=60.0, cross=0.0, dv=105.0, dgam=0.0, fsw_set=None, T=None):
	"""the ground's choice of entry-interface range: fly the pre-entry from a trial distance, then add the flight
	software's own range prediction at range factor 1"""
	r0 = 10000e3
	r, _ = run(None, r0, az_f, cross, dv, dgam, quiet=True, fsw_set=fsw_set, entry_only=True, stop_at="GLIDE", T=T)
	if "stop" not in r:
		raise RuntimeError("planning: the trial entry never reached the glide; events %s" % r["events"])
	st = r["stop"]
	efs = entry_software(T, fsw_set)
	return (r0 - st["range"]) + efs.range_predict(st["v"], 1.0, st["vrot"])


def fly_entry(f, efs, t_max, quiet=False, rho_k=1.0, stop_at=None):
	jets = [n.replace("-", "") for n, _, _ in V.RCS_JETS]
	rows, ev = [], {}
	s, mode_prev, c, t = efs.s, -1, None, 0.0
	peak = {"heat": 0.0, "qbar": 0.0, "nz": 0.0, "beta": 0.0}
	res = {}
	for i in range(int(t_max * HZ)):
		t = i / HZ
		if i % DIV == 0:
			m = SPE.sense(f, s, t)
			c = efs.step()
			for k, name in enumerate(V.SURF):
				f["fcs/%s-cmd-deg" % name] = c.surf[k]
			if c.mode != mode_prev:
				ev.setdefault(ENTRY_MODES[c.mode], t)
				if not quiet:
					print("T+%7.1f s  %-6s h %6.1f km  V %6.0f m/s  range %6.0f km  drag %5.2f m/s2" % (t, ENTRY_MODES[c.mode], s.h / 1e3, c.v,
					                                                                                  c.range / 1e3, c.drag))
				mode_prev = c.mode
			rho = f["atmosphere/rho-slugs_ft3"] * SLUG / FT ** 3 * rho_k
			vt = f["velocities/vtrue-fps"] * FT
			heat = K_SG * math.sqrt(rho / V.R_LE) * vt ** 3
			qb = f["aero/qbar-psf"] * 47.880259 * rho_k
			nz = math.hypot(c.drag, c.lift) / 9.80665
			if s.h < 100e3:
				peak["heat"], peak["qbar"], peak["nz"] = max(peak["heat"], heat), max(peak["qbar"], qb), max(peak["nz"], nz)
				peak["beta"] = max(peak["beta"], abs(math.degrees(c.beta)))
			if i % (HZ // 2) == 0:
				rows.append([t, f["position/lat-geod-deg"], f["position/long-gc-deg"], s.h, c.v, math.degrees(c.gam),
				             math.degrees(math.atan2(s.v_ned[1], s.v_ned[0])), f["velocities/mach"], qb, c.qbar, heat, c.heat,
				             math.degrees(c.alpha), math.degrees(c.beta), math.degrees(c.sigma), math.degrees(c.alpha_cmd), math.degrees(c.sigma_cmd),
				             c.mode, c.drag, c.d_ref, c.hdot, c.hdot_ref, c.ld_cmd, c.k_range, c.range, math.degrees(c.dpsi), c.reversals,
				             *[math.degrees(x) for x in s.w], *list(c.surf), c.da, c.da_lim, c.jet_imp, c.w_roll, c.w_pitch, c.w_yaw, nz,
				             *list(c.tau), sum(1 for x in c.jet_on if x > 0), m])
			if c.mode == ENTRY_MODES.index("DONE"):
				break
			if stop_at is not None and c.mode == ENTRY_MODES.index(stop_at):
				res["stop"] = {"range": c.range, "v": c.v, "vrot": OMEGA * (RE_S + s.h) * math.cos(s.lat) * math.sin(math.atan2(s.v_ned[1], s.v_ned[0]))}
				break
		dt = 1.0 / HZ
		sub = i % DIV
		for j, name in enumerate(jets):
			frac = min(max(c.jet_on[j] - sub * dt, 0.0), dt) / dt
			f["external_reactions/rcs_%s/magnitude" % name] = V.RCS_F * frac / LBF
		f.run()
		if f["position/h-agl-ft"] < 0 or f["velocities/vt-fps"] != f["velocities/vt-fps"]:
			ev["CRASH"] = t
			break
		if abs(c.beta) > math.radians(30.0) or abs(c.alpha - c.alpha_cmd) > math.radians(30.0):
			ev["LOST CONTROL"] = t
			break
	A = np.array(rows)
	res.update({"events": ev, "peak": peak, "jet_imp": c.jet_imp, "reversals": c.reversals, "t_end": t, "c": c})
	if "DONE" in ev:
		rw = land.Runway()
		pos = rw.to_rw(f["position/lat-geod-deg"], f["position/long-gc-deg"], f["position/h-agl-ft"] * FT)
		res["taem_if"] = {"t": t, "x": pos[0], "y": pos[1], "h": pos[2], "v": c.v, "mach": f["velocities/mach"], "gam": math.degrees(c.gam),
		                  "qbar": f["aero/qbar-psf"] * 47.880259 * rho_k, "range": c.range, "dpsi": math.degrees(c.dpsi),
		                  "alpha": math.degrees(c.alpha), "psi": f["attitude/psi-deg"], "mass": f["inertia/mass-slugs"] * SLUG}
	return res, A


def run(out=None, rng=None, az_f=60.0, cross=0.0, dv=105.0, dgam=0.0, rho_k=1.0, k_cx=1.0, k_cz=1.0, dcm=0.0, drange=0.0,
        t_max=3000.0, quiet=False, fsw_set=None, entry_only=False, stop_at=None, T=None, taem_set=None, replay_path=None):
	efs = entry_software(T, fsw_set)
	if rng is None:
		rng = plan_range(az_f, cross, dv, dgam, fsw_set, T)
	rng += drange
	ic, (speed, gamma) = entry_interface(efs, rng, az_f, cross, dv, dgam)
	f = entry_plant(efs, ic, rho_k, k_cx, k_cz, dcm)
	if replay_path:                       # the replay log for the viewers (lv/replay.py), entry to the stop
		import replay
		f = replay.Recorder(f, "waverider")
	if not quiet:
		vi, gi = SPE.ei_from_deorbit(dv, V.H_ORBIT)
		print("entry interface (deorbit burn %.0f m/s: inertial %.0f m/s at %.2f deg): %.2f deg, %.2f deg, 120 km, Earth-relative %.0f m/s at "
		      "%.2f deg, heading %.1f deg; %.0f km to the TAEM interface; %.1f kg" % (dv, vi, gi + dgam, ic["ic/lat-geod-deg"], ic["ic/long-gc-deg"],
		                                                                            speed, gamma, ic["ic/psi-true-deg"], rng / 1e3, efs.p.mass))
	res, A = fly_entry(f, efs, t_max, quiet, rho_k, stop_at)
	res.update({"ei": ic, "rng": rng, "ei_v": speed, "ei_gam": gamma})
	if "stop" in res:
		return res, A
	if out:
		os.makedirs(out, exist_ok=True)
		land.write_csv(os.path.join(out, "wr_entry.csv"), A, COLS)
	if "DONE" in res["events"] and not entry_only:
		land_after(f, res, quiet, taem_set, out, T)
	if replay_path:
		os.makedirs(os.path.dirname(os.path.abspath(replay_path)), exist_ok=True)
		n = f.save(replay_path)
		if not quiet:
			print("replay log: %s (%d rows)" % (replay_path, n))
	if not quiet:
		report(res)
	return res, A


def land_after(f, res, quiet=False, taem_set=None, out=None, T=None, t_max=1500.0):
	"""hand the running plant from the entry software to the TAEM and landing software (wr_alg.c), and fly to the stop.
	The hand-over, as lv/wr_taem.py's: the jets off; the TAEM I-loads; the pitch integrator started so that the law's
	first elevon command is the trim at the actual Mach and alpha; the speedbrake starts where the entry left it"""
	import wr_taem as TA
	c = res["c"]
	for n, _, _ in V.RCS_JETS:
		f["external_reactions/rcs_%s/magnitude" % n.replace("-", "")] = 0.0
	fsw, aero, st, traj, T = TA.setup(taem_set, TA.Q_TAEM, T)
	p = fsw.p
	M, q0, a0 = f["velocities/mach"], f["aero/qbar-psf"] * 47.880259, f["aero/alpha-rad"]
	de0, bf0 = aero.trim(M, math.degrees(a0))
	mde, ma = fsw.schedule(q0, a0, M)
	fsw.set(de0=de0 - (-(ma - p.ma_des) / mde * a0), bf0=bf0, sb0=0.5 * (c.surf[3] - c.surf[4]))
	L, lev = WL.fly(f, fsw, t_max, quiet, land.Runway(), 6)
	res["terminal"] = TA.summary(L, lev, p)
	res["terminal_rows"] = L
	res["taem_ref"] = st
	if out:
		land.write_csv(os.path.join(out, "wr_terminal.csv"), L, WL.COLS)


def report(r):
	ev, pk = r["events"], r["peak"]
	print("entry: peak nose heating %.0f W/cm2, peak dynamic pressure %.1f kPa, peak load %.2f g, peak sideslip %.1f deg, %d bank reversals, "
	      "jet impulse %.0f N s (%.2f kg of hydrazine at Isp 220 s)" % (pk["heat"] / 1e4, pk["qbar"] / 1e3, pk["nz"], pk["beta"], r["reversals"],
	                                                                   r["jet_imp"], r["jet_imp"] / (220 * 9.80665)))
	if "taem_if" in r:
		ti = r["taem_if"]
		print("TAEM interface at T+%.0f s: x %.1f km, y %.1f km, h %.1f km, Mach %.2f, flight path %.1f deg, qbar %.1f kPa, alpha %.1f deg; "
		      "range left %+.1f km, heading error %+.0f deg" % (ti["t"], ti["x"] / 1e3, ti["y"] / 1e3, ti["h"] / 1e3, ti["mach"], ti["gam"], ti["qbar"] / 1e3,
		                                                         ti["alpha"], ti["range"] / 1e3, ti["dpsi"]))
	for k in ("CRASH", "LOST CONTROL"):
		if k in ev:
			print("%s at T+%.0f s" % (k, ev[k]))
	if "terminal" in r:
		import wr_taem as TA
		TA.report(r["terminal"])


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--out", default="results/wr_ent")
	ap.add_argument("--dv", type=float, default=105.0, help="deorbit burn [m/s] (105 from 300 km gives the -1.55 deg entry angle that 115 gave from 400 km)")
	ap.add_argument("--az", type=float, default=60.0)
	ap.add_argument("--range", type=float, default=None)
	ap.add_argument("--drange", type=float, default=0.0)
	ap.add_argument("--cross", type=float, default=0.0)
	ap.add_argument("--dgam", type=float, default=0.0)
	ap.add_argument("--rho", type=float, default=1.0)
	ap.add_argument("--kcx", type=float, default=1.0)
	ap.add_argument("--kcz", type=float, default=1.0)
	ap.add_argument("--dcm", type=float, default=0.0)
	ap.add_argument("--set", nargs="*", default=[], help="flight-software parameters k=v")
	ap.add_argument("--entry-only", action="store_true")
	ap.add_argument("--replay", default=None, help="also write a replay log for the viewers (lv/replay.py) here")
	a = ap.parse_args()
	fs = {k: float(v) for k, v in (kv.split("=") for kv in a.set)}
	run(a.out, None if a.range is None else a.range * 1e3, a.az, a.cross, a.dv, a.dgam, a.rho, a.kcx, a.kcz, a.dcm, a.drange * 1e3,
	    fsw_set=fs or None, entry_only=a.entry_only, replay_path=a.replay)


if __name__ == "__main__":
	main()
