#!/usr/bin/env python3
"""Step 13: the spaceplane's hypersonic entry, from entry interface (120 km, 7.5 km/s) to a stop on the runway.
JSBSim (6-DOF, round rotating Earth, the 12 reaction jets as external forces) + the entry flight software
(fsw/sp_ent.c) to the TAEM interface (760 m/s, ~Mach 2.5), then the TAEM and landing flight software (fsw/sp_alg.c)
in the same simulation.

  PYTHONPATH=.pylib python3 lv/sp_entry.py [--dv 115] [--az 60] [--range KM] [--drange KM] [--cross 0] [--dgam 0]
                                           [--rho 1.0] [--kcx 1.0] [--kcz 1.0] [--dcm 0] [--out results/sp_entry]

The entry interface (120 km) follows from the orbit (400 km circular) and the deorbit burn --dv [m/s]: its inertial
speed and flight-path angle; the Earth-relative velocity is that less the Earth's rotation. It is placed on the great
circle through the HAC exit (9 km before the runway threshold) that arrives with azimuth --az [deg], heading for it
(--cross: a heading error at entry interface [deg]; --dgam: a flight-path angle error [deg]). How far out: as the ground
would plan it, the distance the vehicle covers in pre-entry plus the flight software's own range prediction at range
factor 1 (--range overrides, km; --drange adds an error, km). Dispersions: --rho density factor, --kcx/--kcz axial/normal
force factors, --dcm a pitching-moment coefficient. The orbital-engine propellant is spent except 3 kg: 184.5 kg.
"""
import argparse
import csv
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import jsbsim  # noqa: E402
import spaceplane as sp  # noqa: E402
import land  # noqa: E402
import taem  # noqa: E402
from spfsw import EntrySoftware, LandingSoftware, ENTRY_LIB_MODES  # noqa: E402

FT, LBF, SLUG = 0.3048, 4.4482216152605, 14.59390294
HZ, DIV = 120, 2
RE_S = 6371000.0
MU, OMEGA = 3.986004418e14, 7.292115e-5
H_ORB, H_EI = 400e3, 120e3
PROP_LEFT = 3.0
MASS = sp.MASS - sp.OMS_PROP + PROP_LEFT
K_SG = 1.7415e-4
COLS = ["t", "lat", "lon", "h", "v", "gam", "chi", "mach", "qbar", "qbar_est", "heat", "heat_est", "alpha", "beta", "sigma", "alpha_cmd",
        "sigma_cmd", "mode", "drag", "d_ref", "hdot", "hdot_ref", "ld_cmd", "k_range", "range", "dpsi", "reversals", "p", "q", "r",
        "wfl", "wfr", "bfl", "jet_imp", "w_roll", "w_pitch", "nz", "tau_x", "tau_y", "tau_z", "jets_on", "engine_on", "dv", "att_err", "mass_est",
        "mass"]


def destination(lat, lon, az, d):
	"""the point d [m] from (lat, lon) [rad] along initial azimuth az [rad] (sphere)"""
	dd = d / RE_S
	la = math.asin(math.sin(lat) * math.cos(dd) + math.cos(lat) * math.sin(dd) * math.cos(az))
	lo = lon + math.atan2(math.sin(az) * math.sin(dd) * math.cos(lat), math.cos(dd) - math.sin(lat) * math.sin(la))
	return la, lo


def azimuth(la1, lo1, la2, lo2):
	dl = lo2 - lo1
	return math.atan2(math.sin(dl) * math.cos(la2), math.cos(la1) * math.sin(la2) - math.sin(la1) * math.cos(la2) * math.cos(dl))


def ei_from_deorbit(dv, h_orb=H_ORB):
	"""inertial speed [m/s] and flight-path angle [deg] at 120 km after a retro burn dv [m/s] from the circular orbit at
	h_orb [m] (400 km for the HL-20; the burn's point is the apogee of the new orbit)"""
	ro, re = RE_S + h_orb, RE_S + H_EI
	va = math.sqrt(MU / ro) - dv
	ve = math.sqrt(va * va + 2.0 * MU * (1.0 / re - 1.0 / ro))
	return ve, -math.degrees(math.acos(min(ro * va / (re * ve), 1.0)))


def entry_interface(efs, rng, az_f, cross, dv, dgam=0.0, h=H_EI):
	"""JSBSim initial conditions at entry interface: rng [m] before the TAEM interface on the great circle arriving at
	the HAC exit with azimuth az_f [deg]; inertial velocity from the deorbit burn dv, heading for the HAC exit plus
	cross [deg], flight-path angle plus dgam; the Earth-relative velocity is that less the Earth's rotation; alpha from
	the profile, wings level. Returns the initial conditions and (Earth-relative speed, flight-path angle [deg])"""
	p = efs.p
	lat_t = p.rw_lat + p.x_hx * math.cos(p.rw_hdg) / RE_S
	lon_t = p.rw_lon + p.x_hx * math.sin(p.rw_hdg) / (RE_S * math.cos(p.rw_lat))
	lat, lon = destination(lat_t, lon_t, math.radians(az_f) + math.pi, rng + p.r_taem)   # (approximately) back along the arrival
	hdi = azimuth(lat, lon, lat_t, lon_t) + math.radians(cross)
	vi, gi = ei_from_deorbit(dv)
	gi = math.radians(gi + dgam)
	vn = vi * math.cos(gi) * math.cos(hdi)
	ve = vi * math.cos(gi) * math.sin(hdi) - OMEGA * (RE_S + h) * math.cos(lat)     # less the Earth's rotation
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


def plan_range(az_f=60.0, cross=0.0, dv=115.0, dgam=0.0, fsw_set=None):
	"""the ground's choice of entry-interface range: fly the pre-entry (to the start of the drag-tracking glide) from a
	trial distance, then add the flight software's own range prediction at range factor 1 from there"""
	r0 = 10000e3
	r, _ = run(None, r0, az_f, cross, dv, dgam, quiet=True, fsw_set=fsw_set, entry_only=True, stop_at="GLIDE")
	if "stop" not in r:
		raise RuntimeError("planning: the trial entry never reached the glide (skipped out or failed); events %s" % r["events"])
	st = r["stop"]
	efs = EntrySoftware()
	efs.load_vehicle(sp, MASS, land.RUNWAY)
	if fsw_set:
		efs.set(**fsw_set)
	return (r0 - st["range"]) + efs.range_predict(st["v"], 1.0, st["vrot"])


def run(out=None, rng=None, az_f=60.0, cross=0.0, dv=115.0, dgam=0.0, rho_k=1.0, k_cx=1.0, k_cz=1.0, dcm=0.0, drange=0.0,
        t_max=2400.0, quiet=False, fsw_set=None, taem_set=None, entry_only=False, stop_at=None):
	rw = land.Runway()
	efs = EntrySoftware()
	efs.load_vehicle(sp, MASS, rw.rw)
	if fsw_set:
		efs.set(**fsw_set)
	if rng is None:
		rng = plan_range(az_f, cross, dv, dgam, fsw_set)
	rng += drange
	ic, (speed, gamma) = entry_interface(efs, rng, az_f, cross, dv, dgam)
	f = entry_plant(efs, ic, PROP_LEFT, rho_k, k_cx, k_cz, dcm)
	if not quiet:
		vi, gi = ei_from_deorbit(dv)
		print("entry interface (deorbit burn %.0f m/s: inertial %.0f m/s at %.2f deg): %.2f deg, %.2f deg, 120 km, Earth-relative %.0f m/s at "
		      "%.2f deg, heading %.1f deg; %.0f km to the TAEM interface; %.1f kg" % (dv, vi, gi + dgam, ic["ic/lat-geod-deg"], ic["ic/long-gc-deg"],
		                                                                            speed, gamma, ic["ic/psi-true-deg"], rng / 1e3, MASS))
	res, A = fly_entry(f, efs, t_max, quiet, rho_k, stop_at)
	res.update({"ei": ic, "rng": rng, "ei_v": speed, "ei_gam": gamma})
	if "stop" in res:
		return res, A
	if out:
		os.makedirs(out, exist_ok=True)
		land.write_csv(os.path.join(out, "entry.csv"), A, COLS)
	if "DONE" in res["events"] and not entry_only:
		land_after(f, efs, res, t_max, quiet, rw, taem_set, out)
	if not quiet:
		report(res)
	return res, A


def entry_plant(efs, ic, prop, rho_k=1.0, k_cx=1.0, k_cz=1.0, dcm=0.0):
	"""JSBSim with the spaceplane at ic, surfaces at the trim for the top of the alpha profile, prop [kg] in the
	orbital-engine tanks, the dispersion factors set"""
	T = efs.p
	de0 = float(np.interp(T.alpha_tab[-1], list(T.a_tab), list(T.de_trim)))
	bf0 = float(np.interp(T.alpha_tab[-1], list(T.a_tab), list(T.bf_trim)))
	f = land.make_plant(ic, {"wfl": de0, "wfr": de0, "bfll": bf0, "bflr": bf0}, (0.0, 0.0), prop)
	for k, x in (("sp/rho-k", rho_k), ("sp/k-cx", k_cx), ("sp/k-cz", k_cz), ("sp/dcm", dcm)):
		f[k] = x
	return f


def sense(f, s, t):
	"""the navigation input (truth in this step) into the sensor structure s; returns the plant's mass"""
	m = f["inertia/mass-slugs"] * SLUG
	s.t = t
	s.lat, s.lon, s.h = math.radians(f["position/lat-geod-deg"]), math.radians(f["position/long-gc-deg"]), f["position/h-sl-ft"] * FT
	s.v_ned[:] = [f["velocities/v-north-fps"] * FT, f["velocities/v-east-fps"] * FT, f["velocities/v-down-fps"] * FT]
	s.phi, s.theta, s.psi = f["attitude/phi-rad"], f["attitude/theta-rad"], f["attitude/psi-rad"]
	s.w[:] = [f["velocities/p-rad_sec"], f["velocities/q-rad_sec"], f["velocities/r-rad_sec"]]
	s.f_b[:] = [f["forces/fb%s-total-lbs" % a] * LBF / m for a in "xyz"]
	return m


def fly_entry(f, efs, t_max, quiet=False, rho_k=1.0, stop_at=None, t0=0.0):
	"""the entry flight software flies the plant f (from orbit if a burn is uplinked) until the TAEM interface (DONE), a
	crash, stop_at, or t_max. Returns the results and the log (COLS, every 0.5 s)"""
	jets = [n.replace("-", "") for n, _, _ in sp.RCS_JETS]
	rows, ev = [], {}
	s, mode_prev, c, t = efs.s, -1, None, t0
	peak = {"heat": 0.0, "qbar": 0.0, "nz": 0.0, "nx": 0.0}
	res = {}
	for i in range(int(t_max * HZ)):
		t = t0 + i / HZ
		if i % DIV == 0:
			m = sense(f, s, t)
			c = efs.step()
			for k, name in enumerate(sp.SURF):
				f["fcs/%s-cmd-deg" % name] = c.surf[k]
			f["fcs/throttle-cmd-norm[0]"] = c.engine_on
			if c.mode != mode_prev:
				ev.setdefault(ENTRY_LIB_MODES[c.mode], t)
				if not quiet:
					print("T+%7.1f s  %-6s h %6.1f km  V %6.0f m/s  range %6.0f km  drag %5.2f m/s2" % (t, ENTRY_LIB_MODES[c.mode], s.h / 1e3, c.v,
					                                                                                  c.range / 1e3, c.drag))
				mode_prev = c.mode
			rho = f["atmosphere/rho-slugs_ft3"] * SLUG / FT ** 3 * rho_k
			vt = f["velocities/vtrue-fps"] * FT
			heat = K_SG * math.sqrt(rho / sp.NOSE_R) * vt ** 3
			qb = f["aero/qbar-psf"] * 47.880259 * rho_k
			nz = math.hypot(c.drag, c.lift) / 9.80665
			if c.mode >= ENTRY_LIB_MODES.index("PRE"):
				peak["heat"], peak["qbar"], peak["nz"] = max(peak["heat"], heat), max(peak["qbar"], qb), max(peak["nz"], nz)
			if i % (HZ // 2) == 0:
				rows.append([t, f["position/lat-geod-deg"], f["position/long-gc-deg"], s.h, c.v, math.degrees(c.gam), math.degrees(math.atan2(s.v_ned[1], s.v_ned[0])),
				             f["velocities/mach"], qb, c.qbar, heat, c.heat, math.degrees(c.alpha), math.degrees(c.beta), math.degrees(c.sigma),
				             math.degrees(c.alpha_cmd), math.degrees(c.sigma_cmd), c.mode, c.drag, c.d_ref, c.hdot, c.hdot_ref, c.ld_cmd, c.k_range,
				             c.range, math.degrees(c.dpsi), c.reversals, *[math.degrees(x) for x in s.w], c.surf[0], c.surf[1], c.surf[4],
				             c.jet_imp, c.w_roll, c.w_pitch, nz, *list(c.tau), sum(1 for x in c.jet_on if x > 0), c.engine_on, c.dv,
				             math.degrees(c.att_err), c.mass, m])
			if c.mode == ENTRY_LIB_MODES.index("DONE"):
				break
			if stop_at is not None and c.mode == ENTRY_LIB_MODES.index(stop_at):
				res["stop"] = {"range": c.range, "v": c.v, "vrot": OMEGA * (RE_S + s.h) * math.cos(s.lat) * math.sin(math.atan2(s.v_ned[1], s.v_ned[0]))}
				break
		dt = 1.0 / HZ
		sub = i % DIV
		for j, name in enumerate(jets):
			frac = min(max(c.jet_on[j] - sub * dt, 0.0), dt) / dt
			f["external_reactions/rcs_%s/magnitude" % name] = sp.RCS_F * frac / LBF
		f.run()
		if f["position/h-agl-ft"] < 0 or f["velocities/vt-fps"] != f["velocities/vt-fps"]:
			ev["CRASH"] = t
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


def land_after(f, efs, res, t_max, quiet, rw, taem_set=None, out=None):
	"""hand the running plant from the entry software to the TAEM and landing software (sp_alg) and fly to the stop"""
	c, t = res["c"], res["t_end"]
	for n, _, _ in sp.RCS_JETS:
		f["external_reactions/rcs_%s/magnitude" % n.replace("-", "")] = 0.0
	lfs = LandingSoftware()
	lfs.load_vehicle(sp)
	lfs.p.mass = f["inertia/mass-slugs"] * SLUG
	lfs.set(taem=1.0)
	if taem_set:
		lfs.set(**taem_set)
	r_tab, h_tab, e_tab, st = taem.reference(lfs.p, taem.Aero(lfs.p))
	lfs.p.ref_r[:], lfs.p.ref_h[:], lfs.p.ref_e[:] = list(r_tab), list(h_tab), list(e_tab)
	lfs.set(de0=0.5 * (c.surf[0] + c.surf[1]), sb0=c.surf[4])
	L, lev = land.fly(f, lfs, t, t_max, quiet, rw, log_every=6)
	res["terminal"] = taem.summary(L, lev)
	res["terminal_rows"] = L
	if out:
		land.write_csv(os.path.join(out, "terminal.csv"), L)


def report(r):
	ev, pk = r["events"], r["peak"]
	print("entry: peak nose heating %.0f W/cm2, peak dynamic pressure %.1f kPa, peak load %.2f g, %d bank reversals, jet impulse %.0f N s "
	      "(%.2f kg of hydrazine at Isp 220 s)" % (pk["heat"] / 1e4, pk["qbar"] / 1e3, pk["nz"], r["reversals"], r["jet_imp"], r["jet_imp"] / (220 * 9.80665)))
	if "taem_if" in r:
		ti = r["taem_if"]
		print("TAEM interface at T+%.0f s: x %.1f km, y %.1f km, h %.1f km, Mach %.2f, flight path %.1f deg, qbar %.1f kPa, alpha %.1f deg; "
		      "range left %+.1f km, heading error %+.0f deg" % (ti["t"], ti["x"] / 1e3, ti["y"] / 1e3, ti["h"] / 1e3, ti["mach"], ti["gam"], ti["qbar"] / 1e3,
		                                                         ti["alpha"], ti["range"] / 1e3, ti["dpsi"]))
	if "CRASH" in ev:
		print("CRASH at T+%.0f s" % ev["CRASH"])
	if "terminal" in r:
		taem.report(r["terminal"])


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--out", default="results/sp_entry")
	ap.add_argument("--dv", type=float, default=115.0, help="deorbit burn [m/s]")
	ap.add_argument("--az", type=float, default=60.0)
	ap.add_argument("--range", type=float, default=None, help="entry interface to TAEM interface [km] (default: planned)")
	ap.add_argument("--drange", type=float, default=0.0, help="entry-interface range error [km]")
	ap.add_argument("--cross", type=float, default=0.0)
	ap.add_argument("--dgam", type=float, default=0.0)
	ap.add_argument("--rho", type=float, default=1.0)
	ap.add_argument("--kcx", type=float, default=1.0)
	ap.add_argument("--kcz", type=float, default=1.0)
	ap.add_argument("--dcm", type=float, default=0.0)
	ap.add_argument("--entry-only", action="store_true")
	a = ap.parse_args()
	run(a.out, None if a.range is None else a.range * 1e3, a.az, a.cross, a.dv, a.dgam, a.rho, a.kcx, a.kcz, a.dcm, a.drange * 1e3,
	    entry_only=a.entry_only)


if __name__ == "__main__":
	main()
