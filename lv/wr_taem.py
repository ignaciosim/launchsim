#!/usr/bin/env python3
"""Step 21 harness: the waverider's terminal-area energy management (TAEM), then its approach and landing. JSBSim flies
the vehicle from the end of entry (Mach 2.5, ~34 km, ~100 km from the runway); the flight software (fsw/wr_alg.c)
flies it around the heading-alignment circle onto the outer glideslope and down to a stop.

  python3 lv/wr_taem.py [--out results/wr_taem/nominal] [--bearing DEG] [--dr KM] [--dh M] [--dm MACH]
                        [--wind-head M/S] [--wind-cross M/S] [--q-taem PA] [--set NAME=VALUE]

The reference profile (altitude and energy height against range to go) is computed here, on the ground, from the
vehicle model, and loaded into the flight software as I-loads, as for the HL-20 (lv/taem.py). It is flown at a
constant dynamic pressure, like the Shuttle's and the HL-20's, but a lower one: the waverider is light for its size
(about 1 kN/m^2 of planform) and has its best supersonic L/D at 8-12 deg of angle of attack, which at 1 g is about
2-3 kPa. Navigation is truth.
"""
import argparse
import csv
import math
import os
import sys

import numpy as np
from scipy.optimize import brentq

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wr_land as WL  # noqa: E402
import wr_vehicle as V  # noqa: E402
from land import RUNWAY, Runway, initial_state, wind_ne  # noqa: E402
from wrfsw import MACH_GRID, MODES, N_REF, ROOT, LandingSoftware  # noqa: E402

G = 9.80665
CACHE = os.path.join(ROOT, "results", "cache", "wr_taem_aero.npz")
Q_TAEM = 3500.0          # dynamic pressure flown through TAEM [Pa] (equivalent airspeed 76 m/s): 20 % range margin (chapter 25.3)
M0 = 2.5                 # TAEM interface
AL = np.arange(0.0, 20.01, 1.0)


def h_for_qbar(q, M):
	"""altitude where Mach M gives dynamic pressure q (sea level where even there it gives less: low Mach)"""
	def f(h):
		rho, sos = V.isa(h)
		return 0.5 * rho * (M * sos) ** 2 - q
	if f(0.0) <= 0.0:
		return 0.0
	return brentq(f, 0.0, 60000.0)


def trimmed_aero(p, T=None):
	"""trimmed CL, CD, elevon and body flap over (Mach, alpha) at the landing CG, speedbrake at its nominal setting: the
	body flap brings the elevons to their trim target (de_trim) where it can, as the trim loop does in flight (cached)"""
	key = "%s|%g|%g|%.5f|%s" % (V.aero_key(), p.sb_nom, p.de_trim, WL.LAND_CG[0], ",".join("%g" % m for m in MACH_GRID))
	cache = CACHE.replace(".npz", "_sb%g.npz" % p.sb_nom)
	if os.path.exists(cache):
		z = np.load(cache)
		if str(z["key"]) == key:
			return z["CL"], z["CD"], z["DE"], z["BF"]
	T = V.build_tables(False) if T is None else T
	CL, CD, DE, BF = (np.full((len(MACH_GRID), len(AL)), np.nan) for _ in range(4))
	sb = p.sb_nom
	for i, M in enumerate(MACH_GRID):
		h = h_for_qbar(Q_TAEM, M)
		rho, sos = V.isa(h)
		Re = V.reynolds(rho, M * sos)
		for j, a in enumerate(AL):
			def c(de, bf):
				d = {"ell": de, "elr": de, "bf": bf, "rul": sb, "rur": -sb}
				return V.cm_about(V.coeffs(T, M, a, 0.0, d, (0, 0, 0), M * sos, Re), WL.LAND_CG)
			c0, cde, cbf = c(p.de_trim, 0.0), c(p.de_trim + 2.0, 0.0), c(p.de_trim, 2.0)
			kde, kbf = (cde[4] - c0[4]) / 2.0, (cbf[4] - c0[4]) / 2.0
			bf = min(max(-c0[4] / kbf, p.bf_min), p.bf_max) if kbf != 0 else 0.0
			de = p.de_trim
			for _ in range(3):                         # Newton on the elevon with the body flap fixed (linear enough)
				r = c(de, bf)[4]
				de = de - r / kde
			if abs(de) > 30.0:
				continue
			cc = c(de, bf)
			ar = math.radians(a)
			L, D = V.lift_drag(cc, a)
			CL[i, j], CD[i, j], DE[i, j], BF[i, j] = L, D, de, bf
	os.makedirs(os.path.dirname(cache), exist_ok=True)
	np.savez(cache, key=key, CL=CL, CD=CD, DE=DE, BF=BF)
	return CL, CD, DE, BF


class Aero:
	"""trimmed lift and drag at (Mach, CL): the angle of attack for a lift coefficient, the drag there, the trim"""

	def __init__(self, p, T=None):
		self.CL, self.CD, self.DE, self.BF = trimmed_aero(p, T)

	def _row(self, X, M):
		M = min(max(M, MACH_GRID[0]), MACH_GRID[-1])
		return np.array([np.interp(M, MACH_GRID, X[:, j]) for j in range(X.shape[1])])

	def at_cl(self, M, cl):
		cls, cds = self._row(self.CL, M), self._row(self.CD, M)
		ok = ~np.isnan(cls)
		a = float(np.interp(cl, cls[ok], AL[ok]))
		return a, float(np.interp(a, AL[ok], cds[ok]))

	def trim(self, M, a):
		return float(np.interp(a, AL, self._row(self.DE, M))), float(np.interp(a, AL, self._row(self.BF, M)))

	def alpha_mld(self):
		"""the angle of attack of maximum trimmed L/D at each Mach of the flight software's grid [deg]"""
		ld = self.CL / self.CD
		return np.array([AL[np.nanargmax(np.where(AL >= 2.0, ld[i], np.nan))] for i in range(len(MACH_GRID))])

	def ld_max(self):
		ld = self.CL / self.CD
		return np.nanmax(ld, axis=1)


def reference(p, aero, q_taem=Q_TAEM):
	"""the TAEM reference profile (I-loads): a point-mass glide from Mach 2.5 at constant dynamic pressure, rising to the
	outer glideslope's speed over the last 6 km of height; the HAC's banked turn costs lift over the last arc. Returns
	range to go, altitude, energy height (ascending in range), the start state and the whole trajectory."""
	h_x = math.tan(p.gam_ogs) * (p.x_ogs - p.x_hx)                # height of the outer glideslope at the HAC exit
	rho_x = V.isa(h_x)[0]
	q_x = 0.5 * 1.225 * p.v_ref ** 2                               # the OGS speed (equivalent airspeed) as a dynamic pressure
	arc_len = p.r_hac * 1.5 * math.pi                              # a typical 270 deg turn
	h0 = h_for_qbar(q_taem, M0)
	x_end = None
	for _ in range(3):
		h, Vv = h0, M0 * V.isa(h0)[1]
		x, t, dt = 0.0, 0.0, 0.25
		out = []
		while h > h_x and t < 3000.0:
			rho, sos = V.isa(h)
			M = Vv / sos
			qref = q_taem + (q_x - q_taem) * min(max((6000.0 + h_x - h) / 6000.0, 0.0), 1.0)
			q = 0.5 * rho * Vv * Vv
			on_hac = x_end is not None and x > x_end - arc_len
			n = 1.0 / math.cos(math.atan(Vv * Vv / (G * p.r_hac))) if on_hac else 1.0
			a, cd = aero.at_cl(M, n * p.mass * G / (q * p.sref))
			D = q * p.sref * cd
			# hold the dynamic pressure on its schedule: d(ln q)/dt = -V sin(gam)/H + 2 Vdot/V, with a gentle correction
			H = -1.0 / ((math.log(V.isa(h + 50.0)[0]) - math.log(V.isa(h - 50.0)[0])) / 100.0)
			sg = (-2.0 * D / (p.mass * Vv) - 0.1 * math.log(qref / q)) / (Vv / H + 2.0 * G / Vv)
			gam = math.asin(min(max(sg, -0.7), 0.05))
			Vv += (-D / p.mass - G * math.sin(gam)) * dt
			h += Vv * math.sin(gam) * dt
			x += Vv * math.cos(gam) * dt
			t += dt
			out.append((x, h, Vv, M, a, q, t))
		x_end = x
	o = np.array(out)
	R = -p.x_hx + (x_end - o[:, 0])
	E = o[:, 1] + o[:, 2] ** 2 / (2 * G)
	idx = np.unique(np.round(np.linspace(0, len(o) - 1, N_REF - 1)).astype(int))
	r_tab = np.concatenate([[-p.x_hx], R[idx][::-1]])
	h_tab = np.concatenate([[h_x], o[idx, 1][::-1]])
	e_tab = np.concatenate([[h_x + (p.v_ref * math.sqrt(1.225 / rho_x)) ** 2 / (2 * G)], E[idx][::-1]])
	r_tab, k = np.unique(r_tab, return_index=True)
	h_tab, e_tab = h_tab[k], e_tab[k]
	while len(r_tab) < N_REF:                                      # pad (linear extrapolation beyond the start)
		r_tab = np.append(r_tab, 2 * r_tab[-1] - r_tab[-2])
		h_tab = np.append(h_tab, 2 * h_tab[-1] - h_tab[-2])
		e_tab = np.append(e_tab, 2 * e_tab[-1] - e_tab[-2])
	start = {"h": h0, "V": M0 * V.isa(h0)[1], "alpha": o[0, 4],
	         "gam": math.asin((o[1, 1] - o[0, 1]) / max(math.hypot(o[1, 0] - o[0, 0], o[1, 1] - o[0, 1]), 1.0)),
	         "range": float(R[0]), "time": t}
	traj = {"R": R, "h": o[:, 1], "V": o[:, 2], "M": o[:, 3], "alpha": o[:, 4], "qbar": o[:, 5], "t": o[:, 6], "E": E}
	return r_tab[:N_REF], h_tab[:N_REF], e_tab[:N_REF], start, traj


def hac_range(p, side, x, y):
	"""range to go via the HAC on one side (as the flight software computes it): tangent + arc + final leg [m]"""
	cx, cy, R = p.x_hx, side * p.r_hac, p.r_hac
	dx, dy = x - cx, y - cy
	d = math.hypot(dx, dy)
	if d <= R:
		return float("inf")
	b, a = math.atan2(dy, dx), math.acos(R / d)
	best = float("inf")
	for k in (-1, 1):
		px, py = cx + R * math.cos(b + k * a), cy + R * math.sin(b + k * a)
		chi = math.atan2(py - y, px - x)
		chi_c = math.atan2(py - cy, px - cx) + side * 0.5 * math.pi
		if abs(math.atan2(math.sin(chi - chi_c), math.cos(chi - chi_c))) < 0.1:
			arc = (-side * chi) % (2 * math.pi)
			best = min(best, math.hypot(px - x, py - y) + R * arc - p.x_hx)
	return best


def setup(fsw_set=None, q_taem=Q_TAEM, T=None):
	"""the flight software loaded with the vehicle, the TAEM I-loads and the max-L/D table; the aero and reference"""
	T = V.build_tables(False) if T is None else T
	fsw = LandingSoftware()
	fsw.load_vehicle(V, T, prop_left=WL.PROP_LEFT)
	fsw.set(taem=1.0)
	if fsw_set:
		fsw.set(**fsw_set)
	p = fsw.p
	aero = Aero(p, T)
	r_tab, h_tab, e_tab, st, traj = reference(p, aero, q_taem)
	p.ref_r[:], p.ref_h[:], p.ref_e[:] = list(r_tab), list(h_tab), list(e_tab)
	p.alpha_mld[:] = [math.radians(a) for a in aero.alpha_mld()]
	return fsw, aero, st, traj, T


def run(out=None, bearing=150.0, dr=0.0, dh=0.0, dm=0.0, wind_head=0.0, wind_cross=0.0, heading=None, t_max=1200.0, quiet=False,
        fsw_set=None, plant_set=None, q_taem=Q_TAEM, T=None, k_cm=1.0, rate=None):
	rw = Runway()
	fsw, aero, st, traj, T = setup(fsw_set, q_taem, T)
	p = fsw.p
	# the TAEM interface: along a bearing from the HAC exit (deg, from the runway axis), where the range to go equals
	# the reference's plus dr (dr > 0: too far for the energy on board; dr < 0: too close)
	b = math.radians(bearing)

	def miss(d):
		xx, yy = p.x_hx + d * math.cos(b), d * math.sin(b)
		return min(hac_range(p, sd, xx, yy) for sd in (1.0, -1.0)) - st["range"] - dr
	d = brentq(miss, 15e3, 300e3)
	x0, y0 = p.x_hx + d * math.cos(b), d * math.sin(b)
	if heading is None:
		heading = math.degrees(math.atan2(-y0, p.x_hx - x0)) + rw.rw["heading"]
	h0 = st["h"] + dh
	rho, sos = V.isa(h0)
	V0 = (M0 + dm) * sos
	q0 = 0.5 * rho * V0 * V0
	a0, _ = aero.at_cl(M0 + dm, p.mass * G / (q0 * p.sref))
	de0, bf0 = aero.trim(M0 + dm, a0)
	# hand-over: start the pitch integrator so that the law's first elevon command is the trim one
	mde, ma = fsw.schedule(q0, math.radians(a0), M0 + dm)
	fsw.set(de0=de0 - (-(ma - p.ma_des) / mde * math.radians(a0)), bf0=bf0, sb0=p.sb_nom)
	wnd = wind_ne(wind_head, wind_cross)
	ic = initial_state(rw, x0, y0, h0, heading, V0, st["gam"], math.radians(a0), wnd)
	if not quiet:
		print("TAEM interface: x %.1f km, y %.1f km, h %.1f km, Mach %.2f, qbar %.1f kPa, alpha %.1f deg, elevon %.1f, body flap %.1f, "
		      "heading %.0f deg; reference range %.1f km" % (x0 / 1e3, y0 / 1e3, h0 / 1e3, M0 + dm, q0 / 1e3, a0, de0, bf0, heading,
		                                                     st["range"] / 1e3))
	surf0 = {"ell": de0, "elr": de0, "bf": bf0, "rul": p.sb_nom, "rur": -p.sb_nom}
	f = WL.make_plant(ic, surf0, wnd, plant_set)
	A, ev = WL.fly(f, fsw, t_max, quiet, rw, 6, k_cm, rate)
	res = summary(A, ev, p)
	res["start"] = {"x": x0, "y": y0, "h": h0, "mach": M0 + dm, "heading": heading}
	if out:
		os.makedirs(out, exist_ok=True)
		with open(os.path.join(out, "wr_taem.csv"), "w", newline="") as fh:
			w = csv.writer(fh)
			w.writerow(WL.COLS)
			w.writerows(A.tolist())
	if not quiet:
		report(res)
	return res, A


def summary(A, ev, p):
	C = {n: A[:, k] for k, n in enumerate(WL.COLS)}
	r = WL.summary(A, ev, p)
	tm = C["mode"] < MODES.index("OGS")
	if tm.any():
		r["taem"] = {"e_err_max": float(np.abs(C["e_err"][tm]).max()), "qbar_max": float(C["qbar"][tm].max()),
		             "qbar_min": float(C["qbar"][tm].min()), "phi_max": float(np.abs(C["phi"][tm]).max()),
		             "alpha_range": (float(C["alpha"][tm].min()), float(C["alpha"][tm].max())),
		             "nz_max": float(C["nz"][tm].max()), "beta_max": float(np.abs(C["beta"][tm]).max()),
		             "de_max": float(np.abs(C["de"][tm]).max()), "sturn": bool((C["mode"] == MODES.index("STURN")).any())}
		og = np.where(C["mode"] == MODES.index("OGS"))[0]
		if len(og):
			k = og[0]
			r["handover"] = {"x": float(C["x"][k]), "y": float(C["y"][k]), "h": float(C["h"][k]),
			                 "h_ref": float(math.tan(p.gam_ogs) * (p.x_ogs - C["x"][k])), "veas": float(C["v_eas"][k]),
			                 "psi": float(C["psi"][k]), "e_err": float(C["e_err"][k - 1])}
			r["taem"]["mep"] = bool(C["x"][k] > 0.5 * (p.x_hx + p.x_mep))   # handed over at the minimum entry point
	return r


def report(r):
	WL.report(r)
	if "taem" in r:
		t = r["taem"]
		print("TAEM: energy error max %.0f m; qbar %.1f-%.1f kPa; bank max %.0f deg; alpha %.1f-%.1f deg; load max %.2f g; sideslip max %.1f deg; "
		      "elevon max %.1f deg%s" % (t["e_err_max"], t["qbar_min"] / 1e3, t["qbar_max"] / 1e3, t["phi_max"], t["alpha_range"][0],
		                                  t["alpha_range"][1], t["nz_max"], t["beta_max"], t["de_max"], "; S-turn" if t["sturn"] else ""))
	if "handover" in r:
		h = r["handover"]
		print("hand-over to the outer glideslope: x %.0f m, %.0f m off the centreline, h %.0f m (glideslope %.0f m), EAS %.0f m/s, "
		      "heading %.1f deg, energy error %.0f m%s" % (h["x"], h["y"], h["h"], h["h_ref"], h["veas"], h["psi"], h["e_err"],
		                                                  " (minimum entry point)" if t.get("mep") else ""))


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--out", default="results/wr_taem/nominal")
	ap.add_argument("--bearing", type=float, default=150.0, help="start bearing from the HAC exit, from the runway axis [deg]")
	ap.add_argument("--dr", type=float, default=0.0, help="start range offset from the energy-matched range [km]")
	ap.add_argument("--heading", type=float, help="start heading [deg true] (default: towards the HAC exit)")
	ap.add_argument("--dh", type=float, default=0.0, help="start altitude offset [m]")
	ap.add_argument("--dm", type=float, default=0.0, help="start Mach offset")
	ap.add_argument("--wind-head", type=float, default=0.0)
	ap.add_argument("--wind-cross", type=float, default=0.0)
	ap.add_argument("--q-taem", type=float, default=Q_TAEM, help="dynamic pressure of the reference [Pa]")
	ap.add_argument("--t-max", type=float, default=1200.0)
	ap.add_argument("--ref-only", action="store_true", help="print the reference profile and stop")
	ap.add_argument("--set", action="append", default=[], help="flight-software parameter NAME=VALUE")
	a = ap.parse_args()
	fs = {k: float(v) for k, v in (s.split("=") for s in a.set)}
	if a.ref_only:
		fsw, aero, st, traj, _ = setup(fs, a.q_taem)
		p = fsw.p
		print("alpha of max L/D by Mach:", dict(zip(MACH_GRID, aero.alpha_mld())))
		print("max L/D by Mach:", dict(zip(MACH_GRID, np.round(aero.ld_max(), 2))))
		print("start: h %.1f km, V %.0f m/s, alpha %.1f deg, path %.1f deg; range %.1f km in %.0f s" % (
			st["h"] / 1e3, st["V"], st["alpha"], math.degrees(st["gam"]), st["range"] / 1e3, st["time"]))
		for k in range(0, len(traj["t"]), max(1, len(traj["t"]) // 20)):
			print("  t %5.0f  R %6.1f km  h %6.0f m  V %5.0f  M %.2f  alpha %4.1f  q %.1f kPa" % (
				traj["t"][k], traj["R"][k] / 1e3, traj["h"][k], traj["V"][k], traj["M"][k], traj["alpha"][k], traj["qbar"][k] / 1e3))
		print("I-loads: R", np.round(np.array(p.ref_r[:]) / 1e3, 1))
		print("         h", np.round(np.array(p.ref_h[:])))
		return
	run(a.out, a.bearing, a.dr * 1e3, a.dh, a.dm, a.wind_head, a.wind_cross, a.heading, a.t_max, fsw_set=fs, q_taem=a.q_taem)


if __name__ == "__main__":
	main()
