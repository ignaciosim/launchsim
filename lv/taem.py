#!/usr/bin/env python3
"""Step 12 harness: terminal-area energy management (TAEM), then the approach and landing. JSBSim flies the
spaceplane from the end of entry (Mach 2.5, ~27 km, ~100 km from the runway); the flight software (fsw/sp_alg.c)
flies it around the heading-alignment circle onto the outer glideslope and down to a stop.

  python3 lv/taem.py [--out results/taem/nominal] [--x KM] [--y KM] [--heading DEG] [--dh M] [--dm MACH]
                     [--wind-head M/S] [--wind-cross M/S] [--set NAME=VALUE]

The reference profile (altitude and energy against range to go) is computed here, on the ground, from the vehicle
model: the flight software receives it as I-loads, like the Shuttle's. Navigation is truth.
"""
import argparse
import math
import os
import sys

import numpy as np
from scipy.optimize import brentq

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import land  # noqa: E402
import spaceplane as sp  # noqa: E402
from spfsw import MACH_GRID, MODES, N_REF, ROOT, LandingSoftware  # noqa: E402

G = 9.80665
CACHE = os.path.join(ROOT, "results", "cache", "taem_trimmed_aero.npz")
Q_TAEM = 6000.0          # dynamic pressure flown through TAEM [Pa] (EAS ~99 m/s): the Shuttle flew constant qbar too
M0 = 2.5                 # TAEM interface


def atmosphere(h):
	"""US 1976 standard atmosphere to 32 km: density [kg/m^3], speed of sound [m/s] (as JSBSim's)"""
	if h < 11000.0:
		T = 288.15 - 0.0065 * h
		p = 101325.0 * (T / 288.15) ** 5.2559
	elif h < 20000.0:
		T = 216.65
		p = 22632.1 * math.exp(-(h - 11000.0) / 6341.62)
	else:
		T = 216.65 + 0.001 * (h - 20000.0)
		p = 5474.89 * (T / 216.65) ** -34.1632
	return p / (287.053 * T), math.sqrt(1.4 * 287.053 * T)


def trimmed_aero(sb_nom, m_trim):
	"""trimmed CL, CD and elevon over (Mach, alpha): above m_trim with the speedbrake that trims the elevons nearest
	neutral (what the trim loop does), below it with the nominal speedbrake (cached)"""
	key = np.array([sb_nom, m_trim])
	if os.path.exists(CACHE) and os.path.getmtime(CACHE) > os.path.getmtime(os.path.join(ROOT, "lv", "spaceplane.py")):
		z = np.load(CACHE)
		if np.allclose(z["key"], key):
			return z["AL"], z["CL"], z["CD"], z["DE"], z["SB"]
	tabs = sp.hypersonic_tables()
	AL = np.arange(2.0, 26.01, 2.0)
	CL, CD, DE, SB = (np.zeros((len(MACH_GRID), len(AL))) for _ in range(4))
	for i, M in enumerate(MACH_GRID):
		for j, a in enumerate(AL):
			best = None
			for sb in (np.arange(0.0, 25.01, 2.5) if M > m_trim else [sb_nom]):
				d0 = {"bfll": sb, "bflr": sb, "bful": -sb, "bfur": -sb}

				def cm(de):
					d = dict(d0, wfl=de, wfr=de)
					return sp.coeffs(a, 0.0, d, M, tabs=tabs)[4]
				try:
					de = brentq(cm, -30.0, 30.0)
				except ValueError:
					continue
				if best is None or abs(de) < abs(best[0]):
					best = (de, sb)
			if best is None:
				CL[i, j], CD[i, j], DE[i, j], SB[i, j] = np.nan, np.nan, np.nan, np.nan
				continue
			de, sb = best
			c = sp.coeffs(a, 0.0, {"bfll": sb, "bflr": sb, "bful": -sb, "bfur": -sb, "wfl": de, "wfr": de}, M, tabs=tabs)
			ar = math.radians(a)
			CL[i, j] = -c[2] * math.cos(ar) + c[0] * math.sin(ar)
			CD[i, j] = -c[0] * math.cos(ar) - c[2] * math.sin(ar)
			DE[i, j], SB[i, j] = de, sb
	os.makedirs(os.path.dirname(CACHE), exist_ok=True)
	np.savez(CACHE, key=key, AL=AL, CL=CL, CD=CD, DE=DE, SB=SB)
	return AL, CL, CD, DE, SB


class Aero:
	"""trimmed lift and drag at (Mach, CL): the angle of attack for a lift coefficient, and the drag there"""

	def __init__(self, p):
		self.AL, self.CL, self.CD, self.DE, self.SB = trimmed_aero(p.sb_nom, p.m_trim)

	def _row(self, T, M):
		M = min(max(M, MACH_GRID[0]), MACH_GRID[-1])
		return np.array([np.interp(M, MACH_GRID, T[:, j]) for j in range(T.shape[1])])

	def at_cl(self, M, cl):
		cls, cds = self._row(self.CL, M), self._row(self.CD, M)
		ok = ~np.isnan(cls)
		a = float(np.interp(cl, cls[ok], self.AL[ok]))
		return a, float(np.interp(a, self.AL[ok], cds[ok]))

	def trim(self, M, a):
		return float(np.interp(a, self.AL, self._row(self.DE, M))), float(np.interp(a, self.AL, self._row(self.SB, M)))


def reference(p, aero=None, q_taem=Q_TAEM):
	"""the TAEM reference profile (I-loads): a point-mass glide from Mach 2.5 at constant dynamic pressure, rising to the
	outer glideslope's speed at the HAC exit; the HAC's banked turn costs lift, included over the last arc. Returns
	range to go, altitude, energy height (ascending in range) and the start state."""
	aero = aero or Aero(p)
	h_x = math.tan(p.gam_ogs) * (p.x_ogs - p.x_hx)                # height of the outer glideslope at the HAC exit
	rho_x = atmosphere(h_x)[0]
	q_x = 0.5 * 1.225 * p.v_ref ** 2                               # the OGS speed (equivalent airspeed) as a dynamic pressure
	arc_len = p.r_hac * 1.5 * math.pi                              # a typical 270 deg turn
	h0 = brentq(lambda h: 0.5 * atmosphere(h)[0] * (M0 * atmosphere(h)[1]) ** 2 - q_taem, 10000.0, 40000.0)
	x_end = None
	for _ in range(3):
		h, V = h0, M0 * atmosphere(h0)[1]
		x, t, dt = 0.0, 0.0, 0.25
		out = []
		while h > h_x and t < 3000.0:
			rho, sos = atmosphere(h)
			M = V / sos
			qref = q_taem + (q_x - q_taem) * min(max((6000.0 + h_x - h) / 6000.0, 0.0), 1.0)
			q = 0.5 * rho * V * V
			on_hac = x_end is not None and x > x_end - arc_len
			n = 1.0 / math.cos(math.atan(V * V / (G * p.r_hac))) if on_hac else 1.0
			a, cd = aero.at_cl(M, n * p.mass * G / (q * p.sref))
			D = q * p.sref * cd
			# hold the dynamic pressure on its schedule: d(ln q)/dt = -V sin(gam)/H + 2 Vdot/V, with a gentle correction
			H = -1.0 / ((math.log(atmosphere(h + 50.0)[0]) - math.log(atmosphere(h - 50.0)[0])) / 100.0)
			sg = (-2.0 * D / (p.mass * V) - 0.1 * math.log(qref / q)) / (V / H + 2.0 * G / V)
			gam = math.asin(min(max(sg, -0.6), 0.05))
			V += (-D / p.mass - G * math.sin(gam)) * dt
			h += V * math.sin(gam) * dt
			x += V * math.cos(gam) * dt
			t += dt
			out.append((x, h, V, M, a))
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
	start = {"h": h0, "V": M0 * atmosphere(h0)[1], "alpha": o[0, 4], "gam": math.asin((o[1, 1] - o[0, 1]) / max(o[1, 0] - o[0, 0], 1.0)),
	         "range": float(R[0]), "time": t}
	return r_tab[:N_REF], h_tab[:N_REF], e_tab[:N_REF], start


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


def run(out=None, x0=None, y0=None, heading=None, dh=0.0, dm=0.0, wind_head=0.0, wind_cross=0.0, t_max=1200.0, quiet=False,
        fsw_set=None, bearing=150.0, dr=0.0, prop=None):
	rw = land.Runway()
	fsw = LandingSoftware()
	fsw.load_vehicle(sp)
	if prop is not None:                              # lighter: orbital-engine propellant burnt (prop kg left)
		fsw.p.mass = sp.MASS - sp.OMS_PROP + prop
	fsw.set(taem=1.0)
	if fsw_set:
		fsw.set(**fsw_set)
	p = fsw.p
	aero = Aero(p)
	r_tab, h_tab, e_tab, st = reference(p, aero)
	p.ref_r[:], p.ref_h[:], p.ref_e[:] = list(r_tab), list(h_tab), list(e_tab)
	# the TAEM interface: by default the nominal range to go along a straight-in leg from the south-east, heading for
	# the HAC (entry would deliver the vehicle somewhere like this)
	if x0 is None:
		# along a bearing from the HAC exit (deg, from the runway axis), where the range to go equals the reference's
		# plus dr (dr > 0: too far for the energy on board; dr < 0: too close)
		b = math.radians(bearing)

		def miss(d):
			xx, yy = p.x_hx + d * math.cos(b), d * math.sin(b)
			return min(hac_range(p, sd, xx, yy) for sd in (1.0, -1.0)) - st["range"] - dr
		d = brentq(miss, 20e3, 200e3)
		x0, y0 = p.x_hx + d * math.cos(b), d * math.sin(b)
	if heading is None:
		heading = math.degrees(math.atan2(-y0, p.x_hx - x0)) + rw.rw["heading"]
	h0 = st["h"] + dh
	rho, sos = atmosphere(h0)
	V0 = (M0 + dm) * sos
	q0 = 0.5 * rho * V0 * V0
	a0, _ = aero.at_cl(M0 + dm, p.mass * G / (q0 * p.sref))
	de0, sb0 = aero.trim(M0 + dm, a0)
	fsw.set(de0=de0, sb0=sb0)
	wnd = land.wind_ne(wind_head, wind_cross)
	ic = land.initial_state(rw, x0, y0, h0, heading, V0, st["gam"], math.radians(a0), wnd)
	if not quiet:
		print("TAEM interface: x %.1f km, y %.1f km, h %.1f km, Mach %.2f, qbar %.1f kPa, alpha %.1f deg, heading %.0f deg; "
		      "reference range %.1f km" % (x0 / 1e3, y0 / 1e3, h0 / 1e3, M0 + dm, q0 / 1e3, a0, heading, st["range"] / 1e3))
	surf0 = {"wfl": de0, "wfr": de0, "bfll": sb0, "bflr": sb0, "bful": -sb0, "bfur": -sb0}
	A, ev = land.simulate(fsw, ic, surf0, wnd, t_max, quiet, rw, log_every=6, prop=prop)
	res = summary(A, ev)
	res["start"] = {"x": x0, "y": y0, "h": h0, "mach": M0 + dm, "heading": heading}
	if out:
		land.write_csv(os.path.join(out, "taem.csv"), A)
	if not quiet:
		report(res)
	return res, A, land.COLS


def summary(A, ev):
	C = {n: A[:, k] for k, n in enumerate(land.COLS)}
	r = land.summary(A, land.COLS, ev)
	tm = C["mode"] < MODES.index("OGS")
	if tm.any():
		r["taem"] = {"e_err_max": float(np.abs(C["e_err"][tm]).max()), "qbar_max": float(C["qbar"][tm].max()),
		             "qbar_min": float(C["qbar"][tm].min()), "phi_max": float(np.abs(C["phi"][tm]).max()),
		             "alpha_range": (float(C["alpha"][tm].min()), float(C["alpha"][tm].max())),
		             "nz_max": float(C["nz"][tm].max()), "beta_max": float(np.abs(C["beta"][tm]).max())}
		og = np.where(C["mode"] == MODES.index("OGS"))[0]
		if len(og):
			k = og[0]
			r["handover"] = {"x": float(C["x"][k]), "y": float(C["y"][k]), "h": float(C["h"][k]), "h_ref": float(C["h_ref"][k + 1]) if k + 1 < len(A) else float("nan"),
			                 "veas": float(C["veas"][k]), "psi": float(C["psi"][k]), "e_err": float(C["e_err"][k - 1])}
	return r


def report(r):
	land.report(r)
	if "taem" in r:
		t = r["taem"]
		print("TAEM: energy error max %.0f m; qbar %.1f-%.1f kPa; bank max %.0f deg; alpha %.1f-%.1f deg; load max %.2f g; sideslip max %.1f deg"
		      % (t["e_err_max"], t["qbar_min"] / 1e3, t["qbar_max"] / 1e3, t["phi_max"], t["alpha_range"][0], t["alpha_range"][1],
		         t["nz_max"], t["beta_max"]))
	if "handover" in r:
		h = r["handover"]
		print("hand-over to the outer glideslope: x %.0f m, %.0f m off the centreline, h %.0f m (glideslope %.0f m), EAS %.0f m/s, "
		      "heading %.1f deg, energy error %.0f m" % (h["x"], h["y"], h["h"], h["h_ref"], h["veas"], h["psi"], h["e_err"]))


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--out", default="results/taem/nominal")
	ap.add_argument("--x", type=float, help="start, along the runway axis [km] (default: the nominal TAEM interface)")
	ap.add_argument("--y", type=float, help="start, across the runway axis [km]")
	ap.add_argument("--heading", type=float, help="start heading [deg true] (default: towards the HAC exit)")
	ap.add_argument("--bearing", type=float, default=150.0, help="start bearing from the HAC exit, from the runway axis [deg]")
	ap.add_argument("--dr", type=float, default=0.0, help="start range offset from the energy-matched range [km]")
	ap.add_argument("--dh", type=float, default=0.0, help="start altitude offset [m]")
	ap.add_argument("--dm", type=float, default=0.0, help="start Mach offset")
	ap.add_argument("--wind-head", type=float, default=0.0)
	ap.add_argument("--wind-cross", type=float, default=0.0)
	ap.add_argument("--set", action="append", default=[], help="flight-software parameter NAME=VALUE")
	a = ap.parse_args()
	fs = {k: float(v) for k, v in (s.split("=") for s in a.set)}
	run(a.out, None if a.x is None else a.x * 1e3, None if a.y is None else a.y * 1e3, a.heading, a.dh, a.dm, a.wind_head,
	    a.wind_cross, fsw_set=fs, bearing=a.bearing, dr=a.dr * 1e3)


if __name__ == "__main__":
	main()
