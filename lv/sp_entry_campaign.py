#!/usr/bin/env python3
"""Step 13 campaign: the spaceplane from the deorbit burn's entry interface to the stop on the runway, nominal plus
plan (approach azimuth, burn) and dispersions (entry-interface range, heading and burn errors, density, aerodynamics);
a summary table and the README figures.

  PYTHONPATH=.pylib python3 lv/sp_entry_campaign.py [--out results/sp_entry_campaign] [--figs docs] [--replot]

Each case's entry.csv (entry interface to the TAEM interface) and terminal.csv (TAEM to the stop) go under --out.

entry_nominal.png  the nominal entry: ground track, the altitude-speed corridor with its heating, load and dynamic-
                   pressure walls, drag against the reference, bank with its reversals, heating and dynamic pressure,
                   the jets-to-surfaces hand-over
entry_cases.png    every case: drag against speed, range to go against time, and the TAEM interface and touchdown
entry_3d.png       3D: the nominal entry over a patch of the globe (altitude exaggerated)
"""
import argparse
import csv
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sp_entry  # noqa: E402
from sp_entry import COLS, K_SG  # noqa: E402
import spaceplane as sp  # noqa: E402
import land  # noqa: E402

BLUE, ORANGE, AQUA, RED, PURPLE = "#257de0", "#f47230", "#00b894", "#c0392b", "#8e44ad"
INK, INK2, STRUCT = "#191919", "#666666", "#b8b8b8"
MI = sp_entry.ENTRY_LIB_MODES.index
GL = MI("GLIDE")
PLAN = "plan"   # the case flies the nominal plan's entry-interface range (a dispersion), not its own plan
CASES = [("nominal", {}),
         # planned: the ground plans the entry interface for each of these
         ("approach from the south (az 30)", dict(az_f=30.0)), ("approach from the west (az 100)", dict(az_f=100.0)),
         ("approach from the north-west (az 150)", dict(az_f=150.0)),
         ("deorbit burn 105 m/s", dict(dv=105.0)), ("deorbit burn 130 m/s", dict(dv=130.0)),
         # dispersed: the nominal plan, flown off-nominal
         ("entry 200 km long", dict(drange=200e3, plan=PLAN)), ("entry 200 km short", dict(drange=-200e3, plan=PLAN)),
         ("heading error +1 deg", dict(cross=1.0, plan=PLAN)), ("heading error -1 deg", dict(cross=-1.0, plan=PLAN)),
         ("burn 3 m/s under", dict(dv=112.0, plan=PLAN)), ("burn 3 m/s over", dict(dv=118.0, plan=PLAN)),
         ("density -15 %", dict(rho_k=0.85, plan=PLAN)), ("density +15 %", dict(rho_k=1.15, plan=PLAN)),
         ("axial force -10 %", dict(k_cx=0.9, plan=PLAN)), ("axial force +10 %", dict(k_cx=1.1, plan=PLAN)),
         ("normal force -10 %", dict(k_cz=0.9, plan=PLAN)), ("normal force +10 %", dict(k_cz=1.1, plan=PLAN)),
         ("pitching moment +0.002", dict(dcm=0.002, plan=PLAN)), ("pitching moment -0.002", dict(dcm=-0.002, plan=PLAN))]
SUMMARY = ["case", "ei_range_km", "ei_v", "ei_gam", "heat_wcm2", "qbar_kpa", "load_g", "reversals", "jet_imp_ns", "if_mach", "if_h_km",
           "if_gam", "if_qbar_kpa", "if_range_km", "if_dpsi_deg", "taem_eerr_m", "ho_dy_m", "ho_dh_m", "ho_eas", "td_sink", "stop_m", "ok"]


def _style(ax):
	ax.tick_params(colors=INK2, labelsize=9)
	for s in ("top", "right"):
		ax.spines[s].set_visible(False)
	for s in ("left", "bottom"):
		ax.spines[s].set_color(STRUCT)
	ax.grid(color="#eeeeee", lw=0.6)


def _cols(A):
	return {n: A[:, k] for k, n in enumerate(COLS)}


def summarize(name, r):
	pk, ti, T = r["peak"], r.get("taem_if", {}), r.get("terminal", {})
	h, d = T.get("handover", {}), T.get("td", {})
	ok = bool(d) and "CRASH" not in r["events"] and "CRASH" not in T.get("events", {}) and 0.0 < T["rollout"]["x_stop"] < 2500.0
	nan = float("nan")
	return [name, r["rng"] / 1e3, r["ei_v"], r["ei_gam"], pk["heat"] / 1e4, pk["qbar"] / 1e3, pk["nz"], r["reversals"], r["jet_imp"],
	        ti.get("mach", nan), ti.get("h", nan) / 1e3, ti.get("gam", nan), ti.get("qbar", nan) / 1e3, ti.get("range", nan) / 1e3,
	        ti.get("dpsi", nan), T.get("taem", {}).get("e_err_max", nan), h.get("y", nan), h.get("h", nan) - h.get("h_ref", nan),
	        h.get("veas", nan), d.get("sink", nan), T["rollout"]["x_stop"] if d else nan, ok]


def density_of(A):
	"""density against altitude from the run itself: rho = 2 qbar / V^2"""
	C = _cols(A)
	k = (C["qbar"] > 1.0) & (C["v"] > 300)
	h, rho = C["h"][k], 2 * C["qbar"][k] / C["v"][k] ** 2
	o = np.argsort(h)
	return h[o], np.log(rho[o])


def fig_nominal(r, A, efs, path):
	C = _cols(A)
	p = efs.p
	t = C["t"]
	fig = plt.figure(figsize=(15, 15), dpi=100)
	# ground track
	ax = fig.add_axes([0.05, 0.70, 0.42, 0.26])
	rw = land.Runway().rw
	lon = np.unwrap(np.radians(C["lon"]))
	ax.plot(np.degrees(lon), C["lat"], color=INK, lw=1.8)
	ax.scatter([C["lon"][0]], [C["lat"][0]], color=INK, s=20, zorder=5)
	ax.annotate("entry interface\n120 km, %.0f m/s" % C["v"][0], (C["lon"][0], C["lat"][0]), xytext=(6, -26), textcoords="offset points",
	            fontsize=8.5, color=INK)
	ax.scatter([rw["lon"]], [rw["lat"]], marker="s", color=BLUE, s=30, zorder=5)
	ax.annotate("runway", (rw["lon"], rw["lat"]), xytext=(6, 4), textcoords="offset points", fontsize=8.5, color=BLUE)
	rv = np.where(np.diff(np.sign(C["sigma_cmd"])) != 0)[0]
	for k in rv:
		if C["mode"][k] >= GL:
			ax.scatter([np.degrees(lon[k])], [C["lat"][k]], color=ORANGE, s=14, zorder=4)
	ax.plot([], [], "o", color=ORANGE, ms=4, label="bank reversals")
	ax.legend(frameon=False, fontsize=8.5, loc="lower right")
	ax.set_aspect("equal")
	ax.set_xlabel("longitude [deg]", fontsize=9, color=INK2)
	ax.set_ylabel("latitude [deg]", fontsize=9, color=INK2)
	ax.set_title("Ground track: %.0f km from entry interface to the runway" % (r["rng"] / 1e3 + p.r_taem / 1e3), fontsize=10.5, color=INK, loc="left")
	_style(ax)
	# corridor: altitude against speed
	a2 = fig.add_axes([0.55, 0.70, 0.42, 0.26])
	hh, lr = density_of(A)
	V = np.linspace(800, 7600, 200)
	cd = np.interp(V, list(p.v_tab), list(p.cd_tab))
	ld = np.interp(V, list(p.v_tab), list(p.ld_tab))
	alt = lambda rho: np.interp(np.log(rho), lr[::-1], hh[::-1], left=np.nan, right=np.nan)
	rho_q = (p.q_max / (K_SG * V ** 3)) ** 2 * p.r_nose
	rho_qb = 2 * p.qbar_max / V ** 2
	rho_n = 2 * (p.n_max * 9.80665 / np.sqrt(1 + ld ** 2)) * p.mass / (V ** 2 * p.sref * cd)
	r_ = 6371e3 + 60e3
	# centrifugal relief from the inertial speed: the Earth's rotation along this track, as flown
	vrot = float(np.mean(sp_entry.OMEGA * r_ * np.cos(np.radians(C["lat"])) * np.sin(np.radians(C["chi"]))))
	ge = np.maximum(9.6 - (V + vrot) ** 2 / r_, 0.05)
	rho_eq = 2 * ge * p.mass / (V ** 2 * p.sref * cd * ld)
	a2.fill_between(V, 0, np.fmax(alt(rho_q), np.fmax(alt(rho_qb), alt(rho_n))) / 1e3, color="#fbe3da", lw=0)
	a2.plot(V, alt(rho_q) / 1e3, color=RED, lw=1, ls="--", label="nose heating %.0f W/cm\u00b2" % (p.q_max / 1e4))
	a2.plot(V, alt(rho_qb) / 1e3, color=PURPLE, lw=1, ls="--", label="dynamic pressure %.0f kPa" % (p.qbar_max / 1e3))
	a2.plot(V, alt(rho_n) / 1e3, color=ORANGE, lw=1, ls="--", label="load %.1f g" % p.n_max)
	a2.plot(V, alt(rho_eq) / 1e3, color=AQUA, lw=1, ls="--", label="equilibrium glide, wings level (the ceiling)")
	a2.plot(C["v"], C["h"] / 1e3, color=INK, lw=2, label="flown")
	a2.set_xlim(7700, 700)
	a2.set_ylim(20, 125)
	a2.set_xlabel("Earth-relative speed [m/s]", fontsize=9, color=INK2)
	a2.set_ylabel("altitude [km]", fontsize=9, color=INK2)
	a2.set_title("The corridor: below the walls the vehicle overheats or overloads, above it cannot hold up", fontsize=10.5, color=INK, loc="left")
	a2.legend(frameon=False, fontsize=8.5, loc="upper right")
	_style(a2)
	# drag vs reference (speed)
	a3 = fig.add_axes([0.05, 0.38, 0.42, 0.26])
	g = C["mode"] >= GL
	a3.plot(C["v"], C["drag"], color=INK, lw=1.8, label="measured drag (accelerometers)")
	a3.plot(C["v"][g], C["d_ref"][g], color=BLUE, lw=1.2, ls="--", label="reference drag")
	for e, nm in (("GLIDE", "glide"), ("TRANS", "transition")):
		if e in r["events"]:
			k = np.searchsorted(t, r["events"][e])
			a3.axvline(C["v"][k], color=STRUCT, lw=0.8)
			a3.text(C["v"][k] - 40, a3.get_ylim()[1] * 0.97, nm, fontsize=8, color=INK2, rotation=90, va="top")
	a3.set_xlim(7700, 700)
	a3.set_xlabel("Earth-relative speed [m/s]", fontsize=9, color=INK2)
	a3.set_ylabel("drag acceleration [m/s\u00b2]", fontsize=9, color=INK2)
	a3.set_title("Drag tracking: drag is range (range = \u222b V dV / D)", fontsize=10.5, color=INK, loc="left")
	a3.legend(frameon=False, fontsize=8.5, loc="upper left")
	_style(a3)
	# bank
	a4 = fig.add_axes([0.55, 0.38, 0.42, 0.26])
	a4.plot(t, C["sigma"], color=INK, lw=1.6, label="bank about the velocity vector")
	a4.plot(t, C["sigma_cmd"], color=BLUE, lw=1, ls="--", label="commanded")
	a4b = a4.twinx()
	a4b.plot(t, C["dpsi"], color=ORANGE, lw=1.2, label="heading error to the target")
	a4b.set_ylim(-40, 40)
	a4b.tick_params(colors=ORANGE, labelsize=8.5)
	for s in ("top", "left", "bottom"):
		a4b.spines[s].set_visible(False)
	a4b.spines["right"].set_color(ORANGE)
	a4b.set_ylabel("heading error [deg]", fontsize=9, color=ORANGE)
	a4.set_ylim(-100, 100)
	a4.set_xlabel("time from entry interface [s]", fontsize=9, color=INK2)
	a4.set_ylabel("bank [deg]", fontsize=9, color=INK2)
	a4.set_title("Bank: its size sets the drag, its sign is flipped when the heading error leaves the deadband", fontsize=10.5, color=INK,
	             loc="left")
	a4.legend(frameon=False, fontsize=8.5, loc="upper left")
	a4b.legend(frameon=False, fontsize=8.5, loc="upper right")
	_style(a4)
	# heating, qbar, load
	a5 = fig.add_axes([0.05, 0.05, 0.27, 0.27])
	a5.plot(t, C["heat"] / 1e4, color=RED, lw=1.6, label="nose heating [W/cm\u00b2]")
	a5.plot(t, C["qbar"] / 100, color=PURPLE, lw=1.6, label="dynamic pressure [100 Pa]")
	a5.plot(t, C["nz"] * 10, color=ORANGE, lw=1.6, label="load [0.1 g]")
	a5.set_xlabel("time from entry interface [s]", fontsize=9, color=INK2)
	a5.set_title("Heating, dynamic pressure, load", fontsize=10.5, color=INK, loc="left")
	a5.legend(frameon=False, fontsize=8.5, loc="upper left")
	_style(a5)
	# alpha
	a6 = fig.add_axes([0.37, 0.05, 0.27, 0.27])
	a6.plot(t, C["alpha"], color=INK, lw=1.6, label="angle of attack")
	a6.plot(t, C["alpha_cmd"], color=BLUE, lw=1, ls="--", label="profile (I-load against speed)")
	a6.plot(t, C["beta"] * 10, color=AQUA, lw=1, label="sideslip \u00d710")
	a6.plot(t, C["bfl"], color=ORANGE, lw=1, label="body flap")
	a6.set_xlabel("time from entry interface [s]", fontsize=9, color=INK2)
	a6.set_ylabel("[deg]", fontsize=9, color=INK2)
	a6.set_title("Angle of attack, sideslip, body flap", fontsize=10.5, color=INK, loc="left")
	a6.legend(frameon=False, fontsize=8.5, loc="center left")
	_style(a6)
	# jets -> surfaces
	a7 = fig.add_axes([0.70, 0.05, 0.27, 0.27])
	a7.plot(t, C["w_roll"], color=BLUE, lw=1.6, label="roll on the ailerons (weight)")
	a7.plot(t, C["w_pitch"], color=AQUA, lw=1.6, label="pitch on the elevons (weight)")
	a7.plot(t, C["jet_imp"] / max(C["jet_imp"][-1], 1.0), color=INK, lw=1.2, ls="--",
	        label="jet impulse (fraction of %.0f N s)" % C["jet_imp"][-1])
	a7.set_xlabel("time from entry interface [s]", fontsize=9, color=INK2)
	a7.set_title("Jets to surfaces as dynamic pressure builds (yaw stays on jets)", fontsize=10.5, color=INK, loc="left")
	a7.legend(frameon=False, fontsize=8.5, loc="center left")
	_style(a7)
	fig.savefig(path, dpi=100, bbox_inches="tight")
	plt.close(fig)


def fig_cases(runs, path):
	fig = plt.figure(figsize=(15, 12), dpi=100)
	pal = plt.get_cmap("tab20")
	ax = fig.add_axes([0.05, 0.56, 0.42, 0.40])
	a2 = fig.add_axes([0.55, 0.56, 0.42, 0.40])
	for i, (name, r, A, row) in enumerate(runs):
		C = _cols(A)
		c, lw = (INK, 2.0) if i == 0 else (pal(i % 20), 1.0)
		ax.plot(C["v"], C["drag"], color=c, lw=lw, label=name)
		a2.plot(C["t"], C["range"] / 1e3, color=c, lw=lw)
	ax.set_xlim(7700, 700)
	ax.set_xlabel("Earth-relative speed [m/s]", fontsize=9, color=INK2)
	ax.set_ylabel("drag acceleration [m/s\u00b2]", fontsize=9, color=INK2)
	ax.set_title("Drag against speed: each case flies its own profile (the range factor)", fontsize=10.5, color=INK, loc="left")
	ax.legend(frameon=False, fontsize=7.4, ncol=2, loc="lower right")
	_style(ax)
	a2.set_yscale("symlog", linthresh=100)
	a2.axhline(0, color=STRUCT, lw=0.8)
	a2.set_xlabel("time from entry interface [s]", fontsize=9, color=INK2)
	a2.set_ylabel("range to the TAEM interface [km] (log above 100)", fontsize=9, color=INK2)
	a2.set_title("Range to go: every case arrives", fontsize=10.5, color=INK, loc="left")
	_style(a2)
	names = [n for n, *_ in runs]
	yy = np.arange(len(runs))[::-1]
	S = SUMMARY.index
	for j, (lab, key, fmt) in enumerate((("range left at the TAEM interface [km]", "if_range_km", "%+.1f"),
	                                     ("heading error at the TAEM interface [deg]", "if_dpsi_deg", "%+.0f"),
	                                     ("peak nose heating [W/cm\u00b2]", "heat_wcm2", "%.0f"),
	                                     ("touchdown sink [m/s]", "td_sink", "%.2f"))):
		a = fig.add_axes([0.05 + j * 0.24, 0.05, 0.2, 0.43])
		vals = [row[S(key)] for *_, row in runs]
		a.barh(yy, vals, color=[INK if i == 0 else BLUE for i in range(len(vals))], height=0.6)
		for y_, v in zip(yy, vals):
			a.text(v, y_, " " + fmt % v + " ", va="center", fontsize=7.4, color=INK, ha="left" if v >= 0 else "right")
		a.set_yticks(yy)
		a.set_yticklabels(names if j == 0 else [""] * len(names), fontsize=7.8)
		a.set_title(lab, fontsize=9.5, color=INK, loc="left")
		_style(a)
		a.grid(axis="y", visible=False)
	fig.savefig(path, dpi=100, bbox_inches="tight")
	plt.close(fig)


def fig_3d(r, A, path, exag=25.0):
	C = _cols(A)
	lat, lon = np.radians(C["lat"]), np.unwrap(np.radians(C["lon"]))
	R = 6371.0
	rr = R + C["h"] / 1e3 * exag
	X, Y, Z = rr * np.cos(lat) * np.cos(lon), rr * np.cos(lat) * np.sin(lon), rr * np.sin(lat)
	fig = plt.figure(figsize=(14, 10), dpi=100)
	ax = fig.add_axes([0, 0, 1, 1], projection="3d")
	la = np.radians(np.linspace(C["lat"].min() - 8, C["lat"].max() + 8, 30))
	lo = np.linspace(lon.min() - 0.12, lon.max() + 0.12, 60)
	LA, LO = np.meshgrid(la, lo)
	ax.plot_wireframe(R * np.cos(LA) * np.cos(LO), R * np.cos(LA) * np.sin(LO), R * np.sin(LA), color="#dddddd", lw=0.4, rstride=3, cstride=3)
	cols = {MI("PRE"): INK2, MI("GLIDE"): BLUE, MI("TRANS"): ORANGE}
	for m, nm in ((MI("PRE"), "pre-entry (wings level)"), (MI("GLIDE"), "drag-tracking glide"), (MI("TRANS"), "transition")):
		k = C["mode"] == m
		if k.any():
			ax.plot(X[k], Y[k], Z[k], color=cols[m], lw=2.2, label=nm)
	g = R / rr
	ax.plot(X * g, Y * g, Z * g, color=INK, lw=0.6, alpha=0.5)
	for kk in range(0, len(X), 60):
		ax.plot([X[kk], X[kk] * g[kk]], [Y[kk], Y[kk] * g[kk]], [Z[kk], Z[kk] * g[kk]], color=BLUE, lw=0.4, alpha=0.3)
	rw = land.Runway().rw
	rw = type("RW", (), {"lat": math.radians(rw["lat"]), "lon": math.radians(rw["lon"])})
	ax.scatter([R * math.cos(rw.lat) * math.cos(rw.lon)], [R * math.cos(rw.lat) * math.sin(rw.lon)], [R * math.sin(rw.lat)], color=RED, s=30)
	ax.text(R * math.cos(rw.lat) * math.cos(rw.lon), R * math.cos(rw.lat) * math.sin(rw.lon), R * math.sin(rw.lat), "  runway", color=RED,
	        fontsize=9)
	ax.text(X[0], Y[0], Z[0], "  entry interface", color=INK, fontsize=9)
	ax.set_axis_off()
	ax.set_box_aspect((np.ptp(X), np.ptp(Y), np.ptp(Z) + 1))
	ax.view_init(elev=35, azim=np.degrees(lon.mean()) - 100)
	ax.legend(frameon=False, fontsize=9.5, loc="upper left", bbox_to_anchor=(0.06, 0.86))
	ax.text2D(0.06, 0.9, "The nominal entry over the globe (altitude exaggerated x%.0f; thin line: the ground track)" % exag,
	          transform=ax.transAxes, fontsize=11, color=INK)
	fig.savefig(path, dpi=100, bbox_inches="tight")
	plt.close(fig)


def case_dir(out, name):
	return os.path.join(out, name.replace(" ", "_").replace("%", "pc").replace("/", ""))


def replot(out, figs):
	"""the figures from a finished campaign's CSVs, without flying it again"""
	rows = list(csv.DictReader(open(os.path.join(out, "campaign.csv"))))
	runs = []
	for row in rows:
		A = np.genfromtxt(os.path.join(case_dir(out, row["case"]), "entry.csv"), delimiter=",", skip_header=1)
		C = _cols(A)
		ev = {}
		for m, nm in enumerate(sp_entry.ENTRY_LIB_MODES):
			k = np.where(C["mode"] == m)[0]
			if len(k):
				ev[nm] = float(C["t"][k[0]])
		vals = [row["case"]] + [float(row[k]) for k in SUMMARY[1:-1]] + [row["ok"] == "True"]
		runs.append((row["case"], {"events": ev, "rng": float(row["ei_range_km"]) * 1e3}, A, vals))
	return runs


def figures(runs, figs):
	efs = sp_entry.EntrySoftware()
	efs.load_vehicle(sp, sp_entry.MASS, land.RUNWAY)
	os.makedirs(figs, exist_ok=True)
	fig_nominal(runs[0][1], runs[0][2], efs, os.path.join(figs, "entry_nominal.png"))
	fig_cases(runs, os.path.join(figs, "entry_cases.png"))
	fig_3d(runs[0][1], runs[0][2], os.path.join(figs, "entry_3d.png"))


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--out", default="results/sp_entry_campaign")
	ap.add_argument("--figs", default="docs")
	ap.add_argument("--only", default=None, help="comma-separated case indices")
	ap.add_argument("--replot", action="store_true", help="only redraw the figures from the CSVs of a finished campaign")
	a = ap.parse_args()
	if a.replot:
		figures(replot(a.out, a.figs), a.figs)
		return
	os.makedirs(a.out, exist_ok=True)
	plan = sp_entry.plan_range()
	print("nominal plan: entry interface %.0f km before the TAEM interface" % (plan / 1e3), flush=True)
	runs = []
	sel = None if a.only is None else {int(x) for x in a.only.split(",")}
	for i, (name, kw) in enumerate(CASES):
		if sel is not None and i not in sel:
			continue
		kw = dict(kw)
		rng = plan if (kw.pop("plan", None) == PLAN or not kw) else None
		r, A = sp_entry.run(case_dir(a.out, name), rng=rng, quiet=True, **kw)
		row = summarize(name, r)
		runs.append((name, r, A, row))
		print("%-38s EI %6.0f km  heat %3.0f  qbar %4.1f  load %.2f  rev %d  jets %4.0f N s | IF range %+6.1f km dpsi %+4.0f | "
		      "HO dh %+4.0f eas %3.0f | TD sink %.2f stop %5.0f  %s" % (name, row[1], row[4], row[5], row[6], row[7], row[8], row[13], row[14],
		                                                             row[17], row[18], row[19], row[20], "ok" if row[-1] else "FAIL"), flush=True)
	with open(os.path.join(a.out, "campaign.csv"), "w", newline="") as fh:
		w = csv.writer(fh)
		w.writerow(SUMMARY)
		for *_, row in runs:
			w.writerow([("%.4g" % x) if isinstance(x, float) else x for x in row])
	if sel is None:
		figures(runs, a.figs)
	print("%d/%d cases land" % (sum(1 for *_, row in runs if row[-1]), len(runs)))


if __name__ == "__main__":
	main()
