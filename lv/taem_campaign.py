#!/usr/bin/env python3
"""Step 12 campaign: TAEM from Mach 2.5 to the stop, nominal plus energy, geometry, wind and interface dispersions; a
summary table and the README figures.

  python3 lv/taem_campaign.py [--out results/taem] [--figs docs]

taem_nominal.png   the nominal flight: ground track with the heading-alignment circle, altitude and energy against
                   range to go (with the reference), and Mach, dynamic pressure, alpha, bank, speedbrake against time
taem_cases.png     every case: ground tracks, energy error against range to go, the hand-over to the outer glideslope
taem_3d.png        3D: the nominal and two off-nominal trajectories over the runway, with the HAC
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
import taem  # noqa: E402
from spfsw import MODES  # noqa: E402

BLUE, ORANGE, AQUA, RED, PURPLE = "#257de0", "#f47230", "#00b894", "#c0392b", "#8e44ad"
INK, INK2, STRUCT = "#191919", "#666666", "#b8b8b8"
CASES = [("nominal", {}), ("35 km too close", dict(dr=-35000)), ("25 km too far", dict(dr=25000)),
         ("from the north-east", dict(bearing=60)), ("from the south-west", dict(bearing=240)),
         ("headwind 15 m/s", dict(wind_head=15)), ("tailwind 15 m/s", dict(wind_head=-15)),
         ("crosswind 8 m/s", dict(wind_cross=8)), ("head 10 + cross 8 m/s", dict(wind_head=10, wind_cross=-8)),
         ("2 km high", dict(dh=2000)), ("2 km low", dict(dh=-2000)), ("Mach 2.8", dict(dm=0.3)), ("Mach 2.2", dict(dm=-0.3))]
O = MODES.index("OGS")


def _style(ax):
	ax.tick_params(colors=INK2, labelsize=9)
	for s in ("top", "right"):
		ax.spines[s].set_visible(False)
	for s in ("left", "bottom"):
		ax.spines[s].set_color(STRUCT)
	ax.grid(color="#eeeeee", lw=0.6)


def _cols(A, cols):
	return {n: A[:, k] for k, n in enumerate(cols)}


def _hac(ax, p, side, **kw):
	t = np.linspace(0, 2 * math.pi, 200)
	ax.plot((p.x_hx + p.r_hac * np.cos(t)) / 1e3, (side * p.r_hac + p.r_hac * np.sin(t)) / 1e3, **kw)


def _runway(ax):
	ax.plot([0, 2.5], [0, 0], color=INK, lw=3, solid_capstyle="butt")


def fig_nominal(run, p, path):
	name, r, A, cols, ref = run
	C = _cols(A, cols)
	fig = plt.figure(figsize=(15, 10.5), dpi=105)
	ax = fig.add_axes([0.05, 0.53, 0.42, 0.42])
	side = 1.0 if C["phi"][(C["mode"] == MODES.index("HAC"))].mean() > 0 else -1.0
	_hac(ax, p, side, color=STRUCT, lw=1, ls="--")
	_runway(ax)
	tm = C["mode"] < O
	ax.plot(C["y"][tm] / 1e3 * 0 + C["x"][tm] / 1e3, C["y"][tm] / 1e3, color=INK, lw=1.8)
	ax.plot(C["x"][~tm] / 1e3, C["y"][~tm] / 1e3, color=BLUE, lw=1.8)
	ax.scatter([C["x"][0] / 1e3], [C["y"][0] / 1e3], color=INK, s=20, zorder=5)
	ax.annotate("TAEM interface\nMach 2.5, %.0f km up" % (C["h"][0] / 1e3), (C["x"][0] / 1e3, C["y"][0] / 1e3), xytext=(10, -28),
	            textcoords="offset points", fontsize=8.5, color=INK)
	k = np.where(C["mode"] == MODES.index("HAC"))[0][0]
	ax.annotate("heading-alignment circle\n(radius %.0f km)" % (p.r_hac / 1e3), (C["x"][k] / 1e3, C["y"][k] / 1e3), xytext=(25, 30),
	            textcoords="offset points", fontsize=8.5, color=INK, arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
	ax.annotate("outer glideslope\nand landing", (-5, 0), xytext=(5, -35), textcoords="offset points", fontsize=8.5, color=BLUE)
	ax.set_aspect("equal")
	ax.set_xlabel("along the runway axis [km]", fontsize=9, color=INK2)
	ax.set_ylabel("across [km] (right +)", fontsize=9, color=INK2)
	ax.set_title("Ground track (runway frame; the runway is the thick line at the origin)", fontsize=10.5, color=INK, loc="left")
	_style(ax)
	# altitude / energy vs range to go
	rr, hh, ee = ref
	a2 = fig.add_axes([0.55, 0.53, 0.42, 0.42])
	R = C["rtg"][tm] / 1e3
	a2.plot(rr / 1e3, hh / 1e3, color=BLUE, lw=1, ls="--", label="reference altitude (I-load)")
	a2.plot(rr / 1e3, ee / 1e3, color=ORANGE, lw=1, ls="--", label="reference energy height")
	a2.plot(R, C["h"][tm] / 1e3, color=BLUE, lw=2, label="altitude")
	a2.plot(R, (C["h"][tm] + C["vtas"][tm] ** 2 / (2 * 9.80665)) / 1e3, color=ORANGE, lw=2, label="energy height h + V\u00b2/2g")
	a2.set_xlim(R.max() * 1.03, 0)
	a2.set_ylim(0, None)
	a2.set_xlabel("range to go through the air [km]", fontsize=9, color=INK2)
	a2.set_ylabel("[km]", fontsize=9, color=INK2)
	a2.set_title("Altitude and energy against range to go", fontsize=10.5, color=INK, loc="left")
	a2.legend(frameon=False, fontsize=8.5, loc="upper right")
	_style(a2)
	t = C["t"]
	k = t <= r["events"].get("OGS", t[-1]) + 20
	panels = [("Mach and dynamic pressure", [("mach", "Mach", INK, 1.0), ("qbar", "dynamic pressure [10 kPa]", BLUE, 1e-4)]),
	          ("angle of attack and bank [deg]", [("alpha", "angle of attack", INK, 1.0), ("phi", "bank", BLUE, 1.0)]),
	          ("speedbrake and elevon [deg]", [("sb", "speedbrake", INK, 1.0), ("de", "elevon (pitch)", BLUE, 1.0)])]
	for j, (lab, ser) in enumerate(panels):
		a = fig.add_axes([0.05 + j * 0.325, 0.06, 0.28, 0.36])
		for key, nm, c, sc in ser:
			a.plot(t[k], C[key][k] * sc, color=c, lw=1.6, label=nm)
		for e, nm in (("HAC", "HAC"), ("OGS", "outer glideslope")):
			if e in r["events"]:
				a.axvline(r["events"][e], color=STRUCT, lw=0.8)
				a.text(r["events"][e] + 3, a.get_ylim()[1], nm, fontsize=8, color=INK2, rotation=90, va="top")
		mk = np.where(np.diff(np.sign(C["mach"][k] - 1.0)))[0]
		if len(mk) and j == 0:
			a.axvline(t[k][mk[0]], color=STRUCT, lw=0.6, ls=":")
			a.text(t[k][mk[0]] + 3, 2.2, "Mach 1", fontsize=8, color=INK2)
		a.legend(frameon=False, fontsize=8.5, loc="upper right")
		a.set_title(lab, fontsize=10, color=INK, loc="left")
		a.set_xlabel("time from the TAEM interface [s]", fontsize=8.5, color=INK2)
		_style(a)
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


def fig_cases(runs, p, path):
	fig = plt.figure(figsize=(15, 10), dpi=105)
	ax = fig.add_axes([0.05, 0.47, 0.42, 0.48])
	_runway(ax)
	for sd in (1, -1):
		_hac(ax, p, sd, color="#dddddd", lw=0.8, ls="--")
	pal = plt.get_cmap("tab20")
	for i, (name, r, A, cols, _) in enumerate(runs):
		C = _cols(A, cols)
		ax.plot(C["x"] / 1e3, C["y"] / 1e3, color=INK if i == 0 else pal(i % 20), lw=2 if i == 0 else 1.1, label=name)
	ax.set_aspect("equal")
	ax.set_xlabel("along the runway axis [km]", fontsize=9, color=INK2)
	ax.set_ylabel("across [km]", fontsize=9, color=INK2)
	ax.set_title("Ground tracks: S-turns where there is too much energy, either HAC side", fontsize=10.5, color=INK, loc="left")
	ax.legend(frameon=False, fontsize=7.8, ncol=2, loc="lower left")
	_style(ax)
	a2 = fig.add_axes([0.55, 0.47, 0.42, 0.48])
	for i, (name, r, A, cols, _) in enumerate(runs):
		C = _cols(A, cols)
		tm = C["mode"] < O
		a2.plot(C["rtg"][tm] / 1e3, C["e_err"][tm] / 1e3, color=INK if i == 0 else pal(i % 20), lw=2 if i == 0 else 1.1)
	a2.axhline(0, color=STRUCT, lw=0.8)
	rr = np.linspace(0, 160e3, 50)
	sc = np.maximum(1.0, rr / 40e3)
	a2.plot(rr / 1e3, p.de_sturn * sc / 1e3, color=RED, lw=0.9, ls="--")
	a2.plot(rr / 1e3, -p.de_low * sc / 1e3, color=PURPLE, lw=0.9, ls="--")
	a2.text(60, p.de_sturn * 60 / 40 / 1e3 + 0.4, "S-turn above", fontsize=8.5, color=RED, ha="right")
	a2.text(60, -p.de_low * 60 / 40 / 1e3 - 0.9, "max-L/D glide below", fontsize=8.5, color=PURPLE, ha="right")
	a2.set_xlim(160, 0)
	a2.set_ylim(-17, 13)
	a2.set_xlabel("range to go through the air [km]", fontsize=9, color=INK2)
	a2.set_ylabel("energy-height error [km]", fontsize=9, color=INK2)
	a2.set_title("Energy error against range to go: every case converges", fontsize=10.5, color=INK, loc="left")
	_style(a2)
	names = [n for n, *_ in runs]
	yy = np.arange(len(runs))[::-1]
	for j, (lab, fn, fmt) in enumerate((("height above the glideslope at hand-over [m]", lambda r: r["handover"]["h"] - r["handover"]["h_ref"], "%.0f"),
	                                    ("equivalent airspeed at hand-over [m/s] (target 105)", lambda r: r["handover"]["veas"], "%.0f"),
	                                    ("touchdown sink rate [m/s]", lambda r: r["td"]["sink"], "%.2f"))):
		a = fig.add_axes([0.05 + j * 0.325, 0.05, 0.28, 0.33])
		vals = [fn(r) for _, r, *_ in runs]
		a.barh(yy, vals, color=[INK if i == 0 else BLUE for i in range(len(vals))], height=0.6)
		for y_, v in zip(yy, vals):
			a.text(v, y_, " " + fmt % v, va="center", fontsize=7.6, color=INK, ha="left" if v >= 0 else "right")
		a.set_yticks(yy)
		a.set_yticklabels(names if j == 0 else [""] * len(names), fontsize=8)
		a.set_title(lab, fontsize=9.5, color=INK, loc="left")
		_style(a)
		a.grid(axis="y", visible=False)
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


def fig_3d(runs, p, path):
	fig = plt.figure(figsize=(14, 9), dpi=105)
	ax = fig.add_axes([0, 0, 1, 1], projection="3d")
	pick = {"nominal": INK, "35 km too close": ORANGE, "from the south-west": AQUA}
	for name, r, A, cols, _ in runs:
		if name not in pick:
			continue
		C = _cols(A, cols)
		ax.plot(C["x"] / 1e3, C["y"] / 1e3, C["h"] / 1e3, color=pick[name], lw=2, label=name)
		ax.plot(C["x"] / 1e3, C["y"] / 1e3, 0 * C["h"], color=pick[name], lw=0.6, alpha=0.35)
		for kk in range(0, len(C["t"]), 150):
			ax.plot([C["x"][kk] / 1e3] * 2, [C["y"][kk] / 1e3] * 2, [0, C["h"][kk] / 1e3], color=pick[name], lw=0.4, alpha=0.25)
	t = np.linspace(0, 2 * math.pi, 100)
	for sd in (1, -1):
		for hz in (0.0, 6.0):
			ax.plot((p.x_hx + p.r_hac * np.cos(t)) / 1e3, (sd * p.r_hac + p.r_hac * np.sin(t)) / 1e3, hz + 0 * t, color=STRUCT, lw=0.7, ls="--")
	ax.plot([0, 2.5], [0, 0], [0, 0], color=INK, lw=4)
	ax.set_xlabel("along the runway [km]", fontsize=9, color=INK2)
	ax.set_ylabel("across [km]", fontsize=9, color=INK2)
	ax.set_zlabel("altitude [km]", fontsize=9, color=INK2)
	ax.view_init(elev=22, azim=-62)
	ax.set_box_aspect((2.2, 1.6, 0.8))
	ax.legend(frameon=False, fontsize=9.5, loc="upper left", bbox_to_anchor=(0.08, 0.9))
	ax.text2D(0.08, 0.93, "TAEM in 3D: from Mach 2.5 at ~29 km to the runway (dashed: the two possible HACs)", transform=ax.transAxes,
	          fontsize=11, color=INK)
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--out", default="results/taem")
	ap.add_argument("--figs", default="docs")
	a = ap.parse_args()
	runs = []
	from spfsw import LandingSoftware
	import spaceplane as sp
	fsw = LandingSoftware()
	fsw.load_vehicle(sp)
	fsw.set(taem=1.0)
	p = fsw.p
	ref = taem.reference(p)[:3]
	for name, kw in CASES:
		r, A, cols = taem.run(os.path.join(a.out, name.replace(" m/s", "ms").replace(" ", "_").replace("+", "plus")), quiet=True, **kw)
		runs.append((name, r, A, cols, ref))
		t, h, d, ev = r.get("taem", {}), r.get("handover", {}), r.get("td", {}), r["events"]
		print("%-24s %s%s energy err max %5.0f m, qbar %.1f-%.1f kPa, bank max %2.0f, alpha %2.0f-%2.0f | hand-over %+4.0f m off, %+4.0f m high, "
		      "EAS %3.0f | touchdown %3.0f m, sink %.2f, stop %4.0f m%s"
		      % (name, "S" if "STURN" in ev else " ", " " if "CRASH" not in ev else "X", t.get("e_err_max", 0), t.get("qbar_min", 0) / 1e3,
		         t.get("qbar_max", 0) / 1e3, t.get("phi_max", 0), *t.get("alpha_range", (0, 0)), h.get("y", 0), h.get("h", 0) - h.get("h_ref", 0),
		         h.get("veas", 0), d.get("x", 0), d.get("sink", 0), r.get("rollout", {}).get("x_stop", 0), "  TAIL" if r.get("tail_strike") else ""),
		      flush=True)
	with open(os.path.join(a.out, "campaign.csv"), "w", newline="") as fh:
		w = csv.writer(fh)
		w.writerow(["case", "s_turn", "e_err_max", "qbar_min", "qbar_max", "phi_max", "alpha_min", "alpha_max", "nz_max_taem", "ho_y", "ho_dh",
		            "ho_veas", "ho_psi", "td_x", "td_sink", "td_vtas", "x_stop", "y_max"])
		for name, r, *_ in runs:
			t, h, d, ro = r["taem"], r["handover"], r["td"], r["rollout"]
			w.writerow([name, int("STURN" in r["events"]), t["e_err_max"], t["qbar_min"], t["qbar_max"], t["phi_max"], *t["alpha_range"], t["nz_max"],
			            h["y"], h["h"] - h["h_ref"], h["veas"], h["psi"], d["x"], d["sink"], d["vtas"], ro["x_stop"], ro["y_max"]])
	fig_nominal(runs[0], p, os.path.join(a.figs, "taem_nominal.png"))
	fig_cases(runs, p, os.path.join(a.figs, "taem_cases.png"))
	fig_3d(runs, p, os.path.join(a.figs, "taem_3d.png"))


if __name__ == "__main__":
	main()
