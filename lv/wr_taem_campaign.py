#!/usr/bin/env python3
"""Step 21 campaign: the waverider's TAEM from Mach 2.5 to the stop. The HL-20's thirteen cases (chapter 15: energy,
geometry, wind, interface) plus errors in the airframe the onboard model does not know about; a summary table and the
README figures.

  python3 lv/wr_taem_campaign.py [--out results/wr_taem] [--figs docs]

waverider_taem_nominal.png  the nominal flight: ground track with the heading-alignment circle, altitude and energy
                            against range to go (with the reference), and against time: Mach and dynamic pressure,
                            angle of attack and bank, the three pitch effectors, and the onboard schedule
waverider_taem_cases.png    every case: ground tracks, energy error against range to go, the hand-over and touchdown
waverider_taem_3d.png       3D: the nominal and two off-nominal trajectories over the runway, with the HAC
"""
import argparse
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wr_land as WL  # noqa: E402
import wr_taem as WT  # noqa: E402
import wr_vehicle as V  # noqa: E402
from wrfsw import MODES  # noqa: E402

BLUE, ORANGE, AQUA, RED, PURPLE, YELLOW = "#257de0", "#f47230", "#00b894", "#c0392b", "#8e44ad", "#e1a100"
INK, INK2, STRUCT = "#191919", "#666666", "#b8b8b8"
CASES = [("nominal", "nominal", {}),
         ("35 km too close", "energy", dict(dr=-35000)), ("25 km too far", "energy", dict(dr=25000)),
         ("30 km too far", "energy", dict(dr=30000)), ("30 km too far, no MEP", "energy", dict(dr=30000, fsw_set={"r_mep": 0.0})),
         ("from the north-east", "geometry", dict(bearing=60)), ("from the south-west", "geometry", dict(bearing=240)),
         ("headwind 15 m/s", "wind", dict(wind_head=15)), ("tailwind 15 m/s", "wind", dict(wind_head=-15)),
         ("crosswind 8 m/s", "wind", dict(wind_cross=8)), ("head 10 + cross 8 m/s", "wind", dict(wind_head=10, wind_cross=-8)),
         ("2 km high", "energy", dict(dh=2000)), ("2 km low", "energy", dict(dh=-2000)),
         ("Mach 2.8", "energy", dict(dm=0.3)), ("Mach 2.2", "energy", dict(dm=-0.3)),
         ("airframe 1.5 x as unstable", "model", dict(k_cm=1.5)),
         ("pitching moment +0.005", "model", dict(plant_set={"wr/dcm": 0.005})),
         ("pitching moment -0.005", "model", dict(plant_set={"wr/dcm": -0.005})),
         ("lift 10 % low", "model", dict(plant_set={"wr/k-cz": 0.9})),
         ("drag 15 % high", "model", dict(plant_set={"wr/k-cx": 1.15})), ("drag 15 % low", "model", dict(plant_set={"wr/k-cx": 0.85}))]
GROUP_COLOR = {"nominal": INK, "energy": BLUE, "geometry": AQUA, "wind": PURPLE, "model": ORANGE}
O = MODES.index("OGS")


def _style(ax):
	ax.tick_params(colors=INK2, labelsize=9)
	for s in ("top", "right"):
		ax.spines[s].set_visible(False)
	for s in ("left", "bottom"):
		ax.spines[s].set_color(STRUCT)
	ax.grid(color="#eeeeee", lw=0.6)


def _cols(A):
	return {n: A[:, k] for k, n in enumerate(WL.COLS)}


def _hac(ax, p, side, **kw):
	t = np.linspace(0, 2 * math.pi, 200)
	ax.plot((p.x_hx + p.r_hac * np.cos(t)) / 1e3, (side * p.r_hac + p.r_hac * np.sin(t)) / 1e3, **kw)


def _runway(ax):
	ax.plot([0, 2.5], [0, 0], color=INK, lw=3, solid_capstyle="butt")


def fig_nominal(run, p, ref, path):
	name, grp, r, A = run
	C = _cols(A)
	fig = plt.figure(figsize=(15, 11), dpi=105)
	ax = fig.add_axes([0.05, 0.56, 0.42, 0.40])
	side = C["side"][C["mode"] < O][-1]
	_hac(ax, p, side, color=STRUCT, lw=1, ls="--")
	_runway(ax)
	tm = C["mode"] < O
	ax.plot(C["x"][tm] / 1e3, C["y"][tm] / 1e3, color=INK, lw=1.8)
	ax.plot(C["x"][~tm] / 1e3, C["y"][~tm] / 1e3, color=BLUE, lw=1.8)
	ax.scatter([C["x"][0] / 1e3], [C["y"][0] / 1e3], color=INK, s=20, zorder=5)
	ax.annotate("TAEM interface\nMach 2.5, %.1f km up" % (C["h"][0] / 1e3), (C["x"][0] / 1e3, C["y"][0] / 1e3), xytext=(10, -28),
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
	rr, hh, ee = ref
	a2 = fig.add_axes([0.55, 0.56, 0.42, 0.40])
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
	panels = [("Mach and dynamic pressure", [("mach", "Mach", INK, 1.0, "-"), ("qbar", "dynamic pressure [10 kPa]", BLUE, 1e-4, "-")]),
	          ("angle of attack and bank [deg]", [("alpha", "angle of attack", INK, 1.0, "-"), ("alpha_cmd", "commanded", INK2, 180 / math.pi, ":"),
	                                               ("phi", "bank", BLUE, 1.0, "-")]),
	          ("pitch effectors [deg]", [("de", "elevon (symmetric)", INK, 1.0, "-"), ("bf", "body flap (trim)", ORANGE, 1.0, "-"),
	                                     ("sb", "speedbrake (rudder split)", BLUE, 1.0, "-")]),
	          ("the onboard model the law divides by", [("ma", "pitch stiffness M\u03b1 [1/s\u00b2]", RED, 1.0, "-"),
	                                                    ("mde", "elevon power M\u03b4e [0.01 rad/s\u00b2 per deg]", BLUE, -100.0, "-")])]
	for j, (lab, ser) in enumerate(panels):
		a = fig.add_axes([0.05 + j * 0.245, 0.06, 0.205, 0.40])
		for key, nm, c, sc, ls in ser:
			a.plot(t[k], C[key][k] * sc, color=c, lw=1.5, ls=ls, label=nm)
		for e, nm in (("HAC", "HAC"), ("OGS", "outer glideslope")):
			if e in r["events"]:
				a.axvline(r["events"][e], color=STRUCT, lw=0.8)
				a.text(r["events"][e] + 3, a.get_ylim()[1], nm, fontsize=8, color=INK2, rotation=90, va="top")
		mk = np.where(np.diff(np.sign(C["mach"][k] - 1.0)))[0]
		if len(mk):
			a.axvline(t[k][mk[0]], color=STRUCT, lw=0.6, ls=":")
			if j == 0:
				a.text(t[k][mk[0]] + 3, 2.0, "Mach 1", fontsize=8, color=INK2)
		a.legend(frameon=False, fontsize=7.8, loc="upper right" if j != 3 else "upper left")
		a.set_title(lab, fontsize=10, color=INK, loc="left")
		a.set_xlabel("time from the TAEM interface [s]", fontsize=8.5, color=INK2)
		_style(a)
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


def fig_cases(runs, p, path):
	fig = plt.figure(figsize=(15, 10.5), dpi=105)
	ax = fig.add_axes([0.05, 0.47, 0.42, 0.48])
	_runway(ax)
	for sd in (1, -1):
		_hac(ax, p, sd, color="#dddddd", lw=0.8, ls="--")
	for i, (name, grp, r, A) in enumerate(runs):
		C = _cols(A)
		ax.plot(C["x"] / 1e3, C["y"] / 1e3, color=GROUP_COLOR[grp], lw=2 if i == 0 else 0.9, alpha=1 if i == 0 else 0.8)
	for g, c in GROUP_COLOR.items():
		ax.plot([], [], color=c, lw=1.5, label=g)
	ax.set_aspect("equal")
	ax.set_xlabel("along the runway axis [km]", fontsize=9, color=INK2)
	ax.set_ylabel("across [km]", fontsize=9, color=INK2)
	ax.set_title("Ground tracks: S-turns where there is too much energy, either HAC side", fontsize=10.5, color=INK, loc="left")
	ax.legend(frameon=False, fontsize=8.5, loc="lower left")
	_style(ax)
	a2 = fig.add_axes([0.55, 0.47, 0.42, 0.48])
	for i, (name, grp, r, A) in enumerate(runs):
		C = _cols(A)
		tm = C["mode"] < O
		a2.plot(C["rtg"][tm] / 1e3, C["e_err"][tm] / 1e3, color=GROUP_COLOR[grp], lw=2 if i == 0 else 0.9)
	a2.axhline(0, color=STRUCT, lw=0.8)
	rr = np.linspace(0, 200e3, 50)
	sc = np.maximum(1.0, rr / 40e3)
	a2.plot(rr / 1e3, p.de_sturn * sc / 1e3, color=RED, lw=0.9, ls="--")
	a2.plot(rr / 1e3, -p.de_low * sc / 1e3, color=PURPLE, lw=0.9, ls="--")
	a2.text(70, p.de_sturn * 70 / 40 / 1e3 + 0.4, "S-turn above", fontsize=8.5, color=RED, ha="right")
	a2.text(70, -p.de_low * 70 / 40 / 1e3 - 0.9, "max-L/D glide below", fontsize=8.5, color=PURPLE, ha="right")
	a2.set_xlim(200, 0)
	a2.set_xlabel("range to go through the air [km]", fontsize=9, color=INK2)
	a2.set_ylabel("energy-height error [km]", fontsize=9, color=INK2)
	a2.set_title("Energy error against range to go", fontsize=10.5, color=INK, loc="left")
	_style(a2)
	names = [n for n, *_ in runs]
	yy = np.arange(len(runs))[::-1]

	def val(r, fn):
		try:
			return fn(r)
		except (KeyError, TypeError):
			return float("nan")
	for j, (lab, fn, fmt) in enumerate((("height above the glideslope at hand-over [m]", lambda r: r["handover"]["h"] - r["handover"]["h_ref"], "%.0f"),
	                                    ("equivalent airspeed at hand-over [m/s] (target 110)", lambda r: r["handover"]["veas"], "%.0f"),
	                                    ("touchdown sink rate [m/s]", lambda r: r["td"]["sink"], "%.2f"))):
		a = fig.add_axes([0.05 + j * 0.325, 0.04, 0.28, 0.36])
		vals = [val(r, fn) for _, _, r, _ in runs]
		cols = [GROUP_COLOR[g] for _, g, _, _ in runs]
		a.barh(yy, [0 if v != v else v for v in vals], color=cols, height=0.6)
		for y_, v in zip(yy, vals):
			a.text(0 if v != v else v, y_, " no landing" if v != v else " " + fmt % v, va="center", fontsize=7.4,
			       color=RED if v != v else INK, ha="left" if (v != v or v >= 0) else "right")
		a.set_yticks(yy)
		a.set_yticklabels(names if j == 0 else [""] * len(names), fontsize=7.8)
		a.set_title(lab, fontsize=9.5, color=INK, loc="left")
		_style(a)
		a.grid(axis="y", visible=False)
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


def fig_3d(runs, p, path):
	fig = plt.figure(figsize=(14, 9), dpi=105)
	ax = fig.add_axes([0, 0, 1, 1], projection="3d")
	pick = {"nominal": INK, "35 km too close": ORANGE, "30 km too far": BLUE}
	label = {"nominal": "nominal", "35 km too close": "35 km too close: S-turn", "30 km too far": "30 km too far: minimum entry point"}
	for name, grp, r, A in runs:
		if name not in pick:
			continue
		C = _cols(A)
		ax.plot(C["x"] / 1e3, C["y"] / 1e3, C["h"] / 1e3, color=pick[name], lw=2, label=label[name])
		ax.plot(C["x"] / 1e3, C["y"] / 1e3, 0 * C["h"], color=pick[name], lw=0.6, alpha=0.35)
		for kk in range(0, len(C["t"]), 150):
			ax.plot([C["x"][kk] / 1e3] * 2, [C["y"][kk] / 1e3] * 2, [0, C["h"][kk] / 1e3], color=pick[name], lw=0.4, alpha=0.25)
	t = np.linspace(0, 2 * math.pi, 100)
	for sd in (1, -1):
		ax.plot((p.x_hx + p.r_hac * np.cos(t)) / 1e3, (sd * p.r_hac + p.r_hac * np.sin(t)) / 1e3, 0 * t, color=STRUCT, lw=0.7, ls="--")
	ax.plot([0, 2.5], [0, 0], [0, 0], color=INK, lw=4)
	ax.set_xlabel("along the runway [km]", fontsize=9, color=INK2)
	ax.set_ylabel("across [km]", fontsize=9, color=INK2)
	ax.set_zlabel("altitude [km]", fontsize=9, color=INK2)
	ax.view_init(elev=22, azim=-62)
	ax.set_box_aspect((2.2, 1.6, 0.8))
	ax.legend(frameon=False, fontsize=9.5, loc="upper left", bbox_to_anchor=(0.08, 0.9))
	ax.text2D(0.08, 0.93, "The waverider's TAEM in 3D: from Mach 2.5 at %.1f km to the runway (dashed: the two possible HACs)" % (
		_cols(runs[0][3])["h"][0] / 1e3), transform=ax.transAxes, fontsize=11, color=INK)
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


def events(A):
	"""the events dict from a logged run: first time in each mode; a run that did not stop crashed"""
	C = _cols(A)
	ev = {}
	for k, m in enumerate(C["mode"].astype(int)):
		ev.setdefault(MODES[m], float(C["t"][k]))
	if int(C["mode"][-1]) != MODES.index("STOPPED"):
		ev["CRASH"] = float(C["t"][-1])
	return ev


def line(name, r):
	t, h, d, ev = r.get("taem", {}), r.get("handover", {}), r.get("td", {}), r["events"]
	return ("%-28s %s%s%s energy err max %5.0f m, qbar %.1f-%.1f kPa, bank max %2.0f, alpha %4.1f-%4.1f, sideslip %.1f, elevon max %4.1f | "
	        "hand-over %+4.0f m off, %+4.0f m high, EAS %3.0f | touchdown %3.0f m, sink %.2f, stop %4.0f m"
	        % (name, "S" if t.get("sturn") else " ", "M" if t.get("mep") else " ", "X" if "CRASH" in ev else " ", t.get("e_err_max", 0), t.get("qbar_min", 0) / 1e3,
	           t.get("qbar_max", 0) / 1e3, t.get("phi_max", 0), *t.get("alpha_range", (0, 0)), t.get("beta_max", 0), t.get("de_max", 0),
	           h.get("y", 0), h.get("h", 0) - h.get("h_ref", 0), h.get("veas", 0), d.get("x", 0), d.get("sink", 0),
	           r.get("rollout", {}).get("x_stop", 0)))


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--out", default="results/wr_taem")
	ap.add_argument("--figs", default="docs")
	ap.add_argument("--only", help="comma-separated case names")
	ap.add_argument("--replot", action="store_true", help="redraw the figures from the CSVs of an earlier run")
	a = ap.parse_args()
	T = V.build_tables(False)
	fsw, aero, st, traj, _ = WT.setup(T=T)
	p = fsw.p
	ref = (np.array(p.ref_r[:]), np.array(p.ref_h[:]), np.array(p.ref_e[:]))
	runs = []
	os.makedirs(a.out, exist_ok=True)
	sel = set(a.only.split(",")) if a.only else None
	with open(os.path.join(a.out, "summary_replot.txt" if a.replot else "summary.txt"), "w") as fh:
		for name, grp, kw in CASES:
			if sel and name not in sel:
				continue
			sub = os.path.join(a.out, name.replace(" m/s", "ms").replace(" ", "_").replace("+", "plus").replace("%", "pc"))
			if a.replot:
				A = np.loadtxt(os.path.join(sub, "wr_taem.csv"), delimiter=",", skiprows=1)
				r = WT.summary(A, events(A), p)
			else:
				r, A = WT.run(sub, quiet=True, T=T, **kw)
			runs.append((name, grp, r, A))
			s = line(name, r)
			print(s, flush=True)
			fh.write(s + "\n")
	if sel:
		return
	fig_nominal(runs[0], p, ref, os.path.join(a.figs, "waverider_taem_nominal.png"))
	fig_cases(runs, p, os.path.join(a.figs, "waverider_taem_cases.png"))
	fig_3d(runs, p, os.path.join(a.figs, "waverider_taem_3d.png"))
	print("written the figures")


if __name__ == "__main__":
	main()
