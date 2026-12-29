#!/usr/bin/env python3
"""Step 14 campaign: the whole return from orbit to the runway, on the first five usable passes after the launch,
with orbit-determination errors and density dispersions on the nominal pass; a summary table and the README figures.

  PYTHONPATH=.pylib python3 lv/sp_mission_campaign.py [--out results/sp_mission_campaign] [--figs docs] [--replot]

mission_overview.png  the nominal return: ground tracks of every case, altitude and speed through the phases, the
                      slew and the burn, the jet use per phase
mission_3d.png        3D: the nominal return over the globe, from the last orbit through the burn, the coast, the entry
                      and TAEM to the runway
"""
import argparse
import csv
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sp_mission  # noqa: E402
import land  # noqa: E402
from sp_entry import COLS  # noqa: E402
from spfsw import ENTRY_LIB_MODES  # noqa: E402

BLUE, ORANGE, AQUA, RED, PURPLE = "#257de0", "#f47230", "#00b894", "#c0392b", "#8e44ad"
INK, INK2, STRUCT = "#191919", "#666666", "#b8b8b8"
MI = ENTRY_LIB_MODES.index
CASES = [("nominal (pass 0)", {}),
         ("pass 1", dict(pass_no=1)), ("pass 2", dict(pass_no=2)), ("pass 3", dict(pass_no=3)), ("pass 4", dict(pass_no=4)),
         ("orbit 2 km ahead of the ground's", dict(od_dr=2000.0)), ("orbit 2 km behind", dict(od_dr=-2000.0)),
         ("orbit 0.5 m/s fast", dict(od_dv=0.5)), ("orbit 0.5 m/s slow", dict(od_dv=-0.5)),
         ("density -15 %", dict(rho_k=0.85)), ("density +15 %", dict(rho_k=1.15))]
SUMMARY = ["case", "pass", "t_ig_h", "ei_dpsi_deg", "ei_range_km", "ei_err_km", "burn_att_deg", "heat_wcm2", "load_g", "reversals",
           "jets_orbit_ns", "jets_coast_ns", "jets_entry_ns", "if_range_km", "if_dpsi_deg", "td_sink", "stop_m", "ok"]


def _style(ax):
	ax.tick_params(colors=INK2, labelsize=9)
	for s in ("top", "right"):
		ax.spines[s].set_visible(False)
	for s in ("left", "bottom"):
		ax.spines[s].set_color(STRUCT)
	ax.grid(color="#eeeeee", lw=0.6)


def _cols(A):
	return {n: A[:, k] for k, n in enumerate(COLS)}


def case_dir(out, name):
	return os.path.join(out, name.replace(" ", "_").replace("%", "pc").replace("/", "").replace("'", "").replace("(", "").replace(")", ""))


def summarize(name, r):
	if r.get("onboard"):                             # the plan flown is the on-board one (times from the end of the launch)
		ob = r["onboard"]
		r = dict(r, plan=dict(r["plan"], t_ig=r["t_ho"] + ob["t_ig"], dpsi=ob["dpsi"], range=ob["range"]))
	pl, ea, pk, ti, T = r["plan"], r.get("ei_actual", {}), r["peak"], r.get("taem_if", {}), r.get("terminal", {})
	d, nan = T.get("td", {}), float("nan")
	ok = bool(d) and "CRASH" not in r["events"] and "CRASH" not in T.get("events", {}) and 0.0 < T["rollout"]["x_stop"] < 2500.0
	return [name, pl["pass"], pl["t_ig"] / 3600, pl["dpsi"], pl["range"] / 1e3, (ea.get("range", nan) - pl["range"]) / 1e3, r["burn"]["att_err_max"],
	        pk["heat"] / 1e4, pk["nz"], r["reversals"], r["jets"]["orbit_burn"], r["jets"]["coast"], r["jets"]["entry"],
	        ti.get("range", nan) / 1e3, ti.get("dpsi", nan), d.get("sink", nan), T["rollout"]["x_stop"] if d else nan, ok]


def fig_overview(runs, out, path):
	name, r, A, row = runs[0]
	C = _cols(A)
	t = C["t"]
	T = np.genfromtxt(os.path.join(case_dir(out, name), "terminal.csv"), delimiter=",", names=True)
	fig = plt.figure(figsize=(15, 13.5), dpi=100)
	# ground tracks
	ax = fig.add_axes([0.05, 0.62, 0.92, 0.34])
	pal = plt.get_cmap("tab10")
	for i, (nm, rr, AA, _) in enumerate(runs[:5]):
		CC = _cols(AA)
		lo = CC["lon"].copy()
		br = np.where(np.abs(np.diff(lo)) > 180)[0]
		lo[br + 1] = np.nan if len(br) else lo[br + 1]
		segs = np.split(np.arange(len(lo)), br + 1)
		for sgi, sg in enumerate(segs):
			ax.plot(CC["lon"][sg], CC["lat"][sg], color=INK if i == 0 else pal(i), lw=2.0 if i == 0 else 1.0, label=nm if sgi == 0 else None)
		kb = np.where(CC["engine_on"] > 0)[0]
		if len(kb):
			ax.plot(CC["lon"][kb], CC["lat"][kb], color=RED, lw=4, solid_capstyle="butt")
		ke = np.where(CC["h"] < 120e3)[0]
		if len(ke):
			ax.scatter([CC["lon"][ke[0]]], [CC["lat"][ke[0]]], color=INK if i == 0 else pal(i), s=18, zorder=5)
	ax.plot([], [], color=RED, lw=4, label="deorbit burn")
	ax.scatter([], [], color=INK, s=18, label="entry interface (120 km)")
	rw = land.RUNWAY
	ax.scatter([rw["lon"]], [rw["lat"]], marker="s", color=BLUE, s=40, zorder=6)
	ax.annotate("runway", (rw["lon"], rw["lat"]), xytext=(6, -12), textcoords="offset points", fontsize=9, color=BLUE)
	ax.set_xlim(-180, 180)
	ax.set_ylim(-60, 60)
	ax.set_aspect("equal")
	ax.set_xlabel("longitude [deg]", fontsize=9, color=INK2)
	ax.set_ylabel("latitude [deg]", fontsize=9, color=INK2)
	ax.set_title("Ground tracks of the first five passes, from 15 min before the burn to the runway (the 45\u00b0 orbit)", fontsize=10.5,
	             color=INK, loc="left")
	ax.legend(frameon=False, fontsize=8.5, loc="lower left", ncol=2)
	_style(ax)
	# altitude and speed through the phases
	a2 = fig.add_axes([0.05, 0.33, 0.55, 0.23])
	tt = np.concatenate([t, T["t"]])
	hh = np.concatenate([C["h"], T["h"]]) / 1e3
	a2.plot(tt / 60, hh, color=INK, lw=1.8, label="altitude [km]")
	a2b = a2.twinx()
	vv = np.concatenate([C["v"], T["vtas"]])
	a2b.plot(tt / 60, vv / 1e3, color=BLUE, lw=1.4, label="Earth-relative speed [km/s]")
	a2b.tick_params(colors=BLUE, labelsize=8.5)
	for s in ("top", "left", "bottom"):
		a2b.spines[s].set_visible(False)
	a2b.spines["right"].set_color(BLUE)
	a2b.set_ylabel("speed [km/s]", fontsize=9, color=BLUE)
	ev = r["events"]
	marks = [("BURN", "burn"), ("PRE", "coast"), ("GLIDE", "glide"), ("TRANS", "transition"), ("DONE", "TAEM")]
	k_ei = np.where(C["h"] < 120e3)[0]
	for e, nm in marks:
		if e in ev:
			a2.axvline(ev[e] / 60, color=STRUCT, lw=0.8)
			a2.text(ev[e] / 60 + 0.5, 395, nm, fontsize=8, color=INK2, rotation=90, va="top")
	if len(k_ei):
		a2.axvline(t[k_ei[0]] / 60, color=ORANGE, lw=0.8)
		a2.text(t[k_ei[0]] / 60 + 0.5, 395, "entry interface", fontsize=8, color=ORANGE, rotation=90, va="top")
	a2.set_ylim(0, 420)
	a2.set_xlabel("time from the start of the 6-DOF simulation [min] (the burn is at 15 min)", fontsize=9, color=INK2)
	a2.set_ylabel("altitude [km]", fontsize=9, color=INK2)
	a2.set_title("The nominal return: %.0f minutes from the burn to the stop" % ((tt[-1] - ev["BURN"]) / 60), fontsize=10.5, color=INK, loc="left")
	a2.legend(frameon=False, fontsize=8.5, loc="center left")
	a2b.legend(frameon=False, fontsize=8.5, loc="center right")
	_style(a2)
	# slew and burn
	a3 = fig.add_axes([0.68, 0.33, 0.29, 0.23])
	k = t < ev["PRE"] + 400
	a3.plot(t[k] / 60, C["att_err"][k], color=INK, lw=1.6, label="attitude error to the target attitude [deg]")
	a3.plot(t[k] / 60, C["dv"][k], color=RED, lw=1.6, label="velocity change measured [m/s]")
	a3.axvspan(ev["BURN"] / 60, ev["PRE"] / 60, color="#fbe3da", lw=0)
	a3.text(ev["BURN"] / 60 + 0.1, 150, "burn", fontsize=8.5, color=RED)
	a3.text(1, 150, "slew to the\nburn attitude", fontsize=8.5, color=INK2, va="top")
	a3.text(ev["PRE"] / 60 + 0.3, 150, "slew to the\nentry attitude", fontsize=8.5, color=INK2, va="top")
	a3.set_ylim(0, 190)
	a3.set_xlabel("time [min]", fontsize=9, color=INK2)
	a3.set_title("Slews and the burn", fontsize=10.5, color=INK, loc="left")
	a3.legend(frameon=False, fontsize=8, loc="center right")
	_style(a3)
	# summary bars
	names = [n for n, *_ in runs]
	yy = np.arange(len(runs))[::-1]
	S = SUMMARY.index
	for j, (lab, key, fmt) in enumerate((("heading error at the entry interface [deg]", "ei_dpsi_deg", "%+.1f"),
	                                     ("entry interface: actual \u2212 planned range [km]", "ei_err_km", "%+.0f"),
	                                     ("range left at the TAEM interface [km]", "if_range_km", "%+.1f"),
	                                     ("touchdown sink [m/s]", "td_sink", "%.2f"))):
		a = fig.add_axes([0.05 + j * 0.24, 0.04, 0.2, 0.23])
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


def fig_3d(runs, out, path, exag=4.0):
	name, r, A, row = runs[0]
	C = _cols(A)
	T = np.genfromtxt(os.path.join(case_dir(out, name), "terminal.csv"), delimiter=",", names=True)
	R = 6371.0
	lat, lon = np.radians(C["lat"]), np.unwrap(np.radians(C["lon"]))
	rr = R + C["h"] / 1e3 * exag
	X, Y, Z = rr * np.cos(lat) * np.cos(lon), rr * np.cos(lat) * np.sin(lon), rr * np.sin(lat)
	fig = plt.figure(figsize=(14, 11), dpi=100)
	ax = fig.add_axes([0, 0, 1, 1], projection="3d")
	u, v = np.meshgrid(np.linspace(0, 2 * np.pi, 49), np.linspace(-np.pi / 2, np.pi / 2, 25))
	ax.plot_wireframe(R * np.cos(v) * np.cos(u), R * np.cos(v) * np.sin(u), R * np.sin(v), color="#e4e4e4", lw=0.4)
	segs = [(C["mode"] <= MI("ORBIT"), INK2, "orbit (slew to the burn attitude, hold)"), (C["mode"] == MI("BURN"), RED, "deorbit burn"),
	        ((C["mode"] == MI("PRE")) & (C["h"] >= 120e3), PURPLE, "coast to the entry interface"),
	        ((C["mode"] >= MI("PRE")) & (C["h"] < 120e3), BLUE, "entry")]
	for k, col, nm in segs:
		if k.any():
			ax.plot(X[k], Y[k], Z[k], color=col, lw=2.6 if col == RED else 1.8, label=nm)
	rw = land.RUNWAY
	rl, ro = math.radians(rw["lat"]), math.radians(rw["lon"])
	ax.scatter([R * math.cos(rl) * math.cos(ro)], [R * math.cos(rl) * math.sin(ro)], [R * math.sin(rl)], color=ORANGE, s=40, zorder=6)
	ax.text(R * math.cos(rl) * math.cos(ro), R * math.cos(rl) * math.sin(ro), R * math.sin(rl) - 500, "  runway (TAEM and landing)",
	        color=ORANGE, fontsize=9.5)
	ke = np.where(C["h"] < 120e3)[0]
	if len(ke):
		ax.text(X[ke[0]], Y[ke[0]], Z[ke[0]] + 300, "entry interface", color=BLUE, fontsize=9.5)
	kb = np.where(C["mode"] == MI("BURN"))[0]
	if len(kb):
		ax.text(X[kb[0]], Y[kb[0]], Z[kb[0]] + 400, "burn", color=RED, fontsize=9.5)
	ax.set_axis_off()
	ax.set_box_aspect((1, 1, 1))
	lim = R * 1.05
	ax.set_xlim(-lim, lim)
	ax.set_ylim(-lim, lim)
	ax.set_zlim(-lim, lim)
	ax.view_init(elev=-5, azim=math.degrees(lon[len(lon) // 2]))
	ax.legend(frameon=False, fontsize=10, loc="upper left", bbox_to_anchor=(0.08, 0.88))
	ax.text2D(0.08, 0.92, "The nominal return over the globe (altitude exaggerated x%.0f)" % exag, transform=ax.transAxes, fontsize=12, color=INK)
	fig.savefig(path, dpi=100, bbox_inches="tight")
	plt.close(fig)


def replot(out):
	rows = list(csv.DictReader(open(os.path.join(out, "campaign.csv"))))
	runs = []
	for row in rows:
		A = np.genfromtxt(os.path.join(case_dir(out, row["case"]), "mission.csv"), delimiter=",", skip_header=1)
		C = _cols(A)
		ev = {}
		for m, nm in enumerate(ENTRY_LIB_MODES):
			k = np.where(C["mode"] == m)[0]
			if len(k):
				ev[nm] = float(C["t"][k[0]])
		vals = [row["case"]] + [float(row[k]) for k in SUMMARY[1:-1]] + [row["ok"] == "True"]
		runs.append((row["case"], {"events": ev}, A, vals))
	return runs


def figures(runs, out, figs):
	os.makedirs(figs, exist_ok=True)
	fig_overview(runs, out, os.path.join(figs, "mission_overview.png"))
	fig_3d(runs, out, os.path.join(figs, "mission_3d.png"))


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--out", default="results/sp_mission_campaign")
	ap.add_argument("--figs", default="docs")
	ap.add_argument("--replot", action="store_true")
	ap.add_argument("--onboard", action="store_true", help="the flight software plans the deorbit (figures go to --out, not --figs)")
	a = ap.parse_args()
	if a.onboard:
		a.figs = a.out
	if a.replot:
		figures(replot(a.out), a.out, a.figs)
		return
	os.makedirs(a.out, exist_ok=True)
	runs = []
	for name, kw in CASES:
		r, A = sp_mission.run(case_dir(a.out, name), quiet=True, onboard=a.onboard, **kw)
		row = summarize(name, r)
		runs.append((name, r, A, row))
		if a.onboard:
			print("  on board: ignition %+.1f s against the ground's, %.1f ms" % (r["onboard"]["t_ig"] - (r["plan"]["t_ig"] - r["t_ho"]), 1e3 * r["onboard"]["cpu_s"]))
		print("%-34s pass %d ign T+%5.2f h  EI dpsi %+5.1f err %+4.0f km  burn att %.1f  heat %3.0f  load %.2f  rev %d  jets %2.0f/%2.0f/%3.0f N s | "
		      "IF range %+5.1f km dpsi %+4.0f | TD sink %.2f stop %4.0f  %s" % (name, row[1], row[2], row[3], row[5], row[6], row[7], row[8], row[9],
		                                                                    row[10], row[11], row[12], row[13], row[14], row[15], row[16],
		                                                                    "ok" if row[-1] else "FAIL"), flush=True)
	with open(os.path.join(a.out, "campaign.csv"), "w", newline="") as fh:
		w = csv.writer(fh)
		w.writerow(SUMMARY)
		for *_, row in runs:
			w.writerow([("%.4g" % x) if isinstance(x, float) else x for x in row])
	figures(runs, a.out, a.figs)
	print("%d/%d cases land" % (sum(1 for *_, row in runs if row[-1]), len(runs)))


if __name__ == "__main__":
	main()
