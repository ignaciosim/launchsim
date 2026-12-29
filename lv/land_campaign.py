#!/usr/bin/env python3
"""Step 11 campaign: the nominal approach and landing plus wind and initial-offset cases, a summary table, and the README
figures.

  python3 lv/land_campaign.py [--out results/land] [--figs docs]

landing_nominal.png   the nominal approach: the geometry, then speed, attitude and sink through pre-flare, flare, rollout
landing_cases.png     every case: where it touched down, sink and speed at touchdown, the track down the runway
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
import land  # noqa: E402

BLUE, ORANGE, AQUA, RED = "#257de0", "#f47230", "#00b894", "#c0392b"
INK, INK2, STRUCT = "#191919", "#666666", "#b8b8b8"
CASES = [("nominal", {}), ("headwind 10 m/s", dict(wind_head=10)), ("tailwind 5 m/s", dict(wind_head=-5)),
         ("crosswind 5 m/s from the right", dict(wind_cross=5)), ("crosswind 8 m/s from the left", dict(wind_cross=-8)),
         ("head 8 + cross 6 m/s", dict(wind_head=8, wind_cross=6)), ("300 m high", dict(dh=300)), ("300 m low", dict(dh=-300)),
         ("300 m off the centreline", dict(dy=300)), ("12 m/s fast", dict(dv=12)), ("12 m/s slow", dict(dv=-12))]


def _style(ax):
	ax.tick_params(colors=INK2, labelsize=9)
	for s in ("top", "right"):
		ax.spines[s].set_visible(False)
	for s in ("left", "bottom"):
		ax.spines[s].set_color(STRUCT)
	ax.grid(color="#eeeeee", lw=0.6)


def fig_nominal(A, cols, ev, path):
	C = {n: A[:, k] for k, n in enumerate(cols)}
	fig = plt.figure(figsize=(15, 9.5), dpi=105)
	ax = fig.add_axes([0.06, 0.58, 0.9, 0.36])
	ax.plot(C["x"] / 1000, C["h"], color=INK, lw=2)
	air = (C["mode"] >= land.MODES.index("OGS")) & (C["mode"] <= land.MODES.index("IGS"))                     # the reference profile ends where the flare takes over
	ax.plot(C["x"][air] / 1000, C["h_ref"][air], color=BLUE, lw=1, ls="--")
	O = land.MODES.index("OGS")
	for m, name in ((O, "outer glideslope, 22 deg through the air, speed held by the speedbrake"), (O + 1, "pre-flare: a 2.5 km circle"),
	                (O + 3, "flare: exponential on the main-gear height")):
		k = np.where(C["mode"] == m)[0]
		if len(k):
			ax.annotate(name, (C["x"][k[0]] / 1000, C["h"][k[0]]), xytext=(40, -35) if m == O else (15, 25), textcoords="offset points",
			            fontsize=9, color=INK, arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
	ax.axvspan(0, 2.5, ymin=0, ymax=0.015, color=INK2)
	ax.text(1.25, 80, "runway, 2.5 km", ha="center", fontsize=9, color=INK2)
	ax.set_xlabel("distance from the threshold [km]", fontsize=9, color=INK2)
	ax.set_ylabel("height [m]", fontsize=9, color=INK2)
	ax.set_title("The nominal approach from 3 km (dashed: the reference profile)", fontsize=10.5, color=INK, loc="left")
	_style(ax)
	ins = ax.inset_axes([0.52, 0.42, 0.3, 0.5])
	k = (C["x"] > -1200) & (C["x"] < 600)
	ins.plot(C["x"][k], C["h_mg"][k], color=INK, lw=1.8)
	ins.plot(C["x"][k & air], C["h_ref"][k & air], color=BLUE, lw=1, ls="--")
	ins.set_ylim(-5, 200)
	ins.set_title("the last 1.8 km, main-gear height [m]", fontsize=8.5, color=INK2)
	_style(ins)
	t = C["t"]
	t0 = ev.get("PREFLARE", 60) - 8
	k = (t >= t0) & (t <= ev.get("ROLLOUT", t[-1]) + 4)
	panels = [("speed [m/s]", [("vtas", "airspeed", INK)]), ("attitude [deg]", [("theta", "pitch", INK), ("alpha", "angle of attack", BLUE)]),
	          ("sink rate [m/s]", [("hdot", "", INK)])]
	for j, (lab, ser) in enumerate(panels):
		a = fig.add_axes([0.06 + j * 0.31, 0.07, 0.27, 0.38])
		for key, name, c in ser:
			y = -C[key][k] if key == "hdot" else C[key][k]
			a.plot(t[k] - t0, y, color=c, lw=1.8, label=name or None)
		for e, nm in (("PREFLARE", "pre-flare"), ("FLARE", "flare"), ("DEROTATE", "touchdown"), ("ROLLOUT", "nose down")):
			if e in ev:
				a.axvline(ev[e] - t0, color=STRUCT, lw=0.8)
				a.text(ev[e] - t0, a.get_ylim()[1] if False else 0, "", fontsize=7)
		if key == "hdot":
			a.set_ylim(-1, 42)
		if len(ser) > 1:
			a.legend(frameon=False, fontsize=8.5)
		a.set_title(lab, fontsize=10, color=INK, loc="left")
		a.set_xlabel("time from 8 s before the pre-flare [s]", fontsize=8.5, color=INK2)
		_style(a)
		yl = a.get_ylim()
		for e, nm in (("PREFLARE", "pre-flare"), ("FLARE", "flare"), ("DEROTATE", "touchdown"), ("ROLLOUT", "nose down")):
			if e in ev:
				a.text(ev[e] - t0 + 0.2, yl[1] - 0.06 * (yl[1] - yl[0]), nm, fontsize=7.5, color=INK2, rotation=90, va="top")
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


def fig_cases(runs, path):
	fig = plt.figure(figsize=(15, 8.6), dpi=105)
	ax = fig.add_axes([0.06, 0.56, 0.9, 0.38])
	ax.axhspan(-22.5, 22.5, color="#f2f2f2", lw=0)
	ax.axhline(0, color=STRUCT, lw=0.8, ls=(0, (8, 6)))
	pal = plt.get_cmap("tab10")
	for k, (name, r, A, cols) in enumerate(runs):
		C = {n: A[:, j] for j, n in enumerate(cols)}
		g = C["x"] > -300
		c = INK if k == 0 else pal(k % 10)
		ax.plot(C["x"][g], C["y"][g], color=c, lw=2.2 if k == 0 else 1.2, label=name)
		if "td" in r:
			ax.scatter([r["td"]["x"]], [r["td"]["y"]], color=c, s=22, zorder=5)
	ax.set_xlim(-300, 2550)
	ax.set_ylim(-25, 25)
	ax.text(2540, 20, "runway: 2.5 km x 45 m (shaded)", ha="right", fontsize=8.5, color=INK2)
	ax.set_xlabel("distance from the threshold [m]", fontsize=9, color=INK2)
	ax.set_ylabel("off the centreline [m]", fontsize=9, color=INK2)
	ax.set_title("Track down the runway, from 300 m before the threshold to the stop (dots: touchdown)", fontsize=10.5, color=INK,
	             loc="left")
	ax.legend(frameon=False, fontsize=8, ncol=4, loc="lower right")
	_style(ax)
	names = [n for n, *_ in runs]
	for j, (key, lab, lim) in enumerate((("sink", "sink at touchdown [m/s]", 1.5), ("vtas", "airspeed at touchdown [m/s]", None),
	                                     ("x_stop", "runway left at the stop [m]", None))):
		a = fig.add_axes([0.06 + j * 0.31, 0.06, 0.27, 0.38])
		vals = []
		for n, r, *_ in runs:
			if key == "x_stop":
				vals.append(land.RUNWAY["length"] - r["rollout"]["x_stop"])
			else:
				vals.append(r["td"][key])
		yy = np.arange(len(vals))[::-1]
		a.barh(yy, vals, color=[INK if i == 0 else BLUE for i in range(len(vals))], height=0.6)
		for y_, v in zip(yy, vals):
			a.text(v, y_, " %.2f" % v if key == "sink" else " %.0f" % v, va="center", fontsize=7.8, color=INK)
		if lim:
			a.axvline(lim, color=RED, lw=0.8, ls="--")
			a.text(lim, len(vals) - 0.3, " target", fontsize=7.8, color=RED)
		a.set_yticks(yy)
		a.set_yticklabels(names if j == 0 else [""] * len(names), fontsize=8)
		a.set_title(lab, fontsize=10, color=INK, loc="left")
		_style(a)
		a.grid(axis="y", visible=False)
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--out", default="results/land")
	ap.add_argument("--figs", default="docs")
	a = ap.parse_args()
	os.makedirs(a.out, exist_ok=True)
	runs = []
	for name, kw in CASES:
		r, A, cols = land.run(os.path.join(a.out, name.replace(" ", "_").replace("/", "")), quiet=True, **kw)
		runs.append((name, r, A, cols))
		d, ro = r.get("td", {}), r.get("rollout", {})
		print("%-32s touchdown %5.0f m %+5.1f m  sink %.2f m/s  V %.1f m/s  pitch %.1f  |  stop %4.0f m, max %.1f m off, peak %.2f g%s"
		      % (name, d.get("x", 0), d.get("y", 0), d.get("sink", 0), d.get("vtas", 0), d.get("theta", 0), ro.get("x_stop", 0),
		         ro.get("y_max", 0), r["nz_max"], "  TAIL CONTACT" if r["tail_strike"] else ""), flush=True)
	with open(os.path.join(a.out, "campaign.csv"), "w", newline="") as fh:
		w = csv.writer(fh)
		w.writerow(["case", "td_x", "td_y", "sink", "vtas", "theta", "alpha", "phi", "psi", "x_stop", "y_max", "nz_max", "tail"])
		for name, r, *_ in runs:
			d, ro = r["td"], r["rollout"]
			w.writerow([name, d["x"], d["y"], d["sink"], d["vtas"], d["theta"], d["alpha"], d["phi"], d["psi"], ro["x_stop"],
			            ro["y_max"], r["nz_max"], int(r["tail_strike"])])
	fig_nominal(runs[0][2], runs[0][3], runs[0][1]["events"], os.path.join(a.figs, "landing_nominal.png"))
	fig_cases(runs, os.path.join(a.figs, "landing_cases.png"))


if __name__ == "__main__":
	main()
