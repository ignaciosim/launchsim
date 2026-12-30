#!/usr/bin/env python3
"""Step 20 campaign: the waverider's nominal approach and landing, then winds, initial offsets, and the cases that test
the control laws: errors in the airframe that the onboard model does not know about (pitch stiffness, a pitching-moment
offset, lift and drag), slower actuators, and the angle-of-attack feedback switched off.

  python3 lv/wr_land_campaign.py [--out results/wr_land] [--figs docs] [--only NAME,...]

waverider_landing.png     the nominal approach, with the pitch law's terms and the speed management
waverider_sas_off.png     what the angle-of-attack feedback is for: the same start with it off
waverider_cases.png       every case at touchdown, and the peaks on the way down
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
import wr_land as W  # noqa: E402
import wr_vehicle as V  # noqa: E402
from wrfsw import MODES  # noqa: E402

BLUE, ORANGE, AQUA, YELLOW, RED = "#257de0", "#f47230", "#00b894", "#f2a600", "#c0392b"
INK, INK2, STRUCT = "#191919", "#666666", "#b8b8b8"
CASES = [
	("nominal", "", {}),
	("headwind 10 m/s", "wind", dict(wind_head=10)),
	("tailwind 5 m/s", "wind", dict(wind_head=-5)),
	("crosswind 5 m/s from the right", "wind", dict(wind_cross=5)),
	("crosswind 8 m/s from the left", "wind", dict(wind_cross=-8)),
	("200 m high", "start", dict(dh=200)),
	("200 m low", "start", dict(dh=-200)),
	("150 m off the centreline", "start", dict(dy=150)),
	("10 m/s fast", "start", dict(dv=10)),
	("10 m/s slow", "start", dict(dv=-10)),
	("airframe 1.5 x as unstable", "model", dict(k_cm=1.5)),
	("airframe 2 x as unstable", "model", dict(k_cm=2.0)),
	("airframe half as unstable", "model", dict(k_cm=0.5)),
	("pitching moment +0.005 (nose up)", "model", dict(plant_set={"wr/dcm": 0.005})),
	("pitching moment -0.005 (nose down)", "model", dict(plant_set={"wr/dcm": -0.005})),
	("lift 10 % low", "model", dict(plant_set={"wr/k-cz": 0.9})),
	("drag 15 % high", "model", dict(plant_set={"wr/k-cx": 1.15})),
	("drag 15 % low", "model", dict(plant_set={"wr/k-cx": 0.85})),
	("actuators 30 deg/s", "actuator", dict(rate=30.0)),
	("actuators 20 deg/s", "actuator", dict(rate=20.0)),
]


def _style(ax):
	ax.tick_params(colors=INK2, labelsize=9)
	for s in ("top", "right"):
		ax.spines[s].set_visible(False)
	for s in ("left", "bottom"):
		ax.spines[s].set_color(STRUCT)
	ax.grid(color="#eeeeee", lw=0.6)


def cols(A):
	return {n: A[:, k] for k, n in enumerate(W.COLS)}


def fig_nominal(A, path):
	C = cols(A)
	fig = plt.figure(figsize=(15, 11), dpi=100)
	gs = fig.add_gridspec(3, 3, height_ratios=[1.1, 1, 1], hspace=0.42, wspace=0.28, left=0.06, right=0.97, top=0.95, bottom=0.06)
	ax = fig.add_subplot(gs[0, :])
	ax.plot(C["x"] / 1000, C["h"], color=INK, lw=2)
	air = C["mode"] <= MODES.index("IGS")
	ax.plot(C["x"][air] / 1000, C["h_ref"][air], color=BLUE, lw=1, ls="--")
	for m, name, off in (("OGS", "outer glideslope 18 deg, 110 m/s on the speedbrake", (40, -30)), ("PREFLARE", "pre-flare (2 km circle)", (-170, -18)),
	                     ("IGS", "inner glideslope 4.5 deg: speed profile on the speedbrake", (-330, 55)), ("FLARE", "flare", (40, 30))):
		k = np.where(C["mode"] == MODES.index(m))[0]
		if len(k):
			ax.annotate(name, (C["x"][k[0]] / 1000, C["h"][k[0]]), xytext=off, textcoords="offset points", fontsize=9, color=INK,
			            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
	ax.axvspan(0, 2.5, ymin=0, ymax=0.015, color=INK2)
	ax.set_xlabel("distance from the threshold [km]", fontsize=9, color=INK2)
	ax.set_ylabel("height [m]", fontsize=9, color=INK2)
	ax.set_title("The nominal approach from 3 km (dashed: the reference profile)", fontsize=10.5, color=INK, loc="left")
	_style(ax)
	t0 = C["t"][np.where(C["mode"] == MODES.index("PREFLARE"))[0][0]] - 8
	td = C["t"][np.where(C["wow_main"] > 0)[0][0]] - t0
	k = (C["t"] >= t0) & (C["t"] <= t0 + td + 4.0)            # to 4 s after the touchdown: the control story
	t = C["t"][k] - t0
	panels = [
		("speed and speedbrake", [("vtas", "true airspeed [m/s]", INK), ("sb", "speedbrake (rudder split) [deg]", ORANGE)]),
		("angle of attack and pitch [deg]", [("alpha", "angle of attack", BLUE), ("theta", "pitch attitude", INK), ("alpha_cmd_deg", "alpha the path needs", AQUA)]),
		("pitch rate [deg/s]", [("q", "pitch rate", INK), ("q_cmd_deg", "commanded", BLUE)]),
		("elevon: the three terms of the pitch law [deg]", [("de", "elevon command", INK), ("de_i", "integrator (trim)", AQUA),
		                                                    ("de_a", "alpha feedback + command model", BLUE), ("de_q", "rate error", ORANGE)]),
		("trim and the onboard model", [("pos_bf", "body flap [deg]", ORANGE), ("ma", "onboard M_alpha [1/s^2]", BLUE)]),
		("height of the main gear and sink rate", [("h_mg", "main-gear height [m]", INK), ("hdot", "vertical speed [m/s]", BLUE)]),
	]
	C["alpha_cmd_deg"] = np.degrees(C["alpha_cmd"])
	C["q_cmd_deg"] = np.degrees(C["q_cmd"])
	for j, (title, series) in enumerate(panels):
		a = fig.add_subplot(gs[1 + j // 3, j % 3])
		for name, label, colr in series:
			y = C[name][k]
			if name == "alpha_cmd_deg":
				y = np.where(C["mode"][k] >= MODES.index("PREFLARE"), y, np.nan)
				y = np.where(C["mode"][k] <= MODES.index("FLARE"), y, np.nan)
			a.plot(t, y, color=colr, lw=1.6 if colr == INK else 1.3, label=label)
		a.axvline(td, color=INK2, lw=0.6, ls=":")
		a.set_title(title, fontsize=9.5, color=INK, loc="left")
		a.set_xlabel("time from 8 s before the pre-flare [s]", fontsize=8, color=INK2)
		a.legend(fontsize=7.5, frameon=False)
		_style(a)
		if name == "hdot":
			a.set_ylim(-12, 20)
	fig.savefig(path)
	plt.close(fig)
	print("written", path)


def fig_sas(A_on, A_off, A_open, path):
	fig, axs = plt.subplots(1, 3, figsize=(15, 4.0), dpi=100)
	for A, lab, colr in ((A_on, "full pitch law", BLUE), (A_off, "rate loop only (alpha feedback off)", ORANGE),
	                     (A_open, "no control (elevons frozen at trim)", RED)):
		C = cols(A)
		k = C["t"] <= 20.0
		axs[0].plot(C["t"][k], C["alpha"][k], color=colr, lw=2, label=lab)
		axs[1].plot(C["t"][k], C["q"][k], color=colr, lw=2, label=lab)
		axs[2].plot(C["t"][k], C["pos_ell"][k], color=colr, lw=2, label=lab)
	for a, ttl in zip(axs, ("angle of attack [deg]", "pitch rate [deg/s]", "elevon position [deg]")):
		a.set_title(ttl, fontsize=10, color=INK, loc="left")
		a.set_xlabel("time from the start of the approach [s]", fontsize=8.5, color=INK2)
		a.legend(fontsize=8, frameon=False)
		_style(a)
	axs[0].set_ylim(-10, 40)
	axs[1].set_ylim(-60, 60)
	fig.tight_layout()
	fig.savefig(path)
	plt.close(fig)
	print("written", path)


def fig_cases(rows, path):
	names = [r[0] for r in rows]
	groups = [r[1] for r in rows]
	res = [r[2] for r in rows]
	colr = {"": INK, "wind": BLUE, "start": AQUA, "model": ORANGE, "actuator": YELLOW}
	y = np.arange(len(rows))[::-1]
	fig, axs = plt.subplots(1, 4, figsize=(16, 7.5), dpi=100, sharey=True)
	metrics = [("touchdown sink [m/s]", lambda r: r.get("td", {}).get("sink", np.nan), 3.0),
	           ("touchdown airspeed [m/s]", lambda r: r.get("td", {}).get("vtas", np.nan), None),
	           ("touchdown past the threshold [m]", lambda r: r.get("td", {}).get("x", np.nan), None),
	           ("peak angle of attack [deg]", lambda r: r.get("alpha_max", np.nan), 16.0)]
	for a, (ttl, f, lim) in zip(axs, metrics):
		v = [f(r) for r in res]
		a.barh(y, v, color=[colr[g] for g in groups], height=0.6)
		for yy, vv, r in zip(y, v, res):
			if r.get("crash") or not np.isfinite(vv):
				a.text(0, yy, "  no landing", va="center", fontsize=8, color=RED)
		if lim:
			a.axvline(lim, color=RED, lw=0.8, ls="--")
		a.set_title(ttl, fontsize=10, color=INK, loc="left")
		_style(a)
	axs[0].set_yticks(y)
	axs[0].set_yticklabels(names, fontsize=8.5)
	fig.tight_layout()
	fig.savefig(path)
	plt.close(fig)
	print("written", path)


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--out", default="results/wr_land")
	ap.add_argument("--figs", default="docs")
	ap.add_argument("--only", default="")
	a = ap.parse_args()
	T = V.build_tables(False)
	only = set(x.strip() for x in a.only.split(",") if x.strip())
	rows = []
	lines = ["case | touchdown x [m], y [m], sink [m/s], airspeed [m/s], pitch [deg] | peak alpha [deg], elevon [deg], nz [g] | stop [m] | notes"]
	nominal = None
	for name, grp, kw in CASES:
		if only and name not in only:
			continue
		kw = dict(kw)
		plant = kw.pop("plant_set", None)
		r, A = W.run(None, quiet=True, plant_set=plant, T=T, **kw)
		rows.append((name, grp, r))
		if name == "nominal":
			nominal = A
		td, ro = r.get("td"), r.get("rollout", {})
		notes = ", ".join(n for n, f in (("CRASH", r["crash"]), ("tail strike", r["tail_strike"]), ("wingtip strike", r["tip_strike"]),
		                                  ("not stopped", td is not None and not ro.get("stopped"))) if f)
		if td:
			line = "%-36s | %5.0f %5.2f %5.2f %5.1f %5.1f | %5.1f %5.1f %4.2f | %5.0f | %s" % (
				name, td["x"], td["y"], td["sink"], td["vtas"], td["theta"], r["alpha_max"], r["elevon_max"], r["nz_max"], ro.get("x_stop", np.nan), notes)
		else:
			line = "%-36s | no touchdown | %s" % (name, notes)
		print(line, flush=True)
		lines.append(line)
	os.makedirs(a.out, exist_ok=True)
	with open(os.path.join(a.out, "summary.txt"), "w") as fh:
		fh.write("\n".join(lines) + "\n")
	if nominal is not None:
		fig_nominal(nominal, os.path.join(a.figs, "waverider_landing.png"))
		r_off, A_off = W.run(None, quiet=True, fsw_set={"sas": 0.0}, t_max=30.0, T=T)
		print("rate loop only: " + ("departure at T+%.1f s" % r_off["events"]["CRASH"] if r_off["crash"] else "no departure in 30 s"), flush=True)
		r_open, A_open = W.run(None, quiet=True, fsw_set={"sas": 0.0, "k_q": 0.0, "ki_q": 0.0}, t_max=8.0, T=T)
		print("no control: " + ("departure at T+%.1f s" % r_open["events"]["CRASH"] if r_open["crash"] else "flew 8 s"), flush=True)
		fig_sas(nominal, A_off, A_open, os.path.join(a.figs, "waverider_sas_off.png"))
	if not only:
		fig_cases(rows, os.path.join(a.figs, "waverider_cases.png"))


if __name__ == "__main__":
	main()
