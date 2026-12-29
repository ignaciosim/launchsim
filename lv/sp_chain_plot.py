#!/usr/bin/env python3
"""The whole chain in one figure: launch, orbit, deorbit burn, coast, entry, TAEM and landing, from liftoff to the
stop, as flown by

  PYTHONPATH=.pylib python3 lv/sp_mission.py --launch --from-launch --orbit results/sp_chain/launch/final_state.json --out results/sp_chain

  python3 lv/sp_chain_plot.py [--run results/sp_chain] [--out docs/chain.png]
"""
import argparse
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import land  # noqa: E402
from sp_entry import COLS  # noqa: E402
from spfsw import ENTRY_LIB_MODES  # noqa: E402

INK, INK2, STRUCT = "#191919", "#666666", "#b8b8b8"
PH = {"launch": "#191919", "orbit": "#8a8a8a", "burn": "#c0392b", "coast": "#8e44ad", "entry": "#257de0", "taem": "#f47230"}
MI = ENTRY_LIB_MODES.index


def _style(ax):
	ax.tick_params(colors=INK2, labelsize=9)
	for s in ("top", "right"):
		ax.spines[s].set_visible(False)
	for s in ("left", "bottom"):
		ax.spines[s].set_color(STRUCT)
	ax.grid(color="#eeeeee", lw=0.6)


def load(run):
	L = np.genfromtxt(os.path.join(run, "launch", "trajectory.csv"), delimiter=",", names=True)
	A = np.genfromtxt(os.path.join(run, "mission.csv"), delimiter=",", skip_header=1)
	M = {n: A[:, k] for k, n in enumerate(COLS)}
	T = np.genfromtxt(os.path.join(run, "terminal.csv"), delimiter=",", names=True)
	t_launch = json.load(open(os.path.join(run, "launch", "final_state.json")))["t"]
	plan = json.load(open(os.path.join(run, "plan.json")))
	t0 = t_launch + plan["t_ho"]
	return L, M, T, t0


def phases(M):
	return [("orbit", M["mode"] == MI("ORBIT")), ("burn", M["mode"] == MI("BURN")), ("coast", (M["mode"] == MI("PRE")) & (M["h"] >= 120e3)),
	        ("entry", (M["mode"] >= MI("PRE")) & (M["h"] < 120e3))]


def figure(run, path):
	L, M, T, t0 = load(run)
	tm, tt = M["t"] + t0, T["t"] + t0
	fig = plt.figure(figsize=(15, 13), dpi=100)
	# ground track
	ax = fig.add_axes([0.05, 0.56, 0.92, 0.40])

	def track(lon, lat, **kw):
		lon = np.array(lon, float)
		br = np.where(np.abs(np.diff(lon)) > 180)[0] + 1
		for i, sg in enumerate(np.split(np.arange(len(lon)), br)):
			ax.plot(lon[sg], np.array(lat)[sg], **(kw if i == 0 else {k: v for k, v in kw.items() if k != "label"}))
	if "lat_deg" in L.dtype.names:
		track(L["lon_deg"], L["lat_deg"], color=PH["launch"], lw=2.4, label="launch: stage 1, stage 2, coast, circularisation")
		ax.scatter([L["lon_deg"][0]], [L["lat_deg"][0]], marker="^", color=INK, s=60, zorder=6)
		ax.annotate("launch site", (L["lon_deg"][0], L["lat_deg"][0]), xytext=(6, -14), textcoords="offset points", fontsize=9, color=INK)
	labels = {"orbit": "orbit: slew to the burn attitude, hold", "burn": "deorbit burn (115 m/s)", "coast": "coast to the entry interface",
	          "entry": "entry"}
	for nm, k in phases(M):
		if k.any():
			track(M["lon"][k], M["lat"][k], color=PH[nm], lw=4 if nm == "burn" else 2.0, label=labels[nm])
	rw = land.RUNWAY
	ax.scatter([rw["lon"]], [rw["lat"]], marker="s", color=PH["taem"], s=60, zorder=6, label="TAEM, approach and landing (runway)")
	ax.set_xlim(-180, 180)
	ax.set_ylim(-60, 60)
	ax.set_aspect("equal")
	ax.set_xlabel("longitude [deg]", fontsize=9, color=INK2)
	ax.set_ylabel("latitude [deg]", fontsize=9, color=INK2)
	ax.set_title("From liftoff to the stop: %.2f hours, one simulation (the launcher, then the spaceplane after separation)" % (tt[-1] / 3600),
	             fontsize=11, color=INK, loc="left")
	ax.legend(frameon=False, fontsize=8.5, loc="lower left", ncol=2)
	_style(ax)
	# altitude
	a2 = fig.add_axes([0.05, 0.30, 0.92, 0.21])
	a2.plot(L["t_s"] / 60, L["alt_km"], color=PH["launch"], lw=1.8)
	for nm, k in phases(M):
		if k.any():
			a2.plot(tm[k] / 60, M["h"][k] / 1e3, color=PH[nm], lw=3 if nm == "burn" else 1.8)
	a2.plot(tt / 60, T["h"] / 1e3, color=PH["taem"], lw=1.8)
	a2.set_ylabel("altitude [km]", fontsize=9, color=INK2)
	a2.set_ylim(0, 430)
	a2.set_xlim(0, tt[-1] / 60 + 2)
	a2.set_title("Altitude", fontsize=10.5, color=INK, loc="left")
	_style(a2)
	# speed
	a3 = fig.add_axes([0.05, 0.05, 0.92, 0.21])
	a3.plot(L["t_s"] / 60, L["v_inertial_mps"] / 1e3, color=PH["launch"], lw=1.8, label="launch (inertial speed)")
	vin = np.hypot(M["v"] * np.cos(np.radians(M["gam"])) * np.cos(np.radians(M["chi"])),
	               M["v"] * np.cos(np.radians(M["gam"])) * np.sin(np.radians(M["chi"])) + 7.292115e-5 * (6371e3 + M["h"]) * np.cos(np.radians(M["lat"])))
	vin = np.hypot(vin, M["v"] * np.sin(np.radians(M["gam"])))
	for nm, k in phases(M):
		if k.any():
			a3.plot(tm[k] / 60, vin[k] / 1e3, color=PH[nm], lw=3 if nm == "burn" else 1.8)
	a3.plot([], [], color=INK2, lw=1.8, label="return (inertial speed)")
	a3.plot(tm / 60, M["v"] / 1e3, color=INK2, lw=0.8, ls="--", label="return (speed relative to the Earth)")
	a3.plot(tt / 60, T["vtas"] / 1e3, color=PH["taem"], lw=1.8, label="TAEM and landing (airspeed)")
	a3.set_xlabel("time from liftoff [min]", fontsize=9, color=INK2)
	a3.set_ylabel("speed [km/s]", fontsize=9, color=INK2)
	a3.set_xlim(0, tt[-1] / 60 + 2)
	a3.set_title("Speed", fontsize=10.5, color=INK, loc="left")
	a3.legend(frameon=False, fontsize=8.5, loc="center right")
	_style(a3)
	marks = [(t0, "separation"), (tm[np.argmax(M["mode"] == MI("BURN"))], "burn"), (tm[np.argmax(M["h"] < 120e3)], "entry interface"),
	         (tm[-1], "TAEM"), (tt[-1], "stop")]
	for a in (a2, a3):
		for tx, nm in marks:
			a.axvline(tx / 60, color=STRUCT, lw=0.8)
	for tx, nm in marks:
		a2.text(tx / 60 + 0.6, 420, nm, fontsize=8.5, color=INK2, rotation=90, va="top")
	fig.savefig(path, dpi=100, bbox_inches="tight")
	plt.close(fig)


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--run", default="results/sp_chain")
	ap.add_argument("--out", default="docs/chain.png")
	a = ap.parse_args()
	figure(a.run, a.out)


if __name__ == "__main__":
	main()
