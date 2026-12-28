#!/usr/bin/env python3
"""Overview plot of a launcher flight: python3 lv/plot.py [results/electron] -> overview.png in that folder."""
import csv
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

INK, MUTED, GRID = "#1f2328", "#6e7781", "#d8dee4"
S1, S2, KS = "#2f6db5", "#c4571b", "#1a7f37"      # stage 1 / stage 2 / kick-stage burns (same colour in every panel)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fsw import M  # noqa: E402


def load(path):
	with open(path) as fh:
		rows = list(csv.reader(fh))
	head, data = rows[0], np.array(rows[1:], dtype=float)
	return {k: data[:, i] for i, k in enumerate(head)}


LIMITS = {"q_max": 30.0, "g_max": 4.5}     # flight software defaults (kPa, g), drawn as dashed lines


def main():
	out = sys.argv[1] if len(sys.argv) > 1 else "results/electron"
	d = load(os.path.join(out, "trajectory.csv"))
	t, mode = d["t_s"], d["mode"].astype(int)
	s1, s2, ks = mode <= M["GRAVITY_TURN"], mode == M["PEG"], mode == M["CIRC"]

	def first(name):
		return t[np.argmax(mode == M[name])] if (mode == M[name]).any() else None
	t_sep, t_peg, t_cut2 = first("STAGING"), first("PEG"), first("SEP2")
	t_circ, t_orbit = first("CIRC"), first("ORBIT")
	t_asc = (t_cut2 or t_orbit or t[-1]) + 30.0      # ascent panels: up to stage-2 cutoff
	panels = [("Altitude [km]", "alt_km"), ("Inertial speed [m/s]", "v_inertial_mps"), ("Dynamic pressure [kPa]", "qbar_kpa"),
	          ("Throttle (stage 1, stage 2)", "throttle"), ("Angle of attack [deg]", "alpha_deg"), ("Attitude error [deg]", "att_err_deg"),
	          ("TVC pitch gimbal [deg]", "gimbal_pitch_deg"), ("Axial acceleration [g]", "accel_g"), ("Orbit perigee / apogee, whole mission [km]", None)]
	plt.rcParams.update({"font.size": 9, "axes.edgecolor": MUTED, "axes.labelcolor": INK, "xtick.color": MUTED,
	                     "ytick.color": MUTED, "axes.spines.top": False, "axes.spines.right": False})
	fig, axs = plt.subplots(3, 3, figsize=(13, 9))
	for ax, (title, key) in zip(axs.flat, panels):
		ax.set_title(title, loc="left", color=INK, fontsize=10)
		ax.grid(True, color=GRID, lw=0.6)
		if key is None:
			m = t >= (t_peg or 0)
			for te in (t_cut2, t_circ, t_orbit):
				if te is not None:
					ax.axvline(te, color=MUTED, lw=0.8, ls=":")
			ax.plot(t[m], d["apogee_km"][m], color=INK, lw=2, label="apogee")
			ax.plot(t[m], d["perigee_km"][m], color=S2, lw=2, label="perigee")
			if ks.any():
				ax.plot(t[ks], d["perigee_km"][ks], color=KS, lw=3, label="kick-stage burn")
			ax.set_ylim(-500, max(800, np.nanmax(d["apogee_km"][m]) * 1.1 if m.any() else 800))
			ax.set_xlabel("Time from ignition [s]")
			ax.legend(frameon=False, loc="lower right")
			continue
		for te in (t_sep, t_peg, t_cut2):
			if te is not None:
				ax.axvline(te, color=MUTED, lw=0.8, ls=":")
		w = t <= t_asc
		y = d[key]
		ax.plot(t[s1 & w], y[s1 & w], color=S1, lw=2)
		ax.plot(t[s2 & w], y[s2 & w], color=S2, lw=2)
		rest = w & ~s1 & ~s2
		ax.plot(np.where(rest, t, np.nan), np.where(rest, y, np.nan), color=MUTED, lw=1.2)
		ax.set_xlim(-5, t_asc)
		limit = {"qbar_kpa": (LIMITS["q_max"], "q limit"), "accel_g": (LIMITS["g_max"], "acceleration cap")}.get(key)
		if limit:
			ax.axhline(limit[0], color=MUTED, lw=0.8, ls="--")
			ax.text(t_asc, limit[0], limit[1] + " ", color=MUTED, fontsize=8, ha="right", va="bottom")
		if key == "throttle":
			ax.set_ylim(0.0, 1.1)
		if key == "alpha_deg" and "blend" in d and (d["blend"] > 0).any():
			b = d["blend"] > 0
			ax.axvspan(t[b][0], t[b][-1], color=GRID, alpha=0.8, lw=0)
			ax.text(t[b][0], ax.get_ylim()[1], " blend", color=MUTED, fontsize=8, va="top")
		if key == "att_err_deg":
			ax.set_yscale("log")
			ax.set_ylim(1e-3, 100)
	for ax in axs[-1][:2]:
		ax.set_xlabel("Time from ignition [s]")
	ax = axs[0, 0]
	ax.plot([], [], color=S1, lw=2, label="stage 1 (gravity turn)")
	ax.plot([], [], color=S2, lw=2, label="stage 2 (PEG)")
	ax.plot([], [], color=MUTED, lw=1.2, label="coast")
	ax.legend(frameon=False, loc="upper left")
	summ = open(os.path.join(out, "summary.txt")).read().split("\n")
	kv = dict(line.split(" ", 1) for line in summ[1:] if " " in line)
	fig.suptitle("Electron-class launcher: final orbit %.0f x %.0f km, inclination %.2f deg (dotted: stage separation, stage-2 ignition, stage-2 cutoff; right: kick ignition, cutoff)" % (
		float(kv["perigee_km"]), float(kv["apogee_km"]), float(kv["incl_deg"])), x=0.01, ha="left", color=INK, fontsize=11)
	fig.tight_layout()
	path = os.path.join(out, "overview.png")
	fig.savefig(path, dpi=110)
	print(path)


if __name__ == "__main__":
	main()
