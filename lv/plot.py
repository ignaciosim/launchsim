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
S1, S2 = "#2f6db5", "#c4571b"      # stage 1 / stage 2 burns (the same entity colour in every panel)
MODES = ["PAD", "VERTICAL", "KICK", "GRAVITY_TURN", "STAGING", "PEG", "ORBIT"]


def load(path):
	with open(path) as fh:
		rows = list(csv.reader(fh))
	head, data = rows[0], np.array(rows[1:], dtype=float)
	return {k: data[:, i] for i, k in enumerate(head)}


def main():
	out = sys.argv[1] if len(sys.argv) > 1 else "results/electron"
	d = load(os.path.join(out, "trajectory.csv"))
	t, mode = d["t_s"], d["mode"].astype(int)
	s1, s2 = mode <= 3, mode >= 5
	t_sep = t[np.argmax(mode == 4)] if (mode == 4).any() else None
	t_peg = t[np.argmax(mode == 5)] if (mode == 5).any() else None
	t_cut = t[np.argmax(mode == 6)] if (mode == 6).any() else None
	panels = [("Altitude [km]", "alt_km"), ("Inertial speed [m/s]", "v_inertial_mps"), ("Dynamic pressure [kPa]", "qbar_kpa"),
	          ("Pitch attitude [deg]", "theta_deg"), ("Angle of attack [deg]", "alpha_deg"), ("Attitude error [deg]", "att_err_deg"),
	          ("TVC pitch gimbal [deg]", "gimbal_pitch_deg"), ("Axial acceleration [g]", "accel_g"), ("Orbit perigee / apogee [km]", None)]
	plt.rcParams.update({"font.size": 9, "axes.edgecolor": MUTED, "axes.labelcolor": INK, "xtick.color": MUTED,
	                     "ytick.color": MUTED, "axes.spines.top": False, "axes.spines.right": False})
	fig, axs = plt.subplots(3, 3, figsize=(13, 9), sharex=True)
	for ax, (title, key) in zip(axs.flat, panels):
		ax.set_title(title, loc="left", color=INK, fontsize=10)
		ax.grid(True, color=GRID, lw=0.6)
		for te in (t_sep, t_peg, t_cut):
			if te is not None:
				ax.axvline(te, color=MUTED, lw=0.8, ls=":")
		if key is None:
			m = t >= (t_peg or 0)
			ax.plot(t[m], d["perigee_km"][m], color=S2, lw=2, label="perigee")
			ax.plot(t[m], d["apogee_km"][m], color=INK, lw=2, label="apogee")
			ax.set_ylim(-500, max(800, np.nanmax(d["apogee_km"][m]) * 1.1 if m.any() else 800))
			ax.legend(frameon=False, loc="lower right")
			continue
		y = d[key]
		ax.plot(t[s1], y[s1], color=S1, lw=2)
		ax.plot(t[s2], y[s2], color=S2, lw=2)
		ax.plot(t[~s1 & ~s2], y[~s1 & ~s2], color=MUTED, lw=1.2)
		if key == "att_err_deg":
			ax.set_yscale("log")
			ax.set_ylim(1e-3, 100)
	for ax in axs[-1]:
		ax.set_xlabel("Time from ignition [s]")
	ax = axs[0, 0]
	ax.plot([], [], color=S1, lw=2, label="stage 1 (gravity turn)")
	ax.plot([], [], color=S2, lw=2, label="stage 2 (PEG)")
	ax.plot([], [], color=MUTED, lw=1.2, label="coast / orbit")
	ax.legend(frameon=False, loc="upper left")
	summ = open(os.path.join(out, "summary.txt")).read().split("\n")
	kv = dict(line.split(" ", 1) for line in summ[1:] if " " in line)
	fig.suptitle("Electron-class launcher, closed-loop ascent: orbit %.0f x %.0f km, inclination %.2f deg (dotted: separation, stage-2 ignition, cutoff)" % (
		float(kv["perigee_km"]), float(kv["apogee_km"]), float(kv["incl_deg"])), x=0.01, ha="left", color=INK, fontsize=11)
	fig.tight_layout()
	path = os.path.join(out, "overview.png")
	fig.savefig(path, dpi=110)
	print(path)


if __name__ == "__main__":
	main()
