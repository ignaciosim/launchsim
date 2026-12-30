#!/usr/bin/env python3
"""Step 22: why the waverider's entry control limits its ailerons. One bank reversal at hypersonic speed, flown four
ways from the same state of the nominal entry (6-DOF JSBSim, the entry flight software in the loop):

  A  nominal: reversal at 5 deg/s; ailerons limited to what the yaw jets can cancel of their adverse yaw
  B  ailerons alone: no jets at all, no limit (the lateral-control departure parameter is negative here)
  C  fast reversal (15 deg/s), ailerons unlimited, yaw jets on
  D  fast reversal (15 deg/s) with the limit

Result (README 26.5): B departs within 15 s (the bank runs the wrong way: adverse yaw). C and D fly alike: with the
jets on, the allocation puts little on the ailerons (under 4 deg), so the limit hardly binds; it is a guard, and
three times the reversal rate costs about twice the jet impulse.

  PYTHONPATH=.pylib python3 lv/wr_ent_reversal.py [--run results/wr_ent_campaign/nominal/wr_entry.csv] [--v 5000]
                                                  [--fig docs/wr_entry_reversal.png]
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sp_entry as SPE  # noqa: E402
import wr_ent  # noqa: E402
import wr_vehicle as V  # noqa: E402
from wrfsw import ENTRY_MODES  # noqa: E402

FT = SPE.FT
CASES = [("A  nominal (5 deg/s, ailerons limited)", {}),
         ("B  ailerons alone (no jets, no limit)", dict(f_ay=-1.0, jets=False)),
         ("C  15 deg/s, ailerons unlimited", dict(f_ay=-1.0, sigdot_max=math.radians(15.0))),
         ("D  15 deg/s, ailerons limited", dict(sigdot_max=math.radians(15.0)))]


def attitude(chi, gam, alpha, sigma):
	"""Euler angles (NED, 3-2-1) of a body at angle of attack alpha, banked sigma about the velocity vector (course
	chi, flight path gam), no sideslip"""
	def rx(a):
		c, s = math.cos(a), math.sin(a)
		return np.array([[1, 0, 0], [0, c, s], [0, -s, c]])

	def ry(a):
		c, s = math.cos(a), math.sin(a)
		return np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])

	def rz(a):
		c, s = math.cos(a), math.sin(a)
		return np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
	C = ry(alpha) @ rx(sigma) @ ry(gam) @ rz(chi)       # NED to body
	return math.atan2(C[1, 2], C[2, 2]), -math.asin(C[0, 2]), math.atan2(C[0, 1], C[0, 0])


def initial(row, sigma):
	v, g, chi, a = row["v"], math.radians(row["gam"]), math.radians(row["chi"]), math.radians(row["alpha"])
	ph, th, ps = attitude(chi, g, a, sigma)
	vn = v * np.array([math.cos(g) * math.cos(chi), math.cos(g) * math.sin(chi), -math.sin(g)])
	cph, sph, cth, sth, cps, sps = math.cos(ph), math.sin(ph), math.cos(th), math.sin(th), math.cos(ps), math.sin(ps)
	C = np.array([[cth * cps, sph * sth * cps - cph * sps, cph * sth * cps + sph * sps],
	              [cth * sps, sph * sth * sps + cph * cps, cph * sth * sps - sph * cps],
	              [-sth, sph * cth, cph * cth]])
	u, vv, w = C.T @ vn
	return {"ic/lat-geod-deg": row["lat"], "ic/long-gc-deg": row["lon"], "ic/h-sl-ft": row["h"] / FT, "ic/terrain-elevation-ft": 0.0,
	        "ic/psi-true-deg": math.degrees(ps), "ic/theta-deg": math.degrees(th), "ic/phi-deg": math.degrees(ph),
	        "ic/u-fps": u / FT, "ic/v-fps": vv / FT, "ic/w-fps": w / FT}


def fly(row, kw, t_end=60.0, T=None):
	kw = dict(kw)
	jets = kw.pop("jets", True)
	efs = wr_ent.entry_software(T, dict(kw, d_pre=0.0, hdot_pre=-1e9))
	if not jets:
		for g in range(6):
			efs.p.grp[g][:] = [-1, -1, -1, -1]
	sig0 = math.radians(row["sigma"])
	f = wr_ent.entry_plant(efs, initial(row, -sig0))     # banked the other way: guidance reverses at once
	f["fcs/ell-pos-deg"] = f["fcs/elr-pos-deg"] = float(np.interp(row["v"], list(efs.p.v_tab), list(efs.p.de_trim)))
	res, A = wr_ent.fly_entry(f, efs, t_end, quiet=True)
	C = {n: A[:, k] for k, n in enumerate(wr_ent.COLS)}
	return res, C


def figure(runs, path, v0):
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	INK, INK2, STRUCT = "#191919", "#666666", "#b8b8b8"
	cols = ["#191919", "#c0392b", "#f47230", "#257de0"]
	fig, axs = plt.subplots(2, 2, figsize=(14, 9), dpi=100)
	for (name, res, C), c in zip(runs, cols):
		t = C["t"]
		axs[0, 0].plot(t, C["sigma"], color=c, lw=2, label=name)
		axs[0, 1].plot(t, C["beta"], color=c, lw=2)
		axs[1, 0].plot(t, C["da"], color=c, lw=2)
		axs[1, 0].plot(t, C["da_lim"], color=c, lw=0.8, ls="--")
		axs[1, 0].plot(t, -C["da_lim"], color=c, lw=0.8, ls="--")
		axs[1, 1].plot(t, C["jet_imp"] - C["jet_imp"][0], color=c, lw=2)
	axs[0, 0].plot(runs[0][2]["t"], runs[0][2]["sigma_cmd"], color=STRUCT, lw=1, ls=":", label="bank command (A)")
	axs[0, 0].set_ylabel("bank about the velocity vector [deg]", fontsize=9, color=INK2)
	axs[0, 0].set_title("The reversal at %.0f m/s (Mach %.0f)" % (v0, runs[0][2]["mach"][0]), fontsize=10.5, color=INK, loc="left")
	axs[0, 0].legend(frameon=False, fontsize=8.5)
	axs[0, 1].set_ylabel("sideslip [deg]", fontsize=9, color=INK2)
	axs[0, 1].set_title("Sideslip: the aileron's adverse yaw, uncancelled, departs (B)", fontsize=10.5, color=INK, loc="left")
	axs[1, 0].set_ylabel("aileron (differential elevon) [deg]; dashed: its yaw-jet limit", fontsize=9, color=INK2)
	axs[1, 0].set_title("Aileron against the limit the yaw jets set", fontsize=10.5, color=INK, loc="left")
	axs[1, 1].set_ylabel("jet impulse since the start [N s]", fontsize=9, color=INK2)
	axs[1, 1].set_title("The price: jet impulse (C and D coincide)", fontsize=10.5, color=INK, loc="left")
	for a in axs.flat:
		a.set_xlabel("time [s]", fontsize=9, color=INK2)
		a.tick_params(colors=INK2, labelsize=9)
		for s in ("top", "right"):
			a.spines[s].set_visible(False)
		a.grid(color="#eeeeee", lw=0.6)
	fig.tight_layout()
	fig.savefig(path, dpi=100, bbox_inches="tight")
	plt.close(fig)


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--run", default="results/wr_ent_campaign/nominal/wr_entry.csv")
	ap.add_argument("--v", type=float, default=5000.0)
	ap.add_argument("--fig", default=None)
	a = ap.parse_args()
	R = np.genfromtxt(a.run, delimiter=",", names=True)
	k = int(np.argmin(np.abs(R["v"] - a.v) + 1e6 * ((R["h"] > 100e3) | (R["mode"] < ENTRY_MODES.index("GLIDE")))))
	row = {n: float(R[n][k]) for n in R.dtype.names}
	print("from the nominal entry at T+%.0f s: V %.0f m/s, h %.1f km, alpha %.1f, bank %.0f deg, qbar %.0f Pa" % (row["t"], row["v"], row["h"] / 1e3,
	                                                                                                       row["alpha"], row["sigma"], row["qbar"]))
	T = V.build_tables(False)
	runs = []
	for name, kw in CASES:
		res, C = fly(row, kw, T=T)
		ev = res["events"]
		late = np.abs(((C["sigma"] - C["sigma_cmd"] + 180) % 360 - 180)[C["t"] > 30])
		print("%-42s bank error max after 30 s %5.1f deg  sideslip max %5.1f deg  |aileron| max %4.1f deg  jets %4.0f N s  (%.0f s flown)%s" % (
			name, late.max() if len(late) else float("nan"), np.abs(C["beta"]).max(), np.abs(C["da"]).max(),
			C["jet_imp"][-1] - C["jet_imp"][0], C["t"][-1] - C["t"][0], ("  " + ", ".join("%s T+%.0f" % (k_, v_) for k_, v_ in ev.items() if k_ in ("LOST CONTROL", "CRASH")))),
		      flush=True)
		runs.append((name, res, C))
	if a.fig:
		figure(runs, a.fig, row["v"])


if __name__ == "__main__":
	main()
