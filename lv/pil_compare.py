#!/usr/bin/env python3
"""How far the LEON3 run (PIL) drifts from the in-process run (MIL): the position difference over the return, and
when each kind of output first differs (README 19.4).

  python3 lv/pil_compare.py [--mil results/cfs_ref] [--pil results/cfs_pil] [--out docs/pil_divergence.png]
"""
import argparse
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

INK, INK2, STRUCT, BLUE = "#191919", "#666666", "#b8b8b8", "#257de0"


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--mil", default="results/cfs_ref")
	ap.add_argument("--pil", default="results/cfs_pil")
	ap.add_argument("--out", default="docs/pil_divergence.png")
	a = ap.parse_args()
	cols = open(os.path.join(a.mil, "mission.csv")).readline().strip().split(",")
	A = np.genfromtxt(os.path.join(a.mil, "mission.csv"), delimiter=",", skip_header=1)
	B = np.genfromtxt(os.path.join(a.pil, "mission.csv"), delimiter=",", skip_header=1)
	n = min(len(A), len(B))
	A, B, C = A[:n], B[:n], cols.index
	lat = np.radians(A[:, C("lat")])
	d = np.sqrt((6371e3 * np.radians(A[:, C("lat")] - B[:, C("lat")])) ** 2
	            + (6371e3 * np.cos(lat) * np.radians(A[:, C("lon")] - B[:, C("lon")])) ** 2 + (A[:, C("h")] - B[:, C("h")]) ** 2)
	t = A[:, 0]
	first = {}
	for c, nm in (("tau_x", "jet moment demand"), ("jet_imp", "jet impulse"), ("h", "trajectory"), ("jets_on", "jet firing pattern"),
	              ("sigma_cmd", "bank command"), ("reversals", "bank reversal")):
		k = np.where(A[:, C(c)] != B[:, C(c)])[0]
		if len(k):
			first[nm] = t[k[0]]
	fig, ax = plt.subplots(figsize=(11, 4.6), dpi=100)
	ok = d > 0
	ax.semilogy(t[ok] / 60, d[ok], color=BLUE, lw=2)
	ax.set_ylim(1e-9, 1e4)
	ax.set_xlim(0, t[-1] / 60)
	for nm, tx in first.items():
		ax.axvline(tx / 60, color=STRUCT, lw=0.8)
		ax.text(tx / 60 + 0.4, 2e3, "%s\n%.0f s" % (nm, tx), fontsize=8, color=INK2, va="top", rotation=90)
	ev = {"burn": t[np.argmax(A[:, C("mode")] == 1)], "entry interface": t[np.argmax(A[:, C("h")] < 120e3)],
	      "TAEM interface": t[-1]}
	for nm, tx in ev.items():
		ax.annotate(nm, (tx / 60, 1e-9), xytext=(0, 6), textcoords="offset points", fontsize=8.5, color=INK, ha="center")
	ax.set_xlabel("time from the start of the 6-DOF simulation [min]", fontsize=9, color=INK2)
	ax.set_ylabel("position difference, LEON3 − x86 [m]", fontsize=9, color=INK2)
	ax.set_title("The same flight software on the emulated LEON3 and on x86: when the runs part, and by how much", fontsize=11,
	             color=INK, loc="left")
	ax.tick_params(colors=INK2, labelsize=9)
	for s in ("top", "right"):
		ax.spines[s].set_visible(False)
	for s in ("left", "bottom"):
		ax.spines[s].set_color(STRUCT)
	ax.grid(color="#eeeeee", lw=0.6)
	fig.savefig(a.out, dpi=100, bbox_inches="tight")
	print("first differences:", ", ".join("%s %.0f s" % kv for kv in first.items()), "; at the TAEM interface %.0f m" % d[-1])


if __name__ == "__main__":
	main()
