#!/usr/bin/env python3
"""The execution budget of the spaceplane flight software (README 19.7), from the flight computer's own clock as
logged per cycle by sp_mission.py --cfs / --pil (timing.csv: SE_Step alone, and the whole frame from the sensor
packet received to the commands sent).

On the emulated LEON3 the clock is Renode's virtual time, which advances with the executed instructions at the
CPU's nominal 100 MIPS: 1 us = 100 instructions. A real LEON3 takes more than one cycle per instruction (loads,
branches, floating point, cache misses), so times on a board are bracketed with 1 to 2 cycles per instruction at
50 to 100 MHz.

  python3 lv/pil_budget.py [--pil results/cfs_pil_ob] [--sil results/cfs_sil_ob] [--out docs/pil_budget.png]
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
from spfsw import ENTRY_LIB_MODES  # noqa: E402

INK, INK2, STRUCT, BLUE, ORANGE = "#191919", "#666666", "#b8b8b8", "#257de0", "#f47230"
MIPS, FRAME_US = 100.0, 1e6 / 60.0


def load(run):
	T = np.genfromtxt(os.path.join(run, "timing.csv"), delimiter=",", names=True)
	plan = json.load(open(os.path.join(run, "plan.json")))
	return T, (plan.get("onboard") or {}).get("fsw_us")


def guidance_cycles(T):
	"""the cycles in which the 1 Hz guidance ran. It runs every 60th cycle counted from when its mode began (not on
	whole seconds), so within each stretch of one mode (PRE and later) the guidance cycles are the phase, modulo 60,
	whose cycles cost the most on average"""
	m, x = T["mode"].astype(int), T["gnc_us"]
	g = np.zeros(len(m), bool)
	edges = np.r_[0, np.where(np.diff(m) != 0)[0] + 1, len(m)]
	for i0, i1 in zip(edges[:-1], edges[1:]):
		if not (ENTRY_LIB_MODES.index("PRE") <= m[i0] < ENTRY_LIB_MODES.index("DONE")) or i1 - i0 < 120:
			continue
		seg = x[i0:i1]
		ph = int(np.argmax([seg[k::60].mean() for k in range(60)]))
		g[i0 + ph:i1:60] = True
	return g


def stats(x):
	return np.median(x), np.percentile(x, 99), np.max(x)


def table(T, label, instr):
	g = guidance_cycles(T)
	print("\n%s (%s)" % (label, "instructions = us x 100" if instr else "microseconds of the host"))
	print("%-34s %8s %10s %10s %10s" % ("", "cycles", "median", "99 %", "largest"))
	k = 100.0 if instr else 1.0
	rows = []
	for nm in ENTRY_LIB_MODES:
		sel = (T["mode"] == ENTRY_LIB_MODES.index(nm)) & ~g
		if sel.sum():
			rows.append(("SE_Step, %s (control only)" % nm, T["gnc_us"][sel]))
	rows.append(("SE_Step, guidance cycles (1 Hz)", T["gnc_us"][g]))
	rows.append(("whole frame, all cycles", T["frame_us"]))
	rows.append(("whole frame, guidance cycles", T["frame_us"][g]))
	for nm, x in rows:
		md, p99, mx = stats(x)
		print("%-34s %8d %10.0f %10.0f %10.0f" % (nm, len(x), md * k, p99 * k, mx * k))
	return rows


def figure(T, plan_us, path):
	g = guidance_cycles(T)
	fig, ax = plt.subplots(figsize=(11, 4.8), dpi=100)
	t = T["t_s"] / 60
	ax.semilogy(t[g], T["gnc_us"][g] * MIPS, ".", color=ORANGE, ms=2, rasterized=True)
	ax.semilogy(t[~g], T["gnc_us"][~g] * MIPS, ",", color=BLUE, alpha=0.6, rasterized=True)
	for x, y, txt in ((3, 8.5e3 / 1.9, "every cycle: navigation, attitude control, jets, ~9 000"),
	                  (3, 1.75e4 * 1.25, "the same, with RTEMS's 100 Hz clock interrupt inside (~0.9 % of cycles)"),
	                  (3, 6.2e5, "glide guidance, once a second (orange, right): the range-factor search,\n30 bisection steps x a 41-point range prediction, ~1 000 000")):
		ax.text(x, y, txt, fontsize=8, color=INK2)
	ax.semilogy([], [], "o", color=BLUE, ms=4, label="SE_Step, control cycles (60 Hz)")
	ax.semilogy([], [], "o", color=ORANGE, ms=4, label="SE_Step, guidance cycles (1 Hz)")
	for ips, ls, nm in ((MIPS * 1e6, "-", "a whole 60 Hz frame at 100 MIPS (1 cycle per instruction, 100 MHz)"),
	                    (50e6 / 2, "--", "a whole 60 Hz frame at 25 MIPS (2 cycles per instruction, 50 MHz)")):
		y = FRAME_US * 1e-6 * ips
		ax.axhline(y, color=INK2, lw=0.9, ls=ls)
		ax.text(t[-1], y * 1.15, nm, fontsize=8, color=INK2, ha="right")
	ax.set_xlim(0, t[-1])
	ax.set_ylim(1e3, 1e7)
	ax.set_xlabel("time from the start of the 6-DOF simulation [min]", fontsize=9, color=INK2)
	ax.set_ylabel("instructions per cycle (LEON3)", fontsize=9, color=INK2)
	ttl = "What one flight-software cycle costs on the LEON3"
	if plan_us:
		ttl += "; the deorbit planner, once: %.1f million instructions" % (plan_us * MIPS / 1e6)
	ax.set_title(ttl, fontsize=11, color=INK, loc="left")
	ax.legend(frameon=False, fontsize=8.5, loc="upper left")
	ax.tick_params(colors=INK2, labelsize=9)
	for s in ("top", "right"):
		ax.spines[s].set_visible(False)
	for s in ("left", "bottom"):
		ax.spines[s].set_color(STRUCT)
	ax.grid(color="#eeeeee", lw=0.6)
	fig.savefig(path, dpi=100, bbox_inches="tight")


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--pil", default="results/cfs_pil_ob")
	ap.add_argument("--sil", default="results/cfs_sil_ob")
	ap.add_argument("--out", default="docs/pil_budget.png")
	a = ap.parse_args()
	T, plan_us = load(a.pil)
	table(T, "LEON3 (PIL)", True)
	g = guidance_cycles(T)
	worst = max(np.max(T["frame_us"][1:]), np.max(T["gnc_us"]))
	print("\nthe deorbit planner on the LEON3: %.0f us = %.1f million instructions" % (plan_us, plan_us * MIPS / 1e6) if plan_us else "")
	for mhz, cpi in ((100, 1), (50, 2)):
		f = MIPS / (mhz / cpi)                     # board time per emulated microsecond
		print("on a %d MHz LEON3 at %d cycles per instruction: median frame %.2f ms, worst frame %.1f ms (of 16.7), guidance frame "
		      "median %.1f ms, planner %.1f s" % (mhz, cpi, np.median(T["frame_us"]) * f / 1e3, worst * f / 1e3,
		                                         np.median(T["frame_us"][g]) * f / 1e3, (plan_us or 0) * f / 1e6))
	if os.path.exists(os.path.join(a.sil, "timing.csv")):
		S, sp = load(a.sil)
		table(S, "x86 (SIL), for comparison", False)
		if sp:
			print("the deorbit planner on x86: %.0f us" % sp)
	figure(T, plan_us, a.out)


if __name__ == "__main__":
	main()
