#!/usr/bin/env python3
"""Step 22 campaign: the waverider from the deorbit burn's entry interface to the stop on the runway (entry software
fsw/wr_ent.c, then the TAEM and landing software fsw/wr_alg.c), nominal plus plan variations (approach azimuth, burn)
and dispersions (entry-interface range, heading and burn errors, density, aerodynamics); a summary table and the
README figures.

  PYTHONPATH=.pylib python3 lv/wr_ent_campaign.py [--out results/wr_ent_campaign] [--figs docs] [--only 0,3] [--replot]

Each case's wr_entry.csv (entry interface to the TAEM interface) and wr_terminal.csv (TAEM to the stop) go under --out.
"""
import argparse
import csv
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wr_ent  # noqa: E402
import wr_vehicle as V  # noqa: E402
from wr_ent import COLS  # noqa: E402
from wrfsw import ENTRY_MODES  # noqa: E402

PLAN = "plan"   # the case flies the nominal plan's entry-interface range (a dispersion), not its own plan
CASES = [("nominal", {}),
         ("approach from the south (az 30)", dict(az_f=30.0)), ("approach from the west (az 100)", dict(az_f=100.0)),
         ("approach from the north-west (az 150)", dict(az_f=150.0)),
         ("deorbit burn 105 m/s", dict(dv=105.0)), ("deorbit burn 130 m/s", dict(dv=130.0)),
         ("entry 200 km long", dict(drange=200e3, plan=PLAN)), ("entry 200 km short", dict(drange=-200e3, plan=PLAN)),
         ("heading error +1 deg", dict(cross=1.0, plan=PLAN)), ("heading error -1 deg", dict(cross=-1.0, plan=PLAN)),
         ("burn 3 m/s under", dict(dv=112.0, plan=PLAN)), ("burn 3 m/s over", dict(dv=118.0, plan=PLAN)),
         ("density -15 %", dict(rho_k=0.85, plan=PLAN)), ("density +15 %", dict(rho_k=1.15, plan=PLAN)),
         ("axial force -10 %", dict(k_cx=0.9, plan=PLAN)), ("axial force +10 %", dict(k_cx=1.1, plan=PLAN)),
         ("normal force -10 %", dict(k_cz=0.9, plan=PLAN)), ("normal force +10 %", dict(k_cz=1.1, plan=PLAN)),
         ("pitching moment +0.002", dict(dcm=0.002, plan=PLAN)), ("pitching moment -0.002", dict(dcm=-0.002, plan=PLAN))]
SUMMARY = ["case", "ei_range_km", "ei_v", "ei_gam", "heat_wcm2", "qbar_kpa", "load_g", "beta_deg", "reversals", "jet_imp_ns", "if_mach",
           "if_h_km", "if_gam", "if_qbar_kpa", "if_range_km", "if_dpsi_deg", "taem_eerr_m", "mep", "ho_dy_m", "ho_dh_m", "ho_eas", "td_x",
           "td_sink", "stop_m", "ok"]


def summarize(name, r):
	pk, ti, T = r["peak"], r.get("taem_if", {}), r.get("terminal", {})
	h, d = T.get("handover", {}), T.get("td", {})
	ok = bool(d) and not r["events"].keys() & {"CRASH", "LOST CONTROL"} and "CRASH" not in T.get("events", {}) and \
		0.0 < T["rollout"]["x_stop"] < 2500.0 and not T.get("tail_strike") and not T.get("tip_strike")
	nan = float("nan")
	return [name, r["rng"] / 1e3, r["ei_v"], r["ei_gam"], pk["heat"] / 1e4, pk["qbar"] / 1e3, pk["nz"], pk["beta"], r["reversals"], r["jet_imp"],
	        ti.get("mach", nan), ti.get("h", nan) / 1e3, ti.get("gam", nan), ti.get("qbar", nan) / 1e3, ti.get("range", nan) / 1e3,
	        ti.get("dpsi", nan), T.get("taem", {}).get("e_err_max", nan), T.get("taem", {}).get("mep", False), h.get("y", nan),
	        h.get("h", nan) - h.get("h_ref", nan), h.get("veas", nan), d.get("x", nan), d.get("sink", nan),
	        T["rollout"]["x_stop"] if d else nan, ok]


def case_dir(out, name):
	return os.path.join(out, name.replace(" ", "_").replace("%", "pc").replace("/", "").replace("(", "").replace(")", ""))


def replot(out):
	"""the runs from a finished campaign's CSVs, without flying it again"""
	rows = list(csv.DictReader(open(os.path.join(out, "campaign.csv"))))
	runs = []
	for row in rows:
		dd = case_dir(out, row["case"])
		A = np.genfromtxt(os.path.join(dd, "wr_entry.csv"), delimiter=",", skip_header=1)
		tp = os.path.join(dd, "wr_terminal.csv")
		L = np.genfromtxt(tp, delimiter=",", skip_header=1) if os.path.exists(tp) else None
		C = {n: A[:, k] for k, n in enumerate(COLS)}
		ev = {}
		for m, nm in enumerate(ENTRY_MODES):
			k = np.where(C["mode"] == m)[0]
			if len(k):
				ev[nm] = float(C["t"][k[0]])
		vals = [row["case"]] + [float(row[k]) if k != "mep" else row[k] == "True" for k in SUMMARY[1:-1]] + [row["ok"] == "True"]
		runs.append((row["case"], {"events": ev, "rng": float(row["ei_range_km"]) * 1e3, "terminal_rows": L}, A, vals))
	return runs


def figures(runs, figs):
	import wr_ent_figs
	wr_ent_figs.all_figures(runs, figs)


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--out", default="results/wr_ent_campaign")
	ap.add_argument("--figs", default="docs")
	ap.add_argument("--only", default=None, help="comma-separated case indices")
	ap.add_argument("--replot", action="store_true", help="only redraw the figures from the CSVs of a finished campaign")
	a = ap.parse_args()
	if a.replot:
		figures(replot(a.out), a.figs)
		return
	os.makedirs(a.out, exist_ok=True)
	T = V.build_tables(False)
	plan = wr_ent.plan_range(T=T)
	print("nominal plan: entry interface %.0f km before the TAEM interface" % (plan / 1e3), flush=True)
	runs = []
	sel = None if a.only is None else {int(x) for x in a.only.split(",")}
	for i, (name, kw) in enumerate(CASES):
		if sel is not None and i not in sel:
			continue
		kw = dict(kw)
		rng = plan if (kw.pop("plan", None) == PLAN or not kw) else None
		t0 = time.time()
		r, A = wr_ent.run(case_dir(a.out, name), rng=rng, quiet=True, T=T, **kw)
		row = summarize(name, r)
		runs.append((name, r, A, row))
		S = SUMMARY.index
		print("%-38s EI %6.0f km  heat %3.0f  qbar %4.1f  load %.2f  beta %.1f  rev %d  jets %4.0f N s | IF h %4.1f q %3.1f range %+6.1f km "
		      "dpsi %+4.0f | TAEM e %4.0f%s | HO dh %+4.0f | TD x %4.0f sink %.2f stop %5.0f  %s  (%.0f s)"
		      % (name, row[S("ei_range_km")], row[S("heat_wcm2")], row[S("qbar_kpa")], row[S("load_g")], row[S("beta_deg")], row[S("reversals")],
		         row[S("jet_imp_ns")], row[S("if_h_km")], row[S("if_qbar_kpa")], row[S("if_range_km")], row[S("if_dpsi_deg")],
		         row[S("taem_eerr_m")], " MEP" if row[S("mep")] else "", row[S("ho_dh_m")], row[S("td_x")], row[S("td_sink")], row[S("stop_m")],
		         "ok" if row[-1] else "FAIL", time.time() - t0), flush=True)
	with open(os.path.join(a.out, "campaign.csv"), "w", newline="") as fh:
		w = csv.writer(fh)
		w.writerow(SUMMARY)
		for *_, row in runs:
			w.writerow([("%.4g" % x) if isinstance(x, float) else x for x in row])
	if sel is None and os.path.exists(os.path.join(os.path.dirname(os.path.abspath(__file__)), "wr_ent_figs.py")):
		figures(runs, a.figs)
	print("%d/%d cases land" % (sum(1 for *_, row in runs if row[-1]), len(runs)))


if __name__ == "__main__":
	main()
