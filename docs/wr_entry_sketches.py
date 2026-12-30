#!/usr/bin/env python3
"""Figures for README chapter 26 (the waverider's entry, step 22): its avionics.

  python3 docs/wr_entry_sketches.py [--run results/wr_ent]

wr_avionics_phases.png   which sensors, links and effectors work from orbit to the stop, on the nominal flight's own
                         timeline (lv/wr_ent.py --out results/wr_ent): heating and dynamic pressure from the logs, the
                         surfaces' blend weights from the flight software, every jet firing as a tick
wr_avionics_layout.png   where the units go in a body 14 cm deep at the avionics bay: side view, plan view and the
                         depth along the length, with the thermal-protection zones on the skin
"""
import argparse
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(ROOT, "lv"))
sys.path.insert(0, HERE)
import wr_vehicle as V  # noqa: E402
import spaceplane_sketches as ss  # noqa: E402

BLUE, ORANGE, AQUA, RED = ss.BLUE, ss.ORANGE, ss.AQUA, ss.RED
INK, INK2, STRUCT = ss.INK, ss.INK2, ss.STRUCT
HOT, WARM, COOL = ss.HOT, ss.WARM, ss.COOL
PURPLE = "#8e5bb5"


# ------------------------------------------------------------------------------------------------ phases
def _load(run):
	E = np.genfromtxt(os.path.join(run, "wr_entry.csv"), delimiter=",", names=True)
	L = np.genfromtxt(os.path.join(run, "wr_terminal.csv"), delimiter=",", names=True)
	return E, L


def chart_avionics_phases(path, run):
	E, L = _load(run)
	te, tl = E["t"], L["t"] + E["t"][-1]                  # one clock: seconds from the entry interface
	at = lambda c, v: float(te[np.argmax(c < v)])
	T = {"EI": 0.0, "peak": float(te[np.argmax(E["heat"])]), "M20": at(E["mach"], 20), "M10": at(E["mach"], 10),
	     "M5": at(E["mach"], 5), "TAEM": float(te[-1]), "M1": float(tl[np.argmax(L["mach"] < 1.0)]),
	     "OGS": float(tl[np.argmax(L["mode"] >= 2)]), "td": float(tl[np.argmax(L["wow_main"] > 0)]), "stop": float(tl[-1])}
	# the schematic axis: equal room per phase, the time inside each phase linear
	keys = ["EI", "peak", "M20", "M10", "M5", "TAEM", "M1", "OGS", "td", "stop"]
	XP = {"orbit": 0.0, "deorbit": 0.7, "EI": 1.4, "peak": 2.0, "M20": 3.0, "M10": 3.8, "M5": 4.6, "TAEM": 5.3, "M1": 6.0,
	      "OGS": 6.7, "td": 7.5, "stop": 7.9}
	X = lambda t: np.interp(t, [T[k] for k in keys], [XP[k] for k in keys])
	xmax = 8.05
	fig = plt.figure(figsize=(16, 11.5), dpi=105)
	# the environment, from the logs
	ah = fig.add_axes([0.22, 0.885, 0.76, 0.075])
	aq = fig.add_axes([0.22, 0.80, 0.76, 0.075])
	xe, xl = X(te), X(tl)
	ah.fill_between(xe, 0, E["heat"] / 1e4, color=HOT, alpha=0.25, lw=0)
	ah.plot(xe, E["heat"] / 1e4, color=HOT, lw=1.8)
	hmax = E["heat"].max() / 1e4
	ah.text(XP["M10"] + 0.06, hmax * 0.45, "nose heat flux (40 mm radius), peak %.0f W/cm2" % hmax, fontsize=8.8, color=INK)
	ah.set_ylim(0, hmax * 1.25)
	qall = np.r_[E["qbar"], L["qbar"]] / 1e3
	aq.fill_between(np.r_[xe, xl], 0, qall, color=BLUE, alpha=0.18, lw=0)
	aq.plot(np.r_[xe, xl], qall, color=BLUE, lw=1.8)
	aq.text(XP["M20"] + 0.06, qall.max() * 0.8, "dynamic pressure, peak %.1f kPa (entry %.1f)" % (qall.max(), E["qbar"].max() / 1e3),
	        fontsize=8.8, color=INK)
	aq.set_ylim(0, qall.max() * 1.3)
	# the blackout: ASSUMED as for the spaceplane, below 90 km while faster than ~5 km/s (not modelled)
	b0, b1 = at(E["h"], 90e3), at(E["v"], 5000.0)
	ah.axvspan(X(b0), X(b1), color=INK2, alpha=0.10, lw=0)
	ah.text(0.5 * (X(b0) + X(b1)), hmax * 1.05, "radio blackout, assumed (below 90 km, faster than ~5 km/s): %.0f min" % ((b1 - b0) / 60),
	        ha="center", fontsize=8.8, color=INK)
	for a in (ah, aq):
		a.set_xlim(-0.1, xmax), a.set_yticks([]), a.set_xticks([])
		for s_ in ("top", "right", "left"):
			a.spines[s_].set_visible(False)
		a.spines["bottom"].set_color(STRUCT)
	ah.text(-0.01, 0.4, "heating", transform=ah.transAxes, ha="right", fontsize=9, color=INK2)
	aq.text(-0.01, 0.4, "dynamic\npressure", transform=aq.transAxes, ha="right", fontsize=9, color=INK2)
	# blends from the flight software's log: where the surfaces take over from the jets
	wp1 = float(te[np.argmax(E["w_pitch"] > 0.99)])
	wp0 = float(te[np.argmax(E["w_pitch"] > 0.01)])
	wy0, wy1 = float(te[np.argmax(E["w_yaw"] > 0.01)]), float(te[np.argmax(E["w_yaw"] > 0.99)])
	sb0 = float(te[np.argmax(E["rul"] - E["rur"] > 1.0)])
	gear = float(tl[np.argmax(L["gear"] > 0.5)])
	jet_t = te[E["jets_on"] > 0]
	ax = fig.add_axes([0.22, 0.07, 0.76, 0.72])
	ax.set_xlim(-0.1, xmax)
	A, S = "aqua", "shadow"
	rows = [
		("Sensors", None),
		("3 x IMU (gyros + accelerometers)", [(0, xmax - 0.15, BLUE, "")], "navigation coasts on it; the entry also reads qbar from its drag"),
		("2 x star tracker (upper surface)", [(0, XP["EI"] - 0.1, BLUE, "")], "shutters close before entry"),
		("satellite navigation", [(0, xmax - 0.15, None, "not fitted in launchsim (a decision for later)")], ""),
		("flush air data (lower forebody)", [(XP["M5"], XP["td"], BLUE, "")], "alpha, beta, qbar from ports behind the nose"),
		("landing aid (angle + range)", [(XP["M1"] - 0.3, xmax - 0.15, BLUE, "")], "~30 km range"),
		("2 x radar altimeter", [(XP["OGS"] + 0.45, XP["td"], BLUE, "")], "below ~1.5 km"),
		("wheel speed, weight on wheels", [(XP["td"], xmax - 0.15, BLUE, "")], ""),
		("Radio", None),
		("S-band telemetry + command", [(0, X(b0), INK2, ""), (X(b0), X(b1), "gap", "blackout: autonomous, data recorded"),
		                                (X(b1), xmax - 0.15, INK2, "")], ""),
		("Effectors", None),
		("orbital engine (150 N)", [(0, XP["deorbit"] + 0.3, AQUA, "")], "circularise, deorbit"),
		("RCS jets: pitch", [(0, X(wp1), A, "")], "faded out by qbar ~0.7 kPa"),
		("RCS jets: roll", [(0, XP["TAEM"], A, "")], "the rest of the roll the ailerons may not take (yaw!)"),
		("RCS jets: yaw", [(0, X(wy1), A, "")], "until the rudders come out of the shadow"),
		("jet firings (nominal flight)", [], ""),
		("elevons: pitch", [(X(wp0), xmax - 0.15, A, "")], "about a trim schedule, from qbar ~0.3 kPa"),
		("elevons: roll (ailerons)", [(X(wp0), xmax - 0.15, A, "limited by the yaw they make")], ""),
		("body flap", [(XP["EI"], XP["TAEM"], A, "fixed at -20 deg: trims, leaves the elevons their travel"), (XP["TAEM"], xmax - 0.15, A, "")], ""),
		("rudders", [(XP["EI"], X(wy0), S, "in the body's shadow at alpha 26 deg"), (X(wy0), xmax - 0.15, A, "")], ""),
		("speedbrake (rudders split)", [(X(sb0), xmax - 0.15, A, "")], "energy, then the approach"),
		("gear, brakes, nose-wheel steering", [(X(gear) - 0.1, xmax - 0.15, A, "")], ""),
		("Failure tolerance", None),
		("", [(0, 1.0, "#cfe0f3", "fail-safe"),
		      (1.0, xmax - 0.15, "#f6d2c2", "fail-operational from the deorbit burn: no safe state until the vehicle stops")], ""),
	]
	y = 0
	ylab = []
	for r in rows:
		if r[1] is None:
			y -= 0.35
			ax.annotate(r[0], (0, y), xytext=(-0.29, y), textcoords=("axes fraction", "data"), fontsize=10, weight="bold",
			            color=INK, va="center")
			y -= 0.75
			continue
		name, bars, note = r
		if name.startswith("jet firings"):
			ax.vlines(X(jet_t), y - 0.25, y + 0.25, color=AQUA, lw=0.6)
			ax.text(X(jet_t.max()) + 0.08, y, "%d firing samples; %.0f N s in all (%.2f kg of hydrazine)" %
			        (len(jet_t), E["jet_imp"][-1], E["jet_imp"][-1] / (220 * 9.80665)), fontsize=8.4, color=INK2, va="center")
		for x0, x1, col, txt in bars:
			if col is None:
				ax.barh(y, x1 - x0, left=x0, height=0.5, color="white", edgecolor=STRUCT, ls="--", lw=1)
			elif col == "gap":
				ax.barh(y, x1 - x0, left=x0, height=0.5, color="white", edgecolor=INK2, hatch="///", lw=0.6)
			elif col == S:
				ax.barh(y, x1 - x0, left=x0, height=0.5, color="white", edgecolor=AQUA, hatch="xx", lw=0.6)
			else:
				c = AQUA if col == A else col
				ax.barh(y, x1 - x0, left=x0, height=0.5 if name else 0.7, color=c, edgecolor="white", lw=1)
			if txt:
				ax.text(x0 + 0.08, y, txt, fontsize=8.4, color=INK, va="center",
				        bbox=dict(fc="white", ec="none", pad=0.6) if col in ("gap", S, None) else None)
		if note and bars:
			end = max(b[1] for b in bars)
			if end < 7.0:
				ax.text(end + 0.08, y, note, fontsize=8.4, color=INK2, va="center")
			else:
				start = min(b[0] for b in bars)
				if start < 1.0:              # a full-length bar: the note on it
					ax.text(start + 0.1, y, note, fontsize=8.4, color=INK, va="center", bbox=dict(fc="white", ec="none", pad=0.6))
				else:
					ax.text(start - 0.08, y, note, fontsize=8.4, color=INK2, va="center", ha="right")
		ylab.append((y, name))
		y -= 1
	ax.set_yticks([v for v, _ in ylab])
	ax.set_yticklabels([n for _, n in ylab], fontsize=9.2, color=INK)
	ax.set_ylim(y + 0.3, 0.2)
	ax.tick_params(axis="y", length=0)
	ev = [("orbit", "orbit"), ("deorbit", "deorbit\nburn"), ("EI", "entry\n120 km"),
	      ("peak", "peak heat\n%.0f km" % (E["h"][np.argmax(E["heat"])] / 1e3)),
	      ("M20", "M 20\n%.0f km" % (np.interp(T["M20"], te, E["h"]) / 1e3)), ("M10", "M 10\n%.0f km" % (np.interp(T["M10"], te, E["h"]) / 1e3)),
	      ("M5", "M 5\n%.0f km" % (np.interp(T["M5"], te, E["h"]) / 1e3)), ("TAEM", "M 2.5\nTAEM"), ("M1", "M 1"),
	      ("OGS", "approach\n3 km"), ("td", "touch-\ndown"), ("stop", "stop")]
	ax.set_xticks([XP[k] for k, _ in ev])
	ax.set_xticklabels([t for _, t in ev], fontsize=8.6, color=INK)
	for k, _ in ev:
		for a in (ax, ah, aq):
			a.axvline(XP[k], color=STRUCT, lw=0.6, zorder=0)
	# the time each phase lasts, under the axis
	for a_, b_ in zip(keys[:-1], keys[1:]):
		d = T[b_] - T[a_]
		ax.text(0.5 * (XP[a_] + XP[b_]), y - 0.95, ("%.0f min" % (d / 60)) if d >= 120 else ("%.0f s" % d), ha="center",
		        fontsize=8, color=INK2)
	for s_ in ("top", "right", "left"):
		ax.spines[s_].set_visible(False)
	ax.spines["bottom"].set_color(STRUCT)
	ax.text(0.0, -0.125, "The nominal flight (lv/wr_ent.py), on a schematic axis: equal room per phase, the time inside each linear "
	        "(the phase's length below its interval). Hatched: present but unusable. Dashed outline: not fitted.\n"
	        "The blends (where the surfaces take over from the jets) and the jet firings are the flight software's own, from the "
	        "log; the sensor rows are what such a vehicle carries; launchsim's waverider flies on the true state.",
	        transform=ax.transAxes, fontsize=8.6, color=INK2)
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


# ------------------------------------------------------------------------------------------------ layout
# a proposed arrangement inside the budget's items (lv/wr_vehicle.py MASS_ITEMS keeps the avionics as one 10 kg item at
# 0.85 m): name, x0, x1, y0, y1, z-from-the-upper-surface of the top, depth [m], colour, label side
UNITS = [
	("flight computers (2)", 0.60, 0.78, -0.07, 0.07, 0.012, 0.075, INK, "comp"),
	("IMUs (3)", 0.88, 1.00, -0.06, 0.06, 0.012, 0.085, BLUE, "sens"),
	("air-data transducers", 0.30, 0.42, -0.03, 0.03, 0.010, 0.030, BLUE, "sens"),
	("battery", 0.98, 1.14, -0.16, -0.07, 0.012, 0.11, ORANGE, "pow"),
	("power distribution", 1.15, 1.30, 0.07, 0.17, 0.012, 0.08, ORANGE, "pow"),
	("radio, recorder", 1.04, 1.16, 0.06, 0.16, 0.012, 0.08, PURPLE, "radio"),
	("payload", 1.30, 1.60, -0.13, 0.13, 0.015, 0.17, INK2, "pay"),
	("tanks (orbital engine, RCS)", 1.62, 1.92, -0.17, 0.17, 0.015, 0.22, RED, "prop"),
]
APERTURES = [  # name, x, y, side ("up"/"lo"), colour
	("star trackers (2)", 1.22, 0.06, "up", BLUE), ("", 1.22, -0.06, "up", BLUE),
	("S-band antenna (upper)", 1.42, 0.0, "up", PURPLE), ("S-band antenna (lower)", 2.30, 0.0, "lo", PURPLE),
	("air-data ports", 0.18, 0.0, "lo", BLUE), ("", 0.26, 0.0, "lo", BLUE), ("", 0.34, 0.0, "lo", BLUE),
	("landing-aid antenna", 0.55, 0.0, "lo", PURPLE),
	("radar altimeters (2)", 2.00, 0.12, "lo", BLUE), ("", 2.00, -0.12, "lo", BLUE),
]


def sketch_avionics_layout(path):
	j = V.WR.up.shape[0] // 2
	xs = V.WR.lo[j, :, 0]
	zu = V.WR.up[j, 0, 2]
	zl = V.WR.lo[j, :, 2]
	fig = plt.figure(figsize=(15, 11.2))
	# ---- side view, on the centreline: the skin coloured by its protection
	ax = fig.add_axes([0.05, 0.56, 0.90, 0.38])
	ax.fill(np.r_[xs, xs[::-1]], np.r_[np.full_like(xs, zu), zl[::-1]], color="#f4f4f2", lw=0)
	ax.plot(xs, np.full_like(xs, zu), color=COOL, lw=5, solid_capstyle="butt")
	ax.plot(xs, zl, color=WARM, lw=5, solid_capstyle="butt")
	ax.plot(xs[xs < 0.5], zl[xs < 0.5], color=HOT, lw=5, solid_capstyle="butt")
	ax.scatter([0.0], [zu], s=90, color=HOT, zorder=5)
	ax.plot([V.LENGTH, V.LENGTH], [zu, zl[-1]], color=INK2, lw=2)
	fixed, rud = V.fin_geometry(1)
	ax.fill([q[0] for q in fixed], [q[2] for q in fixed], color="#f2c4a8", lw=0, alpha=0.8)
	ax.fill([q[0] for q in rud], [q[2] for q in rud], color=AQUA, lw=0, alpha=0.8)
	for name, x0, x1, y0, y1, dz, d, col, _ in UNITS:
		zb = float(np.interp(0.5 * (x0 + x1), xs, zl))
		top = zu - dz
		dd = min(d, top - zb - 0.01)
		ax.add_patch(Rectangle((x0, top - dd), x1 - x0, dd, fc=col, ec="white", alpha=0.85, lw=0.8))
	lab_side = [("flight computers (2)", 0.69, 0.09), ("IMUs (3)", 0.94, 0.12), ("air-data transducers", 0.36, 0.17),
	            ("battery", 1.06, -0.24), ("radio, recorder", 1.10, 0.16), ("payload", 1.45, -0.27),
	            ("tanks (orbital engine, RCS)", 1.77, -0.33), ("power distribution", 1.22, 0.20)]
	for name, x, dy in lab_side:
		u = next(u for u in UNITS if u[0] == name)
		zc = zu - u[5] - 0.5 * min(u[6], zu - u[5] - float(np.interp(x, xs, zl)) - 0.01)
		ax.annotate(name, (x, zc), xytext=(x, zu + dy if dy > 0 else zc + dy), fontsize=8.3, color=INK, ha="center",
		            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.5))
	for name, x, y, side, col in APERTURES:
		if abs(y) > 0.07 and side == "lo" and name == "":
			continue
		z = zu if side == "up" else float(np.interp(x, xs, zl))
		ax.plot([x], [z], marker="^" if side == "up" else "v", ms=8, color=col, mec="white", zorder=6)
	for name, x, dx, dy in (("star trackers (2): windows, looking up", 1.22, -0.45, 0.31), ("S-band (upper)", 1.42, 0.0, 0.26),
	                        ("S-band (lower)", 2.30, 0.02, -0.20), ("air-data ports", 0.26, 0.0, -0.17), ("landing aid", 0.55, 0.02, -0.17),
	                        ("radar altimeters (2)", 2.00, -0.25, -0.24)):
		ap = next(a for a in APERTURES if a[1] == x)
		z = zu if ap[3] == "up" else float(np.interp(x, xs, zl))
		ax.annotate(name, (x, z), xytext=(x + dx, z + dy), fontsize=8.3, color=ap[4], ha="left",
		            arrowprops=dict(arrowstyle="-", color=ap[4], lw=0.5))
	others = [("ballast", 0.40, RED), ("nose gear", 0.85, INK), ("main gear", 2.10, INK), ("EMAs", 2.57, AQUA),
	          ("jets, orbital engine", 2.74, RED)]
	for name, x, col in others:
		z = float(np.interp(x, xs, zl))
		ax.plot([x], [0.5 * (zu + z)], "o", ms=6, color=col, alpha=0.7)
		ax.text(x, z - 0.035, name, fontsize=8, color=col, ha="center", va="top")
	ax.annotate("", (0.30, zu), xytext=(0.30, float(np.interp(0.30, xs, zl))), arrowprops=dict(arrowstyle="<->", color=INK2, lw=0.8))
	ax.text(0.30, zu + 0.025, "%.0f cm deep at 0.3 m" % (100 * V.thickness(0.30)), fontsize=8, color=INK2, ha="center")
	ax.annotate("", (0.80, zu), xytext=(0.80, float(np.interp(0.80, xs, zl))), arrowprops=dict(arrowstyle="<->", color=INK2, lw=0.8))
	ax.text(0.81, zu - 0.14, "%.0f cm deep at 0.8 m" % (100 * V.thickness(0.80)), fontsize=8, color=INK2)
	M, cg, I = V.mass_properties()
	ax.axvline(cg[0], color=INK, lw=0.8, ls="--")
	ax.text(cg[0] + 0.01, zu + 0.20, "CG", fontsize=8.3, color=INK)
	ax.set_aspect("equal"), ax.set_xlim(-0.08, 2.95), ax.set_ylim(zl[-1] - 0.12, zu + 0.36)
	ax.set_xlabel("x from the nose [m]", fontsize=9), ax.set_yticks([])
	ax.set_title("Side view on the centreline (vertical = horizontal scale). Skin: red nose cap and forebody ramp (hottest), "
	             "orange tiles, light upper blankets", fontsize=10, color=INK, loc="left")
	ss._style(ax)
	# ---- plan view
	a3 = fig.add_axes([0.05, 0.08, 0.55, 0.42])
	ny = V.WR.up.shape[0]
	a3.fill(np.r_[V.WR.xle, np.full(ny, V.LENGTH)], np.r_[V.WR.up[:, 0, 1], V.WR.up[::-1, 0, 1]], color="#f4f4f2", lw=0)
	a3.plot(V.WR.xle, V.WR.up[:, 0, 1], color=HOT, lw=3)
	for name, (y0, y1) in V.FLAPS.items():
		a3.fill([V.X_HINGE, V.LENGTH, V.LENGTH, V.X_HINGE], [y0, y0, y1, y1], color=AQUA, alpha=0.6, lw=0)
	for s_ in (1, -1):
		fixed, rud = V.fin_geometry(s_)
		a3.fill([q[0] for q in fixed], [q[1] for q in fixed], color="#f2c4a8", lw=0)
		a3.fill([q[0] for q in rud], [q[1] for q in rud], color=AQUA, lw=0)
	for name, x0, x1, y0, y1, dz, d, col, _ in UNITS:
		a3.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=col, ec="white", alpha=0.85, lw=0.8))
	for name, x, y, side, col in APERTURES:
		a3.plot([x], [y], marker="^" if side == "up" else "v", ms=7, color=col, mec="white", zorder=6)
	for name, pos, f in V.RCS_JETS:
		a3.plot([pos[0]], [pos[1]], "o", ms=3, color=RED)
	a3.text(2.68, 0.36, "jets\n(2 pods)", fontsize=8, color=RED, ha="center")
	a3.axvline(cg[0], color=INK, lw=0.8, ls="--")
	a3.set_aspect("equal"), a3.set_xlim(-0.08, 2.95), a3.set_ylim(-0.55, 0.55)
	a3.set_xlabel("x from the nose [m]", fontsize=9), a3.set_ylabel("y [m]", fontsize=9)
	a3.set_title("Plan view: units (boxes), apertures (triangles: up = upper surface, down = lower), surfaces (green)",
	             fontsize=10, color=INK, loc="left")
	ss._style(a3)
	# ---- legend and depth
	al = fig.add_axes([0.64, 0.30, 0.33, 0.20])
	al.axis("off")
	lg = [(INK, "computers"), (BLUE, "sensors"), (PURPLE, "radio"), (ORANGE, "power"), (RED, "propulsion, ballast"),
	      (AQUA, "control surfaces"), (INK2, "payload")]
	for i, (c, t) in enumerate(lg):
		al.add_patch(Rectangle((0.0, 0.9 - 0.13 * i), 0.05, 0.08, fc=c, alpha=0.85, transform=al.transAxes))
		al.text(0.08, 0.94 - 0.13 * i, t, fontsize=9, color=INK, va="center", transform=al.transAxes)
	for i, (c, t) in enumerate([(HOT, "> 1600 K: nose cap (ZrB2-SiC), leading edges (C/SiC), forebody"),
	                            (WARM, "1000-1600 K: lower-surface tiles"), (COOL, "< 1000 K: upper blankets")]):
		al.plot([0.42, 0.48], [0.9 - 0.13 * i + 0.04] * 2, color=c, lw=5, transform=al.transAxes)
		al.text(0.51, 0.94 - 0.13 * i, t, fontsize=8.3, color=INK, va="center", transform=al.transAxes)
	ad = fig.add_axes([0.66, 0.08, 0.31, 0.17])
	xx = np.linspace(0.02, V.LENGTH, 200)
	ad.fill_between(xx, 0, [100 * V.thickness(x) for x in xx], color=STRUCT, alpha=0.5, lw=0)
	ad.axvspan(0.60, 1.00, color=BLUE, alpha=0.12, lw=0)
	ad.text(0.62, 40, "avionics bay", fontsize=8, color=INK)
	ad.set_xlim(0, 2.9), ad.set_ylim(0, 52)
	ad.set_xlabel("x from the nose [m]", fontsize=9), ad.set_ylabel("depth [cm]", fontsize=9)
	ad.set_title("Body depth on the centreline", fontsize=10, color=INK, loc="left")
	ss._style(ad)
	fig.savefig(path, dpi=110, bbox_inches="tight")
	plt.close(fig)


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--run", default=os.path.join(ROOT, "results", "wr_ent"))
	a = ap.parse_args()
	chart_avionics_phases(os.path.join(HERE, "wr_avionics_phases.png"), a.run)
	sketch_avionics_layout(os.path.join(HERE, "wr_avionics_layout.png"))


if __name__ == "__main__":
	main()
