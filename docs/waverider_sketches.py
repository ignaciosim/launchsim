#!/usr/bin/env python3
"""Figures for README chapter 22 (the waverider study, step 18).

  python3 docs/waverider_sketches.py

waverider_concept.png   3D: how a cone-derived waverider is carved out of a cone's flow (shock cone, leading edge on
                        it, free-stream upper surface, streamline lower surface coloured by the exact pressure), and
                        the base-plane view
waverider_vehicle.png   the waverider and the HL-20 demonstrator side by side at the same scale, and the waverider in
                        the launcher's fairing (side and base views)
waverider_design.png    the design space: L/D against enclosed volume for every shape that fits the fairing; and L/D
                        against Mach for both vehicles
waverider_entry.png     the entry compared (same entry interface, same landing distance): altitude-velocity, nose
                        heat flux and temperature, deceleration; and the landing footprints
waverider_radius.png    the leading-edge radius trade: L/D and nose temperature against the radius, with materials
"""
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(ROOT, "lv"))
sys.path.insert(0, HERE)
import waverider as W  # noqa: E402
import spaceplane as sp  # noqa: E402
import spaceplane_sketches as ss  # noqa: E402

BLUE, ORANGE, AQUA, RED = ss.BLUE, ss.ORANGE, ss.AQUA, ss.RED
INK, INK2, STRUCT = ss.INK, ss.INK2, ss.STRUCT
RES = os.path.join(ROOT, "results", "waverider")


def _surface(ax, P, color, alpha=0.95, lw=0.15, cvals=None, cmap=None, norm=None):
	ny, nx = P.shape[:2]
	quads, cols = [], []
	for j in range(ny - 1):
		for k in range(nx - 1):
			quads.append([P[j, k], P[j + 1, k], P[j + 1, k + 1], P[j, k + 1]])
			if cvals is not None:
				cols.append(cmap(norm(0.25 * (cvals[j, k] + cvals[j + 1, k] + cvals[j + 1, k + 1] + cvals[j, k + 1]))))
	pc = Poly3DCollection(quads, facecolors=cols if cvals is not None else color, edgecolors=(0.3, 0.3, 0.3, 0.25),
	                      linewidths=lw, alpha=alpha)
	ax.add_collection3d(pc)


def sketch_concept(path, w):
	fig = plt.figure(figsize=(12.5, 5.6))
	ax = fig.add_axes([-0.06, -0.06, 0.72, 1.06], projection="3d")
	# the shock cone and the generating cone, from the apex (ahead of the nose) to the base plane
	xa = w.x_apex
	L = w.length
	zc = 0.0                                                  # the cone axis (structural z of the axis = 0)
	Rs = (L - xa) * math.tan(math.radians(w.beta_d))
	Rc = (L - xa) * math.tan(w.cone_angle)
	phi = np.linspace(math.pi * 0.55, math.pi * 1.45, 50)    # the lower part of the cones
	for p in np.linspace(math.pi * 0.62, math.pi * 1.38, 9):          # the shock cone as a wireframe
		ax.plot([xa, L], [0, Rs * math.sin(p)], [zc, zc + Rs * math.cos(p)], color=BLUE, lw=0.6, alpha=0.6)
	ax.plot(np.full(50, L), Rs * np.sin(phi), zc + Rs * np.cos(phi), color=BLUE, lw=0.9, alpha=0.8)
	ax.plot([xa, L + 0.15], [0, 0], [zc, zc], color=INK2, lw=0.8, ls="--")
	cmap = plt.get_cmap("YlOrRd")
	ce = w.cp_exact
	norm = matplotlib.colors.Normalize(ce.min() * 0.9, ce.max())
	_surface(ax, w.lo, None, alpha=0.97, cvals=ce, cmap=cmap, norm=norm)
	_surface(ax, w.up, "#e6e6e6", alpha=0.35)
	ax.plot(w.up[:, 0, 0], w.up[:, 0, 1], w.up[:, 0, 2], color=RED, lw=2.0)
	for j in range(2, w.lo.shape[0] - 2, 6):
		ax.plot(w.lo[j, :, 0], w.lo[j, :, 1], w.lo[j, :, 2], color=INK, lw=0.6)
	ax.text(xa - 0.05, 0, zc + 0.08, "cone apex", fontsize=8.5, color=INK2, ha="right")
	ax.text(L, Rs * 0.95, zc - Rs * 0.2, "shock cone", fontsize=9, color=BLUE)
	ax.text(w.up[2, 0, 0], w.up[2, 0, 1] - 0.05, w.up[2, 0, 2] + 0.05, "leading edge\n(on the shock)", fontsize=8.5, color=RED)
	ss._setup3(ax, 1.0, -32, -128, c=(L * 0.55, 0, -0.45))
	fig.text(0.02, 0.94, "Carved out of a cone's flow (design Mach %.0f, shock %.0f°, cone %.1f°)" % (w.Md, w.beta_d, math.degrees(w.cone_angle)),
	             fontsize=10.5, color=INK)
	fig.text(0.02, 0.895, "seen from below: the lower surface, made of the cone flow's streamlines, coloured by the exact pressure", fontsize=8.5, color=INK2)
	sm = plt.cm.ScalarMappable(norm=norm, cmap=cmap)
	cax = fig.add_axes([0.08, 0.10, 0.22, 0.025])
	cb = fig.colorbar(sm, cax=cax, orientation="horizontal")
	cb.set_label("lower-surface pressure coefficient (exact cone flow)", fontsize=8.5)
	cb.ax.tick_params(labelsize=8)
	# base-plane view
	b2 = fig.add_axes([0.68, 0.14, 0.30, 0.72])
	t = np.linspace(0, 2 * math.pi, 300)
	b2.plot(Rs * np.sin(t), zc + Rs * np.cos(t), color=BLUE, lw=1.2, label="shock")
	b2.plot(Rc * np.sin(t), zc + Rc * np.cos(t), color=INK2, lw=1.0, label="generating cone")
	b2.fill(np.r_[w.up[:, -1, 1], w.lo[::-1, -1, 1]], np.r_[w.up[:, -1, 2], w.lo[::-1, -1, 2]], color=ORANGE, alpha=0.85, label="the waverider's base")
	b2.plot(w.up[:, -1, 1], w.up[:, -1, 2], color=INK, lw=0.8)
	b2.set_aspect("equal")
	b2.set_xlabel("y [m]", fontsize=9), b2.set_ylabel("z [m]", fontsize=9)
	b2.legend(fontsize=8, frameon=False, loc="upper right")
	b2.set_title("Base plane: the tips touch the shock", fontsize=10, color=INK, loc="left")
	ss._style(b2)
	fig.savefig(path, dpi=130)
	plt.close(fig)


def sketch_vehicle(path, w):
	fig = plt.figure(figsize=(12.5, 5.4))
	ax = fig.add_axes([0.0, 0.05, 0.50, 0.9], projection="3d")
	dz = sp.Z_TOP + 0.45 - w.lo[..., 2].min()                # the waverider drawn above the HL-20
	_surface(ax, w.lo + np.array([0, 0, dz]), "#9fb7d6", alpha=0.97)
	_surface(ax, w.up + np.array([0, 0, dz]), "#e6e6e6", alpha=0.97)
	ss._draw_vehicle(ax, x0=0.0, alpha=0.95)
	ss._setup3(ax, 1.7, 22, -125, c=(1.4, 0.0, 0.2))
	ax.text(0.2, -0.6, dz + w.up[..., 2].max() + 0.1, "waverider\n%.2f m, span %.2f m, %.3f m³" % (w.length, w.span, w.volume), fontsize=8.5, color=INK)
	ax.text(0.2, -0.6, -0.45, "HL-20 demonstrator\n%.2f m, span %.2f m, %.3f m³" % (sp.LENGTH, sp.B_REF, W.V_HL20),
	        fontsize=8.5, color=INK)
	ax.set_title("Same scale: the waverider (above) and the HL-20 demonstrator", fontsize=10.5, color=INK, loc="left")
	# in the fairing: side and base views
	a2 = fig.add_axes([0.53, 0.12, 0.25, 0.76])
	xs = np.linspace(0, 3.2, 300)
	Ro = np.where(xs < 1.5, 0.6 * np.sqrt(np.clip(1 - (1 - xs / 1.5) ** 2, 0, 1)), 0.6)
	a2.plot(Ro, -xs, color=INK2, lw=1.2), a2.plot(-Ro, -xs, color=INK2, lw=1.2)
	a2.plot(Ro - 0.07, -xs, color=INK2, lw=0.7, ls=":"), a2.plot(-(Ro - 0.07), -xs, color=INK2, lw=0.7, ls=":")
	P = np.concatenate([w.up.reshape(-1, 3), w.lo.reshape(-1, 3)])
	zc = 0.5 * (P[:, 2].max() + P[:, 2].min())
	x0 = W.BASE_STATION - w.length
	# planform silhouette (y against x), nose up
	a2.fill(np.r_[w.up[:, 0, 1], w.up[::-1, -1, 1]], -(np.r_[w.xle, np.full(w.up.shape[0], w.length)] + x0), color="#9fb7d6", alpha=0.9)
	a2.axhline(-W.BASE_STATION, color=INK2, lw=0.8, ls="--")
	a2.text(0.62, -W.BASE_STATION + 0.04, "adapter", fontsize=8, color=INK2)
	a2.set_aspect("equal"), a2.set_xlim(-0.8, 0.8), a2.set_ylim(-3.35, 0.1)
	a2.set_title("In the fairing (plan)", fontsize=10, color=INK, loc="left")
	a2.set_xlabel("[m]", fontsize=9), a2.set_ylabel("from the fairing tip [m]", fontsize=9)
	ss._style(a2)
	a3 = fig.add_axes([0.80, 0.30, 0.18, 0.45])
	t = np.linspace(0, 2 * math.pi, 200)
	a3.plot(0.6 * np.cos(t), 0.6 * np.sin(t), color=INK2, lw=1.2)
	a3.plot(0.53 * np.cos(t), 0.53 * np.sin(t), color=INK2, lw=0.7, ls=":")
	a3.fill(np.r_[w.up[:, -1, 1], w.lo[::-1, -1, 1]], np.r_[w.up[:, -1, 2], w.lo[::-1, -1, 2]] - zc, color="#9fb7d6")
	a3.set_aspect("equal"), a3.set_axis_off()
	a3.set_title("base, in the 1.06 m\nusable circle", fontsize=9, color=INK)
	fig.savefig(path, dpi=130)
	plt.close(fig)


def chart_design(path, w, hl_tab, wr_tab):
	R = np.load(os.path.join(RES, "search.npy"))
	F = np.load(os.path.join(RES, "search_fine.npy"))
	R = np.concatenate([R, F])
	fig, (a1, a2) = plt.subplots(1, 2, figsize=(12.5, 4.6))
	a1.scatter(R[:, 7], R[:, 9], s=9, color=BLUE, alpha=0.45, edgecolors="none", label="cone-derived shapes that fit the fairing")
	a1.axvline(W.V_HL20, color=INK2, lw=0.8, ls="--")
	a1.text(W.V_HL20 + 0.005, 1.6, "the HL-20's\nvolume", fontsize=8.5, color=INK2)
	a1.scatter([W.V_HL20], [hl_tab["ld15"]], s=60, color=ORANGE, zorder=5, label="HL-20 demonstrator")
	ld = W.best_ld(w)[0]
	a1.scatter([w.volume], [ld], s=70, color=RED, marker="*", zorder=6, label="the chosen shape (with the search's 10 mm edges)")
	a1.set_xlabel("enclosed volume [m³]"), a1.set_ylabel("best L/D at Mach 15, 50 km (friction, 10 mm edges)")
	a1.set_ylim(0, 6), a1.legend(fontsize=8.5, frameon=False, loc="upper right")
	a1.set_title("Thin is efficient: L/D against volume", fontsize=10.5, color=INK, loc="left")
	ss._style(a1)
	keep = np.array(wr_tab["mach"]) <= 27.6                    # the entry starts at Mach 27.6
	wr_tab = {k: (np.array(v)[keep] if isinstance(v, list) else v) for k, v in wr_tab.items()}
	hl_tab = dict(hl_tab, mach=np.array(hl_tab["mach"])[keep], ld=np.array(hl_tab["ld"])[keep])
	a2.plot(wr_tab["mach"], wr_tab["ld"], color=RED, lw=2, label="waverider, 40 mm edges, with friction at the heights it flies")
	a2.plot(wr_tab["mach"], wr_tab["ld_inv"], color=RED, lw=1, ls="--", label="waverider, inviscid with sharp edges")
	a2.plot(hl_tab["mach"], hl_tab["ld"], color=ORANGE, lw=2, label="HL-20 demonstrator (the 6-DOF model)")
	a2.axvline(w.Md, color=INK2, lw=0.8, ls=":")
	a2.text(w.Md + 0.3, 0.3, "design Mach", fontsize=8.5, color=INK2)
	a2.set_xlabel("Mach"), a2.set_ylabel("best L/D"), a2.set_ylim(0, 7), a2.set_xlim(2.5, 27.6)
	a2.legend(fontsize=8.5, frameon=False, loc="upper left")
	a2.set_title("Best L/D along the entry", fontsize=10.5, color=INK, loc="left")
	ss._style(a2)
	fig.tight_layout()
	fig.savefig(path, dpi=130)
	plt.close(fig)


def chart_entry(path, runs, fp):
	fig, ax = plt.subplots(2, 2, figsize=(12.5, 8.2))
	cols = {"hl": ORANGE, "wr": RED, "wr_b": BLUE, "hl_ld": ORANGE, "wr_ld": AQUA}
	for key, (lab, o) in runs.items():
		H = o["hist"]
		c = cols[key]
		ax[0, 0].plot(H[:, 2] / 1e3, H[:, 1] / 1e3, color=c, lw=1.6, label=lab)
		ax[0, 1].plot(H[:, 0] / 60, H[:, 8] / 1e4, color=c, lw=1.6, label=lab)
		ax[1, 0].plot(H[:, 0] / 60, H[:, 11], color=c, lw=1.6, label=lab)
	ax[0, 0].set_xlabel("speed [km/s]"), ax[0, 0].set_ylabel("height [km]")
	ax[0, 0].set_title("Altitude against speed", fontsize=10.5, color=INK, loc="left")
	ax[0, 1].set_xlabel("time from the entry interface [min]"), ax[0, 1].set_ylabel("nose heat flux [W/cm²]")
	ax[0, 1].set_title("Nose stagnation heating", fontsize=10.5, color=INK, loc="left")
	ax[1, 0].set_xlabel("time from the entry interface [min]"), ax[1, 0].set_ylabel("aerodynamic load [g]")
	ax[1, 0].set_title("Deceleration", fontsize=10.5, color=INK, loc="left")
	ax[0, 0].legend(fontsize=8.5, frameon=False, loc="lower right")
	for (key, lab, pts) in fp:
		if key not in ("hl_ld", "wr_ld", "wr_b"):
			continue
		P = np.array(pts)
		lab = {"wr_b": "waverider, 40 mm edges, 25° until Mach 12"}.get(key, lab)
		ax[1, 1].scatter(P[:, 0] / 1e3, P[:, 1] / 1e3, s=14, color=cols[key], label=lab)
		ax[1, 1].scatter(P[:, 0] / 1e3, -P[:, 1] / 1e3, s=14, color=cols[key])
	ax[1, 1].scatter([11988], [0], marker="x", color=INK, s=50, label="the 6-DOF return's landing distance")
	ax[1, 1].set_xlabel("ground distance flown [km]"), ax[1, 1].set_ylabel("crossrange [km]")
	ax[1, 1].set_title("Where each can get to from the same entry interface", fontsize=10.5, color=INK, loc="left")
	ax[1, 1].legend(fontsize=8.5, frameon=False, loc="upper left")
	for a in ax.ravel():
		ss._style(a)
	fig.tight_layout()
	fig.savefig(path, dpi=130)
	plt.close(fig)


def chart_radius(path, rows):
	R = np.array(rows)
	r = R[:, 0] * 1e3
	fig, (a1, a2) = plt.subplots(1, 2, figsize=(12.5, 4.4), sharex=True)
	a1.semilogx(r, R[:, 1], color=RED, lw=2, marker="o", label="waverider")
	a1.axhline(1.43, color=ORANGE, lw=1.5, ls="--", label="HL-20 demonstrator")
	a1.set_ylabel("best L/D at Mach 15, 50 km"), a1.set_ylim(0, 4.5)
	a1.set_title("What blunting costs: L/D", fontsize=10.5, color=INK, loc="left")
	a1.legend(fontsize=8.5, frameon=False, loc="lower left")
	a2.semilogx(r, R[:, 2], color=RED, lw=2, marker="o", label="waverider nose")
	a2.semilogx(r, R[:, 3], color=RED, lw=1.2, ls="--", marker="o", ms=4, label="waverider leading edges")
	a2.axhline(2277, color=ORANGE, lw=1.5, ls="--", label="HL-20 nose (0.10 m)")
	for T, lab in ((1920, "reinforced carbon-carbon (Shuttle), ~1920 K"), (2400, "ultra-high-temperature ceramics, ~2400 K")):
		a2.axhline(T, color=INK2, lw=0.8, ls=":")
		a2.text(r[-1], T + 20, lab, fontsize=8, color=INK2, ha="right")
	a2.set_ylabel("peak temperature [K] (radiative equilibrium)"), a2.set_ylim(1400, 3200)
	a2.set_title("What it buys: temperature (same entry, same landing distance)", fontsize=10.5, color=INK, loc="left")
	a2.legend(fontsize=8.5, frameon=False, loc="upper right")
	for a in (a1, a2):
		a.set_xlabel("leading-edge and nose radius [mm]")
		a.set_xticks(r), a.set_xticklabels(["%g" % x for x in r])
		ss._style(a)
	fig.tight_layout()
	fig.savefig(path, dpi=130)
	plt.close(fig)


def main():
	w = W.Waverider(r_le=0.040)
	sketch_concept(os.path.join(HERE, "waverider_concept.png"), w)
	sketch_vehicle(os.path.join(HERE, "waverider_vehicle.png"), w)
	d = json.load(open(os.path.join(RES, "comparison.json")))
	chart_design(os.path.join(HERE, "waverider_design.png"), W.Waverider(r_le=0.010), d["hl_tab"], d["wr_tab"])
	runs = {k: (v["label"], {"hist": np.array(v["hist"])}) for k, v in d["runs"].items()}
	chart_entry(os.path.join(HERE, "waverider_entry.png"), runs, d["footprints"])
	chart_radius(os.path.join(HERE, "waverider_radius.png"), d["radius"])
	print("written docs/waverider_*.png")


if __name__ == "__main__":
	main()
