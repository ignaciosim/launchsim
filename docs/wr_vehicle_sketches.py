#!/usr/bin/env python3
"""Figures for README chapter 23 (the waverider as a vehicle, step 19).

  python3 docs/wr_vehicle_sketches.py

waverider_layout.png    the vehicle: 3D view with its control surfaces, fins, gear, jets and tracker windows; the side
                        view with the mass items, the centre of gravity and the two neutral points; the plan view
waverider_lattice.png   how the subsonic model works: the vortex lattice on the mean surface and the fins; the lattice
                        against Polhamus's constants on a flat delta wing; the waverider's lift with and without the
                        leading-edge vortices
waverider_aero.png      the database at work: L/D against angle of attack; the neutral point against Mach with the
                        centre of gravity; elevon trim; rudder power against angle of attack (the fins fade); lateral
                        departure parameters; the subsonic glide and the speedbrake
"""
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection, Line3DCollection  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(ROOT, "lv"))
sys.path.insert(0, HERE)
import wr_vehicle as V  # noqa: E402
import spaceplane_sketches as ss  # noqa: E402

BLUE, ORANGE, AQUA, RED = ss.BLUE, ss.ORANGE, ss.AQUA, ss.RED
INK, INK2 = ss.INK, ss.INK2
LOWER, UPPER = "#9fb7d6", "#e6e6e6"
SURF_COL = {"elr": BLUE, "ell": BLUE, "bf": AQUA, "rur": ORANGE, "rul": ORANGE, "finr": "#f2c4a8", "finl": "#f2c4a8"}


def _quads(P):
	ny, nx = P.shape[:2]
	return [[P[j, k], P[j + 1, k], P[j + 1, k + 1], P[j, k + 1]] for j in range(ny - 1) for k in range(nx - 1)]


def _draw3d(ax, labels_below):
	"""one polygon collection (matplotlib sorts faces within a collection, not between collections)"""
	tris = V.body_triangles()
	defl = {"elr": 12, "ell": -12, "bf": 10}
	polys, cols = [], []
	for q in _quads(V.UP):
		polys.append(q), cols.append(UPPER)
	for a, b, c, t in tris:
		if t == "lower":
			polys.append([a, b, c]), cols.append(LOWER)
		elif t == "base":
			polys.append([a, b, c]), cols.append("#7f8c99")
	Tb = np.array([[a, b, c] for a, b, c, _ in tris])
	tg = np.array([t for *_, t in tris])
	for name in V.FLAPS:
		p, axv = V._hinge_axis(name)
		R = V._rot(axv, math.radians(defl[name]))
		for tri in (Tb[tg == name] - p) @ R.T + p:
			polys.append(list(tri)), cols.append(SURF_COL[name])
	for side, tgs in ((1, "r"), (-1, "l")):
		fixed, rud = V.fin_geometry(side)
		polys.append(list(np.array(fixed))), cols.append(SURF_COL["fin" + tgs])
		polys.append(list(np.array(rud))), cols.append(SURF_COL["ru" + tgs])
	ax.add_collection3d(Poly3DCollection(polys, facecolors=cols, edgecolors=(0.3, 0.3, 0.3, 0.06), linewidths=0.1, alpha=1.0))
	j = V.WR.up.shape[0] // 2
	for (x, y, z) in (V.GEAR["nose"], V.GEAR["main"], (V.GEAR["main"][0], -V.GEAR["main"][1], V.GEAR["main"][2])):
		jj = np.argmin(np.abs(V.WR.up[:, 0, 1] - y))
		zb = float(np.interp(x, V.WR.lo[jj, :, 0], V.WR.lo[jj, :, 2]))
		ax.plot([x, x], [y, y], [zb, z], color=INK, lw=2.2)
		ax.scatter([x], [y], [z], s=20, color=INK)
	for name, pos, f in V.RCS_JETS:
		ax.quiver(*pos, *(-0.14 * np.array(f)), color=RED, lw=1.0, arrow_length_ratio=0.35)


def sketch_layout(path):
	fig = plt.figure(figsize=(13.0, 7.8))
	a1 = fig.add_axes([0.0, 0.47, 0.50, 0.55], projection="3d")
	_draw3d(a1, False)
	ss._setup3(a1, 1.05, 28, -35, c=(1.55, 0.0, -0.45))
	a1.text2D(0.03, 0.93, "From above and behind", transform=a1.transAxes, fontsize=10.5, color=INK)
	a1.text2D(0.05, 0.12, "the upper surface is the cool side: star trackers\nlook up through windows there, ahead of the payload", transform=a1.transAxes, fontsize=8.5, color=INK)
	a1.text2D(0.62, 0.80, "fins and rudders\n(rudders split apart:\nthe speedbrake)", transform=a1.transAxes, fontsize=8.5, color="#c4561d")
	a2 = fig.add_axes([0.50, 0.47, 0.50, 0.55], projection="3d")
	_draw3d(a2, True)
	ss._setup3(a2, 1.05, -30, -40, c=(1.55, 0.0, -0.45))
	a2.text2D(0.03, 0.93, "From below and behind (surfaces deflected)", transform=a2.transAxes, fontsize=10.5, color=INK)
	a2.text2D(0.60, 0.16, "elevons (blue), body flap (green)\non the lower trailing edge", transform=a2.transAxes, fontsize=8.5, color=INK)
	a2.text2D(0.66, 0.62, "jets: 12 x 5 N\nin two base pods", transform=a2.transAxes, fontsize=8.5, color=RED)
	a2.text2D(0.10, 0.22, "tricycle gear, down", transform=a2.transAxes, fontsize=8.5, color=INK)
	# side view: mass items, CG, neutral points
	ax = fig.add_axes([0.06, 0.07, 0.40, 0.38])
	j = V.WR.up.shape[0] // 2
	xs = V.WR.lo[j, :, 0]
	ax.fill(np.r_[xs, xs[::-1]], np.r_[np.full_like(xs, V.WR.up[j, 0, 2]), V.WR.lo[j, ::-1, 2]], color=LOWER, alpha=0.55, lw=0)
	fixed, rud = V.fin_geometry(1)
	ax.fill([q[0] for q in fixed], [q[2] for q in fixed], color=SURF_COL["finr"], lw=0, alpha=0.8)
	ax.fill([q[0] for q in rud], [q[2] for q in rud], color=ORANGE, lw=0, alpha=0.8)
	ax.text(2.05, -0.10, "fin (at y = 0.25 m)", fontsize=7.5, color="#c4561d")
	mb = V.mass_budget()
	red = ("ballast", "payload", "propellant")
	for name, m, P, w, grp in mb:
		p = w @ P
		ax.scatter([p[0]], [p[2]], s=6 * m, color=RED if grp in red else INK2, alpha=0.55, edgecolors="none")
	lab = {"nose ballast (tungsten)": ("ballast", 0.13), "payload": ("payload", 0.17),
	       "avionics (dual computer, IMU, star trackers, air data, radar altimeter, radio)": ("avionics", 0.15),
	       "battery (Li-ion)": ("battery", 0.10), "orbital-engine propellant": ("propellant", -0.22),
	       "primary structure (CFRP shell and frames, base bulkhead)": ("structure", 0.13)}
	for name, m, P, w, grp in mb:
		if name in lab:
			p = w @ P
			t, dy = lab[name]
			ax.annotate(t, (p[0], p[2]), xytext=(p[0] - 0.05, p[2] + dy), fontsize=7.5, color=INK, arrowprops=dict(arrowstyle="-", color=INK2, lw=0.5))
	M, cg, I = V.mass_properties()
	for x, txt, col, yt, ha in ((0.527 * V.LENGTH, "subsonic\nneutral point", BLUE, -0.80, "right"),
	                            (cg[0], "CG %.1f %%" % (100 * cg[0] / V.LENGTH), INK, -0.97, "center"),
	                            (0.600 * V.LENGTH, "hypersonic\nneutral point", RED, -0.80, "left")):
		ax.axvline(x, color=col, lw=1.0, ls="-" if col == INK else "--")
		ax.text(x + (0.03 if ha == "left" else -0.03 if ha == "right" else 0), yt, txt, fontsize=7.5, color=col, ha=ha,
		        bbox=dict(facecolor="white", edgecolor="none", pad=0.5))
	for x, y, z in (V.GEAR["nose"], V.GEAR["main"]):
		zb = float(np.interp(x, xs, V.WR.lo[j, :, 2]))
		ax.plot([x, x], [zb, z], color=INK, lw=2)
	xm, _, zm = V.GEAR["main"]
	ta = math.radians(V.tail_angle())
	ax.plot([0.3, V.LENGTH + 0.1], [zm, zm], color=INK2, lw=0.6, ls=":")
	ax.plot([xm, V.LENGTH + 0.15], [zm, zm + (V.LENGTH + 0.15 - xm) * math.tan(ta)], color=INK2, lw=0.8, ls="--")
	ax.text(2.25, zm - 0.055, "tail strike at %.1f°" % V.tail_angle(), fontsize=7.5, color=INK2)
	ax.set_aspect("equal"), ax.set_xlim(-0.05, 3.0), ax.set_ylim(-1.02, 0.0)
	ax.set_xlabel("x from the nose [m]", fontsize=9), ax.set_ylabel("z [m]", fontsize=9)
	ax.set_title("Side view: where the mass is (dot area ∝ mass)", fontsize=10, color=INK, loc="left")
	ss._style(ax)
	# plan view
	a3 = fig.add_axes([0.54, 0.07, 0.43, 0.38])
	a3.fill(np.r_[V.WR.xle, np.full(V.WR.up.shape[0], V.LENGTH)], np.r_[V.WR.up[:, 0, 1], V.WR.up[::-1, 0, 1]], color=LOWER, alpha=0.5, lw=0)
	for name, (y0, y1) in V.FLAPS.items():
		a3.fill([V.X_HINGE, V.LENGTH, V.LENGTH, V.X_HINGE], [y0, y0, y1, y1], color=SURF_COL[name], alpha=0.9, lw=0)
	for s_ in (1, -1):
		fixed, rud = V.fin_geometry(s_)
		a3.fill([q[0] for q in fixed], [q[1] for q in fixed], color=SURF_COL["finr"], lw=0)
		a3.fill([q[0] for q in rud], [q[1] for q in rud], color=ORANGE, lw=0)
	for name, m, P, w, grp in mb:
		p = w @ P
		a3.scatter([p[0]], [p[1]], s=6 * m, color=RED if grp in red else INK2, alpha=0.5, edgecolors="none")
	a3.axvline(cg[0], color=INK, lw=1.0)
	for x, y, z in (V.GEAR["nose"], V.GEAR["main"], (V.GEAR["main"][0], -V.GEAR["main"][1], 0)):
		a3.scatter([x], [y], s=30, color=INK, marker="o")
	a3.axvline(V.X_HINGE, color=INK2, lw=0.6, ls=":")
	a3.text(V.X_HINGE - 0.03, 0.50, "hinge line", fontsize=7.5, color=INK2, ha="right")
	a3.set_aspect("equal"), a3.set_xlim(-0.05, 3.0), a3.set_ylim(-0.55, 0.55)
	a3.set_xlabel("x from the nose [m]", fontsize=9), a3.set_ylabel("y [m]", fontsize=9)
	a3.set_title("Plan view: surfaces, gear (black) and mass items (red: payload,\nballast, propellant)", fontsize=10, color=INK, loc="left")
	ss._style(a3)
	fig.savefig(path, dpi=130)
	plt.close(fig)


def chart_lattice(path, T):
	fig = plt.figure(figsize=(13.0, 4.8))
	ax = fig.add_axes([-0.06, -0.12, 0.50, 1.22], projection="3d")
	L = V.Lattice()
	segs = []
	for q in L.R:
		segs += [[q[0], q[1]], [q[1], q[2]], [q[2], q[3]], [q[3], q[0]]]
	ax.add_collection3d(Line3DCollection(segs, colors=BLUE, linewidths=0.45))
	ax.scatter(L.CP[:, 0], L.CP[:, 1], L.CP[:, 2], s=1.5, color=INK)
	le = L.R[L.le][:, :2]
	ax.add_collection3d(Line3DCollection(list(le), colors=RED, linewidths=1.6))
	ss._setup3(ax, 1.15, 38, -125, c=(1.45, 0.0, -0.45))
	ax.text2D(0.12, 0.86, "Vortex rings on the mean surface and the fins\n(red: the leading edge, where the suction is)", fontsize=10,
	          color=INK, transform=ax.transAxes)
	a2 = fig.add_axes([0.42, 0.15, 0.26, 0.72])
	val = V.validate_vlm()
	AL = np.arange(0, 26, 1.0)
	cols = {1.0: BLUE, 1.5: AQUA, 2.0: ORANGE}
	pol = {1.0: (1.45, 3.2), 1.5: (1.95, 3.25), 2.0: (2.3, 3.3)}
	for AR, Kp, Kv, _ in val:
		a = np.radians(AL)
		a2.plot(AL, Kp * np.sin(a) * np.cos(a) ** 2 + Kv * np.cos(a) * np.sin(a) ** 2, color=cols[AR], lw=2, label="aspect ratio %.1f: this lattice" % AR)
		kp, kv = pol[AR]
		a2.plot(AL, kp * np.sin(a) * np.cos(a) ** 2 + kv * np.cos(a) * np.sin(a) ** 2, color=cols[AR], lw=1, ls=":")
	a2.plot([], [], color=INK2, lw=1, ls=":", label="Polhamus's constants (approx.)")
	a2.set_xlabel("angle of attack [deg]"), a2.set_ylabel("lift coefficient")
	a2.legend(fontsize=8, frameon=False, loc="upper left")
	a2.set_title("Check: flat delta wings", fontsize=10, color=INK, loc="left")
	ss._style(a2)
	a3 = fig.add_axes([0.73, 0.15, 0.25, 0.72])
	als = np.arange(0, 26, 2.5)
	pot = [V.lift_drag(L.solve(a, polhamus=False), a)[0] for a in als]
	tot = [V.lift_drag(L.solve(a), a)[0] for a in als]
	a3.fill_between(als, pot, tot, color=BLUE, alpha=0.18, lw=0)
	a3.plot(als, tot, color=BLUE, lw=2)
	a3.plot(als, pot, color=INK2, lw=1.2, ls="--")
	a3.text(17, 0.30, "attached flow\n(potential)", fontsize=8.5, color=INK2)
	a3.text(9.5, 0.55, "with the leading-edge\nvortices", fontsize=8.5, color=BLUE)
	a3.set_xlabel("angle of attack [deg]"), a3.set_ylabel("lift coefficient")
	a3.set_title("The waverider: half its lift is vortex lift", fontsize=10, color=INK, loc="left")
	ss._style(a3)
	fig.savefig(path, dpi=130)
	plt.close(fig)


def chart_aero(path, T):
	M_, cg, I = V.mass_properties()
	fig, axs = plt.subplots(2, 3, figsize=(13.5, 8.0))
	machs = ((0.3, BLUE, "Mach 0.3"), (4.0, AQUA, "Mach 4"), (15.0, RED, "Mach 15"))
	# L/D against alpha (untrimmed, friction at typical Reynolds numbers)
	a = axs[0, 0]
	for M, col, lab in machs:
		al = np.arange(0, 26 if M < 1 else 41, 1.0)
		Re = 1.5e7 if M < 1 else (3e6 if M < 10 else 3e5)
		ld = [np.divide(*V.lift_drag(V.coeffs(T, M, x, Re=Re), x)) for x in al]
		a.plot(al, ld, color=col, lw=2, label=lab)
	a.set_xlabel("angle of attack [deg]"), a.set_ylabel("L/D (surfaces neutral)"), a.set_ylim(0, 5)
	a.legend(fontsize=8.5, frameon=False), a.set_title("Lift-to-drag ratio", fontsize=10, color=INK, loc="left")
	# neutral point against Mach
	a = axs[0, 1]
	ms = np.r_[np.linspace(0.3, 1.2, 4), np.linspace(1.3, 3.0, 12), [4, 6, 8, 11, 15, 20, 25]]
	for al, ls in ((8.0, "-"), (20.0, "--")):
		npx = []
		for M in ms:
			c0, c1 = V.coeffs(T, M, al - 1), V.coeffs(T, M, al + 1)
			npx.append(100 * (V.X_REF + V.LENGTH * (c1[4] - c0[4]) / (c1[2] - c0[2])) / V.LENGTH)
		a.plot(ms, npx, color=INK, lw=1.6, ls=ls, label="neutral point, alpha %.0f°" % al)
	a.axhline(100 * cg[0] / V.LENGTH, color=RED, lw=1.5)
	a.text(0.32, 100 * cg[0] / V.LENGTH + 0.4, "centre of gravity %.1f %%" % (100 * cg[0] / V.LENGTH), fontsize=8.5, color=RED)
	a.text(4.2, 61.2, "neutral point behind the CG\n(above the red line): stable", fontsize=8.5, color=INK2)
	a.text(4.2, 55.6, "ahead of it (below):\nunstable", fontsize=8.5, color=INK2)
	a.set_xscale("log"), a.set_xlabel("Mach"), a.set_ylabel("% of the length from the nose"), a.set_ylim(50, 64)
	a.axvspan(V.M_BLEND[0], V.M_BLEND[1], color=INK2, alpha=0.08, lw=0)
	a.text(1.25, 50.6, "models blended", fontsize=8, color=INK2)
	a.legend(fontsize=8.5, frameon=False, loc="upper left"), a.set_title("Stability: neutral point and CG", fontsize=10, color=INK, loc="left")
	# trim
	a = axs[0, 2]
	for M, col, lab in machs:
		bf = -15.0 if M >= 3 else 0.0
		al = np.arange(2, 25 if M < 1 else 41, 2.0)
		de = [V.trim_elevon(T, M, x, cg, bf=bf, Re=3e5 if M > 3 else 1e7) for x in al]
		a.plot(al, de, color=col, lw=2, label=lab + (" (body flap −15°)" if bf else " (body flap 0)"))
	a.axhspan(-30, -32, color=INK2, alpha=0.2), a.axhspan(30, 32, color=INK2, alpha=0.2)
	a.axhline(0, color=INK2, lw=0.6)
	a.set_xlabel("angle of attack [deg]"), a.set_ylabel("elevons to trim [deg] (+ trailing edge down)"), a.set_ylim(-32, 32)
	a.legend(fontsize=8.5, frameon=False, loc="upper left"), a.set_title("Pitch trim", fontsize=10, color=INK, loc="left")
	# rudder power
	a = axs[1, 0]
	for M, col, lab in machs:
		al = np.arange(0, 26 if M < 1 else 41, 1.0)
		dn = [-(V.coeffs(T, M, x, 0, {"rur": 10, "rul": 10})[5] - V.coeffs(T, M, x)[5]) for x in al]
		a.plot(al, dn, color=col, lw=2, label=lab)
	a.set_xlabel("angle of attack [deg]"), a.set_ylabel("yawing moment, both rudders 10° [Cn]")
	a.legend(fontsize=8.5, frameon=False), a.set_title("The fins fade: rudder power", fontsize=10, color=INK, loc="left")
	# lateral departure parameters at hypersonic speed
	a = axs[1, 1]
	al = np.arange(4, 41, 2.0)
	for M, col, lab in ((0.3, BLUE, "Mach 0.3"), (15.0, RED, "Mach 15")):
		alm = al[al <= 24] if M < 1 else al
		d = np.array([V.static_derivs(T, M, x, cg, Re=3e5 if M > 3 else 1e7) for x in alm])
		a.plot(alm, 1e3 * d[:, 3], color=col, lw=2, label=lab + ": Cnβ,dyn")
		a.plot(alm, 1e3 * d[:, 4], color=col, lw=1.4, ls="--", label=lab + ": LCDP")
	a.axhline(0, color=INK2, lw=0.6)
	a.set_xlabel("angle of attack [deg]"), a.set_ylabel("per degree × 1000")
	a.legend(fontsize=8, frameon=False), a.set_title("Lateral departure: positive is good", fontsize=10, color=INK, loc="left")
	# glide and speedbrake
	a = axs[1, 2]
	vs = np.arange(55, 141, 5.0)
	for sb, col in ((0.0, INK), (20.0, ORANGE), (30.0, RED)):
		ld = [V.trim_glide(T, v, 0.0, speedbrake=sb)[3] for v in vs]
		a.plot(vs, ld, color=col, lw=2, label="rudders split %d°" % sb if sb else "clean")
	a.set_xlabel("airspeed at sea level [m/s]"), a.set_ylabel("glide L/D (trimmed)"), a.set_ylim(0, 4.5)
	a.legend(fontsize=8.5, frameon=False, loc="lower center"), a.set_title("Subsonic glide and the speedbrake", fontsize=10, color=INK, loc="left")
	for a in axs.flat:
		ss._style(a)
	fig.tight_layout()
	fig.savefig(path, dpi=130)
	plt.close(fig)


def main():
	T = V.build_tables()
	sketch_layout(os.path.join(HERE, "waverider_layout.png"))
	if "--layout" in sys.argv:
		return
	chart_lattice(os.path.join(HERE, "waverider_lattice.png"), T)
	chart_aero(os.path.join(HERE, "waverider_aero.png"), T)
	print("written docs/waverider_layout.png, waverider_lattice.png, waverider_aero.png")


if __name__ == "__main__":
	main()
