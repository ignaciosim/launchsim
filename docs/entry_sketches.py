#!/usr/bin/env python3
"""Figures for README chapter 12 (the entry capsule, step 9).

  python3 docs/entry_sketches.py                       # the sketches that need no flight data
  python3 docs/entry_sketches.py RESULTS_DIR           # also the ones drawn from a campaign (lv/entry.py runs)

entry_capsule.png    3D: the capsule, its offset CG, why it flies at an angle and makes lift
entry_bank.png       3D: steering by bank angle: the lift vector rolled about the velocity
entry_inside.png     3D: what is inside the capsule and its bus; the avionics as a block diagram
entry_aero.png       the capsule's aerodynamics vs angle of attack: moment (trim points), drag, lift-to-drag ratio
entry_corridor.png   the entry corridor: too shallow skips out, too steep crushes and burns
entry_mission.png    3D: the return over the Earth, from a flight (needs RESULTS_DIR/nominal)
entry_timeline.png   the nominal flight: altitude, speed, deceleration, heating, bank, crossrange (needs RESULTS_DIR)
entry_footprint.png  where each campaign case landed (needs RESULTS_DIR)
"""
import csv
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "lv"))
import capsule as cap  # noqa: E402

BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
INK, INK2, STRUCT, EARTH = "#191919", "#666666", "#b8b8b8", "#d9d9d9"
SHIELD = "#8a5a3c"            # the heat shield's ablator


def _setup3(ax, lim, elev, azim, c=(0, 0, 0)):
	ax.set_box_aspect((1, 1, 1))
	for f, ci in zip((ax.set_xlim, ax.set_ylim, ax.set_zlim), c):
		f(ci - lim, ci + lim)
	ax.view_init(elev=elev, azim=azim)
	ax.set_proj_type("ortho")
	ax.set_axis_off()


def _grab(fig, pad=14):
	fig.canvas.draw()
	img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
	plt.close(fig)
	ink = np.where(img.min(axis=2) < 245)
	r0, r1 = max(ink[0].min() - pad, 0), min(ink[0].max() + pad, img.shape[0])
	c0, c1 = max(ink[1].min() - pad, 0), min(ink[1].max() + pad, img.shape[1])
	return img[r0:r1, c0:c1]


def _style(ax):
	ax.tick_params(colors=INK2, labelsize=9)
	for sp in ("top", "right"):
		ax.spines[sp].set_visible(False)
	for sp in ("left", "bottom"):
		ax.spines[sp].set_color(STRUCT)


def _profile():
	"""the capsule's outline (body x, radius), nose to back"""
	th = np.linspace(0, math.pi / 2 - cap.TH_C, 12)
	xs = list(-cap.RN + cap.RN * np.cos(th))
	rs = list(cap.RN * np.sin(th))
	xs += [cap.X_SH, cap.X_END, cap.X_END]
	rs += [cap.RB, cap.RT, 0.0]
	return np.array(xs), np.array(rs)


def _capsule_surface(ax, R, origin, alpha=0.5, cut=False, scale=1.0, phs=None):
	"""draw the capsule (body axes rotated by R into the plot frame); cut=True leaves the near half open (phs: the
	range of roll angle drawn, if given)"""
	xs, rs = _profile()
	ph = np.linspace(*(phs or ((math.pi if cut else 0.0), 2 * math.pi)), 40)    # cut: body y < 0, the far side once y is flipped
	for k in range(len(xs) - 1):
		X = np.array([[xs[k], xs[k + 1]]] * len(ph)).T * scale
		Rr = np.array([[rs[k], rs[k + 1]]] * len(ph)).T * scale
		P = np.array([ph, ph])
		body = np.stack([X, Rr * np.sin(P), Rr * np.cos(P)])
		pts = np.tensordot(R, body, axes=1) + np.array(origin)[:, None, None]
		col = SHIELD if k < 13 else STRUCT
		ax.plot_surface(pts[0], pts[1], pts[2], color=col, alpha=alpha, linewidth=0, shade=True)


def _rot_y(a):
	c, s = math.cos(a), math.sin(a)
	return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _arrow(ax, p, d, color, lw=2.0, ratio=0.15):
	ax.quiver(*p, *d, color=color, lw=lw, arrow_length_ratio=ratio)


# ---------------------------------------------------------------------------------------------------------------
def sketch_capsule(path):
	"""side view (plot x: flight direction, z: up), capsule at its trim angle"""
	at, CD, LD, lift_b, vel_b = cap.trim_values()
	fig = plt.figure(figsize=(13, 7.5), dpi=100)
	ax = fig.add_axes([0, 0, 0.62, 1], projection="3d")
	_setup3(ax, 0.75, 12, -78, (-0.15, 0, 0))
	# body axes -> plot: body x (nose) pitched up by alpha from the flight direction; body z (down) -> -plot z
	F = np.diag([1.0, -1.0, -1.0])                       # body (x fwd, y right, z down) -> plot (x fwd, y left, z up)
	R = _rot_y(-at) @ F                                   # pitch the nose up by alpha
	_capsule_surface(ax, R, (0, 0, 0), alpha=0.45, cut=True)
	xs, rs = _profile()
	for sg in (1, -1):                                    # the outline in the plane of symmetry
		pts = R @ np.stack([xs, 0 * xs, sg * rs])
		ax.plot(*pts, color=INK2, lw=1.2)
	cg_b = np.array([cap.X_CG, 0, cap.Z_CG * 4])          # offset drawn 4x
	cg = R @ cg_b
	ax.scatter(*cg, s=90, color=INK, depthshade=False, zorder=10)
	ax.scatter(*(R @ np.array([cap.X_CG, 0, 0])), s=25, color=INK2, depthshade=False)
	axis = np.array([R @ np.array([0.25, 0, 0]), R @ np.array([cap.X_END - 0.15, 0, 0])])
	ax.plot(*axis.T, color=INK2, lw=0.9, ls=(0, (5, 3)))
	# airflow and forces (plot frame: the capsule flies toward +x, so the air comes from +x)
	for zz in (-0.25, 0.0, 0.25):
		_arrow(ax, (0.72, 0, zz), (-0.22, 0, 0), BLUE, lw=1.3, ratio=0.3)
	ax.text(0.62, 0, 0.36, "air, at\nentry speed", color=INK, fontsize=9)
	D = np.array([-1.0, 0, 0]) * 0.42
	L = np.array([0, 0, 1.0]) * 0.42 * LD
	_arrow(ax, cg, D, ORANGE, lw=2.2)
	_arrow(ax, cg, L * 2.5, AQUA, lw=2.2)
	_arrow(ax, cg, D + L, INK, lw=1.2, ratio=0.1)
	ax.text(*(cg + D + np.array([-0.03, 0, -0.04])), "drag", color=INK, fontsize=10, ha="right")
	ax.text(*(cg + D + L + np.array([-0.05, 0, 0.04])), "total", color=INK2, fontsize=9, ha="right")
	ax.text(*(cg + L * 2.5 + np.array([0.0, 0, 0.03])), "lift (drawn 2.5x)", color=INK, fontsize=10, ha="center")
	ax.text(*(cg + np.array([-0.12, 0, -0.17])), "CG, offset\n27 mm (drawn 4x)", color=INK, fontsize=9, ha="center")
	ax.text(0.12, 0, -0.42, "heat shield:\n70° sphere-cone, ablator", color=INK, fontsize=9)
	ax.text(*(R @ np.array([cap.X_END - 0.05, 0, -0.30])), "back shell:\njets, parachutes,\nvent port", color=INK, fontsize=9, ha="center")
	# the angle
	a_ = np.linspace(0, at, 20)
	ax.plot(0.55 * np.cos(a_) - 0.0, 0 * a_, 0.55 * np.sin(a_), color=INK2, lw=1)
	ax.plot([0, 0.6], [0, 0], [0, 0], color=INK2, lw=0.8, ls=":")
	ax.text(0.6, 0, 0.09, "trim angle\n%.0f°" % math.degrees(at), color=INK, fontsize=9)
	# right: the explanation as a small diagram of the moment
	ax2 = fig.add_axes([0.62, 0.12, 0.36, 0.76])
	a = np.radians(np.arange(0, 41, 0.5))
	for z, c_, lab in ((0.0, INK2, "CG on the axis: trims at 0°, no lift"), (cap.Z_CG, BLUE, "CG 27 mm off the axis: trims at 16°")):
		cm = [cap.cm_cg(x, z) for x in a]
		ax2.plot(np.degrees(a), cm, color=c_, lw=2, label=lab)
	ax2.axhline(0, color=STRUCT, lw=0.8)
	ax2.set_xlabel("angle of attack [deg]", color=INK)
	ax2.set_ylabel("pitching moment about the CG, Cm", color=INK)
	ax2.legend(fontsize=8.5, frameon=False, loc="lower left")
	ax2.annotate("nose-up moment", xy=(2, 0.04), fontsize=8.5, color=INK2)
	ax2.annotate("nose-down", xy=(30, -0.04), fontsize=8.5, color=INK2)
	ax2.set_title("Where the moment is zero, the capsule settles", color=INK, fontsize=10.5, loc="left")
	_style(ax2)
	plt.imsave(path, _grab(fig))


def sketch_bank(path):
	"""looking along the flight path from behind the capsule: the lift vector rolled about the velocity"""
	fig = plt.figure(figsize=(13, 7.2), dpi=100)
	ax = fig.add_axes([0, 0, 0.6, 1], projection="3d")
	_setup3(ax, 1.25, 14, -128, (0.0, 0, 0.2))
	# ground plane and velocity along +x
	X, Y = np.meshgrid([-1.3, 1.3], [-1.2, 1.2])
	ax.plot_surface(X, Y, np.full_like(X, -0.9), color=EARTH, alpha=0.35, linewidth=0)
	ax.text(1.0, -1.15, -0.9, "ground", color=INK2, fontsize=9)
	_arrow(ax, (-1.0, 0, 0), (2.1, 0, 0), BLUE, lw=1.6, ratio=0.06)
	ax.text(1.15, 0, 0.05, "velocity\n(relative to the air)", color=INK, fontsize=9)
	R = np.eye(3) @ np.diag([1.0, -1.0, -1.0])
	_capsule_surface(ax, R, (0, 0, 0), alpha=0.45, scale=0.9)
	ph = np.linspace(0, 2 * math.pi, 90)
	ax.plot(0 * ph, 0.9 * np.sin(ph), 0.9 * np.cos(ph), color=STRUCT, lw=1, ls=(0, (3, 3)))
	for sig, c_, lab, dz in ((0, AQUA, "lift up (σ = 0°):\nflies farthest", 0.12), (60, BLUE, "σ = 60° right:\nhalf the lift up,\n87 % sideways", 0.0),
	                         (-60, BLUE, "σ = 60° left", 0.0), (180, ORANGE, "lift down (σ = 180°):\nshortest", -0.12)):
		s_ = math.radians(sig)
		d = np.array([0.0, -math.sin(s_), math.cos(s_)]) * 0.9        # plot y is left: right = -y
		_arrow(ax, (0, 0, 0), d, c_, lw=2.4 if sig in (60,) else 1.6, ratio=0.12)
		ax.text(*(d * (1.45 if sig == 60 else 1.18) + np.array([0, 0, dz])), lab, color=INK, fontsize=9, ha="center")
	s_ = math.radians(60)
	d = np.array([0.0, -math.sin(s_), math.cos(s_)]) * 0.9
	ax.plot([0, 0], [d[1], d[1]], [0, d[2]], color=BLUE, lw=0.9, ls=":")
	ax.plot([0, 0], [0, d[1]], [d[2], d[2]], color=BLUE, lw=0.9, ls=":")
	a_ = np.linspace(0, s_, 20)
	ax.plot(0 * a_, -0.45 * np.sin(a_), 0.45 * np.cos(a_), color=INK2, lw=1)
	ax.text(0, -0.28, 0.5, "σ", color=INK, fontsize=12)
	# right: the ground track with bank reversals
	ax2 = fig.add_axes([0.62, 0.12, 0.36, 0.76])
	s = np.linspace(0, 1, 400)
	db = 0.04 + 0.30 * (1 - s)                          # the corridor narrows with speed
	y, sg, ys = 0.0, 1.0, []
	for k in range(len(s)):
		y += sg * 0.0045 * (1 - s[k]) ** 0.4
		if sg > 0 and y > db[k] * 0.9 or sg < 0 and y < -db[k] * 0.9:
			sg = -sg
		ys.append(y)
	ax2.fill_between(s, -db, db, color=BLUE, alpha=0.08, lw=0)
	ax2.plot(s, db, color=BLUE, lw=1, ls=(0, (4, 2)))
	ax2.plot(s, -db, color=BLUE, lw=1, ls=(0, (4, 2)))
	ax2.plot(s, ys, color=INK, lw=2)
	ax2.scatter([1.0], [0.0], s=80, color=ORANGE, zorder=5)
	ax2.text(0.97, 0.06, "target", color=INK, fontsize=9, ha="right")
	ax2.text(0.30, 0.27, "corridor: wide at entry speed,\nnarrow near the end", color=INK, fontsize=9)
	ax2.text(0.42, -0.22, "each crossing of the corridor edge:\na bank reversal", color=INK, fontsize=9)
	ax2.set_xlabel("downrange (schematic)", color=INK)
	ax2.set_ylabel("target's crossrange from the flight plane", color=INK)
	ax2.set_xticks([])
	ax2.set_yticks([0])
	ax2.set_title("Sideways lift steers; reversals keep it pointed", color=INK, fontsize=10.5, loc="left")
	_style(ax2)
	plt.imsave(path, _grab(fig))


def chart_aero(path):
	a = np.radians(np.arange(0, 180.01, 0.5))
	cm = np.array([cap.cm_cg(x, cap.Z_CG) for x in a])
	fig, axs = plt.subplots(1, 3, figsize=(15, 4.4), gridspec_kw={"width_ratios": [1.6, 1, 1]})
	ax = axs[0]
	ax.plot(np.degrees(a), cm, color=BLUE, lw=2)
	ax.axhline(0, color=STRUCT, lw=0.8)
	z = np.where((cm[:-1] > 0) & (cm[1:] <= 0) | (cm[:-1] < 0) & (cm[1:] >= 0))[0]
	for k in z:
		st = cm[k + 1] < cm[k]
		ax.scatter([np.degrees(a[k])], [0], s=60, color=AQUA if st else ORANGE, zorder=5)
		ax.text(np.degrees(a[k]), 0.012 if st else -0.02, "%.0f°: %s" % (np.degrees(a[k]), "stable" if st else "unstable"),
		        color=INK, fontsize=8.5, ha="center")
	ax.text(150, -0.05, "heat shield backwards:\na second stable trim", color=INK, fontsize=8.5, ha="center")
	ax.set_xlabel("total angle of attack [deg]", color=INK)
	ax.set_ylabel("Cm about the CG (hypersonic)", color=INK)
	ax.set_title("Pitching moment: where it crosses zero going down, it settles", color=INK, fontsize=10, loc="left")
	ax = axs[1]
	cds, lds = [], []
	for x in np.radians(np.arange(0, 41, 1)):
		cx, cz, _ = cap.coeffs(x)
		vb = np.array([math.cos(x), 0, math.sin(x)])
		F = np.array([cx, 0, cz])
		CD = -F @ vb
		cds.append(CD)
		lds.append(np.linalg.norm(F + CD * vb) / CD)
	xa = np.arange(0, 41, 1)
	ax.plot(xa, lds, color=AQUA, lw=2)
	ax.axvline(16, color=INK2, lw=0.9, ls=":")
	ax.text(17, 0.05, "trim 16°: 0.25", color=INK, fontsize=8.5)
	ax.set_xlabel("total angle of attack [deg]", color=INK)
	ax.set_ylabel("lift-to-drag ratio", color=INK)
	ax.set_ylim(0, 0.65)
	ax.set_title("More angle, more lift...", color=INK, fontsize=10, loc="left")
	ax = axs[2]
	ax.plot(xa, cds, color=ORANGE, lw=2)
	ax.axvline(16, color=INK2, lw=0.9, ls=":")
	ax.text(17, 1.5, "trim 16°: 1.47", color=INK, fontsize=8.5)
	ax.set_xlabel("total angle of attack [deg]", color=INK)
	ax.set_ylabel("drag coefficient (on the 0.9 m disc)", color=INK)
	ax.set_ylim(0, 1.8)
	ax.set_title("...and a little less drag", color=INK, fontsize=10, loc="left")
	for x in axs:
		_style(x)
	fig.tight_layout()
	fig.savefig(path, dpi=110)
	plt.close(fig)


def _fly2d(gamma_deg, sigma_deg, rho_tab, h0=120e3, v0=7900.0, dt=0.5):
	"""planar point-mass entry over a spherical, non-rotating Earth: (downrange km, h km, g, heat W/cm^2) arrays"""
	R, mu = 6371e3, 3.986e14
	hs = np.array([x[0] for x in rho_tab]) * 1e3
	lr = np.log([x[1] for x in rho_tab])
	r, th, v, g = R + h0, 0.0, v0, math.radians(gamma_deg)
	at, CD, LD, _, _ = cap.trim_values()
	beta = cap.MASS / (CD * cap.S_REF)
	out = []
	while True:
		h = r - R
		rho = math.exp(np.interp(h, hs, lr, right=lr[-1] + (h - hs[-1]) / 2500.0 * (lr[-1] - lr[-2])))
		D = 0.5 * rho * v * v / beta
		L = LD * D * math.cos(math.radians(sigma_deg))
		gr = mu / r ** 2
		out.append((th * R / 1e3, h / 1e3, D * math.hypot(1, LD) / 9.81, cap.heat_flux(rho, v) / 1e4))
		dv = -D - gr * math.sin(g)
		dg = (L / v - (gr / v - v / r) * math.cos(g))
		v += dv * dt
		g += dg * dt
		r += v * math.sin(g) * dt
		th += v * math.cos(g) / r * dt
		if h < 15e3 or h > 135e3 or v < 300 or len(out) > 40000:
			break
	return np.array(out)


def chart_corridor(path):
	tab = cap.density_table()
	fig, axs = plt.subplots(1, 2, figsize=(13, 4.8), gridspec_kw={"width_ratios": [1.5, 1]})
	ax = axs[0]
	for gam, sig, c_, lab in ((-0.6, 0, INK2, "-0.6°, lift up: grazes at 100 km and leaves again"), (-1.6, 60, BLUE, "-1.6°, bank 60°: the plan"),
	                          (-4.0, 180, ORANGE, "-4°, lift down: deep and violent")):
		d = _fly2d(gam, sig, tab)
		ax.plot(d[:, 0], d[:, 1], color=c_, lw=2, label=lab)
		k = np.argmax(d[:, 2])
		if d[k, 2] > 0.3:
			ax.scatter([d[k, 0]], [d[k, 1]], s=30, color=c_, zorder=5)
			ax.text(d[k, 0] + 120, d[k, 1] - 6, "peak %.1f g" % d[k, 2], color=INK, fontsize=8.5)
	ax.axhline(120, color=STRUCT, lw=0.8, ls=":")
	ax.text(20, 122, "entry interface, 120 km", color=INK2, fontsize=8.5)
	ax.set_xlabel("downrange from 120 km [km]", color=INK)
	ax.set_ylabel("altitude [km]", color=INK)
	ax.set_xlim(0, 12500)
	ax.set_ylim(0, 150)
	ax.text(9000, 128, "back to space:\nan orbit nobody planned", color=INK2, fontsize=8.5, ha="center")
	ax.legend(fontsize=8.5, frameon=False, loc="lower right")
	ax.set_title("The same capsule at three entry angles", color=INK, fontsize=10.5, loc="left")
	ax = axs[1]
	gams = np.arange(-0.4, -6.01, -0.2)
	for sig, c_, lab in ((0, AQUA, "lift up"), (180, ORANGE, "lift down")):
		pk, ok = [], []
		for gm in gams:
			d = _fly2d(gm, sig, tab, dt=1.0)
			skip = d[-1, 1] > 130
			pk.append(np.nan if skip else d[:, 2].max())
		ax.plot(-gams, pk, color=c_, lw=2, label=lab)
	ax.axhline(10, color=INK2, lw=0.9, ls=(0, (4, 2)))
	ax.text(3.6, 10.5, "10 g payload limit (example)", color=INK, fontsize=8.5)
	ax.set_xlabel("entry angle below the horizontal at 120 km [deg]", color=INK)
	ax.set_ylabel("peak deceleration [g]", color=INK)
	ax.set_ylim(0, 32)
	ax.legend(fontsize=8.5, frameon=False, loc="center right")
	ax.text(1.3, 14, "with lift up the capsule glides: about 3 g\nat any angle; the steeper, the sooner", color=INK2, fontsize=8)
	ax.text(1.3, 24.5, "lift down: no glide, 20+ g", color=INK2, fontsize=8)
	ax.axvspan(0.3, 0.7, color=INK2, alpha=0.08, lw=0)
	ax.text(0.5, 27, "skips", color=INK2, fontsize=8, ha="center")
	ax.set_title("The corridor between skip-out and crush", color=INK, fontsize=10.5, loc="left")
	for x in axs:
		_style(x)
	fig.tight_layout()
	fig.savefig(path, dpi=110)
	plt.close(fig)


def _cube(ax, c, size, color, alpha=0.9):
	from mpl_toolkits.mplot3d.art3d import Poly3DCollection
	c, h = np.array(c), np.array(size) / 2
	v = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * h + c
	faces = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]]
	ax.add_collection3d(Poly3DCollection([v[f] for f in faces], facecolor=color, edgecolor=INK2, lw=0.4, alpha=alpha))


def _box2(ax, x, y, w, h, text, fc="white", ec=INK2, fs=8.5):
	from matplotlib.patches import FancyBboxPatch
	ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.005,rounding_size=0.012", fc=fc, ec=ec, lw=1.1))
	ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=fs, color=INK)


def _arrow2(ax, a, b, color=INK2, text=None, off=(0, 0.04), ls="-"):
	ax.annotate("", xy=b, xytext=a, arrowprops=dict(arrowstyle="-|>", color=color, lw=1.2, ls=ls, shrinkA=2, shrinkB=2))
	if text:
		ax.text((a[0] + b[0]) / 2 + off[0], (a[1] + b[1]) / 2 + off[1], text, ha="center", fontsize=7.5, color=INK2)


def sketch_inside(path):
	"""left: the capsule on its bus, cut open; right: the capsule's avionics as a block diagram"""
	fig = plt.figure(figsize=(17, 7.4), dpi=100)
	ax = fig.add_axes([-0.04, -0.06, 0.62, 1.12], projection="3d")
	ax.computed_zorder = False
	_setup3(ax, 1.02, 14, -74, (0.92, 0, 0))
	R = np.diag([-1.0, 1.0, -1.0])                     # body (x fwd, y right, z down) -> plot (structural x aft, y, z up)
	_capsule_surface(ax, R, (0, 0, 0), alpha=0.35, phs=(0.0, math.pi))
	xs, rs = _profile()
	for sg in (1, -1):
		ax.plot(-xs, 0 * xs, sg * rs, color=INK2, lw=1.0)
	# the bus: the launcher's kick stage, a 1.2 m cylinder, cut open the same way
	ph = np.linspace(0, math.pi, 30)
	X, P = np.meshgrid([0.66, 1.85], ph)
	ax.plot_surface(X, 0.6 * np.sin(P), 0.6 * np.cos(P), color=STRUCT, alpha=0.18, linewidth=0)
	for xx in (0.66, 1.85):
		t = np.linspace(0, 2 * math.pi, 80)
		ax.plot(0 * t + xx, 0.6 * np.sin(t), 0.6 * np.cos(t), color=INK2, lw=0.8)
	ax.plot([0.62, 0.66], [0, 0], [0, 0], color=INK2, lw=6, alpha=0.6)        # adapter + separation ring (schematic)
	for zz, c in ((0.22, "#c98b4a"), (-0.22, "#6fa8dc")):                       # the bus's propellant tanks
		u, v = np.mgrid[0:2 * np.pi:20j, 0:np.pi:12j]
		ax.plot_surface(1.2 + 0.2 * np.cos(u) * np.sin(v), 0.2 * np.sin(u) * np.sin(v), zz + 0.2 * np.cos(v), color=c, alpha=0.7, linewidth=0)
	xn = np.linspace(1.85, 2.2, 8)                                              # kick engine nozzle
	Xn, Pn = np.meshgrid(xn, np.linspace(0, 2 * math.pi, 30))
	Rn = 0.06 + (Xn - 1.85) * 0.45
	ax.plot_surface(Xn, Rn * np.sin(Pn), Rn * np.cos(Pn), color=INK2, alpha=0.5, linewidth=0)
	_cube(ax, (1.45, 0, 0.0), (0.18, 0.22, 0.16), "#e8e8e8")                    # bus avionics
	_cube(ax, (1.45, 0, 0.34), (0.1, 0.1, 0.1), BLUE)                           # star tracker
	# inside the capsule (structural x, plot y, plot z up)
	_cube(ax, (0.24, 0, 0.0), (0.18, 0.34, 0.3), "#d8c8ec")                     # payload container
	_cube(ax, (0.21, 0, -0.205), (0.07, 0.07, 0.07), BLUE)                      # IMU, at the CG
	_cube(ax, (0.36, 0, -0.17), (0.1, 0.16, 0.08), "#e8e8e8")                   # flight computer + battery
	u, v = np.mgrid[0:2 * np.pi:16j, 0:np.pi:10j]
	ax.plot_surface(0.40 + 0.07 * np.cos(u) * np.sin(v), 0.07 * np.sin(u) * np.sin(v), 0.17 + 0.07 * np.cos(v), color=ORANGE, alpha=0.8, linewidth=0)
	_cube(ax, (0.53, 0, 0.07), (0.1, 0.12, 0.12), "#bfbfbf")                    # drogue mortar
	_cube(ax, (0.53, 0, -0.08), (0.1, 0.16, 0.14), "#9f9f9f")                   # main parachute bag
	pj, dj = cap.jets()
	for (x, y, z), d in zip(pj, dj):
		P_ = np.array([x, y, z])
		ax.scatter(*P_, s=14, color=INK, depthshade=False)
		ax.quiver(*P_, *(np.array([0, d[1], -d[2]]) * -0.13), color=ORANGE, lw=1.2, arrow_length_ratio=0.35)   # plume: opposite the force
	ax.scatter(0.47, 0.0, -0.22, s=25, color=AQUA, depthshade=False)           # static-pressure port
	notes = (((0.24, 0, 0.15), (-0.30, 0, 0.74), "payload (the product\nreturned): 60 kg"),
	         ((0.40, 0, 0.23), (0.33, 0, 0.86), "hydrazine tank,\n4 kg, for the jets"),
	         ((0.55, 0, 0.12), (0.80, 0, 0.80), "drogue mortar,\nmain parachute"),
	         ((1.45, 0, 0.36), (1.42, 0, 0.82), "bus: star tracker,\nnavigation, power"),
	         ((0.42, 0.226, 0.226), (-0.42, 0, 0.42), "8 jets of 10 N\nin 4 pods: roll\nand damping"),
	         ((0.0, 0, 0.0), (-0.45, 0, -0.12), "heat shield"),
	         ((0.21, 0, -0.205), (-0.22, 0, -0.72), "IMU, at the CG"),
	         ((0.36, 0, -0.17), (0.18, 0, -0.88), "flight computer,\nbattery"),
	         ((0.47, 0, -0.22), (0.55, 0, -0.72), "static-pressure\nport"),
	         ((0.64, 0, -0.3), (0.86, 0, -0.95), "separation ring"),
	         ((1.2, 0, -0.2), (1.35, 0, -0.82), "kick-stage tanks\n(5-14 kg left)"),
	         ((2.1, 0, 0.0), (2.05, 0, 0.5), "kick engine\n150 N"))
	for a, b, t in notes:
		ax.plot(*zip(a, b), color=STRUCT, lw=0.7)
		ax.text(*b, t, fontsize=8.5, color=INK, ha="center", va="center", zorder=20)
	ax.text2D(0.08, 0.12, "capsule 0.9 m across, 150 kg; bus (the launcher's kick stage) 1.2 m, 40 kg dry", transform=ax.transAxes, fontsize=9, color=INK2)
	# right: the block diagram
	bx = fig.add_axes([0.58, 0.05, 0.41, 0.9])
	bx.set_xlim(0, 1)
	bx.set_ylim(0, 1)
	bx.axis("off")
	from matplotlib.patches import Rectangle
	bx.add_patch(Rectangle((0.0, 0.79), 1.0, 0.2, fc=BLUE, alpha=0.05, ec=BLUE, lw=0.8, ls=(0, (4, 2))))
	bx.text(0.01, 0.965, "BUS (until separation)", fontsize=9, color=BLUE)
	_box2(bx, 0.04, 0.82, 0.24, 0.11, "star tracker +\nnavigation IMU")
	_box2(bx, 0.36, 0.82, 0.26, 0.11, "bus computer:\nstellar-inertial navigation")
	_box2(bx, 0.70, 0.82, 0.26, 0.11, "kick engine,\n8 x 5 N jets")
	_arrow2(bx, (0.28, 0.875), (0.36, 0.875))
	_arrow2(bx, (0.62, 0.875), (0.70, 0.875))
	bx.text(0.01, 0.745, "CAPSULE", fontsize=9, color=INK)
	_box2(bx, 0.04, 0.55, 0.24, 0.12, "IMU\n(gyros +\naccelerometers)")
	_box2(bx, 0.04, 0.36, 0.24, 0.12, "static-pressure\nsensor")
	_box2(bx, 0.36, 0.36, 0.28, 0.31, "flight computer\n(cap_gnc.c)\n\nsequencing\nnavigation\nentry guidance\nattitude control\njet selection", fc="#f4f8fd", ec=BLUE)
	_box2(bx, 0.72, 0.57, 0.25, 0.1, "8 x 10 N jets,\nlatch valve")
	_box2(bx, 0.72, 0.43, 0.25, 0.1, "pyros: separation,\ndrogue, main")
	_box2(bx, 0.72, 0.29, 0.25, 0.1, "kick engine on/off\n(via the bus)")
	_box2(bx, 0.36, 0.13, 0.28, 0.12, "radio beacon + telemetry\n(silent in the blackout)")
	_box2(bx, 0.04, 0.13, 0.24, 0.12, "battery\n(power after separation)")
	_arrow2(bx, (0.28, 0.61), (0.36, 0.61))
	_arrow2(bx, (0.28, 0.42), (0.36, 0.42))
	for y in (0.62, 0.48, 0.34):
		_arrow2(bx, (0.64, min(max(y, 0.38), 0.62)), (0.72, y))
	bx.text(0.82, 0.255, "", fontsize=1)
	_arrow2(bx, (0.50, 0.36), (0.50, 0.25))
	_arrow2(bx, (0.49, 0.82), (0.49, 0.67), color=BLUE, text="state vector + attitude,\nhanded over at separation", off=(0.17, -0.01), ls=(0, (4, 2)))
	bx.plot([0.97, 0.995, 0.995], [0.34, 0.34, 0.80], color=BLUE, lw=1.2, ls=(0, (4, 2)))
	_arrow2(bx, (0.995, 0.80), (0.96, 0.82), color=BLUE)
	bx.text(0.5, 0.03, "what each step of the mission uses: before separation the bus navigates and burns; after it the capsule is alone",
	        ha="center", fontsize=8.5, color=INK2)
	plt.imsave(path, _grab(fig))


# ---------------------------------------------------------------------------------------------------------------
def _load(path):
	r = list(csv.DictReader(open(path)))
	return {k: np.array([float(x[k]) for x in r]) for k in r[0]}


def sketch_mission(path, csvp, tgt=(-30.9, 135.0)):
	"""the return from the deorbit burn to the landing, seen from near the orbit plane's normal; altitude drawn 4x"""
	d = _load(csvp)
	k = d["t_s"] > d["t_s"][np.argmax(d["mode"] >= 1)] - 400
	lat, lon, h, m = np.radians(d["lat_deg"][k]), np.radians(d["lon_deg"][k]), d["alt_km"][k], d["mode"][k]
	R, ex = 6371.0, 4.0
	rr = R + ex * h
	P = np.stack([rr * np.cos(lat) * np.cos(lon), rr * np.cos(lat) * np.sin(lon), rr * np.sin(lat)])
	n = np.cross(P[:, 0], P[:, -1])
	n /= np.linalg.norm(n)
	mid = P[:, len(h) // 2] / np.linalg.norm(P[:, len(h) // 2])
	vd = math.cos(math.radians(28)) * n + math.sin(math.radians(28)) * mid      # tilt the view 28 deg toward the path
	vd /= np.linalg.norm(vd)
	el, az = math.degrees(math.asin(vd[2])), math.degrees(math.atan2(vd[1], vd[0]))
	fig = plt.figure(figsize=(11, 11), dpi=100)
	ax = fig.add_axes([0, 0, 1, 1], projection="3d")
	ax.computed_zorder = False
	u, v = np.mgrid[0:2 * np.pi:90j, 0:np.pi:45j]
	ax.plot_surface(R * np.cos(u) * np.sin(v), R * np.sin(u) * np.sin(v), R * np.cos(v), color=EARTH, alpha=0.3, linewidth=0, zorder=0, shade=False)

	def visible(Q):
		Qn = np.linalg.norm(Q, axis=0)
		proj = np.sqrt(np.maximum(Qn ** 2 - (vd @ Q) ** 2, 0))
		return (vd @ Q > 0) | (proj > R)

	def line(Q, hidden=True, **kw):
		vis = visible(Q)
		Qv, Qh = Q.copy(), Q.copy()
		Qv[:, ~vis] = np.nan
		Qh[:, vis] = np.nan
		ax.plot(*Qv, zorder=5, **kw)
		if hidden:
			ax.plot(*Qh, zorder=1, **dict(kw, alpha=0.25, lw=0.8))
	for la in range(-75, 76, 15):                     # graticule
		t = np.linspace(0, 2 * np.pi, 180)
		Q = R * np.stack([math.cos(math.radians(la)) * np.cos(t), math.cos(math.radians(la)) * np.sin(t), np.full_like(t, math.sin(math.radians(la)))])
		line(Q, hidden=False, color=STRUCT, lw=0.6)
	for lo in range(0, 360, 15):
		t = np.linspace(-np.pi / 2, np.pi / 2, 90)
		Q = R * np.stack([np.cos(t) * math.cos(math.radians(lo)), np.cos(t) * math.sin(math.radians(lo)), np.sin(t)])
		line(Q, hidden=False, color=STRUCT, lw=0.6)
	segs = ((0, INK2, 1.6), (1, ORANGE, 3.5), (2, INK2, 1.6), (3, BLUE, 1.8), (4, AQUA, 3.0), (5, AQUA, 3.0), (6, INK, 2), (7, INK, 2))
	for mode, col, lw in segs:
		kk = np.where(m == mode)[0]
		if len(kk):
			kk = np.r_[kk, min(kk[-1] + 1, len(m) - 1)]
			line(P[:, kk], color=col, lw=lw)
	blk = d["blackout"][k] > 0
	if blk.any():
		Q = P[:, blk] * 1.006
		ax.plot(*Q, color="#7a3db8", lw=7, alpha=0.35, zorder=4)
	tl, tn = np.radians(tgt[0]), np.radians(tgt[1])
	T = R * np.array([math.cos(tl) * math.cos(tn), math.cos(tl) * math.sin(tn), math.sin(tl)])
	ax.scatter(*T, s=60, color=ORANGE, depthshade=False, zorder=6)
	# the 120 km shell, as a reference circle in the orbit plane
	e1 = mid - np.dot(mid, n) * n
	e1 /= np.linalg.norm(e1)
	e2 = np.cross(n, e1)
	t = np.linspace(0, 2 * np.pi, 300)
	line((R + ex * 120) * (np.outer(e1, np.cos(t)) + np.outer(e2, np.sin(t))), color=STRUCT, lw=0.8, ls=(0, (3, 3)))

	def label(Q, text, out=1.07, col=INK, **kw):
		ax.text(*(Q * out), text, color=col, fontsize=10, zorder=10, **kw)
	kb = np.where(m == 1)[0]
	label(P[:, kb[len(kb) // 2]], "deorbit burn\n141 m/s in 187 s", ha="left")
	ks = np.where(m == 2)[0]
	label(P[:, ks[-1]], "bus separates", out=1.04, ha="left")
	k3 = np.where(m == 3)[0]
	label(P[:, k3[len(k3) // 2]], "coast, 31 min:\nturned heat shield first", ha="left")
	ke = np.where((m >= 3) & (h < 120))[0][0]
	label(P[:, ke], "entry interface\n(120 km)", out=1.05, ha="right")
	if blk.any():
		kk = np.where(blk)[0]
		label(P[:, kk[len(kk) // 2]], "plasma\nblackout", col="#7a3db8", out=1.06, ha="right")
	label(T, "drogue, main,\nlanding", out=1.03, ha="right")
	ax.text2D(0.30, 0.255, "altitude drawn 4x; dotted circle: 120 km; grid every 15°", transform=ax.transAxes, color=INK2, fontsize=9)
	_setup3(ax, 7600, el, az, (0, 0, 0))
	plt.imsave(path, _grab(fig))


def chart_timeline(path, csvp):
	d = _load(csvp)
	k = (d["mode"] >= 3) & (d["alt_km"] < 120)
	t = d["t_s"][k] - d["t_s"][k][0]
	fig, axs = plt.subplots(3, 2, figsize=(13, 9), sharex=True)
	axs[0, 0].plot(t, d["alt_km"][k], color=BLUE, lw=2)
	axs[0, 0].set_ylabel("altitude [km]", color=INK)
	axs[0, 1].plot(t, d["v_air_mps"][k] / 1e3, color=BLUE, lw=2)
	axs[0, 1].set_ylabel("speed relative to the air [km/s]", color=INK)
	axs[1, 0].plot(t, d["aero_g"][k], color=ORANGE, lw=2)
	axs[1, 0].set_ylabel("deceleration [g]", color=INK)
	axs[1, 1].plot(t, d["heat_wcm2"][k], color=ORANGE, lw=2)
	axs[1, 1].set_ylabel("stagnation heat flux [W/cm²]", color=INK)
	bk = d["blackout"][k] > 0
	for ax in axs.ravel():
		if bk.any():
			ax.axvspan(t[bk][0], t[bk][-1], color="#7a3db8", alpha=0.07, lw=0)
	axs[0, 0].text(t[bk][0] + 5 if bk.any() else 0, 100, "blackout", color="#7a3db8", fontsize=9)
	ax = axs[2, 0]
	g = (d["mode"][k] >= 4) & (d["mode"][k] <= 5)
	ax.plot(t[g], d["bank_cmd_deg"][k][g], color=INK2, lw=1.2, ls=(0, (4, 2)), label="commanded")
	ax.plot(t[g], d["bank_deg"][k][g], color=BLUE, lw=1.6, label="flown")
	ax.axhline(0, color=STRUCT, lw=0.8)
	ax.set_ylabel("bank angle [deg]", color=INK)
	ax.legend(fontsize=8.5, frameon=False)
	ax = axs[2, 1]
	gg = (d["mode"][k] == 4) & (d["cross_db_km"][k] > 0)
	ax.fill_between(t[gg], -d["cross_db_km"][k][gg], d["cross_db_km"][k][gg], color=BLUE, alpha=0.08, lw=0)
	ax.plot(t[gg], d["cross_km"][k][gg], color=INK, lw=1.8, label="target's crossrange")
	ax.plot(t[gg], d["cross_db_km"][k][gg], color=BLUE, lw=1, ls=(0, (4, 2)), label="corridor")
	ax.plot(t[gg], -d["cross_db_km"][k][gg], color=BLUE, lw=1, ls=(0, (4, 2)))
	ax.set_ylabel("crossrange [km]", color=INK)
	ax.legend(fontsize=8.5, frameon=False)
	for ax in axs[2]:
		ax.set_xlabel("time from entry interface (120 km) [s]", color=INK)
	for ax in axs.ravel():
		_style(ax)
	fig.tight_layout()
	fig.savefig(path, dpi=110)
	plt.close(fig)


def chart_footprint(path, root, cases):
	fig, ax = plt.subplots(figsize=(10.5, 6.5))
	for name, lab, col, mk in cases:
		p = os.path.join(root, name, "summary.txt")
		if not os.path.exists(p):
			continue
		line = [x for x in open(p) if x.startswith("landing:")][0]
		n = float(line.split("(")[1].split(" km north")[0])
		e = float(line.split("north, ")[1].split(" km east")[0])
		ax.scatter([e], [n], s=70, color=col, marker=mk, zorder=5, label="%s: %.1f km" % (lab, math.hypot(n, e)))
	ax.set_xlim(-12, 12)
	ax.set_ylim(-12, 12)
	for rad in (1, 5, 10):
		ph = np.linspace(0, 2 * math.pi, 100)
		ax.plot(rad * np.cos(ph), rad * np.sin(ph), color=STRUCT, lw=0.8)
		ax.text(rad * 0.72, rad * 0.72, "%d km" % rad, color=INK2, fontsize=8)
	ax.scatter([0], [0], s=120, color=ORANGE, marker="+", zorder=6)
	ax.set_aspect("equal")
	ax.set_xlabel("east of the target [km]", color=INK)
	ax.set_ylabel("north of the target [km]", color=INK)
	ax.set_title("Where each case landed", color=INK, fontsize=10.5, loc="left")
	ax.legend(fontsize=8.5, frameon=False, loc="upper left", bbox_to_anchor=(1.01, 1.0))
	_style(ax)
	fig.tight_layout()
	fig.savefig(path, dpi=110)
	plt.close(fig)


FOOTPRINT = (("nominal", "nominal", INK, "o"), ("guided_rho20", "air 20 % denser", BLUE, "o"),
             ("guided_rhom20", "air 20 % thinner", BLUE, "P"), ("guided_wave", "density waves ±15 %", BLUE, "X"),
             ("guided_dvm2", "burn 2 % short", ORANGE, "s"), ("imu_nav", "IMU navigation (nav grade)", AQUA, "^"),
             ("imu_tac", "IMU navigation (tactical)", AQUA, "^"), ("wind15", "15 m/s west wind", INK2, "D"),
             ("steep", "steep entry, -2.5°", INK2, "v"))


if __name__ == "__main__":
	sketch_capsule(os.path.join(HERE, "entry_capsule.png"))
	sketch_bank(os.path.join(HERE, "entry_bank.png"))
	chart_aero(os.path.join(HERE, "entry_aero.png"))
	chart_corridor(os.path.join(HERE, "entry_corridor.png"))
	sketch_inside(os.path.join(HERE, "entry_inside.png"))
	if len(sys.argv) > 1:
		root = sys.argv[1]
		sketch_mission(os.path.join(HERE, "entry_mission.png"), os.path.join(root, "nominal", "trajectory.csv"))
		chart_timeline(os.path.join(HERE, "entry_timeline.png"), os.path.join(root, "nominal", "trajectory.csv"))
		chart_footprint(os.path.join(HERE, "entry_footprint.png"), root, FOOTPRINT)
