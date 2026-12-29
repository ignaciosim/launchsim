#!/usr/bin/env python3
"""Figures for README chapter 13 (the spaceplane demonstrator, step 10).

  python3 docs/spaceplane_sketches.py

spaceplane_chain.png      the whole mission, launch to rollout, as a flight profile with the phases and who flies each
spaceplane_vehicle.png    3D: the vehicle deployed (surfaces, CG, gear) and folded inside the launcher's fairing
spaceplane_newtonian.png  3D: hypersonic surface pressure (Newtonian) at alpha 25 deg: windward belly, shadowed rudder
spaceplane_aero.png       the two aerodynamic regimes vs angle of attack: lift, L/D, pitching moment, trim ranges
spaceplane_modes.png      the linear modes vs airspeed: the lightly damped fast modes, the lateral phugoid going unstable
spaceplane_avionics.png   the avionics architecture drawn around the heat shield: inside, through the skin, when each unit works
spaceplane_avionics_phases.png  which sensors, links and effectors work from orbit to the stop, with the heating and blackout
spaceplane_avionics_layout.png  3D: where each unit sits, against the estimated entry temperatures
spaceplane_surfaces.png   3D: the seven control surfaces, their signs and mixing, effectiveness subsonic and hypersonic
spaceplane_rcs.png        3D: the 12 reaction jets, which way each pushes, and which jets make which moment
taem_geometry.png         plan view of TAEM: the heading-alignment circle, the legs of the range to go, an S-turn
"""
import math
import os
import sys
import textwrap

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "lv"))
import spaceplane as sp  # noqa: E402

BLUE, ORANGE, AQUA, RED = "#257de0", "#f47230", "#00b894", "#c0392b"
INK, INK2, STRUCT = "#191919", "#666666", "#b8b8b8"
SKIN = "#d4d4d4"


def _setup3(ax, lim, elev, azim, c=(0, 0, 0)):
	ax.set_box_aspect((1, 1, 1))
	for f, ci in zip((ax.set_xlim, ax.set_ylim, ax.set_zlim), c):
		f(ci - lim, ci + lim)
	ax.view_init(elev=elev, azim=azim)
	ax.set_proj_type("ortho")
	ax.set_axis_off()


def _style(ax):
	ax.tick_params(colors=INK2, labelsize=9)
	for s in ("top", "right"):
		ax.spines[s].set_visible(False)
	for s in ("left", "bottom"):
		ax.spines[s].set_color(STRUCT)


def _body_quads(ns=40, nphi=48, x0=0.0):
	s = (1 - np.cos(np.linspace(0, math.pi, ns))) / 2
	phi = np.linspace(0, 2 * math.pi, nphi + 1)
	S, PH = np.meshgrid(s, phi, indexing="ij")
	y, z = sp._ring(S, PH)
	X = S * sp.LENGTH + x0
	P = np.stack([X, y, z], -1)
	return [[P[i, j], P[i, j + 1], P[i + 1, j + 1], P[i + 1, j]] for i in range(ns - 1) for j in range(nphi)]   # outward


def _draw_vehicle(ax, x0=0.0, folded=False, defl=None, colors=None, alpha=0.95):
	q = _body_quads(x0=x0)
	ax.add_collection3d(Poly3DCollection(q, facecolors=SKIN, edgecolor="none", alpha=alpha, shade=True,
	                                     lightsource=matplotlib.colors.LightSource(azdeg=225, altdeg=45)))
	for name, c in sp.surfaces(defl, folded=folded):
		c = np.array(c) + np.array([x0, 0, 0])
		col = (colors or {}).get(name.split("_")[0][:4], BLUE)
		ax.add_collection3d(Poly3DCollection([c], facecolor=col, edgecolor=INK2, lw=0.4, alpha=0.9))


def sketch_vehicle(path):
	fig = plt.figure(figsize=(15, 6.2), dpi=110)
	ax = fig.add_axes([0.0, 0.0, 0.52, 1.0], projection="3d")
	_setup3(ax, 1.0, 26, -125, c=(1.0, 0, 0.25))
	cols = {"fin": "#9ec5f0", "flap": BLUE, "bflr": ORANGE, "bfll": ORANGE, "bfur": AQUA, "bful": AQUA, "rud": "#8e44ad"}
	_draw_vehicle(ax, colors=cols)
	g = sp.GEAR
	for (xf, y) in (g["nose"], (g["main"][0], g["main"][1]), (g["main"][0], -g["main"][1])):
		x = xf * sp.LENGTH
		zb = sp.section(xf)[1]
		ax.plot([x, x], [y, y], [zb, g["z"]], color=INK, lw=2)
		ax.scatter([x], [y], [g["z"]], color=INK, s=25)
	ax.scatter([sp.X_CG], [0], [0], color=RED, s=40, depthshade=False)
	from matplotlib.patches import Patch
	from matplotlib.lines import Line2D
	hd = [Patch(fc=BLUE, label="wing flaps (elevons) on the canted fins: pitch, roll"),
	      Patch(fc=ORANGE, label="lower body flaps (down only): pitch trim; with the upper ones, speedbrake"),
	      Patch(fc=AQUA, label="upper body flaps (up only)"), Patch(fc="#8e44ad", label="all-movable rudder"),
	      Patch(fc="#9ec5f0", label="fixed fins (fold flat for launch)"),
	      Line2D([], [], marker="o", color="w", markerfacecolor=RED, markersize=8, label="CG = aerodynamic reference point (54 % of the length)"),
	      Line2D([], [], marker="o", color=INK, lw=2, label="tricycle landing gear (down)")]
	ax.legend(handles=hd, loc="lower left", frameon=False, fontsize=8.5, bbox_to_anchor=(0.02, 0.0))
	ax.text2D(0.03, 0.95, "Deployed: 1.95 m long, 1.6 m across the fins, 210 kg", transform=ax.transAxes, fontsize=10, color=INK)
	ax2 = fig.add_axes([0.5, 0.05, 0.5, 0.9], projection="3d")
	_setup3(ax2, 1.3, 14, -62, c=(2.0, 0, 0))
	x0 = 3.15 - sp.LENGTH
	xs = np.r_[np.linspace(0.02, 1.5, 30), 3.2]
	r = np.r_[0.6 * np.sqrt(1 - (1 - np.linspace(0.02, 1.5, 30) / 1.5) ** 2), 0.6]
	ph = np.linspace(0, math.pi, 30)
	X, P = np.meshgrid(xs, ph)
	R = np.tile(r, (len(ph), 1))
	ax2.plot_surface(X, R * np.cos(P), R * np.sin(P), color=STRUCT, alpha=0.10, linewidth=0)
	for sg in (1, -1):
		ax2.plot(xs, 0 * xs, sg * r, color=INK2, lw=0.8)
	t = np.linspace(0, 2 * math.pi, 90)
	ax2.plot(0 * t + 3.2, 0.6 * np.cos(t), 0.6 * np.sin(t), color=INK2, lw=0.8)
	X2, P2 = np.meshgrid([3.2, 3.9], np.linspace(0, 2 * math.pi, 40))
	ax2.plot_surface(X2, 0.6 * np.cos(P2), 0.6 * np.sin(P2), color="#dcdcdc", alpha=0.5, linewidth=0)
	_draw_vehicle(ax2, x0=x0, folded=True, colors=cols)
	ax2.text(0.6, 0, 0.85, "fairing: 1.2 m outside, ~1.06 m usable (ASSUMED)", fontsize=8.5, color=INK)
	ax2.text(1.2, 0, -1.05, "fins folded flat over the back, rudder folded sideways", fontsize=8.5, color=INK)
	ax2.text(3.3, 0, -0.75, "stage 2", fontsize=8.5, color=INK2)
	fig.savefig(path, dpi=110, bbox_inches="tight")
	plt.close(fig)


def sketch_newtonian(path, alpha=25.0):
	"""surface pressure Cp / Cp_max on the body and the plates, with the body's shadow"""
	a = math.radians(alpha)
	vs = np.array([-math.cos(a), 0.0, -math.sin(a)])         # direction of motion, structural axes
	fig = plt.figure(figsize=(14, 6.2), dpi=110)
	cmap = plt.get_cmap("inferno")
	for k, (elev, azim, title) in enumerate(((-38, -60, "from below and ahead: the windward belly and nose carry the load"),
	                                         (14, -100, "from the side, slightly above: the rudder and upper flaps sit in the body's shadow"))):
		ax = fig.add_axes([k * 0.48, 0.05, 0.5, 0.88], projection="3d")
		_setup3(ax, 1.05, elev, azim, c=(1.0, 0, 0))
		q = np.array(_body_quads(60, 64))
		n = np.cross(q[:, 2] - q[:, 0], q[:, 3] - q[:, 1])
		n = n / np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
		c = n @ vs
		cp = np.where(c > 0, c * c, 0.0)
		ax.add_collection3d(Poly3DCollection(list(q), facecolors=cmap(0.15 + 0.85 * cp), edgecolor="none"))
		for name, cc in sp.surfaces():
			cc = np.array(cc)
			cen, nn, _ = sp._plate(cc, [0, 0, 1])
			best = max(nn @ vs, -nn @ vs)
			sh = sp._shadowed(cen[None, :], vs)[0]
			val = 0.0 if sh else best ** 2
			ax.add_collection3d(Poly3DCollection([cc], facecolor=cmap(0.15 + 0.85 * val), edgecolor=AQUA if sh else INK2,
			                                     lw=1.6 if sh else 0.4, hatch="//" if sh else None))
		ax.text2D(0.02, 0.97, title, transform=ax.transAxes, fontsize=9.5, color=INK)
		ax.quiver(-0.55, 0, -0.45, 0.4 * math.cos(a), 0, 0.4 * math.sin(a), color=BLUE, lw=2)
		ax.text(-0.75, 0, -0.62, "air, %.0f deg" % alpha, color=BLUE, fontsize=9)
	cax = fig.add_axes([0.35, 0.04, 0.3, 0.025])
	sm = matplotlib.cm.ScalarMappable(cmap=matplotlib.colors.ListedColormap(cmap(np.linspace(0.15, 1, 64))), norm=plt.Normalize(0, 1))
	cb = fig.colorbar(sm, cax=cax, orientation="horizontal")
	cb.set_label("surface pressure Cp / Cp_max (Newtonian), alpha %.0f deg; outlined green and hatched: in the body's shadow" % alpha, fontsize=9, color=INK2)
	fig.savefig(path, dpi=110, bbox_inches="tight")
	plt.close(fig)


def chart_aero(path):
	tabs = sp.hypersonic_tables()
	fig, axs = plt.subplots(1, 3, figsize=(15, 4.6), dpi=110)
	al = np.arange(-5, 30.01, 0.5)
	sub = np.array([sp.sub_coeffs(a, 0, {}) for a in al])
	ar = np.radians(al)
	CL = -sub[:, 2] * np.cos(ar) + sub[:, 0] * np.sin(ar)
	CD = -sub[:, 0] * np.cos(ar) - sub[:, 2] * np.sin(ar)
	ah = np.arange(5, 55.01, 1.0)
	hy = np.array([sp.hyp_coeffs(a, 0, {}, tabs) for a in ah])
	arh = np.radians(ah)
	CLh = -hy[:, 2] * np.cos(arh) + hy[:, 0] * np.sin(arh)
	CDh = -hy[:, 0] * np.cos(arh) - hy[:, 2] * np.sin(arh)
	ax = axs[0]
	ax.plot(al, CL, color=BLUE, lw=2, label="subsonic (TM-4302 wind tunnel)")
	ax.plot(ah, CLh, color=ORANGE, lw=2, label="hypersonic (Newtonian, M 20)")
	ax.set_xlabel("angle of attack [deg]", color=INK2)
	ax.set_title("lift coefficient", color=INK, fontsize=10)
	ax.legend(frameon=False, fontsize=8.5)
	ax = axs[1]
	ax.plot(al[al > 2], (CL / CD)[al > 2], color=BLUE, lw=2)
	ax.plot(ah, CLh / CDh, color=ORANGE, lw=2)
	ax.annotate("3.17 at 13.5 deg", (13.5, 3.17), (17, 3.3), fontsize=8.5, color=BLUE)
	ax.annotate("published hypersonic\ntrimmed L/D 1.4", (22, 1.4), (30, 2.2), fontsize=8.5, color=ORANGE,
	            arrowprops=dict(arrowstyle="-", color=ORANGE, lw=0.8))
	ax.set_xlabel("angle of attack [deg]", color=INK2)
	ax.set_title("lift-to-drag ratio", color=INK, fontsize=10)
	ax = axs[2]
	ax.plot(al, sub[:, 4], color=BLUE, lw=2, label="subsonic, surfaces neutral")
	for d, ls in ((-10, "--"), (10, ":")):
		ax.plot(al, [sp.sub_coeffs(a, 0, {"wfl": d, "wfr": d})[4] for a in al], color=BLUE, lw=1, ls=ls,
		        label="elevons %+d deg" % d)
	ax.plot(ah, hy[:, 4], color=ORANGE, lw=2, label="hypersonic, surfaces neutral")
	up = np.array([sp.hyp_coeffs(a, 0, {"wfl": -30, "wfr": -30}, tabs)[4] for a in ah])
	dn = np.array([sp.hyp_coeffs(a, 0, {"bfll": 30, "bflr": 30}, tabs)[4] for a in ah])
	ax.fill_between(ah, dn, up, color=ORANGE, alpha=0.15, lw=0, label="hypersonic control range")
	ax.axhline(0, color=STRUCT, lw=0.8)
	z = ah[np.argmin(np.abs(dn[:30]))], ah[np.argmin(np.abs(up))]
	ax.axvspan(z[0], z[1], color=ORANGE, alpha=0.08)
	ax.text(z[0] + 0.5, 0.035, "hypersonic\ntrim range\n%.0f-%.0f deg" % z, fontsize=8, color=ORANGE)
	ax.set_ylim(-0.06, 0.06)
	ax.set_xlabel("angle of attack [deg]", color=INK2)
	ax.set_title("pitching moment about the CG (nose up +)", color=INK, fontsize=10)
	ax.legend(frameon=False, fontsize=7.5, loc="lower left")
	for a in axs:
		_style(a)
	fig.tight_layout()
	fig.savefig(path, dpi=110)
	plt.close(fig)


def chart_modes(path):
	Vs = np.arange(70, 171, 5)
	rows = []
	for V in Vs:
		a, de, gam, lo, la = sp.modes(float(V), 1500.0)
		rows.append((a, lo, la))
	fig, axs = plt.subplots(1, 2, figsize=(14, 4.8), dpi=110)
	ax = axs[0]
	for k, (a, lo, la) in enumerate(rows):
		c = plt.get_cmap("viridis")(k / (len(rows) - 1))
		ax.scatter(lo.real, lo.imag / (2 * math.pi), color=c, marker="o", s=18)
		ax.scatter(la.real, la.imag / (2 * math.pi), color=c, marker="^", s=22)
	ax.axvline(0, color=RED, lw=0.8)
	ax.set_xlabel("real part [1/s] (right of the red line: unstable)", color=INK2)
	ax.set_ylabel("frequency [Hz]", color=INK2)
	ax.set_title("eigenvalues, 70 (purple) to 170 m/s (yellow), 1.5 km: o longitudinal, ^ lateral", color=INK, fontsize=9.5)
	ax.text(-1.0, 1.32, "Dutch roll", fontsize=8.5, color=INK2)
	ax.text(-1.2, 0.85, "short period", fontsize=8.5, color=INK2)
	ax = axs[1]
	z = lambda ev, lo_hz, hi_hz: [(-e.real / abs(e)) for e in ev if lo_hz <= e.imag / (2 * math.pi) <= hi_hz] or [np.nan]
	ax.plot(Vs, [z(r[1], 0.4, 3)[0] for r in rows], color=BLUE, lw=2, label="short period")
	ax.plot(Vs, [z(r[2], 0.4, 3)[0] for r in rows], color=ORANGE, lw=2, label="Dutch roll")
	ax.plot(Vs, [z(r[2], 0.005, 0.3)[0] for r in rows], color=RED, lw=2, label="lateral phugoid (roll-spiral)")
	ax.axhline(0, color=STRUCT, lw=0.8)
	ax2 = ax.twiny()
	ax2.set_xlim(ax.get_xlim())
	ax2.set_xticks(Vs[::4])
	ax2.set_xticklabels(["%.1f" % rows[i][0] for i in range(0, len(Vs), 4)], fontsize=8, color=INK2)
	ax2.set_xlabel("trim angle of attack [deg]", color=INK2, fontsize=9)
	ax.set_xlabel("airspeed [m/s]", color=INK2)
	ax.set_ylabel("damping ratio", color=INK2)
	ax.legend(frameon=False, fontsize=8.5)
	for a in (axs[0], ax):
		_style(a)
	fig.tight_layout()
	fig.savefig(path, dpi=110)
	plt.close(fig)


def chart_chain(path):
	"""a schematic flight profile (not to scale in range) with the phases"""
	fig, ax = plt.subplots(figsize=(15, 5.2), dpi=110)
	ax.set_axis_off()
	ax.set_xlim(0, 15)
	ax.set_ylim(-1.9, 5.6)
	ax.plot([0, 13.6], [0, 0], color=STRUCT, lw=1)
	ph = [(0.2, 1.8, "1 launch", "the launcher's GNC (ch. 5-6);\nthe spaceplane is cargo, fins folded", INK2),
	      (1.8, 3.6, "2 orbit", "separate, deploy the fins,\ncircularise (57 m/s), mission;\nRCS + star tracker attitude", INK2),
	      (3.6, 5.0, "3 deorbit", "retro burn ~110 m/s,\nflip to nose first, alpha 25 deg", INK2),
	      (5.0, 8.1, "4 entry (M 25-3)", "bank-angle steering (as the capsule)\nRCS blending into the flaps;\nplasma blackout", ORANGE),
	      (8.1, 10.4, "5 TAEM (M 3-0.5)", "energy management: heading-\nalignment cone, speedbrake", AQUA),
	      (10.4, 12.6, "6 approach + landing", "steep glide (-18 deg), pre-flare,\nflare, gear down, touchdown 65 m/s", BLUE),
	      (12.6, 13.9, "7 rollout", "brakes,\nnose-wheel steering", BLUE)]
	x = np.linspace(0.2, 13.9, 400)
	y = np.interp(x, [0.2, 1.0, 1.8, 3.6, 5.0, 6.0, 8.1, 10.4, 12.0, 12.6, 13.9], [0, 4.6, 5.0, 5.0, 4.6, 3.0, 1.6, 0.8, 0.12, 0, 0])
	ax.plot(x, y, color=INK, lw=2)
	for k, (x0, x1, name, text, c) in enumerate(ph):
		ax.axvspan(x0, x1, ymin=0.08, ymax=1, color=c, alpha=0.06)
		ax.text((x0 + x1) / 2, 5.4, name, ha="center", fontsize=9.5, color=c if c != INK2 else INK, weight="bold")
		yt = -0.2 if k % 2 == 0 else -1.05
		ax.plot([(x0 + x1) / 2] * 2, [0, yt + 0.05], color=STRUCT, lw=0.6)
		ax.text((x0 + x1) / 2, yt, text, ha="center", va="top", fontsize=7.8, color=INK2)
	for xv, lab in ((1.8, "400 km"), (5.0, "120 km\nentry interface"), (8.1, "~25 km\nM 3"), (10.4, "~4 km"), (12.6, "touchdown")):
		ax.text(xv, np.interp(xv, x, y) + 0.15, lab, fontsize=8, color=INK, ha="center")
	ax.text(13.95, 2.4, "this step: the vehicle\nand its aerodynamics,\nflying qualities,\nthe launch; then\n6, 5, 4, end to end",
	        fontsize=8.5, color=INK, ha="left")
	fig.savefig(path, dpi=110, bbox_inches="tight")
	plt.close(fig)


def _box(ax, x, y, w, h, text, fc="white", ec=INK2, fs=8.2):
	from matplotlib.patches import FancyBboxPatch
	ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.005,rounding_size=0.012", fc=fc, ec=ec, lw=1.1))
	ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=fs, color=INK)


def _arr(ax, a, b, color=INK2, ls="-"):
	ax.annotate("", xy=b, xytext=a, arrowprops=dict(arrowstyle="-|>", color=color, lw=1.1, ls=ls, shrinkA=1, shrinkB=1))


def chart_avionics(path):
	"""the architecture drawn around the heat shield: what lives inside, what must pass through the skin, and when each works"""
	fig, ax = plt.subplots(figsize=(16, 9.6), dpi=105)
	ax.set_axis_off()
	ax.set_xlim(0, 1)
	ax.set_ylim(0, 1)
	XL, XR = 0.205, 0.795                                    # the skin, left (sensors) and right (effectors)
	for x in (XL, XR):
		ax.plot([x, x], [0.06, 0.93], color=HOT, lw=2.2, ls=(0, (6, 3)), zorder=0)
	ax.text(XL - 0.005, 0.955, "skin + heat shield", color=HOT, fontsize=9, ha="right", weight="bold")
	ax.text(XR + 0.005, 0.955, "skin + heat shield", color=HOT, fontsize=9, ha="left", weight="bold")
	ax.text(0.5, 0.955, "inside: insulated structure, avionics kept below ~60 C (the heat soaks in for an hour after landing)",
	        ha="center", fontsize=9, color=INK)
	ax.text(0.01, 0.5, "outside in entry:\nplasma at up to\n~2100 K (nose cap)\n~1300 K (belly)\n\nno radio from\n~90 to ~45 km", fontsize=8.6,
	        color=HOT, va="center")
	# the two buses
	BA, BB = (0.33, 0.345), (0.655, 0.67)
	ax.plot([BA[0], BA[0], BB[1], BB[1]], [0.10, 0.905, 0.905, 0.10], color="#5b6b7b", lw=1.6, zorder=1)
	ax.plot([BA[1], BA[1], BB[0], BB[0]], [0.10, 0.885, 0.885, 0.10], color="#a3afbb", lw=1.6, zorder=1)
	ax.text(0.5, 0.913, "bus A", fontsize=8.4, color="#5b6b7b", ha="center")
	ax.text(0.5, 0.862, "bus B  (dual-redundant command/response bus, MIL-STD-1553B class: every unit on both)", fontsize=8.4,
	        color="#7b8794", ha="center")

	def stub(y, side):
		xs = BA if side == "L" else BB
		x0 = 0.30 if side == "L" else 0.70
		for x, c in zip(xs, ("#5b6b7b", "#a3afbb")):
			ax.plot([x0, x], [y, y], color=c, lw=1.0, zorder=1)
			ax.scatter([x], [y], s=10, color=c, zorder=2)

	sens = [("star tracker", "behind a door: closed before entry", "orbit, deorbit"),
	        ("flush air data", "9 pressure ports in the C/SiC nose cap", "below M 5"),
	        ("landing-aid receiver", "angle + range to the runway; RF window", "last ~30 km"),
	        ("2 x radar altimeter", "RF-transparent tile windows", "below ~1.5 km"),
	        ("wheel speed, weight on wheels", "in the gear wells, doors sealed in entry", "on the runway"),
	        ("satellite navigation", "not fitted (a later decision)", "")]
	for k, (t, sub, use) in enumerate(sens):
		y = 0.80 - k * 0.125
		dashed = t.startswith("satellite")
		from matplotlib.patches import FancyBboxPatch
		ax.add_patch(FancyBboxPatch((0.115, y - 0.042), 0.185, 0.084, boxstyle="round,pad=0.004,rounding_size=0.01",
		                            fc="white" if dashed else "#eaf3fc", ec=STRUCT if dashed else BLUE, lw=1.1, ls="--" if dashed else "-"))
		ax.text(0.2075, y + 0.018, t, ha="center", fontsize=8.8, color=INK2 if dashed else INK, weight="bold")
		ax.text(0.2075, y - 0.006, sub, ha="center", fontsize=7.8, color=INK2)
		if use:
			ax.text(0.2075, y - 0.029, "works: " + use, ha="center", fontsize=7.8, color=BLUE)
			stub(y, "L")
	# inside
	_box(ax, 0.40, 0.66, 0.20, 0.15, "flight control computer A\ncommand lane + monitor lane:\na disagreement takes A offline\n"
	     "mode manager, navigation,\nguidance, control, FDIR, recorder", fc="#fdf0e8", ec=ORANGE, fs=8.2)
	_box(ax, 0.40, 0.46, 0.20, 0.15, "flight control computer B\nthe same, in hot standby:\nsame inputs, same software,\n"
	     "outputs ready to take over\nwithin one 60 Hz cycle", fc="#fdf0e8", ec=ORANGE, fs=8.2)
	ax.annotate("", xy=(0.47, 0.61), xytext=(0.47, 0.66), arrowprops=dict(arrowstyle="<|-|>", color=ORANGE, lw=1.2))
	ax.text(0.478, 0.635, "cross-channel link: state, health", fontsize=7.6, color=ORANGE, va="center")
	_box(ax, 0.40, 0.29, 0.20, 0.11, "3 x IMU on one plate at the CG\nthe only sensor that works\nthroughout: voted, as on the launcher",
	     fc="#eaf3fc", ec=BLUE, fs=8.2)
	_box(ax, 0.40, 0.12, 0.20, 0.11, "Li-ion battery, two power buses,\nsolid-state switches; hours to\n~2 days of mission (no solar)", fs=8.2)
	for y in (0.735, 0.535, 0.345):
		ax.plot([BA[1], 0.40], [y, y], color="#a3afbb", lw=1.0)
		ax.plot([0.60, BB[0]], [y, y], color="#a3afbb", lw=1.0)
	acts = [("7 x surface actuator", "electromechanical, 2 motors each,\none per computer", "from the first air"),
	        ("12 x RCS jet valves", "nozzles flush with the skin, 2 aft pods", "orbit to ~M 1 (yaw)"),
	        ("orbital engine", "150 N, nozzle in the base", "circularise, deorbit"),
	        ("gear: uplocks, brakes, steering", "doors: the biggest heat-shield openings", "below 90 m, runway"),
	        ("fin deploy, separation", "latches, pyros / motors", "once, in orbit"),
	        ("2 x S-band transponder", "antennas top and bottom", "except in the blackout")]
	for k, (t, sub, use) in enumerate(acts):
		y = 0.80 - k * 0.125
		col, ec = ("#e8f8f3", AQUA) if k < 5 else ("white", INK2)
		from matplotlib.patches import FancyBboxPatch
		ax.add_patch(FancyBboxPatch((0.70, y - 0.042), 0.19, 0.084, boxstyle="round,pad=0.004,rounding_size=0.01", fc=col, ec=ec, lw=1.1))
		ax.text(0.795, y + 0.018, t, ha="center", fontsize=8.8, color=INK, weight="bold")
		ax.text(0.795, y - 0.008, sub, ha="center", va="center", fontsize=7.6, color=INK2, linespacing=1.0)
		ax.text(0.795, y - 0.034, "works: " + use, ha="center", fontsize=7.8, color=AQUA if k < 5 else INK2)
		stub(y, "R")
	ax.text(0.905, 0.5, "outside: the hot\nsurfaces (lower\nflaps ~1300 K),\nnozzles, doors,\nantennas", fontsize=8.6, color=HOT, va="center")
	ax.text(0.01, 0.015, "Blue: sensors. Orange: computers. Green: actuators. Every unit talks on both buses; either computer can fly "
	        "with either bus. What crosses the dashed red line is a hole in the heat shield and is designed around entry: ports, windows,\n"
	        "doors, seals. Fail-safe in orbit, fail-operational from the deorbit burn to the stop (13.6). The phase-by-phase view is the "
	        "next figure; where the units sit is the one after.", fontsize=8.6, color=INK2)
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


HOT, WARM, COOL = "#d64541", "#f39c5a", "#e6e1d3"     # thermal-protection zones: >1600 K, 1000-1600 K, <1000 K


def _cuboid(ax, x0, x1, y0, y1, z0, z1, fc, ec=INK2, alpha=0.9, lw=0.5):
	v = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])
	f = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]]
	ax.add_collection3d(Poly3DCollection([v[i] for i in f], facecolor=fc, edgecolor=ec, lw=lw, alpha=alpha))


def _skin_point(xf, phi):
	y, z = sp._ring(np.array([xf]), np.array([phi]))
	return np.array([xf * sp.LENGTH, y[0], z[0]])


def _zone_skin(ax, alpha):
	q = np.array(_body_quads(44, 56))
	n = np.cross(q[:, 2] - q[:, 0], q[:, 3] - q[:, 1])
	n = n / np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
	cx = q[:, :, 0].mean(1)
	col = np.where(cx < 0.13, HOT, np.where(n[:, 2] < -0.35, WARM, COOL))
	ax.add_collection3d(Poly3DCollection(list(q), facecolors=list(col), edgecolor="none", alpha=alpha))
	for name, c in sp.surfaces():
		c = np.array(c)
		fc = WARM if name.startswith("bfl") else COOL
		ax.add_collection3d(Poly3DCollection([c], facecolor=fc, edgecolor=INK2, lw=0.4, alpha=min(1.0, alpha + 0.35)))
		if name.startswith("fin"):
			ax.plot(*np.array([c[0], c[3]]).T, color=HOT, lw=3.5, solid_capstyle="round")


# the units: number, name, where (body axes, m: x aft from the nose, y right, z up), how drawn
UNITS = [
	(1, "flush air data: 9 ports in the nose cap, tubes to transducers inside (alpha, beta, qbar below M 5)", "fads"),
	(2, "landing-aid antenna (angle + range to the runway transmitters), RF window in the belly tiles", (0.34, 0.0, -0.16)),
	(3, "2 x radar altimeter antennas behind RF-transparent tile windows: flare, touchdown", "ralt"),
	(4, "gear doors (nose, 2 main): the biggest holes in the heat shield; sealed, opened by spring below 90 m", "gear"),
	(5, "insulated avionics bay: the two flight computers, power distribution, recorders; kept < 60 C by mass and insulation", "bay"),
	(6, "3 x IMU on one stiff plate next to the CG (least lever-arm error, least flexing)", "imu"),
	(7, "Li-ion battery: the only power after separation (no solar arrays)", "batt"),
	(8, "star tracker behind a door in the leeward skin: closed before entry, never sees the plasma", (0.80, 0.0, 0.23)),
	(9, "S-band antennas, top and bottom: the top one, in the thinner leeward plasma, comes back first", "sband"),
	(10, "orbital-engine tank at the CG (the CG does not move as it empties), engine in the base", "oms"),
	(11, "payload bay with a top door (32 kg)", "pay"),
	(12, "12 x 5 N RCS jets in two aft pods, nozzles flush with the skin; their tank", "rcs"),
	(13, "7 surface actuators (electromechanical, 2 motors each) inside the cold aft frame; hinge gaps sealed", "ema"),
]


def _draw_units(ax, tags):
	def tag(n, p, dz=0.0):
		tags.append((n, (p[0], p[1], p[2] + dz)))
	for n, _, w in UNITS:
		if w == "fads":
			pts = [np.array([0.004, 0.0, 0.0])] + [_skin_point(xf, ph) for xf in (0.012, 0.035) for ph in (0, math.pi / 2, math.pi, 1.5 * math.pi)]
			for pnt in pts:
				ax.scatter(*pnt, color=BLUE, s=16, depthshade=False)
				ax.plot([pnt[0], 0.26], [pnt[1], 0.0], [pnt[2], -0.02], color=BLUE, lw=0.6)
			_cuboid(ax, 0.24, 0.32, -0.05, 0.05, -0.06, 0.02, "#eaf3fc", BLUE)
			tag(n, (0.0, 0.0, 0.0))
		elif w == "ralt":
			for y in (0.12, -0.12):
				_cuboid(ax, 0.70, 0.78, y - 0.04, y + 0.04, -0.175, -0.15, BLUE, BLUE)
			tag(n, (0.74, 0.12, -0.175))
		elif w == "gear":
			g = sp.GEAR
			for xf, y, l in ((g["nose"][0], 0.0, 0.16), (g["main"][0], g["main"][1], 0.22), (g["main"][0], -g["main"][1], 0.22)):
				x = xf * sp.LENGTH
				zb = sp.section(xf)[1] - 0.003
				ax.plot([x - l / 2, x + l / 2, x + l / 2, x - l / 2, x - l / 2], [y - 0.05, y - 0.05, y + 0.05, y + 0.05, y - 0.05], [zb] * 5,
				        color=RED, lw=1.4)
			tag(n, (1.21, -0.30, -0.175))
		elif w == "bay":
			_cuboid(ax, 0.52, 0.92, -0.24, 0.24, -0.13, 0.12, "#fdf0e8", ORANGE, alpha=0.55)
			for k, x in enumerate((0.58, 0.72)):
				_cuboid(ax, x, x + 0.11, -0.16, 0.16, -0.08, 0.06, ORANGE, ORANGE, alpha=0.9)
			tag(n, (0.72, 0.24, 0.12))
		elif w == "imu":
			_cuboid(ax, 0.96, 1.04, -0.12, 0.12, -0.10, -0.085, INK2, INK2)
			for y in (-0.08, 0.0, 0.08):
				_cuboid(ax, 0.975, 1.025, y - 0.025, y + 0.025, -0.085, -0.04, BLUE, BLUE)
			ax.scatter([sp.X_CG], [0], [0], color=RED, s=30, depthshade=False)
			tag(n, (1.0, 0.12, -0.06))
		elif w == "batt":
			_cuboid(ax, 0.40, 0.50, -0.15, 0.15, -0.12, -0.04, "#555555", INK)
			tag(n, (0.45, 0.15, -0.08))
		elif w == "sband":
			_cuboid(ax, 1.18, 1.24, -0.03, 0.03, 0.212, 0.222, INK, INK)
			_cuboid(ax, 0.96, 1.02, -0.03, 0.03, -0.177, -0.168, INK, INK)
			tag(n, (1.21, 0.0, 0.222))
		elif w == "oms":
			u, v = np.meshgrid(np.linspace(0, 2 * math.pi, 20), np.linspace(0, math.pi, 12))
			ax.plot_surface(1.14 + 0.13 * np.cos(u) * np.sin(v), 0.13 * np.sin(u) * np.sin(v), -0.02 + 0.12 * np.cos(v), color="#7fb3e6",
			                alpha=0.6, linewidth=0)
			ax.plot([1.95, 2.02], [0, 0], [0.0, 0.0], color=INK, lw=4)
			tag(n, (1.14, 0.13, -0.02))
		elif w == "pay":
			_cuboid(ax, 1.30, 1.62, -0.22, 0.22, -0.06, 0.16, "#dfe6ee", INK2, alpha=0.35)
			tag(n, (1.46, 0.22, 0.16))
		elif w == "rcs":
			for y in (0.36, -0.36):
				_cuboid(ax, 1.84, 1.95, y - 0.05, y + 0.05, -0.06, 0.04, "#9aa5b1", INK2)
				for d in ((0.07, 0, 0), (0, np.sign(y) * 0.07, 0), (0, 0, 0.07), (0, 0, -0.07)):
					ax.quiver(1.9, y, -0.01, *d, color=AQUA, lw=1.2, arrow_length_ratio=0.35)
			u, v = np.meshgrid(np.linspace(0, 2 * math.pi, 14), np.linspace(0, math.pi, 8))
			ax.plot_surface(1.72 + 0.05 * np.cos(u) * np.sin(v), 0.05 * np.sin(u) * np.sin(v), -0.08 + 0.05 * np.cos(v), color="#9aa5b1",
			                alpha=0.8, linewidth=0)
			tag(n, (1.9, 0.41, 0.04))
		elif w == "ema":
			for y in (0.40, -0.40, 0.11, -0.11):
				_cuboid(ax, 1.76, 1.86, y - 0.035, y + 0.035, 0.0 if abs(y) > 0.3 else -0.15, 0.06 if abs(y) > 0.3 else -0.09, AQUA, AQUA)
			_cuboid(ax, 1.70, 1.78, -0.03, 0.03, 0.10, 0.15, AQUA, AQUA)
			tag(n, (1.81, -0.43, 0.06))
		else:
			ax.scatter(*w, color=BLUE, s=40, marker="s", depthshade=False)
			tag(n, w)


def _place_tags(fig, ax, tags, c2=None):
	"""numbers as 2D labels with short leaders, pushed away from the vehicle's centre on screen (3D text gets buried)"""
	from mpl_toolkits.mplot3d import proj3d
	fig.canvas.draw()
	M = ax.get_proj()
	cx, cy, _ = proj3d.proj_transform(1.0, 0.0, 0.0, M)
	for n, (x, y, z) in tags:
		px, py, _ = proj3d.proj_transform(x, y, z, M)
		d = np.array([px - cx, py - cy])
		d = d / max(np.linalg.norm(d), 1e-9)
		ax.annotate(str(n), xy=(px, py), xycoords="data", xytext=(28 * d[0], 28 * d[1]), textcoords="offset points", fontsize=9.5,
		            weight="bold", color=INK, ha="center", va="center", zorder=50,
		            bbox=dict(boxstyle="circle,pad=0.25", fc="white", ec=INK2, lw=0.8),
		            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.7, shrinkA=0, shrinkB=0))


def sketch_avionics_layout(path):
	"""3D: where each unit sits, against the entry heat"""
	E = sp.entry_environment()
	fig = plt.figure(figsize=(16, 11.5), dpi=105)
	views = []
	for k, (elev, azim, title) in enumerate(((24, -58, "From above: the leeward side, skin made transparent"),
	                                         (-28, -58, "From below: the windward side, which takes the heat"))):
		ax = fig.add_axes([0.0, 0.5 - 0.5 * k, 0.6, 0.5], projection="3d")
		lims = ((-0.05, 2.15), (-0.82, 0.82), (-0.45, 0.45))
		for f, l in zip((ax.set_xlim, ax.set_ylim, ax.set_zlim), lims):
			f(*l)
		ax.set_box_aspect([l[1] - l[0] for l in lims], zoom=1.2)
		ax.view_init(elev=elev, azim=azim)
		ax.set_proj_type("ortho")
		ax.set_axis_off()
		_zone_skin(ax, 0.16)
		tags = []
		_draw_units(ax, tags)
		ax.text2D(0.04, 0.92, title, transform=ax.transAxes, fontsize=10.5, color=INK, weight="bold")
		for art in list(ax.collections) + list(ax.lines) + list(ax.patches):
			art.set_clip_on(False)
		views.append((ax, tags))
	axl = fig.add_axes([0.62, 0.40, 0.38, 0.52])
	axl.set_axis_off()
	axl.set_xlim(0, 1)
	axl.set_ylim(0, 1)
	for k, (n, t, _) in enumerate(UNITS):
		y = 0.97 - k * 0.075
		axl.text(0.0, y, "%2d" % n, fontsize=9, color=INK, weight="bold", va="top")
		axl.text(0.05, y, textwrap.fill(t, 62), fontsize=8.6, color=INK, va="top", linespacing=1.15)
	axz = fig.add_axes([0.66, 0.04, 0.32, 0.24])
	k = E[:, 4].argmax()
	for col, key, lab in ((HOT, 7, "nose cap"), (HOT, 8, "fin leading edges"), (WARM, 9, "windward belly")):
		axz.plot(E[:, 0] / 1000, E[:, key], color=col, lw=2, ls="--" if key == 8 else "-")
		j = np.argmin(np.abs(E[:, 0] - (2500 if key == 7 else 4500 if key == 8 else 5000)))
		axz.text(E[j, 0] / 1000, E[j, key] + (60 if key == 9 else 140 if key == 8 else -170), lab, color=INK, fontsize=8.5, ha="left" if key == 7 else "center")
	axz.axhline(1530, color=STRUCT, lw=1, ls=":")
	axz.text(7.6, 1555, "silica tile limit (~1530 K)", fontsize=8, color=INK2, ha="left")
	axz.axhspan(0, 1000, color=COOL, alpha=0.5, lw=0)
	axz.text(7.6, 900, "leeward blankets (< 1000 K)", fontsize=8, color=INK2, ha="left")
	axz.invert_xaxis()
	axz.set_xlabel("speed [km/s] (time runs to the right)", fontsize=9, color=INK2)
	axz.set_ylabel("radiative-equilibrium temperature [K]", fontsize=9, color=INK2)
	axz.set_title("Estimated peak temperatures in an alpha-30 glide\n(peak %.0f W/cm2 at the nose, %.1f km/s, %.0f km)"
	              % (E[k, 4] / 1e4, E[k, 0] / 1000, E[k, 1] / 1000), fontsize=9.5, color=INK, loc="left")
	_style(axz)
	axz.set_ylim(0, 2400)
	from matplotlib.patches import Patch
	hd = [Patch(fc=HOT, label="> 1600 K: C/SiC nose cap and fin leading edges"),
	      Patch(fc=WARM, label="1000-1600 K: tiles (or ablator) on the belly and lower flaps"),
	      Patch(fc=COOL, ec=INK2, label="< 1000 K: blankets on top and sides"),
	      Patch(fc=BLUE, label="sensors"), Patch(fc=ORANGE, label="computers"), Patch(fc=AQUA, label="actuators, jets"),
	      Patch(fc="white", ec=RED, label="penetrations of the heat shield (doors)")]
	fig.legend(handles=hd, loc="upper left", ncol=2, frameon=False, fontsize=8.6, bbox_to_anchor=(0.62, 0.40))
	for ax, tags in views:
		_place_tags(fig, ax, tags)
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


# phase chart: x positions of the events (schematic, not to scale in time)
PH_X = {"orbit": 0.0, "deorbit": 1.0, "EI": 1.8, "peak": 2.9, "M10": 3.6, "M5": 4.3, "M3": 4.9, "M1": 5.7, "approach": 6.5,
        "td": 7.3, "stop": 7.8}


def chart_avionics_phases(path):
	"""which sensors and effectors work in each phase, and why: the core of the entry avionics"""
	E = sp.entry_environment()
	X = PH_X
	fig = plt.figure(figsize=(16, 10.5), dpi=105)
	axh = fig.add_axes([0.22, 0.80, 0.76, 0.15])
	# heating vs the schematic x: map speeds to x between EI and M3
	v_of_x = lambda x: np.interp(x, [X["EI"], X["peak"], X["M10"], X["M5"], X["M3"], X["M1"]], [7600, 6400, 3000, 1500, 900, 300])
	xs = np.linspace(X["EI"], X["M3"], 200)
	qn = np.interp(-v_of_x(xs), -E[:, 0], E[:, 4]) / 1e4
	axh.fill_between(xs, 0, qn, color=HOT, alpha=0.25, lw=0)
	axh.plot(xs, qn, color=HOT, lw=2)
	axh.text(X["M5"] + 0.1, qn.max() * 0.45, "nose heat flux, peak ~%.0f W/cm2" % qn.max(), fontsize=8.8, color=INK)
	axh.axvspan(1.95, X["M5"] - 0.1, color=INK2, alpha=0.10, lw=0)
	axh.text((1.95 + X["M5"]) / 2, qn.max() * 1.25, "plasma blackout: no radio (~90 to ~45 km)", ha="center", fontsize=8.8, color=INK)
	axh.set_xlim(-0.1, 8.0)
	axh.set_ylim(0, qn.max() * 1.45)
	axh.set_yticks([])
	axh.set_xticks([])
	for s_ in ("top", "right", "left"):
		axh.spines[s_].set_visible(False)
	axh.spines["bottom"].set_color(STRUCT)
	ax = fig.add_axes([0.22, 0.07, 0.76, 0.72])
	ax.set_xlim(-0.1, 8.0)
	rows = [
		("Sensors", None),
		("3 x IMU", [(0, 7.8, BLUE, "")], "the only sensor that works everywhere: navigation coasts on it"),
		("star tracker", [(0, 1.7, BLUE, "")], "door closes before entry"),
		("satellite navigation", [(0, 7.8, None, "not fitted in launchsim (a decision for later)")], ""),
		("flush air data", [(X["M5"], 7.3, BLUE, "")], "alpha, beta, qbar from the nose-cap pressures"),
		("landing aid", [(X["M1"] - 0.3, 7.8, BLUE, "")], "angle + range to the runway, ~30 km range"),
		("2 x radar altimeter", [(6.85, 7.3, BLUE, "")], "below ~1.5 km"),
		("wheel speed, weight on wheels", [(7.3, 7.8, BLUE, "")], ""),
		("Radio", None),
		("S-band telemetry + command", [(0, 1.95, INK2, ""), (1.95, X["M5"] - 0.1, "gap", "blackout: entry is autonomous, data recorded for later"),
		                                (X["M5"] - 0.1, 7.8, INK2, "")], ""),
		("Effectors", None),
		("orbital engine", [(0, 1.5, AQUA, "")], "circularise, deorbit"),
		("RCS jets: roll", [(0, 2.35, AQUA, "")], "off at qbar ~0.5 kPa"),
		("RCS jets: pitch", [(0, 3.0, AQUA, "")], "off at qbar ~1 kPa"),
		("RCS jets: yaw", [(0, X["M1"], AQUA, "")], "the rudder is in the shadow until ~M 5"),
		("lower body flaps", [(X["EI"], 7.3, AQUA, "")], "pitch trim from the first air; heat"),
		("wing flaps (elevons)", [(2.1, 7.8, AQUA, "")], "pitch, roll; elevator in the rollout"),
		("rudder", [(2.1, X["M5"], "shadow", "in the body's shadow at high alpha"), (X["M5"], 7.8, AQUA, "")], ""),
		("speedbrake (flaps split)", [(X["M3"], 7.8, AQUA, "")], "energy management, then the approach"),
		("gear, brakes, nose-wheel steering", [(7.0, 7.8, AQUA, "")], "gear down below 90 m"),
		("Failure tolerance", None),
		("", [(0, 1.0, "#cfe0f3", "fail-safe"),
		      (1.0, 7.8, "#f6d2c2", "fail-operational from the deorbit burn: no safe state until the vehicle stops "
		                            "(in orbit: stop, hold a safe attitude, wait for the ground)")], ""),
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
		for x0, x1, col, txt in bars:
			if col is None:
				ax.barh(y, x1 - x0, left=x0, height=0.5, color="white", edgecolor=STRUCT, ls="--", lw=1)
			elif col == "gap":
				ax.barh(y, x1 - x0, left=x0, height=0.5, color="white", edgecolor=INK2, hatch="///", lw=0.6)
			elif col == "shadow":
				ax.barh(y, x1 - x0, left=x0, height=0.5, color="white", edgecolor=AQUA, hatch="xx", lw=0.6)
			else:
				ax.barh(y, x1 - x0, left=x0, height=0.5 if name else 0.7, color=col, edgecolor="white", lw=1)
			if txt:
				ax.text(x0 + 0.08, y, txt, fontsize=8.4, color=INK, va="center",
				        bbox=dict(fc="white", ec="none", pad=0.6) if col in ("gap", "shadow") else None)
		if note:
			end = max(b[1] for b in bars)
			if end < 7.0:
				ax.text(end + 0.08, y, note, fontsize=8.4, color=INK2, va="center")
			else:
				start = min(b[0] for b in bars)
				if start > 2.5:
					ax.text(start - 0.08, y, note, fontsize=8.4, color=INK2, va="center", ha="right")
		ylab.append((y, name))
		y -= 1
	ax.set_yticks([v for v, _ in ylab])
	ax.set_yticklabels([n for _, n in ylab], fontsize=9.2, color=INK)
	ax.set_ylim(y + 0.3, 0.2)
	ax.tick_params(axis="y", length=0)
	ev = [("orbit", "orbit\n(hours)"), ("deorbit", "deorbit\nburn"), ("EI", "entry\n120 km"), ("peak", "peak heat\n~75 km"),
	      ("M10", "M 10\n~55 km"), ("M5", "M 5\n~45 km"), ("M3", "M 3\nTAEM"), ("M1", "M 1"), ("approach", "approach\n3 km"),
	      ("td", "touch-\ndown"), ("stop", "stop")]
	ax.set_xticks([X[k] for k, _ in ev])
	ax.set_xticklabels([t for _, t in ev], fontsize=8.6, color=INK)
	for k, _ in ev:
		ax.axvline(X[k], color=STRUCT, lw=0.6, zorder=0)
		axh.axvline(X[k], color=STRUCT, lw=0.6, zorder=0)
	for s_ in ("top", "right", "left"):
		ax.spines[s_].set_visible(False)
	ax.spines["bottom"].set_color(STRUCT)
	ax.text(0.0, -0.11, "Schematic in time (the entry, EI to M 3, lasts ~20 min; the approach ~1 min). Hatched: present but unusable. "
	        "Dashed outline: not fitted. Heat and altitudes from the alpha-30 equilibrium-glide estimate (sp.entry_environment).",
	        transform=ax.transAxes, fontsize=8.6, color=INK2)
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


def _surf_eff(mach, alphas, tabs):
	"""control derivatives per degree from 5-deg finite differences of the full model (speedbrake 10 deg as base)"""
	base = {"bfll": 10.0, "bflr": 10.0, "bful": -10.0, "bfur": -10.0}
	cases = {"elevons, pitch (Cm)": ({"wfl": 5, "wfr": 5}, 4), "lower body flaps, pitch (Cm)": ({"bfll": 15, "bflr": 15}, 4),
	         "ailerons, roll (Cl)": ({"wfl": 5, "wfr": -5}, 3), "ailerons, adverse yaw (Cn)": ({"wfl": 5, "wfr": -5}, 5),
	         "differential flaps, roll (Cl)": ({"bfll": 12.5, "bful": -7.5, "bflr": 7.5, "bfur": -12.5}, 3),
	         "rudder, yaw (Cn)": ({"rud": 5}, 5)}
	out = {}
	for name, (d, k) in cases.items():
		v = []
		for a in alphas:
			c0 = sp.coeffs(a, 0.0, dict(base), mach, tabs=tabs)
			dd = dict(base)
			dd.update(d)
			c1 = sp.coeffs(a, 0.0, dd, mach, tabs=tabs)
			v.append((c1[k] - c0[k]) / 5.0)
		out[name] = np.array(v)
	return out


def sketch_surfaces(path):
	"""the seven surfaces, their sign conventions and mixing, and what each does in the two regimes"""
	tabs = sp.hypersonic_tables()
	fig = plt.figure(figsize=(16, 11), dpi=105)
	ax = fig.add_axes([0.0, 0.46, 0.5, 0.54], projection="3d")
	lims = ((-0.05, 2.25), (-0.85, 0.85), (-0.5, 0.5))
	for f, l in zip((ax.set_xlim, ax.set_ylim, ax.set_zlim), lims):
		f(*l)
	ax.set_box_aspect([l[1] - l[0] for l in lims], zoom=1.3)
	ax.view_init(elev=22, azim=-128)
	ax.set_proj_type("ortho")
	ax.set_axis_off()
	defl = {"wfl": 15.0, "wfr": -15.0, "bfll": 20.0, "bflr": 20.0, "bful": -20.0, "bfur": -20.0, "rud": 15.0}
	cols = {"fin": "#d8e6f5", "flap": BLUE, "bflr": ORANGE, "bfll": ORANGE, "bfur": AQUA, "bful": AQUA, "rud": "#8e44ad"}
	_draw_vehicle(ax, defl=defl, colors=cols, alpha=0.9)
	tags = []
	names = {"flap_r": "1 right wing flap (elevon)", "flap_l": "2 left wing flap", "bfur": "3 right upper body flap",
	         "bful": "4 left upper body flap", "bflr": "5 right lower body flap", "bfll": "6 left lower body flap", "rud": "7 rudder"}
	for name, c in sp.surfaces(defl):
		if name in names:
			cen = np.array(c).mean(0)
			tags.append((names[name].split()[0], tuple(cen)))
	for art in list(ax.collections):
		art.set_clip_on(False)
	ax.text2D(0.04, 0.92, "Deflected as for the approach: speedbrake open 20 deg, a roll to the left, right rudder",
	          transform=ax.transAxes, fontsize=10, color=INK, weight="bold")
	axl = fig.add_axes([0.52, 0.55, 0.46, 0.40])
	axl.set_axis_off()
	axl.set_xlim(0, 1)
	axl.set_ylim(0, 1)
	rows = [("", "range", "positive", "pitch de", "roll da", "brake sb", "roll ddf", "yaw dr"),
	        ("1 wing flap R  wfr", "+-30", "trailing edge down", "+1", "-1", "", "", ""),
	        ("2 wing flap L  wfl", "+-30", "trailing edge down", "+1", "+1", "", "", ""),
	        ("3 upper flap R  bfur", "-30..0", "up (negative)", "", "", "-1", "-1/2", ""),
	        ("4 upper flap L  bful", "-30..0", "up (negative)", "", "", "-1", "+1/2", ""),
	        ("5 lower flap R  bflr", "0..30", "down", "", "", "+1", "-1/2", ""),
	        ("6 lower flap L  bfll", "0..30", "down", "", "", "+1", "+1/2", ""),
	        ("7 rudder  rud", "+-30", "trailing edge left", "", "", "", "", "+1")]
	xs = (0.0, 0.24, 0.32, 0.52, 0.62, 0.74, 0.86, 0.96)
	for i, r in enumerate(rows):
		y = 0.95 - i * 0.085
		for j, (x, t) in enumerate(zip(xs, r)):
			axl.text(x, y, t, fontsize=8.6 if i else 8.4, color=INK if (i == 0 or j < 3) else BLUE, weight="bold" if i == 0 else None,
			         ha="left" if j < 3 else "center")
		if i == 0:
			axl.plot([0, 1], [y - 0.03, y - 0.03], color=STRUCT, lw=0.8)
	axl.text(0.0, 0.2, "How the flight software's five commands become seven surface deflections (each column is one command;\n"
	         "the numbers multiply it). Elevator and aileron share the wing flaps: wfl = de + da, wfr = de - da. The body flaps\n"
	         "open symmetrically as a speedbrake (the upper ones only go up, the lower ones only down); split unevenly, left\n"
	         "against right, they roll the vehicle, but only while the speedbrake is open: |ddf| <= 2 min(sb, 30 - sb).\n"
	         "Pitch trim at hypersonic speed comes from the lower flaps, which also take the most heat.",
	         fontsize=8.6, color=INK2, va="top")
	al_s = np.arange(0, 26, 1.0)
	al_h = np.arange(10, 46, 1.0)
	sub = _surf_eff(0.4, al_s, tabs)
	hyp = _surf_eff(10.0, al_h, tabs)
	pal = {"elevons, pitch (Cm)": BLUE, "lower body flaps, pitch (Cm)": ORANGE, "ailerons, roll (Cl)": INK,
	       "ailerons, adverse yaw (Cn)": INK2, "differential flaps, roll (Cl)": AQUA, "rudder, yaw (Cn)": "#8e44ad"}
	for k, (data, al, title) in enumerate(((sub, al_s, "Subsonic (Mach 0.4, the HL-20 wind-tunnel data)"),
	                                      (hyp, al_h, "Hypersonic (Mach 10, Newtonian on the mesh)"))):
		a = fig.add_axes([0.06 + 0.48 * k, 0.04, 0.42, 0.31])
		for name, v in data.items():
			a.plot(al, v * 1000, color=pal[name], lw=2, ls="--" if "adverse" in name else "-", label=name)
		a.axhline(0, color=STRUCT, lw=0.8)
		a.set_title(title, fontsize=10, color=INK, loc="left")
		a.set_xlabel("angle of attack [deg]", fontsize=9, color=INK2)
		a.set_ylabel("effectiveness [1/1000 per deg]", fontsize=9, color=INK2)
		_style(a)
		if k == 0:
			h, l = a.get_legend_handles_labels()
			fig.legend(h, l, frameon=False, fontsize=9, ncol=3, loc="lower left", bbox_to_anchor=(0.06, 0.45))
		if k == 1:
			a.axvspan(20, 40, color=ORANGE, alpha=0.06, lw=0)
			a.text(30, a.get_ylim()[1] * 0.9, "entry alpha", ha="center", fontsize=8.5, color=INK2)
	fig.text(0.06, 0.40, "What each surface does, per degree of its command, in the model's body axes. For the ailerons, a yaw "
	         "of the opposite sign to the roll is adverse yaw. Subsonic: the ailerons yaw the vehicle the wrong way almost as much as they roll it,\n"
	         "the differential flaps roll it cleanly. Hypersonic: the rudder fades to nothing at entry alpha (it is in the body's "
	         "shadow) and the elevons lose most of their pitch power; the lower body flaps and the jets carry the vehicle.",
	         fontsize=8.6, color=INK2)
	_place_tags(fig, ax, tags)
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


def sketch_rcs(path):
	"""the 12 jets: where they are, which way they push, and which jets make which moment"""
	J = sp.rcs_torques()
	fig = plt.figure(figsize=(16, 10.5), dpi=105)
	views = (((22, -125), "From behind and above: the two aft pods"), ((8, -168), "From behind: the up, down and outboard jets"))
	for k, ((elev, azim), title) in enumerate(views):
		ax = fig.add_axes([0.0 + 0.5 * k, 0.45, 0.5, 0.55], projection="3d")
		if k == 0:
			lims = ((-0.05, 2.25), (-0.85, 0.85), (-0.5, 0.5))
			zoom = 1.3
		else:
			lims = ((1.3, 2.3), (-0.55, 0.55), (-0.35, 0.35))
			zoom = 1.6
		for f, l in zip((ax.set_xlim, ax.set_ylim, ax.set_zlim), lims):
			f(*l)
		ax.set_box_aspect([l[1] - l[0] for l in lims], zoom=zoom)
		ax.view_init(elev=elev, azim=azim)
		ax.set_proj_type("ortho")
		ax.set_axis_off()
		_draw_vehicle(ax, colors={"fin": "#eeeeee", "flap": "#cfcfcf", "bflr": "#cfcfcf", "bfll": "#cfcfcf", "bfur": "#cfcfcf",
		                          "bful": "#cfcfcf", "rud": "#cfcfcf"}, alpha=0.35 if k else 0.6)
		for y in (sp.RCS_POD_Y, -sp.RCS_POD_Y):
			_cuboid(ax, 1.84, 1.95, y - 0.05, y + 0.05, -0.07, 0.05, "#9aa5b1", INK2, alpha=0.8)
		L = 0.30 if k == 0 else 0.20
		for name, pos, f in sp.RCS_JETS:
			c = BLUE if "-U" in name else (ORANGE if "-D" in name else AQUA)
			p = np.array(pos)
			ax.quiver(*p, *(L * np.array(f)), color=c, lw=2.6, arrow_length_ratio=0.3)
			ax.quiver(*p, *(-0.5 * L * np.array(f)), color=STRUCT, lw=1.0, arrow_length_ratio=0.0)   # the plume
		ax.scatter([sp.X_CG], [0], [0], color=RED, s=30, depthshade=False)
		for art in list(ax.collections):
			art.set_clip_on(False)
		ax.text2D(0.04, 0.92, title, transform=ax.transAxes, fontsize=10, color=INK, weight="bold")
		if k == 0:
			for j, (c, t) in enumerate(((BLUE, "force up (jet fires down)"), (ORANGE, "force down (jet fires up)"),
			                            (AQUA, "force inboard (jet fires outboard)"), (STRUCT, "plume"), (RED, "centre of gravity"))):
				ax.text2D(0.04, 0.84 - 0.045 * j, "\u25a0 " + t, transform=ax.transAxes, fontsize=9, color=c)
	# the jet table
	axt = fig.add_axes([0.03, 0.03, 0.55, 0.38])
	axt.set_axis_off()
	axt.set_xlim(0, 1)
	axt.set_ylim(0, 1)
	hdr = ("jet", "where", "pushes", "roll [N m]", "pitch [N m]", "yaw [N m]")
	xs = (0.0, 0.1, 0.36, 0.56, 0.72, 0.88)
	for j, t in enumerate(hdr):
		axt.text(xs[j], 0.97, t, fontsize=8.8, weight="bold", color=INK, ha="left" if j < 3 else "center")
	axt.plot([0, 1], [0.94, 0.94], color=STRUCT, lw=0.8)
	where = {"U": "pod, bottom", "D": "pod, top", "S": "pod, outboard face"}
	push = {"U": "up", "D": "down", "S": "inboard (fires outboard)"}
	for i, (name, F, T) in enumerate(J):
		y = 0.89 - i * 0.07
		kind = name.split("-")[1][0]
		c = BLUE if kind == "U" else (ORANGE if kind == "D" else AQUA)
		axt.text(xs[0], y, name, fontsize=8.6, color=c, weight="bold")
		axt.text(xs[1], y, ("right " if name[0] == "R" else "left ") + where[kind], fontsize=8.4, color=INK)
		axt.text(xs[2], y, push[kind], fontsize=8.4, color=INK)
		for j, v in enumerate(T):
			axt.text(xs[3 + j], y, "%+.1f" % v if abs(v) > 0.06 else "-", fontsize=8.6, color=INK, ha="center")
	axn = fig.add_axes([0.61, 0.03, 0.37, 0.38])
	axn.set_axis_off()
	txt = ("12 x 5 N, two aft pods %.2f m behind the CG, %.2f m either side." % (sp.RCS_POD_X - sp.X_CG, sp.RCS_POD_Y) + " Every axis has two\n"
	       "jets per sense, so one failed jet costs half the authority, not the axis.\n\n"
	       "Which jets for which moment:\n"
	       "  pitch up:    R-D + L-D (4.2 N m per jet)      pitch down: R-U + L-U\n"
	       "  roll right:  R-D + L-U (1.8 N m per jet)       roll left:  R-U + L-D\n"
	       "               (their pitch cancels; roll is the weakest axis: short lever)\n"
	       "  yaw right:   R-S (4.2 N m)                     yaw left:   L-S\n\n"
	       "Accelerations with two jets firing: roll 0.28, pitch 0.18, yaw 0.15 rad/s^2\n"
	       "(Ixx 13, Iyy 48, Izz 55 kg m^2): a 90 deg yaw turn in about 6.5 s.\n\n"
	       "Why aft pods only: the nose cap is the hottest part of the vehicle (13.6) and has\n"
	       "no room; aft jets fire across the slower, cooler flow behind the body. The price:\n"
	       "every jet also pushes the vehicle sideways or up a little (no pure rotation),\n"
	       "harmless for attitude control. Jet selection would reuse fsw/lv_rcs.c (6.13).\n"
	       "In entry the jets blend out as the surfaces take over: roll first, yaw last (13.6).\n"
	       "An assumed layout: the jets are sized and placed, not yet flown.")
	axn.text(0.0, 1.0, txt, fontsize=8.6, color=INK, va="top", family="monospace")
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


def sketch_taem_geometry(path):
	"""plan view: the heading-alignment circle, the tangent point, the three legs of the range to go, an S-turn"""
	fig, ax = plt.subplots(figsize=(14, 7.5), dpi=105)
	R, xh = 4.0, -9.0
	t = np.linspace(0, 2 * np.pi, 300)
	for sd, ls, al in ((1, "-", 1.0), (-1, "--", 0.5)):
		ax.plot(xh + R * np.cos(t), sd * R + R * np.sin(t), color=STRUCT if sd < 0 else INK2, lw=1.2, ls=ls, alpha=al)
	ax.text(xh, -R - 0.7, "the other HAC\n(chosen when its range\nsuits the energy better)", ha="center", va="top", fontsize=8.5, color=INK2)
	ax.plot([0, 2.5], [0, 0], color=INK, lw=5, solid_capstyle="butt")
	ax.text(1.25, 0.7, "runway", ha="center", fontsize=9, color=INK)
	ax.plot([xh, 0], [0, 0], color=BLUE, lw=2.2)
	ax.text(xh / 2 - 1.0, 0.7, "final leg: %d km" % -xh, ha="center", fontsize=9, color=BLUE)
	P = np.array([-46.0, 22.0])
	C = np.array([xh, R])
	d = P - C
	b, a = np.arctan2(d[1], d[0]), np.arccos(R / np.hypot(*d))
	T = C + R * np.array([np.cos(b - a), np.sin(b - a)])
	ax.plot([P[0], T[0]], [P[1], T[1]], color=INK, lw=2.2)
	ax.scatter(*P, color=INK, s=30, zorder=5)
	ax.annotate("vehicle\n(Mach 2.5 at the start)", P, xytext=(-10, 12), textcoords="offset points", fontsize=9, color=INK, ha="center")
	ax.scatter(*T, color=ORANGE, s=40, zorder=5)
	ax.annotate("tangent point", T, xytext=(-95, -4), textcoords="offset points", fontsize=9, color=ORANGE)
	th0 = np.arctan2(T[1] - C[1], T[0] - C[0])
	th1 = -np.pi / 2
	arc = np.linspace(th0, th1 - 2 * np.pi if th1 > th0 else th1, 80)
	if arc[-1] > th0:
		arc = np.linspace(th0, th1 - 2 * np.pi, 80)
	ax.plot(C[0] + R * np.cos(arc), C[1] + R * np.sin(arc), color=ORANGE, lw=2.6)
	ax.annotate("", xy=(C[0] + R * np.cos(arc[-3]), C[1] + R * np.sin(arc[-3])), xytext=(C[0] + R * np.cos(arc[-8]), C[1] + R * np.sin(arc[-8])),
	            arrowprops=dict(arrowstyle="-|>", color=ORANGE, lw=1.5))
	ax.text(C[0] + R + 0.8, C[1] + 0.5, "around the HAC (radius 4 km):\nbank for the radius\nat the ground speed", fontsize=8.5, color=ORANGE, ha="left", va="center")
	ax.scatter([xh], [0], color=BLUE, s=30, zorder=5)
	ax.annotate("HAC exit: lined up, on the glideslope,\n3.5 km up, 105 m/s EAS: the landing takes over", (xh, 0), xytext=(30, -40),
	            textcoords="offset points", fontsize=8.5, color=BLUE, arrowprops=dict(arrowstyle="-", color=BLUE, lw=0.6))
	mid = (P + T) / 2
	ax.text(mid[0] + 1.5, mid[1] + 1.2, "tangent leg", fontsize=9, color=INK, rotation=np.degrees(np.arctan2(T[1] - P[1], T[0] - P[0])))
	# an S-turn
	u = (T - P) / np.hypot(*(T - P))
	nrm = np.array([u[1], -u[0]]) * -1
	s0 = P + u * 6
	ss = np.linspace(0, 1, 60)
	sturn = s0[None, :] + np.outer(ss * 14, u) + np.outer(np.sin(np.pi * ss) * 7, nrm)
	ax.plot(sturn[:, 0], sturn[:, 1], color=RED, lw=1.6, ls=(0, (5, 3)))
	ax.text(sturn[30, 0] - 1, sturn[30, 1] + 0.8, "S-turn: too much energy for the range left,\nfly 80\u00b0 off course until it is burnt off",
	        fontsize=8.5, color=RED, ha="center", va="bottom")
	ax.text(-46, -8.5, "range to go = tangent leg + arc + final leg, each stretched by airspeed / ground speed along it (wind)\n"
	        "energy height E = h + V\u00b2/2g is compared with the reference E(range): S-turn if far above it,\n"
	        "glide at maximum L/D if far below it; in between the speedbrake (subsonic) and the altitude profile close the gap",
	        fontsize=9, color=INK, va="top")
	ax.set_aspect("equal")
	ax.set_xlim(-50, 6)
	ax.set_ylim(-13, 30)
	ax.axis("off")
	ax.set_title("TAEM geometry, seen from above (runway frame, not to scale across the legs)", fontsize=11, color=INK, loc="left")
	fig.savefig(path, dpi=105, bbox_inches="tight")
	plt.close(fig)


def main():
	out = HERE
	chart_chain(os.path.join(out, "spaceplane_chain.png"))
	sketch_vehicle(os.path.join(out, "spaceplane_vehicle.png"))
	sketch_newtonian(os.path.join(out, "spaceplane_newtonian.png"))
	chart_aero(os.path.join(out, "spaceplane_aero.png"))
	chart_modes(os.path.join(out, "spaceplane_modes.png"))
	chart_avionics(os.path.join(out, "spaceplane_avionics.png"))
	sketch_avionics_layout(os.path.join(out, "spaceplane_avionics_layout.png"))
	chart_avionics_phases(os.path.join(out, "spaceplane_avionics_phases.png"))
	sketch_surfaces(os.path.join(out, "spaceplane_surfaces.png"))
	sketch_rcs(os.path.join(out, "spaceplane_rcs.png"))
	sketch_taem_geometry(os.path.join(out, "taem_geometry.png"))


if __name__ == "__main__":
	main()
