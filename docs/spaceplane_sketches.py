#!/usr/bin/env python3
"""Figures for README chapter 13 (the spaceplane demonstrator, step 10).

  python3 docs/spaceplane_sketches.py

spaceplane_chain.png      the whole mission, launch to rollout, as a flight profile with the phases and who flies each
spaceplane_vehicle.png    3D: the vehicle deployed (surfaces, CG, gear) and folded inside the launcher's fairing
spaceplane_newtonian.png  3D: hypersonic surface pressure (Newtonian) at alpha 25 deg: windward belly, shadowed rudder
spaceplane_aero.png       the two aerodynamic regimes vs angle of attack: lift, L/D, pitching moment, trim ranges
spaceplane_modes.png      the linear modes vs airspeed: the lightly damped fast modes, the lateral phugoid going unstable
spaceplane_avionics.png   the avionics architecture: sensors, flight computers, actuators, power, links, by phase
"""
import math
import os
import sys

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
	fig, ax = plt.subplots(figsize=(15, 8.4), dpi=110)
	ax.set_axis_off()
	ax.set_xlim(0, 1)
	ax.set_ylim(0, 1)
	sens = [("3 x IMU (fibre-optic gyros, accelero-\nmeters), voted as on the launcher", 0.86),
	        ("star tracker (top hatch):\norbit, deorbit attitude", 0.76),
	        ("flush air data (pressure ports\nin the nose cap): below M 5", 0.66),
	        ("2 x radar altimeter (cross-checked\nwith the landing aid): flare, touchdown", 0.56),
	        ("landing-aid receiver (MLS-like\nangle + range from the runway)", 0.46),
	        ("wheel speed, weight-on-wheels,\nsurface position sensors", 0.36)]
	for t, y in sens:
		_box(ax, 0.01, y - 0.035, 0.22, 0.07, t, fc="#eaf3fc", ec=BLUE)
		_arr(ax, (0.23, y), (0.33, 0.62 if y > 0.6 else 0.58), BLUE)
	_box(ax, 0.33, 0.66, 0.26, 0.12, "flight control computer A\n(command + monitor lanes)\nmode manager, navigation,\nguidance, control, FDIR", fc="#fdf0e8", ec=ORANGE, fs=8.5)
	_box(ax, 0.33, 0.47, 0.26, 0.12, "flight control computer B\n(hot standby, same software)\ncross-channel data link\nwith A", fc="#fdf0e8", ec=ORANGE, fs=8.5)
	_arr(ax, (0.46, 0.66), (0.46, 0.59), ORANGE)
	_arr(ax, (0.47, 0.59), (0.47, 0.66), ORANGE)
	ax.text(0.465, 0.80, "dual redundant data bus (MIL-STD-1553B class) to every unit", ha="center", fontsize=8.5, color=INK2)
	acts = [("7 x surface actuator\n(electromechanical, dual motor)\nwing flaps, body flaps, rudder", 0.86),
	        ("12 x RCS thruster valves\n(5 N): orbit, entry until\nthe flaps take over", 0.75),
	        ("orbital engine valves\n(150 N): circularise, deorbit", 0.64),
	        ("fin deploy motors + latches;\nseparation release", 0.53),
	        ("landing gear: uplock release\n(spring + gravity, no retraction);\nelectric brakes, nose-wheel steering", 0.40)]
	for t, y in acts:
		_box(ax, 0.70, y - 0.04, 0.24, 0.08, t, fc="#e8f8f3", ec=AQUA)
		_arr(ax, (0.59, 0.6), (0.70, y), AQUA)
	_box(ax, 0.33, 0.24, 0.26, 0.09, "power: Li-ion battery (no solar:\na mission of hours to ~2 days),\npower distribution with\nsolid-state switches", fs=8.2)
	_box(ax, 0.70, 0.18, 0.24, 0.10, "S-band telemetry and command\n(antennas top and bottom);\nblackout in the plasma,\nso entry is fully autonomous", fs=8.2)
	_box(ax, 0.01, 0.16, 0.22, 0.12, "the launcher (until separation):\npower, telemetry pass-through,\nnavigation state hand-over\n(chapters 5-6)", fs=8.2)
	_arr(ax, (0.23, 0.22), (0.33, 0.5), INK2, "--")
	_arr(ax, (0.59, 0.53), (0.70, 0.23), INK2)
	_arr(ax, (0.46, 0.33), (0.46, 0.47), INK2)
	ax.text(0.01, 0.06, "Blue: sensors. Orange: computers and software. Green: actuators. The FCCs are the same pattern as the launcher's "
	        "(chapter 6) with one difference: landing on a runway has no safe state to fall back to, so the critical\n"
	        "phases need the system to keep flying after any single failure (fail-operational), where an orbiting vehicle can "
	        "stop and wait for the ground (fail-safe). Not all of this is simulated yet: see 13.6.", fontsize=8.5, color=INK2)
	fig.savefig(path, dpi=110, bbox_inches="tight")
	plt.close(fig)


def main():
	out = HERE
	chart_chain(os.path.join(out, "spaceplane_chain.png"))
	sketch_vehicle(os.path.join(out, "spaceplane_vehicle.png"))
	sketch_newtonian(os.path.join(out, "spaceplane_newtonian.png"))
	chart_aero(os.path.join(out, "spaceplane_aero.png"))
	chart_modes(os.path.join(out, "spaceplane_modes.png"))
	chart_avionics(os.path.join(out, "spaceplane_avionics.png"))


if __name__ == "__main__":
	main()
