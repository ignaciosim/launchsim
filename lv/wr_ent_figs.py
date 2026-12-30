"""Step 22 figures: the waverider's entry (lv/wr_ent_campaign.py draws them after a campaign, or with --replot).

wr_entry_nominal.png  the nominal entry: ground track, the altitude-speed corridor, drag against its reference, bank and
                      heading error, heating/dynamic pressure/load, angle of attack and elevons, who flies each axis
wr_entry_cases.png    every case: drag against speed, range to go, and the TAEM interface and touchdown
"""
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

import land  # noqa: E402
import wr_ent  # noqa: E402
from wr_ent import COLS, K_SG  # noqa: E402
from wrfsw import ENTRY_MODES  # noqa: E402

BLUE, ORANGE, AQUA, RED, PURPLE = "#257de0", "#f47230", "#00b894", "#c0392b", "#8e44ad"
INK, INK2, STRUCT = "#191919", "#666666", "#b8b8b8"
MI = ENTRY_MODES.index
GL = MI("GLIDE")


def _style(ax):
	ax.tick_params(colors=INK2, labelsize=9)
	for s in ("top", "right"):
		ax.spines[s].set_visible(False)
	for s in ("left", "bottom"):
		ax.spines[s].set_color(STRUCT)
	ax.grid(color="#eeeeee", lw=0.6)


def _cols(A):
	return {n: A[:, k] for k, n in enumerate(COLS)}


def density_of(A=None):
	"""altitude against log density, increasing in log density (as np.interp needs): the US 1976 atmosphere,
	20-130 km (lv/waverider.py)"""
	import waverider as W
	h = np.linspace(130e3, 20e3, 600)
	return h, np.log([W.atmosphere(x)[0] for x in h])


def fig_nominal(r, A, efs, path):
	C = _cols(A)
	p = efs.p
	t = C["t"]
	fig = plt.figure(figsize=(15, 15), dpi=100)
	ax = fig.add_axes([0.05, 0.70, 0.42, 0.26])
	rw = land.Runway().rw
	lon = np.degrees(np.unwrap(np.radians(C["lon"])))
	ax.plot(lon, C["lat"], color=INK, lw=1.8)
	ax.scatter([lon[0]], [C["lat"][0]], color=INK, s=20, zorder=5)
	ax.annotate("entry interface\n120 km, %.0f m/s" % C["v"][0], (lon[0], C["lat"][0]), xytext=(6, -26), textcoords="offset points",
	            fontsize=8.5, color=INK)
	ax.scatter([rw["lon"]], [rw["lat"]], marker="s", color=BLUE, s=30, zorder=5)
	ax.annotate("runway", (rw["lon"], rw["lat"]), xytext=(6, 4), textcoords="offset points", fontsize=8.5, color=BLUE)
	for k in np.where(np.diff(np.sign(C["sigma_cmd"])) != 0)[0]:
		if C["mode"][k] >= GL:
			ax.scatter([lon[k]], [C["lat"][k]], color=ORANGE, s=14, zorder=4)
	ax.plot([], [], "o", color=ORANGE, ms=4, label="bank reversals")
	ax.legend(frameon=False, fontsize=8.5, loc="lower right")
	ax.set_xlabel("longitude [deg]", fontsize=9, color=INK2)
	ax.set_ylabel("latitude [deg]", fontsize=9, color=INK2)
	ax.set_title("Ground track: %.0f km from the entry interface to the TAEM interface" % (r["rng"] / 1e3), fontsize=10.5, color=INK, loc="left")
	_style(ax)
	a2 = fig.add_axes([0.55, 0.70, 0.42, 0.26])
	hh, lr = density_of(A)
	Vv = np.linspace(800, 7600, 200)
	cd = np.interp(Vv, list(p.v_tab), list(p.cd_tab))
	ld = np.interp(Vv, list(p.v_tab), list(p.ld_tab))
	alt = lambda rho: np.interp(np.log(rho), lr, hh, left=np.nan, right=np.nan)
	rho_q = (p.q_max / (K_SG * Vv ** 3)) ** 2 * p.r_nose
	rho_qb = 2 * p.qbar_max / Vv ** 2
	rho_n = 2 * (p.n_max * 9.80665 / np.sqrt(1 + ld ** 2)) * p.mass / (Vv ** 2 * p.sref * cd)
	r_ = 6371e3 + 60e3
	vrot = float(np.mean(wr_ent.OMEGA * r_ * np.cos(np.radians(C["lat"])) * np.sin(np.radians(C["chi"]))))
	ge = np.maximum(9.6 - (Vv + vrot) ** 2 / r_, 0.05)
	rho_eq = 2 * ge * p.mass / (Vv ** 2 * p.sref * cd * ld)
	a2.fill_between(Vv, 0, np.fmax(alt(rho_q), np.fmax(alt(rho_qb), alt(rho_n))) / 1e3, color="#fbe3da", lw=0)
	a2.plot(Vv, alt(rho_q) / 1e3, color=RED, lw=1, ls="--", label="nose heating %.0f W/cm\u00b2 (40 mm nose)" % (p.q_max / 1e4))
	a2.plot(Vv, alt(rho_qb) / 1e3, color=PURPLE, lw=1, ls="--", label="dynamic pressure %.0f kPa" % (p.qbar_max / 1e3))
	a2.plot(Vv, alt(rho_n) / 1e3, color=ORANGE, lw=1, ls="--", label="load %.1f g" % p.n_max)
	a2.plot(Vv, alt(rho_eq) / 1e3, color=AQUA, lw=1, ls="--", label="equilibrium glide, wings level (the ceiling)")
	a2.plot(C["v"], C["h"] / 1e3, color=INK, lw=2, label="flown")
	a2.set_xlim(7700, 700)
	a2.set_ylim(20, 125)
	a2.set_xlabel("Earth-relative speed [m/s]", fontsize=9, color=INK2)
	a2.set_ylabel("altitude [km]", fontsize=9, color=INK2)
	a2.set_title("The corridor: below the walls the vehicle overheats or overloads, above it cannot hold up", fontsize=10.5, color=INK, loc="left")
	a2.legend(frameon=False, fontsize=8.5, loc="upper right")
	_style(a2)
	a3 = fig.add_axes([0.05, 0.38, 0.42, 0.26])
	g = C["mode"] >= GL
	a3.plot(C["v"], C["drag"], color=INK, lw=1.8, label="measured drag (accelerometers)")
	a3.plot(C["v"][g], C["d_ref"][g], color=BLUE, lw=1.2, ls="--", label="reference drag")
	for e, nm in (("GLIDE", "glide"), ("TRANS", "transition")):
		if e in r["events"]:
			k = np.searchsorted(t, r["events"][e])
			a3.axvline(C["v"][k], color=STRUCT, lw=0.8)
			a3.text(C["v"][k] - 40, 0.2, nm, fontsize=8, color=INK2, rotation=90, va="bottom")
	a3.set_xlim(7700, 700)
	a3.set_xlabel("Earth-relative speed [m/s]", fontsize=9, color=INK2)
	a3.set_ylabel("drag acceleration [m/s\u00b2]", fontsize=9, color=INK2)
	a3.set_title("Drag tracking: drag is range (range = \u222b V dV / D)", fontsize=10.5, color=INK, loc="left")
	a3.legend(frameon=False, fontsize=8.5, loc="upper left")
	_style(a3)
	a4 = fig.add_axes([0.55, 0.38, 0.42, 0.26])
	a4.plot(t, C["sigma"], color=INK, lw=1.6, label="bank about the velocity vector")
	a4.plot(t, C["sigma_cmd"], color=BLUE, lw=1, ls="--", label="commanded")
	a4b = a4.twinx()
	a4b.plot(t, C["dpsi"], color=ORANGE, lw=1.2, label="heading error to the HAC exit")
	a4b.set_ylim(-40, 40)
	a4b.tick_params(colors=ORANGE, labelsize=8.5)
	for s in ("top", "left", "bottom"):
		a4b.spines[s].set_visible(False)
	a4b.spines["right"].set_color(ORANGE)
	a4b.set_ylabel("heading error [deg]", fontsize=9, color=ORANGE)
	a4.set_ylim(-100, 100)
	a4.set_xlabel("time from entry interface [s]", fontsize=9, color=INK2)
	a4.set_ylabel("bank [deg]", fontsize=9, color=INK2)
	a4.set_title("Bank: its size sets the drag, its sign flips when the heading error leaves the deadband", fontsize=10.5, color=INK, loc="left")
	a4.legend(frameon=False, fontsize=8.5, loc="upper left")
	a4b.legend(frameon=False, fontsize=8.5, loc="upper right")
	_style(a4)
	a5 = fig.add_axes([0.05, 0.05, 0.27, 0.27])
	a5.plot(t, C["heat"] / 1e4, color=RED, lw=1.6, label="nose heating [W/cm\u00b2]")
	a5.plot(t, C["qbar"] / 100, color=PURPLE, lw=1.6, label="dynamic pressure [100 Pa]")
	a5.plot(t, C["nz"] * 10, color=ORANGE, lw=1.6, label="load [0.1 g]")
	a5.set_xlabel("time from entry interface [s]", fontsize=9, color=INK2)
	a5.set_title("Heating, dynamic pressure, load", fontsize=10.5, color=INK, loc="left")
	a5.legend(frameon=False, fontsize=8.5, loc="upper left")
	_style(a5)
	a6 = fig.add_axes([0.37, 0.05, 0.27, 0.27])
	a6.plot(t, C["alpha"], color=INK, lw=1.6, label="angle of attack")
	a6.plot(t, C["alpha_cmd"], color=BLUE, lw=1, ls="--", label="profile (I-load against speed)")
	a6.plot(t, 0.5 * (C["ell"] + C["elr"]), color=ORANGE, lw=1.2, label="elevons (collective)")
	a6.plot(t, C["beta"] * 10, color=AQUA, lw=1, label="sideslip \u00d710")
	a6.set_xlabel("time from entry interface [s]", fontsize=9, color=INK2)
	a6.set_ylabel("[deg]", fontsize=9, color=INK2)
	a6.set_title("Angle of attack, elevons (body flap fixed at %.0f), sideslip" % p.bf_trim, fontsize=10.5, color=INK, loc="left")
	a6.legend(frameon=False, fontsize=8.5, loc="center left")
	_style(a6)
	a7 = fig.add_axes([0.70, 0.05, 0.27, 0.27])
	a7.plot(t, C["w_roll"], color=BLUE, lw=1.6, label="roll on the ailerons")
	a7.plot(t, C["w_pitch"], color=AQUA, lw=1.6, label="pitch on the elevons")
	a7.plot(t, C["w_yaw"], color=PURPLE, lw=1.6, label="yaw on the rudders")
	a7.plot(t, C["jet_imp"] / max(C["jet_imp"][-1], 1.0), color=INK, lw=1.2, ls="--",
	        label="jet impulse (fraction of %.0f N s)" % C["jet_imp"][-1])
	a7.set_xlabel("time from entry interface [s]", fontsize=9, color=INK2)
	a7.set_ylabel("share on the surfaces (the rest: jets)", fontsize=9, color=INK2)
	a7.set_title("Jets to surfaces, axis by axis", fontsize=10.5, color=INK, loc="left")
	a7.legend(frameon=False, fontsize=8.5, loc="center left")
	_style(a7)
	fig.savefig(path, dpi=100, bbox_inches="tight")
	plt.close(fig)


def fig_cases(runs, path, summary):
	fig = plt.figure(figsize=(15, 12), dpi=100)
	pal = plt.get_cmap("tab20")
	ax = fig.add_axes([0.05, 0.56, 0.42, 0.40])
	a2 = fig.add_axes([0.55, 0.56, 0.42, 0.40])
	for i, (name, r, A, row) in enumerate(runs):
		C = _cols(A)
		c, lw = (INK, 2.0) if i == 0 else (pal(i % 20), 1.0)
		ax.plot(C["v"], C["drag"], color=c, lw=lw, label=name)
		a2.plot(C["t"], C["range"] / 1e3, color=c, lw=lw)
	ax.set_xlim(7700, 700)
	ax.set_xlabel("Earth-relative speed [m/s]", fontsize=9, color=INK2)
	ax.set_ylabel("drag acceleration [m/s\u00b2]", fontsize=9, color=INK2)
	ax.set_title("Drag against speed: each case flies its own profile (the range factor)", fontsize=10.5, color=INK, loc="left")
	ax.legend(frameon=False, fontsize=7.4, ncol=2, loc="upper left")
	_style(ax)
	a2.set_yscale("symlog", linthresh=100)
	a2.axhline(0, color=STRUCT, lw=0.8)
	a2.set_xlabel("time from entry interface [s]", fontsize=9, color=INK2)
	a2.set_ylabel("range to the TAEM interface [km] (log above 100)", fontsize=9, color=INK2)
	a2.set_title("Range to go (around the HAC, as TAEM measures it)", fontsize=10.5, color=INK, loc="left")
	_style(a2)
	names = [n for n, *_ in runs]
	yy = np.arange(len(runs))[::-1]
	S = summary.index
	for j, (lab, key, fmt) in enumerate((("range left at the TAEM interface [km]", "if_range_km", "%+.1f"),
	                                     ("TAEM energy error, max [m]", "taem_eerr_m", "%.0f"),
	                                     ("peak nose heating [W/cm\u00b2]", "heat_wcm2", "%.0f"),
	                                     ("touchdown sink [m/s]", "td_sink", "%.2f"))):
		a = fig.add_axes([0.05 + j * 0.24, 0.05, 0.2, 0.43])
		vals = [row[S(key)] for *_, row in runs]
		a.barh(yy, vals, color=[INK if i == 0 else BLUE for i in range(len(vals))], height=0.6)
		for y_, v in zip(yy, vals):
			a.text(v, y_, " " + fmt % v + " ", va="center", fontsize=7.4, color=INK, ha="left" if v >= 0 else "right")
		a.set_yticks(yy)
		a.set_yticklabels(names if j == 0 else [""] * len(names), fontsize=7.8)
		a.set_title(lab, fontsize=9.5, color=INK, loc="left")
		_style(a)
		a.grid(axis="y", visible=False)
	fig.savefig(path, dpi=100, bbox_inches="tight")
	plt.close(fig)


def all_figures(runs, figs):
	import wr_ent_campaign as WC
	efs = wr_ent.entry_software()
	os.makedirs(figs, exist_ok=True)
	fig_nominal(runs[0][1], runs[0][2], efs, os.path.join(figs, "wr_entry_nominal.png"))
	fig_cases(runs, os.path.join(figs, "wr_entry_cases.png"), WC.SUMMARY)
