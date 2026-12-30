#!/usr/bin/env python3
"""Step 22: linear analysis of the waverider's entry attitude control (fsw/wr_ent.c) along the nominal entry.

  PYTHONPATH=.pylib python3 lv/wr_ent_control.py [--run results/wr_ent_campaign/nominal/wr_entry.csv] [--fig docs/wr_entry_control.png]

At points along the nominal entry (by Earth-relative speed): the airframe is linearised (the 6-DOF equations of
lv/wr_vehicle.py at that point's speed, angle of attack and density, wings level about the velocity vector); the five
surface actuators are added (first-order lag); the jets are ideal torque sources (on average the pulse modulator
delivers the demanded moment; its deadband and minimum on-time are left out); the whole is sampled at the flight
software's 60 Hz with a zero-order hold; and the entry control law, written here as the same equations as the C (gains,
blends and onboard tables from the flight software library), is closed around it. Reported per point:
  airframe   the open-loop lateral-directional modes, the directional stability that counts at high alpha
             (Cn_beta,dynamic) and the lateral-control departure parameter (LCDP: whether rolling with the ailerons
             yaws the vehicle the right way)
  margins    loop at a time, broken at the moment demand of each axis (roll, pitch, yaw: what is then split between
             surfaces and jets): crossover, phase margin, delay margin, and the range of loop gain that stays stable
"""
import argparse
import math
import os
import sys

import numpy as np
from scipy.linalg import expm

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import land  # noqa: E402
import wr_vehicle as V  # noqa: E402
import wr_land as WL  # noqa: E402
from wrfsw import EntrySoftware  # noqa: E402

DT = 1.0 / 60.0
NX, NU, NJ, NC = 10, 5, 3, 2            # plant [u v w p q r phi theta psi h], surfaces (SURF), jet moments, controller (i_alpha, tau_i)
SPEEDS = [7300.0, 6500.0, 5500.0, 4500.0, 3500.0, 2500.0, 1800.0, 1300.0, 1000.0, 800.0]
AXES = ("roll", "pitch", "yaw")
H_RHO = 7200.0                           # density scale height about each point [m]
W_SLOW = 0.2                             # modes slower than this [rad/s] are the trajectory's (guidance), not the attitude loops'


def smooth(x, e):
	u = min(max((x - e[0]) / (e[1] - e[0]), 0.0), 1.0)
	return u * u * (3.0 - 2.0 * u)


def dcm(ph, th, ps):
	"""body to NED (as EC_BodyToNed)"""
	cph, sph, cth, sth, cps, sps = math.cos(ph), math.sin(ph), math.cos(th), math.sin(th), math.cos(ps), math.sin(ps)
	return np.array([[cth * cps, sph * sth * cps - cph * sps, cph * sth * cps + sph * sps],
	                 [cth * sps, sph * sth * sps + cph * cps, cph * sth * sps - sph * cps],
	                 [-sth, sph * cth, cph * cth]])


def air(x):
	"""alpha, beta, bank about the velocity vector, the velocity unit vector (body) (as EC_Air)"""
	vb = np.array(x[:3])
	Vt = np.linalg.norm(vb)
	C = dcm(x[6], x[7], x[8])
	vn = C @ vb / Vt
	a, b = math.atan2(vb[2], vb[0]), math.asin(vb[1] / Vt)
	up = np.array([0.0, 0.0, -1.0])
	upp = up - (-vn[2]) * vn
	upp /= max(np.linalg.norm(upp), 1e-9)
	er = np.cross(vn, upp)
	zb = -C[:, 2]
	l = zb - (zb @ vn) * vn
	return a, b, math.atan2(l @ er, l @ upp), vb / Vt


class Point:
	"""one point of the nominal entry, the onboard software at that point, and the linearised airframe"""

	def __init__(self, row, efs, T, mass, cg, I):
		self.V, self.h, self.alpha, self.mach, self.qbar = row["v"], row["h"], math.radians(row["alpha"]), row["mach"], row["qbar"]
		self.rho, self.sos = 2.0 * self.qbar / self.V ** 2, self.V / self.mach
		self.efs, self.p, self.T, self.mass, self.cg, self.I = efs, efs.p, T, mass, cg, I
		p = self.p
		it = lambda n: float(np.interp(self.V, list(p.v_tab), list(getattr(p, n))))
		self.de_t, self.cmde, self.clda, self.cnda, self.cndr = it("de_trim"), it("cm_de"), it("cl_da"), it("cn_da"), it("cn_dr")
		self.wr, self.wp, self.wy = smooth(self.qbar, p.q_roll), smooth(self.qbar, p.q_pitch), 1.0 - smooth(self.V, p.v_rud)
		self.sb = p.sb_nom * (1.0 - smooth(self.V, p.v_sb))
		de = V.trim_elevon(T, self.mach, math.degrees(self.alpha), cg, bf=p.bf_trim)
		self.u0 = np.array([de, de, p.bf_trim, self.sb, -self.sb])
		g = math.radians(row["gam"])
		a = self.alpha
		self.x0 = np.array([self.V * math.cos(a), 0.0, self.V * math.sin(a), 0, 0, 0, 0.0, a + g, 0.0, self.h])
		self.linearise()

	def f(self, x, u, tj):
		isa0 = V.isa
		# the point's density (exponential about it, scale height H_RHO) and speed of sound (the model's table stops at 47 km)
		V.isa = lambda h: (self.rho * math.exp(-(h - self.h) / H_RHO), self.sos)
		try:
			d = V.eom(self.T, x, u, self.mass, self.cg, self.I)
		finally:
			V.isa = isa0
		d[3:6] += np.linalg.solve(self.I, tj)
		return d

	def linearise(self):
		x0, u0, j0 = self.x0, self.u0, np.zeros(3)
		A, B, Bj = np.zeros((NX, NX)), np.zeros((NX, NU)), np.zeros((NX, NJ))
		for k in range(NX):
			e = np.zeros(NX)
			e[k] = 1e-2 if k < 3 or k == 9 else 1e-4
			A[:, k] = (self.f(x0 + e, u0, j0) - self.f(x0 - e, u0, j0)) / (2 * e[k])
		for k in range(NU):
			e = np.zeros(NU)
			e[k] = 0.25
			B[:, k] = (self.f(x0, u0 + e, j0) - self.f(x0, u0 - e, j0)) / 0.5
		for k in range(NJ):
			e = np.zeros(NJ)
			e[k] = 1.0
			Bj[:, k] = (self.f(x0, u0, j0 + e) - self.f(x0, u0, j0 - e)) / 2.0
		self.A, self.B, self.Bj = A, B, Bj

	def law(self, x, xc, override=None):
		"""wr_ent.c's control at plant state x (guidance commands held: alpha at the point's, wings level); returns
		surface commands, jet moments, controller-state rates and the raw moment demand"""
		p = self.p
		al, be, sg, vh = air(x)
		w = np.array(x[3:6])
		Id = np.array([p.ixx, p.iyy, p.izz])
		sigdot = min(max(p.k_sig * (0.0 - sg), -p.sigdot_max), p.sigdot_max)
		e_a = self.alpha - al
		wc = sigdot * vh + np.array([0.0, p.k_alpha * e_a + p.ki_alpha * xc[0], p.k_beta * be])
		ew = wc - w
		tq = Id * np.array(p.k_w) * ew
		tq[1] += xc[1]
		raw = tq.copy()
		if override is not None:
			tq[override[0]] = override[1]
		qsc, qsb = self.qbar * p.sref * p.cref, self.qbar * p.sref * p.bref
		de_i = self.wp * tq[1] / (qsc * self.cmde) if self.wp > 0 else 0.0
		dr = self.wy * tq[2] / (qsb * self.cndr) if self.wy > 0 and abs(self.cndr) > 1e-6 else 0.0
		da = self.wr * tq[0] / (qsb * self.clda) if self.wr > 0 else 0.0     # linear: inside the yaw-jet limit
		u = np.array([self.de_t + de_i + da, self.de_t + de_i - da, p.bf_trim, self.sb + dr, -self.sb + dr])
		tj = tq - np.array([qsb * self.clda * da, qsc * self.cmde * de_i, qsb * self.cnda * da + qsb * self.cndr * dr])
		dxc = np.array([e_a, Id[1] * p.ki_w * ew[1] if self.wp > 0.5 else 0.0])
		return u, tj, dxc, raw

	def discrete(self):
		"""z = [x, actuator positions, controller]; the law linearised about the point; returns the pieces"""
		lam = V.ACT["lag"]
		n = NX + NU
		Ac = np.zeros((n, n))
		Ac[:NX, :NX], Ac[:NX, NX:] = self.A, self.B
		Ac[NX:, NX:] = -lam * np.eye(NU)
		Bc = np.zeros((n, NU + NJ))
		Bc[NX:, :NU] = lam * np.eye(NU)
		Bc[:NX, NU:] = self.Bj
		E = expm(np.block([[Ac, Bc], [np.zeros((NU + NJ, n + NU + NJ))]]) * DT)
		return E[:n, :n], E[:n, n:]

	def loop(self, ch):
		"""the loop broken at the moment demand of axis ch: z+ = Ao z + Bo v, y = Cy z (y: the demand computed, v: the
		demand used downstream); the closed loop is v = y"""
		Ad, Bd = self.discrete()
		n = NX + NU
		N = n + NC
		x0, xc0 = self.x0, np.zeros(NC)
		u0, j0, _, r0 = self.law(x0, xc0)

		def outs(z, v):
			x = x0 + z[:NX]
			u, tj, dxc, raw = self.law(x, xc0 + z[n:], (ch, r0[ch] + v))
			return np.r_[u - u0, tj - j0, dxc, raw[ch] - r0[ch]]
		m = NU + NJ + NC + 1
		K = np.zeros((m, N))
		for k in range(N):
			e = np.zeros(N)
			e[k] = 1e-4 if k < NX and k not in (0, 1, 2, 9) else (1e-2 if k < NX else 1e-3)
			K[:, k] = (outs(e, 0.0) - outs(-e, 0.0)) / (2 * e[k])
		Kv = (outs(np.zeros(N), 1e-3) - outs(np.zeros(N), -1e-3)) / 2e-3
		Ao = np.zeros((N, N))
		Ao[:n, :n] = Ad + Bd @ K[:NU + NJ, :n]
		Ao[:n, n:] = Bd @ K[:NU + NJ, n:]
		Ao[n:, :] = DT * K[NU + NJ:NU + NJ + NC, :]
		Ao[n:, n:] += np.eye(NC)
		Bo = np.zeros(N)
		Bo[:n] = Bd @ Kv[:NU + NJ]
		Bo[n:] = DT * Kv[NU + NJ:NU + NJ + NC]
		return Ao, Bo, K[-1], Kv[-1]

	def margins(self, ch):
		Ao, Bo, Cy, Dy = self.loop(ch)
		N = Ao.shape[0]
		w = np.logspace(-2, math.log10(math.pi / DT * 0.999), 1500)
		L = np.array([-(Cy @ np.linalg.solve(np.exp(1j * wk * DT) * np.eye(N) - Ao, Bo) + Dy) for wk in w])
		mag = np.abs(L)
		k = np.where((mag[:-1] >= 1) & (mag[1:] < 1))[0]
		out = dict(wc=float("nan"), pm=float("nan"), dm=float("nan"))
		if len(k):
			k = k[-1]
			pm = (180.0 + math.degrees(np.angle(L[k])) + 180) % 360 - 180
			out = dict(wc=w[k], pm=pm, dm=math.radians(pm) / w[k])

		def ok(g):
			return fast_stable(Ao + g * np.outer(Bo, Cy) / (1 - g * Dy))
		gr = []
		for d in (-1, 1):
			if not ok(1.0):
				gr.append(float("nan"))
				continue
			lo, hi = 0.0, 0.0
			while ok(math.exp(d * hi)) and hi < 5.0:
				lo, hi = hi, hi + 0.25
			for _ in range(25):
				mm = 0.5 * (lo + hi)
				lo, hi = (mm, hi) if ok(math.exp(d * mm)) else (lo, mm)
			gr.append(math.exp(d * lo))
		out["g_lo"], out["g_hi"] = gr
		out["w"], out["L"] = w, L
		return out

	def airframe(self):
		"""lateral-directional derivatives from the model at the point: Cn_beta,dyn, LCDP, and the open-loop modes"""
		T, M, a = self.T, self.mach, math.degrees(self.alpha)
		d0 = dict(zip(V.SURF, self.u0))
		c = lambda b, d: V.cm_about(V.coeffs(T, M, a, b, d), self.cg)
		cb = (c(1.0, d0) - c(-1.0, d0)) / 2.0
		cda = (c(0.0, dict(d0, ell=d0["ell"] + 1, elr=d0["elr"] - 1)) - c(0.0, dict(d0, ell=d0["ell"] - 1, elr=d0["elr"] + 1))) / 2.0
		ar = self.alpha
		p = self.p
		cnb_dyn = cb[5] * math.cos(ar) - p.izz / p.ixx * cb[3] * math.sin(ar)
		lcdp = cb[5] - cb[3] * cda[5] / cda[3]
		ev = np.linalg.eigvals(self.A[np.ix_([1, 3, 5, 6], [1, 3, 5, 6])])
		return dict(cnb=cb[5], clb=cb[3], cnb_dyn=cnb_dyn, lcdp=lcdp, nda_lda=cda[5] / cda[3], lat_eig=ev)


def modes(Ad):
	"""continuous-time equivalents ln(z)/T of a discrete system's poles"""
	return np.log(np.linalg.eigvals(Ad).astype(complex)) / DT


def fast_stable(Ad):
	"""the attitude loops are stable: every mode faster than W_SLOW decays (the slow ones, the trajectory's phugoid and
	heading, are guidance's to close)"""
	s = modes(Ad)
	return bool(np.all((s.real < 1e-6) | (np.abs(s) < W_SLOW)))


def closed_modes(P):
	"""all loops closed: the fast modes (frequency, damping), the least-damped first; and any slow unstable mode"""
	Ao, Bo, Cy, Dy = P.loop(0)
	s = modes(Ao + np.outer(Bo, Cy) / (1 - Dy))
	fast = sorted([(abs(x), -x.real / abs(x)) for x in s if abs(x) >= W_SLOW and x.imag >= 0], key=lambda t: t[1])
	slow = [x for x in s if abs(x) < W_SLOW and x.real > 1e-6 and x.imag >= 0]
	return fast, slow


def load_run(path):
	A = np.genfromtxt(path, delimiter=",", names=True)
	return A


def analyse(run_path, verbose=True):
	T = V.build_tables(False)
	efs = EntrySoftware()
	mass = V.mass_properties(("orbital-engine propellant",))[0] + WL.PROP_LEFT
	efs.load_vehicle(V, mass, land.RUNWAY, T)
	_, cg, I = V.mass_properties(("orbital-engine propellant",))
	R = load_run(run_path)
	rows = []
	for v in SPEEDS:
		k = int(np.argmin(np.abs(R["v"] - v) + 1e6 * (R["h"] > 100e3)))
		row = {n: float(R[n][k]) for n in R.dtype.names}
		P = Point(row, efs, T, mass, cg, I)
		af = P.airframe()
		mg = [P.margins(ch) for ch in range(3)]
		fast, slow = closed_modes(P)
		dr = [m for m in fast if 1.0 < m[0] < 20.0]
		rows.append(dict(V=P.V, h=P.h, alpha=math.degrees(P.alpha), mach=P.mach, qbar=P.qbar, wr=P.wr, wp=P.wp, wy=P.wy, af=af, mg=mg,
		                 fast=fast, slow=slow, zeta_min=min(m[1] for m in dr) if dr else float("nan"),
		                 w_zeta_min=min(dr, key=lambda m: m[1])[0] if dr else float("nan")))
		if verbose:
			print("V %5.0f m/s  h %5.1f km  alpha %4.1f  Mach %4.1f  qbar %5.0f Pa  surfaces: roll %.2f pitch %.2f yaw %.2f | Cnb %+.4f Clb %+.4f "
			      "Cnb_dyn %+.4f LCDP %+.4f Nda/Lda %+.2f" % (P.V, P.h / 1e3, math.degrees(P.alpha), P.mach, P.qbar, P.wr, P.wp, P.wy, af["cnb"],
			                                                  af["clb"], af["cnb_dyn"], af["lcdp"], af["nda_lda"]))
			ol = [x for x in af["lat_eig"] if x.imag > 0.5]
			print("      airframe Dutch roll %s | closed loop: least-damped fast mode %.2f rad/s at damping %.2f; slow unstable: %s" % (
				", ".join("%.2f rad/s damping %.3f" % (abs(x), -x.real / abs(x)) for x in ol) or "none", rows[-1]["w_zeta_min"], rows[-1]["zeta_min"],
				", ".join("%.3f%+.3fj" % (x.real, x.imag) for x in slow) or "none"))
			for ax_, m in zip(AXES, mg):
				print("      %-5s crossover %5.2f rad/s  phase margin %5.1f deg  delay margin %4.0f ms  gain x%.2f..x%.2f" % (
					ax_, m["wc"], m["pm"], 1e3 * m["dm"], m["g_lo"], m["g_hi"]), flush=True)
	return rows


def figure(rows, path):
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	INK, INK2, STRUCT = "#191919", "#666666", "#b8b8b8"
	COL = {"roll": "#257de0", "pitch": "#f47230", "yaw": "#00b894"}
	v = np.array([r["V"] for r in rows])
	fig, axs = plt.subplots(2, 2, figsize=(14, 9), dpi=100)
	for (a, key, lab) in ((axs[0, 0], "pm", "phase margin [deg]"), (axs[0, 1], "dm", "delay margin [ms]"),
	                      (axs[1, 0], "g_hi", "gain margin: upper loop-gain factor [x]")):
		for ch, nm in enumerate(AXES):
			y = np.array([r["mg"][ch][key] for r in rows]) * (1e3 if key == "dm" else 1.0)
			a.plot(v, y, "o-", color=COL[nm], lw=2, ms=6, label=nm)
		a.set_xlim(7600, 600)
		a.set_xlabel("Earth-relative speed [m/s]", fontsize=9, color=INK2)
		a.set_ylabel(lab, fontsize=9, color=INK2)
	axs[0, 0].axhline(45, color=STRUCT, lw=1, ls="--")
	axs[0, 0].text(7500, 46.5, "45 deg", color=INK2, fontsize=8.5)
	axs[0, 0].legend(frameon=False, fontsize=9)
	axs[0, 0].set_title("Phase margin, loop at a time (broken at each axis's moment demand)", fontsize=10.5, color=INK, loc="left")
	axs[0, 1].set_title("Delay margin: extra transport delay each loop tolerates", fontsize=10.5, color=INK, loc="left")
	axs[1, 0].axhline(2, color=STRUCT, lw=1, ls="--")
	axs[1, 0].set_yscale("log")
	axs[1, 0].set_title("Gain margin: loop-gain factor at which each loop goes unstable", fontsize=10.5, color=INK, loc="left")
	a = axs[1, 1]
	for key, nm, c in (("wr", "roll on ailerons", COL["roll"]), ("wp", "pitch on elevons", COL["pitch"]), ("wy", "yaw on rudders", COL["yaw"])):
		a.plot(v, [r[key] for r in rows], "o-", color=c, lw=2, ms=6, label=nm)
	a2 = a.twinx()
	a2.plot(v, [r["af"]["lcdp"] * 1e3 for r in rows], "s--", color=INK, lw=1.2, ms=5, label="LCDP (x1000, per deg)")
	a2.axhline(0, color=STRUCT, lw=0.8)
	a2.set_ylabel("lateral-control departure parameter (x1000)", fontsize=9, color=INK2)
	a.set_xlim(7600, 600)
	a.set_ylim(-0.05, 1.05)
	a.set_xlabel("Earth-relative speed [m/s]", fontsize=9, color=INK2)
	a.set_ylabel("share of the axis on the surfaces (the rest: jets)", fontsize=9, color=INK2)
	a.set_title("Who flies each axis; and LCDP (< 0: ailerons alone yaw the wrong way)", fontsize=10.5, color=INK, loc="left")
	h1, l1 = a.get_legend_handles_labels()
	h2, l2 = a2.get_legend_handles_labels()
	a.legend(h1 + h2, l1 + l2, frameon=False, fontsize=8.5, loc="center left")
	for ax in list(axs.flat) + [a2]:
		ax.tick_params(colors=INK2, labelsize=9)
		for s in ("top",):
			ax.spines[s].set_visible(False)
		ax.grid(color="#eeeeee", lw=0.6)
	fig.tight_layout()
	fig.savefig(path, dpi=100, bbox_inches="tight")
	plt.close(fig)


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--run", default="results/wr_ent_campaign/nominal/wr_entry.csv")
	ap.add_argument("--fig", default=None)
	a = ap.parse_args()
	rows = analyse(a.run)
	if a.fig:
		figure(rows, a.fig)


if __name__ == "__main__":
	main()
