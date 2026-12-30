#!/usr/bin/env python3
"""Step 20: linear analysis of the waverider's control laws (fsw/wr_alg.c) around trimmed glides.

  python3 lv/wr_control.py [--fig docs/waverider_control.png]

For each approach speed: the airframe is linearised (the 6-DOF equations of lv/wr_vehicle.py, sea level, trimmed
glide), the five actuators are added (first-order lag), the whole is sampled at the flight software's 60 Hz with a
zero-order hold, and the control law, written here as the same equations as the C (gains and onboard tables from the
flight software library itself), is closed around it. Reported:
  poles     the airframe's and the closed loop's (as continuous-time equivalents: ln(z)/T)
  margins   loop at a time, broken at the actuator command (elevons symmetric, ailerons, rudders): the range of loop
            gain that stays stable (an unstable airframe has a LOWER gain margin too), the phase margin at crossover,
            and the delay margin (how much extra transport delay the loop tolerates)
  steps     closed-loop responses to a pitch-rate and a bank command
  rate      the largest angle-of-attack disturbance the pitch loop recovers from, against the actuators' rate limit
"""
import argparse
import math
import os
import sys

import numpy as np
from scipy.linalg import expm

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import wr_vehicle as V  # noqa: E402
from wrfsw import LandingSoftware  # noqa: E402

DT = 1.0 / 60.0
G0 = 9.80665
NX, NU = 10, 5                    # plant states [u v w p q r phi theta psi h], inputs SURF (ell elr bf rul rur)
SPEEDS = (50.0, 60.0, 70.0, 90.0, 110.0, 130.0)


def tab(T, alpha, mach):
	"""the flight software's bilinear lookup (wr_alg.c tab)"""
	from wrfsw import ALPHA_GRID, MACH_GRID
	a = math.degrees(alpha)
	fa = min(max((a - ALPHA_GRID[0]) / 2.0, 0.0), len(ALPHA_GRID) - 1.000001)
	ia, wa = int(fa), fa - int(fa)
	m = min(max(mach, MACH_GRID[0]), MACH_GRID[-1])
	im = 0
	while im < len(MACH_GRID) - 2 and m > MACH_GRID[im + 1]:
		im += 1
	wm = min(max((m - MACH_GRID[im]) / (MACH_GRID[im + 1] - MACH_GRID[im]), 0.0), 1.0)
	lo = T[im][ia] + wa * (T[im][ia + 1] - T[im][ia])
	hi = T[im + 1][ia] + wa * (T[im + 1][ia + 1] - T[im + 1][ia])
	return lo + wm * (hi - lo)


class Setup:
	def __init__(self, fsw_set=None):
		self.T = V.build_tables(False)
		self.fsw = LandingSoftware()
		self.tb = self.fsw.load_vehicle(V, self.T)
		if fsw_set:
			self.fsw.set(**fsw_set)
		# the landing: the orbital engine's propellant is burnt (a reserve left, as lv/wr_land.py)
		self.mass, self.cg, self.I = V.mass_properties(("orbital-engine propellant",))
		self.mass += 2.0


def plant(S, Vk, h=500.0):
	"""trimmed glide at airspeed Vk: x0, u0, A, B (continuous, body axes)"""
	a, de, gam, _, ok = V.trim_glide(S.T, Vk, h, mass=S.mass, cg=S.cg)
	ar, th = math.radians(a), math.radians(a + gam)
	x0 = np.array([Vk * math.cos(ar), 0, Vk * math.sin(ar), 0, 0, 0, 0, th, 0, h])
	u0 = np.array([de, de, 0.0, 0.0, 0.0])
	f = lambda x, u: V.eom(S.T, x, u, S.mass, S.cg, S.I)
	A, B = np.zeros((NX, NX)), np.zeros((NX, NU))
	for k in range(NX):
		e = np.zeros(NX)
		e[k] = 1e-2 if k < 3 or k == 9 else 1e-4
		A[:, k] = (f(x0 + e, u0) - f(x0 - e, u0)) / (2 * e[k])
	for k in range(NU):
		e = np.zeros(NU)
		e[k] = 0.25
		B[:, k] = (f(x0, u0 + e) - f(x0, u0 - e)) / 0.5
	return dict(V=Vk, alpha=a, de=de, gam=gam, x0=x0, u0=u0, A=A, B=B)


NC = 2                            # controller states: pitch integrator de_i [deg], command-model alpha a_m [rad]


def law(S, P, x, xc, cmd, sas=None):
	"""the control law of wr_alg.c (inner loops: pitch-rate command, bank hold), evaluated at plant state x and
	controller state xc = (de_i, a_m); cmd = (q_cmd, phi_cmd). Returns (surface commands [deg, SURF order], xc rates)."""
	de_i, a_m = xc
	p = S.fsw.p
	u, v, w, pr, q, r, ph, th = x[:8]
	Vt = math.sqrt(u * u + v * v + w * w)
	a, b = math.atan2(w, u), math.asin(v / Vt)
	rho, sos = V.isa(x[9])
	qbar = 0.5 * rho * Vt * Vt
	M = Vt / sos
	qb = max(qbar, p.qbar_min)
	# pitch (at the trim point's schedule: the schedule moves slowly compared with the loop)
	mde, ma = S.fsw.schedule(0.5 * rho * P["V"] ** 2, math.radians(P["alpha"]), P["V"] / sos)
	e = cmd[0] - q
	sas = p.sas if sas is None else sas
	de = de_i + p.k_q * e / mde - ((ma - p.ma_des) / mde * a if sas > 0.5 else 0.0)
	zal = max(qb * p.sref * p.cl_alpha / (p.mass * Vt), 0.3)
	if sas > 0.5:                                         # command model (wr_alg.c)
		de += -p.ma_des * a_m / mde
	dxc = np.array([p.ki_q * e / mde, cmd[0] - zal * a_m])
	# lateral
	ps, rs = pr * math.cos(a) + r * math.sin(a), r * math.cos(a) - pr * math.sin(a)
	p_cmd = p.k_phi * (cmd[1] - ph)
	psd = p.k_p * (p_cmd - ps)
	rsd = p.k_r * (G0 * math.sin(ph) * math.cos(th) / Vt - rs) + p.k_beta * b
	pdot, rdot = psd * math.cos(a) - rsd * math.sin(a), psd * math.sin(a) + rsd * math.cos(a)
	kq = 1.0 / (qb * p.sref * p.bref)
	c = np.array([(p.ixx * pdot + p.ixz * rdot) * kq - tab(p.cl_b, a, M) * b, (p.ixz * pdot + p.izz * rdot) * kq - tab(p.cn_b, a, M) * b])
	Bm = np.array([[tab(p.cl_da, a, M), tab(p.cl_dr, a, M)], [tab(p.cn_da, a, M), tab(p.cn_dr, a, M)]])
	da, dr = np.linalg.solve(Bm, c)
	return np.array([de + da, de - da, 0.0, dr, dr]), dxc


def discrete(S, P, lag=None):
	"""plant + actuators, ZOH at DT: z' = Ad z + Bd ucmd, z = [x (10), actuator positions (5)]"""
	lam = V.ACT["lag"] if lag is None else lag
	Ac = np.zeros((NX + NU, NX + NU))
	Ac[:NX, :NX], Ac[:NX, NX:] = P["A"], P["B"]
	Ac[NX:, NX:] = -lam * np.eye(NU)
	Bc = np.zeros((NX + NU, NU))
	Bc[NX:, :] = lam * np.eye(NU)
	n = NX + NU
	E = expm(np.block([[Ac, Bc], [np.zeros((NU, n + NU))]]) * DT)
	return E[:n, :n], E[:n, n:]


def law_matrices(S, P, sas=None):
	"""linearised law: ucmd = Kx dx + Kc_x xc + Kc cmd ; xc' = Lx dx + Lxc xc + Lc cmd (deviations from trim)"""
	x0, z = P["x0"], np.zeros(NC)
	u0, d0 = law(S, P, x0, z, (0.0, 0.0), sas)
	Kx, Lx = np.zeros((NU, NX)), np.zeros((NC, NX))
	for k in range(NX):
		e = np.zeros(NX)
		e[k] = 1e-3 if k < 3 or k == 9 else 1e-5
		up, lp = law(S, P, x0 + e, z, (0.0, 0.0), sas)
		um, lm = law(S, P, x0 - e, z, (0.0, 0.0), sas)
		Kx[:, k], Lx[:, k] = (up - um) / (2 * e[k]), (lp - lm) / (2 * e[k])
	Kxc, Lxc = np.zeros((NU, NC)), np.zeros((NC, NC))
	for k in range(NC):
		e = np.zeros(NC)
		e[k] = 1e-4
		up, lp = law(S, P, x0, e, (0.0, 0.0), sas)
		Kxc[:, k], Lxc[:, k] = (up - u0) / 1e-4, (lp - d0) / 1e-4
	Kc, Lc = np.zeros((NU, 2)), np.zeros((NC, 2))
	for k in range(2):
		cm = [0.0, 0.0]
		cm[k] = 1e-4
		up, lp = law(S, P, x0, z, cm, sas)
		Kc[:, k], Lc[:, k] = (up - u0) / 1e-4, (lp - d0) / 1e-4
	return Kx, Kxc, Kc, Lx, Lxc, Lc


TM = np.array([[1, 1, 0], [1, -1, 0], [0, 0, 0], [0, 0, 1], [0, 0, 1]], float)   # SURF commands from (de, da, dr)


def assemble(S, P, sas=None, lag=None):
	"""discrete plant + actuators + controller states: z = [x, act, xc]; returns A (open in the commands), the input
	matrix of the surface commands, the commands' dependence on z (Kz) and on cmd (Kcz), and the cmd input matrix"""
	Ad, Bd = discrete(S, P, lag)
	Kx, Kxc, Kc, Lx, Lxc, Lc = law_matrices(S, P, sas)
	n = NX + NU
	N = n + NC
	A = np.zeros((N, N))
	A[:n, :n] = Ad
	A[n:, :NX] = Lx * DT
	A[n:, n:] = np.eye(NC) + Lxc * DT
	Bu = np.zeros((N, NU))
	Bu[:n] = Bd
	Kz = np.zeros((NU, N))
	Kz[:, :NX] = Kx
	Kz[:, n:] = Kxc
	Bc = np.zeros((N, 2))
	Bc[n:] = Lc * DT
	return A, Bu, Kz, Kc, Bc


def closed_loop(S, P, gains=None, delay=0, sas=None, lag=None):
	"""discrete closed loop from cmd. gains: per-channel multipliers (elevon symmetric, aileron, rudder) on the
	commands, for the margin scans; delay: whole frames of extra transport delay on the commands"""
	A, Bu, Kz, Kc, Bc = assemble(S, P, sas, lag)
	Ti = np.linalg.pinv(TM)
	G = TM @ np.diag(gains if gains is not None else (1.0, 1.0, 1.0)) @ Ti
	K, Kcz = G @ Kz, G @ Kc
	N = A.shape[0]
	if delay == 0:
		return A + Bu @ K, Bc + Bu @ Kcz
	Nd = N + NU * delay
	Ab = np.zeros((Nd, Nd))
	Ab[:N, :N] = A
	Ab[:N, N + NU * (delay - 1):] = Bu
	Ab[N:N + NU, :N] = K
	for k in range(1, delay):
		Ab[N + NU * k:N + NU * (k + 1), N + NU * (k - 1):N + NU * k] = np.eye(NU)
	Bb = np.zeros((Nd, 2))
	Bb[:N] = Bc
	Bb[N:N + NU] = Kcz
	return Ab, Bb


def stable(A):
	return np.abs(np.linalg.eigvals(A)).max() < 1.0 + 1e-7    # heading and height are neutral (|z| = 1)


def gain_range(S, P, ch):
	"""loop-gain multipliers on channel ch (0 elevon, 1 aileron, 2 rudder) between which the loop is stable"""
	def ok(k):
		g = [1.0, 1.0, 1.0]
		g[ch] = k
		return stable(closed_loop(S, P, g)[0])
	if not ok(1.0):
		return float("nan"), float("nan")
	out = []
	for direction in (-1, 1):
		lo, hi = 0.0, 1.0
		k = 1.0
		while ok(math.exp(direction * k)) and k < 6:
			k += 0.5
		lo, hi = k - 0.5, k
		for _ in range(25):
			m = 0.5 * (lo + hi)
			if ok(math.exp(direction * m)):
				lo = m
			else:
				hi = m
		out.append(math.exp(direction * lo))
	return out[0], out[1]


def loop_response(S, P, ch, w):
	"""open-loop frequency response L(jw) broken at channel ch's command (others closed): L = -(returned)/injected"""
	A, Bu, Kz, Kc, Bc = assemble(S, P)
	Ti = np.linalg.pinv(TM)
	Kch = Ti @ Kz                                           # channel commands from the state (3 x N)
	mask = np.ones(3)
	mask[ch] = 0.0
	A = A + Bu @ TM @ np.diag(mask) @ Kch
	Bi = (Bu @ TM[:, ch])[:, None]
	C = Kch[ch][None, :]
	N = A.shape[0]
	return np.array([-(C @ np.linalg.solve(np.exp(1j * wk * DT) * np.eye(N) - A, Bi))[0, 0] for wk in w])


def margins(S, P, ch):
	w = np.logspace(-1, math.log10(math.pi / DT * 0.999), 1500)
	L = loop_response(S, P, ch, w)
	mag = np.abs(L)
	k = np.where((mag[:-1] >= 1) & (mag[1:] < 1))[0]
	if not len(k):
		return dict(wc=float("nan"), pm=float("nan"), dm=float("nan"), w=w, L=L)
	k = k[-1]
	wc = w[k]
	pm = 180.0 + math.degrees(np.angle(L[k]))
	pm = (pm + 180) % 360 - 180
	return dict(wc=wc, pm=pm, dm=math.radians(pm) / wc, w=w, L=L)


def step(S, P, cmd, t_end=3.0, delay=0, sas=None):
	A, B = closed_loop(S, P, delay=delay, sas=sas)
	x = np.zeros(A.shape[0])
	out = []
	for k in range(int(t_end / DT)):
		out.append(x[:NX + NU].copy())
		x = A @ x + B @ np.asarray(cmd)
	return np.arange(len(out)) * DT, np.array(out)


def rate_limit_recovery(S, P, rate, a_max=20.0):
	"""largest initial angle-of-attack disturbance [deg] the pitch loop brings back with actuators limited to rate
	[deg/s] (nonlinear in the rate limit only: the plant and the law are the linear ones)"""
	Ac, Bc = P["A"], P["B"]
	Kx, Kxc, Kc, Lx, Lxc, Lc = law_matrices(S, P)
	lam = V.ACT["lag"]
	Vk = P["V"]

	def recovers(da):
		x = np.zeros(NX)
		x[2] = Vk * math.radians(da)                        # w: an angle-of-attack step
		act = np.zeros(NU)
		xc = np.zeros(NC)
		sub = 10
		for k in range(int(4.0 / DT)):
			ucmd = Kx @ x + Kxc @ xc
			ucmd = np.clip(ucmd + P["u0"], -30, 30) - P["u0"]
			for _ in range(sub):
				h = DT / sub
				x = x + h * (Ac @ x + Bc @ act)
				act = act + np.clip(lam * (ucmd - act), -rate, rate) * h
			xc = xc + (Lx @ x + Lxc @ xc) * DT
			if abs(x[2]) > Vk * 0.6 or abs(x[4]) > 3:
				return False
		return abs(x[2]) < Vk * math.radians(0.5) and abs(x[4]) < 0.02
	lo, hi = 0.0, a_max
	if recovers(hi):
		return hi
	for _ in range(14):
		m = 0.5 * (lo + hi)
		if recovers(m):
			lo = m
		else:
			hi = m
	return lo


def poles(A):
	z = np.linalg.eigvals(A)
	return np.log(z.astype(complex)) / DT


def describe(s):
	s = sorted([x for x in s if x.imag >= -1e-9 and abs(x) > 1e-3], key=lambda x: -abs(x))
	out = []
	for x in s:
		if abs(x.imag) > 1e-6:
			out.append("%.2f Hz z %.2f" % (abs(x) / (2 * math.pi), -x.real / abs(x)))
		else:
			out.append("%+.2f" % x.real)
	return out


def analyse(S, verbose=True):
	rows = []
	for Vk in SPEEDS:
		P = plant(S, Vk)
		ol = np.linalg.eigvals(P["A"][np.ix_([0, 1, 2, 3, 4, 5, 6, 7], [0, 1, 2, 3, 4, 5, 6, 7])])
		A, _ = closed_loop(S, P)
		cl = poles(A)
		m = [margins(S, P, ch) for ch in range(3)]
		g = [gain_range(S, P, ch) for ch in range(3)]
		rows.append(dict(P=P, ol=ol, cl=cl, m=m, g=g))
		if verbose:
			print("V %3.0f m/s alpha %5.1f elevon %5.1f glide %5.1f" % (Vk, P["alpha"], P["de"], P["gam"]))
			print("   airframe poles: %s" % ", ".join(describe(ol)))
			print("   closed loop:    %s" % ", ".join(describe(cl)))
			for ch, name in enumerate(("pitch (elevons)", "roll (ailerons)", "yaw (rudders)")):
				print("   %-16s gain x%.2f..x%.2f (%+.1f/%+.1f dB), crossover %.1f rad/s, phase margin %.0f deg, delay margin %.0f ms" % (
					name, g[ch][0], g[ch][1], 20 * math.log10(g[ch][0]), 20 * math.log10(g[ch][1]), m[ch]["wc"], m[ch]["pm"], 1000 * m[ch]["dm"]))
	return rows


def main():
	ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
	ap.add_argument("--fig", default=os.path.join(V.ROOT, "docs", "waverider_control.png"))
	ap.add_argument("--no-fig", action="store_true")
	a = ap.parse_args()
	S = Setup()
	rows = analyse(S)
	print("rate-limit check (largest alpha disturbance recovered, deg):")
	for Vk in (50.0, 90.0, 130.0):
		P = plant(S, Vk)
		print("   V %3.0f: " % Vk + "  ".join("%3.0f deg/s: %4.1f" % (r, rate_limit_recovery(S, P, r)) for r in (15, 30, 60, 120)))
	if not a.no_fig:
		figure(S, rows, a.fig)


def figure(S, rows, path):
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	fig, ax = plt.subplots(2, 3, figsize=(15, 8.6))
	cols = plt.cm.viridis(np.linspace(0.05, 0.85, len(rows)))
	# poles
	a0 = ax[0, 0]
	for r, c in zip(rows, cols):
		ol, cl = r["ol"], r["cl"]
		a0.plot(ol.real, ol.imag, "x", color=c, ms=8, mew=2)
		cl = cl[np.abs(cl) > 1e-3]
		a0.plot(cl.real, cl.imag, "o", mfc="none", color=c, ms=6, label="%.0f m/s" % r["P"]["V"])
	a0.axvline(0, color="k", lw=0.8)
	a0.set_xlim(-25, 8)
	a0.set_ylim(-1, 16)
	a0.set_xlabel("real [1/s]")
	a0.set_ylabel("imaginary [rad/s]")
	a0.set_title("poles: airframe (x) and closed loop (o)")
	a0.legend(fontsize=8, ncol=2)
	a0.grid(alpha=0.3)
	# pitch loop Bode (Nichols-like: gain and phase)
	a1 = ax[0, 1]
	for r, c in zip(rows[::2], cols[::2]):
		m = r["m"][0]
		a1.semilogx(m["w"], 20 * np.log10(np.abs(m["L"])), color=c, lw=2, label="%.0f m/s: PM %.0f deg at %.1f rad/s" % (r["P"]["V"], m["pm"], m["wc"]))
	a1.axhline(0, color="k", lw=0.8)
	a1.set_xlabel("frequency [rad/s]")
	a1.set_ylabel("|L| [dB]")
	a1.set_ylim(-40, 40)
	a1.set_title("pitch loop, broken at the elevon command")
	a1.legend(fontsize=8)
	a1.grid(alpha=0.3, which="both")
	a1b = a1.twinx()
	for r, c in zip(rows[::2], cols[::2]):
		m = r["m"][0]
		ph = np.degrees(np.unwrap(np.angle(m["L"])))
		a1b.semilogx(m["w"], ph, "--", color=c, lw=1)
	a1b.set_ylabel("phase [deg] (dashed)")
	# margins against speed
	a2 = ax[0, 2]
	Vs = [r["P"]["V"] for r in rows]
	for ch, (name, c) in enumerate(zip(("pitch", "roll", "yaw"), ("#257de0", "#f47230", "#00b894"))):
		a2.plot(Vs, [r["m"][ch]["pm"] for r in rows], "o-", color=c, lw=2, label="%s: phase margin [deg]" % name)
		a2.plot(Vs, [1000 * r["m"][ch]["dm"] for r in rows], "s--", color=c, lw=1, label="%s: delay margin [ms]" % name)
	a2.axhline(45, color="#888", lw=0.8)
	a2.set_xlabel("airspeed [m/s]")
	a2.set_title("margins (loop at a time)")
	a2.legend(fontsize=7)
	a2.grid(alpha=0.3)
	# pitch step responses
	a3 = ax[1, 0]
	for r, c in zip(rows[::2], cols[::2]):
		t, X = step(S, r["P"], (math.radians(5.0), 0.0))
		a3.plot(t, np.degrees(X[:, 4]), color=c, lw=2, label="%.0f m/s" % r["P"]["V"])
		a3.plot(t, np.degrees(X[:, 2] / r["P"]["V"]), ":", color=c, lw=1.2)
	a3.set_xlabel("time [s]")
	a3.set_ylabel("deg/s, deg")
	a3.set_title("pitch-rate command 5 deg/s: q (solid), alpha change (dotted)")
	a3.legend(fontsize=8)
	a3.grid(alpha=0.3)
	# bank step
	a4 = ax[1, 1]
	for r, c in zip(rows[::2], cols[::2]):
		t, X = step(S, r["P"], (0.0, math.radians(10.0)), t_end=4.0)
		a4.plot(t, np.degrees(X[:, 6]), color=c, lw=2, label="%.0f m/s bank" % r["P"]["V"])
		a4.plot(t, np.degrees(np.arcsin(X[:, 1] / r["P"]["V"])), ":", color=c, lw=1.2)
	a4.set_xlabel("time [s]")
	a4.set_ylabel("deg")
	a4.set_title("bank command 10 deg: bank (solid), sideslip (dotted)")
	a4.legend(fontsize=8)
	a4.grid(alpha=0.3)
	# rate limit
	a5 = ax[1, 2]
	rates = [10, 15, 20, 30, 45, 60, 90, 120]
	for r, c in zip(rows[::2], cols[::2]):
		a5.plot(rates, [rate_limit_recovery(S, r["P"], k) for k in rates], "o-", color=c, lw=2, label="%.0f m/s" % r["P"]["V"])
	a5.axvline(V.ACT["rate"], color="#888", lw=0.8)
	a5.set_xlabel("actuator rate limit [deg/s]")
	a5.set_ylabel("largest alpha disturbance recovered [deg]")
	a5.set_title("the rate limit sets the recoverable upset")
	a5.legend(fontsize=8)
	a5.grid(alpha=0.3)
	fig.tight_layout()
	fig.savefig(path, dpi=110)
	print("written", path)


if __name__ == "__main__":
	main()
