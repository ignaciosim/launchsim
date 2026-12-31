"""A waverider in place of the HL-20 (step 18, README chapter 22): geometry, hypersonic aerodynamics and heating.

A waverider is designed backwards from a flow field. Take a cone flying at the design Mach number: it carries a
conical shock, and the flow between shock and cone is known exactly (Taylor-Maccoll). Choose a curve on the shock;
let it be the leading edge. The upper surface runs from the leading edge straight back, parallel to the free stream
(it does not disturb the flow: a "free-stream surface"). The lower surface is made of the streamlines of the cone flow
that start on the leading edge. At the design point the shock then sits exactly on the leading edges, the
high-pressure air behind it is trapped under the vehicle and does not spill round the edges, and the lower-surface
pressure is the exact cone-flow pressure. That is what gives the high lift-to-drag ratio.

This module:
- solves the Taylor-Maccoll equation (the conical flow) and the oblique-shock and Prandtl-Meyer relations;
- builds a cone-derived waverider sized to the launcher's fairing and the spaceplane's mass, as a closed triangle
  mesh (structural frame as lv/spaceplane.py: x aft from the nose, y right, z up);
- estimates its aerodynamics off the design point with a panel method (each windward panel as a tangent cone or
  wedge, each leeward panel as a Prandtl-Meyer expansion), checked against the exact flow at the design point, plus
  laminar/turbulent skin friction (Eckert reference temperature) and the drag of blunted leading edges;
- estimates heating: the stagnation point of the blunted nose (Sutton-Graves), the swept leading edges (swept
  cylinder), radiative-equilibrium temperatures.

Everything here is ASSUMED-level engineering: no wind-tunnel data exist for this shape. The air is a perfect gas
(gamma 1.4): at entry speeds real-gas effects change shock angles and pressures by some per cent, and change heating
more; see README 22.

  python3 lv/waverider.py              # the report: the checks, the chosen shape, its drag and stability
  python3 lv/waverider.py --search     # first, the design search (results/waverider/search*.npy, about 5 minutes)
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)

G = 1.4                                  # ratio of specific heats (perfect gas, ASSUMED)
R_AIR = 287.053
SIGMA = 5.670e-8
K_SG = 1.7415e-4                         # Sutton-Graves constant for air [SI: W/m^2 with rho kg/m^3, V m/s, R m]


# ------------------------------------------------------------------------------------------ gas dynamics
def oblique(M, beta):
	"""flow deflection [rad], downstream Mach and static-pressure ratio behind an oblique shock of angle beta"""
	mn = M * np.sin(beta)
	tan_d = 2 / np.tan(beta) * (mn ** 2 - 1) / (M ** 2 * (G + np.cos(2 * beta)) + 2)
	d = np.arctan(tan_d)
	mn2 = np.sqrt((1 + 0.5 * (G - 1) * mn ** 2) / (G * mn ** 2 - 0.5 * (G - 1)))
	M2 = mn2 / np.sin(beta - d)
	pr = 1 + 2 * G / (G + 1) * (mn ** 2 - 1)
	return d, M2, pr


def wedge_cp(M, delta):
	"""tangent-wedge pressure coefficient for wedge angle(s) delta [rad] (weak shock); NaN beyond detachment"""
	delta = np.atleast_1d(np.asarray(delta, float))
	mu = math.asin(1 / M)
	b = np.linspace(mu + 1e-6, math.radians(89.9), 4000)
	d, _, pr = oblique(M, b)
	k = int(np.argmax(d))                                    # detachment: the largest deflection
	cp = (pr[:k + 1] - 1) / (0.5 * G * M ** 2)
	out = np.interp(delta, d[:k + 1], cp)
	out[delta > d[k]] = np.nan
	return out


def pm_nu(M):
	return math.sqrt((G + 1) / (G - 1)) * np.arctan(np.sqrt((G - 1) / (G + 1) * (M ** 2 - 1))) - np.arctan(np.sqrt(M ** 2 - 1))


def expansion_cp(M, turn):
	"""Prandtl-Meyer expansion of the free stream through angle(s) turn [rad] >= 0: pressure coefficient (>= vacuum)"""
	turn = np.atleast_1d(np.asarray(turn, float))
	nu_max = (math.sqrt((G + 1) / (G - 1)) - 1) * math.pi / 2
	Ms = np.geomspace(M, 400.0, 3000)
	nus = pm_nu(Ms)
	nu = pm_nu(M) + turn
	M2 = np.interp(nu, nus, Ms)
	pr = ((1 + 0.5 * (G - 1) * M ** 2) / (1 + 0.5 * (G - 1) * M2 ** 2)) ** (G / (G - 1))
	pr = np.where(nu >= min(nu_max, nus[-1]), 0.0, pr)
	return (pr - 1) / (0.5 * G * M ** 2)


def cp_max(M):
	"""stagnation-point pressure coefficient behind a normal shock (Rayleigh pitot formula)"""
	m2 = M * M
	p0 = ((G + 1) ** 2 * m2 / (4 * G * m2 - 2 * (G - 1))) ** (G / (G - 1)) * (1 - G + 2 * G * m2) / (G + 1)
	return (p0 - 1) / (0.5 * G * m2)


def taylor_maccoll(M, betas, dth=-2e-4):
	"""the conical flow behind shocks of angle(s) betas [rad] at free-stream Mach M. Integrates the Taylor-Maccoll
	equation inward from the shock to the cone surface (where the normal velocity vanishes). Returns per shock angle:
	the cone half-angle, the cone-surface pressure coefficient, and the solution as a function (theta -> Vr, Vtheta,
	pressure coefficient), all velocities in units of the maximum velocity"""
	betas = np.atleast_1d(np.asarray(betas, float))
	d, M2, pr = oblique(M, betas)
	V = (2 / ((G - 1) * M2 ** 2) + 1) ** -0.5
	vr, vt = V * np.cos(betas - d), -V * np.sin(betas - d)
	p02_pinf = pr * (1 + 0.5 * (G - 1) * M2 ** 2) ** (G / (G - 1))     # stagnation pressure behind the shock / p_inf
	qn = 0.5 * G * M ** 2

	def cp_of(vr, vt, sel=None):
		p0 = p02_pinf if sel is None else p02_pinf[sel]
		v2 = np.clip(vr ** 2 + vt ** 2, 0, 1 - 1e-12)
		Ml2 = 2 / (G - 1) * v2 / (1 - v2)
		return (p0 * (1 + 0.5 * (G - 1) * Ml2) ** (-G / (G - 1)) - 1) / qn

	def rhs(th, vr, vt):
		A = 0.5 * (G - 1) * (1 - vr ** 2 - vt ** 2)
		return vt, (vt ** 2 * vr - A * (2 * vr + vt / np.tan(th))) / (A - vt ** 2)
	th = betas.copy()
	cone = np.full(len(betas), np.nan)
	cpc = np.full(len(betas), np.nan)
	hist = [(th.copy(), vr.copy(), vt.copy())]
	active = np.ones(len(betas), bool)
	for _ in range(20000):
		if not active.any():
			break
		h = dth
		k1 = rhs(th, vr, vt)
		k2 = rhs(th + h / 2, vr + h / 2 * k1[0], vt + h / 2 * k1[1])
		k3 = rhs(th + h / 2, vr + h / 2 * k2[0], vt + h / 2 * k2[1])
		k4 = rhs(th + h, vr + h * k3[0], vt + h * k3[1])
		nvr = vr + h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
		nvt = vt + h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
		nth = th + h
		cross = active & (nvt >= 0)
		if cross.any():                                        # the cone surface: interpolate to vt = 0
			f = vt[cross] / (vt[cross] - nvt[cross])
			cone[cross] = th[cross] + f * h
			cpc[cross] = cp_of(vr[cross] + f * (nvr[cross] - vr[cross]), 0.0, cross)
			active &= ~cross
		vr, vt, th = np.where(active, nvr, vr), np.where(active, nvt, vt), np.where(active, nth, th)
		hist.append((th.copy(), vr.copy(), vt.copy()))
	TH = np.array([x[0] for x in hist])
	VR = np.array([x[1] for x in hist])
	VT = np.array([x[2] for x in hist])
	return cone, cpc, (TH, VR, VT, cp_of)


_CONE = {}


def cone_cp(M, delta):
	"""tangent-cone pressure coefficient for cone half-angle(s) delta [rad] at Mach M (exact conical flow, tabulated
	per Mach); NaN beyond the largest attached cone"""
	key = round(float(M), 4)
	if key not in _CONE:
		mu = math.asin(1 / M)
		b = np.linspace(mu + 1e-4, math.radians(80.0), 400)
		c, cp, _ = taylor_maccoll(M, b, dth=-5e-4)
		ok = np.isfinite(c)
		c, cp = c[ok], cp[ok]
		k = int(np.argmax(c))
		_CONE[key] = (np.r_[0.0, c[:k + 1]], np.r_[0.0, cp[:k + 1]])
	cs, cps = _CONE[key]
	delta = np.atleast_1d(np.asarray(delta, float))
	out = np.interp(delta, cs, cps)
	out[delta > cs[-1]] = np.nan
	return out


# ------------------------------------------------------------------------------------------ geometry
class Waverider:
	"""a cone-derived waverider. Design Mach Md, shock angle beta [deg]; the upper surface's trace in the base plane is
	z = -hc + (hc + z_tip) (|y| / s)^n, with the tips on the shock circle at angle phi_tip from the downward vertical;
	the vehicle is scaled to `length` (nose to base). Frame: structural (x aft from the nose, y right, z up), the cone
	axis above the vehicle."""

	def __init__(self, Md=18.0, beta=12.0, hc=0.22, phi_tip=40.0, n=1.4, length=2.85, ny=41, nx=36, r_le=0.010):
		self.Md, self.beta_d, self.hc_f, self.phi_tip, self.n, self.r_le = Md, beta, hc, phi_tip, n, r_le
		b = math.radians(beta)
		cone, _, (TH, VR, VT, cp_of) = taylor_maccoll(Md, [b])
		self.cone_angle = float(cone[0])
		th, vr, vt = TH[:, 0], VR[:, 0], VT[:, 0]
		keep = th >= self.cone_angle
		self._th, self._vr, self._vt = th[keep][::-1], vr[keep][::-1], vt[keep][::-1]      # ascending theta
		self._cp_of = cp_of
		# unit design: base plane at x = 1 (cone apex at the origin), shock radius tan(beta) there
		Rs = math.tan(b)
		hc = hc * Rs
		pt = math.radians(phi_tip)
		s, zt = Rs * math.sin(pt), -Rs * math.cos(pt)
		u = np.cos(np.linspace(math.pi, 0, ny))                  # -1..1, clustered at the tips
		ys = s * u
		zu = -hc + (hc + zt) * np.abs(u) ** n
		rr = np.hypot(ys, zu)
		out = rr > Rs                                              # outside the shock near the tips: onto it
		ys, zu = np.where(out, ys * Rs / rr, ys), np.where(out, zu * Rs / rr, zu)
		rr = np.minimum(rr, Rs)
		# the leading edge's meridional angle (seen from the cone axis) must increase from the centre to the tips: each
		# lower-surface streamline stays at the angle of its leading-edge point, so where the angle turns back, the
		# streamlines from inboard run outboard of the edge and the lower surface comes out above the upper one (the
		# fold of README 27.3). For the power-law trace this holds when hc >= (1 - 1/n) cos(phi_tip)
		ph = np.arctan2(np.abs(ys), -zu)
		half = ph[ny // 2:]
		self.le_phi_turn = float(math.degrees(half.max() - half[-1]))          # how far the angle turns back [deg]
		self.monotone = bool(np.all(np.diff(half) >= -1e-9))
		xle = rr / math.tan(b)                                    # the leading edge: on the shock cone
		x0 = xle.min()
		scale = length / (1.0 - x0)
		self.scale, self.x_apex = scale, -x0 * scale             # the cone apex, structural x (ahead of the nose)
		# stations along x from each leading-edge point to the base
		t = np.linspace(0, 1, nx)
		up = np.zeros((ny, nx, 3))
		lo = np.zeros((ny, nx, 3))
		self.cp_exact = np.zeros((ny, nx))
		for j in range(ny):
			xs = xle[j] + (1.0 - xle[j]) * (1 - np.cos(t * math.pi / 2))      # finer near the leading edge
			up[j, :, 0], up[j, :, 1], up[j, :, 2] = xs, ys[j], zu[j]
			phi = math.atan2(ys[j], -zu[j])                       # azimuth from the downward vertical
			rho, cpe = self._streamline(xle[j], rr[j], xs)
			lo[j, :, 0], lo[j, :, 1], lo[j, :, 2] = xs, rho * math.sin(phi), -rho * math.cos(phi)
			self.cp_exact[j] = cpe
		to_s = lambda P: np.stack([(P[..., 0] - x0) * scale, P[..., 1] * scale, P[..., 2] * scale], -1)
		self.up, self.lo = to_s(up), to_s(lo)
		self.xle = (xle - x0) * scale
		self.length = length
		self._mesh()

	def _streamline(self, x_le, r_le, xs):
		"""the cone-flow streamline from the leading-edge point (x_le, radius r_le, on the shock) in its meridional
		plane: radius from the axis and the exact pressure coefficient at the stations xs"""
		th, vr, vt = self._th, self._vr, self._vt
		R = math.hypot(x_le, r_le)
		out_x, out_r, out_cp = [x_le], [r_le], [float(self._cp_of(vr[-1], vt[-1]))]
		k = len(th) - 1
		while k > 0:                                            # dR/dtheta = R Vr / Vtheta, theta decreasing
			dth = th[k - 1] - th[k]
			R = R * math.exp(0.5 * (vr[k] / vt[k] + vr[k - 1] / vt[k - 1]) * dth) if vt[k - 1] < 0 else R
			k -= 1
			x, r = R * math.cos(th[k]), R * math.sin(th[k])
			out_x.append(x), out_r.append(r), out_cp.append(float(self._cp_of(vr[k], vt[k])))
			if x >= xs[-1] or vt[k] >= -1e-9:
				break
		out_x, out_r, out_cp = np.array(out_x), np.array(out_r), np.array(out_cp)
		if out_x[-1] < xs[-1]:                                  # (reached the cone surface: continue along it)
			out_x = np.r_[out_x, xs[-1]]
			out_r = np.r_[out_r, out_r[-1] * xs[-1] / out_x[-2]]
			out_cp = np.r_[out_cp, out_cp[-1]]
		return np.interp(xs, out_x, out_r), np.interp(xs, out_x, out_cp)

	def _mesh(self):
		ny, nx = self.up.shape[:2]
		tris, part, cpx = [], [], []
		for j in range(ny - 1):
			for k in range(nx - 1):
				for P, name in ((self.up, "upper"), (self.lo, "lower")):
					a, b, c, d = P[j, k], P[j + 1, k], P[j + 1, k + 1], P[j, k + 1]
					tris += [(a, b, c), (a, c, d)]
					part += [name, name]
					if name == "lower":
						ce = self.cp_exact
						cpx += [(ce[j, k] + ce[j + 1, k] + ce[j + 1, k + 1]) / 3, (ce[j, k] + ce[j + 1, k + 1] + ce[j, k + 1]) / 3]
					else:
						cpx += [0.0, 0.0]
		for j in range(ny - 1):                                 # the base
			a, b, c, d = self.up[j, -1], self.up[j + 1, -1], self.lo[j + 1, -1], self.lo[j, -1]
			tris += [(a, b, c), (a, c, d)]
			part += ["base", "base"]
			cpx += [0.0, 0.0]
		T = np.array(tris)
		n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
		area = 0.5 * np.linalg.norm(n, axis=1)
		ok = area > 1e-10
		T, n, area = T[ok], n[ok], area[ok]
		self.part = np.array(part)[ok]
		self.cp_design = np.array(cpx)[ok]
		n = n / (2 * area[:, None])
		cen = T.mean(axis=1)
		# orient outward, a whole surface at a time (each is wound consistently): the upper surface up, the lower down,
		# the base aft, judged on the surface's area-weighted mean normal. (Until step 23 this was decided triangle by
		# triangle on the sign of n_z, which flipped steep lower panels near the tips the wrong way: the mesh was not
		# closed, and its volume came out 4 % high; README 27.3)
		for name, k, sg in (("upper", 2, 1.0), ("lower", 2, -1.0), ("base", 0, 1.0)):
			sel = self.part == name
			if sel.any() and (n[sel, k] * area[sel]).sum() * sg < 0:
				n[sel] *= -1
				T[sel] = T[sel][:, [0, 2, 1]]
		self.T, self.n, self.area, self.cen = T, n, area, cen
		# distance from the leading edge along x, for skin friction
		ys = self.up[:, 0, 1]
		self.x_loc = np.maximum(cen[:, 0] - np.interp(cen[:, 1], ys, self.xle), 0.005)
		self.volume = float(np.sum(np.einsum("ij,ij->i", cen, n) * area) / 3.0)
		self.planform = float(self.area[self.part == "lower"] @ np.abs(self.n[self.part == "lower", 2]))
		self.span = float(2 * self.up[:, 0, 1].max())
		self.base_h = float(self.up[ny // 2, -1, 2] - self.lo[ny // 2, -1, 2])
		self.wetted = float(self.area[self.part != "base"].sum())
		self.S = self.planform                                   # reference area: the planform
		self.centroid = self._volume_centroid()
		# the leading edge as segments (for blunt-edge drag and heating)
		le = self.up[:, 0, :]
		seg = np.diff(le, axis=0)
		self.le_len = np.linalg.norm(seg, axis=1)
		t = seg / self.le_len[:, None]
		self.le_cos_sweep = np.sqrt(t[:, 1] ** 2 + t[:, 2] ** 2)       # component normal to the free stream
		self.le_mid = 0.5 * (le[1:] + le[:-1])

	def _volume_centroid(self):
		"""centroid of the enclosed volume (tetrahedra from the origin)"""
		T = self.T
		v6 = np.einsum("ij,ij->i", T[:, 0], np.cross(T[:, 1], T[:, 2]))
		c = (T.sum(axis=1)) / 4.0
		return (c * v6[:, None]).sum(0) / v6.sum()

	# -------------------------------------------------------------------------- aerodynamics
	def pressure(self, M, alpha_deg, beta_deg=0.0, method="cone"):
		"""per-panel pressure coefficient off the design point: windward panels as tangent cones ('cone') or wedges
		('wedge') or modified Newtonian ('newton'); leeward panels as Prandtl-Meyer expansions; the base at -1/M^2"""
		a, b = math.radians(alpha_deg), math.radians(beta_deg)
		vb = np.array([math.cos(a) * math.cos(b), math.sin(b), math.sin(a) * math.cos(b)])      # body axes
		vs = np.array([-vb[0], vb[1], -vb[2]])                                                  # structural axes
		s = self.n @ vs                                          # sine of the panel's inclination to the flow
		delta = np.arcsin(np.clip(s, -1, 1))
		cp = np.zeros(len(s))
		wind = s > 0
		if method == "newton":
			cp[wind] = cp_max(M) * s[wind] ** 2
		else:
			c = cone_cp(M, delta[wind]) if method == "cone" else wedge_cp(M, delta[wind])
			newt = cp_max(M) * s[wind] ** 2
			cp[wind] = np.where(np.isfinite(c), c, newt)        # detached: Newtonian
		lee = ~wind
		cp[lee] = expansion_cp(M, -delta[lee])
		base = self.part == "base"
		cp[base] = -1.0 / M ** 2
		return cp, vb

	def forces(self, cp, vb):
		"""body-axis force coefficients (X forward, Y right, Z down) and moment coefficients about the volume centroid
		[CX, CY, CZ, Cl, Cm, Cn] (per S, span, length)"""
		nb = np.stack([-self.n[:, 0], self.n[:, 1], -self.n[:, 2]], -1)
		cb = self.cen - self.centroid
		pb = np.stack([-cb[:, 0], cb[:, 1], -cb[:, 2]], -1)
		F = -(cp * self.area) @ nb / self.S
		Mo = -(cp * self.area) @ np.cross(pb, nb) / self.S
		return np.r_[F, Mo[0] / self.span, Mo[1] / self.length, Mo[2] / self.span]

	def inviscid(self, M, alpha_deg, method="cone"):
		cp, vb = self.pressure(M, alpha_deg, method=method)
		return self.forces(cp, vb)

	def friction_cd(self, M, rho, T, V, Tw=1100.0, Re_tr=1.0e6, turbulent=True):
		"""skin-friction drag coefficient (per S): flat plate from each panel's distance to the leading edge, at the
		Eckert reference temperature, laminar (Blasius) or turbulent (Schultz-Grunow) beyond Re_tr (ASSUMED);
		free-stream edge conditions (ASSUMED: slender body)"""
		w = self.part != "base"
		Ts = T * (1 + 0.032 * M ** 2 + 0.58 * (Tw / T - 1))
		rs = rho * T / Ts
		mus = 1.458e-6 * Ts ** 1.5 / (Ts + 110.4)
		Re = rs * V * self.x_loc[w] / mus
		cf = 0.664 / np.sqrt(Re)
		if turbulent:
			cf = np.where(Re > Re_tr, 0.0592 * Re ** -0.2, cf)
		cf_inf = cf * rs / rho
		return float(cf_inf @ self.area[w] / self.S)

	def blunt_cd(self, M):
		"""drag of the blunted leading edges (swept Newtonian cylinders, independence principle) and of the nose
		(Newtonian hemisphere), per S"""
		cpm = cp_max(M)
		le = cpm * (4.0 / 3.0) * self.r_le * float((self.le_cos_sweep ** 3) @ self.le_len)
		nose = 0.5 * cpm * math.pi * self.r_le ** 2
		return (le + nose) / self.S

	def coeffs(self, M, alpha_deg, rho=None, T=None, V=None, method="cone", turbulent=True):
		"""lift and drag coefficients (per S) and L/D: inviscid + bluntness (+ friction when the air is given)"""
		c = self.inviscid(M, alpha_deg, method)
		a = math.radians(alpha_deg)
		CL = -c[2] * math.cos(a) + c[0] * math.sin(a)
		CD = -c[0] * math.cos(a) - c[2] * math.sin(a)
		CD += self.blunt_cd(M) * math.cos(a)
		if rho is not None:
			CD += self.friction_cd(M, rho, T, V, turbulent=turbulent)
		return CL, CD, CL / CD, c[4]

	# -------------------------------------------------------------------------- heating
	def heating(self, rho, V, emissivity=0.85):
		"""stagnation-point heat flux at the nose (sphere of the leading-edge radius) and the largest swept-cylinder
		flux along the leading edge outboard of the nose [W/m^2], and their radiative-equilibrium temperatures [K]"""
		qn = K_SG * math.sqrt(rho / self.r_le) * V ** 3
		cs = self.le_cos_sweep
		q_le = qn / math.sqrt(2.0) * cs ** 1.2
		Tn = (qn / (emissivity * SIGMA)) ** 0.25
		return qn, q_le, Tn, (q_le / (emissivity * SIGMA)) ** 0.25

	def fits_fairing(self, R_out=0.60, nose_len=1.5, wall=0.07, x_start=0.0):
		"""the vehicle nose-up in the fairing (its x along the launcher's axis, nose at the fairing's tip + x_start):
		the largest overshoot of any vertex beyond the usable radius [m] (negative: clearance), and the base station"""
		P = np.concatenate([self.up.reshape(-1, 3), self.lo.reshape(-1, 3)])
		zc = 0.5 * (P[:, 2].max() + P[:, 2].min())             # centre the cross-section on the launcher's axis
		r = np.hypot(P[:, 1], P[:, 2] - zc)
		xf = P[:, 0] + x_start
		Rf = np.where(xf < nose_len, R_out * np.sqrt(np.clip(1 - (1 - xf / nose_len) ** 2, 0, 1)), R_out) - wall
		return float((r - Rf).max()), float(xf.max())


# ------------------------------------------------------------------------------------------ atmosphere
_ATM = None


def atmosphere(h):
	"""US 1976 density [kg/m^3], temperature [K] and speed of sound [m/s], 0-130 km (sampled from JSBSim, as the
	capsule's on-board table), exponential above"""
	global _ATM
	if _ATM is None:
		cache = os.path.join(ROOT, "aircraft", "spaceplane", "atmosphere.npy")
		if os.path.exists(cache):
			_ATM = np.load(cache)
		else:
			from capsule import density_table
			_ATM = np.array(density_table())
			np.save(cache, _ATM)
	hk = h / 1e3
	H, RHO, A = _ATM[:, 0], _ATM[:, 1], _ATM[:, 2]
	if hk > H[-1]:
		rho = RHO[-1] * math.exp(-(hk - H[-1]) / 7.0)
		a = A[-1]
	else:
		rho = math.exp(np.interp(hk, H, np.log(RHO)))
		a = float(np.interp(hk, H, A))
	return rho, a * a / (G * R_AIR), a


# ------------------------------------------------------------------------------------------ design search
BASE_STATION = 3.10                      # the fairing's payload volume ends at 3.2 m (structure.layout); 10 cm adapter
V_HL20 = 0.343                           # the HL-20 demonstrator's enclosed volume [m^3] (lv/spaceplane.py, body mesh)


def fit_length(w, base_station=BASE_STATION, **kw):
	"""the longest length at which this shape fits the fairing nose-up with its base at base_station [m]"""
	P0 = np.concatenate([w.up.reshape(-1, 3), w.lo.reshape(-1, 3)]) / w.length
	lo, hi = 0.5, base_station
	for _ in range(30):
		L = 0.5 * (lo + hi)
		P = P0 * L
		zc = 0.5 * (P[:, 2].max() + P[:, 2].min())
		r = np.hypot(P[:, 1], P[:, 2] - zc)
		xf = P[:, 0] + base_station - L
		Rf = np.where(xf < 1.5, 0.60 * np.sqrt(np.clip(1 - (1 - xf / 1.5) ** 2, 0, 1)), 0.60) - 0.07
		if (r - Rf).max() <= 0:
			lo = L
		else:
			hi = L
	return lo


def best_ld(w, M=15.0, h=50e3, alphas=np.arange(0.0, 16.01, 1.0), method="wedge"):
	rho, T, a = atmosphere(h)
	V = M * a
	best = (-1, None, None, None)
	for al in alphas:
		CL, CD, LD, Cm = w.coeffs(M, al, rho, T, V, method)
		if LD > best[0]:
			best = (LD, al, CL, CD)
	return best


def design_search(out=None):
	"""cone-derived shapes over design Mach, shock angle, tip angle, centre depth and curve exponent, each scaled to
	the longest length that fits the fairing: volume and best L/D (Mach 15, 50 km, friction, 10 mm edges)"""
	rows = []
	for Md in (6.0, 8.0, 10.0, 14.0):
		for beta in (8.0, 10.0, 12.0, 14.0, 16.0, 18.0):
			for phi in (25.0, 35.0, 45.0, 55.0):
				for hc in (0.3, 0.5, 0.7, 0.85):
					for n in (1.5, 2.5):
						if math.radians(beta) <= math.asin(1 / Md) + 0.01:
							continue
						try:
							w1 = Waverider(Md, beta, hc, phi, n, length=1.0, ny=25, nx=20)
							L = fit_length(w1)
							w = Waverider(Md, beta, hc, phi, n, length=L, ny=25, nx=20)
							ld, al, CL, CD = best_ld(w)
						except (ValueError, FloatingPointError, IndexError):
							continue
						if not np.isfinite(ld) or w.volume <= 0:
							continue
						rows.append((Md, beta, phi, hc, n, L, w.span, w.volume, w.planform, ld, al, CL, CD, float(w.monotone)))
	R = np.array(rows)
	if out:
		np.save(out, R)
	return R


def design_refine(out=None):
	"""the refinement where the coarse search's shapes approach the HL-20's volume, among shapes whose leading-edge
	angle increases to the tips (hc >= (1 - 1/n) cos(phi_tip)): small centre depths, curve exponents near 1 (step 23;
	until then the refinement had n 2.5-5 with hc <= 0.3, none of which can be built without the fold of README 27.3)"""
	rows = []
	for Md in (10.0, 14.0, 18.0):
		for beta in (12.0, 13.0, 14.0, 15.0, 16.0):
			for phi in (30.0, 35.0, 40.0, 45.0):
				for hc in (0.06, 0.10, 0.14, 0.18, 0.22, 0.26):
					for n in (0.8, 1.0, 1.2, 1.4):
						if hc < (1 - 1 / n) * math.cos(math.radians(phi)) - 1e-9:
							continue
						try:
							w1 = Waverider(Md, beta, hc, phi, n, length=1.0, ny=25, nx=20)
							L = fit_length(w1)
							w = Waverider(Md, beta, hc, phi, n, length=L, ny=25, nx=20)
							ld, al, CL, CD = best_ld(w)
						except (ValueError, FloatingPointError, IndexError):
							continue
						if np.isfinite(ld) and w.volume > 0:
							rows.append((Md, beta, phi, hc, n, L, w.span, w.volume, w.planform, ld, al, CL, CD, float(w.monotone)))
	R = np.array(rows)
	if out:
		np.save(out, R)
	return R


def report():
	for M, dc in ((2.0, 10.0), (8.0, 10.0), (20.0, 10.0)):
		print("cone %g deg at Mach %g: surface Cp %.4f (tangent wedge %.4f, Newtonian %.4f)" % (
			dc, M, cone_cp(M, math.radians(dc))[0], wedge_cp(M, math.radians(dc))[0], cp_max(M) * math.sin(math.radians(dc)) ** 2))
	w0 = Waverider(r_le=1e-6)
	cpd = w0.cp_design.copy()
	cpd[w0.part == "base"] = -1 / w0.Md ** 2
	ex = w0.forces(cpd, np.array([1.0, 0, 0]))
	print("design point (Mach %g, alpha 0, sharp, inviscid): exact L/D %.2f (CL %.4f, CD %.5f)" % (w0.Md, ex[2] / ex[0], -ex[2], -ex[0]))
	for m in ("wedge", "cone", "newton"):
		c = w0.inviscid(w0.Md, 0.0, m)
		print("  %-6s L/D %.2f, lift %+.0f %%, drag %+.0f %%" % (m, c[2] / c[0], 100 * (c[2] / ex[2] - 1), 100 * (c[0] / ex[0] - 1)))
	w = Waverider(r_le=0.040)
	print("chosen shape: design Mach %g, shock %g deg (cone %.1f deg); %.2f m long, span %.2f m, base %.2f m deep, planform %.2f m^2, "
	      "volume %.3f m^3 (HL-20 %.3f); fits the fairing up to %.2f m" % (w.Md, w.beta_d, math.degrees(w.cone_angle), w.length, w.span,
	                                                                       w.base_h, w.planform, w.volume, V_HL20, fit_length(w)))
	rho, T, a = atmosphere(50e3)
	V = 15 * a
	for r in (0.010, 0.040):
		wr = Waverider(r_le=r)
		ld, al, CL, CD = best_ld(wr)
		cf, cb = wr.friction_cd(15, rho, T, V), wr.blunt_cd(15) * math.cos(math.radians(al))
		print("  %2.0f mm edges, Mach 15, 50 km: best L/D %.2f at alpha %.0f; drag %.0f %% shape, %.0f %% edges, %.0f %% friction" % (
			r * 1e3, ld, al, 100 * (CD - cf - cb) / CD, 100 * cb / CD, 100 * cf / CD))
	print("  pitching moment about the volume centroid (x/L %.2f), Mach 15: %s per alpha 0, 4, 8, 12 deg (rising: unstable)" % (
		w.centroid[0] / w.length, ", ".join("%.4f" % w.inviscid(15, a_, "wedge")[4] for a_ in (0, 4, 8, 12))))


if __name__ == "__main__":
	if "--search" in sys.argv:
		os.makedirs(os.path.join(ROOT, "results", "waverider"), exist_ok=True)
		R = design_search(os.path.join(ROOT, "results", "waverider", "search.npy"))
		F = design_refine(os.path.join(ROOT, "results", "waverider", "search_fine.npy"))
		print("%d + %d shapes searched" % (len(R), len(F)))
	report()
