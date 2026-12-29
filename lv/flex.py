"""Structural dynamics added to the rigid JSBSim vehicle (step 8): bending modes and propellant slosh.

Bending. The stack is a free-free Euler-Bernoulli beam along its length (stations s from the nose, aft positive).
Its mass distribution is rebuilt from JSBSim's live masses (dry masses spread over their stations, each liquid as
a column at the aft end of its tank); its bending stiffness EI comes from the tank wall. A finite-element model
(Hermite beam elements) gives the modes; the first n are kept, each a generalized coordinate q with
    q'' + 2 zeta w q' + w^2 q = Q,    Q = sum of lateral forces x mode shape at their stations,
mode shapes normalized to unit generalized mass. The same modes act in pitch (displacement along body z) and yaw
(along body y). What bending does to the rigid vehicle and its sensors:
  - the engine mount rotates with the local slope: the thrust tilts (pitch angle + phi'(s_g) q_p, yaw - phi' q_y);
  - a gyro at station s measures the local rotation rate as well: pitch + phi'(s) q_p', yaw - phi'(s) q_y';
  - an accelerometer there measures the local lateral acceleration: + phi(s) q''.
The engine's side force and the slosh forces excite the modes.

Slosh. Each main tank's liquid splits into a fixed part (in JSBSim's tank) and a sloshing mass m1 on a spring
(the standard equivalent mechanical model of a cylindrical tank's first mode, per lateral axis):
    m1 = m_liquid * 2 R / (xi (xi^2 - 1) h) * tanh(xi h / R),   w^2 = (a_axial xi / R) tanh(xi h / R),   xi = 1.841
for liquid depth h, tank radius R and axial acceleration a_axial. The spring holds m1 near the free surface.
Relative motion: x'' + 2 zeta w x' + w^2 x = -f_lat (the lateral specific force at the slosh station). JSBSim
already carries m1 rigidly, so the force added to the rigid body at the slosh station is -m1 x''. Below about
1 m/s2 of thrust acceleration the model does not apply (the liquid floats); the slosh motion is then damped out.
"""
import math

import numpy as np

XI = 1.841                      # first root of J1': first lateral slosh mode of a cylindrical tank
R_TANK = 0.57                   # tank inside radius [m]
A_TANK = math.pi * R_TANK ** 2
RHO = {"lox": 1141.0, "rp1": 810.0}

# stations [m from the nose] (README 4.7): where each mass sits; liquids fill a tank from its aft end
TANKS = {   # name: (JSBSim tank index, propellant, aft end of the tank, stage)
	"o1": (1, "lox", 12.93, 1), "f1": (0, "rp1", 16.62, 1),
	"o2": (3, "lox", 4.62, 2), "f2": (2, "rp1", 5.79, 2),
}
DRY = [     # (JSBSim point mass index or None, station from, to, mass fraction of that point mass, stage)
	(0, 1.0, 2.0, 1.0, 3),      # payload
	(1, 0.0, 3.2, 1.0, 3),      # fairing
	(4, 2.0, 3.2, 1.0, 3),      # kick stage, dry
	(2, 3.2, 6.1, 1.0, 2),      # stage 2, dry (engine included)
	(3, 6.1, 16.6, 0.67, 1),    # stage 1 structure + interstage
	(3, 16.6, 18.0, 0.33, 1),   # stage 1 engine section (nine engines)
]
KICK_PROP = (4, 5, 2.4, 3.2)    # kick-stage tanks, spread over the stage
S_GIMBAL = {0: 18.0, 1: 5.8}    # engine gimbal stations (engines 0, 1)
S_IMU = 2.4                     # the avionics plate, in the kick stage (6.3)
F_MAX = 40.0                    # modes above this are left out [Hz]
LBS = 0.45359237


class Structure:
	def __init__(self, bending=True, slosh=True, EI=1.4e8, zeta_b=0.01, zeta_s=0.005, n_modes=2, n_el=40):
		self.bend_on, self.slosh_on = bending, slosh
		self.EI, self.zeta_b, self.zeta_s, self.n_modes, self.n_el = EI, zeta_b, zeta_s, n_modes, n_el
		self.q = np.zeros((2, n_modes))            # [pitch, yaw] x mode
		self.qd = np.zeros((2, n_modes))
		self.qdd = np.zeros((2, n_modes))
		self.w = np.zeros(n_modes)                 # modal frequencies [rad/s]
		self.nodes = None
		self.phi = None                            # (n_modes, n_dof): nodal displacement and slope per mode
		self.t_modes = -1e9
		self.stage_key = None
		self.sx = {k: np.zeros(2) for k in TANKS}  # slosh displacement [y, z]
		self.sv = {k: np.zeros(2) for k in TANKS}
		self.sm = {k: 0.0 for k in TANKS}          # sloshing mass
		self.sw = {k: 0.0 for k in TANKS}          # slosh frequency
		self.ss = {k: 0.0 for k in TANKS}          # slosh station
		self.F_slosh = {k: np.zeros(2) for k in TANKS}   # force added to the rigid body [y, z] (N)
		self.F_spring = {k: np.zeros(2) for k in TANKS}  # force of the spring on the structure (for bending)
		self.log_f = []                            # (t, f1, f2) modal frequencies history

	# ---- the stack's mass distribution --------------------------------------------------------------------
	def segments(self, f, stage):
		"""(s0, s1, mass) of everything still attached; stage = lowest stage still on (1, 2 or 3 = kick only)"""
		seg = []
		for pm, s0, s1, frac, st in DRY:
			if st >= stage:
				m = f["inertia/pointmass-weight-lbs[%d]" % pm] * LBS * frac
				if m > 0:
					seg.append((s0, s1, m))
		mk = (f["propulsion/tank[%d]/contents-lbs" % KICK_PROP[0]] + f["propulsion/tank[%d]/contents-lbs" % KICK_PROP[1]]) * LBS
		seg.append((KICK_PROP[2], KICK_PROP[3], mk))
		for k, (it, prop, s_aft, st) in TANKS.items():
			if st >= stage:
				m = f["propulsion/tank[%d]/contents-lbs" % it] * LBS
				h = m / RHO[prop] / A_TANK
				if m > 1.0:
					seg.append((s_aft - h, s_aft, m))
		return seg

	def solve_modes(self, seg):
		s_top, s_end = 0.0, max(s1 for _, s1, _ in seg)
		n = self.n_el
		x = np.linspace(s_top, s_end, n + 1)
		L = x[1] - x[0]
		ndof = 2 * (n + 1)
		K = np.zeros((ndof, ndof))
		M = np.zeros((ndof, ndof))
		k = self.EI / L ** 3 * np.array([[12, 6 * L, -12, 6 * L], [6 * L, 4 * L * L, -6 * L, 2 * L * L],
		                                 [-12, -6 * L, 12, -6 * L], [6 * L, 2 * L * L, -6 * L, 4 * L * L]])
		mc = L / 420.0 * np.array([[156, 22 * L, 54, -13 * L], [22 * L, 4 * L * L, 13 * L, -3 * L * L],
		                           [54, 13 * L, 156, -22 * L], [-13 * L, -3 * L * L, -22 * L, 4 * L * L]])
		for e in range(n):
			a, b = x[e], x[e + 1]
			mu = sum(m / (s1 - s0) * max(0.0, min(b, s1) - max(a, s0)) for s0, s1, m in seg) / L   # kg/m
			d = slice(2 * e, 2 * e + 4)
			K[d, d] += k
			M[d, d] += mu * mc
		M += np.eye(ndof) * 1e-9
		Lc = np.linalg.cholesky(M)
		Li = np.linalg.inv(Lc)
		lam, Y = np.linalg.eigh(Li @ K @ Li.T)
		V = Li.T @ Y                               # M-orthonormal mode shapes
		keep = [i for i in range(len(lam)) if lam[i] > (2 * math.pi * 0.2) ** 2][: self.n_modes]   # skip the 2 rigid modes
		w = np.sqrt(lam[keep])
		phi = V[:, keep].T
		for i in range(len(keep)):                 # sign: positive displacement at the nose
			if phi[i, 0] < 0:
				phi[i] = -phi[i]
		return x, w, phi

	def phi_at(self, s):
		"""mode shapes and slopes d(phi)/ds at station s (Hermite interpolation)"""
		x = self.nodes
		e = int(np.clip(np.searchsorted(x, s) - 1, 0, len(x) - 2))
		L = x[e + 1] - x[e]
		u = (s - x[e]) / L
		N = np.array([1 - 3 * u * u + 2 * u ** 3, L * (u - 2 * u * u + u ** 3), 3 * u * u - 2 * u ** 3, L * (u ** 3 - u * u)])
		dN = np.array([-6 * u + 6 * u * u, L * (1 - 4 * u + 3 * u * u), 6 * u - 6 * u * u, L * (3 * u * u - 2 * u)]) / L
		d = self.phi[:, 2 * e: 2 * e + 4]
		return d @ N, d @ dN

	# ---- one plant step ------------------------------------------------------------------------------------
	def step(self, f, t, dt, stage, cg_x, fb, wdot, w, thrust_body_lat, mass=1.0, inertia=(1.0, 1.0, 1.0)):
		"""advance slosh and bending over dt. fb: specific force at the CG (body, m/s2); wdot, w: body angular
		acceleration and rate; thrust_body_lat: {station: (F_y, F_z)} lateral engine forces (N)."""
		a_ax = fb[0]
		# slosh: the sloshing masses and the vehicle's response to their forces are solved together each step
		# (the vehicle carries them rigidly in JSBSim; a lagged, explicit coupling runs away once a sloshing mass
		# is a large part of the stage, as in stage 2 near cutoff)
		act = []
		for k, (it, prop, s_aft, st) in TANKS.items():
			m_liq = f["propulsion/tank[%d]/contents-lbs" % it] * LBS
			if not self.slosh_on or st < stage or m_liq < 5.0:
				self.sx[k][:] = 0.0
				self.sv[k][:] = 0.0
				self.F_slosh[k][:] = 0.0
				self.F_spring[k][:] = 0.0
				self.sm[k] = 0.0
				continue
			h = max(m_liq / RHO[prop] / A_TANK, 0.02)
			th = math.tanh(XI * h / R_TANK)
			m1 = min(m_liq * 2 * R_TANK / (XI * (XI ** 2 - 1) * h) * th, 0.9 * m_liq)
			s1 = s_aft - h + (R_TANK / XI) * math.tanh(XI * h / (2 * R_TANK))
			om = math.sqrt(a_ax * XI / R_TANK * th) if a_ax > 1.0 else 0.0
			self.sm[k], self.sw[k], self.ss[k] = m1, om, s1
			act.append(k)
		if act:
			n = len(act)
			rx = np.array([cg_x - self.ss[k] for k in act])
			m1 = np.array([self.sm[k] for k in act])
			Fprev = np.array([self.F_slosh[k] for k in act])          # (n, 2): applied last step, in JSBSim's fb, wdot
			for j, Ij in ((0, inertia[2]), (1, inertia[1])):            # y: rotation about z; z: about y
				G = 1.0 / mass + np.outer(rx, rx) / Ij                  # lateral acceleration at k per force at j
				f_pt = np.array([fb[1 + j] + (wdot[2] * r if j == 0 else -wdot[1] * r) + (np.cross(w, np.cross(w, [r, 0, 0])))[1 + j]
				                 for r in rx])
				f_oth = f_pt - G @ Fprev[:, j]                          # without the slosh forces
				b = np.zeros(n)
				A = np.diag(m1) - np.outer(m1, m1) * G
				for i, k in enumerate(act):
					om, z = self.sw[k], self.zeta_s
					b[i] = -m1[i] * (2 * z * om * self.sv[k][j] + om * om * self.sx[k][j]) - m1[i] * f_oth[i]
				acc = np.linalg.solve(A, b)
				for i, k in enumerate(act):
					om, z = self.sw[k], self.zeta_s
					if om > 0:
						self.sv[k][j] += acc[i] * dt
						self.sx[k][j] += self.sv[k][j] * dt
						self.F_spring[k][j] = m1[i] * (2 * z * om * self.sv[k][j] + om * om * self.sx[k][j])
						self.F_slosh[k][j] = -m1[i] * acc[i]
					else:                                               # low g: no spring; let it settle
						self.sx[k][j] *= math.exp(-dt / 0.5)
						self.sv[k][j] *= math.exp(-dt / 0.5)
						self.F_spring[k][j] = self.F_slosh[k][j] = 0.0
		# bending
		if not self.bend_on or stage >= 3:
			self.q[:] = 0.0
			self.qd[:] = 0.0
			self.qdd[:] = 0.0
			return
		if stage != self.stage_key or t - self.t_modes > 0.5:
			self.nodes, self.w, self.phi = self.solve_modes(self.segments(f, stage))
			self.stage_key, self.t_modes = stage, t
			self.log_f.append((t,) + tuple(self.w / (2 * math.pi)))
		Q = np.zeros((2, self.n_modes))
		for s, (Fy, Fz) in thrust_body_lat.items():
			ph, _ = self.phi_at(s)
			Q[0] += ph * Fz
			Q[1] += ph * Fy
		for k in TANKS:
			if self.sm[k] > 0:
				ph, _ = self.phi_at(self.ss[k])
				Q[0] += ph * self.F_spring[k][1]
				Q[1] += ph * self.F_spring[k][0]
		for i in range(len(self.w)):
			om, z = self.w[i], self.zeta_b
			if om > 2 * math.pi * F_MAX:               # above what the IMU passes and the 60 Hz software sees
				self.q[:, i] = self.qd[:, i] = self.qdd[:, i] = 0.0
				continue
			wd = om * math.sqrt(1 - z * z)
			e_ = math.exp(-z * om * dt)
			c, sn = math.cos(wd * dt), math.sin(wd * dt)
			for p in (0, 1):                                    # exact step for constant Q
				q_ss = Q[p, i] / (om * om)
				x0, v0 = self.q[p, i] - q_ss, self.qd[p, i]
				x1 = e_ * (x0 * (c + z * om / wd * sn) + v0 / wd * sn)
				v1 = e_ * (v0 * (c - z * om / wd * sn) - x0 * om * om / wd * sn)
				self.q[p, i], self.qd[p, i] = x1 + q_ss, v1
				self.qdd[p, i] = Q[p, i] - 2 * z * om * v1 - om * om * (x1 + q_ss)

	# ---- what it does to the rigid vehicle and the sensors ------------------------------------------------
	def engine_tilt(self, eng):
		"""extra engine pitch and yaw angle from the local slope at the gimbal [rad]"""
		if not self.bend_on or self.phi is None or not self.q.any():
			return 0.0, 0.0
		_, dph = self.phi_at(S_GIMBAL[eng])
		return float(dph @ self.q[0]), float(-(dph @ self.q[1]))

	def sensor(self, s=S_IMU):
		"""flex rate (body p, q, r) and lateral flex acceleration (body x, y, z) at station s"""
		if not self.bend_on or self.phi is None:
			return np.zeros(3), np.zeros(3)
		ph, dph = self.phi_at(s)
		rate = np.array([0.0, dph @ self.qd[0], -(dph @ self.qd[1])])
		acc = np.array([0.0, ph @ self.qdd[1], ph @ self.qdd[0]])
		return rate, acc

	def angle(self, s=S_IMU):
		"""flex rotation (body pitch, yaw) at station s [rad]"""
		if not self.bend_on or self.phi is None:
			return np.zeros(3)
		_, dph = self.phi_at(s)
		return np.array([0.0, dph @ self.q[0], -(dph @ self.q[1])])

	def nose_deflection(self):
		if not self.bend_on or self.phi is None:
			return 0.0
		ph, _ = self.phi_at(0.0)
		return float(math.hypot(ph @ self.q[0], ph @ self.q[1]))
