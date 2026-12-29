"""The entry capsule's physics for the entry harness (step 9): shape, mass properties, aerodynamics, heating,
parachutes. Run it to regenerate aircraft/capsule/capsule.xml and print the numbers the flight software is loaded
with (trim, drag, lift-to-drag ratio, the onboard density table).

Body axes: x forward out of the heat shield's nose, y right, z down. The nose is the origin; the capsule extends
toward -x. JSBSim's structural frame (x aft, y right, z up, used in the XML and by the jet module) has its origin at
the nose too, so x_struct = -x_body and z_struct = -z_body.

Shape (generic; ASSUMED): a 70 deg sphere-cone heat shield, the shape of the Viking, Pathfinder, Phoenix and Curiosity
entry capsules, 0.9 m across, nose radius half the base radius; a conical back shell closing at 30 deg to a flat end.
Mass 150 kg (the launcher's payload slot), with the CG pushed forward (for stability) and slightly off the axis
(for lift).

Aerodynamics: modified Newtonian theory. At hypersonic speed, air hitting a surface element loses its normal
momentum, so the pressure there is Cp = Cp_max * sin^2(angle between flow and surface); surfaces facing away get
nothing. Summing Cp over the shape gives the force and moment at any attitude. Cp_max is the pitot pressure
coefficient behind a normal shock (Rayleigh's formula; 1.84 hypersonic), which also gives a Mach dependence down to
M 1; below that the isentropic stagnation pressure is used. Real programmes use CFD, wind tunnels and ballistic
ranges; Newtonian theory is within ~5-10 % for blunt bodies at hypersonic speed and rough below M 2.
"""
import math
import os

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
FT, LBF, SLUG = 0.3048, 4.4482216, 14.5939

# ---- shape ----
RB = 0.45                    # base radius [m]
RN = 0.5 * RB                # nose radius [m]
TH_C = math.radians(70.0)    # forebody cone half-angle
TH_B = math.radians(30.0)    # back-shell cone half-angle (closing aft)
RT = 0.18                    # radius of the back shell's flat end [m]
S_REF = math.pi * RB ** 2    # reference area [m^2]
D_REF = 2 * RB               # reference length [m]
X_CAP = -RN * (1 - math.cos(math.pi / 2 - TH_C))          # end of the spherical cap (body x)
R_CAP = RN * math.sin(math.pi / 2 - TH_C)
X_SH = X_CAP - (RB - R_CAP) / math.tan(TH_C)             # shoulder
X_END = X_SH - (RB - RT) / math.tan(TH_B)                # back-shell end
LENGTH = -X_END

# ---- mass properties (ASSUMED) ----
MASS = 150.0                 # capsule, including its 4 kg of RCS propellant [kg]
X_CG = -0.21                 # CG behind the nose (body x) [m]: x_cg / D = 0.23, forward for static stability
ALPHA_TRIM = math.radians(16.0)   # trim total angle of attack the CG offset is chosen for
I_CAP = (12.0, 9.5, 9.5)     # roll, pitch, yaw about the CG [kg m^2]
JET_F, JET_R, JET_X = 10.0, 0.32, 0.42   # capsule jets: thrust [N], pod radius, station from the nose [m]

# ---- heating, parachutes (ASSUMED) ----
K_SG = 1.7415e-4             # Sutton-Graves constant for air [kg^0.5 / m]
DROGUE = {"cds": 0.55 * math.pi * 0.8 ** 2, "fill": 1.0}       # 1.6 m disk-gap-band-like drogue
MAIN = {"cds": 0.80 * math.pi * 4.0 ** 2, "fill": 3.0, "reef": 0.12, "reef_t": 4.0}   # 8 m main, reefed at first
X_CHUTE = -LENGTH            # riser attachment: the back-shell end (body x)
RISER = {"drogue": 6.0}      # drogue canopy distance behind the attachment [m] (ASSUMED)


def surface(n_th=24, n_phi=72):
	"""panels of the closed outer surface: centres p, outward unit normals n, areas dA (body axes)"""
	P, N, A = [], [], []
	phis = (np.arange(n_phi) + 0.5) * 2 * math.pi / n_phi
	dphi = 2 * math.pi / n_phi

	def ring(x, r, nx, nr, ds):
		for ph in phis:
			P.append((x, r * math.sin(ph), r * math.cos(ph)))
			N.append((nx, nr * math.sin(ph), nr * math.cos(ph)))
			A.append(r * dphi * ds)
	th_end = math.pi / 2 - TH_C                       # spherical cap: normals up to 20 deg off the axis
	for k in range(n_th):
		th = (k + 0.5) * th_end / n_th
		ring(-RN + RN * math.cos(th), RN * math.sin(th), math.cos(th), math.sin(th), RN * th_end / n_th)
	L = (RB - R_CAP) / math.sin(TH_C)                 # forebody cone
	for k in range(n_th):
		s = (k + 0.5) * L / n_th
		ring(X_CAP - s * math.cos(TH_C), R_CAP + s * math.sin(TH_C), math.sin(TH_C), math.cos(TH_C), L / n_th)
	L = (RB - RT) / math.sin(TH_B)                    # back shell
	for k in range(n_th):
		s = (k + 0.5) * L / n_th
		ring(X_SH - s * math.cos(TH_B), RB - s * math.sin(TH_B), -math.sin(TH_B), math.cos(TH_B), L / n_th)
	for k in range(n_th // 2):                        # flat end
		r0, r1 = k * RT / (n_th // 2), (k + 1) * RT / (n_th // 2)
		ring(X_END, 0.5 * (r0 + r1), -1.0, 0.0, r1 - r0)
	return np.array(P), np.array(N), np.array(A)


_P, _N, _A = surface()
ALPHAS = np.radians(np.arange(0.0, 180.01, 1.0))


def newtonian(alpha, P=_P, N=_N, A=_A):
	"""force and moment coefficients (about the nose) for Cp_max = 1, flow in the x-z plane at total angle of attack
	alpha: the body moves along (cos a, 0, sin a). Returns (Cx, Cz, Cm_nose) in body axes."""
	vb = np.array([math.cos(alpha), 0.0, math.sin(alpha)])
	c = N @ vb
	cp = np.where(c > 0, c * c, 0.0)
	F = -(cp * A) @ N / S_REF
	M = -(cp * A) @ np.cross(P, N) / (S_REF * D_REF)
	return F[0], F[2], M[1]


TAB = np.array([newtonian(a) for a in ALPHAS])     # per degree, Cp_max = 1


def cp_max(mach, g=1.4):
	"""stagnation pressure coefficient: behind a normal shock (Rayleigh pitot formula) above M 1, isentropic below"""
	m2 = max(mach, 0.05) ** 2
	if mach <= 1.0:
		p0 = (1 + 0.5 * (g - 1) * m2) ** (g / (g - 1))
	else:
		p0 = ((g + 1) ** 2 * m2 / (4 * g * m2 - 2 * (g - 1))) ** (g / (g - 1)) * (1 - g + 2 * g * m2) / (g + 1)
	return (p0 - 1) / (0.5 * g * m2)


def coeffs(alpha, mach=25.0):
	"""(Cx, Cz, Cm_nose) at total angle of attack alpha [rad] in the crossflow plane"""
	a = min(max(abs(alpha), 0.0), math.pi)
	i = min(int(a / math.radians(1.0)), len(ALPHAS) - 2)
	w = (a - ALPHAS[i]) / (ALPHAS[i + 1] - ALPHAS[i])
	cx, cz, cm = (1 - w) * TAB[i] + w * TAB[i + 1]
	if alpha < 0:
		cz, cm = -cz, -cm
	k = cp_max(mach)
	return cx * k, cz * k, cm * k


def cm_cg(alpha, z_cg, x_cg=X_CG, mach=25.0):
	"""pitching moment about a CG at (x_cg, 0, z_cg), alpha in the x-z plane"""
	cx, cz, cm = coeffs(alpha, mach)
	return cm - (z_cg * cx - x_cg * cz) / D_REF


def z_offset_for(alpha_t=ALPHA_TRIM, x_cg=X_CG):
	"""the lateral CG offset (body z) that trims the capsule at alpha_t"""
	cx, cz, cm = coeffs(alpha_t)
	return (cm * D_REF + x_cg * cz) / cx


Z_CG = z_offset_for()


def trim_values(z_cg=Z_CG, mach=25.0):
	"""trim angle (hypersonic), drag coefficient, lift-to-drag ratio and the lift direction in body axes"""
	a = np.radians(np.arange(0.0, 60.0, 0.01))
	cm = np.array([cm_cg(x, z_cg, mach=mach) for x in a])
	k = np.where(np.sign(cm[:-1]) != np.sign(cm[1:]))[0]
	at = a[k[0]]
	cx, cz, _ = coeffs(at, mach)
	vb = np.array([math.cos(at), 0, math.sin(at)])
	F = np.array([cx, 0, cz])
	CD = -F @ vb
	lift = F + CD * vb
	CL = np.linalg.norm(lift)
	return at, CD, CL / CD, lift / CL, vb


def cmq(mach):
	"""pitch-damping derivative (per rad, rate nondimensionalized by D / 2V). ASSUMED, of the kind measured for blunt
	capsules in ballistic ranges: slightly damping at hypersonic speed, ANTI-damping between about M 3 and M 0.8 (the
	wake's pressure lags the motion and pumps the oscillation). This is why blunt capsules deploy a drogue near M 1.5
	and why their jets damp pitch and yaw rates"""
	return float(np.interp(mach, [0.3, 0.8, 1.2, 1.6, 2.0, 3.0, 5.0, 30.0], [-0.05, 0.10, 0.25, 0.25, 0.15, 0.0, -0.10, -0.10]))


class Aero:
	"""aerodynamic and parachute force and moment about the CG, body axes"""

	def __init__(self, x_cg=X_CG, z_cg=Z_CG, rho_k=lambda h: 1.0):
		self.x_cg, self.z_cg = x_cg, z_cg
		self.rho_k = rho_k          # density dispersion factor vs altitude (the truth the flight software doesn't know)
		self.drogue_t = self.main_t = None
		self.drogue_cut_t = None

	def __call__(self, uvw, w, rho, mach, h, t):
		V = float(np.linalg.norm(uvw))
		if V < 1e-3:
			return np.zeros(3), np.zeros(3), 0.0
		rho = rho * self.rho_k(h)
		q = 0.5 * rho * V * V
		vb = uvw / V
		at = math.acos(max(-1.0, min(1.0, vb[0])))
		ph = math.atan2(vb[1], vb[2])           # crossflow direction in the y-z plane (0: along +z)
		cx, cz, cm = coeffs(at, mach)
		c, s = math.cos(ph), math.sin(ph)
		# crossflow-plane results rotated about x so +z goes to (0, sin ph, cos ph)
		F = q * S_REF * np.array([cx, cz * s, cz * c])
		M_nose = q * S_REF * D_REF * np.array([0.0, cm * c, -cm * s])
		r_cg = np.array([self.x_cg, 0.0, self.z_cg])
		M = M_nose - np.cross(r_cg, F)
		damp = cmq(mach) * D_REF / (2 * V)            # pitch and yaw damping
		M += q * S_REF * D_REF * damp * np.array([0.0, w[1], w[2]])
		# parachutes: along -V, pulling at the back-shell end
		cd_d, cd_m = self.chute_parts(t)
		if cd_d > 0:                                  # drogue: at the back shell, along the air's velocity at its canopy
			ra = np.array([X_CHUTE, 0.0, 0.0]) - r_cg
			vc = np.asarray(uvw, float) + np.cross(w, ra - RISER["drogue"] * vb)
			Fc = -q * cd_d * np.linalg.norm(vc) * vc / V ** 2
			F = F + Fc
			M = M + np.cross(ra, Fc)
		if cd_m > 0:                                  # main: through the CG (see chute_forces_xml)
			F = F - q * cd_m * vb
		return F, M, q

	def chute_parts(self, t):
		"""drag areas of the drogue and the main [m^2]: the drogue fills in 1 s and is cut 1 s after the main fires;
		the main opens reefed, then to full"""
		d = m = 0.0
		if self.drogue_t is not None and (self.main_t is None or t < self.main_t + 1.0):
			d = DROGUE["cds"] * min(1.0, (t - self.drogue_t) / DROGUE["fill"])
		if self.main_t is not None:
			dt = t - self.main_t
			fr = min(1.0, dt / MAIN["fill"]) * MAIN["reef"] if dt < MAIN["reef_t"] else \
				MAIN["reef"] + (1 - MAIN["reef"]) * min(1.0, (dt - MAIN["reef_t"]) / MAIN["fill"])
			m = MAIN["cds"] * fr
		return d, m

	def chute_cds(self, t):
		return sum(self.chute_parts(t))


def heat_flux(rho, V):
	"""stagnation-point convective heat flux (Sutton-Graves) [W/m^2]"""
	return K_SG * math.sqrt(max(rho, 0.0) / RN) * V ** 3


def jets():
	"""capsule jets: 4 pods at 45 deg around the back shell, each with a clockwise and an anticlockwise tangential
	thruster (positions in the structural frame, directions in body axes)"""
	pos, dirs = [], []
	for k in range(4):
		ps = math.radians(45 + 90 * k)                 # azimuth from +z_body (down) toward +y (right)
		yb, zb = JET_R * math.sin(ps), JET_R * math.cos(ps)
		for sgn in (1, -1):
			pos.append((JET_X, yb, -zb))
			dirs.append((0.0, sgn * math.cos(ps), -sgn * math.sin(ps)))
	return pos, dirs


def bus_jets():
	"""the bus (the launcher's kick stage) keeps its eight 5 N jets, laid out as in the launch (set B there, README
	4.5): pods on +y, -y, +z, -z at radius 0.6 m, each with a jet pushing each way"""
	pos, dirs = [], []
	for yb, zb in ((0.6, 0.0), (-0.6, 0.0), (0.0, 0.6), (0.0, -0.6)):
		for sgn in (1, -1):
			pos.append((BUS_X + 0.55, yb, -zb))
			dirs.append((0.0, 0.0, sgn) if zb == 0 else (0.0, sgn, 0.0))
	return pos, dirs


BUS_JET_F = 5.0


BUS_X, BUS_DRY, BUS_PROP = 1.25, 40.0, 13.96     # bus centre (structural x) [m], dry mass, propellant left after the launch [kg]


def stack_cg_z():
	m_bus = BUS_DRY + BUS_PROP
	return (MASS * (-Z_CG)) / (MASS + m_bus)       # structural z of the stack's CG (the bus is on the axis)


def _table(var, xs, ys, fmt="%.6f"):
	rows = "\n".join(("            " + fmt + "  " + fmt) % (x, y) for x, y in zip(xs, ys))
	return """<table> <independentVar>%s</independentVar> <tableData>
%s
          </tableData> </table>""" % (var, rows)


def aero_xml():
	"""the aerodynamics as JSBSim functions: the Newtonian tables (Cp_max = 1) vs total angle of attack, scaled by
	Cp_max(Mach), rotated to the crossflow plane, plus pitch and yaw damping. Evaluated by JSBSim itself, on the
	current state (forces computed outside JSBSim act one step late, which pumps energy into the stiff pitch
	oscillation: README 9)"""
	machs = [0.1, 0.3, 0.5, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2, 1.5, 2.0, 3.0, 4.0, 6.0, 10.0, 20.0, 40.0]
	mq = np.linspace(0.3, 30, 60)
	t = lambda col: _table("aero/alpha-t-rad", ALPHAS, TAB[:, col])
	qs = "<property>aero/qbar-psf</property> <property>metrics/Sw-sqft</property> <property>entry/rho-k</property>"
	return """  <aerodynamics>
    <property value="1.0">entry/rho-k</property>
    <property value="0.0">entry/chute-cds-sqft</property>
    <property value="0.0">entry/main-cds-sqft</property>
    <property value="%.3f">entry/riser-ft</property>
%s
    <function name="aero/alpha-t-rad"> <acos> <quotient> <property>velocities/u-aero-fps</property>
      <max> <property>velocities/vt-fps</property> <value>0.01</value> </max> </quotient> </acos> </function>
    <function name="aero/phi-w-rad"> <atan2> <property>velocities/v-aero-fps</property> <property>velocities/w-aero-fps</property> </atan2> </function>
    <function name="aero/cpmax"> %s </function>
    <function name="aero/cxn"> %s </function>
    <function name="aero/czn"> %s </function>
    <function name="aero/cmn"> %s </function>
    <function name="aero/cmq"> %s </function>
    <axis name="X"> <function name="aero/force/x"> <product> %s <property>aero/cpmax</property> <property>aero/cxn</property> </product> </function> </axis>
    <axis name="Y"> <function name="aero/force/y"> <product> %s <property>aero/cpmax</property> <property>aero/czn</property>
      <sin> <property>aero/phi-w-rad</property> </sin> </product> </function> </axis>
    <axis name="Z"> <function name="aero/force/z"> <product> %s <property>aero/cpmax</property> <property>aero/czn</property>
      <cos> <property>aero/phi-w-rad</property> </cos> </product> </function> </axis>
    <axis name="PITCH">
      <function name="aero/moment/m-static"> <product> %s <property>metrics/cbarw-ft</property> <property>aero/cpmax</property>
        <property>aero/cmn</property> <cos> <property>aero/phi-w-rad</property> </cos> </product> </function>
      <function name="aero/moment/m-damp"> <product> %s <property>metrics/cbarw-ft</property> <property>aero/cmq</property>
        <property>aero/ci2vel</property> <property>velocities/q-rad_sec</property> </product> </function>
    </axis>
    <axis name="YAW">
      <function name="aero/moment/n-static"> <product> <value>-1</value> %s <property>metrics/cbarw-ft</property> <property>aero/cpmax</property>
        <property>aero/cmn</property> <sin> <property>aero/phi-w-rad</property> </sin> </product> </function>
      <function name="aero/moment/n-damp"> <product> %s <property>metrics/cbarw-ft</property> <property>aero/cmq</property>
        <property>aero/ci2vel</property> <property>velocities/r-rad_sec</property> </product> </function>
    </axis>
  </aerodynamics>
""" % (RISER["drogue"] * M2FT, chute_functions_xml(), _table("velocities/mach", machs, [cp_max(m) for m in machs]), t(0), t(1), t(2),
	       _table("velocities/mach", mq, [cmq(m) for m in mq]), qs, qs, qs, qs, qs, qs, qs)


M2FT = 1 / 0.3048


def chute_functions_xml():
	"""the air's velocity at the parachute's canopy, in body axes [ft/s]: v + w x r_c, the canopy a riser length
	(entry/riser-ft) behind the attachment point. As the capsule rotates the canopy moves sideways, the pull's
	direction lags the capsule, and that is what damps the capsule's swing under a parachute"""
	ra = (np.array([X_CHUTE, 0.0, 0.0]) - np.array([X_CG, 0.0, Z_CG])) * M2FT
	prop = lambda n: "<property>%s</property>" % n
	vhat = lambda a: "<quotient> %s %s </quotient>" % (prop("velocities/%s-aero-fps" % a), prop("entry/v-fps"))
	rc = ["<difference> <value>%.5f</value> <product> %s %s </product> </difference>" % (ra[k], prop("entry/riser-ft"), vhat(a))
	      for k, a in enumerate("uvw")]
	w = [prop("velocities/%s-rad_sec" % a) for a in "pqr"]
	cr = lambda i, j: "<product> %s %s </product>" % (w[i], rc[j])
	fs = ['<function name="entry/v-fps"> <max> <value>1.0</value> %s </max> </function>' % prop("velocities/vt-fps")]
	for k, (i, j, i2, j2) in enumerate(((1, 2, 2, 1), (2, 0, 0, 2), (0, 1, 1, 0))):      # (w x r)_k = w_i r_j - w_i2 r_j2
		a = "uvw"[k]
		fs.append('<function name="entry/vc-%s"> <sum> %s %s <product> <value>-1</value> %s </product> </sum> </function>'
		          % (a, prop("velocities/%s-aero-fps" % a), cr(i, j), cr(i2, j2)))
	sq = " ".join("<pow> %s <value>2</value> </pow>" % prop("entry/vc-" + a) for a in "uvw")
	fs.append('<function name="entry/vc-mag"> <pow> <sum> %s </sum> <value>0.5</value> </pow> </function>' % sq)
	return "\n".join("    " + f for f in fs)


def chute_forces_xml():
	"""the drogue's pull (entry/chute-cds-sqft): along its canopy's air velocity, scaled by the canopy's dynamic
	pressure, three body-axis components at the riser attachment. The main's (entry/main-cds-sqft): along -V,
	through the capsule's CG. Under the main the capsule and the canopy swing as a pendulum about the canopy, which
	would need the canopy as a second body; a rigid riser 0.4 m behind the CG under a 40 m^2 canopy is a 6 Hz
	oscillator with a damping no 120 Hz integrator can carry. The capsule's attitude under the main matters to
	nothing studied here, so the pull goes through the CG"""
	out = ['    <force name="main" frame="WIND">\n'
	       '      <function> <product> <property>aero/qbar-psf</property> <property>entry/main-cds-sqft</property> <property>entry/rho-k</property> </product> </function>\n'
	       '      <location unit="M"> <x>%.4f</x> <y>0</y> <z>%.4f</z> </location> <direction> <x>-1</x> <y>0</y> <z>0</z> </direction>\n'
	       '    </force>' % (-X_CG, -Z_CG)]
	for a, d in zip("uvw", ("<x>1</x> <y>0</y> <z>0</z>", "<x>0</x> <y>1</y> <z>0</z>", "<x>0</x> <y>0</y> <z>1</z>")):
		out.append('    <force name="chute_%s" frame="BODY">\n'
		           '      <function> <product> <value>-1</value> <property>aero/qbar-psf</property> <property>entry/chute-cds-sqft</property>'
		           ' <property>entry/rho-k</property> <property>entry/vc-mag</property> <property>entry/vc-%s</property>'
		           ' <pow> <property>entry/v-fps</property> <value>-2</value> </pow> </product> </function>\n'
		           '      <location unit="M"> <x>%.4f</x> <y>0</y> <z>0</z> </location> <direction> %s </direction>\n'
		           '    </force>' % (a, a, -X_CHUTE, d))
	return "\n".join(out)


def make_xml(path=os.path.join(ROOT, "aircraft", "capsule", "capsule.xml")):
	pj, dj = jets()
	pb, db = bus_jets()
	allp, alld = pb + pj, db + dj
	fz = stack_cg_z()
	xs = []
	for k, (p, d) in enumerate(zip(allp, alld)):
		name = ("A%d" if k < 8 else "B%d") % (k % 8 + 1)
		xs.append('''    <force name="jet_%s" frame="BODY" unit="N">
      <location unit="M"> <x>%.4f</x> <y>%.4f</y> <z>%.4f</z> </location>
      <direction> <x>%.4f</x> <y>%.4f</y> <z>%.4f</z> </direction>
    </force>''' % (name, p[0], p[1], p[2], d[0], d[1], d[2]))
	at, CD, LD, _, _ = trim_values()
	txt = '''<?xml version="1.0"?>
<!-- GENERATED by lv/capsule.py - edit that file, not this one.
  Step 9 entry vehicle: a 150 kg, 0.9 m, 70 deg sphere-cone capsule (CG offset for a hypersonic trim of %.1f deg,
  L/D %.2f, CD %.2f) on the launcher's kick stage, which serves as the bus for the deorbit burn.
  Structural frame: x aft from the capsule's nose, y right, z up [m]. Aerodynamic reference point: the nose.
  Parachute drag: the harness sets entry/chute-cds-sqft (the inflating drag area); entry/rho-k scales the density
  (atmosphere dispersions). -->
<fdm_config name="capsule" version="2.0" release="ALPHA">
  <metrics>
    <wingarea unit="M2"> %.4f </wingarea>
    <wingspan unit="M"> %.3f </wingspan>
    <chord unit="M"> %.3f </chord>
    <location name="AERORP" unit="M"> <x>0</x> <y>0</y> <z>0</z> </location>
  </metrics>
  <mass_balance>
    <ixx unit="KG*M2"> %.2f </ixx>
    <iyy unit="KG*M2"> %.2f </iyy>
    <izz unit="KG*M2"> %.2f </izz>
    <emptywt unit="KG"> %.2f </emptywt>
    <location name="CG" unit="M"> <x>%.4f</x> <y>0</y> <z>%.4f</z> </location>
    <pointmass name="bus dry">                    <!-- 0: the kick stage, dropped at separation -->
      <weight unit="KG"> %.2f </weight>
      <form shape="cylinder"> <radius unit="M"> 0.6 </radius> <length unit="M"> 1.0 </length> </form>
      <location unit="M"> <x>%.3f</x> <y>0</y> <z>0</z> </location>
    </pointmass>
  </mass_balance>
  <ground_reactions>
    <contact type="STRUCTURE" name="SHIELD">
      <location unit="M"> <x>0.0</x> <y>0</y> <z>0</z> </location>
      <static_friction> 0.8 </static_friction> <dynamic_friction> 0.5 </dynamic_friction>
      <spring_coeff unit="N/M"> 200000 </spring_coeff> <damping_coeff unit="N/M/SEC"> 20000 </damping_coeff>
    </contact>
  </ground_reactions>
  <propulsion>
    <engine file="kick_engine">
      <feed>0</feed> <feed>1</feed>
      <thruster file="kick_engine_nozzle">
        <location unit="M"> <x>%.3f</x> <y>0</y> <z>%.4f</z> </location>
        <orient unit="DEG"> <roll>0</roll> <pitch>0</pitch> <yaw>0</yaw> </orient>
      </thruster>
    </engine>
    <tank type="FUEL">
      <location unit="M"> <x>%.3f</x> <y>0</y> <z>0</z> </location>
      <capacity unit="KG"> 10 </capacity> <contents unit="KG"> %.3f </contents>
    </tank>
    <tank type="OXIDIZER">
      <location unit="M"> <x>%.3f</x> <y>0</y> <z>0</z> </location>
      <capacity unit="KG"> 10 </capacity> <contents unit="KG"> %.3f </contents>
    </tank>
  </propulsion>
  <external_reactions>
%s
%s
  </external_reactions>
%s</fdm_config>
''' % (math.degrees(at), LD, CD, S_REF, D_REF, D_REF, I_CAP[0], I_CAP[1], I_CAP[2], MASS, -X_CG, -Z_CG,
	       BUS_DRY, BUS_X, BUS_X + 0.6, fz, BUS_X, BUS_PROP / 2, BUS_X, BUS_PROP / 2, "\n".join(xs), chute_forces_xml(), aero_xml())
	os.makedirs(os.path.dirname(path), exist_ok=True)
	open(path, "w").write(txt)
	return path


def density_table():
	"""the onboard density model: log-density at 2.5 km steps from 0 to 130 km, sampled from JSBSim's standard
	atmosphere (US 1976). The flight software interpolates it and scales it by its own density estimate"""
	import sys
	sys.path.insert(0, os.path.join(ROOT, ".pylib"))
	import jsbsim
	f = jsbsim.FGFDMExec(root_dir=ROOT)
	f.set_debug_level(0)
	f.set_aircraft_path("aircraft")
	f.set_engine_path("engine")
	f.load_model("capsule")
	out = []
	for h in np.arange(0.0, 130.01, 2.5):
		f["ic/h-sl-ft"] = h * 1e3 / FT
		f.run_ic()
		out.append((h, f["atmosphere/rho-slugs_ft3"] * SLUG / FT ** 3, f["atmosphere/a-fps"] * FT))
	return out


if __name__ == "__main__":
	print("shape: length %.3f m, forebody depth %.3f m, shoulder at x %.3f m" % (LENGTH, -X_SH, X_SH))
	print("CG: x %.3f m (x/D %.3f), lateral offset z %.1f mm" % (X_CG, -X_CG / D_REF, Z_CG * 1e3))
	for M in (25, 5, 2, 1.2, 0.8):
		at, CD, LD, l, vb = trim_values(mach=M)
		print("  Mach %4.1f: trim %.1f deg, CD %.3f, L/D %.3f, ballistic coefficient %.0f kg/m^2, lift dir (body) %s" % (
			M, math.degrees(at), CD, LD, MASS / (CD * S_REF), np.round(l, 3)))
	print("written", make_xml())
