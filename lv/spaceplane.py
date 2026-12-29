"""The spaceplane demonstrator's physics (step 10): shape, mass budget, mass properties, aerodynamics, landing gear.
Run it to regenerate aircraft/spaceplane/spaceplane.xml and print the vehicle report (mass budget, glide
performance, trim, stability, the linear modes).

The vehicle: a 210 kg, 1.95 m unmanned lifting body with the proportions of NASA Langley's HL-20 (the 1990s
Personnel Launch System concept, the ancestor of Dream Chaser), scaled by 1.95 / 8.61 = 0.2265. It takes the place
of the launcher's payload and kick stage (150 + 60 kg), rides the launcher to a 200 x 400 km, 45 deg transfer orbit,
circularises with its own engine, flies its mission, deorbits, enters, glides and lands on a runway.

Frames. Structural (JSBSim's, used for geometry and the XML): x aft from the nose, y right, z up [m]. Body (flight
mechanics): X forward, Y right, Z down, origin at the aerodynamic reference point. The reference point is where the
HL-20 data puts it, 54 % of the body length behind the nose, on the plane of maximum width; the CG sits there too.

Aerodynamics, in two regimes blended through the transonic range:
- Subsonic (M < 0.9): NASA TM-4302 (Jackson & Cruz 1992), the HL-20 model built from two wind tunnels (M 0.08 and
  0.6): basic coefficients vs angle of attack and sideslip; the seven control surfaces; dynamic derivatives (APAS
  predictions); landing gear and ground effect (scaled from the Space Shuttle's). Coefficients are dimensionless, so
  they carry over to the scaled vehicle (the Reynolds-number difference is ignored).
- Hypersonic (M > 3): modified Newtonian theory on the vehicle's surface mesh (the same tool as the capsule, step 9),
  with the control surfaces as hinged panels, panels hidden behind the body excluded, plus skin friction.
- In between: a smooth blend in Mach. This is the weakest part of the model (ASSUMED): real transonic and
  supersonic data exist (NASA TM-101641 covers M 0.05-20.3) but are not transcribed yet.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from capsule import cp_max  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
FT, M2FT, LB = 0.3048, 1 / 0.3048, 0.45359237

# ---------------------------------------------------------------------------------------------------- the HL-20 data
# NASA TM-4302, transcribed (checked against its appendix tables A5, A6, A10). Polynomials in alpha [deg] give
# coefficients per degree of control deflection. N (normal, up) and A (axial, aft) are body-axis forces: CZ = -CN,
# CX = -CA. Moments about the reference point; Cl, Cn per span b, Cm per length c.
HL20_S, HL20_C, HL20_B = 286.45 * FT ** 2, 28.24 * FT, 13.89 * FT        # reference area, length, span (full scale)
PO = np.array([   # [CN, Cm, CA]; rows 1 a a2 a3 a4 a5 a6 |b| b2 |b|3 b4 a|b|
	[-9.025e-2, 2.632e-2, 7.362e-2], [4.070e-2, -2.226e-3, -2.560e-4], [3.094e-5, -1.859e-5, -2.208e-4],
	[1.564e-5, 6.001e-7, -2.262e-6], [-1.386e-6, 1.828e-7, 2.966e-7], [2.545e-8, -9.733e-9, -3.640e-9],
	[-1.189e-10, 1.710e-10, 9.388e-12], [2.564e-3, -5.233e-4, -5.299e-4], [8.501e-4, 6.795e-5, -4.709e-4],
	[-1.156e-4, -1.993e-5, 8.572e-5], [3.416e-6, 1.341e-6, -4.199e-6], [-4.862e-4, 6.061e-5, 1.295e-4]])
P_DE = np.array([  # symmetric wing flaps (elevator): [CN, Cm, CA]; rows 1 a a2 a3 a4
	[5.140e-3, -1.903e-3, -1.854e-4], [3.683e-5, -1.593e-5, 2.830e-6], [-6.092e-6, 2.611e-6, -6.966e-7],
	[2.818e-9, 5.116e-8, 1.323e-7], [-2.459e-9, -1.626e-9, -2.758e-9]])
P_DA = np.array([  # differential wing flaps (ailerons): [CN|da|, Cm|da|, CA|da|, CY, Cn, Cl]; CN|da| is set to 0
	[-2.503e-4, 1.471e-4, 9.776e-4, 3.357e-3, -2.769e-3, 2.538e-3],
	[4.987e-5, 4.673e-5, -2.703e-5, -1.661e-5, -4.377e-5, 1.963e-5],
	[-2.274e-6, -8.282e-6, -8.303e-6, -3.280e-6, 9.952e-6, -3.725e-6],
	[-1.407e-7, 4.891e-7, 6.645e-7, 5.526e-8, -3.642e-7, 3.539e-8],
	[5.135e-9, -8.742e-9, -1.273e-8, -3.269e-10, 4.692e-9, -1.778e-10]])
P_FP = np.array([  # positive (lower) body flaps: [CN, Cm, CA]; rows 1 a2 a4
	[3.779e-3, -9.896e-4, 1.310e-4], [-7.017e-7, -1.494e-9, 1.565e-6], [1.400e-10, 6.303e-11, -1.542e-9]])
P_FN = np.array([  # negative (upper) body flaps: [CN, Cm, CA]; rows 1 a a2 a3 a4
	[3.711e-3, -1.086e-3, -4.415e-4], [-3.547e-5, 1.570e-5, -4.056e-6], [-2.706e-6, 4.174e-7, -4.657e-7],
	[2.938e-7, -1.133e-7, 0.0], [-5.552e-9, 2.723e-9, 0.0]])
P_DF = np.array([  # differential body flaps: [CA|ddf|, CY, Cn, Cl]
	[-6.043e-4, 2.672e-5, -5.107e-5, 7.453e-4], [-1.858e-5, -3.849e-5, 1.108e-5, -1.811e-5],
	[8.000e-7, 4.564e-7, -1.547e-8, -1.264e-7], [-4.845e-8, 1.798e-8, -1.552e-8, 9.972e-8],
	[1.360e-9, -4.099e-10, 1.413e-10, -2.684e-9]])
P_DR = np.array([  # all-movable rudder: [CN|dr|, Cm|dr|, CA|dr|, CY, Cn, Cl]; CN|dr|, Cm|dr| are set to 0
	[5.173e-4, -5.116e-5, 5.812e-4, 1.855e-3, -1.278e-3, 2.260e-4],
	[7.359e-5, -1.516e-5, 1.410e-5, 1.128e-5, 1.320e-5, -1.299e-5],
	[-8.270e-7, 1.729e-6, -2.585e-6, 6.069e-6, -4.720e-6, 5.565e-6],
	[-6.034e-7, -2.481e-8, 3.051e-7, -1.780e-7, 2.371e-7, -3.382e-7],
	[2.016e-8, -7.867e-10, -8.161e-9, -1.886e-12, -3.340e-9, 6.461e-9]])
CY_B, CL_B = -0.01242, -0.00787            # basic side force and rolling moment per degree of sideslip
CN0_A, CN0_B = [-10, -5, 0, 5, 10, 15, 20, 25, 30], [-10, -5, -2, 0, 2, 5, 10]     # table A4, basic yawing moment
CN0 = np.array([[-2.30, -1.15, -0.46, 0, 0.46, 1.15, 2.30], [-2.80, -1.40, -0.56, 0, 0.56, 1.40, 2.80],
                [-4.00, -2.00, -1.00, 0, 1.00, 2.00, 4.00], [-3.00, -1.40, -0.50, 0, 0.50, 1.40, 3.00],
                [-3.00, -1.80, -0.80, 0, 0.80, 1.80, 3.00], [-3.00, -1.50, -0.60, 0, 0.60, 1.50, 3.00],
                [-1.20, -1.00, -0.70, 0, 0.70, 1.00, 1.20], [-0.99, -0.53, -0.17, 0, 0.17, 0.53, 0.99],
                [-0.02, 0.24, 0.29, 0, -0.29, -0.24, 0.02]]) * 1e-2
DYN_A = [0, 5, 10, 12, 14, 16, 18, 20, 22, 25, 30]       # table A11, per rad/s (q c/2V; p, r b/2V)
DYN = {"Cmq": [-.203, -.158, -.116, -.176, -.176, -.175, -.174, -.252, -.299, -.571, -.800],
       "Clp": [-.498, -.600, -.398, -.579, -.425, -.499, -.649, -.619, -.810, -.872, -2.410],
       "Clr": [.496, .598, .840, .806, .686, .572, .603, .899, .957, 1.357, 4.490],
       "Cnp": [.381, .353, .219, .244, .179, .167, .201, .222, .307, .379, .850],
       "Cnr": [-.794, -.837, -.921, -.922, -.867, -.922, -.946, -1.007, -1.090, -1.286, -2.041]}
LG_A, LG_D = [-10, -5, 0, 5, 10, 15, 20, 25], [0, 1, 4, 10, 23, 53, 83, 98]   # tables A12-14: alpha, gear angle (98 = down)
LG_CX = np.array([[0, -.14, -.46, -.75, -1.21, -1.84, -2.36, -2.65], [0, -.12, -.41, -.67, -1.09, -1.66, -2.12, -2.38],
                  [0, -.11, -.35, -.58, -.93, -1.42, -1.82, -2.04], [0, -.10, -.32, -.52, -.84, -1.28, -1.64, -1.84],
                  [0, -.09, -.31, -.50, -.81, -1.23, -1.58, -1.77], [0, -.09, -.32, -.51, -.83, -1.26, -1.62, -1.82],
                  [0, -.09, -.31, -.51, -.83, -1.26, -1.61, -1.81], [0, -.09, -.31, -.51, -.82, -1.24, -1.59, -1.79]]) * 1e-2
LG_CM = np.array([[0, -.34, -1.14, -1.86, -3.00, -4.56, -5.84, -6.56], [0, -.31, -1.06, -1.72, -2.77, -4.23, -5.42, -6.07],
                  [0, -.30, -1.00, -1.63, -2.63, -4.00, -5.13, -5.76], [0, -.31, -1.04, -1.69, -2.73, -4.16, -5.33, -5.99],
                  [0, -.34, -1.14, -1.86, -3.00, -4.57, -5.86, -6.57], [0, -.36, -1.19, -1.93, -3.12, -4.74, -6.07, -6.82],
                  [0, -.26, -.89, -1.43, -2.32, -3.52, -4.52, -5.06], [0, -.10, -.33, -.53, -.86, -1.32, -1.69, -1.89]]) * 1e-3
LG_CZ = np.array([[0, -.57, -1.90, -3.08, -4.99, -7.60, -9.74, -10.93], [0, -.41, -1.37, -2.22, -3.58, -5.46, -6.99, -7.84],
                  [0, -.28, -.91, -1.47, -2.39, -3.64, -4.66, -5.23], [0, -.17, -.58, -.94, -1.52, -2.31, -2.97, -3.33],
                  [0, -.10, -.34, -.56, -.90, -1.36, -1.75, -1.96], [0, -.03, -.12, -.19, -.31, -.47, -.61, -.68],
                  [0, .02, .07, .11, .19, .28, .37, .40], [0, -.01, -.02, -.03, -.05, -.08, -.10, -.11]]) * 1e-3
GE_A, GE_H = [-4, 0, 4, 8, 12, 16, 20], [0.025, 0.05, 0.1, 0.2, 0.25, 0.5, 1.0, 1.5]   # tables A15-17: alpha, h/b
GE_CX = np.array([[-3.62, -3.25, -2.42, -1.26, -.72, -.41, -.09, 0], [-3.89, -3.50, -2.71, -1.58, -1.02, -.52, -.09, 0],
                  [-3.31, -2.81, -2.10, -1.20, -.75, -.55, -.09, 0], [-1.09, -1.07, -1.00, -.74, -.51, -.46, -.09, 0],
                  [.13, -.08, -.20, -.27, -.26, -.33, -.07, 0], [2.09, 1.28, .33, -.06, -.05, .04, -.08, 0],
                  [.24, -.06, .02, -.11, .34, .34, -.08, 0]]) * 1e-2
GE_CM = np.array([[2.07, 1.78, 1.31, .69, .36, .11, .07, 0], [1.80, 1.56, 1.18, .61, .30, .11, .07, 0],
                  [1.56, 1.35, .97, .48, .21, .05, .03, 0], [1.13, .92, .65, .31, .15, .05, .03, 0],
                  [.54, .44, .30, .14, .10, .05, .03, 0], [-.47, -.30, -.17, -.07, -.06, 0, 0, 0],
                  [-1.23, -.91, -.53, -.24, -.14, -.03, 0, 0]]) * 1e-1
GE_CZ = np.array([[2.96, 2.56, 1.98, 1.07, .63, .29, .06, 0], [1.95, 1.67, 1.16, .57, .32, .14, .02, 0],
                  [.87, .62, .41, .21, .14, .04, 0, 0], [-.69, -.53, -.28, -.10, -.10, -.05, 0, 0],
                  [-1.63, -1.30, -.85, -.38, -.19, -.10, -.01, 0], [-2.62, -2.11, -1.39, -.65, -.41, -.23, -.02, 0],
                  [-3.01, -2.42, -1.64, -.81, -.50, -.30, -.03, 0]]) * 1e-1

# ------------------------------------------------------------------------------------------------ geometry and mass
LENGTH = 1.95                               # body length [m]
SCALE = LENGTH / HL20_C                     # 0.2265
S_REF = HL20_S * SCALE ** 2                 # 1.366 m^2
C_REF = HL20_C * SCALE                      # 1.95 m (the body length)
B_REF = HL20_B * SCALE                      # 0.959 m (about the body's width)
X_REF = 0.54 * LENGTH                       # aerodynamic reference point (structural x) [m]
X_CG, Z_CG = X_REF, 0.0                     # the CG is placed on the reference point (as in the HL-20 data)
W_MAX, Z_TOP, Z_BOT = 0.48 * LENGTH / 2, 0.13 * LENGTH, 0.09 * LENGTH   # half-width, top and bottom heights (ASSUMED)
FIN_DIHEDRAL, FIN_SPAN = math.radians(50.0), 0.26 * LENGTH              # canted fins (deployed)
FIN_X0, FIN_X1, FIN_XT = 0.55 * LENGTH, 1.00 * LENGTH, 0.80 * LENGTH    # root leading edge, trailing edge; tip LE
FLAP_C = 0.06 * LENGTH                      # wing-flap (elevon) chord, on the fins' trailing edges
BF_C, BF_Y = 0.08 * LENGTH, (0.06, 0.42)   # body flaps: chord; span as fractions of the base half-width
RUD = {"x0": 0.86 * LENGTH, "c": 0.12 * LENGTH, "h": 0.10 * LENGTH, "hinge": 0.25}     # all-movable rudder
SURF_LIM = {"wfl": (-30, 30), "wfr": (-30, 30), "bful": (-30, 0), "bfur": (-30, 0), "bfll": (0, 30), "bflr": (0, 30),
            "rud": (-30, 30)}             # deflection limits [deg]: TED (trailing edge down) positive; rudder TEL

MASS_BUDGET = [                             # [kg] (ASSUMED: area- and fraction-based estimates, see the README)
	("primary structure (aluminium-lithium and CFRP shell, frames)", 46.0),
	("thermal protection (tiles and ablator below, blankets above, nose cap)", 29.0),
	("landing gear (tricycle, 4 % of landing mass)", 8.5),
	("aerosurface actuators (7 electromechanical) and fin fold/latch", 10.0),
	("avionics (dual flight computer, IMU, star tracker, air data, radar altimeter, radio)", 10.0),
	("power (Li-ion battery, distribution) and harness", 16.0),
	("reaction control system (12 x 5 N thrusters, tank), dry", 5.0),
	("orbital engine (150 N), tanks, pressurant, dry", 8.0),
	("margin (10 % of the above)", 13.0),
	("payload", 32.0),
	("RCS propellant", 4.0),
	("orbital-engine propellant (circularise ~57 m/s, deorbit ~110 m/s, reserve)", 28.5),
]
MASS = sum(m for _, m in MASS_BUDGET)       # 210 kg
OMS_PROP = MASS_BUDGET[-1][1]
I_SP = (13.0, 48.0, 55.0)                   # roll, pitch, yaw about the CG [kg m^2] (ASSUMED: box estimates)

# Reaction control: 12 x 5 N jets in two aft pods (ASSUMED layout, Shuttle-like aft pods; no forward jets on a vehicle
# this small). Each pod: 2 up-firing, 2 down-firing, 2 outboard-firing, so every axis has two jets per sense (one can
# fail). Entries: name, position [m] (structural axes: x aft from the nose, y right, z up), unit FORCE direction (the
# exhaust leaves the opposite way).
RCS_F = 5.0
RCS_POD_X, RCS_POD_Y = 1.89, 0.36
RCS_JETS = []
for _side, _sg in (("R", 1.0), ("L", -1.0)):
	for _k, _dx in enumerate((-0.03, 0.03)):
		RCS_JETS.append(("%s-U%d" % (_side, _k + 1), (RCS_POD_X + _dx, _sg * RCS_POD_Y, -0.06), (0.0, 0.0, 1.0)))     # fires down: force up
		RCS_JETS.append(("%s-D%d" % (_side, _k + 1), (RCS_POD_X + _dx, _sg * RCS_POD_Y, 0.04), (0.0, 0.0, -1.0)))     # fires up: force down
		RCS_JETS.append(("%s-S%d" % (_side, _k + 1), (RCS_POD_X + _dx, _sg * (RCS_POD_Y + 0.05), -0.01), (0.0, -_sg, 0.0)))  # fires outboard


def rcs_torques():
	"""per jet: force [N] and torque about the CG [N m] in body axes (x forward, y right, z down)"""
	out = []
	for name, pos, f in RCS_JETS:
		r = np.array([-(pos[0] - X_CG), pos[1], -(pos[2] - Z_CG)])      # structural -> body axes
		F = RCS_F * np.array([-f[0], f[1], -f[2]])
		out.append((name, F, np.cross(r, F)))
	return out


def section(s):
	"""body half-width, bottom and top heights [m] at s = x / LENGTH (0 nose .. 1 base)"""
	s = np.clip(s, 0.0, 1.0)
	w = W_MAX * np.minimum(1.0, s / 0.42) ** 0.5
	top = Z_TOP * np.minimum(1.0, s / 0.30) ** 0.6 * (1.0 - 0.35 * np.clip((s - 0.35) / 0.65, 0.0, 1.0))
	bot = -Z_BOT * np.minimum(1.0, s / 0.20) ** 0.5
	return w, bot, top


def _ring(s, phi):
	"""points of the cross-section at s for angles phi (0 = right side, pi/2 = top): rounded top, flat-ish bottom"""
	w, bot, top = section(s)
	c, sn = np.cos(phi), np.sin(phi)
	e = np.where(sn >= 0, 0.8, 0.35)
	y = w * np.sign(c) * np.abs(c) ** e
	z = np.where(sn >= 0, top, -bot) * np.sign(sn) * np.abs(sn) ** e
	return y, z


def inside_body(x, y, z):
	"""True where structural points (x, y, z) are inside the body"""
	s = x / LENGTH
	w, bot, top = section(s)
	ok = (s > 0.0) & (s < 1.0) & (np.abs(y) <= w)
	# within the cross-section: invert the superellipse approximately via the normalised radius
	ty = np.abs(y) / np.maximum(w, 1e-9)
	zt = np.where(z >= 0, top, -bot)
	tz = np.abs(z) / np.maximum(zt, 1e-9)
	e = np.where(z >= 0, 0.8, 0.35)
	return ok & (ty ** (1 / e) + tz ** (1 / e) <= 1.0)


def _quads_to_panels(X, Y, Z):
	"""grid of points -> panel centroids, outward normals (by the grid's orientation) and areas"""
	P = np.stack([X, Y, Z], -1)
	a, b, c, d = P[:-1, :-1], P[1:, :-1], P[1:, 1:], P[:-1, 1:]
	n = 0.5 * np.cross(c - a, d - b)
	A = np.linalg.norm(n, axis=-1)
	ok = A > 1e-12
	return ((a + b + c + d) / 4)[ok], (n[ok] / A[ok][:, None]), A[ok]


def body_panels(ns=70, nphi=72):
	s = (1 - np.cos(np.linspace(0, math.pi, ns))) / 2           # clustered at the nose and the base
	phi = np.linspace(0, 2 * math.pi, nphi + 1)
	S, PH = np.meshgrid(s, phi, indexing="ij")
	y, z = _ring(S, PH)
	P, N, A = _quads_to_panels(S * LENGTH, y, z)
	return P, -N, A                                              # the grid's orientation gives inward normals


def _plate(corners, n_hint):
	"""a flat quadrilateral plate, both faces: returns centroid, normals (2) and area"""
	c = np.array(corners, float)
	n = 0.5 * np.cross(c[2] - c[0], c[3] - c[1])
	A = np.linalg.norm(n)
	n = n / A
	if np.dot(n, n_hint) < 0:
		n = -n
	return c.mean(0), n, A


def _rot(axis, ang):
	axis = np.asarray(axis, float) / np.linalg.norm(axis)
	k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
	return np.eye(3) + math.sin(ang) * k + (1 - math.cos(ang)) * k @ k


def surfaces(defl=None, folded=False):
	"""the non-body plates (structural frame) for deflections defl [deg] (keys of SURF_LIM): list of
	(name, corners). Fins are split into the fixed part and the wing flap; body flaps hinge at the base."""
	d = {k: 0.0 for k in SURF_LIM}
	d.update(defl or {})
	out = []
	wb, botb, topb = section(1.0)
	for side, sg in (("r", 1), ("l", -1)):
		zr = 0.02 * LENGTH
		es = np.array([0.0, sg * math.cos(FIN_DIHEDRAL), math.sin(FIN_DIHEDRAL)])
		if folded:
			es = np.array([0.0, -sg, 0.0])
			zr = topb + 0.02 + (0.03 if sg > 0 else 0.06)
		yr = sg * W_MAX
		root = lambda x: np.array([x, yr, zr])
		xh = FIN_X1 - FLAP_C
		tip_le = root(FIN_XT) + es * FIN_SPAN
		tip_h = root(xh) + es * FIN_SPAN
		out.append(("fin_" + side, [root(FIN_X0), root(xh), tip_h, tip_le]))
		# wing flap: rotate the aft strip about the hinge line (along es); TED = trailing edge toward the fin's lower face
		n_low = np.cross(es, [1.0, 0, 0]) * sg       # lower face normal of the fin (points down and out-board/in-board)
		if n_low[2] > 0:
			n_low = -n_low
		ang = math.radians(d["wf" + side])
		hinge0 = root(xh)
		te0 = np.array([FLAP_C, 0, 0])
		R = _rot(es, ang)
		te = R @ te0
		if np.dot(te, n_low) < 0 and ang > 0 or np.dot(te, n_low) > 0 and ang < 0:
			te = _rot(es, -ang) @ te0
		out.append(("flap_" + side, [hinge0, hinge0 + te, hinge0 + te + es * FIN_SPAN, hinge0 + es * FIN_SPAN]))
		# body flaps: lower at the bottom edge, upper at 45 % of the base height; hinge line along y at the base
		for pos, zh in (("l", botb), ("u", 0.45 * topb)):
			key = "bf" + pos + side
			a = math.radians(d[key])
			te = np.array([BF_C * math.cos(a), 0.0, -BF_C * math.sin(a)])     # TED: trailing edge down (-z)
			y0, y1 = sg * BF_Y[0] * wb, sg * BF_Y[1] * wb
			h0, h1 = np.array([LENGTH, y0, zh]), np.array([LENGTH, y1, zh])
			out.append((key, [h0, h1, h1 + te, h0 + te]))
	a = math.radians(d["rud"])                                   # rudder: TEL positive (trailing edge to -y)
	zr = section(RUD["x0"] / LENGTH + RUD["c"] / LENGTH)[2] * 0.95
	xh = RUD["x0"] + RUD["hinge"] * RUD["c"]
	le, te = np.array([-RUD["hinge"] * RUD["c"], 0, 0]), np.array([(1 - RUD["hinge"]) * RUD["c"], 0, 0])
	R = _rot([0, 0, 1], -a)                                      # positive TEL: trailing edge toward -y
	pts = [np.array([xh, 0, zr]) + R @ le, np.array([xh, 0, zr]) + R @ te]
	h = np.array([0, 0, RUD["h"]])
	if folded:
		h = np.array([0, RUD["h"], 0.0])
	out.append(("rud", [pts[0], pts[1], pts[1] + h * np.array([1, 1, 1]), pts[0] + h]))
	return out


# ---------------------------------------------------------------------------------------- hypersonic: Newtonian
CF_HYP = 0.0020                             # skin-friction coefficient on the wetted area (ASSUMED)
BODY = body_panels()
WETTED = float(BODY[2].sum())


def _to_body(p):
	"""structural points -> body axes about the reference point"""
	p = np.atleast_2d(p)
	return np.stack([-(p[:, 0] - X_REF), p[:, 1], -(p[:, 2] - Z_CG)], -1)


def _shadowed(p_struct, vhat_struct, step=0.02, n=120):
	"""True for points whose upstream ray (toward where the flow comes from) passes through the body"""
	out = np.zeros(len(p_struct), bool)
	for k in range(1, n):
		q = p_struct + vhat_struct * step * k
		out |= inside_body(q[:, 0], q[:, 1], q[:, 2])
	return out


def newtonian(alpha_deg, beta_deg=0.0, defl=None, rates=(0.0, 0.0, 0.0), V=1.0, which="all"):
	"""force and moment coefficients (Cp_max = 1) in body axes [CX, CY, CZ, Cl, Cm, Cn]. rates (p, q, r) in rad/s
	with airspeed V give the local flow change over the body (for the damping derivatives). which: 'all', 'body'
	or a surface name (that plate only)"""
	a, b = math.radians(alpha_deg), math.radians(beta_deg)
	vb = np.array([math.cos(a) * math.cos(b), math.sin(b), math.sin(a) * math.cos(b)])      # body motion, body axes
	vs = np.array([-vb[0], vb[1], -vb[2]])                                                  # same, structural axes
	P, N, A = [], [], []
	if which in ("all", "body"):
		P.append(BODY[0]), N.append(BODY[1]), A.append(BODY[2])
	plates = [s for s in surfaces(defl) if which in ("all", s[0])] if which != "body" else []
	for name, c in plates:
		cen, n, ar = _plate(c, [0, 0, 1])
		sub = np.array(c, float)
		# subdivide into 4 x 4 panels for the shadow test
		u = np.linspace(0, 1, 5)
		g = [[sub[0] + (sub[1] - sub[0]) * i + (sub[3] - sub[0]) * j + (sub[2] - sub[1] - sub[3] + sub[0]) * i * j
		      for j in u] for i in u]
		G = np.array(g)
		pc = ((G[:-1, :-1] + G[1:, :-1] + G[1:, 1:] + G[:-1, 1:]) / 4).reshape(-1, 3)
		for sgn in (1, -1):
			P.append(pc), N.append(np.tile(sgn * n, (len(pc), 1))), A.append(np.full(len(pc), ar / 16))
	P, N, A = np.concatenate(P), np.concatenate(N), np.concatenate(A)
	Pb, Nb = _to_body(P), np.stack([-N[:, 0], N[:, 1], -N[:, 2]], -1)
	w = np.array(rates) / V
	vloc = vb[None, :] + np.cross(w[None, :], Pb)              # body motion at each panel (per unit V)
	vmag = np.linalg.norm(vloc, axis=1)
	c = np.einsum("ij,ij->i", Nb, vloc) / vmag
	cp = np.where(c > 0, c * c, 0.0) * vmag ** 2
	if which != "body":
		nb = len(BODY[0]) if which == "all" else 0
		facing = (cp > 0) & (np.arange(len(cp)) >= nb)
		if facing.any():
			sh = np.zeros(len(cp), bool)
			sh[facing] = _shadowed(P[facing], vs)
			cp = np.where(sh, 0.0, cp)
	F = -(cp * A) @ Nb / S_REF
	M = -(cp * A) @ np.cross(Pb, Nb) / S_REF
	return np.array([F[0], F[1], F[2], M[0] / B_REF, M[1] / C_REF, M[2] / B_REF])


HYP_A = np.arange(0.0, 60.01, 2.5)
HYP_D = np.arange(-30.0, 30.01, 5.0)


def hypersonic_tables():
	"""the hypersonic database (Cp_max = 1): basic coefficients and sideslip, damping derivatives vs alpha; per-surface
	increments vs (alpha, deflection) for the right-hand surfaces and the rudder (the left mirror the right)"""
	cache = os.path.join(ROOT, "aircraft", "spaceplane", "hypersonic.npz")
	if os.path.exists(cache) and os.path.getmtime(cache) >= os.path.getmtime(__file__):
		return dict(np.load(cache))
	t = {}
	base = np.array([newtonian(a) for a in HYP_A])
	t["base"] = base
	t["beta"] = np.array([(newtonian(a, 2.0) - newtonian(a, -2.0)) / 4.0 for a in HYP_A])     # per degree
	V, e = 1000.0, 0.02
	dyn = []
	for a in HYP_A:
		dp = (newtonian(a, rates=(e, 0, 0), V=V) - newtonian(a, rates=(-e, 0, 0), V=V)) / (2 * e) * 2 * V / B_REF
		dq = (newtonian(a, rates=(0, e, 0), V=V) - newtonian(a, rates=(0, -e, 0), V=V)) / (2 * e) * 2 * V / C_REF
		dr = (newtonian(a, rates=(0, 0, e), V=V) - newtonian(a, rates=(0, 0, -e), V=V)) / (2 * e) * 2 * V / B_REF
		dyn.append([dq[4], dp[3], dr[3], dp[5], dr[5]])          # Cmq, Clp, Clr, Cnp, Cnr
	t["dyn"] = np.array(dyn)
	for key in ("wfr", "bfur", "bflr", "rud"):
		lo, hi = SURF_LIM[key]
		ds = HYP_D[(HYP_D >= lo) & (HYP_D <= hi)]
		which = {"wfr": "flap_r"}.get(key, key)
		z = np.array([newtonian(a, defl={key: 0.0}, which=which) for a in HYP_A])
		t[key + "_d"] = ds
		t[key] = np.array([[newtonian(a, defl={key: d}, which=which) - z[i] for d in ds] for i, a in enumerate(HYP_A)])
	os.makedirs(os.path.dirname(cache), exist_ok=True)
	np.savez(cache, **t)
	return t


def hyp_coeffs(alpha, beta, defl, tabs, mach=20.0, rates=(0, 0, 0), V=7000.0):
	"""hypersonic coefficients from the tables (what the JSBSim model evaluates), with Cp_max(Mach)"""
	ia = lambda arr: np.array([np.interp(alpha, HYP_A, arr[:, k]) for k in range(arr.shape[1])])
	c = ia(tabs["base"]) + ia(tabs["beta"]) * beta
	for key, side in (("wfr", "r"), ("wfl", "l"), ("bfur", "r"), ("bful", "l"), ("bflr", "r"), ("bfll", "l"), ("rud", "")):
		src = key[:-1] + "r" if side == "l" else key
		d = defl.get(key, 0.0)
		ds = tabs[src + "_d"]
		inc = np.array([[np.interp(d, ds, tabs[src][i, :, k]) for k in range(6)] for i in range(len(HYP_A))])
		v = np.array([np.interp(alpha, HYP_A, inc[:, k]) for k in range(6)])
		if side == "l":
			v = v * np.array([1, -1, 1, -1, 1, -1])
		c = c + v
	dyn = ia(tabs["dyn"])
	p, q, r = rates
	c[4] += dyn[0] * q * C_REF / (2 * V)
	c[3] += (dyn[1] * p + dyn[2] * r) * B_REF / (2 * V)
	c[5] += (dyn[3] * p + dyn[4] * r) * B_REF / (2 * V)
	c *= cp_max(mach)
	c[0] -= CF_HYP * WETTED / S_REF
	return c


# ------------------------------------------------------------------------------------------ subsonic: TM-4302
def _poly(P, a, powers=(0, 1, 2, 3, 4)):
	return np.array([a ** k for k in powers]) @ P


def sub_coeffs(alpha, beta, defl, rates=(0.0, 0.0, 0.0), V=100.0, gear=0.0, h_over_b=10.0):
	"""the TM-4302 model: body-axis [CX, CY, CZ, Cl, Cm, Cn]. alpha, beta [deg] (clamped to the data: alpha -10..30,
	|beta| <= 10); deflections [deg]; rates [rad/s]; V [m/s]; gear 0 (up) .. 1 (down); h/b of the reference point"""
	a = float(np.clip(alpha, -10.0, 30.0))
	b = float(np.clip(beta, -10.0, 10.0))
	ab = abs(b)
	cn, cm, ca = np.array([1, a, a ** 2, a ** 3, a ** 4, a ** 5, a ** 6, ab, b * b, ab ** 3, b ** 4, a * ab]) @ PO
	cy, cl = CY_B * b, CL_B * b
	cnn = _interp2(CN0_A, CN0_B, CN0, a, b)
	d = {k: 0.0 for k in SURF_LIM}
	d.update(defl)
	de, da = (d["wfl"] + d["wfr"]) / 2, (d["wfl"] - d["wfr"]) / 2
	fp, fn = (d["bfll"] + d["bflr"]) / 2, (d["bful"] + d["bfur"]) / 2
	ddf = (d["bful"] + d["bfll"] - d["bfur"] - d["bflr"]) / 2
	ap = max(a, 0.0)                                             # the M 0.08 data hold their alpha = 0 values below 0
	e = _poly(P_DE, a) * de
	cn, cm, ca = cn + e[0], cm + e[1], ca + e[2]
	x = _poly(P_DA, ap)
	cm, ca, cy, cnn, cl = cm + x[1] * abs(da), ca + x[2] * abs(da), cy + x[3] * da, cnn + x[4] * da, cl + x[5] * da
	x = _poly(P_FP, a, (0, 2, 4)) * fp
	cn, cm, ca = cn + x[0], cm + x[1], ca + x[2]
	x = _poly(P_FN, a) * fn
	cn, cm, ca = cn + x[0], cm + x[1], ca + x[2]
	x = _poly(P_DF, a)
	ca, cy, cnn, cl = ca + x[0] * abs(ddf), cy + x[1] * ddf, cnn + x[2] * ddf, cl + x[3] * ddf
	x = _poly(P_DR, ap)
	ca, cy, cnn, cl = ca + x[2] * abs(d["rud"]), cy + x[3] * d["rud"], cnn + x[4] * d["rud"], cl + x[5] * d["rud"]
	p, q, r = rates
	dyn = {k: np.interp(a, DYN_A, v) for k, v in DYN.items()}
	cm += dyn["Cmq"] * q * C_REF / (2 * V)
	cl += (dyn["Clp"] * p + dyn["Clr"] * r) * B_REF / (2 * V)
	cnn += (dyn["Cnp"] * p + dyn["Cnr"] * r) * B_REF / (2 * V)
	cx, cz = -ca, -cn
	g = gear * 98.0
	cx += _interp2(LG_A, LG_D, LG_CX, a, g)
	cm += _interp2(LG_A, LG_D, LG_CM, a, g)
	cz += _interp2(LG_A, LG_D, LG_CZ, a, g)
	hb = float(np.clip(h_over_b, GE_H[0], GE_H[-1]))
	cx += _interp2(GE_A, GE_H, GE_CX, a, hb)
	cm += _interp2(GE_A, GE_H, GE_CM, a, hb)
	cz += _interp2(GE_A, GE_H, GE_CZ, a, hb)
	return np.array([cx, cy, cz, cl, cm, cnn])


def _interp2(xs, ys, T, x, y):
	x = float(np.clip(x, xs[0], xs[-1]))
	y = float(np.clip(y, ys[0], ys[-1]))
	col = np.array([np.interp(x, xs, T[:, j]) for j in range(T.shape[1])])
	return float(np.interp(y, ys, col))


M_BLEND = (0.9, 3.0)


def blend(mach):
	"""weight of the hypersonic model: 0 below M 0.9, 1 above M 3, smoothstep in between (ASSUMED)"""
	t = min(1.0, max(0.0, (mach - M_BLEND[0]) / (M_BLEND[1] - M_BLEND[0])))
	return t * t * (3 - 2 * t)


def coeffs(alpha, beta, defl, mach, rates=(0, 0, 0), V=100.0, gear=0.0, h_over_b=10.0, tabs=None):
	w = blend(mach)
	c = np.zeros(6)
	if w < 1:
		c += (1 - w) * sub_coeffs(alpha, beta, defl, rates, V, gear, h_over_b)
	if w > 0:
		c += w * hyp_coeffs(alpha, beta, defl, tabs if tabs is not None else hypersonic_tables(), mach, rates, V)
	return c


# -------------------------------------------------------------------------------------------------- JSBSim model
SURF = ("wfl", "wfr", "bful", "bfur", "bfll", "bflr", "rud")
ACT = {"rate": 60.0, "lag": 40.0}          # actuators: rate limit [deg/s], first-order lag [rad/s] (ASSUMED)
GEAR = {"nose": (0.20, 0.0), "main": (0.62, 0.30), "z": -Z_BOT - 0.25,   # x / LENGTH, track; contact height [m]
        "k_main": 30000.0, "c_main": 1800.0, "k_nose": 12000.0, "c_nose": 700.0}


def _t1(var, xs, ys, fmt="%.6g"):
	rows = "\n".join("        %s  %s" % (fmt % x, fmt % y) for x, y in zip(xs, ys))
	return "<table> <independentVar>%s</independentVar> <tableData>\n%s\n        </tableData> </table>" % (var, rows)


def _t2(rvar, cvar, rs, cs, T, fmt="%.6g"):
	head = "            " + "  ".join(fmt % c for c in cs)
	rows = "\n".join("        %s  %s" % (fmt % r, "  ".join(fmt % v for v in T[i])) for i, r in enumerate(rs))
	return ('<table> <independentVar lookup="row">%s</independentVar> <independentVar lookup="column">%s</independentVar>'
	        ' <tableData>\n%s\n%s\n        </tableData> </table>' % (rvar, cvar, head, rows))


def _fn(name, body):
	return '    <function name="%s"> %s </function>' % (name, body)


def _sum(*xs):
	return "<sum> %s </sum>" % " ".join(xs)


def _prod(*xs):
	return "<product> %s </product>" % " ".join(xs)


def _p(n):
	return "<property>%s</property>" % n


def _v(x):
	return "<value>%.8g</value>" % x


def aero_xml():
	"""both aerodynamic models as JSBSim functions (tables generated from the same data sub_coeffs() and
	hyp_coeffs() use), blended by Mach. Per-model totals: sp/sub-c* and sp/hyp-c* (body axes)"""
	AL = np.arange(-10.0, 30.01, 1.0)
	ALP = np.maximum(AL, 0.0)
	AB = np.arange(0.0, 10.01, 1.0)
	al, be, ab = "aero/alpha-deg", "aero/beta-deg", "sp/abs-beta"
	f = []
	f.append(_fn("sp/abs-beta", "<abs> %s </abs>" % _p(be)))
	f.append(_fn("sp/de", _prod(_v(0.5), _sum(_p("fcs/wfl-pos-deg"), _p("fcs/wfr-pos-deg")))))
	f.append(_fn("sp/da", _prod(_v(0.5), "<difference> %s %s </difference>" % (_p("fcs/wfl-pos-deg"), _p("fcs/wfr-pos-deg")))))
	f.append(_fn("sp/fp", _prod(_v(0.5), _sum(_p("fcs/bfll-pos-deg"), _p("fcs/bflr-pos-deg")))))
	f.append(_fn("sp/fn", _prod(_v(0.5), _sum(_p("fcs/bful-pos-deg"), _p("fcs/bfur-pos-deg")))))
	f.append(_fn("sp/ddf", _prod(_v(0.5), "<difference> %s %s </difference>" % (_sum(_p("fcs/bful-pos-deg"), _p("fcs/bfll-pos-deg")),
	                                                                             _sum(_p("fcs/bfur-pos-deg"), _p("fcs/bflr-pos-deg"))))))
	for k in ("da", "ddf", "rud"):
		src = "fcs/rud-pos-deg" if k == "rud" else "sp/" + k
		f.append(_fn("sp/abs-" + k, "<abs> %s </abs>" % _p(src)))
	f.append(_fn("sp/h-b", "<quotient> %s %s </quotient>" % (_p("position/h-agl-ft"), _v(B_REF * M2FT))))
	f.append(_fn("sp/gear-deg", _prod(_v(98.0), _p("gear/gear-pos-norm"))))
	# subsonic basic
	basic = np.array([[np.array([1, a, a ** 2, a ** 3, a ** 4, a ** 5, a ** 6, b, b * b, b ** 3, b ** 4, a * b]) @ PO for b in AB] for a in AL])
	pol = lambda P, a, pw=(0, 1, 2, 3, 4): np.array([_poly(P, x, pw) for x in a])
	E, DA, FP, FN, DF, DR = pol(P_DE, AL), pol(P_DA, ALP), pol(P_FP, AL, (0, 2, 4)), pol(P_FN, AL), pol(P_DF, AL), pol(P_DR, ALP)
	t = lambda col: _t1(al, AL, col)
	ci2v, bi2v = _p("aero/ci2vel"), _p("aero/bi2vel")
	dyn = lambda k: _t1(al, DYN_A, DYN[k])
	ge = lambda T: _t2(al, "sp/h-b", GE_A, GE_H, T)
	lg = lambda T: _t2(al, "sp/gear-deg", LG_A, LG_D, T)
	f.append(_fn("sp/sub-ca", _sum(_t2(al, ab, AL, AB, basic[:, :, 2]), _prod(t(E[:, 2]), _p("sp/de")), _prod(t(DA[:, 2]), _p("sp/abs-da")),
	                               _prod(t(FP[:, 2]), _p("sp/fp")), _prod(t(FN[:, 2]), _p("sp/fn")), _prod(t(DF[:, 0]), _p("sp/abs-ddf")),
	                               _prod(t(DR[:, 2]), _p("sp/abs-rud")))))
	f.append(_fn("sp/sub-cn", _sum(_t2(al, ab, AL, AB, basic[:, :, 0]), _prod(t(E[:, 0]), _p("sp/de")),
	                               _prod(t(FP[:, 0]), _p("sp/fp")), _prod(t(FN[:, 0]), _p("sp/fn")))))
	f.append(_fn("sp/sub-cx", _sum(_prod(_v(-1), _p("sp/sub-ca")), lg(LG_CX), ge(GE_CX))))
	f.append(_fn("sp/sub-cz", _sum(_prod(_v(-1), _p("sp/sub-cn")), lg(LG_CZ), ge(GE_CZ))))
	f.append(_fn("sp/sub-cm", _sum(_t2(al, ab, AL, AB, basic[:, :, 1]), _prod(t(E[:, 1]), _p("sp/de")), _prod(t(DA[:, 1]), _p("sp/abs-da")),
	                               _prod(t(FP[:, 1]), _p("sp/fp")), _prod(t(FN[:, 1]), _p("sp/fn")),
	                               _prod(dyn("Cmq"), ci2v, _p("velocities/q-aero-rad_sec")), lg(LG_CM), ge(GE_CM))))
	bclip = _t1(be, [-10, 10], [-10, 10])
	f.append(_fn("sp/sub-cy", _sum(_prod(_v(CY_B), bclip), _prod(t(DA[:, 3]), _p("sp/da")), _prod(t(DF[:, 1]), _p("sp/ddf")),
	                               _prod(t(DR[:, 3]), _p("fcs/rud-pos-deg")))))
	f.append(_fn("sp/sub-cl", _sum(_prod(_v(CL_B), bclip), _prod(t(DA[:, 5]), _p("sp/da")), _prod(t(DF[:, 3]), _p("sp/ddf")),
	                               _prod(t(DR[:, 5]), _p("fcs/rud-pos-deg")),
	                               _prod(dyn("Clp"), bi2v, _p("velocities/p-aero-rad_sec")), _prod(dyn("Clr"), bi2v, _p("velocities/r-aero-rad_sec")))))
	f.append(_fn("sp/sub-cnn", _sum(_t2(al, be, CN0_A, CN0_B, CN0), _prod(t(DA[:, 4]), _p("sp/da")), _prod(t(DF[:, 2]), _p("sp/ddf")),
	                                _prod(t(DR[:, 4]), _p("fcs/rud-pos-deg")),
	                                _prod(dyn("Cnp"), bi2v, _p("velocities/p-aero-rad_sec")), _prod(dyn("Cnr"), bi2v, _p("velocities/r-aero-rad_sec")))))
	# hypersonic
	H = hypersonic_tables()
	th = lambda col: _t1(al, HYP_A, col)
	names = ("cx", "cy", "cz", "cl", "cm", "cnn")
	srcs = {"wfr": "wfr", "wfl": "wfr", "bfur": "bfur", "bful": "bfur", "bflr": "bflr", "bfll": "bflr", "rud": "rud"}
	mirror = np.array([1, -1, 1, -1, 1, -1])
	rates = {3: ((1, "p"), (2, "r")), 4: ((0, "q"),), 5: ((3, "p"), (4, "r"))}
	for k, n in enumerate(names):
		terms = [th(H["base"][:, k]), _prod(th(H["beta"][:, k]), _p(be))]
		for s in SURF:
			src = srcs[s]
			sg = mirror[k] if s != src else 1
			terms.append(_prod(_v(sg), _t2(al, "fcs/%s-pos-deg" % s, HYP_A, H[src + "_d"], H[src][:, :, k])))
		for j, r in rates.get(k, ()):
			terms.append(_prod(th(H["dyn"][:, j]), ci2v if r == "q" else bi2v, _p("velocities/%s-aero-rad_sec" % r)))
		body = _prod(_p("sp/cpmax"), _sum(*terms))
		if n == "cx":
			body = _sum(body, _v(-CF_HYP * WETTED / S_REF))
		f.append(_fn("sp/hyp-" + n, body))
	machs = [0.1, 0.5, 0.8, 0.9, 1.0, 1.2, 1.5, 2.0, 3.0, 4.0, 6.0, 10.0, 20.0, 30.0]
	f.insert(0, _fn("sp/cpmax", _t1("velocities/mach", machs, [cp_max(m) for m in machs])))
	mb = np.linspace(M_BLEND[0], M_BLEND[1], 15)
	f.insert(0, _fn("sp/w-hyp", _t1("velocities/mach", mb, [blend(m) for m in mb])))
	tot = lambda n: _sum(_prod(_sum(_v(1), _prod(_v(-1), _p("sp/w-hyp"))), _p("sp/sub-" + n)), _prod(_p("sp/w-hyp"), _p("sp/hyp-" + n)))
	qs = _p("aero/qbar-psf") + " " + _p("metrics/Sw-sqft")
	axes = []
	# dispersion factors (fcs_xml sets them to neutral): sp/rho-k scales the density, sp/k-cx and sp/k-cz the axial and
	# normal force, sp/dcm adds a pitching-moment coefficient (a CG or trim uncertainty)
	kx = {"X": " " + _p("sp/k-cx"), "Z": " " + _p("sp/k-cz")}
	for ax, n, ref in (("X", "cx", ""), ("Y", "cy", ""), ("Z", "cz", ""), ("ROLL", "cl", "metrics/bw-ft"),
	                   ("PITCH", "cm", "metrics/cbarw-ft"), ("YAW", "cnn", "metrics/bw-ft")):
		r = (" " + _p(ref)) if ref else ""
		c = _sum(tot(n), _p("sp/dcm")) if n == "cm" else tot(n)
		axes.append('    <axis name="%s"> <function name="sp/%s"> <product> %s %s%s%s %s </product> </function> </axis>'
		            % (ax, "f-" + n, qs, _p("sp/rho-k"), kx.get(ax, ""), r, c))
	return "  <aerodynamics>\n%s\n%s\n  </aerodynamics>\n" % ("\n".join(f), "\n".join(axes))


def fcs_xml():
	acts = []
	for s in SURF:
		lo, hi = SURF_LIM[s]
		acts.append('''      <actuator name="fcs/%s-act"> <input>fcs/%s-cmd-deg</input> <lag>%.1f</lag> <rate_limit>%.1f</rate_limit>
        <clipto> <min>%.1f</min> <max>%.1f</max> </clipto> <output>fcs/%s-pos-deg</output> </actuator>''' % (s, s, ACT["lag"], ACT["rate"], lo, hi, s))
	decl = "\n".join(['    <property value="0">fcs/%s-cmd-deg</property>' % s for s in SURF] +
	                 ['    <property value="1">sp/rho-k</property>', '    <property value="1">sp/k-cx</property>',
	                  '    <property value="1">sp/k-cz</property>', '    <property value="0">sp/dcm</property>'])
	return '''  <flight_control name="spaceplane">
%s
    <channel name="surfaces">
%s
    </channel>
    <channel name="gear">
      <kinematic name="fcs/gear-control"> <input>gear/gear-cmd-norm</input>
        <traverse> <setting> <position>0</position> <time>0</time> </setting> <setting> <position>1</position> <time>3</time> </setting> </traverse>
        <output>gear/gear-pos-norm</output> </kinematic>
      <pure_gain name="fcs/steer-pos-deg"> <input>fcs/steer-cmd-norm</input> <gain>10</gain> </pure_gain>
    </channel>
  </flight_control>
''' % (decl, "\n".join(acts))


def gear_xml():
	g = GEAR
	out = []
	for name, (xf, y), k, c, brake, steer in (("NOSE", g["nose"], g["k_nose"], g["c_nose"], "NONE", 10),
	                                          ("LEFT_MAIN", (g["main"][0], -g["main"][1]), g["k_main"], g["c_main"], "LEFT", 0),
	                                          ("RIGHT_MAIN", g["main"], g["k_main"], g["c_main"], "RIGHT", 0)):
		out.append('''    <contact type="BOGEY" name="%s">
      <location unit="M"> <x>%.4f</x> <y>%.4f</y> <z>%.4f</z> </location>
      <static_friction> 0.8 </static_friction> <dynamic_friction> 0.5 </dynamic_friction> <rolling_friction> 0.02 </rolling_friction>
      <spring_coeff unit="N/M"> %.0f </spring_coeff> <damping_coeff unit="N/M/SEC"> %.0f </damping_coeff>
      <max_steer unit="DEG"> %d </max_steer> <brake_group> %s </brake_group> <retractable>1</retractable>
    </contact>''' % (name, xf * LENGTH, y, g["z"], k, c, steer, brake))
	w, bot, top = section(np.array([0.05, 0.6, 1.0]))
	for name, x, z in (("NOSE_SKID", 0.05 * LENGTH, bot[0]), ("BELLY", 0.6 * LENGTH, bot[1]), ("TAIL", LENGTH, bot[2])):
		out.append('''    <contact type="STRUCTURE" name="%s">
      <location unit="M"> <x>%.4f</x> <y>0</y> <z>%.4f</z> </location>
      <static_friction> 0.8 </static_friction> <dynamic_friction> 0.5 </dynamic_friction>
      <spring_coeff unit="N/M"> 100000 </spring_coeff> <damping_coeff unit="N/M/SEC"> 10000 </damping_coeff>
    </contact>''' % (name, x, z))
	return "  <ground_reactions>\n%s\n  </ground_reactions>\n" % "\n".join(out)


def rcs_xml():
	"""the 12 reaction jets as external forces: the harness sets external_reactions/rcs_NAME/magnitude [lbf]"""
	xs = []
	for name, pos, f in RCS_JETS:
		d = (-f[0], f[1], -f[2])                  # structural -> body axes
		xs.append('''    <force name="rcs_%s" frame="BODY">
      <location unit="M"> <x>%.4f</x> <y>%.4f</y> <z>%.4f</z> </location>
      <direction> <x>%.4f</x> <y>%.4f</y> <z>%.4f</z> </direction>
    </force>''' % (name.replace("-", ""), pos[0], pos[1], pos[2], *d))
	return "  <external_reactions>\n%s\n  </external_reactions>\n" % "\n".join(xs)


def make_xml(path=os.path.join(ROOT, "aircraft", "spaceplane", "spaceplane.xml")):
	dry = MASS - OMS_PROP
	txt = '''<?xml version="1.0"?>
<!-- GENERATED by lv/spaceplane.py - edit that file, not this one.
  Step 10 spaceplane demonstrator: a 210 kg, 1.95 m lifting body with the HL-20's lines (scale 0.2265).
  Subsonic aerodynamics: NASA TM-4302; hypersonic: modified Newtonian on the surface mesh; blended M 0.9-3.
  Structural frame: x aft from the nose, y right, z up [m]. Aerodynamic reference point = CG = 54 %% of the length.
  Surfaces (command fcs/NAME-cmd-deg, position fcs/NAME-pos-deg; TED positive, rudder TEL): wfl, wfr (wing flaps on
  the fins), bful, bfur (upper body flaps, up only), bfll, bflr (lower body flaps, down only), rud. -->
<fdm_config name="spaceplane" version="2.0" release="ALPHA">
  <metrics>
    <wingarea unit="M2"> %.4f </wingarea>
    <wingspan unit="M"> %.4f </wingspan>
    <chord unit="M"> %.4f </chord>
    <location name="AERORP" unit="M"> <x>%.4f</x> <y>0</y> <z>%.4f</z> </location>
  </metrics>
  <mass_balance>
    <ixx unit="KG*M2"> %.2f </ixx>
    <iyy unit="KG*M2"> %.2f </iyy>
    <izz unit="KG*M2"> %.2f </izz>
    <emptywt unit="KG"> %.2f </emptywt>
    <location name="CG" unit="M"> <x>%.4f</x> <y>0</y> <z>%.4f</z> </location>
  </mass_balance>
%s  <propulsion>
    <engine file="kick_engine">
      <feed>0</feed> <feed>1</feed>
      <thruster file="kick_engine_nozzle">
        <location unit="M"> <x>%.4f</x> <y>0</y> <z>%.4f</z> </location>
        <orient unit="DEG"> <roll>0</roll> <pitch>0</pitch> <yaw>0</yaw> </orient>
      </thruster>
    </engine>
    <tank type="FUEL">
      <location unit="M"> <x>%.4f</x> <y>0</y> <z>%.4f</z> </location>
      <capacity unit="KG"> %.2f </capacity> <contents unit="KG"> %.2f </contents>
    </tank>
    <tank type="OXIDIZER">
      <location unit="M"> <x>%.4f</x> <y>0</y> <z>%.4f</z> </location>
      <capacity unit="KG"> %.2f </capacity> <contents unit="KG"> %.2f </contents>
    </tank>
  </propulsion>
%s%s%s</fdm_config>
''' % (S_REF, B_REF, C_REF, X_REF, Z_CG, I_SP[0], I_SP[1], I_SP[2], dry, X_CG, Z_CG, gear_xml(),
	       LENGTH, Z_CG, X_CG, Z_CG, OMS_PROP / 2, OMS_PROP / 2, X_CG, Z_CG, OMS_PROP / 2, OMS_PROP / 2,
	       fcs_xml(), aero_xml(), rcs_xml())
	os.makedirs(os.path.dirname(path), exist_ok=True)
	open(path, "w").write(txt)
	return path


# ---------------------------------------------------------------------------------------------- vehicle report
G0 = 9.80665


def isa(h):
	"""density [kg/m^3] and speed of sound [m/s], ISA, 0-20 km"""
	T = 288.15 - 0.0065 * min(h, 11000.0)
	p = 101325.0 * (T / 288.15) ** 5.2559 if h <= 11000 else 22632.0 * math.exp(-(h - 11000.0) / 6341.6)
	return p / (287.053 * T), math.sqrt(1.4 * 287.053 * T)


def eom(x, u, h0, mass=MASS, tabs=None):
	"""flat-earth rigid-body equations (body axes) for the linear analysis: x = [u v w p q r phi theta psi h],
	controls u = (wfl, wfr, bful, bfur, bfll, bflr, rud) [deg]"""
	ub, vb, wb, p, q, r, ph, th, ps, h = x
	V = math.sqrt(ub * ub + vb * vb + wb * wb)
	a, b = math.degrees(math.atan2(wb, ub)), math.degrees(math.asin(vb / V))
	rho, sos = isa(h)
	c = coeffs(a, b, dict(zip(SURF, u)), V / sos, (p, q, r), V, tabs=tabs)
	qS = 0.5 * rho * V * V * S_REF
	F = qS * c[:3]
	Mo = qS * np.array([B_REF * c[3], C_REF * c[4], B_REF * c[5]])
	Ix, Iy, Iz = I_SP
	g = G0
	du = F[0] / mass - g * math.sin(th) - q * wb + r * vb
	dv = F[1] / mass + g * math.cos(th) * math.sin(ph) - r * ub + p * wb
	dw = F[2] / mass + g * math.cos(th) * math.cos(ph) - p * vb + q * ub
	dp = (Mo[0] - (Iz - Iy) * q * r) / Ix
	dq = (Mo[1] - (Ix - Iz) * p * r) / Iy
	dr = (Mo[2] - (Iy - Ix) * p * q) / Iz
	dph = p + (q * math.sin(ph) + r * math.cos(ph)) * math.tan(th)
	dth = q * math.cos(ph) - r * math.sin(ph)
	dps = (q * math.sin(ph) + r * math.cos(ph)) / math.cos(th)
	dh = ub * math.sin(th) - vb * math.sin(ph) * math.cos(th) - wb * math.cos(ph) * math.cos(th)
	return np.array([du, dv, dw, dp, dq, dr, dph, dth, dps, dh])


def trim_glide(V, h, gear=0.0, speedbrake=0.0, mass=MASS):
	"""steady straight glide at airspeed V [m/s], altitude h: returns alpha, elevon (symmetric wing flaps), flight-path
	angle [deg], L/D. speedbrake: the upper and lower body flaps opened together by this many degrees"""
	from scipy.optimize import fsolve
	rho, sos = isa(h)
	qS = 0.5 * rho * V * V * S_REF
	hb = 10.0

	def res(z):
		a, de, gam = z
		d = {"wfl": de, "wfr": de, "bfll": speedbrake, "bflr": speedbrake, "bful": -speedbrake, "bfur": -speedbrake}
		c = coeffs(a, 0.0, d, V / sos, (0, 0, 0), V, gear, hb)
		ar = math.radians(a)
		L = qS * (-c[2] * math.cos(ar) + c[0] * math.sin(ar))
		D = qS * (-c[0] * math.cos(ar) - c[2] * math.sin(ar))
		W = mass * G0
		g = math.radians(gam)
		return [L - W * math.cos(g), D + W * math.sin(g), c[4] * 50]
	z, info, ok, msg = fsolve(res, [10.0, 0.0, -18.0], full_output=True)
	a, de, gam = z
	return a, de, gam, -1.0 / math.tan(math.radians(gam)), ok == 1


def modes(V, h):
	"""linear modes about the trimmed glide: eigenvalues of the longitudinal and lateral-directional subsystems"""
	a, de, gam, _, _ = trim_glide(V, h)
	ar, th = math.radians(a), math.radians(a + gam)
	x0 = np.array([V * math.cos(ar), 0, V * math.sin(ar), 0, 0, 0, 0, th, 0, h])
	u0 = np.array([de, de, 0, 0, 0, 0, 0])
	J = np.zeros((10, 10))
	for k in range(10):
		e = np.zeros(10)
		e[k] = 1e-3 if k < 3 or k == 9 else 1e-5
		J[:, k] = (eom(x0 + e, u0, h) - eom(x0 - e, u0, h)) / (2 * e[k])
	lon, lat = [0, 2, 4, 7], [1, 3, 5, 6]
	return a, de, gam, np.linalg.eigvals(J[np.ix_(lon, lon)]), np.linalg.eigvals(J[np.ix_(lat, lat)])


def _describe(ev):
	out = []
	for z in sorted(ev, key=lambda z: -abs(z)):
		if z.imag < -1e-9:
			continue
		if abs(z.imag) > 1e-9:
			wn = abs(z)
			out.append("%.2f Hz, damping %.2f" % (z.imag / (2 * math.pi), -z.real / wn))
		else:
			out.append(("time constant %.2f s" % (-1 / z.real)) if z.real < 0 else ("DIVERGENT, doubling %.1f s" % (math.log(2) / z.real)))
	return out


NOSE_R, LE_R, LE_SWEEP = 0.10, 0.015, 50.0   # nose-cap and fin leading-edge radii [m], leading-edge sweep [deg] (ASSUMED)


def entry_environment(alpha=30.0, mass=None, speeds=None, emissivity=0.85):
	"""A first look at the entry environment before the entry is flown: an equilibrium glide (lift + centrifugal = weight)
	at a fixed angle of attack in an exponential atmosphere, and on it the Sutton-Graves stagnation heat flux at the nose
	cap, a swept-cylinder estimate at the fin leading edges, ~15 % of the nose value on the windward belly, and the
	radiative-equilibrium temperature each would reach. Rows: V [m/s], h [m], qbar [Pa], Mach, q_nose, q_le, q_belly
	[W/m^2], T_nose, T_le, T_belly [K]. Good to ~30 %, enough to choose materials and see where the avionics can live."""
	tabs = hypersonic_tables()
	m = mass if mass is not None else MASS - OMS_PROP + 3.0
	a = math.radians(alpha)
	c = hyp_coeffs(alpha, 0.0, {}, tabs)
	cl = -c[2] * math.cos(a) + c[0] * math.sin(a)
	g, mu, r = 9.81, 3.986e14, 6.371e6 + 80e3
	sig = 5.670e-8
	rows = []
	for v in (speeds if speeds is not None else np.linspace(7600.0, 800.0, 69)):
		rho = 2 * m * g * max(1 - v * v / (mu / r), 1e-3) / (cl * S_REF * v * v)
		h = -7200.0 * math.log(rho / 1.225)
		qn = 1.7415e-4 * math.sqrt(rho / NOSE_R) * v ** 3
		qle = 1.7415e-4 * math.sqrt(rho / LE_R) * v ** 3 * math.cos(math.radians(LE_SWEEP)) ** 1.2 / math.sqrt(2.0)
		qbe = 0.15 * qn
		t = lambda q: (q / (emissivity * sig)) ** 0.25
		sos = 295.0                               # speed of sound, ~295 m/s from 30 to 90 km
		rows.append((v, h, 0.5 * rho * v * v, v / sos, qn, qle, qbe, t(qn), t(qle), t(qbe)))
	return np.array(rows)


def report():
	print("Spaceplane demonstrator: %.2f m long, scale %.4f of the HL-20; S_ref %.3f m^2, b %.3f m, wetted (body) %.2f m^2"
	      % (LENGTH, SCALE, S_REF, B_REF, WETTED))
	print("mass budget:")
	for n, m in MASS_BUDGET:
		print("  %6.1f kg  %s" % (m, n))
	print("  %6.1f kg  TOTAL (the launcher's 150 kg payload + 60 kg kick stage)" % MASS)
	dv = 320 * G0 * math.log(MASS / (MASS - OMS_PROP))
	print("orbital engine: %.1f kg propellant at Isp 320 s = %.0f m/s" % (OMS_PROP, dv))
	print("wing loading %.0f kg/m^2" % (MASS / S_REF))
	print("glide (sea level, gear up):")
	best = None
	for V in (60, 65, 70, 75, 80, 90, 100, 110, 120, 140, 160):
		a, de, gam, ld, ok = trim_glide(V, 0.0)
		print("  V %3d m/s: alpha %5.1f deg, elevon %5.1f deg, glide angle %5.1f deg, L/D %.2f%s" % (V, a, de, gam, ld, "" if ok else "  (no trim)"))
		if ok and (best is None or ld > best[1]):
			best = (V, ld)
	print("  best glide: L/D %.2f at %d m/s" % (best[1], best[0]))
	for sb in (0, 20, 30):
		a, de, gam, ld, ok = trim_glide(110, 3000.0, speedbrake=sb)
		print("  speedbrake %d deg at 110 m/s, 3 km: glide angle %.1f deg, L/D %.2f, elevon %.1f" % (sb, gam, ld, de))
	for a in (8.0, 12.0, 16.0):
		c0, c1 = sub_coeffs(a - 0.5, 0, {}), sub_coeffs(a + 0.5, 0, {})
		ar = math.radians(a)
		cl = lambda c: -c[2] * math.cos(ar) + c[0] * math.sin(ar)
		cma, cla = c1[4] - c0[4], cl(c1) - cl(c0)
		bb = sub_coeffs(a, 1.0, {})
		print("  subsonic alpha %4.1f: Cm_alpha %.4f/deg, CL_alpha %.4f/deg, static margin %.1f %% of length; Cn_beta %.4f, Cl_beta %.4f /deg"
		      % (a, cma, cla, -100 * cma / cla, bb[5], bb[3]))
	for V, h in ((80, 1000.0), (110, 3000.0), (150, 8000.0)):
		a, de, gam, lo, la = modes(V, h)
		print("  modes at %d m/s, %.0f km (alpha %.1f): longitudinal %s; lateral %s" % (V, h / 1e3, a, "; ".join(_describe(lo)), "; ".join(_describe(la))))
	tabs = hypersonic_tables()
	print("hypersonic (Newtonian, M 20), surfaces neutral:")
	for a in (15, 20, 25, 30, 35, 40, 45):
		c = hyp_coeffs(a, 0, {}, tabs)
		ar = math.radians(a)
		L, D = -c[2] * math.cos(ar) + c[0] * math.sin(ar), -c[0] * math.cos(ar) - c[2] * math.sin(ar)
		cb = hyp_coeffs(a, 1.0, {}, tabs)
		print("  alpha %2d: CL %.3f CD %.3f L/D %.2f Cm %+.4f Cn_beta %+.5f Cl_beta %+.5f" % (a, L, D, L / D, c[4], cb[5], cb[3]))
	for key, d in (("bflr", 10), ("bflr", 20), ("bfur", -20), ("wfr", 10), ("wfr", -10), ("rud", 10)):
		for a in (20, 30, 40):
			inc = hyp_coeffs(a, 0, {key: d}, tabs) - hyp_coeffs(a, 0, {}, tabs)
			print("  %s %+d deg at alpha %d: dCm %+.4f dCl %+.4f dCn %+.4f" % (key, d, a, inc[4], inc[3], inc[5]))


if __name__ == "__main__":
	print(make_xml())
	report()
