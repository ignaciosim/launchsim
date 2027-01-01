#!/usr/bin/env python3
"""Step 3 of the waverider's mechanical design (chapter 27.12): the skid landing gear as parts.

Three skids (27.7, 27.10): two mains at x 2.40 m, shoes at |y| 0.30 m, and a nose skid at x 1.30 m that holds the
vehicle 4 deg nose-up on the ground. Each leg is:

  - a trunnion fitting on a frame, the pivot the leg swings about;
  - a shock strut (an oleo: an aluminium cylinder and a steel piston);
  - a shoe on a pitch pin at the strut's foot: a titanium body with a replaceable nickel-alloy wear strip, its toe
    turned up;
  - a lock strut: a telescoping gas spring from the structure to the strut. It pushes the leg down when the uplock
    lets go and locks at full stroke (the downlock). There is no retraction actuator: the gear deploys once per
    flight, at the end, and is reset on the ground, as on the Shuttle;
  - an uplock hook holding the leg stowed, released by a solenoid with a pyrotechnic backup;
  - a door: a piece of the lower surface, skin and tiles, hinged at one edge.

The mains stow forward, flat on the sloping floor, turning about a single SKEWED hinge axis: the rotation that takes
the canted, deployed strut onto the floor line in one move. The nose strut stows forward too, and shrinks 0.18 m as it
folds (the oleo is pulled shut by a shrink link) to fit its bay ahead of the pivot.

Frame: the structural frame of lv/wr_vehicle.py, x aft from the nose, y right, z up [m]. CadQuery works in mm.

  PYTHONPATH=.cadlib python3 lv/wr_gear.py      # parts, masses, fit checks, cad/wr_gear_*.step, docs/wr_gear_*.png
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, ".cadlib"))
import cadquery as cq  # noqa: E402
import wr_cad as C  # noqa: E402
import wr_layout as Lm  # noqa: E402
import wr_vehicle as V  # noqa: E402

MM = 1000.0
DOCS = os.path.join(ROOT, "docs")
# materials: density [kg/m^3], colour for the renders
MAT = {
	"Ti-6Al-4V": (4430.0, (0.62, 0.64, 0.70)),
	"7075-T7351 aluminium": (2810.0, (0.78, 0.80, 0.84)),
	"300M steel, chromed": (7830.0, (0.45, 0.47, 0.52)),
	"Inconel 718": (8190.0, (0.55, 0.42, 0.32)),
	"CFRP": (1600.0, (0.22, 0.22, 0.24)),
	"door (CFRP skin + tiles)": (420.0, (0.15, 0.15, 0.17)),
	"17-4PH steel": (7780.0, (0.40, 0.42, 0.46)),
}
T_LOWER = 0.040 + 0.012          # tiles + skin on the lower surface (27.6) [m]
X_CASTING = 0.864                # the tungsten casting fills the nose to here (27.8): nothing of the gear ahead of it
# machined fittings are pocketed, not solid blocks: the fraction of their envelope that is metal (ASSUMED, typical of
# machined aerospace fittings)
FILL = {"trunnion fitting": 0.40, "lock strut anchor fitting": 0.40, "pitch pin clevis": 0.50,
        "uplock (hook, solenoid, pyro release)": 0.55}
DOOR_HARDWARE = 0.12             # door hinges, latch and seal per door [kg] (ASSUMED); the door panel itself is lower
                                 # surface, already in the structure and tile masses (23.4)
# limit loads (ASSUMED): touchdown at up to 2 m/s sink (about 3x the flown 0.7 m/s), load factor 3, one main skid taking
# half of it (a touchdown on one skid); the nose skid's slap-down (27.10) at 2.5 kN; friction 0.3 aft; sideways 0.3 of
# the vertical. Ultimate = 1.5 x limit
N_LIMIT = {"main": 0.5 * 3.0, "nose": None}
F_NOSE = 2500.0
UF = 1.5


# ------------------------------------------------------------------------------------------------ geometry helpers
def unit(v):
	v = np.asarray(v, float)
	return v / np.linalg.norm(v)


def rot(axis, ang):
	"""rotation matrix about a unit axis (Rodrigues)"""
	k = unit(axis)
	K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
	return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def axis_angle(R):
	ang = math.acos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
	if ang < 1e-9:
		return np.array([1.0, 0.0, 0.0]), 0.0
	if abs(ang - math.pi) < 1e-6:
		w, v = np.linalg.eigh(0.5 * (R + R.T) + 0.0)
		return v[:, np.argmax(w)], ang
	return unit([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]), ang


def frame_from(xdir, zhint):
	"""a rotation matrix whose columns are local x (xdir), y, z (as close to zhint as possible)"""
	x = unit(xdir)
	z = unit(np.asarray(zhint, float) - np.dot(zhint, x) * x)
	return np.column_stack([x, np.cross(z, x), z])


def place(solid, R, t):
	"""a solid built in its local frame (mm), rotated by R and moved to t [m]"""
	from OCP.gp import gp_Trsf
	from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
	R = np.asarray(R, float)
	tr = gp_Trsf()
	tr.SetValues(*[float(v) for v in (R[0, 0], R[0, 1], R[0, 2], t[0] * MM, R[1, 0], R[1, 1], R[1, 2], t[1] * MM,
	                                  R[2, 0], R[2, 1], R[2, 2], t[2] * MM)])
	return cq.Shape.cast(BRepBuilderAPI_Transform(solid.wrapped, tr, True).Shape())


def tube(p0, p1, d, wall=None):
	"""a cylinder (hollow if wall) from p0 to p1 [m], outside diameter d [m]"""
	p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
	ax = p1 - p0
	L = np.linalg.norm(ax)
	s = cq.Solid.makeCylinder(0.5 * d * MM, L * MM, cq.Vector(*(p0 * MM)), cq.Vector(*unit(ax)))
	if wall:
		s = s.cut(cq.Solid.makeCylinder((0.5 * d - wall) * MM, L * MM, cq.Vector(*(p0 * MM)), cq.Vector(*unit(ax))))
	return s


def block(size, R, c):
	"""a box of size (lx, ly, lz) [m] centred at c, axes R"""
	lx, ly, lz = (s * MM for s in size)
	b = cq.Solid.makeBox(lx, ly, lz, pnt=cq.Vector(-lx / 2, -ly / 2, -lz / 2))
	return place(b, R, c)


def shoe_solid(length, width, t_body, t_wear, toe_r):
	"""the shoe in its local frame (x forward along the shoe... here +x = aft, toe at -x), bottom of the wear strip at
	z = 0: returns (body, wear strip) in mm"""
	L, W, tb, tw, r = (v * MM for v in (length, width, t_body, t_wear, toe_r))
	wear = cq.Workplane("XY").box(L - r, W, tw, centered=(False, True, False)).translate((-L / 2 + r, 0, 0)).val()
	# the body: a flat plate with the toe turned up as a quarter-round
	prof = (cq.Workplane("XZ").moveTo(-L / 2 + r, tw).lineTo(L / 2, tw).lineTo(L / 2, tw + tb).lineTo(-L / 2 + r, tw + tb)
	        .threePointArc((-L / 2 + r - 0.7071 * r * 0.55, tw + tb + r * 0.45 - 0.7071 * r * 0.2), (-L / 2 + 0.15 * r, tw + tb + r * 0.75))
	        .lineTo(-L / 2, tw + tb + r * 0.62).threePointArc((-L / 2 + r - 0.7071 * r, tw + r - 0.7071 * r), (-L / 2 + r, tw)).close())
	body = prof.extrude(W / 2, both=True).val()
	return body, wear


# ------------------------------------------------------------------------------------------------ the legs
def floor_z(x, y):
	g = Lm._grid()
	i = int(round((x - g["xs"][0]) / 0.01))
	j = int(round((y - Lm.GY[0]) / 0.002))
	return float(g["ZL"][i, j])


def oml_z(x, y):
	ys, zs = C.lower_zy(x)
	return float(np.interp(y, ys, zs))


class Leg:
	"""one leg's design: geometry (deployed and stowed), parts, masses"""

	def __init__(self, name, contact, pivot_xy, bay_x0, shoe=(0.30, 0.060, 0.010, 0.003, 0.035), strut=(0.045, 0.0025, 0.032, 0.003),
	             shrink=0.0, lock_at=0.12, lock_anchor_x=None, door_w=0.07, hinge_side=+1):
		self.name = name
		self.contact = np.asarray(contact, float)
		self.shoe = shoe
		self.strut = strut
		self.shrink = shrink
		xp, yp = pivot_xy
		self.bay_x0 = bay_x0
		# the stowed leg lies on the bay floor: shoe on the door, strut axis above it
		h_axis = shoe[2] + shoe[3] + 0.5 * strut[0] + 0.004
		self.h_axis = h_axis
		self.pivot = np.array([xp, yp, floor_z(xp, yp) + h_axis])
		# the pitch pin sits over the shoe's centre: a shoe free to pitch carries its load straight down under the pin,
		# so the pin's x is the contact point of lv/wr_vehicle.py
		self.pin_x = 0.0
		self.foot = self.contact + np.array([self.pin_x, 0.0, shoe[2] + shoe[3] + 0.012])
		self.L = float(np.linalg.norm(self.foot - self.pivot))
		self.d_dep = unit(self.foot - self.pivot)
		xs = bay_x0 + 0.02
		self.d_sto = unit(np.array([xs, yp, floor_z(xs, yp) + h_axis]) - self.pivot)
		n = np.cross(self.d_dep, self.d_sto)
		self.axis = unit(n)                                  # the skewed hinge axis
		self.angle = math.acos(np.clip(np.dot(self.d_dep, self.d_sto), -1, 1))
		self.lock_at = lock_at
		ax_ = lock_anchor_x if lock_anchor_x is not None else bay_x0 + 0.03
		self.anchor = np.array([ax_, yp, floor_z(ax_, yp) + h_axis + 0.010])
		self.door_w = door_w
		self.hinge_side = hinge_side

	# pose: s = 0 deployed, 1 stowed
	def strut_dir(self, s):
		return rot(self.axis, s * self.angle) @ self.d_dep

	def parts(self, s=0.0):
		"""list of (name, solid, material)"""
		D1, w1, D2, w2 = self.strut
		d = self.strut_dir(s)
		L = self.L - self.shrink * s
		P = self.pivot
		out = []
		R0 = frame_from(d, (0, 0, 1) if abs(d[2]) < 0.9 else (1, 0, 0))
		# trunnion fitting (on the frame) and the pivot pin
		out.append(("trunnion fitting", block((0.05, 0.07, 0.03), np.eye(3), P + np.array([0.0, 0.0, 0.004])), "Ti-6Al-4V"))
		out.append(("pivot pin", tube(P - 0.035 * self.axis, P + 0.035 * self.axis, 0.014), "17-4PH steel"))
		# shock strut: cylinder from the pivot, piston to the foot
		l_cyl = 0.58 * self.L
		out.append(("shock strut cylinder", tube(P + 0.012 * d, P + l_cyl * d, D1, w1), "7075-T7351 aluminium"))
		out.append(("shock strut piston", tube(P + (l_cyl - 0.06 - self.shrink * s) * d, P + L * d, D2, w2), "300M steel, chromed"))
		foot = P + L * d
		# the shoe: along the vehicle's x when deployed; stowed it lies flat under the strut, along it
		sl, sw, tb, tw, tr = self.shoe
		body, wear = shoe_solid(sl, sw, tb, tw, tr)
		Rt = frame_from(-self.strut_dir(1.0), (0, 0, 1))          # stowed: along the strut, toe forward, flat side down
		ax_t, an_t = axis_angle(Rt)
		Rs = rot(ax_t, s * an_t) if an_t > 1e-9 else np.eye(3)
		below = foot - Rs @ np.array([self.pin_x, 0.0, tb + tw + 0.012])
		out.append(("shoe body", place(body, Rs, below), "Ti-6Al-4V"))
		out.append(("shoe wear strip", place(wear, Rs, below), "Inconel 718"))
		out.append(("pitch pin clevis", block((0.04, D2 + 0.012, 0.024), Rs, foot - Rs @ np.array([0, 0, 0.006])), "Ti-6Al-4V"))
		out.append(("pitch pin", tube(foot - 0.5 * (D2 + 0.016) * (Rs @ np.array([0, 1.0, 0])), foot + 0.5 * (D2 + 0.016) * (Rs @ np.array([0, 1.0, 0])), 0.010), "17-4PH steel"))
		# lock strut (telescoping gas spring): anchor to a collar on the cylinder
		S = P + self.lock_at * d
		a = self.anchor
		ls = np.linalg.norm(S - a)
		out.append(("lock strut collar", tube(S - 0.015 * d, S + 0.015 * d, D1 + 0.010, 0.005), "Ti-6Al-4V"))
		out.append(("lock strut outer tube", tube(a, a + 0.55 * ls * unit(S - a), 0.022, 0.0015), "Ti-6Al-4V"))
		out.append(("lock strut inner tube", tube(a + 0.40 * ls * unit(S - a), S, 0.016, 0.0015), "Ti-6Al-4V"))
		out.append(("lock strut anchor fitting", block((0.03, 0.04, 0.02), np.eye(3), a), "Ti-6Al-4V"))
		# uplock hook at the forward end of the bay
		up = np.array([self.bay_x0 + 0.015, self.pivot[1], floor_z(self.bay_x0 + 0.02, self.pivot[1]) + self.h_axis])
		out.append(("uplock (hook, solenoid, pyro release)", block((0.025, 0.04, 0.035), np.eye(3), up), "7075-T7351 aluminium"))
		return out

	def door(self, s=0.0):
		"""the door: the lower surface over the bay (skin + tiles), hinged on one edge; open when s = 0 (deployed)"""
		x0, x1 = self.bay_x0 - 0.005, self.pivot[0] + 0.03
		yc, w = self.pivot[1], self.door_w
		xm = 0.5 * (x0 + x1)
		zt = oml_z(xm, yc)                                        # the outer surface
		slope = math.atan2(oml_z(x1, yc) - oml_z(x0, yc), x1 - x0)
		Rd = rot((0, 1, 0), -slope)
		c = np.array([xm, yc, zt + 0.5 * T_LOWER])
		solid = block((x1 - x0, w, T_LOWER), Rd, c)
		open_ = 1.0 if s < 1.0 else 0.0                          # open while the leg moves, shut only when stowed
		if open_ > 0:
			hinge = c + Rd @ np.array([0.0, self.hinge_side * 0.5 * w, -0.5 * T_LOWER])
			hax = Rd @ np.array([1.0, 0.0, 0.0])
			Rh = rot(hax, -self.hinge_side * open_ * math.radians(95))
			solid = place(solid, Rh, hinge - Rh @ hinge)
		return ("door (skin + tiles)", solid, "door (CFRP skin + tiles)")


def legs():
	xm, ym, _ = V.GEAR["main"]
	xn, _, _ = V.GEAR["nose"]
	mains = [Leg("main skid (%s)" % side, (xm, sg * ym, V.GEAR["main"][2]), (2.37, sg * 0.19), 1.975, hinge_side=sg, door_w=0.08)
	         for side, sg in (("right", 1), ("left", -1))]
	nose = Leg("nose skid", V.GEAR["nose"], (1.32, 0.0), 0.870, shoe=(0.20, 0.050, 0.008, 0.003, 0.028),
	           strut=(0.040, 0.0025, 0.028, 0.0025), shrink=0.18, lock_at=0.12, door_w=0.06, hinge_side=-1)
	return mains + [nose]


# ------------------------------------------------------------------------------------------------ checks
def mass_table(lg):
	rows = []
	for name, solid, mat in lg.parts(0.0):
		v = solid.Volume() / 1e9 * FILL.get(name, 1.0)
		rows.append((name, mat, v, v * MAT[mat][0]))
	rows.append(("door hinges, latch, seal", "(ASSUMED)", 0.0, DOOR_HARDWARE))
	return rows


def loads(lg, W):
	"""limit loads: the foot force, the lock strut's force, the pivot pin's, and the strut's bending at the collar"""
	if lg.name.startswith("main"):
		Nv = N_LIMIT["main"] * W
	else:
		Nv = F_NOSE
	sg = 1.0 if lg.pivot[1] >= 0 else -1.0
	cases = {"vertical + friction": np.array([0.3 * Nv, 0.0, Nv]),           # friction pushes the foot aft (+x)
	         "vertical + friction + side": np.array([0.3 * Nv, -sg * 0.3 * Nv, Nv])}
	out = {}
	P, foot, a = lg.pivot, lg.foot, lg.axis
	S = P + lg.lock_at * lg.d_dep
	u = unit(lg.anchor - S)
	for k, F in cases.items():
		Ma = np.dot(np.cross(foot - P, F), a)
		arm = np.dot(np.cross(S - P, u), a)
		f = -Ma / arm                                             # + tension
		pin = np.linalg.norm(F + f * u)
		Fp = F - np.dot(F, lg.d_dep) * lg.d_dep
		Mb = np.linalg.norm(Fp) * (lg.L - lg.lock_at)
		out[k] = (np.linalg.norm(F), f, pin, Mb, np.dot(F, -lg.d_dep))
	return out


def stresses(lg, case):
	"""ultimate stresses [MPa] in the cylinder (bending + axial) and the lock strut's inner tube (axial), pin shear"""
	F, f, pin, Mb, ax = case
	D1, w1, D2, w2 = lg.strut
	d1 = D1 - 2 * w1
	Wb = math.pi * (D1 ** 4 - d1 ** 4) / (32 * D1)
	A1 = math.pi / 4 * (D1 ** 2 - d1 ** 2)
	s_cyl = UF * (Mb / Wb + abs(ax) / A1) / 1e6
	A_ls = math.pi / 4 * (0.016 ** 2 - 0.013 ** 2)
	s_ls = UF * abs(f) / A_ls / 1e6
	tau_pin = UF * pin / (2 * math.pi / 4 * 0.014 ** 2) / 1e6              # double shear
	return s_cyl, s_ls, tau_pin


def points_of(solid, tol=0.6):
	P, _ = C.tessellate(solid, tol)
	return P


def units():
	p = os.path.join(ROOT, "results", "waverider", "layout4p.json")
	if not os.path.exists(p):
		return []
	return [u for u in json.load(open(p)) if u["group"] not in ("nose gear", "main gear")]


def inside_unit(P, u, pad=0.002):
	c = np.asarray(u["at"], float)
	if u["shape"] == "box":
		h = 0.5 * np.asarray(u["size"], float) + pad
		return (np.abs(P - c) <= h).all(1)
	if u["shape"] == "sphere":
		return np.linalg.norm(P - c, axis=1) <= 0.5 * u["size"] + pad
	d, ln = u["size"]
	r, half = 0.5 * d, 0.5 * ln - 0.5 * d
	x = np.clip(P[:, 0] - c[0], -half, half)
	q = P - c - np.stack([x, np.zeros_like(x), np.zeros_like(x)], 1)
	return np.linalg.norm(q, axis=1) <= r + pad


def fit_check(lg, s=1.0):
	"""stowed: every part inside the IML and clear of the units. Returns (min clearance [m], clashes)"""
	worst, clashes = 1.0, set()
	us = units()
	for name, solid, mat in lg.parts(s):
		P = points_of(solid)
		cl = Lm.clearance(P)
		worst = min(worst, float(cl.min()))
		if (P[:, 0] < X_CASTING).any():
			clashes.add("%s / tungsten casting (reaches x %.3f m)" % (name, P[:, 0].min()))
		for u in us:
			if inside_unit(P, u).any():
				clashes.add("%s / %s" % (name, u["name"]))
	return worst, sorted(clashes)


def sweep_check(lg, n=10):
	"""the fold path: clashes with the units at intermediate poses"""
	out = set()
	us = units()
	for s in np.linspace(0.0, 1.0, n + 1)[1:-1]:
		for name, solid, mat in lg.parts(s):
			P = points_of(solid, 1.0)
			P = P[Lm.clearance(P) > -0.5]                      # (outside the body nothing can clash)
			for u in us:
				if inside_unit(P, u).any():
					out.add("%s / %s (at %.0f %% of the fold)" % (name, u["name"], 100 * s))
	return sorted(out)


# ------------------------------------------------------------------------------------------------ figures
def mesh_parts(part_list, opacity=1.0):
	out = []
	for name, solid, mat in part_list:
		P, T = C.tessellate(solid, 0.3)
		out.append((P, T, MAT[mat][1], opacity))
	return out


def unit_meshes(col=(0.85, 0.86, 0.88)):
	return [(*Lm.unit_mesh(u), col, 1.0) for u in units()]


def render_all(LG):
	import cad_render as R
	lines = Lm.oml_lines()
	dep = [p for lg in LG for p in lg.parts(0.0) + [lg.door(0.0)]]
	sto = [p for lg in LG for p in lg.parts(1.0) + [lg.door(1.0)]]
	M = mesh_parts(dep)
	views = [(((-1.0, -1.2, -0.55), (0, 0, 1)), "from the front left, below", False),
	         ("side", "from the left side", True),
	         (((-1.0, 0.0, 0.0), (0, 0, 1)), "from the front", True),
	         (((0.3, -1.0, -1.2), (0, 0, 1)), "from below, left", False)]
	imgs = [R.crop(R.render_view(M, v, lines=lines, parallel=p)) for v, _, p in views]
	R.sheet(imgs, [t for _, t, _ in views], os.path.join(DOCS, "wr_gear_deployed.png"),
	        suptitle="The skid gear deployed: two main skids at x 2.40 m, a nose skid at x 1.30 m, doors open")
	# one main skid close up, deployed and stowed, with its neighbours
	mr = LG[0]
	near = [(*Lm.unit_mesh(u), (0.86, 0.87, 0.89), 1.0) for u in units() if abs(u["at"][0] - 2.25) < 0.35]
	fc = mr.pivot + np.array([-0.15, 0.06, -0.10])
	det = []
	view = ((0.35, 1.0, -0.45), (0, 0, 1))                    # from outboard of the right skid, a little below and behind
	for s_, title, door in ((0.0, "deployed (door open)", True), (0.35, "folding, 35 %", True), (0.7, "folding, 70 %", True),
	                        (1.0, "stowed (door removed to show it)", False)):
		pp = mesh_parts(mr.parts(s_) + ([mr.door(s_)] if door else []))
		det.append((R.crop(R.render_view(pp + (near if s_ == 1.0 else []), view, focus=fc, dist=1.9,
		                                 lines=[l for l in lines if np.abs(np.asarray(l[0])[:, 0] - 2.2).min() < 0.45])), title))
	R.sheet([d[0] for d in det], [d[1] for d in det], os.path.join(DOCS, "wr_gear_main_fold.png"),
	        suptitle="Right main skid: one skewed hinge axis takes the canted strut onto the bay floor; the shoe swings flat under it",
	        notes="Colours: titanium (blue-grey), aluminium cylinder (light), steel piston and pins (dark grey), nickel-alloy wear strip "
	              "(bronze), door (black). Light boxes: the units nearest the bay (stowed view).")
	# stowed, inside the body with the units
	Ms = mesh_parts(sto) + unit_meshes()
	sv = [("side", "stowed, from the left side", True), (((0.0, 0.0, -1.0), (0, 1, 0)), "stowed, from below (nose right), doors shut", True)]
	imgs = [R.crop(R.render_view(Ms, v, lines=lines, parallel=p)) for v, _, p in sv]
	R.sheet(imgs, [t for _, t, _ in sv], os.path.join(DOCS, "wr_gear_stowed.png"), ncol=1,
	        suptitle="The gear stowed among the units of layout 4 (light grey), doors shut")


def main():
	LG = legs()
	print("SKID GEAR (step 3, chapter 27.12)")
	tot = {}
	for lg in LG:
		print("%s: pivot (%.3f, %+.3f, %.3f), strut %.3f m deployed%s, hinge axis (%.2f, %.2f, %.2f), fold %.1f deg" % (
			lg.name, *lg.pivot, lg.L, ", %.3f m stowed" % (lg.L - lg.shrink) if lg.shrink else "", *lg.axis, math.degrees(lg.angle)))
		rows = mass_table(lg)
		for name, mat, v, m in rows:
			print("    %-40s %-26s %7.3f l %6.3f kg" % (name, mat, 1000 * v, m))
		mt = sum(r[3] for r in rows)
		print("    %-40s %-26s %7s   %6.3f kg" % ("TOTAL", "", "", mt))
		tot[lg.name] = mt
		W = (V.mass_properties(("orbital-engine propellant",))[0] + 2.0) * 9.80665
		for k, cs in loads(lg, W).items():
			sc, sl, tp = stresses(lg, cs)
			print("    limit case %-28s foot %5.0f N, lock strut %+6.0f N, pivot pin %5.0f N, strut bending %4.0f N m | ultimate:"
			      " cylinder %3.0f MPa (7075 yields at 390), lock strut %3.0f MPa (Ti 880), pin shear %3.0f MPa (17-4PH 690)"
			      % (k, cs[0], cs[1], cs[2], cs[3], sc, sl, tp))
		cl, clash = fit_check(lg, 1.0)
		print("    stowed: min clearance inside the IML %+.1f mm (the door sits in the skin and is not checked); clashes: %s"
		      % (1000 * cl, clash or "none"))
		sw = sweep_check(lg, 8)
		print("    fold path clashes: %s" % (sw or "none"))
	print("mass: mains %.2f kg (budget 6.0), nose %.2f kg (budget 2.5)" % (
		sum(v for k, v in tot.items() if k.startswith("main")), tot["nose skid"]))
	os.makedirs(C.CAD_DIR, exist_ok=True)
	for state, s in (("deployed", 0.0), ("stowed", 1.0)):
		asm = cq.Assembly()
		for lg in LG:
			for k, (name, solid, mat) in enumerate(lg.parts(s) + [lg.door(s)]):
				asm.add(solid, name="%s %s %d" % (lg.name, name, k), color=cq.Color(*MAT[mat][1]))
		asm.save(os.path.join(C.CAD_DIR, "wr_gear_%s.step" % state))
	render_all(LG)


if __name__ == "__main__":
	main()
