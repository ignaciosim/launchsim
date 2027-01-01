#!/usr/bin/env python3
"""The waverider's inside (step 23, README chapter 27, step 2 of the mechanical design): the inner mould line and the
internal arrangement.

The inner mould line (IML) is the outer mould line moved inward by what the skin is made of: thermal protection
outside, the load-carrying sandwich skin under it. What is left inside the IML is all the room there is. Every unit
of the mass budget (lv/wr_vehicle.py, README 23.4) becomes a box, a sphere or a capsule of an ASSUMED size at a chosen
place, and the checks follow:
- does it fit: points on its surface must lie inside the IML with some clearance (checked on a 1 cm x 2 mm grid of
  the IML's roof and floor heights, fast enough to search placements),
- does it clash with another unit (points of each inside the other),
- where the centre of gravity ends up, against the mass budget the simulation flies.
Step 2 is in progress (README 27.6): layout 1 (the budget's positions) is checked and drawn; layout 2 (the gear moved,
the rest placed around it) is being worked out.

The IML is built as the OML is (lv/wr_cad.py): at each station the upper and lower curves are offset inward by their
own thickness (in the plane of the station: the surfaces are within about 15 deg of the x axis, so this is close to
the true normal offset), the section is what lies between them, and B-spline surfaces through all the sections are
sewn into a solid. Near the leading edges and the nose the offset curves cross: there is no inside there.

  python3 lv/wr_layout.py          # the IML, layout 1, the checks and the figures of README 27.6
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
DOCS = os.path.join(os.path.dirname(HERE), "docs")

import wr_cad as C  # noqa: E402  (puts .cadlib on the path)
import cadquery as cq  # noqa: E402

V = C.V
MM = C.MM

# ------------------------------------------------------------------------------------------ the skin
# ASSUMED, from the mass budget's areal masses (23.4): tiles at 7 kg/m2 are about 40 mm of silica tile (with its
# strain-isolation pad and bond); blankets at 2 kg/m2 about 20 mm; the CFRP sandwich skin (face sheets on a honeycomb
# core) 12 mm. The base: a 20 mm heat shield on a 10 mm bulkhead.
T_TILE, T_BLANKET, T_SKIN, T_BASE = 0.040, 0.020, 0.012, 0.030
T_LO = T_TILE + T_SKIN          # lower surface, OML to IML [m]
T_UP = T_BLANKET + T_SKIN       # upper surface
N_SEC, N_PTS = 40, 31


def _offset(Y, Z, t, sign):
	"""a section curve (y, z samples) offset by t along its in-plane normal; sign -1 downward (the upper curve), +1
	upward (the lower curve)"""
	dy, dz = np.gradient(Y), np.gradient(Z)
	n = np.stack([-dz, dy], 1)
	n /= np.linalg.norm(n, axis=1, keepdims=True)
	n *= np.sign(n[:, 1:2]) * sign
	return Y + t * n[:, 0], Z + t * n[:, 1]


def iml_section(x, n=601):
	"""the IML at station x: (y, z_upper, z_lower) over the span where it exists, or None"""
	U, L = C.section_points(x, 401)
	yu, zu = _offset(U[:, 1], U[:, 2], T_UP, -1)
	yl, zl = _offset(L[:, 1], L[:, 2], T_LO, +1)
	o = np.argsort(yu)
	yu, zu = yu[o], zu[o]
	o = np.argsort(yl)
	yl, zl = yl[o], zl[o]
	y = np.linspace(max(yu.min(), yl.min()), min(yu.max(), yl.max()), n)
	du, dl = np.interp(y, yu, zu), np.interp(y, yl, zl)
	ok = du - dl > 0
	if ok.sum() < 3:
		return None
	k = np.where(ok)[0]
	k0, k1 = k[0], k[-1]                                  # one interval (the section is convex enough)
	return y[k0:k1 + 1], du[k0:k1 + 1], dl[k0:k1 + 1]


def iml_start():
	"""the first station with an inside"""
	lo, hi = 0.05, 1.5
	for _ in range(30):
		m = 0.5 * (lo + hi)
		s = iml_section(m)
		if s is None or (s[1] - s[2]).max() < 1e-4:
			lo = m
		else:
			hi = m
	return hi


def iml_grids():
	x0, x1 = iml_start(), V.LENGTH - T_BASE
	xs = x0 + (x1 - x0) * np.linspace(0.0, 1.0, N_SEC)[1:] ** 1.3
	s0 = iml_section(x0 + 1e-3)
	k = int(np.argmax(s0[1] - s0[2]))
	tip = np.array([x0, 0.0, 0.5 * (s0[1][k] + s0[2][k])])
	GU, GL = [np.repeat(tip[None, :], N_PTS, 0)], [np.repeat(tip[None, :], N_PTS, 0)]
	for x in xs:
		y, zu, zl = iml_section(x)
		ys = 0.5 * (y[0] + y[-1]) + 0.5 * (y[-1] - y[0]) * np.sin(np.linspace(-0.5 * math.pi, 0.5 * math.pi, N_PTS))
		u, l = np.interp(ys, y, zu), np.interp(ys, y, zl)
		u[0] = l[0] = 0.5 * (u[0] + l[0])
		u[-1] = l[-1] = 0.5 * (u[-1] + l[-1])
		GU.append(np.stack([np.full(N_PTS, x), ys, u], -1))
		GL.append(np.stack([np.full(N_PTS, x), ys, l], -1))
	return np.array(GU), np.array(GL), x1


def iml_solid():
	GU, GL, x1 = iml_grids()
	return C.closed_solid(GU, GL, x1)


# ------------------------------------------------------------------------------------------ the units
# Sizes are ASSUMED (typical of small-satellite and small-launcher hardware), masses are the mass budget's (23.4).
# The orbital engine is the kick stage's 150 N engine at Isp 320 s: a bipropellant, MMH and NTO at mixture ratio
# 1.65, 10.8 + 17.7 kg = 12.3 + 12.3 litres; with 10 % ullage two tanks of about 13.5 litres. The jets burn
# hydrazine (Isp 220 s): 4 kg, 4.6 litres with ullage. Helium for both in one bottle.
# shape: box (dx, dy, dz) | sphere (diameter) | capsule (diameter, length; axis along x). at: centre (x, y, z) [m].
# group: which mass-budget line the unit carries (its mass is that line's, shared among the units of the group)

def _unit(name, group, shape, size, at, colour, mirror=False):
	u = {"name": name, "group": group, "shape": shape, "size": size, "at": at, "colour": colour}
	if not mirror:
		return [u]
	v = dict(u, name=name + " (left)", at=(at[0], -at[1], at[2]))
	u["name"] = name + " (right)"
	return [u, v]


AV, PW, PR, PL, ME, GE = (0.30, 0.55, 0.85), (0.90, 0.65, 0.20), (0.85, 0.35, 0.30), (0.55, 0.40, 0.75), (0.55, 0.55, 0.60), (0.25, 0.25, 0.25)

# Layout 1: every unit where the mass budget (23.4) puts it, the gear where chapter 23 put it
LAYOUT_1 = (
	_unit("flight computers A and B", "avionics", "box", (0.40, 0.14, 0.06), (0.85, 0.0, -0.24), AV)
	+ _unit("IMU", "avionics", "box", (0.12, 0.12, 0.09), (0.85, 0.0, -0.25), AV)
	+ _unit("battery", "battery", "box", (0.30, 0.20, 0.08), (1.05, 0.0, -0.26), PW)
	+ _unit("MMH tank", "tanks", "capsule", (0.18, 0.65), (1.75, 0.10, -0.32), PR, mirror=False)
	+ _unit("NTO tank", "tanks", "capsule", (0.18, 0.65), (1.75, -0.10, -0.32), PR)
	+ _unit("payload", "payload", "box", (0.40, 0.25, 0.15), (1.77, 0.0, -0.33), PL)
	+ _unit("nose gear, stowed (leg 0.55 m)", "nose gear", "box", (0.60, 0.12, 0.16), (0.85, 0.0, -0.27), GE)
	+ _unit("main gear, stowed (leg 0.41 m)", "main gear", "box", (0.50, 0.12, 0.16), (2.10, 0.30, -0.45), GE, mirror=True)
)


def layout_1():
	return [dict(u) for u in LAYOUT_1]


# ------------------------------------------------------------------------------------------ fit checks
_GRID = {}
GY = np.arange(-0.45, 0.4501, 0.002)


def _grid():
	"""the IML on a regular grid: stations every 1 cm, y every 2 mm; roof and floor heights (NaN where no inside)"""
	if not _GRID:
		xs = np.arange(0.40, V.LENGTH - T_BASE + 1e-9, 0.01)
		ZU, ZL = np.full((len(xs), len(GY)), np.nan), np.full((len(xs), len(GY)), np.nan)
		for i, x in enumerate(xs):
			s = iml_section(x, 401)
			if s is None:
				continue
			m = (GY >= s[0][0]) & (GY <= s[0][-1])
			ZU[i, m], ZL[i, m] = np.interp(GY[m], s[0], s[1]), np.interp(GY[m], s[0], s[2])
		_GRID.update(xs=xs, ZU=ZU, ZL=ZL)
	return _GRID


def clearance(points):
	"""for each point (n,3) [m], its vertical distance inside the IML, negative outside (-1 where there is no inside)"""
	g = _grid()
	P = np.atleast_2d(points)
	i = np.clip(np.round((P[:, 0] - g["xs"][0]) / 0.01).astype(int), 0, len(g["xs"]) - 1)
	j = np.clip(np.round((P[:, 1] - GY[0]) / 0.002).astype(int), 0, len(GY) - 1)
	zu, zl = g["ZU"][i, j], g["ZL"][i, j]
	c = np.minimum(zu - P[:, 2], P[:, 2] - zl)
	c = np.where(np.isnan(c), -1.0, c)
	return np.where(P[:, 0] > V.LENGTH - T_BASE, -1.0, c)


def floor_under(points):
	g = _grid()
	P = np.atleast_2d(points)
	i = np.clip(np.round((P[:, 0] - g["xs"][0]) / 0.01).astype(int), 0, len(g["xs"]) - 1)
	j = np.clip(np.round((P[:, 1] - GY[0]) / 0.002).astype(int), 0, len(GY) - 1)
	return g["ZL"][i, j]


def surface_points(u, n=12):
	"""points on a unit's surface"""
	kind, c, d = u["shape"], np.asarray(u["at"], float), u["size"]
	if kind == "box":
		g = [np.linspace(-0.5, 0.5, n)] * 3
		P = np.array(np.meshgrid(*g)).reshape(3, -1).T
		P = P[(np.abs(P) > 0.499).any(1)] * np.asarray(d, float)
		return c + P
	if kind == "sphere":
		t, p = np.meshgrid(np.linspace(0, math.pi, n), np.linspace(0, 2 * math.pi, 2 * n))
		return c + 0.5 * d * np.stack([np.sin(t) * np.cos(p), np.sin(t) * np.sin(p), np.cos(t)], -1).reshape(-1, 3)
	if kind == "capsule":                                # along x: diameter, overall length
		dia, ln = d
		r = 0.5 * dia
		pts = []
		for xx in np.linspace(-0.5 * ln, 0.5 * ln, 3 * n):
			rr = r if abs(xx) <= 0.5 * ln - r else math.sqrt(max(r * r - (abs(xx) - (0.5 * ln - r)) ** 2, 0.0))
			for a in np.linspace(0, 2 * math.pi, 2 * n, endpoint=False):
				pts.append((xx, rr * math.cos(a), rr * math.sin(a)))
		return c + np.array(pts)
	raise ValueError(kind)


def fit_report(units):
	rows = []
	for u in units:
		m = clearance(surface_points(u)).min()
		rows.append((u["name"], m))
	return rows


def inside(u, P, pad=0.0):
	"""which points (n,3) lie inside unit u (grown by pad)"""
	c = np.asarray(u["at"], float)
	d = P - c
	if u["shape"] == "box":
		return (np.abs(d) <= 0.5 * np.asarray(u["size"], float) + pad).all(1)
	if u["shape"] == "sphere":
		return np.linalg.norm(d, axis=1) <= 0.5 * u["size"] + pad
	dia, ln = u["size"]
	r = 0.5 * dia
	ax = np.clip(d[:, 0], -(0.5 * ln - r), 0.5 * ln - r)
	return np.linalg.norm(d - np.stack([ax, 0 * ax, 0 * ax], 1), axis=1) <= r + pad


def _half(u):
	if u["shape"] == "box":
		return 0.5 * np.asarray(u["size"], float)
	if u["shape"] == "sphere":
		return np.full(3, 0.5 * u["size"])
	return np.array([0.5 * u["size"][1], 0.5 * u["size"][0], 0.5 * u["size"][0]])


def clash(u, v, pad=0.0):
	"""do units u and v overlap (by points on each one's surface inside the other); bounding boxes first"""
	if (np.abs(np.asarray(u["at"], float) - np.asarray(v["at"], float)) > _half(u) + _half(v) + pad).any():
		return False
	return inside(v, surface_points(u), pad).any() or inside(u, surface_points(v), pad).any()


def place(units, want, min_clear=0.010, gap=0.010):
	"""greedy placement: each unit in turn at the free position closest to where it wants to be (want: name ->
	(x, y, z, weights)), with min_clear inside the IML and gap to the units already placed; it sits as low as it fits
	(on the floor). Units with pair=True are placed as a mirrored pair (right and left)."""
	placed = []
	for u in units:
		wx, wy, wz, wgt = want[u["name"]]
		best = None
		ys = [wy] if wgt[1] == 0 else np.arange(0.0, 0.30, 0.01)
		for dx in np.arange(-0.80, 0.801, 0.01):
			for y in ys:
				cand = dict(u, at=(wx + dx, float(y), 0.0))
				P0 = surface_points(cand, 8)
				fl = floor_under(P0)
				if np.isnan(fl).any():
					continue
				z = float((fl - P0[:, 2]).max()) + min_clear + 1e-3
				if u.get("roof"):                               # against the roof (a window in the upper surface)
					g = _grid()
					i = np.clip(np.round((P0[:, 0] - g["xs"][0]) / 0.01).astype(int), 0, len(g["xs"]) - 1)
					j = np.clip(np.round((P0[:, 1] - GY[0]) / 0.002).astype(int), 0, len(GY) - 1)
					z = float((g["ZU"][i, j] - P0[:, 2]).min()) - min_clear - 1e-3
				cand["at"] = (wx + dx, float(y), z)
				P = P0 + np.array([0.0, 0.0, z])
				if clearance(P).min() < min_clear - 1e-3:
					continue
				if any(clash(cand, v, gap) for v in placed):
					continue
				if u.get("pair"):
					if y < 0.5 * u["size"][1] + gap if u["shape"] == "box" else y < 0.05:
						continue
					mir = dict(cand, at=(wx + dx, -float(y), z))
					if any(clash(mir, v, gap) for v in placed):
						continue
				cost = wgt[0] * abs(dx) + wgt[1] * abs(y - wy) + wgt[2] * abs(z - wz)
				if best is None or cost < best[0]:
					best = (cost, cand)
		if best is None:
			placed.append(dict(u, placed=False))
			continue
		c = dict(best[1], placed=True)
		if c.get("pair"):
			placed.append(dict(c, name=c["name"] + " (right)"))
			placed.append(dict(c, name=c["name"] + " (left)", at=(c["at"][0], -c["at"][1], c["at"][2])))
		else:
			placed.append(c)
	return placed


# Layout 2: the arrangement after the clashes of layout 1 (README 27.6). Design decisions:
# - SKIDS at all three points instead of wheels (as the X-15 had aft): a skid is a flat shoe on a strut and stows in a
#   slot a few centimetres deep, where a 20 cm wheel needs a well the body only has aft of x = 2.5 m;
# - nose skid: a 0.34 m strut at x 1.00 m folding aft flat into a bay on the centreline floor; on the ground the
#   vehicle sits 5 deg nose-down;
# - main skids aft at x 2.40 m: for the same 14.7 deg tail clearance the struts shrink from 0.37 to 0.23 m. They pivot
#   inboard (|y| 0.19 m), canted so the shoes touch at |y| 0.30 m, and fold forward into slots in the floor (air
#   load and gravity help them down);
# - elevon actuators under the hinge line; rudder actuators against the roof under the fins;
# - everything else placed by place_one() as near as it fits to where it wants to be, the heaviest first.
SKID_X, MAIN_PIVOT = 1.00, (2.40, 0.19)

FIXED_2 = (
	_unit("nose skid bay (strut 0.34 m folds aft)", "nose gear", "box", (0.40, 0.07, 0.05), (SKID_X + 0.20, 0.0, 0.0), GE)
	+ _unit("main skid slot (strut 0.23 m, shoe 0.30 m, folds forward)", "main gear", "box", (0.36, 0.07, 0.06), (MAIN_PIVOT[0] - 0.17, MAIN_PIVOT[1], 0.0), GE, mirror=True)
	+ _unit("body-flap actuator", "flap actuators", "box", (0.16, 0.08, 0.06), (2.66, 0.13, 0.0), ME)
	+ _unit("elevon actuator", "flap actuators", "box", (0.16, 0.07, 0.04), (2.68, 0.28, 0.0), ME, mirror=True)
	+ _unit("rudder actuator", "rudder actuators", "box", (0.14, 0.07, 0.07), (2.62, 0.25, 0.0), ME, mirror=True)
	+ _unit("orbital engine (150 N)", "engine", "capsule", (0.12, 0.30), (2.67, 0.0, 0.0), PR)
	+ _unit("propellant tank (MMH and NTO, common bulkhead, 31 l)", "tanks", "capsule", (0.22, 0.89), (2.21, 0.0, -0.333), PR)
)
TANKS = {
	"A: two tanks side by side, 0.18 x 0.65 m": [(dict(name="propellant tanks (MMH right, NTO left)", group="tanks", shape="capsule", size=(0.18, 0.65), colour=PR, pair=True), (1.75, 0.10, -0.45, (1.0, 0.1, 0.0)))],
	"B: two tanks in tandem, 0.22 x 0.50 m": [(dict(name="MMH tank", group="tanks", shape="capsule", size=(0.22, 0.50), colour=PR), (1.75, 0.0, -0.45, (1.0, 0.1, 0.0))),
	                                (dict(name="NTO tank", group="tanks", shape="capsule", size=(0.22, 0.50), colour=PR), (1.75, 0.0, -0.45, (1.0, 0.1, 0.0)))],
	"C: one common-bulkhead tank, 0.26 x 0.70 m": [(dict(name="propellant tank (MMH and NTO, common bulkhead)", group="tanks", shape="capsule", size=(0.26, 0.70), colour=PR), (1.75, 0.0, -0.45, (1.0, 0.1, 0.0)))],
}
TANK_CHOICE = "C: one common-bulkhead tank, 0.26 x 0.70 m"
SEARCH_2 = [
	(dict(name="battery", group="battery", shape="box", size=(0.36, 0.12, 0.08), colour=PW), (1.20, 0.0, -0.45, (1.0, 0.3, 0.0))),
	(dict(name="flight computer A", group="avionics", shape="box", size=(0.20, 0.10, 0.05), colour=AV), (1.10, 0.0, -0.45, (1.0, 0.3, 0.0))),
	(dict(name="flight computer B", group="avionics", shape="box", size=(0.20, 0.10, 0.05), colour=AV), (1.10, 0.0, -0.45, (1.0, 0.3, 0.0))),
	(dict(name="IMU", group="avionics", shape="box", size=(0.12, 0.12, 0.09), colour=AV), (1.40, 0.0, -0.45, (1.0, 0.3, 0.0))),
	(dict(name="radio and recorder", group="avionics", shape="box", size=(0.18, 0.10, 0.05), colour=AV), (1.10, 0.0, -0.45, (1.0, 0.3, 0.0))),
	(dict(name="air-data and radar-altimeter electronics", group="avionics", shape="box", size=(0.15, 0.10, 0.05), colour=AV), (1.00, 0.0, -0.45, (1.0, 0.3, 0.0))),
	(dict(name="power distribution unit", group="power", shape="box", size=(0.20, 0.12, 0.05), colour=PW), (1.20, 0.0, -0.45, (1.0, 0.3, 0.0))),
	(dict(name="star trackers", group="avionics", shape="box", size=(0.08, 0.08, 0.10), colour=AV, pair=True, roof=True, rotate=False), (1.60, 0.07, -0.25, (1.0, 0.2, 0.0))),
	(dict(name="hydrazine tanks (jets)", group="rcs", shape="capsule", size=(0.12, 0.28), colour=PR, pair=True), (2.00, 0.10, -0.45, (1.0, 0.1, 0.0))),
	(dict(name="helium bottle", group="tanks", shape="sphere", size=0.16, colour=PR), (2.00, 0.0, -0.45, (1.0, 0.1, 0.0))),
]
PAYLOAD = dict(name="payload", group="payload", shape="box", size=(0.40, 0.20, 0.15), colour=PL)


def _settle(units, min_clear=0.010):
	"""fixed units: z on the floor (or as given when nonzero)"""
	out = []
	for u in units:
		u = dict(u)
		if u["at"][2] == 0.0:
			P0 = surface_points(dict(u, at=(u["at"][0], u["at"][1], 0.0)), 8)
			fl = floor_under(P0)
			z = float(np.nanmax(fl - P0[:, 2])) + min_clear + 1e-3 if not np.isnan(fl).all() else -0.4
			if u["group"] == "rudder actuators":           # under the fin root, against the roof
				g = _grid()
				i = np.clip(np.round((P0[:, 0] - g["xs"][0]) / 0.01).astype(int), 0, len(g["xs"]) - 1)
				j = np.clip(np.round((P0[:, 1] - GY[0]) / 0.002).astype(int), 0, len(GY) - 1)
				z = float(np.nanmin(g["ZU"][i, j] - P0[:, 2])) - min_clear - 1e-3
			u["at"] = (u["at"][0], u["at"][1], z)
		out.append(u)
	return out


def layout_2(tanks=None):
	fixed = _settle([dict(u) for u in FIXED_2])
	units = [dict(u, placed=True) for u in fixed]
	order = ["payload", "battery", "hydrazine tanks (jets)", "helium bottle", "flight computer A",
	         "flight computer B", "radio and recorder", "air-data and radar-altimeter electronics",
	         "power distribution unit", "IMU", "star trackers"]  # the heaviest and largest first
	byname = dict((d["name"], (d, w)) for d, w in [(PAYLOAD, (X_CG, 0.0, -0.45, (1.0, 0.3, 0.0)))] + SEARCH_2)
	search = [byname[n] for n in order]
	want = {d["name"]: w for d, w in search}
	placed = _place_after(units, [d for d, _ in search], want)
	units += placed
	return units


# Layout 2b: layout 2 with the orbital engine, its propellant tank and the helium in a service module jettisoned
# before entry (as Space Rider's); the jets keep their hydrazine in blowdown tanks (no pressurant bottle)
SERVICE_MODULE = ("orbital-engine tanks", "orbital-engine propellant", "orbital engine")


def layout_2b():
	fixed = _settle([dict(u) for u in FIXED_2 if u["group"] not in ("tanks", "engine")])
	units = [dict(u, placed=True) for u in fixed]
	order = ["payload", "battery", "hydrazine tanks (jets)", "flight computer A", "flight computer B",
	         "radio and recorder", "air-data and radar-altimeter electronics", "power distribution unit", "IMU",
	         "star trackers"]
	pay = dict(PAYLOAD, name="payload", shape="box", size=(0.40, 0.20, 0.15))
	byname = dict((d["name"], (d, w)) for d, w in [(pay, (X_CG, 0.0, -0.45, (1.0, 0.3, 0.0)))] + SEARCH_2)
	search = [byname[n] for n in order]
	units += _place_after(units, [d for d, _ in search], {d["name"]: w for d, w in search})
	return units


# Layout 3: layout 2 (skids, the orbital propulsion on board) with the units reshaped to pack: the battery as two
# half-packs, the jets' hydrazine as two spheres, and the payload as the largest canister that still fits, placed last
PAYLOAD_SIZES = ((0.16, 0.44), (0.14, 0.44), (0.14, 0.36), (0.12, 0.36), (0.12, 0.28), (0.10, 0.28))


def layout_3():
	fixed = _settle([dict(u) for u in FIXED_2])
	units = [dict(u, placed=True) for u in fixed]
	req = [
		(dict(name="battery half-pack", group="battery", shape="box", size=(0.18, 0.12, 0.08), colour=PW, pair=True), (1.60, 0.10, -0.45, (1.0, 0.2, 0.0))),
		(dict(name="hydrazine tank (jets)", group="rcs", shape="sphere", size=0.17, colour=PR, pair=True), (2.40, 0.15, -0.45, (1.0, 0.1, 0.0))),
	] + [(d, w) for d, w in SEARCH_2 if d["name"] not in ("battery", "hydrazine tanks (jets)")]
	units += _place_after(units, [d for d, _ in req], {d["name"]: w for d, w in req})
	for d, ln in PAYLOAD_SIZES:
		pay = dict(name="payload canister (%.0f l)" % (1000 * unit_volume(dict(shape="capsule", size=(d, ln)))), group="payload",
		           shape="capsule", size=(d, ln), colour=PL)
		res = place_one(pay, (X_CG, 0.0, -0.45, (1.0, 0.3, 0.0)), units, dx_max=1.2)
		if res[0].get("placed"):
			return units + res
	return units + [dict(pay, placed=False, at=(X_CG, 0.0, -0.45))]


# Layout 4: the launcher inserts the vehicle directly into its orbit, so the vehicle carries only its deorbit
# propellant (115 m/s as flown + 20 % = 138 m/s at Isp 320 s): about 6 kg of MMH/NTO in a small common-bulkhead tank
DV_DEORBIT, ISP_OMS, MR_OMS, RHO_MMH, RHO_NTO, ULLAGE = 138.0, 320.0, 1.65, 0.875, 1.44, 0.10
PAYLOAD_DENSITY = 2.0                     # kg per litre of canister, packed product and its container (ASSUMED)
TANK4 = dict(name="deorbit propellant tank (MMH and NTO, common bulkhead)", group="tanks", shape="capsule",
             size=(0.17, 0.42), colour=PR)
HE4 = dict(name="helium bottle", group="tanks", shape="sphere", size=0.12, colour=PR)
PAYLOAD4_SIZES = ((0.20, 0.50), (0.18, 0.50), (0.18, 0.42), (0.16, 0.42), (0.16, 0.34), (0.14, 0.34), (0.14, 0.26), (0.12, 0.26))


def deorbit_propellant(m_final):
	"""MMH/NTO for DV_DEORBIT with m_final after the burn: (kg, litres of MMH + NTO)"""
	mp = m_final * (math.exp(DV_DEORBIT / (ISP_OMS * 9.80665)) - 1.0)
	mmh, nto = mp / (1 + MR_OMS), mp * MR_OMS / (1 + MR_OMS)
	return mp, mmh / RHO_MMH + nto / RHO_NTO


def layout_4(payload_first=False):
	fixed = _settle([dict(u) for u in FIXED_2 if u["group"] != "tanks"])
	units = [dict(u, placed=True) for u in fixed]
	if payload_first:                                        # the tank, then the largest canister, then the rest
		units += _place_after(units, [TANK4], {TANK4["name"]: (X_CG, 0.0, -0.45, (1.0, 0.3, 0.0))})
		for d, ln in PAYLOAD4_SIZES:
			vol = unit_volume(dict(shape="capsule", size=(d, ln)))
			pay = dict(name="payload canister (%.1f l)" % (1000 * vol), group="payload", shape="capsule", size=(d, ln), colour=PL)
			res = place_one(pay, (X_CG, 0.0, -0.45, (1.0, 0.3, 0.0)), units, dx_max=1.2)
			if res[0].get("placed"):
				units += res
				break
	req = [
		(TANK4, (X_CG, 0.0, -0.45, (1.0, 0.3, 0.0))),
		(dict(name="battery half-pack", group="battery", shape="box", size=(0.18, 0.12, 0.08), colour=PW, pair=True), (1.60, 0.10, -0.45, (1.0, 0.2, 0.0))),
		(dict(name="hydrazine tank (jets)", group="rcs", shape="sphere", size=0.17, colour=PR, pair=True), (2.10, 0.15, -0.45, (1.0, 0.1, 0.0))),
		(HE4, (2.0, 0.0, -0.45, (1.0, 0.1, 0.0))),
	] + [(d, w) for d, w in SEARCH_2 if d["name"] not in ("battery", "hydrazine tanks (jets)", "helium bottle")]
	if payload_first:
		req = req[1:]
	units += _place_after(units, [d for d, _ in req], {d["name"]: w for d, w in req})
	if payload_first:
		return units
	for d, ln in PAYLOAD4_SIZES:
		vol = unit_volume(dict(shape="capsule", size=(d, ln)))
		pay = dict(name="payload canister (%.1f l)" % (1000 * vol), group="payload", shape="capsule", size=(d, ln), colour=PL)
		res = place_one(pay, (X_CG, 0.0, -0.45, (1.0, 0.3, 0.0)), units, dx_max=1.2)
		if res[0].get("placed"):
			return units + res
	return units + [dict(pay, placed=False, at=(X_CG, 0.0, -0.45))]


def _place_after(fixed, units, want):
	"""place() with some units already there"""
	out = place(units, want) if not fixed else None
	if out is not None:
		return out
	placed = list(fixed)
	n0 = len(placed)
	for u in units:
		res = place_one(u, want[u["name"]], placed, dx_max=1.2)
		placed += res
	return placed[n0:]


def place_one(u, w, placed, min_clear=0.010, gap=0.010, dx_max=0.80):
	"""the free position nearest to w = (x, y, z, (wx, wy, wz)) for unit u: x within dx_max, y across the width (pairs:
	right side, mirrored), against the floor or the roof, min_clear inside the IML and gap to the placed units"""
	wx, wy, wz, wgt = w
	g = _grid()
	best = None
	if u["shape"] == "box" and u.get("rotate", True):           # a box may be turned: every distinct orientation
		import itertools
		variants = sorted(set(itertools.permutations(u["size"])), key=lambda v: v != tuple(u["size"]))
	else:
		variants = [u["size"]]
	step = 0.02 if len(variants) > 1 else 0.01
	for sz in variants:
		uv = dict(u, size=tuple(sz) if u["shape"] != "sphere" else sz)
		best = _search(uv, wx, wy, wz, wgt, placed, min_clear, gap, dx_max, step, g, best)
	if best is None:
		return [dict(u, placed=False, at=(wx, wy, wz))]
	c = dict(best[1], placed=True)
	if c.get("pair"):
		return [dict(c, name=c["name"] + " (right)"), dict(c, name=c["name"] + " (left)", at=(c["at"][0], -c["at"][1], c["at"][2]))]
	return [c]


def _search(u, wx, wy, wz, wgt, placed, min_clear, gap, dx_max, step, g, best):
	"""place_one's grid search for one orientation; returns the better of best and what it finds"""
	P00 = surface_points(dict(u, at=(0.0, 0.0, 0.0)), 8)
	ys = np.arange(0.0, 0.30, step) if u.get("pair") else np.arange(-0.28, 0.281, step)
	for dx in np.arange(-dx_max, dx_max + 1e-9, step):
		for y in ys:
			cost0 = wgt[0] * abs(dx) + wgt[1] * abs(y - wy)
			if best is not None and cost0 >= best[0]:
				continue
			P0 = P00 + np.array([wx + dx, y, 0.0])
			i = np.clip(np.round((P0[:, 0] - g["xs"][0]) / 0.01).astype(int), 0, len(g["xs"]) - 1)
			j = np.clip(np.round((P0[:, 1] - GY[0]) / 0.002).astype(int), 0, len(GY) - 1)
			zl, zu = g["ZL"][i, j] - P0[:, 2], g["ZU"][i, j] - P0[:, 2]
			if np.isnan(zl).any() or (P0[:, 0] > V.LENGTH - T_BASE).any():
				continue
			for z in ((float(zu.min()) - min_clear - 1e-3,) if u.get("roof") else (float(zl.max()) + min_clear + 1e-3, float(zu.min()) - min_clear - 1e-3)):
				cand = dict(u, at=(wx + dx, float(y), z))
				if clearance(P0 + np.array([0.0, 0.0, z])).min() < min_clear - 1e-3:
					continue
				if any(clash(cand, v, gap) for v in placed):
					continue
				if u.get("pair"):
					half = 0.5 * u["size"][1] if u["shape"] == "box" else 0.5 * (u["size"] if u["shape"] == "sphere" else u["size"][0])
					if y < half + 0.5 * gap:
						continue
					if any(clash(dict(cand, at=(wx + dx, -float(y), z)), v, gap) for v in placed):
						continue
				best = (cost0, cand)
				break
	return best


# ------------------------------------------------------------------------------------------ mass properties
# which mass-budget lines (lv/wr_vehicle.py mass_budget, by the start of their name) each group of units carries
GROUP_LINES = {
	"avionics": ("avionics",), "battery": ("battery",), "power": ("power distribution",),
	"tanks": ("orbital-engine tanks", "orbital-engine propellant"), "rcs": ("reaction control", "RCS propellant"),
	"engine": ("orbital engine (",), "flap actuators": ("elevon and body-flap",), "rudder actuators": ("rudder actuators",),
	"nose gear": ("nose gear",), "main gear": ("main gear",), "payload": ("payload",),
}
BALLAST_X = 0.77                       # the centroid of 1 l of tungsten packed into the nose (the inside starts at 0.49)


def unit_volume(u):
	if u["shape"] == "box":
		return float(np.prod(u["size"]))
	if u["shape"] == "sphere":
		return math.pi * u["size"] ** 3 / 6
	d, ln = u["size"]
	return math.pi * d * d / 4 * (ln - d) + math.pi * d ** 3 / 6


def layout_mass(units, x_target=None, exclude=(), masses=None):
	"""the CG with the budget's inside items moved to the units (each group's mass shared by volume), and the
	tungsten at BALLAST_X that brings the CG back to x_target (the budget's CG when None)"""
	mb = [row for row in V.mass_budget("budget") if not any(row[0].startswith(e) for e in exclude)]
	for k, m in (masses or {}).items():                      # changed masses: {start of the line's name: kg}
		mb = [(n, m if n.startswith(k) else mm, P, w, g) for n, mm, P, w, g in mb]
	cen = lambda P, w: (P * w[:, None]).sum(0) / w.sum()
	tot = sum(m for _, m, _, _, _ in mb)
	x0 = sum(m * cen(P, w) for _, m, P, w, _ in mb) / tot
	x_target = x0[0] if x_target is None else x_target
	used, items = set(), []
	for grp, starts in GROUP_LINES.items():
		us = [u for u in units if u["group"] == grp]
		lines = [(n, m) for n, m, _, _, _ in mb if any(n.startswith(st) for st in starts)]
		if not us or not lines:
			continue
		used.update(n for n, _ in lines)
		m = sum(mm for _, mm in lines)
		vol = np.array([unit_volume(u) for u in us])
		for u, f in zip(us, vol / vol.sum()):
			items.append((u["name"], m * f, np.asarray(u["at"], float)))
	for n, m, P, w, _ in mb:
		if n not in used and m > 0:
			items.append((n, m, cen(P, w)))
	M = sum(m for _, m, _ in items)
	cg = sum(m * c for _, m, c in items) / M
	ballast = max(0.0, M * (cg[0] - x_target) / (x_target - BALLAST_X))
	# at the same entry mass: the ballast comes out of the payload (B at BALLAST_X, payload P - B where it sits)
	pl = [(m, c) for n, m, c in items if n.startswith("payload")]
	P = sum(m for m, _ in pl)
	if P > 0:
		xp = sum(m * c[0] for m, c in pl) / P
		b_trade = max(0.0, M * (cg[0] - x_target) / (xp - BALLAST_X))
	else:
		b_trade = float("nan")
	return {"cg": cg, "mass": M, "ballast": ballast, "ballast_from_payload": b_trade, "payload": P,
	        "x_target": x_target, "budget_cg": x0, "items": items}


# ------------------------------------------------------------------------------------------ meshes and figures
X_CG = 0.615 * V.LENGTH
RED = (0.85, 0.12, 0.12)
BLUE_OK = (0.2, 0.2, 0.6)


def unit_mesh(u, n=24):
	"""a triangle mesh (P, T) of a unit, for the renders"""
	c = np.asarray(u["at"], float)
	if u["shape"] == "box":
		h = 0.5 * np.asarray(u["size"], float)
		P = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float) * h + c
		T = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6],
		              [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
		return P, T
	if u["shape"] == "sphere":
		r, half = 0.5 * u["size"], 0.0
	else:
		r, half = 0.5 * u["size"][0], 0.5 * u["size"][1] - 0.5 * u["size"][0]
	ph = np.linspace(0, 2 * math.pi, 2 * n, endpoint=False)
	rows = []
	for t in np.linspace(0, math.pi, n + 1):                              # from the -x pole to the +x pole
		x = -r * math.cos(t) + (half if t > math.pi / 2 else -half)
		rows.append(np.stack([np.full_like(ph, x), r * math.sin(t) * np.cos(ph), r * math.sin(t) * np.sin(ph)], 1))
	if half > 0 and n % 2 == 0:                                           # the cylinder between the hemispheres
		k = n // 2
		rows.insert(k + 1, rows[k] + np.array([2 * half, 0, 0]))
	P = np.concatenate(rows) + c
	m, T = len(ph), []
	for i in range(len(rows) - 1):
		for j in range(m):
			a0, a1, b0, b1 = i * m + j, i * m + (j + 1) % m, (i + 1) * m + j, (i + 1) * m + (j + 1) % m
			T += [[a0, b0, b1], [a0, b1, a1]]
	return P, np.array(T)


def fits(u, need=0.005):
	return clearance(surface_points(u)).min() >= need


def oml_lines(colour=(0.45, 0.47, 0.52), width=1.1):
	"""the outer mould line as drawing lines: station curves, the leading edge and the base outline"""
	out, le = [], []
	for x in list(np.arange(0.25, V.LENGTH - 0.01, 0.25)) + [V.LENGTH]:
		U, L = C.section_points(x)
		out.append((np.r_[U, L[::-1]], colour, width if x < V.LENGTH else 1.8))
		le.append((U[0], U[-1]))
	cu, cl = [], []
	for x in np.linspace(0.004, V.LENGTH, 60):                          # the centreline profile, top and bottom
		U, L = C.section_points(x)
		cu.append(U[len(U) // 2])
		cl.append(L[len(L) // 2])
	out += [(np.array(cu), (0.15, 0.15, 0.18), 1.6), (np.array(cl), (0.15, 0.15, 0.18), 1.6)]
	pts = np.array([[0.0, 0.0, C.upper_z(0.0)]] + [p[1] for p in le])
	out.append((np.r_[np.array([p[0] for p in le])[::-1], pts], (0.15, 0.15, 0.18), 1.8))
	return out


def render_iml(path):
	"""the outer and the inner mould lines"""
	import cad_render as R
	Pi, Ti = C.tessellate(iml_solid())
	views = [("front_left_above", "from the front left, above"), ("side", "from the left side"),
	         ("top", "from above, nose left"), ("rear", "from behind")]
	parts = [(Pi, Ti, (0.95, 0.62, 0.20), 1.0)]
	imgs = [R.crop(R.render_view(parts, v, lines=oml_lines(), parallel=k >= 1)) for k, (v, _) in enumerate(views)]
	R.sheet(imgs, [t for _, t in views], path, suptitle="The inner mould line (orange) inside the outer (grey lines): "
	        "what is left for equipment once the tiles, the skin and the base bulkhead are taken out")


def _footprint(u):
	"""half-extents in x and y, for the plan view"""
	if u["shape"] == "box":
		return 0.5 * u["size"][0], 0.5 * u["size"][1]
	if u["shape"] == "sphere":
		return 0.5 * u["size"], 0.5 * u["size"]
	return 0.5 * u["size"][1], 0.5 * u["size"][0]


def plot_sections(path, units=()):
	"""cross-sections (OML and IML) at the bays, and the depth of the inside seen from above"""
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	g = _grid()
	fig = plt.figure(figsize=(13.0, 6.6))
	gs = fig.add_gridspec(2, 5, height_ratios=[1.0, 1.75])
	for k, x in enumerate((0.85, 1.30, 1.75, 2.20, 2.65)):
		ax = fig.add_subplot(gs[0, k])
		U, L = C.section_points(x)
		for Q in (U, L):
			ax.plot(Q[:, 1], Q[:, 2], color="0.35", lw=1.2)
		s = iml_section(x, 201)
		if s is not None:
			y, zu, zl = s
			ax.fill(np.r_[y, y[::-1]], np.r_[zu, zl[::-1]], color=(0.95, 0.62, 0.20), alpha=0.35, lw=0)
			ax.plot(np.r_[y, y[::-1], y[:1]], np.r_[zu, zl[::-1], zu[:1]], color=(0.85, 0.45, 0.05), lw=1.0)
		for u in units:
			ec = BLUE_OK if fits(u) else RED
			if u["shape"] == "box":
				h = 0.5 * np.asarray(u["size"])
				if abs(x - u["at"][0]) <= h[0]:
					ax.add_patch(plt.Rectangle((u["at"][1] - h[1], u["at"][2] - h[2]), 2 * h[1], 2 * h[2], fill=False, ec=ec, lw=1.2))
			else:
				r = 0.5 * (u["size"] if u["shape"] == "sphere" else u["size"][0])
				half = 0.0 if u["shape"] == "sphere" else 0.5 * u["size"][1] - r
				dx = max(0.0, abs(x - u["at"][0]) - half)
				if dx < r:
					ax.add_patch(plt.Circle((u["at"][1], u["at"][2]), math.sqrt(r * r - dx * dx), fill=False, ec=ec, lw=1.2))
		ax.set_aspect("equal")
		ax.set_xlim(-0.52, 0.52)
		ax.set_ylim(-0.66, -0.12)
		ax.set_title("x = %.2f m (%.0f %% of the length)" % (x, 100 * x / V.LENGTH), fontsize=9)
		ax.tick_params(labelsize=7)
		if k == 0:
			ax.set_ylabel("z [m]")
		ax.set_xlabel("y [m]", fontsize=8)
	ax = fig.add_subplot(gs[1, :])
	D = g["ZU"] - g["ZL"]
	cs = ax.contourf(g["xs"], GY, 100 * D.T, levels=[0, 4, 8, 12, 16, 20, 25, 30, 35, 40, 45], cmap="Oranges")
	fig.colorbar(cs, ax=ax, label="depth inside [cm]", fraction=0.025)
	Dz = np.where(np.isnan(D), 0, D)
	edges = (0.4, 1.0, 1.5, 2.0, 2.5, V.LENGTH)
	for x0, x1 in zip(edges[:-1], edges[1:]):
		sel = (g["xs"] >= x0) & (g["xs"] < x1)
		ax.axvline(x0, color="0.6", lw=0.6)
		ax.text(0.5 * (x0 + x1), 0.37, "%.0f l" % (1000 * Dz[sel].sum() * 0.01 * 0.002), ha="center", fontsize=9)
	for u in units:
		hx, hy = _footprint(u)
		ax.add_patch(plt.Rectangle((u["at"][0] - hx, u["at"][1] - hy), 2 * hx, 2 * hy, fill=False,
		                           ec=BLUE_OK if fits(u) else RED, lw=1.0))
	ax.axvline(X_CG, color="k", ls="--", lw=1.0)
	ax.text(X_CG + 0.01, -0.43, "CG %.2f m" % X_CG, fontsize=9)
	ax.set_xlim(0, V.LENGTH)
	ax.set_ylim(-0.46, 0.46)
	ax.set_aspect("equal")
	ax.set_xlabel("x from the nose [m]")
	ax.set_ylabel("y [m]")
	ax.set_title("The depth of the inside seen from above, and the volume between the grey lines (%.0f l in all)"
	             % (1000 * Dz.sum() * 0.01 * 0.002), fontsize=10)
	fig.suptitle("Outer mould line (grey) and inner mould line (orange)"
	             + ("; unit outlines: blue fits, red does not" if units else ""), fontsize=11)
	fig.tight_layout()
	fig.savefig(path, dpi=110)
	plt.close(fig)


def render_layout(units, path, title):
	"""the units inside a see-through OML; red ones do not fit"""
	import cad_render as R
	parts = []
	for u in units:
		P, T = unit_mesh(u)
		parts.append((P, T, u["colour"] if fits(u) else RED, 1.0))
	views = [("front_left_above", "from the front left, above"), ("side", "from the left side"),
	         ("top", "from above, nose left"), ("rear", "from behind")]
	imgs = [R.crop(R.render_view(parts, v, lines=oml_lines(), parallel=k >= 1)) for k, (v, _) in enumerate(views)]
	R.sheet(imgs, [t for _, t in views], path, suptitle=title)


def main():
	ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
	ap.parse_args()
	body = C.body_oml()
	iml = iml_solid()
	vo, vi = body.Volume() / MM ** 3, iml.Volume() / MM ** 3
	print("OML %.4f m^3; IML %.4f m^3 (%.0f %% of the OML), valid %s; inside from x = %.3f m"
	      % (vo, vi, 100 * vi / vo, iml.isValid(), iml_start()))
	render_iml(os.path.join(DOCS, "wr_layout_iml.png"))
	L1 = layout_1()
	plot_sections(os.path.join(DOCS, "wr_layout_sections.png"), L1)
	render_layout(L1, os.path.join(DOCS, "wr_layout_first.png"), "Layout 1: the units where the mass budget put "
	              "them (23.4); red: does not fit inside the inner mould line")
	for name, cl in fit_report(L1):
		print("  %-44s clearance %+5.0f mm" % (name, 1000 * cl))


if __name__ == "__main__":
	main()
