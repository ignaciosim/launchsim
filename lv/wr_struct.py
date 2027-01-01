#!/usr/bin/env python3
"""Step 3b of the waverider's mechanical design (chapter 27.13): the primary structure as parts, and how it is built.

A cold structure under a thermal protection system, as on the Shuttle, the X-37B and the HL-20: the load-carrying parts
stay below about 175 C (the limit of a bismaleimide or cyanate-ester carbon-fibre laminate), and the tiles, blankets
and leading edges keep the heat out. Parts:

  - skin: a CFRP sandwich (carbon face sheets on an aluminium honeycomb core), 12 mm, the whole inner mould line;
    the lower skin carries the tiles, the upper one is in bolted access panels;
  - frames: ring frames at five stations, machined-flange CFRP, cut out locally around the units they cross;
    two are full bulkheads (the tungsten nose mass's aft face and the base);
  - gear-bay walls: the beams that carry the skids' trunnion loads to the frames;
  - nose assembly: the forebody ahead of the inner mould line, a C/SiC hot structure;
  - leading edges: C/SiC segments along both edges, with expansion gaps.

Masses come from the CAD: volume times a smeared density for each construction (ASSUMED, listed in MAT).
Loads: launch (4.5 g axial, the launcher's cap (5.5), 1.5 g lateral, ASSUMED), landing (3 g on the skids), the entry
and TAEM pressures (7.4 kPa). Hand calculations on the CAD's sections.

  PYTHONPATH=.cadlib python3 lv/wr_struct.py    # parts, masses, loads, cad/wr_structure.step, docs/wr_struct_*.png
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
L = V.LENGTH

# stations [m]: the tungsten mass's aft face (27.8), the nose-skid frame just aft of its pivot (27.12), a mid frame,
# the main-skid frame just forward of the skids' pivots (x 2.37: the trunnion fittings bolt to its aft face; at the
# bays' aft end, x 2.42, the battery, the IMU and the star trackers cross it and leave 12 mm of frame at the floor),
# the base bulkhead
FRAMES = [("F1 bulkhead (nose mass)", 0.864, "bulkhead"), ("F2 nose-skid frame", 1.36, "ring"),
          ("F3 mid frame", 1.90, "ring"), ("F4 main-skid frame", 2.35, "ring")]
FRAME_W = 0.025                  # frame flange width along x [m]
FRAME_H = 0.035                  # ring frame depth, skin inward [m]
T_BULK = 0.010                   # bulkhead sandwich [m]
UNIT_PAD = 0.005                 # frames are cut back this far around the units [m]
LE_W = 0.050                     # leading-edge segments: spanwise width [m]
LE_SEG = 0.30                    # ... and length along x [m]
LE_GAP = 0.002                   # expansion gap between segments [m]
T_CSIC = 0.003                   # C/SiC shell [m]

# smeared densities of each construction [kg/m^3] (ASSUMED) and render colours
MAT = {
	# faces 2 x 0.5 mm IM7/BMI (1600 kg/m3), 11 mm aluminium honeycomb (50 kg/m3), film adhesive, inserts and
	# fasteners: 1.6 + 0.55 + 0.6 + 0.8 = 3.6 kg/m2 over 12 mm
	"CFRP sandwich skin": (300.0, (0.30, 0.31, 0.33)),
	# machined-flange CFRP ring frames: an I section with 2 mm flanges and web in a 25 x 35 mm envelope, 25 % fill
	"CFRP ring frame": (0.25 * 1600.0, (0.18, 0.40, 0.70)),
	# the bulkheads are sandwich panels like the skin, with doublers at the fittings
	"CFRP sandwich bulkhead": (360.0, (0.20, 0.45, 0.75)),
	"CFRP bay wall (3 mm laminate)": (1600.0, (0.40, 0.55, 0.80)),
	# C/SiC: 2000 kg/m3, smeared over the shell only (computed from area x T_CSIC, not this volume)
	"C/SiC": (2000.0, (0.78, 0.62, 0.42)),
}
LE_ATTACH = 0.25                 # leading-edge fittings and insulation inside the segments, per metre of edge [kg/m] (ASSUMED)


# ------------------------------------------------------------------------------------------------ geometry
def shell_solid(t_up, t_lo, t_base):
	"""the OML offset inward by (t_up, t_lo) on the two surfaces and t_base at the base, as a solid"""
	keep = Lm.T_UP, Lm.T_LO, Lm.T_BASE
	try:
		Lm.T_UP, Lm.T_LO, Lm.T_BASE = t_up, t_lo, t_base
		GU, GL, x1 = Lm.iml_grids()
		return C.closed_solid(GU, GL, x1), Lm.iml_start()
	finally:
		Lm.T_UP, Lm.T_LO, Lm.T_BASE = keep


def box(x0, x1, y0, y1, z0, z1):
	return cq.Solid.makeBox((x1 - x0) * MM, (y1 - y0) * MM, (z1 - z0) * MM, pnt=cq.Vector(x0 * MM, y0 * MM, z0 * MM))


def slab(x0, x1):
	return box(x0, x1, -1.0, 1.0, -1.5, 0.5)


def unit_solid(u, pad=0.0):
	c = np.asarray(u["at"], float)
	if u["shape"] == "box":
		s = np.asarray(u["size"], float) + 2 * pad
		return box(*(c[0] - s[0] / 2, c[0] + s[0] / 2), *(c[1] - s[1] / 2, c[1] + s[1] / 2), *(c[2] - s[2] / 2, c[2] + s[2] / 2))
	if u["shape"] == "sphere":
		return cq.Solid.makeSphere((0.5 * u["size"] + pad) * MM, cq.Vector(*(c * MM)), angleDegrees1=-90, angleDegrees2=90)
	d, ln = u["size"]
	r = 0.5 * d + pad
	body = cq.Solid.makeCylinder(r * MM, (ln - d) * MM, cq.Vector((c[0] - 0.5 * ln + 0.5 * d) * MM, c[1] * MM, c[2] * MM), cq.Vector(1, 0, 0))
	for e in (-1, 1):
		body = body.fuse(cq.Solid.makeSphere(r * MM, cq.Vector((c[0] + e * (0.5 * ln - 0.5 * d)) * MM, c[1] * MM, c[2] * MM),
		                                     angleDegrees1=-90, angleDegrees2=90))
	return body


def units():
	return json.load(open(os.path.join(ROOT, "results", "waverider", "layout4p.json")))


def equipment_keepout(pad=UNIT_PAD, legs=True):
	"""the units (gear bays replaced by the stowed legs of lv/wr_gear.py's bays), grown by pad"""
	import wr_gear as G
	out = None
	for u in units():
		if u["group"] in ("nose gear", "main gear"):
			continue
		s = unit_solid(u, pad)
		out = s if out is None else out.fuse(s)
	for lg in (G.legs() if legs else []):
		for st in (0.0, 0.5, 1.0):
			for name, s, m in lg.parts(st):
				if name.startswith(("shock strut", "shoe", "pitch pin", "lock strut")):
					out = out.fuse(s)
	return out


def section_poly(x, t_in):
	"""the IML section at x offset a further t_in inward (a ring frame's inner edge), as (y, z) polygon or None"""
	s = Lm.iml_section(x)
	if s is None:
		return None
	y, zu, zl = s
	if t_in > 0:
		zu2, zl2 = zu - t_in, zl + t_in
		ok = zu2 - zl2 > 0.004
		if ok.sum() < 3:
			return None
		y, zu, zl = y[ok], zu2[ok], zl2[ok]
	k = np.linspace(0, len(y) - 1, 80).astype(int)
	y, zu, zl = y[k], zu[k], zl[k]
	return np.concatenate([np.stack([y, zu], 1), np.stack([y[::-1], zl[::-1]], 1)])


def prism(poly, x0, w):
	pts = [(float(p[0]) * MM, float(p[1]) * MM) for p in poly]
	wp = cq.Workplane("YZ", origin=(x0 * MM, 0, 0)).polyline(pts).close().extrude(w * MM)
	return wp.val()


def frame(name, x, kind, keep):
	outer = section_poly(x, 0.0)
	f = prism(outer, x - 0.5 * FRAME_W if kind == "ring" else x, FRAME_W if kind == "ring" else T_BULK)
	if kind == "ring":
		inner = section_poly(x, FRAME_H)
		if inner is not None:
			f = f.cut(prism(inner, x - FRAME_W, 2 * FRAME_W))
	f = f.cut(keep)
	return f


BAY_H = 0.075                    # bay walls: height above the floor [m]


def bay_walls():
	"""two walls per bay, 3 mm CFRP, either side of the stowed leg (lv/wr_gear.py), following the floor up to BAY_H,
	from the bay's forward end to the gear's frame: with the lower skin they make a box beam that takes the trunnion
	loads to the frames"""
	import wr_gear as G
	out = []
	for lg in G.legs():
		x0 = lg.bay_x0 - 0.005
		x1 = FRAMES[1][1] if lg.name.startswith("nose") else FRAMES[3][1]
		half = 0.5 * lg.door_w + 0.0015
		for e in (-1, 1):
			yw = lg.pivot[1] + e * half
			xs = np.linspace(x0, x1, 12)
			fz = np.array([G.floor_z(x, yw) for x in xs])
			poly = [(x, z - 0.03) for x, z in zip(xs, fz)] + [(x, z + BAY_H) for x, z in zip(xs[::-1], fz[::-1])]
			w = cq.Workplane("XZ", origin=(0, (yw + 0.0015) * MM, 0)).polyline([(px * MM, pz * MM) for px, pz in poly]).close().extrude(3.0).val()
			out.append(w)
	return out


def leading_edges(oml, x_start):
	"""segments of the OML within LE_W (spanwise) of each edge, from x_start aft, split every LE_SEG with a gap"""
	xs = np.arange(x_start, L, 0.01)
	segs = []
	for side in (1, -1):
		ye = np.array([C.edge_y(x) for x in xs])
		inner = np.maximum(ye - LE_W, 0.0)
		poly = [(x, side * yi) for x, yi in zip(xs, inner)] + [(x, side * (y + 0.05)) for x, y in zip(xs[::-1], ye[::-1])]
		band = cq.Workplane("XY", origin=(0, 0, -1500)).polyline([(p[0] * MM, p[1] * MM) for p in poly]).close().extrude(2500).val()
		strip = oml.intersect(band)
		x0 = x_start
		while x0 < L - 1e-3:
			x1 = min(x0 + LE_SEG, L)
			seg = strip.intersect(slab(x0 + 0.5 * LE_GAP, x1 - 0.5 * LE_GAP))
			if seg.Volume() > 1.0:
				segs.append(seg)
			x0 = x1
	return segs


def build():
	"""dict of part lists: name -> [(solid, material)]"""
	print("building: the OML, the skin's outer surface, the IML ...", flush=True)
	oml = C.body_oml()
	outer, x_out = shell_solid(C_T_BLANKET(), C_T_TILE(), Lm.T_BASE - Lm.T_SKIN)
	iml = Lm.iml_solid()
	x_iml = Lm.iml_start()
	shell = outer.cut(iml)
	xb = L - Lm.T_BASE
	parts = {}
	parts["base bulkhead"] = [(shell.intersect(slab(xb - 1e-4, L)), "CFRP sandwich bulkhead")]
	skin = shell.cut(slab(xb - 1e-4, L))
	parts["skin (upper and lower)"] = [(skin.intersect(slab(x_iml, L)), "CFRP sandwich skin")]
	parts["nose assembly (hot structure)"] = [(oml.intersect(slab(0.0, x_iml)), "C/SiC")]
	print("frames ...", flush=True)
	keep = equipment_keepout()
	parts["frames"] = [(frame(n, x, k, keep), "CFRP sandwich bulkhead" if k == "bulkhead" else "CFRP ring frame") for n, x, k in FRAMES]
	keep_u = equipment_keepout(legs=False)
	parts["gear-bay walls"] = [(w.intersect(iml).cut(keep_u), "CFRP bay wall (3 mm laminate)") for w in bay_walls()]
	print("leading edges ...", flush=True)
	parts["leading-edge segments"] = [(s, "C/SiC") for s in leading_edges(oml, x_iml)]
	return parts, dict(oml=oml, outer=outer, iml=iml, x_iml=x_iml, keep=keep)


def C_T_BLANKET():
	return Lm.T_BLANKET


def C_T_TILE():
	return Lm.T_TILE


# ------------------------------------------------------------------------------------------------ mass
NONOPT = 1.20                    # joints, doublers, inserts, fasteners, sealant on the CAD's clean parts (ASSUMED)
FITTINGS = [                     # (item, kg): ASSUMED, not yet in CAD
	("launch-adapter ring on the base bulkhead (Ti, 8 bolts)", 2.0),
	("elevon and body-flap hinge fittings (Ti, 6)", 0.9),
	("rudder and fin attach fittings (Ti, 4)", 0.8),
	("hoist and handling points (4)", 0.4),
	("equipment brackets and shelves (8 % of 75 kg of units)", 6.0),
	("access-panel edge members and fasteners (upper skin)", 1.5),
]
MGA = 0.25                       # mass growth allowance at this maturity (AIAA S-120A gives 20-35 % at conceptual design)
TILE_KG_M2, BLANKET_KG_M2 = 7.0, 2.0


def split_areas(oml):
	"""OML wetted area below and above (by the face normals' z), without the base"""
	lo = up = 0.0
	for f in oml.Faces():
		n = f.normalAt()
		if abs(n.x) > 0.99 and f.Center().x > (L - 1e-3) * MM:
			continue
		P, T = C.tessellate(f, 1.0)
		if not len(T):
			continue
		a = P[T[:, 1]] - P[T[:, 0]]
		b = P[T[:, 2]] - P[T[:, 0]]
		cr = np.cross(a, b)
		ar = 0.5 * np.linalg.norm(cr, axis=1)
		nz = cr[:, 2] / np.maximum(2 * ar, 1e-12)
		sgn = 1.0 if f.Center().z * 0 == 0 else 1.0
		# the triangles' winding follows the face: orient by comparing with the face normal at its centre
		if np.dot(cr.sum(0), [n.x, n.y, n.z]) < 0:
			nz = -nz
		lo += ar[nz < 0].sum()
		up += ar[nz >= 0].sum()
	return lo, up


def le_length():
	xs = np.linspace(0, L, 400)
	ye = np.array([C.edge_y(x) for x in xs])
	return 2 * np.sum(np.hypot(np.diff(xs), np.diff(ye)))


def mass_rows(parts, g):
	rows = []
	for k in ("skin (upper and lower)", "base bulkhead", "frames", "gear-bay walls"):
		for s_, mat in parts[k]:
			rows.append(("structure", k if len(parts[k]) == 1 else "%s (%s)" % (k, mat.split()[1]), s_.Volume() / 1e9 * MAT[mat][0]))
	clean = sum(r[2] for r in rows)
	rows.append(("structure", "non-optimum: joints, doublers, inserts, fasteners (%.0f %%)" % (100 * (NONOPT - 1)), clean * (NONOPT - 1)))
	for n, m in FITTINGS:
		rows.append(("structure", n, m))
	lo, up = split_areas(g["oml"])
	ale = sum(s_.Area() for s_, _ in parts["leading-edge segments"]) / 1e6
	anose = sum(s_.Area() for s_, _ in parts["nose assembly (hot structure)"]) / 1e6
	# the segments' and the nose's outer faces are about half their closed area; the tiles stop where they start
	ale_out, anose_out = 0.5 * ale, 0.5 * anose
	rows.append(("thermal protection", "lower-surface tiles (%.2f m2 at %.0f kg/m2)" % (lo - 0.5 * ale_out - 0.5 * anose_out, TILE_KG_M2),
	             (lo - 0.5 * ale_out - 0.5 * anose_out) * TILE_KG_M2))
	rows.append(("thermal protection", "upper-surface blankets (%.2f m2 at %.0f kg/m2)" % (up - 0.5 * ale_out - 0.5 * anose_out, BLANKET_KG_M2),
	             (up - 0.5 * ale_out - 0.5 * anose_out) * BLANKET_KG_M2))
	lle = le_length()
	rows.append(("thermal protection", "leading-edge segments (C/SiC, %d, %.2f m2 x %.0f mm)" % (len(parts["leading-edge segments"]), ale_out, 1000 * T_CSIC),
	             ale_out * T_CSIC * MAT["C/SiC"][0]))
	rows.append(("thermal protection", "leading-edge fittings and insulation (%.1f m of edge at %.2f kg/m)" % (lle, LE_ATTACH), lle * LE_ATTACH))
	rows.append(("thermal protection", "nose assembly (C/SiC shell, %.2f m2 x %.0f mm, with its cap)" % (anose_out, 1000 * T_CSIC),
	             anose_out * T_CSIC * MAT["C/SiC"][0] + 0.3))
	return rows, dict(lo=lo, up=up, le_len=lle)


# ------------------------------------------------------------------------------------------------ loads
T_FACE = 0.0005                  # one face sheet [m]
E_FACE, S_ALLOW = 50e9, 300e6    # quasi-isotropic IM7/BMI face: modulus; allowable at 150 C, after impact (ASSUMED)
H_CORE = Lm.T_SKIN - 2 * T_FACE


def section_props(x):
	"""the skin at station x as a thin wall (the two faces carry the axial load): area, centroid z, I about y, extremes"""
	poly = section_poly(x, 0.0)
	P = np.vstack([poly, poly[:1]])
	d = np.diff(P, axis=0)
	ds = np.hypot(d[:, 0], d[:, 1])
	zm = 0.5 * (P[1:, 1] + P[:-1, 1])
	t = 2 * T_FACE
	A = np.sum(ds) * t
	zc = np.sum(zm * ds) * t / A
	I = np.sum(((zm - zc) ** 2 + d[:, 1] ** 2 / 12) * ds) * t
	return A, zc, I, P[:, 1].max() - zc, zc - P[:, 1].min()


def mass_points():
	pts, w = [], []
	for name, m, p, ww, grp in V.mass_budget():
		p = np.atleast_2d(np.asarray(p, float))
		if p.shape[1] != 3:
			p = np.array([[float(p.ravel()[0]), 0.0, -0.3]])
		ww = np.asarray(ww, float).ravel() if np.ndim(ww) else np.array([1.0])
		if ww.size != len(p):
			ww = np.ones(len(p))
		pts.append(p), w.append(m * ww / ww.sum())
	return np.vstack(pts), np.concatenate(w)


def loads():
	"""bending and axial stress in the skin's faces along the body, launch and landing; panel pressure checks"""
	P, m = mass_points()
	M = m.sum()
	g0 = 9.80665
	xs = np.linspace(FRAMES[0][1] + 0.02, L - 0.05, 60)          # ahead of F1 the tungsten fills the section and carries it
	out = {"mass": M}
	# launch: mounted at the base, nose up; 4.5 g axial and 1.5 g lateral; x 1.25 for the dynamic part (ASSUMED), x 1.5 ultimate
	nx, nz, fs = 4.5 * 1.25, 1.5 * 1.25, 1.5
	sl = []
	for x in xs:
		f = P[:, 0] < x
		mf = m[f].sum()
		Mb = nz * g0 * np.sum(m[f] * (x - P[f, 0]))
		A, zc, I, cu, cl = section_props(x)
		sl.append((x, fs * (nx * g0 * mf / A + Mb * max(cu, cl) / I) / 1e6, Mb))
	out["launch"] = np.array(sl)
	# landing: 3 g, reactions on the nose skid and the mains in proportion to the CG; x 1.5 ultimate
	xn, xm = V.GEAR["nose"][0], V.GEAR["main"][0]
	xcg = np.sum(m * P[:, 0]) / M
	Rn = 3 * g0 * M * (xm - xcg) / (xm - xn)
	Rm = 3 * g0 * M - Rn
	ld = []
	for x in xs:
		f = P[:, 0] < x
		Mb = -3 * g0 * np.sum(m[f] * (x - P[f, 0])) + (Rn * (x - xn) if x > xn else 0.0) + (Rm * (x - xm) if x > xm else 0.0)
		A, zc, I, cu, cl = section_props(x)
		ld.append((x, fs * abs(Mb) * max(cu, cl) / I / 1e6, Mb))
	out["landing"] = np.array(ld)
	out["reactions"] = (Rn, Rm, xcg)
	# pressure on a lower panel: ultimate 1.5 x 7.4 kPa (TAEM's peak dynamic pressure, Cp 1 as an upper bound);
	# the biggest panel: 0.54 m between F2 and F3, 0.30 m across between the gear-bay walls and the edge closeout
	q, a, b = 1.5 * 7400.0, 0.54, 0.30
	D = E_FACE * T_FACE * (H_CORE + T_FACE) ** 2 / 2
	beta, alpha = 0.0906, 0.01013                           # simply supported plate, a/b = 1.8 (Timoshenko)
	sig = beta * q * b ** 2 / (T_FACE * (H_CORE + T_FACE))
	w = alpha * (q / 1.5) * b ** 4 / D
	out["panel"] = (sig / 1e6, 1000 * w, a, b)
	# compression buckling of the same panel, simply supported sandwich, and face wrinkling (honeycomb E 0.5, G 0.2 GPa)
	Ncr = 4 * math.pi ** 2 * D / b ** 2
	out["buckling"] = Ncr / (2 * T_FACE) / 1e6
	out["wrinkling"] = 0.5 * (E_FACE * 0.5e9 * 0.2e9) ** (1 / 3) / 1e6
	return out


# ------------------------------------------------------------------------------------------------ fit
def _in_units(P, pad=UNIT_PAD):
	import wr_gear as G
	hit = np.zeros(len(P), bool)
	for u in units():
		hit |= G.inside_unit(P, u, pad)
	return hit


def frame_depth(x, n=121):
	"""the depth each ring frame keeps, skin inward, around its perimeter once the units are cut out: (y, side, depth)"""
	y, zu, zl = Lm.iml_section(x)
	k = np.linspace(0, len(y) - 1, n).astype(int)
	out = []
	for yv, zt, zb in zip(y[k], zu[k], zl[k]):
		for side, z0, sg in (("upper", zt, -1.0), ("lower", zb, 1.0)):
			d = 0.0
			for dd in np.arange(0.001, FRAME_H + 1e-9, 0.001):
				P = np.array([[x + e * 0.5 * FRAME_W, yv, z0 + sg * dd] for e in (-1, 0, 1)])
				if (zt - zb) < 2 * dd:                           # the frame fills the section here
					d = FRAME_H
					break
				if _in_units(P).any():
					break
				d = dd
			out.append((yv, side, d))
	return out


def wall_sweep(parts, n=12):
	"""the bay walls against the legs along their folds"""
	import wr_gear as G
	out = set()
	walls = [s_ for s_, _ in parts["gear-bay walls"]]
	for lg in G.legs():
		for st in np.linspace(0.0, 1.0, n + 1):
			for name, s_, m in lg.parts(st):
				if name.startswith(("trunnion", "pivot pin", "uplock", "lock strut anchor")):
					continue                                          # mounted on the walls or the frame
				for j, w in enumerate(walls):
					v = w.intersect(s_).Volume()
					if v > 50.0:                                      # mm3
						out.add("%s: %s at %.0f %% (%.0f mm3)" % (lg.name, name, 100 * st, v))
	return sorted(out)


def clashes(parts):
	"""structure parts that run into a unit (the frames are cut around them by construction)"""
	import wr_gear as G
	out = []
	for k in ("gear-bay walls", "base bulkhead", "skin (upper and lower)"):
		for j, (s_, m) in enumerate(parts[k]):
			P, _ = C.tessellate(s_, 0.5)
			for u in units():
				if u["group"] in ("nose gear", "main gear"):
					continue
				if G.inside_unit(P, u, 0.0).any():
					out.append("%s %d / %s" % (k, j, u["name"]))
	return out


# ------------------------------------------------------------------------------------------------ figures
def _mid_z(x, y):
	ys, zs = C.lower_zy(x)
	return 0.5 * (C.upper_z(y) + float(np.interp(y, ys, zs)))


def split_mesh(solid, tol=1.0):
	"""a solid's triangles split into those above and below the OML's mid-surface: (P, T_upper, T_lower)"""
	P, T = C.tessellate(solid, tol)
	c = P[T].mean(1)
	xs = np.linspace(0.0, L, 141)
	mids = []
	for x in xs:
		ye = max(C.edge_y(x), 1e-3)
		yy = np.linspace(-ye, ye, 41)
		mids.append((yy, np.array([_mid_z(x, v) for v in yy])))
	up = np.zeros(len(T), bool)
	for k, (x, y, z) in enumerate(c):
		j = int(np.clip(round(x / L * 140), 0, 140))
		yy, mz = mids[j]
		up[k] = z > np.interp(y, yy, mz)
	return P, T[up], T[~up]


def tile_lines(x0, pitch=0.15, colour=(0.62, 0.62, 0.64)):
	"""the tile joints on the lower surface: stations every pitch, and lines of constant y every pitch"""
	out = []
	for x in np.arange(x0 + pitch, L - 0.01, pitch):
		ye = C.edge_y(x) - LE_W
		if ye < 0.02:
			continue
		ys, zs = C.lower_zy(x)
		yy = np.linspace(-ye, ye, 60)
		out.append((np.stack([np.full(60, x), yy, np.interp(yy, ys, zs) - 0.001], 1), colour, 1.0))
	for yv in np.arange(-0.45, 0.46, pitch):
		pts = []
		for x in np.linspace(x0, L - 0.005, 120):
			if abs(yv) < C.edge_y(x) - LE_W:
				ys, zs = C.lower_zy(x)
				pts.append((x, yv, float(np.interp(yv, ys, zs)) - 0.001))
		if len(pts) > 2:
			out.append((np.array(pts), colour, 1.0))
	return out


def render_build(parts, g, path):
	import cad_render as R
	col = lambda m: MAT[m][1]
	mesh = lambda s_, c, op=1.0, tol=0.8: (*C.tessellate(s_, tol), c, op)
	frames = [mesh(s_, col(m)) for s_, m in parts["frames"]] + [mesh(s_, col(m)) for s_, m in parts["gear-bay walls"]] + \
	         [mesh(s_, col(m)) for s_, m in parts["base bulkhead"]]
	P, Tu, Tl = split_mesh(parts["skin (upper and lower)"][0][0])
	lower = (P, Tl, MAT["CFRP sandwich skin"][1], 1.0)
	upper = (P, Tu, (0.42, 0.43, 0.46), 1.0)
	units_m = [(*Lm.unit_mesh(u), tuple(u.get("colour", (0.85, 0.85, 0.87))) if isinstance(u.get("colour"), (list, tuple)) else (0.86, 0.86, 0.88), 1.0)
	           for u in units() if u["group"] not in ("nose gear", "main gear")]
	import wr_gear as G
	gear = [(*C.tessellate(s_, 0.6), G.MAT[m][1], 1.0) for lg in G.legs() for _, s_, m in lg.parts(1.0)]
	nose = [mesh(s_, col(m)) for s_, m in parts["nose assembly (hot structure)"]]
	les = [mesh(s_, col(m)) for s_, m in parts["leading-edge segments"]]
	Po, To_u, To_l = split_mesh(g["oml"], 1.0)
	tiles = (Po, To_l, (0.13, 0.13, 0.15), 1.0)
	blank = (Po, To_u, (0.93, 0.93, 0.90), 1.0)
	lines = Lm.oml_lines()
	v_above = ((-0.9, -1.0, 1.1), (0, 0, 1))
	imgs = [R.crop(R.render_view(frames + nose, v_above, lines=lines)),
	        R.crop(R.render_view(frames + nose + [lower], v_above, lines=lines)),
	        R.crop(R.render_view(frames + nose + [lower] + units_m + gear, v_above, lines=lines)),
	        R.crop(R.render_view([tiles, blank] + les + nose, ((-0.9, -1.0, -0.9), (0, 0, 1)), lines=tile_lines(g["x_iml"])))]
	titles = ["1. Frames, bulkheads and gear-bay walls on the assembly jig",
	          "2. Lower skin bonded on (the tiles' substrate, one piece)",
	          "3. Equipment and gear installed from above",
	          "4. Upper panels bolted, tiles bonded, leading edges bolted on (from below)"]
	R.sheet(imgs, titles, path, suptitle="How the waverider's structure goes together (lv/wr_struct.py)",
	        notes="Blue: CFRP frames, bulkheads and bay walls. Dark grey: CFRP sandwich skin. Light grey: units of layout 4. "
	              "Black: tiles (150 mm joints drawn); white: blankets; tan: C/SiC nose and leading-edge segments.")


def plot_section(parts, g, path, x=FRAMES[3][1]):
	"""the structure cut at a station, and the wall build-up of the lower surface"""
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	from matplotlib.patches import Rectangle
	fig, (ax, bx) = plt.subplots(1, 2, figsize=(13.0, 5.2), gridspec_kw=dict(width_ratios=[2.2, 1]))
	U, Lo = C.section_points(x, 201)
	ax.fill(np.concatenate([U[:, 1], Lo[::-1, 1]]), np.concatenate([U[:, 2], Lo[::-1, 2]]), color=(0.13, 0.13, 0.15), lw=0)
	def sec(t_up, t_lo):
		keep = Lm.T_UP, Lm.T_LO
		Lm.T_UP, Lm.T_LO = t_up, t_lo
		try:
			return Lm.iml_section(x)
		finally:
			Lm.T_UP, Lm.T_LO = keep
	yo, zuo, zlo = sec(Lm.T_BLANKET, Lm.T_TILE)
	ax.fill(np.concatenate([yo, yo[::-1]]), np.concatenate([zuo, zlo[::-1]]), color=(0.93, 0.93, 0.90), lw=0)
	# blankets show white on top: redraw the upper TPS band in light
	ax.fill(np.concatenate([U[:, 1], yo[::-1]]), np.concatenate([U[:, 2], zuo[::-1]]), color=(0.88, 0.88, 0.84), lw=0)
	ax.fill(np.concatenate([yo, yo[::-1]]), np.concatenate([zuo, zlo[::-1]]), color=MAT["CFRP sandwich skin"][1], lw=0)
	yi, zui, zli = Lm.iml_section(x)
	ax.fill(np.concatenate([yi, yi[::-1]]), np.concatenate([zui, zli[::-1]]), color="white", lw=0)
	fsol = next(s_ for (s_, m), f in zip(parts["frames"], FRAMES) if abs(f[1] - x) < 1e-6)
	Pf, Tf = C.tessellate(fsol, 0.3)
	from matplotlib.collections import PolyCollection
	ax.add_collection(PolyCollection(Pf[Tf][:, :, 1:], facecolors=[MAT["CFRP ring frame"][1]], edgecolors="none", zorder=2))
	for u in units():
		if u["group"] in ("nose gear", "main gear"):
			continue                                              # the layout's bay boxes: the real legs are dashed
		c, sz = np.asarray(u["at"]), u["size"]
		if u["shape"] == "box":
			if abs(c[0] - x) < 0.5 * sz[0] + 0.03:
				ax.add_patch(Rectangle((c[1] - sz[1] / 2, c[2] - sz[2] / 2), sz[1], sz[2], fc=(0.86, 0.86, 0.88), ec="0.4", lw=0.8))
				ax.text(c[1], c[2], u["name"].split("(")[0].strip()[:18], fontsize=6.5, ha="center", va="center", color="0.2")
		else:
			d = sz if u["shape"] == "sphere" else sz[0]
			half = 0.5 * d if u["shape"] == "sphere" else 0.5 * sz[1]
			if abs(c[0] - x) < half:
				r = 0.5 * d if u["shape"] == "capsule" else math.sqrt(max(0.25 * d * d - (c[0] - x) ** 2, 0))
				ax.add_patch(plt.Circle((c[1], c[2]), r, fc=(0.86, 0.86, 0.88), ec="0.4", lw=0.8))
	import wr_gear as G
	for lg in G.legs()[:2]:
		ax.add_patch(Rectangle((lg.pivot[1] - 0.045, lg.pivot[2] - 0.045), 0.09, 0.07, fc="none", ec=(0.2, 0.35, 0.7), lw=1.0, ls="--"))
	ax.set_aspect("equal")
	ax.set_xlabel("y [m]")
	ax.set_ylabel("z [m]")
	ax.set_title("Section at x = %.2f m (frame F4, the main skids' frame, as cut around the units): tiles black, blankets light,\n"
	             "skin grey, frame blue; dashed: the stowed main skids" % x, fontsize=9.5)
	# the wall build-up
	layers = [("coating (reaction-cured glass, black, 0.3 mm)", 0.3, (0.05, 0.05, 0.05)),
	          ("silica tile (LI-900 class, 144 kg/m3)", 33.2, (0.22, 0.22, 0.24)),
	          ("RTV bond, 0.2 mm", 0.2, (0.85, 0.35, 0.2)),
	          ("strain-isolation pad (Nomex felt, 4 mm)", 4.0, (0.95, 0.85, 0.45)),
	          ("RTV bond + filler bar level, 2.3 mm", 2.3, (0.85, 0.35, 0.2)),
	          ("CFRP face, 4 plies IM7/BMI, 0.5 mm", 0.5, (0.15, 0.15, 0.17)),
	          ("aluminium honeycomb, 11 mm", 11.0, (0.82, 0.82, 0.78)),
	          ("CFRP face, 0.5 mm", 0.5, (0.15, 0.15, 0.17))]
	zz = 0.0
	for name, t, c in layers:
		bx.add_patch(Rectangle((0, zz - t), 1.0, t, fc=c, ec="0.3", lw=0.5))
		bx.text(1.05, zz - 0.5 * t, "%s" % name, fontsize=7.5, va="center")
		zz -= t
	bx.plot([0, 1], [-40, -40], color="0.2", lw=0.8, ls=":")
	bx.text(-0.05, -20, "40 mm\nthermal\nprotection", fontsize=7.5, ha="right", va="center")
	bx.text(-0.05, -46, "12 mm\nskin", fontsize=7.5, ha="right", va="center")
	bx.set_xlim(-0.55, 3.3)
	bx.set_ylim(zz - 2, 2)
	bx.set_axis_off()
	bx.set_title("The lower wall, outside to inside (to scale in depth)", fontsize=9.5)
	fig.tight_layout()
	fig.savefig(path, dpi=110)
	plt.close(fig)


def write_step(parts, path):
	asm = cq.Assembly()
	for k, lst in parts.items():
		for j, (s_, m) in enumerate(lst):
			asm.add(s_, name="%s %d" % (k, j), color=cq.Color(*MAT[m][1]))
	asm.save(path)


if __name__ == "__main__":
	parts, g = build()
	rows, ar = mass_rows(parts, g)
	for grp, n, m in rows:
		print("  %-20s %-75s %6.2f kg" % (grp, n, m))
	st = sum(r[2] for r in rows if r[0] == "structure")
	tp = sum(r[2] for r in rows if r[0] == "thermal protection")
	print("structure %.1f kg, with %.0f %% growth %.1f kg (budget 48.0); thermal protection %.1f kg (budget 30.5)" % (st, 100 * MGA, st * (1 + MGA), tp))
	print("OML areas: lower %.2f m2, upper %.2f m2; leading edges %.2f m" % (ar["lo"], ar["up"], ar["le_len"]))
	ld = loads()
	print("mass in the loads model %.1f kg" % ld["mass"])
	k = np.argmax(ld["launch"][:, 1])
	print("launch: peak face stress %.0f MPa ultimate at x %.2f (bending %.0f N m)" % (ld["launch"][k, 1], ld["launch"][k, 0], ld["launch"][k, 2]))
	k = np.argmax(ld["landing"][:, 1])
	print("landing: reactions nose %.0f N, mains %.0f N (CG x %.3f); peak face stress %.0f MPa at x %.2f (bending %.0f N m)" % (
		*ld["reactions"], ld["landing"][k, 1], ld["landing"][k, 0], ld["landing"][k, 2]))
	print("panel %.2f x %.2f m: face stress %.0f MPa ultimate, deflection %.2f mm at limit; buckling %.0f MPa, wrinkling %.0f MPa (allowable %.0f)" % (
		ld["panel"][2], ld["panel"][3], ld["panel"][0], ld["panel"][1], ld["buckling"], ld["wrinkling"], S_ALLOW / 1e6))
	for n, x, k in FRAMES:
		if k != "ring":
			continue
		fd = frame_depth(x)
		dep = np.array([d for _, _, d in fd])
		lo = [(y, d) for y, sd, d in fd if sd == "lower"]
		yg = 0.0 if "nose" in n else 0.19
		near = [d for y, d in lo if abs(abs(y) - yg) < 0.06]
		print("%s at x %.2f: full %.0f mm depth on %.0f %% of the perimeter; least %.0f mm; on the floor within 60 mm of the "
		      "skid (|y| %.2f): least %.0f mm" % (n, x, 1000 * FRAME_H, 100 * np.mean(dep >= FRAME_H - 1e-6), 1000 * dep.min(), yg,
		                                         1000 * min(near) if near else float("nan")))
	print("clashes with the units: %s" % (clashes(parts) or "none"))
	print("bay walls against the folding legs: %s" % (wall_sweep(parts) or "none"))
	write_step(parts, os.path.join(C.CAD_DIR, "wr_structure.step"))
	import gzip, shutil
	with open(os.path.join(C.CAD_DIR, "wr_structure.step"), "rb") as fi, gzip.open(os.path.join(C.CAD_DIR, "wr_structure.step.gz"), "wb", 9) as fo:
		shutil.copyfileobj(fi, fo)
	plot_section(parts, g, os.path.join(DOCS, "wr_struct_section.png"))
	render_build(parts, g, os.path.join(DOCS, "wr_struct_build.png"))
