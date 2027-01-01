#!/usr/bin/env python3
"""The waverider as a solid model (step 23, README chapter 27): from the aerodynamic surface to CAD.

Step 1 of the mechanical design: the outer mould line (OML). The OML is the surface the air sees. Everything the
aerodynamics, heating and control chapters computed was computed on it, so the CAD model starts from exactly the
same surface arrays (lv/wr_vehicle.py: UP, LO and the leading edge), and the first job is to check that the solid
is the same vehicle: volume, wetted area, planform, depth along the body.

How the solid is built (CadQuery on the OpenCASCADE kernel, the kernel FreeCAD uses):
- the body is cut into cross-sections at constant x (stations). Each section has an upper curve (a free-stream
  surface: its height depends on y only) and a lower curve (the cone-flow streamlines, interpolated at the
  station), meeting at the two leading-edge points of the station. One B-spline surface is fitted through all the
  upper curves, one through all the lower curves (both collapse to a point at the nose); the two are sewn along the
  leading edges, the free boundary they leave at the base is closed by a flat face, and the shell becomes a solid.
  (A loft through the 48 section wires was tried first: an invalid solid, booleans of 80 s each);
- near the tips the step-18 surface folds: lower streamlines run outboard of the leading edge and come out above the
  upper surface (trim_fold, fold_extent). The solid keeps at least T_MIN of thickness there;
- the elevons and the body flap are the lower skin aft of the hinge line (as in the aerodynamic model, where they
  are the lower-surface panels behind X_HINGE): the skin is the body minus a copy raised by T_FLAP, each flap is
  that skin inside a box behind the hinge over its span, and is cut out of the body (leaving its cove);
- the fins are thin plates (hexagonal section, T_FIN thick) on the upper surface, split at the rudder hinge line.

At this stage the edges are sharp (the 40 mm leading-edge radius of the heating model is a later step, with the
leading-edge parts), there are no gaps at the hinges and nothing inside: a mould line, not yet a structure.

Frames as in lv/wr_vehicle.py: structural x aft from the nose, y right, z up [m]. STEP files are in millimetres
(the CAD convention), the report in metres.

  PYTHONPATH=.cadlib python3 lv/wr_cad.py           # build, check against wr_vehicle, write cad/*.step, render
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, ".cadlib"))

import cadquery as cq  # noqa: E402
from OCP.BRepBuilderAPI import (BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeSolid, BRepBuilderAPI_MakeVertex,  # noqa: E402
                                 BRepBuilderAPI_Sewing)
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections  # noqa: E402
from OCP.GeomAbs import GeomAbs_C2  # noqa: E402
from OCP.GeomAPI import GeomAPI_PointsToBSplineSurface  # noqa: E402
from OCP.ShapeAnalysis import ShapeAnalysis_FreeBounds  # noqa: E402
from OCP.ShapeFix import ShapeFix_Face, ShapeFix_Shape, ShapeFix_Solid  # noqa: E402
from OCP.TColgp import TColgp_Array2OfPnt  # noqa: E402
from OCP.TopAbs import TopAbs_WIRE  # noqa: E402
from OCP.TopExp import TopExp_Explorer  # noqa: E402
from OCP.TopoDS import TopoDS  # noqa: E402
from OCP.gp import gp_Dir, gp_Pln, gp_Pnt  # noqa: E402

import waverider as W  # noqa: E402
import wr_vehicle as V  # noqa: E402

CAD_DIR = os.path.join(ROOT, "cad")
MM = 1000.0
N_SEC = 48                      # stations along the body
N_PTS = 31                      # points per section curve (upper and lower each)
X0 = 0.004                      # first station [m] (the loft starts from the nose vertex at x = 0)
T_FLAP = 0.030                  # flap thickness [m] (ASSUMED: a stiffened CFRP panel with its tiles)
T_FIN = 0.016                   # fin thickness [m] (ASSUMED: about 3 % of the root chord)
T_MIN = 0.005                   # minimum body thickness where the aerodynamic surface folds (see trim_fold) [m]
W_TAPER = 0.020                 # ... tapering to zero over this distance from the leading edge [m]

WR = V.WR
LE = V.UP[:, 0]                 # leading edge, rows from the left tip (x, y, z)
JC = LE.shape[0] // 2           # the centre row
NOSE = LE[JC]


# ------------------------------------------------------------------------------------------ the sections
def edge_y(x):
	"""half-span of the station: |y| where the leading edge passes station x"""
	xl, yl = LE[JC:, 0], LE[JC:, 1]                           # right half, x increasing outward
	return float(np.interp(x, xl, yl))


def upper_z(y):
	return float(np.interp(abs(y), LE[JC:, 1], LE[JC:, 2]))


def lower_zy(x):
	"""the lower surface at station x as (y, z) samples, edges included, sorted by y"""
	ye = edge_y(x)
	ys, zs = [-ye, ye], [upper_z(ye), upper_z(ye)]
	for j in range(V.LO.shape[0]):
		row = V.LO[j]
		if row[0, 0] < x - 1e-4:
			y = float(np.interp(x, row[:, 0], row[:, 1]))
			if abs(y) < ye - 1e-4:                                # streamlines drift outward: keep them inside the edge
				ys.append(y), zs.append(float(np.interp(x, row[:, 0], row[:, 2])))
	o = np.argsort(ys)
	return np.array(ys)[o], np.array(zs)[o]


def trim_fold(y, ye, zu, zl):
	"""the fold: near the tips, the step-18 surface's lower streamlines run outboard of the leading edge and come out
	above the upper surface (negative thickness, up to 7 cm at the base). A solid cannot do that: keep the lower surface
	at least T_MIN below the upper one, tapering to zero at the edge"""
	t = T_MIN * np.clip((ye - np.abs(y)) / W_TAPER, 0.0, 1.0)
	return np.minimum(zl, zu - t)


def fold_extent(xs=None):
	"""where the untrimmed surface has negative thickness: per station, the half-span band [m] and the worst [m]"""
	xs = np.arange(1.4, V.LENGTH + 1e-9, 0.05) if xs is None else xs
	out = []
	for x in xs:
		ye = edge_y(x)
		y = ye * np.sin(np.linspace(-0.5 * math.pi, 0.5 * math.pi, 201))
		zu = np.array([upper_z(v) for v in y])
		ly, lz = lower_zy(x)
		t = zu - np.interp(y, ly, lz)
		neg = t < -1e-4
		out.append((x, float(ye - np.abs(y[neg]).min()) if neg.any() else 0.0, float(-t.min()) if neg.any() else 0.0))
	return out


def section_points(x, n=N_PTS):
	"""upper and lower curves of station x, n points each from the left edge to the right edge"""
	ye = edge_y(x)
	y = ye * np.sin(np.linspace(-0.5 * math.pi, 0.5 * math.pi, n))   # clustered at the edges, where curvature is
	zu = np.array([upper_z(v) for v in y])
	ly, lz = lower_zy(x)
	zl = np.interp(y, ly, lz)
	zl = trim_fold(y, ye, zu, zl)
	zl[0] = zl[-1] = zu[0]
	U = np.stack([np.full(n, x), y, zu], -1)
	L = np.stack([np.full(n, x), y, zl], -1)
	return U, L


def _vec(p):
	return cq.Vector(*(np.asarray(p, float) * MM))


def _station_law(t):
	"""stations closer together at the nose, where the sections grow fastest"""
	return X0 + (V.LENGTH - X0) * t ** 1.6


def loft(wires, nose=None, solid=True):
	b = BRepOffsetAPI_ThruSections(solid, False, 1e-6)
	if nose is not None:
		b.AddVertex(BRepBuilderAPI_MakeVertex(gp_Pnt(*(np.asarray(nose, float) * MM))).Vertex())
	for w in wires:
		b.AddWire(w.wrapped)
	b.CheckCompatibility(False)
	b.Build()
	return cq.Solid(b.Shape())


# ------------------------------------------------------------------------------------------ the parts
def _grid_face(G):
	"""a B-spline surface fitted through a grid of points (stations x points), as a face"""
	a = TColgp_Array2OfPnt(1, G.shape[0], 1, G.shape[1])
	for i in range(G.shape[0]):
		for j in range(G.shape[1]):
			a.SetValue(i + 1, j + 1, gp_Pnt(*(G[i, j] * MM)))
	srf = GeomAPI_PointsToBSplineSurface(a, 3, 8, GeomAbs_C2, 1e-3).Surface()
	return BRepBuilderAPI_MakeFace(srf, 1e-6).Face()


def body_grids():
	"""upper and lower point grids (stations x points), the first row collapsed to the nose"""
	xs = _station_law(np.linspace(0.0, 1.0, N_SEC))
	UU, LL = zip(*[section_points(x) for x in xs])
	nose = np.repeat(NOSE[None, None, :], N_PTS, 1)
	return np.concatenate([nose, np.array(UU)]), np.concatenate([nose, np.array(LL)])


def body_oml(tol=0.05):
	"""the body: upper and lower surfaces fitted to the station grids, sewn along the leading edge, closed by the flat
	base (built on the plane x = LENGTH from the free boundary the two surfaces leave), made a solid"""
	GU, GL = body_grids()
	return closed_solid(GU, GL, V.LENGTH, tol)


def closed_solid(GU, GL, x_base, tol=0.05):
	"""a solid from an upper and a lower point grid (stations x points, sharing their end points, the first row
	collapsed to a point) and a flat base at x_base"""
	sw = BRepBuilderAPI_Sewing(tol)
	sw.Add(_grid_face(GU)), sw.Add(_grid_face(GL))
	sw.Perform()
	fb = ShapeAnalysis_FreeBounds(sw.SewedShape(), tol, False, False)
	ex = TopExp_Explorer(fb.GetClosedWires(), TopAbs_WIRE)
	base_wire = TopoDS.Wire_s(ex.Current())
	pln = gp_Pln(gp_Pnt(x_base * MM, 0, 0), gp_Dir(1, 0, 0))
	sf = ShapeFix_Face(BRepBuilderAPI_MakeFace(pln, base_wire, True).Face())
	sf.Perform()
	sw2 = BRepBuilderAPI_Sewing(tol)
	sw2.Add(sw.SewedShape()), sw2.Add(sf.Face())
	sw2.Perform()
	fix = ShapeFix_Solid(BRepBuilderAPI_MakeSolid(TopoDS.Shell_s(sw2.SewedShape())).Solid())
	fix.Perform()
	shp = ShapeFix_Shape(fix.Solid())
	shp.Perform()
	return cq.Solid(shp.Shape())


def flaps(body, t=T_FLAP):
	"""the elevons and the body flap: the body's lower skin, t deep (vertically), aft of the hinge over each flap's span.
	The skin is the body minus the body raised by t, so the flaps are bounded by the body's own lower surface (a slab
	lofted between offset curves was tried first: its top only approximated the surface and the coves came out ragged)"""
	skin = body.cut(body.translate(cq.Vector(0, 0, t * MM)))
	out = {}
	for name, (y0, y1) in V.FLAPS.items():
		box = cq.Solid.makeBox((V.LENGTH - V.X_HINGE) * MM + 10.0, (y1 - y0) * MM, 1000.0,
		                       pnt=cq.Vector(V.X_HINGE * MM, y0 * MM, -1200.0))
		out[name] = skin.intersect(box)
	return out


def fin(side, t=T_FIN):
	"""fixed fin and rudder of one side (the fin a hexagonal plate cut square at the hinge, the rudder a wedge)"""
	fixed, rud = V.fin_geometry(side)
	r_le, rh, th, t_le = [np.asarray(q, float) for q in fixed]
	_, r_te, t_te, _ = [np.asarray(q, float) for q in rud]
	span = (t_le - r_le) - np.array([(t_le - r_le)[0], 0, 0])
	nrm = np.cross(span, [1.0, 0, 0])
	nrm /= np.linalg.norm(nrm)
	# fixed part: hexagonal-ish nose, square back at the hinge; extend 2 cm into the body so it unites with it
	down = -span / np.linalg.norm(span) * 0.02
	f_root = _fin_fixed_section(r_le + down, rh + down, nrm, t)
	f_tip = _fin_fixed_section(t_le, th, nrm, t)
	fx = loft([f_root, f_tip])
	r_root = _wedge_section(rh, r_te, nrm, t)
	r_tip = _wedge_section(th, t_te, nrm, t)
	return fx, loft([r_root, r_tip])


def _fin_fixed_section(le, hinge, nrm, t):
	c = hinge - le
	pts = [le, le + 0.25 * c + 0.5 * t * nrm, hinge + 0.5 * t * nrm, hinge - 0.5 * t * nrm, le + 0.25 * c - 0.5 * t * nrm]
	return cq.Wire.makePolygon([_vec(p) for p in pts], close=True)


def _wedge_section(hinge, te, nrm, t):
	pts = [hinge + 0.5 * t * nrm, te, hinge - 0.5 * t * nrm]
	return cq.Wire.makePolygon([_vec(p) for p in pts], close=True)


def build():
	"""all parts: dict name -> cq.Solid (mm)"""
	body = body_oml()
	parts = flaps(body)
	b = cq.Workplane().add(body)
	for name in V.FLAPS:
		b = b.cut(parts[name])
	for side, tag in ((1, "r"), (-1, "l")):
		fx, rd = fin(side)
		b = b.union(fx)
		parts["ru" + tag] = rd
	parts = {"body": b.val(), **parts}
	return body, parts


# ------------------------------------------------------------------------------------------ checks
def _depth_cad(solid, x):
	"""depth of the solid along the vertical line at (x, 0)"""
	bb = solid.BoundingBox()
	line = cq.Solid.makeBox(0.2, 0.2, (bb.zlen + 20.0), pnt=cq.Vector(x * MM - 0.1, -0.1, bb.zmin - 10.0))
	cut = line.intersect(solid)
	if not cut.Volume():
		return 0.0
	cb = cut.BoundingBox()
	return cb.zlen / MM


def _area(solid, which):
	"""area of the faces of the solid by role, from the face normals at their centres"""
	tot = 0.0
	for f in solid.Faces():
		n = f.normalAt()
		c = f.Center()
		if which == "base" and abs(n.x) > 0.99 and c.x > (V.LENGTH - 1e-3) * MM:
			tot += f.Area()
		elif which == "wetted" and not (abs(n.x) > 0.99 and c.x > (V.LENGTH - 1e-3) * MM):
			tot += f.Area()
	return tot / MM ** 2


def sections_volume(trim=True, n=400):
	"""the volume by integrating the section areas (an independent check of both the CAD and the panel mesh)"""
	xs = np.linspace(1e-3, V.LENGTH, n)
	A = []
	for x in xs:
		ye = edge_y(x)
		y = ye * np.sin(np.linspace(-0.5 * math.pi, 0.5 * math.pi, 201))
		zu = np.array([upper_z(v) for v in y])
		ly, lz = lower_zy(x)
		zl = np.interp(y, ly, lz)
		if trim:
			zl = trim_fold(y, ye, zu, zl)
		A.append(np.trapezoid(zu - zl, y))
	return float(np.trapezoid(A, xs))


def check(body, parts):
	"""the solid against the surfaces the aerodynamics used"""
	rows = []
	vol = body.Volume() / MM ** 3
	rows.append(("volume [m^3]", WR.volume, vol))
	rows.append(("volume, sections integrated [m^3]", sections_volume(trim=False), vol))
	rows.append(("wetted area, base excluded [m^2]", WR.wetted, _area(body, "wetted")))
	bb = body.BoundingBox()
	rows.append(("length [m]", V.LENGTH, bb.xlen / MM))
	rows.append(("span [m]", V.SPAN, bb.ylen / MM))
	rows.append(("base depth on the centreline [m]", WR.base_h, _depth_cad(body, V.LENGTH - 0.002)))
	for x in (0.30, 0.85, 1.45, 2.10):
		rows.append(("depth at x = %.2f m [m]" % x, V.thickness(x), _depth_cad(body, x)))
	c = body.Center()
	rows.append(("volume centroid x [m]", WR.centroid[0], c.x / MM))
	rows.append(("volume centroid z [m]", WR.centroid[2], c.z / MM))
	return rows


def report(rows, parts):
	print("The outer mould line: the CAD solid against the aerodynamic surfaces (lv/wr_vehicle.py)")
	print("%-38s %12s %12s %9s" % ("", "aero mesh", "CAD", "diff"))
	for name, a, b in rows:
		print("%-38s %12.4f %12.4f %8.2f%%" % (name, a, b, 100 * (b - a) / a if a else 0.0))
	print()
	print("the fold (step-18 surface, untrimmed): station, band inboard of the edge [m], worst negative thickness [m]")
	for x, band, neg in fold_extent()[::4]:
		print("  x %.2f   %.3f   %.3f" % (x, band, neg))
	print("volume with the fold trimmed, sections integrated: %.4f m^3" % sections_volume(trim=True))
	print()
	print("parts (CAD):")
	for name, s in parts.items():
		ok = s.isValid()
		print("  %-6s volume %8.2f l   valid %s" % (name, s.Volume() / 1e6, ok))


# ------------------------------------------------------------------------------------------ output
COLOURS = {"body": (0.92, 0.92, 0.90), "bf": (0.35, 0.55, 0.85), "elr": (0.85, 0.45, 0.30),
           "ell": (0.85, 0.45, 0.30), "rur": (0.40, 0.70, 0.45), "rul": (0.40, 0.70, 0.45)}


def write_step(parts, path):
	asm = cq.Assembly(name="waverider_oml")
	for name, s in parts.items():
		asm.add(s, name=name, color=cq.Color(*COLOURS.get(name, (0.7, 0.7, 0.7))))
	asm.save(path, exportType="STEP")


def tessellate(solid, tol=0.4):
	v, t = solid.tessellate(tol, 0.25)
	return np.array([[p.x, p.y, p.z] for p in v]) / MM, np.array(t)


def _parts_mesh(parts, offsets=None, opacity=None):
	out = []
	for n, s in parts.items():
		P, T = tessellate(s)
		if offsets and n in offsets:
			P = P + np.asarray(offsets[n], float)
		out.append((P, T, COLOURS.get(n, (0.7, 0.7, 0.7)), (opacity or {}).get(n, 1.0)))
	return out


def render(parts, path):
	"""the outer mould line from four sides"""
	import cad_render as R
	m = _parts_mesh(parts)
	views = [("front_left_above", "from the front left, above"), ("rear_right_below", "from the rear right, below"),
	         ("top", "planform (from above, nose left)"), ("side", "from the left side")]
	imgs = [R.crop(R.render_view(m, v, parallel=k >= 2)) for k, (v, _) in enumerate(views)]
	R.sheet(imgs, [t for _, t in views], path, suptitle="The outer mould line as a CAD solid (lv/wr_cad.py): body, "
	        "elevons (orange), body flap (blue), rudders (green)")


def render_process(body, parts, path):
	"""the stages, as screenshots of the modelling: (a) the aerodynamic mesh the CAD starts from, (b) the station curves,
	(c) the body solid, (d) the parts cut and pulled apart"""
	import cad_render as R
	view = "front_left_above"
	imgs, titles = [], []
	tris = V.body_triangles()
	P = np.array([q for a, b, c, _ in tris for q in (a, b, c)])
	T = np.arange(len(P)).reshape(-1, 3)
	imgs.append(R.render_view([(P, T, (0.93, 0.93, 0.93), 1.0, True)], view))
	titles.append("(a) the starting point: the aerodynamics' panel mesh\n(lv/wr_vehicle.py, %d triangles)" % len(tris))
	lines = []
	for x in _station_law(np.linspace(0.0, 1.0, N_SEC)):
		U, L = section_points(x)
		lines += [(U, (0.23, 0.44, 0.71), 1.3), (L, (0.76, 0.34, 0.18), 1.3)]
	lines.append((LE, (0.0, 0.0, 0.0), 2.5))
	imgs.append(R.render_view([], view, lines=lines))
	titles.append("(b) %d stations: upper curves (blue), lower curves (orange),\nthe leading edge (black)" % N_SEC)
	Pb, Tb = tessellate(body)
	imgs.append(R.render_view([(Pb, Tb, COLOURS["body"], 1.0)], view))
	titles.append("(c) two B-spline surfaces through the curves, sewn at the\nleading edges, closed by the base: a solid")
	off = {"bf": (0.30, 0, -0.18), "elr": (0.30, 0.10, -0.18), "ell": (0.30, -0.10, -0.18),
	       "rur": (0.30, 0.10, 0.12), "rul": (0.30, -0.10, 0.12)}
	imgs.append(R.render_view(_parts_mesh(parts, off), "rear_right_below"))
	titles.append("(d) the moving surfaces cut out and pulled apart: elevons and\nbody flap (lower skin aft of the hinge), rudders")
	imgs = [R.crop(im) for im in imgs]
	R.sheet(imgs, titles, path, suptitle="From the aerodynamic surface to a solid model (lv/wr_cad.py, step 1)")


def plot_fold(path):
	"""the fold: why the step-18 surface cannot be built as it is near the tips"""
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	fig, axs = plt.subplots(1, 3, figsize=(13, 4.3), gridspec_kw={"width_ratios": [1.0, 1.25, 1.0]})
	ax = axs[0]
	half = LE[JC:]
	ang = np.degrees(np.arctan2(half[:, 1], -half[:, 2]))
	ax.plot(half[:, 1], ang, "k-")
	k = int(np.argmax(ang))
	ax.plot(half[k, 1], ang[k], "o", color="#c2562f")
	ax.annotate("peak %.1f deg at y = %.2f m" % (ang[k], half[k, 1]), (half[k, 1], ang[k]), (0.02, 27.0), fontsize=9,
	            arrowprops=dict(arrowstyle="-", color="0.5"))
	ax.annotate("tip %.1f deg" % ang[-1], (half[-1, 1], ang[-1]), (0.33, 30.0), fontsize=9,
	            arrowprops=dict(arrowstyle="-", color="0.5"))
	ax.set_xlabel("leading-edge point, y [m]")
	ax.set_ylabel("angle from the vertical, seen from the cone axis [deg]")
	ax.set_title("(a) the leading edge's meridional angle\nmust increase to the tip; it turns back", fontsize=10)
	ax.grid(alpha=0.3)
	ax = axs[1]
	for x, col in ((2.0, "#7a9cc6"), (2.4, "#3b6fb6"), (V.LENGTH, "#1c3d6e")):
		ye = edge_y(x)
		y = ye * np.sin(np.linspace(-0.5 * math.pi, 0.5 * math.pi, 401))
		zu = np.array([upper_z(v) for v in y])
		ly, lz = lower_zy(x)
		zl = np.interp(y, ly, lz)
		ax.plot(y, zu, "-", color=col, lw=1.4, label="x = %.2f m: upper" % x)
		ax.plot(y, zl, "--", color=col, lw=1.2, label="lower (streamlines)")
		zt = trim_fold(y, ye, zu, zl)
		bad = (zl > zu) & (y > 0)
		ax.fill_between(y, zu, zl, where=bad, color="#c2562f", alpha=0.35, lw=0)
		ax.plot(y[bad], zt[bad], ":", color="k", lw=1.2)
	ax.set_xlim(0.30, 0.50)
	ax.set_ylim(-0.75, -0.50)
	ax.set_xlabel("y [m] (right tip)")
	ax.set_ylabel("z [m]")
	ax.set_title("(b) sections near the right tip: where the lower surface\nrises above the upper one (red); dotted: the trimmed solid",
	             fontsize=10)
	ax.legend(fontsize=7, ncol=2, loc="lower left")
	ax.grid(alpha=0.3)
	ax = axs[2]
	fe = np.array(fold_extent(np.arange(1.4, V.LENGTH + 1e-9, 0.02)))
	ax.plot(fe[:, 0], 100 * fe[:, 1], "k-", label="band inboard of the edge [cm]")
	ax.plot(fe[:, 0], 100 * fe[:, 2], "-", color="#c2562f", label="worst negative thickness [cm]")
	ax.set_xlabel("station x [m]")
	ax.set_title("(c) the fold along the body: from x = 1.5 m\nto the base, in a strip 1-4 cm wide", fontsize=10)
	ax.legend(fontsize=8)
	ax.grid(alpha=0.3)
	fig.tight_layout()
	fig.savefig(path, dpi=110)
	plt.close(fig)


STEP18 = dict(Md=14.0, beta=12.0, hc=0.30, phi_tip=35.0, n=2.5, length=2.82)   # the shape chapters 22-26 first flew


def plot_redesign(path):
	"""the step-18 shape against the fold-free one: the base seen from behind, the leading edge's meridional angle,
	the side profile and the planform"""
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	shapes = [("step 18 (folds)", W.Waverider(r_le=V.R_LE, ny=41, nx=40, **STEP18), "#c2562f"),
	          ("fold-free (step 23)", WR, "#1c3d6e")]
	fig, axs = plt.subplots(2, 2, figsize=(13, 8.2))
	for name, w, col in shapes:
		jc = w.up.shape[0] // 2
		ax = axs[0, 0]
		ax.plot(w.up[:, -1, 1], w.up[:, -1, 2], "-", color=col, lw=1.6, label=name + ": upper")
		ax.plot(w.lo[:, -1, 1], w.lo[:, -1, 2], "--", color=col, lw=1.3, label="lower (streamline ends)")
		ax = axs[0, 1]
		half = w.up[jc:, 0]
		ang = np.degrees(np.arctan2(half[:, 1], -half[:, 2]))
		ax.plot(half[:, 1], ang, "-", color=col, lw=1.6, label="%s (turns back %.1f deg)" % (name, w.le_phi_turn))
		ax = axs[1, 0]
		ax.plot(w.up[jc, :, 0], w.up[jc, :, 2], "-", color=col, lw=1.6, label=name)
		ax.plot(w.lo[jc, :, 0], w.lo[jc, :, 2], "-", color=col, lw=1.6)
		ax = axs[1, 1]
		le = w.up[:, 0]
		ax.plot(le[:, 0], le[:, 1], "-", color=col, lw=1.6,
		        label="%s: %.2f m, span %.2f m, %.3f m3, planform %.2f m2" % (name, w.length, w.span, w.volume, w.planform))
		ax.plot([w.length, w.length], [-w.span / 2, w.span / 2], "-", color=col, lw=1.6)
	ax = axs[0, 0]
	ax.set_aspect("equal")
	ax.set_xlabel("y [m]"), ax.set_ylabel("z [m] (z = 0: the design cone's axis)")
	ax.set_title("(a) the base, seen from behind", fontsize=10)
	ax.legend(fontsize=7.5, loc="lower center", ncol=2)
	ax.grid(alpha=0.3)
	ax = axs[0, 1]
	ax.set_xlabel("leading-edge point, y [m]"), ax.set_ylabel("meridional angle [deg]")
	ax.set_title("(b) the leading edge seen from the cone axis: the angle must rise to the tip", fontsize=10)
	ax.legend(fontsize=8)
	ax.grid(alpha=0.3)
	ax = axs[1, 0]
	ax.set_aspect("equal")
	ax.set_xlabel("x [m]"), ax.set_ylabel("z [m]")
	ax.set_title("(c) centreline profile", fontsize=10)
	ax.legend(fontsize=8)
	ax.grid(alpha=0.3)
	ax = axs[1, 1]
	ax.set_aspect("equal")
	ax.set_xlabel("x [m]"), ax.set_ylabel("y [m]")
	ax.set_title("(d) planform (leading edge and base)", fontsize=10)
	ax.legend(fontsize=7.5, loc="lower left")
	ax.grid(alpha=0.3)
	fig.suptitle("The redesign: the step-18 waverider and the fold-free one (design Mach 18, 12 deg shock, tip 40 deg, "
	             "hc 0.22, n 1.4)", fontsize=11)
	fig.tight_layout(rect=(0, 0, 1, 0.96))
	fig.savefig(path, dpi=110)
	plt.close(fig)


# ------------------------------------------------------------------------------------------ the fairing
F_R_OUT, F_NOSE, F_WALL = 0.60, 1.5, 0.07          # lv/waverider.py fits_fairing(): outer radius, nose length, wall [m]


def fairing_radius(xf, wall=F_WALL):
	"""the fairing's radius at station xf from its tip [m]: elliptical nose, then cylinder; minus wall for the usable"""
	xf = np.asarray(xf, float)
	return np.where(xf < F_NOSE, F_R_OUT * np.sqrt(np.clip(1 - (1 - xf / F_NOSE) ** 2, 0, 1)), F_R_OUT) - wall


def plot_fairing(parts, path):
	"""the vehicle nose-up in the launcher's fairing: 3D, radial profile, and the view along the axis"""
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	from matplotlib.collections import PolyCollection
	import cad_render as R
	meshes = {n: tessellate(s) for n, s in parts.items()}
	allP = np.concatenate([P for P, _ in meshes.values()])
	B = np.concatenate([V.WR.up.reshape(-1, 3), V.WR.lo.reshape(-1, 3)])
	zc = 0.5 * (B[:, 2].max() + B[:, 2].min())               # the cross-section centred on the launcher's axis
	dx = W.BASE_STATION - V.LENGTH                             # station from the fairing tip = x + dx
	tr = lambda P: np.stack([P[:, 0] + dx, P[:, 1], P[:, 2] - zc], 1)
	# 3D: the parts, and the fairing as lines (outer surface rings and meridians, the adapter plane)
	m = [(tr(P), T, COLOURS.get(n, (0.7, 0.7, 0.7)), 1.0) for n, (P, T) in meshes.items()]
	xs = np.linspace(0.0, 3.2, 120)
	lines = []
	for k in range(12):
		ph = 2 * math.pi * k / 12
		r = fairing_radius(xs, 0.0)
		lines.append((np.stack([xs, r * np.cos(ph), r * np.sin(ph)], 1), (0.55, 0.58, 0.64), 1.0))
	ph = np.linspace(0, 2 * math.pi, 73)
	for xr in (0.3, 0.6, 0.9, 1.2, 1.5, 2.0, 2.5, 3.1, 3.2):
		r = float(fairing_radius(xr, 0.0))
		lines.append((np.stack([np.full_like(ph, xr), r * np.cos(ph), r * np.sin(ph)], 1),
		              (0.2, 0.2, 0.25) if xr >= 3.1 else (0.55, 0.58, 0.64), 1.6 if xr >= 3.1 else 1.0))
	img = R.crop(R.render_view(m, ((-0.35, -1.0, 0.45), (0, 0, 1)), size=(1100, 560), lines=lines))
	# the profile: the vehicle's largest radius at each station, body and fins
	fig = plt.figure(figsize=(13.0, 9.6))
	gs = fig.add_gridspec(2, 2, height_ratios=[1.0, 1.05], width_ratios=[1.5, 1.0])
	ax = fig.add_subplot(gs[0, :])
	ax.imshow(img)
	ax.axis("off")
	ax.set_title("(a) The vehicle in the fairing (grey lines: the fairing's outer surface; black rings: the end of the "
	             "payload volume at 3.1 m and the adapter at 3.2 m). Flight direction: left", fontsize=10)
	ax = fig.add_subplot(gs[1, 0])
	xf = np.linspace(0.0, 3.25, 400)
	ax.fill_between(xf, fairing_radius(xf), fairing_radius(xf, 0.0), color=(0.75, 0.77, 0.82), label="fairing wall and acoustic blankets (7 cm)")
	ax.plot(xf, fairing_radius(xf), color="k", lw=1.2, label="usable radius")
	worst = {}
	# the body: its largest radius at each station, from the station curves (exact, not the mesh)
	xb = np.linspace(0.004, V.LENGTH, 300)
	rb = []
	for x in xb:
		U, L = section_points(x, 61)
		Q = np.concatenate([U, L])
		rb.append(np.hypot(Q[:, 1], Q[:, 2] - zc).max())
	rb = np.array(rb)
	ax.plot(xb + dx, rb, color=(0.30, 0.45, 0.70), lw=1.8, label="the body's largest radius at each station")
	cb = fairing_radius(xb + dx) - rb
	kn = int(np.argmin(np.where(xb < 0.5 * V.LENGTH, cb, np.inf)))
	worst["the nose"] = (float(cb[kn]), float(xb[kn] + dx), float(rb[kn]))
	kb = int(np.argmin(np.where(xb > 0.8 * V.LENGTH, cb, np.inf)))
	worst["the body's tips at the base"] = (float(cb[kb]), float(xb[kb] + dx), float(rb[kb]))
	# the fins: their mesh points
	Pf = tr(np.concatenate([meshes[n][0] for n in meshes if n.startswith("ru")]))
	F = np.array([np.asarray(q, float) for sd in (1, -1) for part in V.fin_geometry(sd) for q in part])
	Pf = np.concatenate([Pf, tr(F)])
	rf = np.hypot(Pf[:, 1], Pf[:, 2])
	ax.scatter(Pf[:, 0], rf, s=4, color=(0.25, 0.60, 0.30), label="the fins and rudders (points of the solid)")
	cf = fairing_radius(Pf[:, 0]) - rf
	kf = int(np.argmin(cf))
	worst["the fins"] = (float(cf[kf]), float(Pf[kf, 0]), float(rf[kf]))
	offs = {"the nose": (0.25, -0.13), "the body's tips at the base": (-0.75, 0.05), "the fins": (-0.70, -0.12)}
	for grp, (c, x, r) in worst.items():
		ox, oy = offs[grp]
		ax.annotate("%s: %.0f mm" % (grp, 1000 * c), (x, r), xytext=(x + ox, r + oy), fontsize=8.5,
		            arrowprops=dict(arrowstyle="->", lw=0.8))
	ax.axvline(W.BASE_STATION, color="0.3", ls="--", lw=0.8)
	ax.text(W.BASE_STATION - 0.02, 0.10, "base at 3.10 m", rotation=90, ha="right", fontsize=8)
	ax.set_xlim(0, 3.3)
	ax.set_ylim(0, 0.65)
	ax.set_xlabel("station from the fairing's tip [m]")
	ax.set_ylabel("radius from the launcher's axis [m]")
	ax.legend(fontsize=8, loc="lower center", bbox_to_anchor=(0.45, 0.0))
	ax.set_title("(b) Radial profile, and the clearance to the usable radius at the tight spots", fontsize=10)
	ax = fig.add_subplot(gs[1, 1])
	ph = np.linspace(0, 2 * math.pi, 200)
	ax.fill(F_R_OUT * np.cos(ph), F_R_OUT * np.sin(ph), color=(0.75, 0.77, 0.82))
	ru = F_R_OUT - F_WALL
	ax.fill(ru * np.cos(ph), ru * np.sin(ph), color="white")
	ax.plot(ru * np.cos(ph), ru * np.sin(ph), color="k", lw=1.0)
	for n, (P, T) in meshes.items():
		Q = tr(P)
		polys = Q[T][:, :, 1:]
		ax.add_collection(PolyCollection(polys, facecolors=[COLOURS.get(n, (0.7, 0.7, 0.7))], edgecolors="none", alpha=0.9))
	ax.set_aspect("equal")
	ax.set_xlim(-0.65, 0.65)
	ax.set_ylim(-0.65, 0.65)
	ax.set_xlabel("y [m]")
	ax.set_ylabel("z [m] (from the launcher's axis)")
	ax.set_title("(c) Looking forward along the axis: the usable\ncircle (r = %.2f m) and the vehicle's silhouette" % ru, fontsize=10)
	fig.suptitle("The waverider in the launcher's fairing (Ø %.1f m, nose up, base on the adapter at 3.1 m)" % (2 * F_R_OUT), fontsize=12)
	fig.tight_layout()
	fig.savefig(path, dpi=110)
	plt.close(fig)
	return worst


def main():
	ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
	ap.add_argument("--no-render", action="store_true")
	a = ap.parse_args()
	os.makedirs(CAD_DIR, exist_ok=True)
	body, parts = build()
	rows = check(body, parts)
	report(rows, parts)
	step = os.path.join(CAD_DIR, "waverider_oml.step")
	write_step(parts, step)
	print("\n%s (%.0f kB)" % (os.path.relpath(step, ROOT), os.path.getsize(step) / 1e3))
	if not a.no_render:
		png = os.path.join(ROOT, "docs", "wr_cad_oml.png")
		render(parts, png)
		print(os.path.relpath(png, ROOT))
		png = os.path.join(ROOT, "docs", "wr_cad_steps.png")
		render_process(body, parts, png)
		print(os.path.relpath(png, ROOT))
		png = os.path.join(ROOT, "docs", "wr_cad_fairing.png")
		for grp, (cl, x, r) in plot_fairing(parts, png).items():
			print("fairing: %s clears the usable radius by %.0f mm (closest at station %.2f m, r %.3f m)" % (grp, 1000 * cl, x, r))
		print(os.path.relpath(png, ROOT))
		png = os.path.join(ROOT, "docs", "wr_cad_redesign.png")
		plot_redesign(png)
		print(os.path.relpath(png, ROOT))
		if max(neg for _, _, neg in fold_extent()) > 0:          # only a shape that folds (the step-18 shape) has the figure
			png = os.path.join(ROOT, "docs", "wr_cad_fold.png")
			plot_fold(png)
			print(os.path.relpath(png, ROOT))


if __name__ == "__main__":
	main()
