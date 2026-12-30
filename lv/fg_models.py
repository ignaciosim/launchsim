#!/usr/bin/env python3
"""FlightGear 3D models of launchsim's vehicles, generated from their geometry (README chapter 20).

One aircraft package, LaunchSim, holds both vehicles, so that one FlightGear session can replay the launch and then
the return (lv/fg_replay.py). Which parts show is driven by fields of FlightGear's native-FDM packet, which arrive
as ordinary properties:

  /consumables/fuel/tank[3]/level-lbs       vehicle: 0 the launcher, 1 the spaceplane (FlightGear stores the tank
                                            fields as fuel weight: 1 gallon arrives as 6.3 lb)
  /consumables/fuel/tank[0..2]/level-lbs    launcher: stage 1, stage 2, fairing still attached (1) or gone (0)
  /engines/engine[0..2]/rpm                 launcher: thrust of stage 1, stage 2, kick stage [kN] (plumes)
  /engines/engine[0]/cht-degf               launcher: the payload, 0 a satellite on its kick stage, 1 the spaceplane
                                            (folded in the fairing; its own engine circularises)
  /engines/engine[3]/egt-degf               launcher: CG station from the nose [m] (the model is drawn about the
                                            CG, which moves aft-to-fore by metres as propellant burns and stages go)
  /surface-positions/*                      spaceplane: the seven surfaces in degrees (see SURF_PROPS)
  /gear/gear[0..2]/position-norm            spaceplane: landing gear (0 up, 1 down)

Geometry: the launcher's stations from docs/structure.py (diameter 1.2 m, 18 m long); the spaceplane's body,
fins, surfaces and gear from lv/spaceplane.py (the same functions the aerodynamics and the README sketches use).
Model axes are FlightGear's: x aft, y right, z up, which is also launchsim's structural frame.

  python3 lv/fg_models.py                       -> fg/LaunchSim/ (AC3D model, model XML, -set.xml)
  python3 lv/fg_models.py --install DIR         ... and copies it to DIR/LaunchSim (a folder given to --fg-aircraft)

The AC3D writer and the package layout follow the autoland project's viz/fg_jd150.py.
"""
import argparse
import math
import os
import shutil
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
sys.path.insert(0, HERE)
import spaceplane as sp  # noqa: E402

NAME = "LaunchSim"
OUT = os.path.join(ROOT, "fg", NAME)

# name, diffuse rgb, emission rgb, transparency
MATERIALS = [("white", (0.92, 0.92, 0.91), (0, 0, 0), 0.0), ("grey", (0.55, 0.56, 0.58), (0, 0, 0), 0.0),
             ("dark", (0.16, 0.16, 0.17), (0, 0, 0), 0.0), ("metal", (0.45, 0.45, 0.47), (0, 0, 0), 0.0),
             ("tile", (0.10, 0.10, 0.11), (0, 0, 0), 0.0), ("plume", (1.0, 0.72, 0.35), (1.0, 0.62, 0.25), 0.45),
             ("gold", (0.80, 0.62, 0.20), (0, 0, 0), 0.0), ("surf", (0.30, 0.48, 0.78), (0, 0, 0), 0.0)]
MAT = {n: i for i, (n, _, _, _) in enumerate(MATERIALS)}

# spaceplane surface -> the native-FDM field (FlightGear property) that carries its deflection [deg]
SURF_PROPS = {"wfl": "left-aileron-pos-norm", "wfr": "right-aileron-pos-norm", "bful": "elevator-pos-norm",
              "bfur": "elevator-trim-tab-pos-norm", "bfll": "left-flap-pos-norm", "bflr": "right-flap-pos-norm",
              "rud": "rudder-pos-norm"}
R_LV = 0.6                                  # launcher radius [m]


class Obj:
	def __init__(self, name):
		self.name, self.v, self.f = name, [], []

	def add(self, pts):
		i0 = len(self.v)
		self.v.extend([tuple(map(float, p)) for p in pts])
		return list(range(i0, i0 + len(pts)))

	def poly(self, idx, mat):
		self.f.append((mat, idx))

	def loft(self, loops, mat, cap_start=True, cap_end=True):
		"""quads between consecutive closed loops of equal length; loops ordered so the faces point outward"""
		ids = [self.add(lp) for lp in loops]
		n = len(loops[0])
		for a, b in zip(ids[:-1], ids[1:]):
			for k in range(n):
				k2 = (k + 1) % n
				self.poly([a[k], a[k2], b[k2], b[k]], mat)
		if cap_start:
			self.poly(ids[0][::-1], mat)
		if cap_end:
			self.poly(ids[-1], mat)


def ring(x, r, n=24, y0=0.0, z0=0.0):
	return [(x, y0 + r * math.cos(a), z0 + r * math.sin(a)) for a in np.linspace(0, 2 * math.pi, n, endpoint=False)]


def body_of_revolution(o, xs, rs, mat, n=24, y0=0.0, z0=0.0, caps=(True, True)):
	o.loft([ring(x, max(r, 1e-3), n, y0, z0) for x, r in zip(xs, rs)], mat, *caps)


class Model:
	def __init__(self):
		self.objs = []

	def obj(self, name):
		o = Obj(name)
		self.objs.append(o)
		return o

	# ------------------------------------------------------------------ the launcher (x from the nose)
	def launcher(self):
		sys.path.insert(0, os.path.join(ROOT, "docs"))
		import structure                                   # stations from the propellant volumes (README 4.7)
		st = structure.layout()
		x_s2_end, x_int_end = st["s2_aft"][1], st["inter"][1]
		xs = np.linspace(0.0, 1.5, 12)
		rs = R_LV * np.sqrt(np.clip(1 - (1 - xs / 1.5) ** 2, 0, 1))
		body_of_revolution(self.obj("LV_Fairing"), np.r_[xs, 3.2], np.r_[rs, R_LV], MAT["white"], caps=(False, True))
		o = self.obj("LV_Payload")                         # a generic payload box on its adapter
		body_of_revolution(o, [1.0, 1.0, 2.0], [0.05, 0.35, 0.35], MAT["gold"], n=4)
		o = self.obj("LV_Kick")
		body_of_revolution(o, [2.0, 3.2], [0.5, 0.5], MAT["grey"])
		body_of_revolution(o, [3.2, 3.5], [0.08, 0.16], MAT["metal"], n=12)
		o = self.obj("LV_Stage2")
		body_of_revolution(o, [3.2, x_s2_end], [R_LV, R_LV], MAT["white"])
		body_of_revolution(o, [x_s2_end, x_s2_end + 0.9], [0.15, 0.42], MAT["metal"], n=16, caps=(True, False))
		o = self.obj("LV_Stage1")
		body_of_revolution(o, [x_s2_end, x_int_end], [R_LV, R_LV], MAT["dark"], caps=(False, False))   # interstage
		body_of_revolution(o, [x_int_end, 18.0], [R_LV, R_LV], MAT["white"])
		for k in range(9):                                 # nine engines: eight in a ring and one in the middle
			yy, zz = (0.0, 0.0) if k == 8 else (0.40 * math.cos(k * math.pi / 4), 0.40 * math.sin(k * math.pi / 4))
			body_of_revolution(o, [18.0, 18.45], [0.06, 0.13], MAT["metal"], n=10, y0=yy, z0=zz, caps=(True, False))
		body_of_revolution(self.obj("LV_Plume1"), [18.45, 22.0, 34.0], [0.55, 1.1, 2.6], MAT["plume"], n=16, caps=(False, False))
		body_of_revolution(self.obj("LV_Plume2"), [x_s2_end + 0.9, x_s2_end + 4.0, x_s2_end + 14.0], [0.40, 1.0, 3.0], MAT["plume"], n=16,
		                   caps=(False, False))
		body_of_revolution(self.obj("LV_Plume3"), [3.5, 4.5, 7.0], [0.15, 0.3, 0.7], MAT["plume"], n=12, caps=(False, False))
		# the spaceplane as the payload (README 13): folded in the fairing, its base on stage 2's forward end (3.15 m), fins
		# flat over its back, rudder folded sideways. In the simulation it is the payload and kick-stage masses, and the
		# kick stage's 150 N engine plays the spaceplane's own engine for the circularisation.
		x0 = 3.15 - sp.LENGTH
		self._sp_body(self.obj("LV_SP_Body"), x0)
		o = self.obj("LV_SP_Surf")
		for name, c in sp.surfaces(folded=True):
			o.poly(o.add([np.array(p) + [x0, 0, 0] for p in c]), MAT["surf"] if name.split("_")[0] not in ("fin",) else MAT["white"])
		body_of_revolution(self.obj("LV_SP_Plume"), [3.15, 3.8, 6.4], [0.06, 0.25, 0.6], MAT["plume"], n=12, caps=(False, False))
		return x_s2_end

	def _sp_body(self, o, dx):
		"""the spaceplane's body, nose at x = dx (lv/spaceplane.py's cross-sections)"""
		s = (1 - np.cos(np.linspace(0, math.pi, 36))) / 2
		phi = np.linspace(0, 2 * math.pi, 40, endpoint=False)
		loops = []
		for si in s[1:]:
			y, z = sp._ring(si, phi)
			loops.append([(si * sp.LENGTH + dx, yy, zz) for yy, zz in zip(y, z)])
		nose = o.add([(dx, 0.0, 0.0)])[0]
		o.loft(loops, MAT["white"], cap_start=False, cap_end=True)
		first = list(range(1, 1 + len(phi)))
		for k in range(len(phi)):                          # nose cap: a fan from the tip to the first ring
			o.poly([nose, first[k], first[(k + 1) % len(phi)]], MAT["tile"])

	# ------------------------------------------------------------------ the spaceplane (x from the CG)
	def spaceplane(self):
		dx = -sp.X_CG
		self._sp_body(self.obj("SP_Body"), dx)
		hinges = {}
		for name, c in sp.surfaces():
			c = [np.array(p) + [dx, 0, 0] for p in c]
			key = {"flap_r": "wfr", "flap_l": "wfl"}.get(name, name)
			oname = "SP_" + key
			o = self.obj(oname)
			idx = o.add(c)
			o.poly(idx, MAT["surf"] if key in SURF_PROPS else MAT["white"])
			if key in SURF_PROPS:
				if key in ("wfr", "wfl"):
					a, b = c[0], c[3]
				elif key == "rud":
					zr = sp.section(sp.RUD["x0"] / sp.LENGTH + sp.RUD["c"] / sp.LENGTH)[2] * 0.95
					xh = sp.RUD["x0"] + sp.RUD["hinge"] * sp.RUD["c"] + dx
					a, b = np.array([xh, 0.0, zr]), np.array([xh, 0.0, zr + sp.RUD["h"]])
				else:
					a, b = c[0], c[1]
				hinges[key] = (oname, a, b, self._sign(name, key, c, a, b, dx))
		g = sp.GEAR
		o = self.obj("SP_Gear")
		for (xf, y) in (g["nose"], (g["main"][0], g["main"][1]), (g["main"][0], -g["main"][1])):
			x = xf * sp.LENGTH + dx
			zb = float(sp.section(xf)[1])
			body_of_revolution(o, [zb, g["z"] + 0.085], [0.012, 0.012], MAT["metal"], n=6)        # strut, along z (fixed below)
			o.v[-12:] = [(x + p[1], y + p[2], p[0]) for p in o.v[-12:]]
			zc = g["z"] + 0.06 + 0.025         # wheel centre: radius 6 cm; tyres settle 2.5 cm under load in JSBSim
			wl = [(x + 0.06 * math.sin(a), y + yy, zc + 0.06 * math.cos(a)) for yy in (-0.015, 0.015)
			      for a in np.linspace(0, 2 * math.pi, 12, endpoint=False)]
			o.loft([wl[:12], wl[12:]], MAT["dark"])
		return hinges

	# ------------------------------------------------------------------ the waverider (step 22: the CesiumJS viewer)
	def waverider(self):
		"""the waverider from lv/wr_vehicle.py's geometry, origin at the entry CG: body (white blankets above, dark tiles
		below), the fins; as hinged parts the elevons and the body flap (positive: trailing edge down, a right-hand
		rotation about the hinge axis towards +y) and the two rudders (positive: trailing edge left, so a left-hand
		rotation about the hinge line pointing up; the speedbrake opens both outward); the gear. Returns key -> (object
		name, hinge point, hinge point 2, sign), as spaceplane()"""
		import wr_vehicle as V
		_, cg, _ = V.mass_properties()
		d = np.array([-cg[0], 0.0, -cg[2]])
		tris = V.body_triangles()
		body = self.obj("WR_Body")
		up = V.UP + d
		for j in range(up.shape[0] - 1):
			for k in range(up.shape[1] - 1):
				body.poly(body.add([up[j, k], up[j + 1, k], up[j + 1, k + 1], up[j, k + 1]]), MAT["white"])
		flaps = {n: self.obj("WR_" + n) for n in V.FLAPS}
		for a, b, c, t in tris:
			if t == "lower":
				body.poly(body.add([a + d, b + d, c + d]), MAT["tile"])
			elif t == "base":
				body.poly(body.add([a + d, b + d, c + d]), MAT["grey"])
			elif t in flaps:
				o = flaps[t]
				o.poly(o.add([a + d, b + d, c + d]), MAT["surf"])
		hinges = {}
		for n in V.FLAPS:
			p, ax = V._hinge_axis(n)
			hinges[n] = ("WR_" + n, p + d, p + d + 0.1 * np.asarray(ax), 1.0)
		for side, key in ((1, "rur"), (-1, "rul")):
			fixed, rud = V.fin_geometry(side)
			body.poly(body.add([q + d for q in fixed]), MAT["white"])
			o = self.obj("WR_" + key)
			o.poly(o.add([q + d for q in rud]), MAT["surf"])
			rh, th = rud[0] + d, rud[3] + d                       # the hinge line, root to tip
			hinges[key] = ("WR_" + key, rh, th, -1.0)
		o = self.obj("WR_Gear")
		for (x, y, z) in (V.GEAR["nose"], V.GEAR["main"], (V.GEAR["main"][0], -V.GEAR["main"][1], V.GEAR["main"][2])):
			jj = int(np.argmin(np.abs(V.WR.up[:, 0, 1] - y)))
			zb = float(np.interp(x, V.WR.lo[jj, :, 0], V.WR.lo[jj, :, 2]))
			rw = 0.05
			body_of_revolution(o, [zb, z + rw], [0.011, 0.011], MAT["metal"], n=6)
			o.v[-12:] = [(x + p[1] + d[0], y + p[2], p[0] + d[2]) for p in o.v[-12:]]
			zc = z + rw + d[2]
			wl = [(x + d[0] + rw * math.sin(t), y + yy, zc + rw * math.cos(t)) for yy in (-0.013, 0.013)
			      for t in np.linspace(0, 2 * math.pi, 12, endpoint=False)]
			o.loft([wl[:12], wl[12:]], MAT["dark"])
		return hinges

	@staticmethod
	def _sign(name, key, c0, a, b, dx):
		"""+1 if a positive rotation about a->b (right-hand rule) moves the surface as a positive deflection does"""
		c10 = [np.array(p) + [dx, 0, 0] for n, p0 in sp.surfaces({key: 10.0}) if n == name for p in p0]
		ax = (b - a) / np.linalg.norm(b - a)
		R = sp._rot(ax, math.radians(10.0))
		err = lambda R: sum(np.linalg.norm(a + R @ (p - a) - q) for p, q in zip(c0, c10))
		return 1.0 if err(R) <= err(R.T) else -1.0

	def ac3d(self):
		out = ["AC3Db"]
		for n, (r, g, b), (er, eg, eb), tr in MATERIALS:
			out.append('MATERIAL "%s" rgb %.3f %.3f %.3f  amb %.3f %.3f %.3f  emis %.2f %.2f %.2f  spec 0.25 0.25 0.25  shi 32  trans %.2f'
			           % (n, r, g, b, r, g, b, er, eg, eb, tr))
		out += ["OBJECT world", "kids %d" % len(self.objs)]
		for o in self.objs:
			out += ["OBJECT poly", 'name "%s"' % o.name, "crease 40.0", "numvert %d" % len(o.v)]
			out += ["%.5f %.5f %.5f" % (x, z, -y) for x, y, z in o.v]       # FlightGear (x, y, z) -> AC3D (x, z, -y)
			out.append("numsurf %d" % len(o.f))
			for mat, idx in o.f:
				out += ["SURF 0x30", "mat %d" % mat, "refs %d" % len(idx)] + ["%d 0 0" % k for k in idx]
			out.append("kids 0")
		return "\n".join(out) + "\n"


def _select(objs, cond):
	return "    <animation>\n        <type>select</type>\n%s        <condition>\n%s        </condition>\n    </animation>\n" % (
		"".join("        <object-name>%s</object-name>\n" % o for o in objs), cond)


def _gt(prop, v):
	return "<greater-than><property>%s</property><value>%g</value></greater-than>" % (prop, v)


def _lt(prop, v):
	return "<less-than><property>%s</property><value>%g</value></less-than>" % (prop, v)


def model_xml(hinges):
	# FlightGear takes the native-FDM tank fields as US gallons of fuel and stores their weight (6.3 lb per gallon)
	# in level-lbs; level-gal_us stays 0 (the tanks have no density). So 1 arrives as 6.3, and the threshold is 3.
	veh = "/consumables/fuel/tank[3]/level-lbs"
	tank = lambda i: "/consumables/fuel/tank[%d]/level-lbs" % i
	lv = ["LV_Fairing", "LV_Payload", "LV_Kick", "LV_Stage2", "LV_Stage1", "LV_Plume1", "LV_Plume2", "LV_Plume3",
	      "LV_SP_Body", "LV_SP_Surf", "LV_SP_Plume"]
	pay = "/engines/engine[0]/cht-degf"                    # launcher payload: 0 a satellite on a kick stage, 1 the spaceplane
	spo = ["SP_Body", "SP_fin_r", "SP_fin_l", "SP_Gear"] + [h[0] for h in hinges.values()]
	x = ""
	x += _select(lv, "            %s\n" % _lt(veh, 3.0))
	x += _select(spo, "            %s\n" % _gt(veh, 3.0))
	for objs, i in ((["LV_Stage1", "LV_Plume1"], 0), (["LV_Stage2", "LV_Plume2"], 1), (["LV_Fairing"], 2)):
		x += _select(objs, "            %s\n" % _gt(tank(i), 3.0))
	x += _select(["LV_Payload", "LV_Kick", "LV_Plume3"], "            %s\n" % _lt(pay, 0.5))
	x += _select(["LV_SP_Body", "LV_SP_Surf", "LV_SP_Plume"], "            %s\n" % _gt(pay, 0.5))
	for o, i in (("LV_Plume1", 0), ("LV_Plume2", 1), ("LV_Plume3", 2), ("LV_SP_Plume", 2)):
		x += _select([o], "            %s\n" % _gt("/engines/engine[%d]/rpm" % i, 0.01))
	x += ("    <animation>\n        <type>translate</type>\n%s        <property>/engines/engine[3]/egt-degf</property>\n"
	      "        <factor>-1</factor>\n        <axis><x>1</x><y>0</y><z>0</z></axis>\n    </animation>\n") % "".join(
		"        <object-name>%s</object-name>\n" % o for o in lv)
	for key, (oname, a, b, sg) in sorted(hinges.items()):
		x += ("    <animation>\n        <type>rotate</type>\n        <object-name>%s</object-name>\n"
		      "        <property>/surface-positions/%s</property>\n        <factor>%.0f</factor>\n        <axis>\n"
		      "            <x1-m>%.4f</x1-m> <y1-m>%.4f</y1-m> <z1-m>%.4f</z1-m>\n"
		      "            <x2-m>%.4f</x2-m> <y2-m>%.4f</y2-m> <z2-m>%.4f</z2-m>\n        </axis>\n    </animation>\n") % (
			oname, SURF_PROPS[key], sg, *a, *b)
	x += _select(["SP_Gear"], "            %s\n" % _gt("/gear/gear[0]/position-norm", 0.5))
	return """<?xml version="1.0"?>
<!-- launchsim's launcher and spaceplane, generated by lv/fg_models.py. Driven by lv/fg_replay.py (README chapter 20). -->
<PropertyList>
    <path>%s.ac</path>
%s</PropertyList>
""" % (NAME, x)


SET_XML = """<?xml version="1.0"?>
<!-- launchsim's vehicles for replays (lv/fg_replay.py): no flight model of their own. Generated by lv/fg_models.py. -->
<PropertyList>
    <sim>
        <description>launchsim launcher and spaceplane (replay)</description>
        <long-description>An Electron-class two-stage launcher with a kick stage, and a 2 m HL-20-shaped spaceplane
            demonstrator, from the launchsim sandbox. For replays of logged flights over the native-FDM socket
            (--fdm=null).</long-description>
        <author>launchsim</author>
        <status>development</status>
        <aircraft-version>1.0</aircraft-version>
        <flight-model>null</flight-model>
        <tags><tag>spaceship</tag><tag>rocket</tag></tags>
        <model><path>Aircraft/LaunchSim/Models/LaunchSim.xml</path></model>
        <chase-distance-m type="double">-12</chase-distance-m>
        <view n="0">
            <name>Nose camera</name>
            <internal type="bool">false</internal>
            <config>
                <x-offset-m type="double">0.0</x-offset-m>
                <y-offset-m type="double">%.3f</y-offset-m>
                <z-offset-m type="double">%.3f</z-offset-m>
                <pitch-offset-deg type="double">-8</pitch-offset-deg>
                <default-field-of-view-deg type="double">75</default-field-of-view-deg>
            </config>
        </view>
    </sim>
</PropertyList>
"""


def preview(m, path):
	"""the models drawn with matplotlib, in three configurations (README 20.1: docs/fg_models.png)"""
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	from mpl_toolkits.mplot3d.art3d import Poly3DCollection
	objs = {o.name: o for o in m.objs}
	cols = [c for _, c, _, _ in MATERIALS]
	ls = matplotlib.colors.LightSource(azdeg=225, altdeg=45)

	def draw(ax, names, dx=0.0):
		for nm in names:
			o = objs[nm]
			V = np.array(o.v) + [dx, 0, 0]
			ax.add_collection3d(Poly3DCollection([V[idx] for _, idx in o.f], facecolors=[cols[mt] for mt, _ in o.f],
			                                     edgecolor=(0, 0, 0, 0.08), lw=0.2, shade=True, lightsource=ls,
			                                     alpha=0.999))

	def setup(ax, c, lim, elev, azim, title):
		ax.set_xlim(c[0] - lim, c[0] + lim), ax.set_ylim(c[1] - lim, c[1] + lim), ax.set_zlim(c[2] - lim, c[2] + lim)
		ax.set_box_aspect((1, 1, 1)), ax.view_init(elev, azim), ax.set_proj_type("ortho"), ax.set_axis_off()
		ax.set_title(title, fontsize=10, color="#191919")
	fig = plt.figure(figsize=(15, 3.6), dpi=100)
	ax = fig.add_axes([0.0, 0.0, 0.36, 0.95], projection="3d")
	draw(ax, ["LV_Fairing", "LV_Stage2", "LV_Stage1", "LV_Plume1"])
	setup(ax, (15, 0, 0), 15, 12, -70, "lift-off: stage 1 burning (18 m, 1.2 m across)")
	ax = fig.add_axes([0.33, 0.0, 0.36, 0.95], projection="3d")
	draw(ax, ["LV_SP_Body", "LV_SP_Surf", "LV_Stage2"])
	setup(ax, (2.6, 0, 0), 1.7, 25, -125, "after the fairing: the spaceplane folded on stage 2 (close-up)")
	ax = fig.add_axes([0.66, 0.0, 0.34, 0.95], projection="3d")
	draw(ax, [n for n in objs if n.startswith("SP_")])
	setup(ax, (0, 0, 0), 1.05, 22, -130, "the spaceplane, gear down (1.95 m long)")
	fig.savefig(path, dpi=100, bbox_inches="tight")


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--install", help="also copy the package to this folder (FlightGear's --fg-aircraft), as DIR/LaunchSim")
	ap.add_argument("--preview", help="also draw the models into this image (e.g. docs/fg_models.png)")
	a = ap.parse_args()
	m = Model()
	m.launcher()
	hinges = m.spaceplane()
	os.makedirs(os.path.join(OUT, "Models"), exist_ok=True)
	with open(os.path.join(OUT, "Models", NAME + ".ac"), "w") as f:
		f.write(m.ac3d())
	with open(os.path.join(OUT, "Models", NAME + ".xml"), "w") as f:
		f.write(model_xml(hinges))
	with open(os.path.join(OUT, NAME + "-set.xml"), "w") as f:
		# the nose camera on the spaceplane: just above the body ahead of the CG (FlightGear view offsets: y up, z aft)
		x_cam = 0.18 * sp.LENGTH - sp.X_CG
		f.write(SET_XML % (float(sp.section(0.18)[2]) + 0.05, x_cam))
	print("wrote %s: %d objects, %d vertices, %d faces; surface hinges %s" % (
		os.path.relpath(OUT), len(m.objs), sum(len(o.v) for o in m.objs), sum(len(o.f) for o in m.objs),
		", ".join("%s %+.0f" % (k, h[3]) for k, h in sorted(hinges.items()))))
	if a.preview:
		preview(m, a.preview)
	if a.install:
		dst = os.path.join(a.install, NAME)
		shutil.copytree(OUT, dst, dirs_exist_ok=True)
		print("installed in", dst)


if __name__ == "__main__":
	main()
