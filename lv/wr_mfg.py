#!/usr/bin/env python3
"""Chapter 28: building the waverider. The factory, its machines, the routings, the schedule.

Quantities come from the design: skin and frame areas from the inner mould line (lv/wr_layout.py), the tile
catalogue from the outer mould line (lv/wr_cad.py), the titanium parts from lv/wr_gear.py. Process times, machine
sizes and rates are ASSUMED: typical of a small aerospace prototype shop building one or two vehicles by hand (no
automated fibre placement, no production tooling). Each assumption is a named constant.

  PYTHONPATH=.cadlib python3 lv/wr_mfg.py       # quantities, routings, schedule; docs/wr_mfg_*.png
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, ".cadlib"))
import wr_cad as C  # noqa: E402
import wr_layout as Lm  # noqa: E402
import wr_vehicle as V  # noqa: E402

DOCS = os.path.join(ROOT, "docs")
L = V.LENGTH

# ------------------------------------------------------------------------------------------------ materials (ASSUMED)
PLY_T = 0.125e-3                 # cured ply thickness [m]
PREPREG_KG_M2 = 0.30             # IM7/BMI unidirectional tape: 190 g/m2 of fibre at 35 % resin by mass
FACE_PLIES = 4                   # [0/+45/-45/90] per face; the two faces mirror, so the sandwich is symmetric
DOUBLERS = 0.15                  # extra ply area at inserts, frames, fittings, panel edges
NEST_SCRAP = 0.40                # prepreg bought per prepreg laid up, beyond 1 (doubly curved plies nest poorly)
CORE_SCRAP = 0.25                # honeycomb bought beyond the area used (carving to contour)
FILM_KG_M2 = 0.15                # film adhesive, one layer
FRAME_PLIES = 16                 # 2 mm flanges and web
FRAME_DEV = 0.170                # developed width of an I frame: two C channels (35 + 2 x 12.5 mm) plus 2 caps of 25 mm [m]
LAYUP_M2_H = 1.0                 # hand lay-up on a contoured tool, with a vacuum debulk every 3-4 plies [m2 of ply per hour]
TILE_PITCH = 0.150               # tile size on the lower surface [m]
TILE_T = 0.040                   # tile thickness (27.6; step 3c will zone it) [m]
TILE_MILL_H = 0.9                # 5-axis tile machining per tile, setup included [h]
TILE_BOND_PER_DAY = 10           # tiles bonded on the vehicle per shift (pressure fixtures, then 24 h RTV cure)
TI_MRR = 25.0                    # titanium roughing, trochoidal milling on a 5-axis centre [cm3/min]
TI_FINISH = 0.5                  # finishing, per 100 cm2 of machined surface [h]
TI_SETUP = 1.5                   # per setup; 3 setups per fitting [h]
LE_X0 = 0.49                     # the tiles start behind the nose assembly
LE_W = 0.050                     # and stop short of the leading-edge segments


# ------------------------------------------------------------------------------------------------ quantities
def skin_areas(n=120):
	"""inner-mould-line areas of the lower and upper skins [m2], by integrating the section perimeters"""
	x0 = Lm.iml_start() + 1e-3
	xs = np.linspace(x0, L - Lm.T_BASE, n)
	lo, up = [], []
	for x in xs:
		s = Lm.iml_section(x)
		if s is None:
			lo.append(0.0), up.append(0.0)
			continue
		y, zu, zl = s
		lo.append(np.sum(np.hypot(np.diff(y), np.diff(zl))))
		up.append(np.sum(np.hypot(np.diff(y), np.diff(zu))))
	return float(np.trapezoid(lo, xs)), float(np.trapezoid(up, xs))


def frame_perimeters():
	import wr_struct as S
	out = {}
	for name, x, kind in S.FRAMES:
		p = S.section_poly(x, 0.0)
		P = np.vstack([p, p[:1]])
		out[name] = (x, kind, float(np.sum(np.hypot(*np.diff(P, axis=0).T))), float(abs(np.trapezoid(P[:, 1], P[:, 0]))))
	return out


def tile_catalogue():
	"""the lower surface cut into TILE_PITCH cells (constant x, constant y): for each tile its size, how far its face
	curves out of a plane (the sag), and the raw block it is machined from"""
	xs = np.arange(LE_X0, L + 1e-9, TILE_PITCH)
	if xs[-1] < L - 0.02:
		xs = np.append(xs, L)
	else:
		xs[-1] = L
	ymax = max(C.edge_y(L) - LE_W, 0.0)
	yb = np.arange(0.0, ymax + TILE_PITCH, TILE_PITCH)
	tiles = []
	for i in range(len(xs) - 1):
		xa, xb = xs[i], xs[i + 1]
		for j in range(len(yb) - 1):
			ya, ybb = yb[j], yb[j + 1]
			pts = []
			for x in np.linspace(xa, xb, 7):
				lim = C.edge_y(x) - LE_W
				ys, zs = C.lower_zy(x)
				for y in np.linspace(ya, ybb, 7):
					if y <= lim:
						pts.append((x, y, float(np.interp(y, ys, zs))))
			if len(pts) < 8:
				continue
			P = np.array(pts)
			full = len(pts) == 49
			A = np.c_[P[:, 0], P[:, 1], np.ones(len(P))]
			coef, *_ = np.linalg.lstsq(A, P[:, 2], rcond=None)
			nrm = np.array([-coef[0], -coef[1], 1.0])
			nrm /= np.linalg.norm(nrm)
			res = (P[:, 2] - A @ coef) * nrm[2]
			sag = float(res.max() - res.min())
			ext_x = P[:, 0].max() - P[:, 0].min()
			ext_y = P[:, 1].max() - P[:, 1].min()
			slope = math.degrees(math.acos(nrm[2]))
			tiles.append(dict(x=(xa, xb), y=(ya, ybb), full=full, sag=sag, slope=slope, size=(ext_x, ext_y),
			                  block_h=TILE_T + sag + 0.004, area=ext_x * ext_y * (len(pts) / 49.0)))
	return tiles


def titanium_parts():
	"""machined titanium parts of the gear: (name, count, stock block [m], finished volume [m3], machined area [m2])"""
	import wr_gear as G
	out = []
	for lg in G.legs():
		D1, w1, D2, w2 = lg.strut
		sl, sw, tb, tw, tr = lg.shoe
		items = [("trunnion fitting", (0.05, 0.07, 0.03)), ("lock strut anchor fitting", (0.03, 0.04, 0.02)),
		         ("pitch pin clevis", (0.04, D2 + 0.012, 0.024)), ("shoe body", (sl, sw, tb + tr))]
		for name, env in items:
			fill = G.FILL.get(name, 1.0)
			if name == "shoe body":
				fin = [s_ for n_, s_, m in lg.parts(0.0) if n_ == name][0].Volume() / 1e9
			else:
				fin = fill * env[0] * env[1] * env[2]
			stock = tuple(e + 0.010 for e in env)
			area = 2 * (env[0] * env[1] + env[1] * env[2] + env[0] * env[2]) * (2.5 if fill < 1 else 1.2)
			out.append(("%s, %s" % (name, lg.name), 1, stock, fin, area))
	out.append(("surface hinge fittings (6) and fin attachments (4)", 10, (0.06, 0.05, 0.04), 0.35 * 0.06 * 0.05 * 0.04, 0.025))
	out.append(("launch-adapter ring segments (4)", 4, (0.32, 0.08, 0.03), 0.00018, 0.08))
	return out


def ti_hours(stock, fin, area):
	removed = stock[0] * stock[1] * stock[2] - fin
	return removed * 1e6 / TI_MRR / 60.0 + TI_FINISH * area * 100.0 + 3 * TI_SETUP


# ------------------------------------------------------------------------------------------------ machines and stations
# id: (name, zone, specification, footprint w x d [m], capacity = parallel jobs)
MACHINES = {
	"freezer": ("walk-in freezer", "composites", "-18 C, 3 x 4 m; prepreg and film adhesive logged in and out against their out-time", (3.0, 4.0), 1),
	"cutter": ("CNC ply cutter", "composites", "oscillating knife on a 1.8 x 3.6 m vacuum bed; nests the plies and labels each one", (2.4, 4.6), 1),
	"layup": ("lay-up stations with laser projectors", "composites", "two tool tables in the ISO 8 clean room, each under a laser projector that draws the next ply's outline on the tool", (6.0, 3.0), 2),
	"autoclave": ("autoclave", "composites", "working envelope 1.5 m diameter x 4.0 m; 10 bar, 260 C; vacuum ports and thermocouples to each tool", (3.0, 7.5), 1),
	"oven": ("post-cure oven", "composites", "2.0 x 2.0 x 4.0 m, 300 C, nitrogen-purged, free-standing post-cure", (3.0, 5.0), 1),
	"router": ("5-axis gantry router", "trim", "bed 4 x 2 m, 0.8 m Z; diamond tools; dust extraction; trims and drills cured parts, carves honeycomb", (6.0, 5.0), 1),
	"ndt": ("ultrasonic C-scan", "ndt", "water-jet (squirter) through-transmission, 3 x 1.5 m scan; tap-test and thermography bench", (6.0, 4.5), 1),
	"mill": ("5-axis machining centres", "metal", "two trunnion-table machines, 0.6 m table, 20 000 rpm, 70 bar through-tool coolant for titanium", (4.0, 4.0), 2),
	"waterjet": ("abrasive waterjet", "metal", "3 x 1.5 m; cuts flat laminate and the Inconel wear strips", (4.5, 3.0), 1),
	"cmm": ("coordinate measuring machine", "metal", "in a 20 +/- 1 C room; first-article and every flight part", (4.0, 4.0), 1),
	"fpi": ("fluorescent penetrant line", "metal", "dip, dwell, rinse, developer, UV booth: cracks in the titanium parts", (6.0, 2.5), 1),
	"tilemill": ("tile mill", "tile", "5-axis, 0.5 m cube envelope, enclosed, with HEPA dust extraction (silica fibre)", (4.0, 4.0), 1),
	"spray": ("coating spray booth", "tile", "down-draught booth; borosilicate glass slurry with an emittance agent", (3.0, 4.0), 1),
	"kiln": ("kiln", "tile", "electric, 1300 C, 0.8 m cube; fires the coating at about 1200 C", (2.5, 2.5), 1),
	"tilebench": ("tile benches", "tile", "waterproofing (ventilated), densifying the bond face, bonding the felt pad", (6.0, 3.0), 2),
	"jig": ("assembly jig", "assembly", "welded steel frame on levelling feet, pick-ups set by laser tracker; the vehicle stays in it until the TPS is on", (5.0, 2.5), 1),
	"tracker": ("laser tracker", "assembly", "measures the pick-ups, the skins and the OML as built (about 0.05 mm at 5 m)", (1.0, 1.0), 1),
	"massprop": ("mass-properties machine", "test", "measures mass, CG (about 0.5 mm) and the inertia tensor on a spherical air bearing", (3.0, 3.0), 1),
	"vib": ("vibration test", "test", "an outside test house: electrodynamic shaker, acceptance levels", (0.0, 0.0), 1),
	"supplier": ("supplier", "outside", "", (0.0, 0.0), 99),
	"bench": ("benches", "assembly", "sub-assembly and functional test of the gear", (6.0, 3.0), 2),
}


# ------------------------------------------------------------------------------------------------ routings
def routings(q):
	"""operations: (id, part family, operation, station, working days, labour hours, predecessors)"""
	a_lo, a_up = q["skin_lo"], q["skin_up"]
	ply = lambda area, plies: area * plies * (1 + DOUBLERS)
	d = lambda h, crew=2: max(0.5, round(h / (8.0 * crew) * 2) / 2)    # labour hours -> half-days with a crew
	ops = []
	add = lambda *o: ops.append(o)
	# long-lead buys and tooling
	add("buy_cf", "buy", "C/SiC nose and 16 leading-edge segments", "supplier", 120, 0, [])
	add("buy_w", "buy", "tungsten heavy-alloy nose mass", "supplier", 45, 0, [])
	add("buy_tile", "buy", "silica tile blocks", "supplier", 60, 0, [])
	add("buy_pp", "buy", "prepreg, honeycomb, film adhesive", "supplier", 30, 0, [])
	add("buy_tank", "buy", "deorbit tank, hydrazine tanks, helium bottle", "supplier", 180, 0, [])
	add("buy_oleo", "buy", "oleo struts and gas-spring lock struts", "supplier", 90, 0, [])
	add("buy_ti", "buy", "titanium plate and bar, Inconel sheet", "supplier", 40, 0, [])
	add("master", "tooling", "master model: tooling board machined to the skin's outer surface", "router", 15, 160, [])
	add("t_lo", "tooling", "lower-skin tool: high-temperature CFRP laid on the master", "layup", 12, 190, ["master", "buy_pp"])
	add("t_lo_c", "tooling", "lower-skin tool: cure, free-standing post-cure, machine, leak check", "autoclave", 3, 24, ["t_lo"])
	add("t_up", "tooling", "upper-panel tools (3)", "layup", 12, 190, ["master", "buy_pp"])
	add("t_up_c", "tooling", "upper-panel tools: cure, post-cure, machine, leak check", "autoclave", 3, 24, ["t_up"])
	add("mandrel", "tooling", "frame mandrels: aluminium, machined", "mill", 8, 120, [])
	add("jigb", "tooling", "assembly jig: welded, machined pick-ups, set with the tracker", "supplier", 35, 0, [])
	# lower skin: tool-side face first (the tiles' substrate is the tool surface), then core and inner face bonded
	h = ply(a_lo, FACE_PLIES) / LAYUP_M2_H
	add("lo_cut", "lower skin", "cut %.1f m2 of plies" % (2 * ply(a_lo, FACE_PLIES)), "cutter", 1, 6, ["buy_pp", "t_lo_c"])
	add("lo_f1", "lower skin", "lay up the outer face (%.1f m2 of ply)" % ply(a_lo, FACE_PLIES), "layup", d(h), h, ["lo_cut"])
	add("lo_c1", "lower skin", "cure the outer face: 190 C, 6 bar, 10 h cycle", "autoclave", 1, 6, ["lo_f1"])
	add("lo_core", "lower skin", "carve the honeycomb to contour, splice, pot the insert locations", "router", 3, 30, ["lo_c1"])
	add("lo_f2", "lower skin", "film adhesive, core, inner face (%.1f m2 of ply)" % ply(a_lo, FACE_PLIES), "layup", d(h + 12), h + 12, ["lo_core"])
	add("lo_c2", "lower skin", "co-bond cure: 190 C, 3 bar (honeycomb), 10 h", "autoclave", 1, 6, ["lo_f2"])
	add("lo_pc", "lower skin", "free-standing post-cure: 230 C, 6 h", "oven", 1, 4, ["lo_c2"])
	add("lo_tr", "lower skin", "trim edges, drill pilot holes at the frames", "router", 2, 16, ["lo_pc"])
	add("lo_ndt", "lower skin", "ultrasonic C-scan, tap test, review", "ndt", 2, 16, ["lo_tr"])
	h = ply(a_up, FACE_PLIES) / LAYUP_M2_H
	add("up_cut", "upper panels", "cut %.1f m2 of plies" % (2 * ply(a_up, FACE_PLIES)), "cutter", 1, 6, ["buy_pp", "t_up_c"])
	add("up_f1", "upper panels", "lay up the outer faces (3 panels)", "layup", d(h + 8), h + 8, ["up_cut"])
	add("up_c1", "upper panels", "cure the outer faces", "autoclave", 1, 6, ["up_f1"])
	add("up_core", "upper panels", "carve the honeycomb, edge close-outs at the panel joints", "router", 3, 30, ["up_c1"])
	add("up_f2", "upper panels", "core and inner faces", "layup", d(h + 16), h + 16, ["up_core"])
	add("up_c2", "upper panels", "co-bond cure", "autoclave", 1, 6, ["up_f2"])
	add("up_pc", "upper panels", "post-cure", "oven", 1, 4, ["up_c2"])
	add("up_tr", "upper panels", "trim, drill the fastener pattern, install nutplates", "router", 3, 24, ["up_pc"])
	add("up_ndt", "upper panels", "C-scan", "ndt", 2, 16, ["up_tr"])
	h = q["frame_ply"] / LAYUP_M2_H
	add("fr_lay", "frames, bulkheads, walls", "frames F2-F4: plies on the mandrels (%.1f m2)" % q["frame_ply"], "layup", d(h), h, ["mandrel", "buy_pp"])
	add("fr_c", "frames, bulkheads, walls", "cure the frames, with the bay-wall and bulkhead laminates", "autoclave", 1, 6, ["fr_lay", "bk_lay"])
	add("bk_lay", "frames, bulkheads, walls", "bulkheads F1 and base (sandwich), flat bay-wall laminate", "layup", 3, 40, ["buy_pp"])
	add("fr_pc", "frames, bulkheads, walls", "post-cure", "oven", 1, 4, ["fr_c"])
	add("fr_tr", "frames, bulkheads, walls", "trim and drill the frames and bulkheads", "router", 3, 24, ["fr_pc"])
	add("wj", "frames, bulkheads, walls", "waterjet the bay walls and the wear strips", "waterjet", 1, 8, ["fr_pc", "buy_ti"])
	add("fr_ndt", "frames, bulkheads, walls", "C-scan and dimensional check", "ndt", 2, 16, ["fr_tr"])
	# metal
	add("ti", "metal parts", "machine %d titanium parts (%.0f h of spindle time)" % (q["ti_n"], q["ti_h"]), "mill", max(1, round(q["ti_h"] / 8 / 2)), q["ti_h"] * 1.3, ["buy_ti"])
	add("ti_fpi", "metal parts", "penetrant inspection, anodise, passivate the pins", "fpi", 2, 16, ["ti"])
	add("ti_cmm", "metal parts", "CMM first-article and dimensional reports", "cmm", 3, 24, ["ti_fpi"])
	add("gear", "metal parts", "assemble the three legs; functional deploy tests on the bench", "bench", 5, 60, ["ti_cmm", "buy_oleo", "wj"])
	# tiles
	nt = q["tiles"]
	add("tl_mill", "tiles", "machine %d tiles to the OML as designed (re-cut later to as-built)" % nt, "tilemill", max(1, round(nt * TILE_MILL_H / 8)), nt * TILE_MILL_H, ["buy_tile"])
	add("tl_coat", "tiles", "spray the coating, fire in the kiln at about 1200 C (batches of 12)", "kiln", math.ceil(nt / 12), nt * 0.3, ["tl_mill"])
	add("tl_wp", "tiles", "waterproof, densify the bond face, bond the felt pads", "tilebench", 4, 60, ["tl_coat"])
	# assembly and integration (the vehicle is one resource: the jig)
	add("as_fr", "assembly", "frames, bulkheads, bay walls and nose mass into the jig; bond and fasten", "jig", 6, 96, ["jigb", "fr_ndt", "buy_w"])
	add("as_lo", "assembly", "fit the lower skin, drill, bond and fasten (flush titanium fasteners)", "jig", 8, 128, ["as_fr", "lo_ndt"])
	add("as_vent", "assembly", "vents, equipment brackets and shelves, bonding straps", "jig", 4, 64, ["as_lo"])
	add("as_harn", "assembly", "harness and connectors installed and tested", "jig", 8, 128, ["as_vent"])
	add("as_eq", "assembly", "tanks, battery, avionics, actuators in; plumbing, proof and leak test", "jig", 10, 160, ["as_harn", "buy_tank"])
	add("as_gear", "assembly", "gear and doors installed; deploy tests on the vehicle", "jig", 4, 64, ["as_eq", "gear"])
	add("as_up", "assembly", "upper panels fitted and closed", "jig", 3, 48, ["as_gear", "up_ndt"])
	add("as_scan", "assembly", "laser-track the skin as built; re-cut the tile bond faces to it", "tilemill", 6, 60, ["as_up", "tl_wp"])
	add("as_tile", "assembly", "bond %d tiles (%d a shift, 24 h cure each batch), gap fillers, step-and-gap check" % (nt, TILE_BOND_PER_DAY), "jig",
	    math.ceil(nt / TILE_BOND_PER_DAY) + 2, nt * 2.0, ["as_scan"])
	add("as_pull", "assembly", "proof-test each tile's bond, blankets on", "jig", 4, 64, ["as_tile"])
	add("as_le", "assembly", "nose assembly and leading-edge segments bolted on; gaps set", "jig", 4, 64, ["as_pull", "buy_cf"])
	add("mp", "test", "mass properties: mass, CG, inertia; trim plates in the nose; re-measure", "massprop", 3, 48, ["as_le"])
	add("func", "test", "functional tests: power, avionics, actuators, RCS valves, gear release", "jig", 10, 160, ["mp"])
	add("vibt", "test", "vibration acceptance (test house)", "vib", 8, 64, ["func"])
	add("final", "test", "post-test inspection, tile check, final mass, ship", "jig", 5, 80, ["vibt"])
	return ops


def reorder_tiles_early(ops):
	"""sequence B: scan the lower skin and bond the tiles while the vehicle waits for its tanks; the equipment goes in
	afterwards, with the tiles under protective covers"""
	out = []
	for o in ops:
		o = list(o)
		if o[0] == "as_scan":
			o[6] = ["as_vent", "tl_wp"]
			o[2] = "laser-track the lower skin as built; re-cut the tile bond faces to it"
		elif o[0] == "as_tile":
			o[6] = ["as_scan"]
		elif o[0] == "as_pull":
			o[6] = ["as_tile"]
		elif o[0] == "as_harn":
			o[6] = ["as_pull"]
		elif o[0] == "as_le":
			o[6] = ["as_up", "buy_cf"]
		out.append(tuple(o))
	return out


def schedule(ops):
	"""list scheduling: each operation as early as its predecessors and a free unit of its station allow (working days)"""
	by = {o[0]: o for o in ops}
	done, start, finish = set(), {}, {}
	busy = {k: [] for k in MACHINES}                          # per station: list of (start, end)
	order = []
	while len(done) < len(ops):
		ready = [o for o in ops if o[0] not in done and all(p in done for p in o[6])]
		ready.sort(key=lambda o: max([finish[p] for p in o[6]] + [0.0]))
		o = ready[0]
		t0 = max([finish[p] for p in o[6]] + [0.0])
		cap = MACHINES[o[3]][4]
		t = t0
		while True:
			over = [b for b in busy[o[3]] if b[0] < t + o[4] - 1e-9 and b[1] > t + 1e-9]
			if len(over) < cap:
				break
			t = min(b[1] for b in over)
		start[o[0]], finish[o[0]] = t, t + o[4]
		busy[o[3]].append((t, t + o[4]))
		done.add(o[0])
		order.append(o[0])
	return start, finish


def critical_path(ops, start, finish):
	by = {o[0]: o for o in ops}
	end = max(finish, key=finish.get)
	path = [end]
	while True:
		o = by[path[-1]]
		if not o[6]:
			break
		cand = max(o[6], key=lambda p: finish[p])
		if finish[cand] < start[o[0]] - 1e-6:                  # waited for a station, not a predecessor
			rivals = [k for k in finish if abs(finish[k] - start[o[0]]) < 1e-6 and by[k][3] == o[3]]
			if rivals:
				cand = rivals[0]
		path.append(cand)
	return path[::-1]


# ------------------------------------------------------------------------------------------------ figures
FAM_COL = {"buy": "#9aa0a6", "tooling": "#8e6c8a", "lower skin": "#2a6fb0", "upper panels": "#4f9bd9",
           "frames, bulkheads, walls": "#7fb3e0", "metal parts": "#b0722a", "tiles": "#333333", "assembly": "#3c8d5a",
           "test": "#c0392b"}


def plot_gantt(ops, start, finish, path, fn):
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	fams = list(FAM_COL)
	rows = sorted(ops, key=lambda o: (fams.index(o[1]), start[o[0]]))
	fig, ax = plt.subplots(figsize=(13.0, 0.19 * len(rows) + 1.4))
	for k, o in enumerate(rows):
		crit = o[0] in path
		ax.barh(k, finish[o[0]] - start[o[0]], left=start[o[0]], height=0.72, color=FAM_COL[o[1]],
		        edgecolor="#c0392b" if crit else "none", linewidth=1.4 if crit else 0)
		ax.text(finish[o[0]] + 1.5, k, o[2][:70], va="center", fontsize=6.3, color="0.2")
	ax.set_yticks(range(len(rows)))
	ax.set_yticklabels(["%s" % o[1] for o in rows], fontsize=6.3)
	ax.invert_yaxis()
	span = max(finish.values())
	ax.set_xlim(0, span * 1.55)
	ax.set_xlabel("working days from the start (one shift, 5 days a week; %.0f days = %.1f months)" % (span, span / 21.0))
	ax.grid(axis="x", color="0.9")
	ax.set_axisbelow(True)
	ax.set_title("Building the first waverider: every operation as soon as its inputs and its machine allow "
	             "(red outline: the critical path)", fontsize=10)
	fig.tight_layout()
	fig.savefig(fn, dpi=110)
	plt.close(fig)


def plot_tiles(tiles, fn):
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	from matplotlib.patches import Rectangle
	from matplotlib import cm, colors
	fig, (ax, bx) = plt.subplots(1, 2, figsize=(13.0, 4.8), gridspec_kw=dict(width_ratios=[2.3, 1]))
	sags = np.array([1000 * t["sag"] for t in tiles])
	norm = colors.Normalize(0, max(sags.max(), 1.0))
	from matplotlib.patches import Polygon
	for t in tiles:
		xx = np.linspace(t["x"][0], t["x"][1], 25)
		top = np.minimum(t["y"][1], np.array([C.edge_y(x) - LE_W for x in xx]))
		ok = top > t["y"][0]
		xx, top = xx[ok], top[ok]
		for sg in (1, -1):
			poly = np.r_[np.c_[xx, sg * top], np.c_[xx[::-1], np.full(len(xx), sg * t["y"][0])]]
			ax.add_patch(Polygon(poly, closed=True, fc=cm.viridis(norm(1000 * t["sag"])), ec="white", lw=0.8,
			                     hatch=None if t["full"] else "///"))
	xs = np.linspace(0, L, 300)
	ye = np.array([C.edge_y(x) for x in xs])
	ax.plot(xs, ye, "k", lw=1), ax.plot(xs, -ye, "k", lw=1)
	ax.plot(xs, np.maximum(ye - LE_W, 0), color="0.5", lw=0.6, ls="--"), ax.plot(xs, -np.maximum(ye - LE_W, 0), color="0.5", lw=0.6, ls="--")
	ax.axvline(LE_X0, color="0.5", lw=0.6, ls="--")
	ax.set_aspect("equal")
	ax.set_xlim(0, L + 0.02)
	ax.set_xlabel("x [m]")
	ax.set_ylabel("y [m]")
	ax.set_title("The lower surface in 150 mm tiles, coloured by how far each tile's face curves out of a plane (sag);\n"
	             "hatched: cut tiles at the edges. Ahead of the dashed line: the C/SiC nose; outside: the leading edges", fontsize=9)
	sm = cm.ScalarMappable(norm=norm, cmap="viridis")
	fig.colorbar(sm, ax=ax, fraction=0.025, pad=0.01, label="sag [mm]")
	bx.hist(sags, bins=15, color="#2a6fb0")
	bx.set_xlabel("sag [mm]")
	bx.set_ylabel("tiles (each side)")
	bx.set_title("Sag per tile: the raw block must be 40 mm + sag + 4 mm", fontsize=9)
	fig.tight_layout()
	fig.savefig(fn, dpi=110)
	plt.close(fig)


# the factory: zones (x, y, w, h [m], label, colour) and where each machine goes (id, x, y)
ZONES = [
	(0, 0, 10, 14, "goods in,\nstores", "#eeeeee"),
	(10, 0, 22, 14, "composites: ISO 8 clean room (20 C, 40-65 % RH)", "#e3eef9"),
	(32, 0, 12, 14, "autoclave and oven bay", "#d6e6f5"),
	(44, 0, 10, 14, "trim, drill\n(dust-extracted)", "#cfe0f0"),
	(44, 14, 10, 10, "NDT", "#e8e0f0"),
	(0, 14, 24, 12, "metal shop", "#f6ead9"),
	(24, 14, 20, 12, "tile shop (sealed: silica dust)", "#e6e6e6"),
	(0, 26, 34, 18, "assembly and integration hall (high bay, 2 t crane, ISO 8 tent for the TPS)", "#e2f1e6"),
	(34, 26, 20, 18, "test: mass properties, functional,\ngear deploy; QA, MRB, offices", "#f8e1de"),
]
PLACES = [("freezer", 11, 9.5), ("cutter", 15, 8.5), ("layup", 21, 9.5), ("layup", 21, 2.0), ("autoclave", 33, 5.5),
          ("oven", 39.5, 7.5), ("router", 46, 7), ("ndt", 46, 17), ("mill", 2, 20), ("mill", 7, 20), ("waterjet", 13, 21),
          ("cmm", 18.5, 20.5), ("fpi", 3, 15), ("tilemill", 25, 20.5), ("spray", 31, 20.5), ("kiln", 36, 21),
          ("tilebench", 25, 15.2), ("jig", 12, 33), ("tracker", 19, 37), ("bench", 24, 28), ("massprop", 37, 35)]


def plot_factory(fn):
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	from matplotlib.patches import Rectangle, FancyArrowPatch
	fig, ax = plt.subplots(figsize=(13.0, 11.0))
	for x, y, w, h, lab, col in ZONES:
		ax.add_patch(Rectangle((x, y), w, h, fc=col, ec="0.35", lw=1.2))
		ax.text(x + 0.4, y + h - 0.5, lab, fontsize=8.5, va="top", color="0.2", weight="bold")
	for mid, x, y in PLACES:
		name, zone, spec, (w, d), cap = MACHINES[mid]
		ax.add_patch(Rectangle((x, y), w, d, fc="white", ec="0.2", lw=0.9))
		ax.text(x + w / 2, y + d / 2, name.replace(" with laser projectors", "\n+ laser projector").replace(" ", "\n", 1) if w < 5 else name,
		        fontsize=6.2, ha="center", va="center")
	# the vehicle in the jig, to scale
	xs = np.linspace(0, L, 60)
	ye = np.array([C.edge_y(x) for x in xs])
	ax.fill(12.5 + np.r_[xs, xs[::-1]], 34.25 + np.r_[ye, -ye[::-1]], color="#3c8d5a", alpha=0.7)
	ax.text(14.0, 32.4, "vehicle (2.8 m), to scale", fontsize=6.5, ha="center")
	ax.add_patch(Rectangle((9.5, 30.0), 14.0, 10.0, fc="none", ec="#3c8d5a", lw=1.0, ls="--"))
	ax.text(9.8, 39.4, "ISO 8 tent (TPS bonding, integration)", fontsize=6.8, color="#3c8d5a")
	for x, y, w, d, lab in ((1, 28, 5, 4, "tool crib,\nfastener store"), (1, 34, 5, 5, "harness\nbench"), (27, 38, 5, 4, "TPS repair\nbench"),
	                        (38, 28, 6, 4, "gear deploy rig"), (46, 28, 6, 8, "QA, MRB,\nengineering"), (46, 38, 6, 5, "shipping door,\ntransport container")):
		ax.add_patch(Rectangle((x, y), w, d, fc="white", ec="0.2", lw=0.9))
		ax.text(x + w / 2, y + d / 2, lab, fontsize=6.2, ha="center", va="center")
	flows = [((10, 7), (11, 7), "prepreg"), ((16.5, 8.5), (21, 8.5), ""), ((27, 6), (33, 6), "bagged tools"),
	         ((42.5, 7), (46, 7), "cured parts"), ((49, 12), (49, 17), ""), ((46, 20), (30, 30), "skins, frames"),
	         ((12, 20), (14, 32), "fittings, gear"), ((28, 17), (20, 31), "tiles"), ((5, 13.8), (5, 15), "plate, bar"),
	         ((28, 35), (37, 36), "vehicle")]
	for a, b, lab in flows:
		ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=12, color="#c0392b", lw=1.3,
		                             connectionstyle="arc3,rad=0.12" if lab == "to the launch site" else "arc3,rad=0"))
		if lab:
			ax.text(0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]) + 0.4, lab, fontsize=6.8, color="#c0392b", ha="center")
	ax.set_xlim(-1, 55)
	ax.set_ylim(-1, 45)
	ax.set_aspect("equal")
	ax.set_xlabel("m")
	ax.set_ylabel("m")
	ax.set_title("A factory for one or two waveriders: about 54 x 44 m (2400 m²). Machines to scale; red: the flow of parts", fontsize=10)
	fig.tight_layout()
	fig.savefig(fn, dpi=110)
	plt.close(fig)


def plot_bagging(fn):
	"""the lay-up and vacuum-bag stack on the lower-skin tool, and the autoclave cycle"""
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	from matplotlib.patches import Rectangle
	fig, (ax, bx) = plt.subplots(1, 2, figsize=(13.0, 4.6), gridspec_kw=dict(width_ratios=[1, 1.25]))
	layers = [("vacuum bag (nylon film), sealant tape at the edges", 0.6, "#f4d03f"),
	          ("breather (polyester felt): lets the air reach the port", 1.6, "#d5d8dc"),
	          ("perforated release film: resin bleeds, the bag does not stick", 0.4, "#aed6f1"),
	          ("peel ply: leaves a clean surface to bond to", 0.4, "#fadbd8"),
	          ("4 plies IM7/BMI: 90, -45, +45, 0 (the outer face)", 1.2, "#2e2e2e"),
	          ("release agent on the tool", 0.3, "#abebc6"),
	          ("tool: high-temperature CFRP moulded on the master", 3.0, "#5d6d7e")]
	z = 0
	for name, t, col in layers:
		ax.add_patch(Rectangle((0, z - t), 1, t, fc=col, ec="0.3", lw=0.6))
		ax.text(1.05, z - t / 2, name, fontsize=7.6, va="center")
		z -= t
	ax.text(0.5, 0.8, "vacuum port  \u2193", fontsize=7.6, ha="center")
	ax.set_xlim(-0.1, 3.6)
	ax.set_ylim(z - 0.5, 1.6)
	ax.set_axis_off()
	ax.set_title("The bag on the outer face's first cure (thicknesses not to scale)", fontsize=9.5)
	t = np.array([0, 85, 445, 535, 600])
	T = np.array([20, 190, 190, 60, 60])
	bx.plot(t / 60, T, color="#c0392b", lw=2, label="part temperature [C]")
	tp = np.array([0, 20, 540, 560, 600]) / 60
	P = np.array([0, 6, 6, 0, 0])
	bx.set_xlabel("hours")
	bx.set_ylabel("temperature [C]", color="#c0392b")
	b2 = bx.twinx()
	b2.plot(tp, P, color="#2a6fb0", lw=2)
	b2.set_ylabel("autoclave pressure [bar] (3 for the honeycomb co-bond)", color="#2a6fb0")
	b2.set_ylim(0, 8)
	bx.set_ylim(0, 260)
	bx.annotate("ramp 2 C/min", (0.8, 105), fontsize=8)
	bx.annotate("6 h at 190 C: the resin gels and cures", (2.0, 198), fontsize=8)
	bx.annotate("cool at 2 C/min under pressure", (7.4, 130), fontsize=8)
	bx.annotate("pressure on from the start, vented below 60 C;\nthen 6 h at 230 C free-standing in the oven", (3.2, 30), fontsize=8)
	bx.set_title("A BMI autoclave cycle (typical): 10 hours, vacuum throughout", fontsize=9.5)
	fig.tight_layout()
	fig.savefig(fn, dpi=110)
	plt.close(fig)


# ------------------------------------------------------------------------------------------------ main
def quantities():
	a_lo, a_up = skin_areas()
	fr = frame_perimeters()
	frame_ply = sum(p for n, (x, k, p, a) in fr.items() if k == "ring") * FRAME_DEV * FRAME_PLIES
	tiles = tile_catalogue()
	ti = titanium_parts()
	ti_h = sum(ti_hours(st, fi, ar) * n for name, n, st, fi, ar in ti)
	ti_n = sum(n for name, n, st, fi, ar in ti)
	return dict(skin_lo=a_lo, skin_up=a_up, frames=fr, frame_ply=frame_ply, tiles_l=tiles, tiles=2 * len(tiles), ti=ti, ti_h=ti_h, ti_n=ti_n)


def main():
	q = quantities()
	a = q["skin_lo"] + q["skin_up"]
	ply_face = a * FACE_PLIES * (1 + DOUBLERS)
	pp = (2 * ply_face + q["frame_ply"] + 0.6 * 16) * (1 + NEST_SCRAP)
	print("BILL OF MATERIALS (composites)")
	print("  skin areas (inner mould line): lower %.2f m2, upper %.2f m2" % (q["skin_lo"], q["skin_up"]))
	print("  ply area: skins %.1f m2 (2 faces x %d plies, +%.0f %% doublers), frames %.1f m2, bulkheads and walls about %.1f m2"
	      % (2 * ply_face, FACE_PLIES, 100 * DOUBLERS, q["frame_ply"], 0.6 * 16))
	print("  prepreg to buy: %.0f m2 (%.0f kg) at %.0f %% nesting scrap; honeycomb %.1f m2; film adhesive %.1f m2"
	      % (pp, pp * PREPREG_KG_M2, 100 * NEST_SCRAP, a * (1 + CORE_SCRAP), 2 * a))
	t = q["tiles_l"]
	full = sum(1 for x in t if x["full"])
	print("TILES: %d (%d each side, %d full and %d cut at the edges), %d unique shapes (the sides mirror)"
	      % (2 * len(t), len(t), full, len(t) - full, len(t)))
	print("  sag: median %.1f mm, max %.1f mm; slope max %.1f deg; raw block height up to %.0f mm"
	      % (1000 * np.median([x["sag"] for x in t]), 1000 * max(x["sag"] for x in t), max(x["slope"] for x in t), 1000 * max(x["block_h"] for x in t)))
	print("TITANIUM:")
	for name, n, st, fi, ar in q["ti"]:
		bv = st[0] * st[1] * st[2]
		print("  %-58s x%-2d stock %3.0f x %3.0f x %3.0f mm, buy-to-fly %4.1f, %5.1f h each"
		      % (name, n, 1000 * st[0], 1000 * st[1], 1000 * st[2], bv / fi, ti_hours(st, fi, ar)))
	print("  total %d parts, %.0f h of spindle time" % (q["ti_n"], q["ti_h"]))
	ops = routings(q)
	start, finish = schedule(ops)
	path = critical_path(ops, start, finish)
	span = max(finish.values())
	lab = sum(o[5] for o in ops)
	print("SCHEDULE: %.0f working days (%.1f months); %d operations; %.0f labour hours in house (%.1f person-years at 1650 h)"
	      % (span, span / 21, len(ops), lab, lab / 1650))
	print("  critical path: " + " -> ".join(path))
	use = {}
	for o in ops:
		use[o[3]] = use.get(o[3], 0) + o[4]
	print("  station days: " + ", ".join("%s %.0f" % (k, v) for k, v in sorted(use.items(), key=lambda kv: -kv[1]) if k != "supplier"))
	fam = {}
	for o in ops:
		fam[o[1]] = fam.get(o[1], 0) + o[5]
	print("  labour by family: " + ", ".join("%s %.0f h" % kv for kv in fam.items() if kv[1]))
	opsb = reorder_tiles_early(ops)
	sb, fb = schedule(opsb)
	pb = critical_path(opsb, sb, fb)
	print("SEQUENCE B (tiles while waiting for the tanks): %.0f working days; critical path: %s" % (max(fb.values()), " -> ".join(pb)))
	plot_gantt(ops, start, finish, path, os.path.join(DOCS, "wr_mfg_schedule.png"))
	plot_tiles(t, os.path.join(DOCS, "wr_mfg_tiles.png"))
	plot_factory(os.path.join(DOCS, "wr_mfg_factory.png"))
	plot_bagging(os.path.join(DOCS, "wr_mfg_bagging.png"))
	return q, ops, start, finish, path


if __name__ == "__main__":
	main()
