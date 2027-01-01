"""The waverider as a vehicle (step 19, README chapter 23): shape, control surfaces, aerodynamic database, mass,
balance, JSBSim model. Run it to regenerate aircraft/waverider/waverider.xml and print the vehicle report.

Step 18 (lv/waverider.py) found a cone-derived waverider that fits the HL-20's place in the fairing: Mach 14 design,
12 deg shock, 2.82 m long, 0.98 m span, 0.354 m^3, leading edges blunted to 40 mm. This module makes it a vehicle:

- control surfaces: two elevons and a body flap on the lower surface's trailing edge, two fins on the upper surface
  with a rudder each (deflected together they yaw the vehicle; opened apart they are the speedbrake);
- aerodynamics in two regimes, blended through the transonic range like the HL-20's (ASSUMED there):
  * supersonic and hypersonic (M >= 1.5): the step-18 panel method (tangent wedge on windward panels, Prandtl-Meyer
    expansion on leeward ones, the base at -1/M^2), now with the surfaces as hinged panels, sideslip, the body's
    rotation (damping), the fins in the flow the upper surface leaves them (expanded at angle of attack: the fins fade,
    as the Shuttle's rudder did), plus skin friction and the blunt edges;
  * subsonic (M <= 0.8): a vortex-lattice model of the vehicle's mean surface and fins, with the leading-edge vortices
    of a slender sharp-edged wing added by Polhamus's suction analogy, the ground effect from a mirror image of the
    lattice, and the base drag;
- the mass budget placed in the body, the centre of gravity, the inertias, the static stability and trim;
- the JSBSim model, aircraft/waverider/waverider.xml.

Frames as everywhere in launchsim: structural x aft from the nose, y right, z up [m] (the waverider's z = 0 is its
design cone's axis, above the vehicle); body X forward, Y right, Z down. Moments in the tables are about the
aerodynamic reference point (AERORP below); JSBSim moves them to the centre of gravity.

  python3 lv/wr_vehicle.py              # tables (cached in aircraft/waverider/aero.npz), XML, report
  PYTHONPATH=.pylib python3 lv/wr_vehicle.py --jsbsim     # the same, plus the JSBSim checks
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import waverider as W  # noqa: E402

G = W.G

# ---------------------------------------------------------------------------------------------- the shape
R_LE = 0.040                                # leading-edge and nose radius [m] (step 18: the 2,400 K choice)
WR = W.Waverider(r_le=R_LE, ny=41, nx=40)   # the vehicle: the fold-free shape of step 23 (README 27.3), the defaults of W.Waverider
LENGTH, SPAN, S_REF = WR.length, WR.span, WR.planform
C_REF, B_REF = LENGTH, SPAN
X_REF = 0.62 * LENGTH                       # aerodynamic reference point (structural) [m]: see the README for the choice
Z_REF = 0.5 * (WR.up[WR.up.shape[0] // 2, -1, 2] + WR.lo[WR.lo.shape[0] // 2, -1, 2])   # ... at mid-depth of the base

# control surfaces (ASSUMED sizes, see the README): flaps hinge on the lower surface at X_HINGE; the rows of the
# step-18 mesh (meridional planes, numbered from the left tip) give their spanwise extent
X_HINGE = LENGTH - 0.22                      # 22 cm chord
FLAPS = {"bf": (-0.13, 0.13), "elr": (0.15, 0.43), "ell": (-0.43, -0.15)}     # |y| range at the hinge [m]
FIN = {"y": 0.25, "x0": 2.02, "c_root": 0.80, "c_tip": 0.36, "h": 0.24, "cant": 15.0, "rud": 0.35}   # rudder: chord fraction
SURF = ("ell", "elr", "bf", "rul", "rur")
SURF_LIM = {"ell": (-30, 30), "elr": (-30, 30), "bf": (-20, 30), "rul": (-30, 30), "rur": (-30, 30)}
# sign conventions: flaps trailing edge down positive; rudders trailing edge LEFT positive (both)


def _upper_z(y):
	ys, zs = WR.up[:, 0, 1], WR.up[:, 0, 2]
	return np.interp(y, ys, zs)


def _rows(n1=26, n2=8):
	"""the step-18 surfaces resampled so that every row has a station at the hinge line: per row j, upper and lower
	points (ny, n, 3)"""
	ny = WR.up.shape[0]
	up, lo = [], []
	for j in range(ny):
		xl = WR.xle[j]
		if xl < X_HINGE - 0.05:
			t = np.linspace(0, 1, n1)
			xa = xl + (X_HINGE - xl) * (1 - np.cos(t * math.pi / 2))
			xs = np.r_[xa, np.linspace(X_HINGE, LENGTH, n2 + 1)[1:]]
		else:
			t = np.linspace(0, 1, n1 + n2)
			xs = xl + (LENGTH - xl) * (1 - np.cos(t * math.pi / 2))
		u = np.stack([xs, np.full_like(xs, WR.up[j, 0, 1]), np.full_like(xs, WR.up[j, 0, 2])], -1)
		lx = WR.lo[j, :, 0]
		l = np.stack([xs, np.interp(xs, lx, WR.lo[j, :, 1]), np.interp(xs, lx, WR.lo[j, :, 2])], -1)
		up.append(u), lo.append(l)
	return np.array(up), np.array(lo)


UP, LO = _rows()


def _tri(P, j, k, tag, out):
	a, b, c, d = P[j, k], P[j + 1, k], P[j + 1, k + 1], P[j, k + 1]
	out.append((a, b, c, tag)), out.append((a, c, d, tag))


def body_triangles():
	"""the closed body as triangles with tags: upper, lower, base and the flaps (bf, elr, ell: lower-surface panels
	behind the hinge, by the row's lateral position at the hinge)"""
	ny, n = UP.shape[:2]
	out = []
	for j in range(ny - 1):
		for k in range(n - 1):
			_tri(UP, j, k, "upper", out)
			tag = "lower"
			if LO[j, k, 0] >= X_HINGE - 1e-9 and LO[j + 1, k, 0] >= X_HINGE - 1e-9:
				ym = 0.5 * (LO[j, k, 1] + LO[j + 1, k, 1])
				for name, (y0, y1) in FLAPS.items():
					if y0 <= ym <= y1:
						tag = name
			_tri(LO, j, k, tag, out)
		a, b, c, d = UP[j, -1], UP[j + 1, -1], LO[j + 1, -1], LO[j, -1]
		out.append((a, b, c, "base")), out.append((a, c, d, "base"))
	return out


def _plate_grid(c0, c1, c2, c3, nu=6, nv=4):
	"""a flat quadrilateral (c0 root LE, c1 root TE, c2 tip TE, c3 tip LE) as nu x nv quads"""
	u = np.linspace(0, 1, nu + 1)[:, None, None]
	v = np.linspace(0, 1, nv + 1)[None, :, None]
	root = c0 + (c1 - c0) * u
	tip = c3 + (c2 - c3) * u
	return root + (tip - root) * v                               # (nu+1, nv+1, 3)


def fin_geometry(side):
	"""fixed part and rudder of one fin: corner points (structural). side +1 right, -1 left"""
	f = FIN
	y0 = side * f["y"]
	z0 = float(_upper_z(abs(y0))) - 0.005
	cant = math.radians(f["cant"])
	up = np.array([0.0, side * math.sin(cant), math.cos(cant)])   # spanwise direction of the fin (canted outward)
	r_le = np.array([f["x0"], y0, z0])
	r_te = np.array([f["x0"] + f["c_root"], y0, z0])
	t_te = r_te + up * f["h"]
	t_le = t_te - np.array([f["c_tip"], 0, 0])
	rf = f["rud"]
	rh = r_te - np.array([rf * f["c_root"], 0, 0])               # hinge line, root and tip
	th = t_te - np.array([rf * f["c_tip"], 0, 0])
	return (r_le, rh, th, t_le), (rh, r_te, t_te, th)


def _rot(axis, ang):
	axis = np.asarray(axis, float) / np.linalg.norm(axis)
	k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
	return np.eye(3) + math.sin(ang) * k + (1 - math.cos(ang)) * k @ k


def _hinge_axis(name):
	"""a flap's hinge: a point and the unit axis (pointing to +y), on the lower surface at X_HINGE"""
	y0, y1 = FLAPS[name]
	pts = []
	for j in range(LO.shape[0]):
		kk = np.where(np.abs(LO[j, :, 0] - X_HINGE) < 1e-9)[0]
		if len(kk) and y0 - 0.03 <= LO[j, kk[0], 1] <= y1 + 0.03:
			pts.append(LO[j, kk[0]])
	pts = np.array(pts)
	a, b = pts[np.argmin(pts[:, 1])], pts[np.argmax(pts[:, 1])]
	return a, (b - a) / np.linalg.norm(b - a)


def panels(defl=None):
	"""all panels for deflections defl [deg]: centroids, outward unit normals, areas, tags (structural frame). Fins
	are thin plates with both faces as panels"""
	d = {k: 0.0 for k in SURF}
	d.update(defl or {})
	tris = body_triangles()
	T = np.array([[a, b, c] for a, b, c, _ in tris])
	tags = np.array([t for *_, t in tris])
	for name in FLAPS:
		if d[name]:
			p, ax = _hinge_axis(name)
			R = _rot(ax, math.radians(d[name]))                  # about +y: positive turns the trailing edge down (-z)
			sel = tags == name
			T[sel] = (T[sel] - p) @ R.T + p
	n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
	area = 0.5 * np.linalg.norm(n, axis=1)
	ok = area > 1e-10
	T, n, area, tags = T[ok], n[ok], area[ok], tags[ok]
	n = n / (2 * area[:, None])
	cen = T.mean(axis=1)
	want = np.where(tags == "upper", 1.0, np.where(tags == "base", 0.0, -1.0))
	flip = np.where(tags == "base", n[:, 0] < 0, n[:, 2] * want < 0)
	n[flip] *= -1
	C, N, A, TG = [cen], [n], [area], [tags]
	for side, tag in ((1, "r"), (-1, "l")):
		fixed, rud = fin_geometry(side)
		key = "ru" + tag
		if d[key]:
			ax = rud[3] - rud[0]                                   # hinge, root to tip
			R = _rot(ax, math.radians(d[key]) * (-1.0 if ax[2] > 0 else 1.0))
			rud = tuple((np.asarray(q) - rud[0]) @ R.T + rud[0] for q in rud)
		for corners, tg in ((fixed, "fin" + tag), (rud, key)):
			g = _plate_grid(*[np.asarray(q, float) for q in corners])
			a, b, c, e = g[:-1, :-1], g[1:, :-1], g[1:, 1:], g[:-1, 1:]
			nn = 0.5 * np.cross(c - a, e - b)
			ar = np.linalg.norm(nn, axis=-1)
			nn = (nn / ar[..., None]).reshape(-1, 3)
			ce = ((a + b + c + e) / 4).reshape(-1, 3)
			ar = ar.reshape(-1)
			for sg in (1, -1):
				C.append(ce), N.append(sg * nn), A.append(ar), TG.append(np.full(len(ar), tg))
	return np.concatenate(C), np.concatenate(N), np.concatenate(A), np.concatenate(TG)


# --------------------------------------------------------------------------- supersonic and hypersonic: panels
_WS = {}


def _wedge_state(M, delta):
	"""Mach and pressure ratio behind the weak oblique shock that turns the flow by delta [rad] (NaN if detached)"""
	key = round(float(M), 4)
	if key not in _WS:
		mu = math.asin(1 / M)
		b = np.linspace(mu + 1e-6, math.radians(89.9), 4000)
		dd, M2, pr = W.oblique(M, b)
		k = int(np.argmax(dd))
		_WS[key] = (dd[:k + 1], M2[:k + 1], pr[:k + 1])
	dd, M2, pr = _WS[key]
	delta = np.atleast_1d(delta)
	m, p = np.interp(delta, dd, M2), np.interp(delta, dd, pr)
	bad = delta > dd[-1]
	return np.where(bad, np.nan, m), np.where(bad, np.nan, p)


def _expansion_state(M, turn):
	turn = np.atleast_1d(turn)
	Ms = np.geomspace(M, 400.0, 3000)
	nus = W.pm_nu(Ms)
	M2 = np.interp(W.pm_nu(M) + turn, nus, Ms)
	pr = ((1 + 0.5 * (G - 1) * M ** 2) / (1 + 0.5 * (G - 1) * M2 ** 2)) ** (G / (G - 1))
	return M2, pr


def _cp_incl(M, s):
	"""pressure coefficient of panels inclined at sin(delta) = s to a uniform stream of Mach M: tangent wedge windward,
	Prandtl-Meyer leeward. Beyond the wedge's detachment angle the pressure rises from the detachment value to the
	stagnation value as sin^2 (a Newtonian-shaped bridge, continuous: plain Newtonian there would drop the pressure by
	half at low supersonic Mach)"""
	delta = np.arcsin(np.clip(s, -1, 1))
	cp = np.zeros(len(s))
	wind = s > 0
	if wind.any():
		_wedge_state(M, 0.0)                                     # (fills the cache)
		dd, _, pr = _WS[round(float(M), 4)]
		d_det, cp_det, cpm = dd[-1], (pr[-1] - 1) / (0.5 * G * M ** 2), W.cp_max(M)
		dw = delta[wind]
		c = np.interp(dw, dd, (pr - 1) / (0.5 * G * M ** 2))
		s2, s2d = np.sin(dw) ** 2, math.sin(d_det) ** 2
		cp[wind] = np.where(dw <= d_det, c, cp_det + (cpm - cp_det) * (s2 - s2d) / (1 - s2d))
	if (~wind).any():
		cp[~wind] = W.expansion_cp(M, -delta[~wind])
	return cp


def _fin_inflow(M, vs):
	"""the flow the upper surface hands the fins: Mach, static pressure / free stream, direction (structural). The
	upper surface at the fin root is inclined to the stream by asin(n.v); it compresses or expands the flow, which then
	runs along it"""
	yf = FIN["y"]
	dz = (_upper_z(yf + 0.01) - _upper_z(yf - 0.01)) / 0.02
	n = np.array([0.0, -dz, 1.0]) / math.hypot(dz, 1.0)          # the right fin's root; mirror for the left
	out = []
	for nn in (n, n * np.array([1, -1, 1])):
		s = float(nn @ vs)
		if s > 0:
			m2, pr = _wedge_state(M, math.asin(s))
			if not np.isfinite(m2[0]):
				m2, pr = np.array([0.0]), np.array([1 + 0.5 * G * M ** 2 * W.cp_max(M) * s * s])
		else:
			m2, pr = _expansion_state(M, -math.asin(s))
		vt = vs - s * nn
		out.append((float(m2[0]), float(pr[0]), vt / np.linalg.norm(vt)))
	return out


def hyp_pressure(M, alpha, beta=0.0, defl=None, rates=(0.0, 0.0, 0.0), V=1000.0, geom=None):
	"""per-panel pressure coefficients (free-stream dynamic pressure) and the panel set. rates (p, q, r) [rad/s] in
	body axes with airspeed V [m/s] change each panel's local inclination (damping derivatives)"""
	C, N, A, TG = geom if geom is not None else panels(defl)
	a, b = math.radians(alpha), math.radians(beta)
	vb = np.array([math.cos(a) * math.cos(b), math.sin(b), math.sin(a) * math.cos(b)])
	vs = np.array([-vb[0], vb[1], -vb[2]])                      # the vehicle's motion, structural axes
	w_s = np.array([-rates[0], rates[1], -rates[2]])            # body rates -> structural axes
	r = C - np.array([X_REF, 0.0, Z_REF])
	vloc = V * vs + np.cross(w_s, r)                             # each panel's motion through the air
	sp = np.linalg.norm(vloc, axis=1)
	s = np.einsum("ij,ij->i", N, vloc) / sp
	k2 = (sp / V) ** 2
	cp = np.zeros(len(C))
	fin = np.char.startswith(TG.astype(str), "fin") | np.char.startswith(TG.astype(str), "ru")
	body = ~fin & (TG != "base")
	cp[body] = _cp_incl(M, s[body]) * k2[body]
	cp[TG == "base"] = -1.0 / M ** 2
	inflow = _fin_inflow(M, vs)
	for side, (m2, pr, vt) in zip(("r", "l"), inflow):
		sel = fin & np.char.endswith(TG.astype(str), side)
		if m2 < 1.05:                                           # the upper surface has no supersonic flow for the fin
			cp[sel] = (pr - 1) / (0.5 * G * M ** 2)
			continue
		vl = vt[None, :] * V + np.cross(w_s, r[sel])
		sl = np.einsum("ij,ij->i", N[sel], vl) / np.linalg.norm(vl, axis=1)
		cl = _cp_incl(m2, sl)
		cp[sel] = (pr * (1 + 0.5 * G * m2 ** 2 * cl) - 1) / (0.5 * G * M ** 2)
	return cp, (C, N, A, TG)


def forces(cp, geom, ref=(X_REF, 0.0, Z_REF)):
	"""body-axis coefficients [CX, CY, CZ, Cl, Cm, Cn] (S_REF; Cl, Cn per span, Cm per length) about ref"""
	C, N, A, TG = geom
	nb = np.stack([-N[:, 0], N[:, 1], -N[:, 2]], -1)
	cb = C - np.asarray(ref)
	pb = np.stack([-cb[:, 0], cb[:, 1], -cb[:, 2]], -1)
	F = -(cp * A) @ nb / S_REF
	Mo = -(cp * A) @ np.cross(pb, nb) / S_REF
	return np.r_[F, Mo[0] / B_REF, Mo[1] / C_REF, Mo[2] / B_REF]


def hyp_coeffs(M, alpha, beta=0.0, defl=None, rates=(0, 0, 0), V=1000.0, geom=None):
	"""inviscid panel-method coefficients (no friction, no edge bluntness)"""
	cp, g = hyp_pressure(M, alpha, beta, defl, rates, V, geom)
	return forces(cp, g)


def lift_drag(c, alpha):
	a = math.radians(alpha)
	return -c[2] * math.cos(a) + c[0] * math.sin(a), -c[0] * math.cos(a) - c[2] * math.sin(a)


# ------------------------------------------------------------------------------- subsonic: the vortex lattice
def _biot(P, A, B, eps=1e-10):
	"""velocity at points P (n,3) induced by unit-strength straight vortex segments A->B (m,3): (n, m, 3)"""
	r1 = P[:, None, :] - A[None, :, :]
	r2 = P[:, None, :] - B[None, :, :]
	c = np.cross(r1, r2)
	c2 = np.einsum("ijk,ijk->ij", c, c)
	n1, n2 = np.linalg.norm(r1, axis=-1), np.linalg.norm(r2, axis=-1)
	r0 = (B - A)[None, :, :]
	k = np.einsum("ijk,ijk->ij", r0, r1 / np.maximum(n1, 1e-12)[..., None] - r2 / np.maximum(n2, 1e-12)[..., None])
	l2 = np.einsum("ijk,ijk->ij", r0, r0)
	small = (c2 <= eps * l2) | (l2 < 1e-16) | (n1 < 1e-9) | (n2 < 1e-9)
	f = np.where(small, 0.0, k / (4 * math.pi * np.where(small, 1.0, c2)))
	return c * f[..., None]


def _mean_grid(nspan=24, nc=12, nflap=3):
	"""the lattice on the body's mean surface (half-way between upper and lower): rows across the span, nc chordwise
	panels per row of which nflap behind the hinge. Returns grid points (nspan+1, nc+1, 3)"""
	ny = UP.shape[0]
	ys = WR.up[:, 0, 1]
	yq = SPAN / 2 * np.cos(np.linspace(math.pi, 0, nspan + 1))       # clustered at the tips
	rows = []
	for j in range(ny):
		xl = WR.xle[j]
		if xl < X_HINGE - 0.05:
			xs = np.r_[np.linspace(xl, X_HINGE, nc - nflap + 1), np.linspace(X_HINGE, LENGTH, nflap + 1)[1:]]
		else:
			xs = np.linspace(xl, LENGTH, nc + 1)
		lx = WR.lo[j, :, 0]
		zl = np.interp(xs, lx, WR.lo[j, :, 2])
		yl = np.interp(xs, lx, WR.lo[j, :, 1])
		rows.append(np.stack([xs, 0.5 * (ys[j] + yl), 0.5 * (WR.up[j, 0, 2] + zl)], -1))
	rows = np.array(rows)                                         # (ny, nc+1, 3), rows at the leading-edge y
	G = np.zeros((nspan + 1, nc + 1, 3))
	for k in range(nc + 1):                                       # re-sample across the span at yq
		for d in range(3):
			G[:, k, d] = np.interp(yq, ys, rows[:, k, d])
	return G


class Lattice:
	"""vortex rings on the mean surface and on the fins (Katz and Plotkin's VLM): ring leading segments at the quarter
	panel, control points at three quarters, the wake shed from the trailing edges along the free stream"""

	def __init__(self, nspan=24, nc=12, nflap=3, fins=True, grid=None):
		G = _mean_grid(nspan, nc, nflap) if grid is None else grid
		self.grids = [("body", G)]
		if fins:
			for side, tg in ((1, "r"), (-1, "l")):
				fixed, rud = fin_geometry(side)
				r_le, rh, th, t_le = [np.asarray(q, float) for q in fixed]
				te_r, te_t = np.asarray(rud[1], float), np.asarray(rud[2], float)
				nu, nr, nv = 4, 2, 4
				root = np.r_[[r_le + (rh - r_le) * u for u in np.linspace(0, 1, nu + 1)], [rh + (te_r - rh) * u for u in np.linspace(0, 1, nr + 1)[1:]]]
				tip = np.r_[[t_le + (th - t_le) * u for u in np.linspace(0, 1, nu + 1)], [th + (te_t - th) * u for u in np.linspace(0, 1, nr + 1)[1:]]]
				Gf = np.array([root + (tip - root) * v for v in np.linspace(0, 1, nv + 1)])     # (span, chord, 3)
				if side < 0:
					Gf = Gf[::-1]                                   # keep the ring orientation consistent (normals outboard-right)
				self.grids.append(("fin" + tg, Gf))
		self._build()

	def _build(self):
		R, CP, N, TAG, TE, LE, J, K = [], [], [], [], [], [], [], []
		for name, G in self.grids:
			ns, nc = G.shape[0] - 1, G.shape[1] - 1
			Q = G.copy()                                          # ring corners: grid shifted a quarter panel aft
			Q[:, :-1] = G[:, :-1] + 0.25 * (G[:, 1:] - G[:, :-1])
			Q[:, -1] = G[:, -1] + 0.25 * (G[:, -1] - G[:, -2])
			for j in range(ns):
				for k in range(nc):
					a, b, c, d = G[j, k], G[j + 1, k], G[j + 1, k + 1], G[j, k + 1]
					n = np.cross(c - a, b - d)
					nn = np.linalg.norm(n)
					if nn < 1e-12:
						continue
					R.append((Q[j, k], Q[j + 1, k], Q[j + 1, k + 1], Q[j, k + 1]))
					CP.append(0.5 * (a + b) + 0.75 * (0.5 * (c + d) - 0.5 * (a + b)))
					N.append(n / nn)
					xm = 0.5 * (a[0] + b[0] + c[0] + d[0]) / 2
					tag = name
					if name == "body" and xm > X_HINGE:
						ym = 0.25 * (a[1] + b[1] + c[1] + d[1])
						for fl, (y0, y1) in FLAPS.items():
							if y0 <= ym <= y1:
								tag = fl
					if name.startswith("fin") and k >= 4:
						tag = "ru" + name[-1]
					TAG.append(tag), TE.append(k == nc - 1), LE.append(k == 0 and name == "body"), J.append(j), K.append(k)
		self.R, self.CP, self.N0 = np.array(R), np.array(CP), np.array(N)
		self.tag, self.te, self.le = np.array(TAG), np.array(TE), np.array(LE)
		# body normals point up (lift side): orient
		up = np.where(np.char.startswith(self.tag.astype(str), "fin") | np.char.startswith(self.tag.astype(str), "ru"), 0, 1)
		flip = (up == 1) & (self.N0[:, 2] < 0)
		self.N0[flip] *= -1
		self.R[flip] = self.R[flip][:, [0, 3, 2, 1]]

	def _segments(self, wake_dir, ground=None):
		"""all vortex segments (start, end, ring index, bound?) incl. the trailing-edge wakes; with ground = (point,
		up), the mirror image (negative strength)"""
		A, B, I, S = [], [], [], []
		Lw = 200.0 * LENGTH
		for i, (q0, q1, q2, q3) in enumerate(self.R):
			if self.te[i]:
				segs = ((q0, q1, 1), (q1, q2, 1), (q2, q2 + Lw * wake_dir, 0), (q2 + Lw * wake_dir, q3 + Lw * wake_dir, 0),
				        (q3 + Lw * wake_dir, q3, 0), (q3, q0, 1))
			else:
				segs = ((q0, q1, 1), (q1, q2, 1), (q2, q3, 1), (q3, q0, 1))
			for a, b, bound in segs:
				A.append(a), B.append(b), I.append(i), S.append(bound)
		A, B, I, S = np.array(A), np.array(B), np.array(I), np.array(S)
		sgn = np.ones(len(A))
		if ground is not None:
			p0, upv = ground
			mir = lambda P: P - 2 * ((P - p0) @ upv)[:, None] * upv[None, :]
			A, B, I, S, sgn = np.r_[A, mir(A)], np.r_[B, mir(B)], np.r_[I, I], np.r_[S, np.zeros(len(S), int)], np.r_[sgn, -sgn]
		return A, B, I, S, sgn

	def solve(self, alpha, beta=0.0, defl=None, rates=(0.0, 0.0, 0.0), h_over_b=None, polhamus=True):
		"""body-axis coefficients [CX, CY, CZ, Cl, Cm, Cn] about the reference point. The lattice works at unit airspeed,
		so rates (p, q, r) are in rad/s at 1 m/s (p b / 2V = p b / 2). h_over_b: height of the reference point over the
		ground, in spans (None: free air)"""
		d = {k: 0.0 for k in SURF}
		d.update(defl or {})
		a, b = math.radians(alpha), math.radians(beta)
		vb = np.array([math.cos(a) * math.cos(b), math.sin(b), math.sin(a) * math.cos(b)])
		vs = np.array([-vb[0], vb[1], -vb[2]])
		w_s = np.array([-rates[0], rates[1], -rates[2]])
		ref = np.array([X_REF, 0.0, Z_REF])
		N = self.N0.copy()
		for name in FLAPS:                                       # deflected flaps: rotate the boundary-condition normals
			if d[name]:
				p, ax = _hinge_axis(name)
				N[self.tag == name] = N[self.tag == name] @ _rot(ax, math.radians(d[name])).T
		for side in ("r", "l"):
			if d["ru" + side]:
				fixed, rud = fin_geometry(1 if side == "r" else -1)
				ax = np.asarray(rud[3], float) - np.asarray(rud[0], float)
				Rr = _rot(ax, math.radians(d["ru" + side]) * (-1.0 if ax[2] > 0 else 1.0))
				N[self.tag == "ru" + side] = N[self.tag == "ru" + side] @ Rr.T
		ground = None
		if h_over_b is not None:
			upv = np.array([-math.sin(a), 0.0, math.cos(a)])        # earth vertical (level flight, pitch = alpha)
			ground = (ref - h_over_b * SPAN * upv, upv)
		key = (round(alpha, 6), round(beta, 6), h_over_b)
		if getattr(self, "_key", None) != key:                 # the influence of every segment: per flow direction
			A, B, I, S, sgn = self._segments(-vs, ground)
			n = len(self.R)
			V = _biot(self.CP, A, B) * sgn[None, :, None]
			Vr = np.zeros((n, n, 3))                             # per ring: velocity at each control point
			for k in range(3):
				np.add.at(Vr[:, :, k].T, I, V[:, :, k].T)
			bnd = (S == 1)
			Ab, Bb, Ib = A[bnd], B[bnd], I[bnd]
			mid = 0.5 * (Ab + Bb)
			Vm = _biot(mid, A, B) * sgn[None, :, None]
			Vmr = np.zeros((len(mid), n, 3))
			for k in range(3):
				np.add.at(Vmr[:, :, k].T, I, Vm[:, :, k].T)
			self._key, self._c = key, (Vr, Ab, Bb, Ib, mid, Vmr)
		Vr, Ab, Bb, Ib, mid, Vmr = self._c
		U = lambda P: -vs[None, :] - np.cross(w_s[None, :], P - ref)   # the air's velocity relative to the vehicle
		AIC = np.einsum("ijk,ik->ij", Vr, N)
		gam = np.linalg.solve(AIC, -np.einsum("ij,ij->i", U(self.CP), N))
		# forces: Kutta-Joukowski on the bound segments
		vind = np.einsum("ijk,j->ik", Vmr, gam)
		Ut = U(mid) + vind
		l = Bb - Ab
		F = gam[Ib, None] * np.cross(Ut, l)
		if polhamus:                                             # leading-edge suction -> vortex normal force
			first = np.zeros(len(Ab), bool)
			for i in np.where(self.le)[0]:
				first |= (Ib == i) & np.all(np.isclose(Ab, self.R[i, 0]), axis=1) & np.all(np.isclose(Bb, self.R[i, 1]), axis=1)
			for s in np.where(first)[0]:
				nrm = N[Ib[s]]
				lu = l[s] / np.linalg.norm(l[s])
				t = np.cross(nrm, lu)
				t = t if t[0] < 0 else -t                           # in the panel plane, pointing forward (out of the edge)
				T = F[s] @ t
				if T > 0:
					sn = 1.0 if F[s] @ nrm >= 0 else -1.0
					F[s] = F[s] - T * t + sn * T * nrm
		Ftot = F.sum(0)
		Mo = np.cross(mid - ref, F).sum(0)
		# structural -> body, coefficients (q = 1/2)
		Fb = np.array([-Ftot[0], Ftot[1], -Ftot[2]]) * 2 / S_REF
		Mb = np.array([-Mo[0], Mo[1], -Mo[2]]) * 2 / S_REF
		return np.r_[Fb, Mb[0] / B_REF, Mb[1] / C_REF, Mb[2] / B_REF]


# ------------------------------------------------------------------------------------------ the database
# grids. Subsonic tables do not depend on Mach (slender-wing theory: a wing this slender, aspect ratio 0.53, keeps
# its lift slope up to the speed of sound; ASSUMED); the panel tables do.
AL_S = np.arange(-6.0, 30.01, 2.0)
AL_H = np.arange(-4.0, 44.01, 4.0)
M_H = np.array([1.5, 2.0, 3.0, 4.0, 6.0, 8.0, 11.0, 15.0, 20.0, 28.0])
HB = np.array([0.45, 0.6, 0.8, 1.0, 1.5, 2.0, 3.0])          # reference-point height over the ground / span
M_F = np.array([0.1, 0.5, 0.9, 1.2, 2.0, 3.0, 5.0, 8.0, 12.0, 18.0, 28.0])
RE_F = np.array([1e3, 1e4, 1e5, 1e6, 3e6, 1e7, 3e7, 1e8])       # Reynolds number on the length
M_BLEND = (1.2, 3.0)
DR = 1e-3                                                     # rate step for the damping derivatives [rad/s at 1 m/s]


def surf_grid(s):
	lo, hi = SURF_LIM[s]
	return np.linspace(lo, hi, 9)


def friction_cd(M, Re, T=250.0, Tw=None):
	"""skin-friction drag coefficient (per S_REF) at Mach M and Reynolds number Re on the length; the step-18 model
	(Eckert reference temperature, laminar below a local 1e6, turbulent above). Wall: 1,100 K hypersonic (radiating),
	the adiabatic-wall value below Mach 3 (ASSUMED)"""
	a = math.sqrt(G * W.R_AIR * T)
	V = M * a
	mu = 1.458e-6 * T ** 1.5 / (T + 110.4)
	rho = Re * mu / (V * LENGTH)
	tw = Tw if Tw is not None else (1100.0 if M >= 5 else T * (1 + 0.18 * M * M) + (1100.0 - T * (1 + 0.18 * M * M)) * max(0, (M - 3) / 2))
	return WR.friction_cd(M, rho, T, V, Tw=tw)


def base_cp_sub(M):
	"""base pressure coefficient of the subsonic model (ASSUMED, typical of blunt-based bodies): -0.14 subsonic, falling
	to -0.35 through the transonic range"""
	return float(np.interp(M, [0.0, 0.6, 0.9, 1.0, 1.2], [-0.14, -0.14, -0.20, -0.30, -0.35]))


CD_WAVE = 1.5 * 128 * WR.volume ** 2 / (math.pi * LENGTH ** 4) / S_REF   # 1.5 x Sears-Haack for this volume and length


def wave_cd(M):
	"""transonic wave drag of the subsonic model (the panel method has its own above Mach 1.5)"""
	return CD_WAVE * float(np.clip((M - 0.85) / 0.2, 0.0, 1.0))


def _smooth(M):
	t = min(1.0, max(0.0, (M - M_BLEND[0]) / (M_BLEND[1] - M_BLEND[0])))
	return t * t * (3 - 2 * t)


_MB = np.linspace(M_BLEND[0], M_BLEND[1], 15)


def blend(M):
	"""weight of the panel model: a smoothstep from Mach 1.2 to 3, tabulated in 15 points as the XML has it"""
	return float(np.interp(M, _MB, [_smooth(m) for m in _MB]))


def build_tables(verbose=True):
	cache = os.path.join(ROOT, "aircraft", "waverider", "aero.npz")
	if os.path.exists(cache):
		T = dict(np.load(cache))
		if str(T.get("key", "")) == aero_key():
			return T
	import time
	t0 = time.time()
	T = {}
	L = Lattice()
	# subsonic
	base, beta, dyn, gnd = [], [], [], []
	surf = {s: [] for s in SURF}
	for a in AL_S:
		c0 = L.solve(a)
		base.append(c0)
		for s in SURF:
			surf[s].append([L.solve(a, 0.0, {s: d}) - c0 for d in surf_grid(s)])
		dq = (L.solve(a, 0, None, (0, DR, 0)) - L.solve(a, 0, None, (0, -DR, 0))) / (2 * DR) * 2 / C_REF
		dp = (L.solve(a, 0, None, (DR, 0, 0)) - L.solve(a, 0, None, (-DR, 0, 0))) / (2 * DR) * 2 / B_REF
		dr = (L.solve(a, 0, None, (0, 0, DR)) - L.solve(a, 0, None, (0, 0, -DR))) / (2 * DR) * 2 / B_REF
		dyn.append([dq[4], dq[2], dp[3], dr[3], dp[5], dr[5], dp[1], dr[1]])
		beta.append((L.solve(a, 2.0) - L.solve(a, -2.0)) / 4.0)
		c0 = L.solve(a)
		gnd.append([L.solve(a, 0, None, (0, 0, 0), hb) - c0 for hb in HB])
		if verbose:
			print("  subsonic alpha %5.1f done (%.0f s)" % (a, time.time() - t0), flush=True)
	T["s_base"], T["s_beta"], T["s_dyn"], T["s_gnd"] = np.array(base), np.array(beta), np.array(dyn), np.array(gnd)
	for s in SURF:
		T["s_" + s] = np.array(surf[s])                           # (alpha, deflection, 6)
	# supersonic / hypersonic
	g0 = panels()
	gs = {s: [panels({s: d}) for d in surf_grid(s)] for s in SURF}
	hb_, hbeta, hdyn = [], [], []
	hs = {s: [] for s in SURF}
	for M in M_H:
		rb, rbe, rdy = [], [], []
		rs = {s: [] for s in SURF}
		for a in AL_H:
			c0 = hyp_coeffs(M, a, geom=g0)
			rb.append(c0)
			rbe.append((hyp_coeffs(M, a, 1.0, geom=g0) - hyp_coeffs(M, a, -1.0, geom=g0)) / 2.0)
			V = 1000.0
			e = 0.01
			d = lambda k: (hyp_coeffs(M, a, 0, None, tuple(e if i == k else 0 for i in range(3)), V, g0) -
			               hyp_coeffs(M, a, 0, None, tuple(-e if i == k else 0 for i in range(3)), V, g0)) / (2 * e)
			dp, dq, dr = d(0) * 2 * V / B_REF, d(1) * 2 * V / C_REF, d(2) * 2 * V / B_REF
			rdy.append([dq[4], dq[2], dp[3], dr[3], dp[5], dr[5], dp[1], dr[1]])
			for s in SURF:
				rs[s].append([hyp_coeffs(M, a, geom=g) - c0 for g in gs[s]])
		hb_.append(rb), hbeta.append(rbe), hdyn.append(rdy)
		for s in SURF:
			hs[s].append(rs[s])
		if verbose:
			print("  panel Mach %4.1f done (%.0f s)" % (M, time.time() - t0), flush=True)
	T["h_base"], T["h_beta"], T["h_dyn"] = np.array(hb_), np.array(hbeta), np.array(hdyn)      # (Mach, alpha, ...)
	for s in SURF:
		T["h_" + s] = np.array(hs[s])                             # (Mach, alpha, deflection, 6)
	T["h_blunt"] = np.array([WR.blunt_cd(M) for M in M_H])
	T["friction"] = np.array([[friction_cd(M, Re) for Re in RE_F] for M in M_F])
	T["key"] = np.array(aero_key())
	os.makedirs(os.path.dirname(cache), exist_ok=True)
	np.savez(cache, **T)
	return T


def aero_key():
	"""what the tables depend on: a change here rebuilds them (about 10 minutes)"""
	return repr((R_LE, (WR.Md, WR.beta_d, WR.hc_f, WR.phi_tip, WR.n, WR.length), X_REF, Z_REF, X_HINGE, sorted(FLAPS.items()), sorted(FIN.items()), sorted(SURF_LIM.items()),
	             list(AL_S), list(AL_H), list(M_H), list(HB), list(M_F), list(RE_F), M_BLEND, "v1"))


# ------------------------------------------------------------------------------------ mass, balance, inertia
def mid_z(x):
	"""height of the middle of the body's centre section at station x (structural z)"""
	j = WR.up.shape[0] // 2
	return 0.5 * (WR.up[j, 0, 2] + float(np.interp(x, WR.lo[j, :, 0], WR.lo[j, :, 2])))


def thickness(x):
	j = WR.up.shape[0] // 2
	return WR.up[j, 0, 2] - float(np.interp(x, WR.lo[j, :, 0], WR.lo[j, :, 2]))


# Two designs. "budget" is the step 18-23 vehicle: masses from fractions, the payload and ballast solved to put the CG at
# 61.5 % with the total at the launcher's 210 kg, positions where they balance (chapter 23.4). "layout4" (the default
# since chapter 27.9) is the vehicle as packed: every unit where layout 4 placed it (lv/wr_layout.py), the launcher
# inserting it directly into a 300 km orbit, only the deorbit propellant on board, a 7.4 l payload canister, and the
# tungsten casting in the nose sized for a CG at 66 % at entry.
DESIGN = "layout4"
X_CG_BUDGET = 0.615 * LENGTH                 # the budget design's CG (README 23.4: the trade; 58.5 % before the fold-free shape)
X_BALLAST = 0.40                             # the budget design's ballast station
MASS_TOTAL = 210.0                           # the budget design's total: the launcher's payload + kick stage, as the HL-20's
X_CG_LAYOUT = 0.66 * LENGTH                  # layout 4: the CG at entry (27.8: aft, pitch stabilised actively)
X_CG_TARGET = X_CG_LAYOUT if DESIGN == "layout4" else X_CG_BUDGET

# [name, kg, x [m] or a distribution, group]. Distributed items: "shell" (all surfaces by area), "lower", "upper",
# "le" (the leading edges by length). ASSUMED: area- and fraction-based estimates, see README 23.4
MASS_ITEMS = [
	("primary structure (CFRP shell and frames, base bulkhead)", 48.0, "shell", "structure"),
	("lower-surface tiles (2.0 m2 at 7 kg/m2)", 14.0, "lower", "thermal protection"),
	("upper-surface blankets (2.3 m2 at 2 kg/m2)", 4.5, "upper", "thermal protection"),
	("nose cap (ZrB2-SiC ceramic, 40 mm radius)", 1.5, 0.03, "thermal protection"),
	("leading edges (C/SiC, 5.9 m at 1.8 kg/m)", 10.5, "le", "thermal protection"),
	("nose gear", 2.5, 0.85, "landing gear"),
	("main gear (two legs)", 6.0, 2.10, "landing gear"),
	("elevon and body-flap actuators (3 EMA)", 5.4, 2.60, "actuators"),
	("rudder actuators (2 EMA)", 2.6, 2.55, "actuators"),
	("avionics (dual computer, IMU, star trackers, air data, radar altimeter, radio)", 10.0, 0.85, "avionics"),
	("battery (Li-ion)", 11.0, 1.05, "power"),
	("power distribution and harness", 5.0, 1.70, "power"),
	("reaction control system, dry (12 x 5 N, tank)", 5.0, 2.70, "propulsion"),
	("orbital engine (150 N)", 3.0, 2.78, "propulsion"),
	("orbital-engine tanks and pressurant, dry", 5.0, 1.70, "propulsion"),
]
RCS_PROP, OMS_PROP_BUDGET = 4.0, 28.5          # propellant [kg]; the budget design's orbital propellant (458 m/s)
X_PROP = round(X_CG_BUDGET, 2)                 # the budget design's tanks at its CG (the CG does not move as it burns)
X_PAYLOAD = 1.45                               # the budget design's payload bay

# layout 4 (27.8): positions in the structural frame [m] with each group's share (by unit volume), from
# results/waverider/layout4p.json (lv/wr_layout.py layout_4(payload_first=True)), keyed by the start of the line's name
LAYOUT_4 = {
	"avionics": [(1.44, 0.0, -0.318, 0.1606), (1.84, -0.12, -0.347, 0.1606), (2.44, 0.0, -0.473, 0.2082), (1.84, 0.12, -0.348, 0.1446),
	             (2.06, 0.0, -0.26, 0.1205), (2.46, 0.2, -0.427, 0.1028), (2.46, -0.2, -0.427, 0.1028)],
	"battery": [(2.44, 0.1, -0.429, 0.5), (2.44, -0.1, -0.429, 0.5)],
	"power distribution": [(2.18, 0.1, -0.406, 1.0)],
	"orbital-engine tanks": [(1.753, 0.0, -0.313, 0.9011), (2.0, 0.11, -0.344, 0.0989)],   # the tank and the helium bottle
	"reaction control": [(2.6, 0.12, -0.383, 0.5), (2.6, -0.12, -0.383, 0.5)],
	"orbital engine (": [(2.67, 0.0, -0.513, 1.0)],
	"elevon and body-flap": [(2.66, 0.13, -0.519, 0.4615), (2.68, 0.28, -0.478, 0.2692), (2.68, -0.28, -0.478, 0.2692)],
	"rudder actuators": [(2.62, 0.25, -0.456, 0.5), (2.62, -0.25, -0.456, 0.5)],
	"nose gear": [(1.10, 0.0, -0.245, 1.0)],         # the bay from 0.90 to 1.30 m (the skid folds forward; 27.10)
	"main gear": [(2.23, 0.19, -0.399, 0.5), (2.23, -0.19, -0.399, 0.5)],
}
LAYOUT_4_MASS = {"nose gear": ("nose skid (strut, shoe, fold actuator, uplock)", 2.5),   # the wheeled legs' masses kept (ASSUMED)
                 "main gear": ("main skids (two: struts, shoes, fold actuators, uplocks)", 6.0),
                 "orbital-engine tanks": ("orbital-engine tank (8.3 l, common bulkhead) and pressurant, dry", 2.5)}
TANK_4 = (1.753, 0.0, -0.313)                  # the deorbit propellant tank's centre; MMH ahead of the bulkhead, NTO behind
TANK_4_HALF = 0.10                             # the two halves' centres, either side of the bulkhead [m]
HYDRAZINE_4 = [(2.6, 0.12, -0.383, 0.5), (2.6, -0.12, -0.383, 0.5)]
PAYLOAD_4 = (14.7, (2.163, -0.03, -0.39))      # the 7.4 l canister at 2 kg/l (ASSUMED: product and container)
BALLAST_4 = (0.766, 0.0, -0.232)               # the tungsten casting's centroid (fills the nose from 0.49 to ~0.86 m: about 1.05 l, 20 kg)
H_ORBIT = 300e3                                # the orbit [m]: the launcher inserts the vehicle directly (27.8)
DV_DEORBIT, ISP_OMS = 138.0, 320.0             # the deorbit burn with 20 % reserve [m/s], the engine's Isp [s]


def _dist_points(kind):
	"""points and weights of a distributed item"""
	if kind == "le":
		return WR.le_mid, WR.le_len / WR.le_len.sum()
	sel = {"shell": WR.part != "", "lower": WR.part == "lower", "upper": WR.part == "upper"}[kind]
	return WR.cen[sel], WR.area[sel] / WR.area[sel].sum()


def _pts(lst):
	a = np.array(lst, float)
	return a[:, :3], a[:, 3] / a[:, 3].sum()


def mass_budget(design=None):
	"""the items with their masses and positions (list of (name, kg, points (n,3), weights, group)).
	design "budget": the ballast and payload that put the CG at X_CG_BUDGET with the total at MASS_TOTAL;
	"layout4" (DESIGN): the units where layout 4 put them, the deorbit propellant for the entry mass, the payload canister,
	and the tungsten that puts the CG at X_CG_LAYOUT at entry (no orbital propellant left)"""
	if (design or DESIGN) == "layout4":
		return _mass_layout4()
	out = []
	for name, m, where, grp in MASS_ITEMS:
		if isinstance(where, str):
			P, w = _dist_points(where)
		else:
			P, w = np.array([[where, 0.0, mid_z(where)]]), np.array([1.0])
		out.append((name, m, P, w, grp))
	dry = sum(m for _, m, *_ in out)
	cg = sum(m * (w @ P) for _, m, P, w, _ in out) / dry
	out.append(("margin (10 % of the above)", 0.1 * dry, cg[None, :], np.array([1.0]), "margin"))
	out.append(("RCS propellant", RCS_PROP, np.array([[X_PROP, 0, mid_z(X_PROP)]]), np.array([1.0]), "propellant"))
	out.append(("orbital-engine propellant", OMS_PROP_BUDGET, np.array([[X_PROP, 0, mid_z(X_PROP)]]), np.array([1.0]), "propellant"))
	m0 = sum(m for _, m, *_ in out)
	mx = sum(m * (w @ P)[0] for _, m, P, w, _ in out)
	# payload p at X_PAYLOAD and ballast b at X_BALLAST: p + b = MASS_TOTAL - m0, moments to the target
	A = np.array([[1.0, 1.0], [X_PAYLOAD, X_BALLAST]])
	p, b = np.linalg.solve(A, [MASS_TOTAL - m0, MASS_TOTAL * X_CG_BUDGET - mx])
	xp = X_PAYLOAD
	if b < 0.0:                                  # the CG wants to be further aft than the items put it: no ballast, and
		b, p = 0.0, MASS_TOTAL - m0              # the payload moves aft to where it balances (the fold-free shape, step 23)
		xp = (MASS_TOTAL * X_CG_BUDGET - mx) / p
	out.append(("nose ballast (tungsten)", b, np.array([[X_BALLAST, 0, mid_z(X_BALLAST)]]), np.array([1.0]), "ballast"))
	out.append(("payload", p, np.array([[xp, 0, mid_z(xp)]]), np.array([1.0]), "payload"))
	return out


def _mass_layout4():
	out = []
	for name, m, where, grp in MASS_ITEMS:
		key = next((k for k in LAYOUT_4 if name.startswith(k)), None)
		if key is not None:
			name, m = LAYOUT_4_MASS.get(key, (name, m))
			P, w = _pts(LAYOUT_4[key])
		elif isinstance(where, str):
			P, w = _dist_points(where)
		else:
			P, w = np.array([[where, 0.0, mid_z(where)]]), np.array([1.0])
		out.append((name, m, P, w, grp))
	dry = sum(m for _, m, *_ in out)
	cg = sum(m * (w @ P) for _, m, P, w, _ in out) / dry
	out.append(("margin (10 % of the above)", 0.1 * dry, cg[None, :], np.array([1.0]), "margin"))
	out.append(("RCS propellant", RCS_PROP, *_pts(HYDRAZINE_4), "propellant"))
	pm, pp = PAYLOAD_4
	out.append(("payload (7.4 l canister)", pm, np.array([pp]), np.array([1.0]), "payload"))
	# the tungsten b at BALLAST_4 that puts the CG at X_CG_LAYOUT at entry (the RCS propellant is still on board)
	m0 = sum(m for _, m, *_ in out)
	mx = sum(m * (w @ P)[0] for _, m, P, w, _ in out)
	b = max(0.0, (mx - m0 * X_CG_LAYOUT) / (X_CG_LAYOUT - BALLAST_4[0]))
	out.append(("nose ballast (tungsten casting)", b, np.array([BALLAST_4]), np.array([1.0]), "ballast"))
	me = m0 + b
	mp = me * (math.exp(DV_DEORBIT / (ISP_OMS * 9.80665)) - 1.0)            # the deorbit propellant, burnt before entry
	out.append(("orbital-engine propellant", mp, np.array([TANK_4]), np.array([1.0]), "propellant"))
	return out


def oms_prop():
	"""the orbital-engine propellant loaded [kg]"""
	return next(m for n, m, *_ in mass_budget() if n.startswith("orbital-engine propellant"))


def mass_properties(without=()):
	"""mass, CG (structural) and inertia tensor about the CG [kg m^2] in body axes (X fwd, Y right, Z down); items whose
	group is in `without` left out (e.g. the propellant)"""
	pts, ms = [], []
	mb = mass_budget()
	for name, m, P, w, grp in mb:
		if grp in without or name in without or name.split()[0] in without:
			continue
		pts.append(P), ms.append(m * w)
	P, m = np.concatenate(pts), np.concatenate(ms)
	M = m.sum()
	cg = (m @ P) / M
	r = P - cg
	rb = np.stack([-r[:, 0], r[:, 1], -r[:, 2]], -1)
	I = np.zeros((3, 3))
	for k in range(3):
		for l in range(3):
			I[k, l] = -(m * rb[:, k] * rb[:, l]).sum()
	I += np.eye(3) * (m * (rb ** 2).sum(1)).sum()
	# the larger boxes have their own inertia (payload, battery, avionics, tanks; ASSUMED cubes of 0.25 m in the budget
	# design; in layout 4 the units' own inertia is below 1 % of the total and the points stand for them)
	if DESIGN != "layout4":
		I += np.eye(3) * sum(mm * 0.25 ** 2 / 6 for nm, mm, *_ in mb if nm.split()[0] in ("payload", "battery", "avionics", "orbital-engine"))
	return M, cg, I


# ------------------------------------------------------------------------- landing gear, reaction jets
# Three skids (chapter 27.7: a wheel well needs 20 cm of depth the body does not have where the gear must go; a skid
# folds flat). The mains at x 2.40 m, shoes at |y| 0.30 m, contact low enough for the base to clear the runway to 14.7 deg
# of pitch; the nose skid at x 1.30 m, long enough (0.48 m) to rest the vehicle 4 deg nose-UP. That is the derotation
# fix of chapter 27.10: once the mains touch, no control surface can hold the nose (they act almost on the main skids'
# line), so it falls, and it falls faster the further it must rotate. 9 deg at touchdown to +4 deg on the ground: the
# nose meets the runway at ~0.8 m/s, against ~2.0 m/s with the first design (5 deg nose-down). The shoes slide: friction
# SKID_MU (a steel or composite shoe on a dry lakebed or graded strip; ASSUMED) against the contact point's velocity.
# (The step 19-26 wheels: nose x 0.85 m, mains x 2.10 m at |y| 0.30 m, tyres and brakes.)
SKID_MU = 0.30
_Z_TAIL = float(WR.lo[WR.lo.shape[0] // 2, -1, 2])                             # the lowest point of the base
_X_MAIN, _X_NOSE = 2.40, 1.30
_Z_MAIN = _Z_TAIL - (LENGTH - _X_MAIN) * math.tan(math.radians(14.7))             # the base clears the runway to 14.7 deg
_Z_NOSE = _Z_MAIN - (_X_MAIN - _X_NOSE) * math.tan(math.radians(4.0))             # 4 deg nose-up on the ground
GEAR = {"nose": (_X_NOSE, 0.0, _Z_NOSE), "main": (_X_MAIN, 0.30, _Z_MAIN),         # x, y, contact z [m]
        "k_main": 30000.0, "c_main": 1800.0, "k_nose": 22000.0, "c_nose": 1000.0}
# 12 x 5 N jets in two pods in the base, either side of the body flap (as the HL-20's): up, down and outboard
RCS_F = 5.0
RCS_POD_X, RCS_POD_Y = 2.80, 0.30
RCS_JETS = []
for _side, _sg in (("R", 1.0), ("L", -1.0)):
	_zt = float(_upper_z(RCS_POD_Y)) - 0.04
	_jr = int(np.argmin(np.abs(WR.lo[:, -1, 1] - RCS_POD_Y)))
	_zb = float(WR.lo[_jr, -1, 2]) + 0.10                                    # 10 cm above the lower surface at the base
	for _k, _dx in enumerate((-0.03, 0.03)):
		RCS_JETS.append(("%s-U%d" % (_side, _k + 1), (RCS_POD_X + _dx, _sg * RCS_POD_Y, _zb + 0.02), (0.0, 0.0, 1.0)))
		RCS_JETS.append(("%s-D%d" % (_side, _k + 1), (RCS_POD_X + _dx, _sg * RCS_POD_Y, _zt), (0.0, 0.0, -1.0)))
		RCS_JETS.append(("%s-S%d" % (_side, _k + 1), (RCS_POD_X + _dx, _sg * (RCS_POD_Y + 0.12), 0.5 * (_zt + _zb)), (0.0, -_sg, 0.0)))


def rcs_torques(cg=None):
	"""per jet: name, force [N] and torque about the CG [N m] in body axes"""
	cg = mass_properties()[1] if cg is None else cg
	out = []
	for name, pos, f in RCS_JETS:
		r = np.array([-(pos[0] - cg[0]), pos[1], -(pos[2] - cg[2])])
		F = RCS_F * np.array([-f[0], f[1], -f[2]])
		out.append((name, F, np.cross(r, F)))
	return out


# ------------------------------------------------------------------- the coefficients (what JSBSim evaluates)
def _i1(x, xs, Y):
	return np.array([np.interp(x, xs, Y[:, k]) for k in range(Y.shape[1])])


def _i2(x, y, xs, ys, Y):
	"""bilinear in tables Y (len xs, len ys, 6), clamped"""
	x, y = float(np.clip(x, xs[0], xs[-1])), float(np.clip(y, ys[0], ys[-1]))
	i = min(max(np.searchsorted(xs, x) - 1, 0), len(xs) - 2)
	j = min(max(np.searchsorted(ys, y) - 1, 0), len(ys) - 2)
	u, v = (x - xs[i]) / (xs[i + 1] - xs[i]), (y - ys[j]) / (ys[j + 1] - ys[j])
	return (1 - u) * (1 - v) * Y[i, j] + u * (1 - v) * Y[i + 1, j] + (1 - u) * v * Y[i, j + 1] + u * v * Y[i + 1, j + 1]


def _rates_terms(dyn, rates, V):
	"""dyn = [Cmq, CZq, Clp, Clr, Cnp, Cnr, CYp, CYr] per (rate x ref / 2V)"""
	p, q, r = rates
	qh, ph, rh = q * C_REF / (2 * V), p * B_REF / (2 * V), r * B_REF / (2 * V)
	c = np.zeros(6)
	c[4] += dyn[0] * qh
	c[2] += dyn[1] * qh
	c[3] += dyn[2] * ph + dyn[3] * rh
	c[5] += dyn[4] * ph + dyn[5] * rh
	c[1] += dyn[6] * ph + dyn[7] * rh
	return c


A_BASE = float(WR.area[WR.part == "base"].sum())


def sub_coeffs(T, alpha, beta, defl, M=0.3, rates=(0, 0, 0), V=100.0, gear=0.0, h_over_b=None):
	d = {k: 0.0 for k in SURF}
	d.update(defl or {})
	c = _i1(alpha, AL_S, T["s_base"]) + _i1(alpha, AL_S, T["s_beta"]) * beta
	for s in SURF:
		c = c + _i2(alpha, d[s], AL_S, surf_grid(s), T["s_" + s])
	c = c + _rates_terms(_i1(alpha, AL_S, T["s_dyn"]), rates, V)
	if h_over_b is not None and h_over_b < HB[-1]:
		c = c + _i2(alpha, h_over_b, AL_S, HB, gnd_table(T))
	c[0] += base_cp_sub(M) * A_BASE / S_REF - wave_cd(M)
	c[0] -= GEAR_CD * gear
	for s in SURF:
		c[0] -= surf_cd(s, d[s])
	return c


K_FLAT = 1.2                                   # normal-force coefficient of a flat plate across the flow (ASSUMED)
SURF_AREA = {}


def surf_cd(s, delta):
	"""the profile drag of a deflected surface, which the (inviscid, attached-flow) lattice does not see: the surface as a
	flat plate, drag K_FLAT sin^2(delta) on its area (ASSUMED). It is what makes the split rudders a speedbrake"""
	if not SURF_AREA:
		C, N, A, TG = panels()
		for k in SURF:
			SURF_AREA[k] = float(A[TG == k].sum()) / (2.0 if k.startswith("ru") else 1.0)
	return K_FLAT * math.sin(math.radians(delta)) ** 2 * SURF_AREA[s] / S_REF


def gnd_table(T):
	"""the ground effect, taken as nil from 3 spans up (the lattice's residual there is removed)"""
	return T["s_gnd"] - T["s_gnd"][:, -1:, :]


GEAR_CD = 0.010                               # gear-down drag (per S_REF; ASSUMED: three skids, half the wheels' 0.020; the HL-20 data give ~0.018 with wheels)


def hyp_table_coeffs(T, M, alpha, beta, defl, rates=(0, 0, 0), V=1000.0):
	d = {k: 0.0 for k in SURF}
	d.update(defl or {})
	Mc = float(np.clip(M, M_H[0], M_H[-1]))
	k = min(max(np.searchsorted(M_H, Mc) - 1, 0), len(M_H) - 2)
	u = (Mc - M_H[k]) / (M_H[k + 1] - M_H[k])
	out = np.zeros(6)
	for kk, wgt in ((k, 1 - u), (k + 1, u)):
		c = _i1(alpha, AL_H, T["h_base"][kk]) + _i1(alpha, AL_H, T["h_beta"][kk]) * beta
		for s in SURF:
			c = c + _i2(alpha, d[s], AL_H, surf_grid(s), T["h_" + s][kk])
		c = c + _rates_terms(_i1(alpha, AL_H, T["h_dyn"][kk]), rates, V)
		c[0] -= T["h_blunt"][kk]
		out += wgt * c
	return out


def coeffs(T, M, alpha, beta=0.0, defl=None, rates=(0, 0, 0), V=None, Re=1e7, gear=0.0, h_over_b=None):
	"""the full model: subsonic and panel models blended by Mach, plus skin friction"""
	V = V if V is not None else max(M * 295.0, 1.0)
	w = blend(M)
	c = np.zeros(6)
	if w < 1:
		c += (1 - w) * sub_coeffs(T, alpha, beta, defl, min(M, M_BLEND[0]), rates, V, gear, h_over_b)
	if w > 0:
		c += w * hyp_table_coeffs(T, M, alpha, beta, defl, rates, V)
	c[0] -= _i2(M, math.log10(max(Re, RE_F[0])), M_F, np.log10(RE_F), T["friction"][:, :, None])[0]
	return c


# -------------------------------------------------------------------------------------------- JSBSim model
FT, M2FT = 0.3048, 1 / 0.3048
ACT = {"rate": 60.0, "lag": 40.0}             # actuators: rate limit [deg/s], first-order lag [rad/s] (ASSUMED, as HL-20)


def _f(x):
	return "%.6g" % x


def _t1(var, xs, ys):
	rows = "\n".join("        %s  %s" % (_f(x), _f(y)) for x, y in zip(xs, ys))
	return "<table> <independentVar>%s</independentVar> <tableData>\n%s\n        </tableData> </table>" % (var, rows)


def _rows2(rs, cs, T):
	head = "            " + "  ".join(_f(c) for c in cs)
	rows = "\n".join("        %s  %s" % (_f(r), "  ".join(_f(v) for v in T[i])) for i, r in enumerate(rs))
	return head + "\n" + rows


def _t2(rvar, cvar, rs, cs, T):
	return ('<table> <independentVar lookup="row">%s</independentVar> <independentVar lookup="column">%s</independentVar>'
	        ' <tableData>\n%s\n        </tableData> </table>' % (rvar, cvar, _rows2(rs, cs, T)))


def _t3(rvar, cvar, tvar, rs, cs, ts, T):
	"""T indexed [table, row, column]"""
	parts = "\n".join('        <tableData breakPoint="%s">\n%s\n        </tableData>' % (_f(t), _rows2(rs, cs, T[k])) for k, t in enumerate(ts))
	return ('<table> <independentVar lookup="row">%s</independentVar> <independentVar lookup="column">%s</independentVar>'
	        ' <independentVar lookup="table">%s</independentVar>\n%s\n      </table>' % (rvar, cvar, tvar, parts))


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


def aero_xml(T):
	al, be, mach = "aero/alpha-deg", "aero/beta-deg", "velocities/mach"
	ci2v, bi2v = _p("aero/ci2vel"), _p("aero/bi2vel")
	rate = {"q": _prod(ci2v, _p("velocities/q-aero-rad_sec")), "p": _prod(bi2v, _p("velocities/p-aero-rad_sec")),
	        "r": _prod(bi2v, _p("velocities/r-aero-rad_sec"))}
	# dyn columns [Cmq, CZq, Clp, Clr, Cnp, Cnr, CYp, CYr] -> (coefficient index, column, rate)
	dyn_terms = {4: ((0, "q"),), 2: ((1, "q"),), 3: ((2, "p"), (3, "r")), 5: ((4, "p"), (5, "r")), 1: ((6, "p"), (7, "r"))}
	f = []
	mb = np.linspace(M_BLEND[0], M_BLEND[1], 15)
	f.append(_fn("wr/w-hyp", _t1(mach, mb, [_smooth(m) for m in mb])))
	f.append(_fn("wr/h-b", "<quotient> %s %s </quotient>" % (_p("position/h-agl-ft"), _v(SPAN * M2FT))))
	f.append(_fn("wr/log-re", "<log10> <max> %s %s </max> </log10>" % (_p("aero/Re"), _v(RE_F[0]))))
	ms = np.array([0.0, 0.3, 0.6, 0.8, 0.85, 0.9, 0.95, 1.0, 1.05, 1.1, 1.2])
	f.append(_fn("wr/sub-cx-extra", _t1(mach, ms, [base_cp_sub(m) * A_BASE / S_REF - wave_cd(m) for m in ms])))
	names = ("cx", "cy", "cz", "cl", "cm", "cnn")
	for k, n in enumerate(names):
		terms = [_t1(al, AL_S, T["s_base"][:, k]), _prod(_t1(al, AL_S, T["s_beta"][:, k]), _p(be))]
		for s in SURF:
			terms.append(_t2(al, "fcs/%s-pos-deg" % s, AL_S, surf_grid(s), T["s_" + s][:, :, k]))
		for j, r in dyn_terms.get(k, ()):
			terms.append(_prod(_t1(al, AL_S, T["s_dyn"][:, j]), rate[r]))
		terms.append(_t2(al, "wr/h-b", AL_S, HB, gnd_table(T)[:, :, k]))
		if n == "cx":
			terms += [_p("wr/sub-cx-extra"), _prod(_v(-GEAR_CD), _p("gear/gear-pos-norm"))]
			dg = np.linspace(-30.0, 30.0, 25)
			terms += [_t1("fcs/%s-pos-deg" % s, dg, [-surf_cd(s, x) for x in dg]) for s in SURF]
		f.append(_fn("wr/sub-" + n, _sum(*terms)))
		hterms = [_t2(al, mach, AL_H, M_H, T["h_base"][:, :, k].T), _prod(_t2(al, mach, AL_H, M_H, T["h_beta"][:, :, k].T), _p(be))]
		for s in SURF:
			hterms.append(_t3(al, "fcs/%s-pos-deg" % s, mach, AL_H, surf_grid(s), M_H, T["h_" + s][:, :, :, k]))
		for j, r in dyn_terms.get(k, ()):
			hterms.append(_prod(_t2(al, mach, AL_H, M_H, T["h_dyn"][:, :, j].T), rate[r]))
		if n == "cx":
			hterms.append(_prod(_v(-1), _t1(mach, M_H, T["h_blunt"])))
		f.append(_fn("wr/hyp-" + n, _sum(*hterms)))
	f.append(_fn("wr/friction", _t2(mach, "wr/log-re", M_F, np.log10(RE_F), T["friction"])))
	tot = lambda n: _sum(_prod(_sum(_v(1), _prod(_v(-1), _p("wr/w-hyp"))), _p("wr/sub-" + n)), _prod(_p("wr/w-hyp"), _p("wr/hyp-" + n)))
	qs = _p("aero/qbar-psf") + " " + _p("metrics/Sw-sqft")
	kx = {"X": " " + _p("wr/k-cx"), "Z": " " + _p("wr/k-cz")}
	axes = []
	for ax, n, ref in (("X", "cx", ""), ("Y", "cy", ""), ("Z", "cz", ""), ("ROLL", "cl", "metrics/bw-ft"),
	                   ("PITCH", "cm", "metrics/cbarw-ft"), ("YAW", "cnn", "metrics/bw-ft")):
		r = (" " + _p(ref)) if ref else ""
		c = tot(n)
		if n == "cm":
			c = _sum(c, _p("wr/dcm"))
		if n == "cx":
			c = _sum(c, _prod(_v(-1), _p("wr/friction")))
		axes.append('    <axis name="%s"> <function name="wr/%s"> <product> %s %s%s%s %s </product> </function> </axis>'
		            % (ax, "f-" + n, qs, _p("wr/rho-k"), kx.get(ax, ""), r, c))
	return "  <aerodynamics>\n%s\n%s\n  </aerodynamics>\n" % ("\n".join(f), "\n".join(axes))


def fcs_xml():
	acts = []
	for s in SURF:
		lo, hi = SURF_LIM[s]
		acts.append('''      <actuator name="fcs/%s-act"> <input>fcs/%s-cmd-deg</input> <lag>%.1f</lag> <rate_limit>%.1f</rate_limit>
        <clipto> <min>%.1f</min> <max>%.1f</max> </clipto> <output>fcs/%s-pos-deg</output> </actuator>''' % (s, s, ACT["lag"], ACT["rate"], lo, hi, s))
	decl = "\n".join(['    <property value="0">fcs/%s-cmd-deg</property>' % s for s in SURF] +
	                 ['    <property value="1">wr/rho-k</property>', '    <property value="1">wr/k-cx</property>',
	                  '    <property value="1">wr/k-cz</property>', '    <property value="0">wr/dcm</property>'])
	return '''  <flight_control name="waverider">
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
	# A skid as a JSBSim BOGEY: no brake, no steering; along its axis the "rolling" friction is the shoe's SKID_MU; across
	# it a cornering table SKID_MU sin(slip); the along-axis part is set to SKID_MU cos(slip) every step by the plant loop
	# (lv/wr_land.py skid_friction, 27.11): together a single force SKID_MU N against the contact point's velocity
	slips = [-180, -150, -120, -90, -60, -40, -20, -10, -5, -2, 0, 2, 5, 10, 20, 40, 60, 90, 120, 150, 180]
	corner = "\n".join("          %5d %8.4f" % (a, SKID_MU * math.sin(math.radians(a))) for a in slips)
	for name, (x, y, z), k, c in (("NOSE", g["nose"], g["k_nose"], g["c_nose"]),
	                              ("LEFT_MAIN", (g["main"][0], -g["main"][1], g["main"][2]), g["k_main"], g["c_main"]),
	                              ("RIGHT_MAIN", g["main"], g["k_main"], g["c_main"])):
		out.append('''    <contact type="BOGEY" name="%s">
      <location unit="M"> <x>%.4f</x> <y>%.4f</y> <z>%.4f</z> </location>
      <static_friction> %.2f </static_friction> <dynamic_friction> %.2f </dynamic_friction> <rolling_friction> %.2f </rolling_friction>
      <spring_coeff unit="N/M"> %.0f </spring_coeff> <damping_coeff unit="N/M/SEC"> %.0f </damping_coeff>
      <max_steer unit="DEG"> 0 </max_steer> <brake_group> NONE </brake_group> <retractable>1</retractable>
      <table name="CORNERING_COEFF" type="internal">
        <tableData>
%s
        </tableData>
      </table>
    </contact>''' % (name, x, y, z, SKID_MU, SKID_MU, SKID_MU, k, c, corner))
	j = WR.up.shape[0] // 2
	for name, x in (("NOSE_BUMPER", 0.30), ("KEEL", 1.80), ("TAIL", LENGTH)):
		z = float(np.interp(x, WR.lo[j, :, 0], WR.lo[j, :, 2]))
		out.append('''    <contact type="STRUCTURE" name="%s">
      <location unit="M"> <x>%.4f</x> <y>0</y> <z>%.4f</z> </location>
      <static_friction> 0.8 </static_friction> <dynamic_friction> 0.5 </dynamic_friction>
      <spring_coeff unit="N/M"> 100000 </spring_coeff> <damping_coeff unit="N/M/SEC"> 10000 </damping_coeff>
    </contact>''' % (name, x, z))
	for name, sg in (("LEFT_TIP", -1), ("RIGHT_TIP", 1)):
		out.append('''    <contact type="STRUCTURE" name="%s">
      <location unit="M"> <x>%.4f</x> <y>%.4f</y> <z>%.4f</z> </location>
      <static_friction> 0.8 </static_friction> <dynamic_friction> 0.5 </dynamic_friction>
      <spring_coeff unit="N/M"> 100000 </spring_coeff> <damping_coeff unit="N/M/SEC"> 10000 </damping_coeff>
    </contact>''' % (name, LENGTH, sg * SPAN / 2, WR.up[0, 0, 2]))
	return "  <ground_reactions>\n%s\n  </ground_reactions>\n" % "\n".join(out)


def rcs_xml():
	xs = []
	for name, pos, f in RCS_JETS:
		d = (-f[0], f[1], -f[2])
		xs.append('''    <force name="rcs_%s" frame="BODY">
      <location unit="M"> <x>%.4f</x> <y>%.4f</y> <z>%.4f</z> </location>
      <direction> <x>%.4f</x> <y>%.4f</y> <z>%.4f</z> </direction>
    </force>''' % (name.replace("-", ""), pos[0], pos[1], pos[2], *d))
	return "  <external_reactions>\n%s\n  </external_reactions>\n" % "\n".join(xs)


def make_xml(T, path=os.path.join(ROOT, "aircraft", "waverider", "waverider.xml")):
	M, cg, I = mass_properties(("orbital-engine propellant",))
	mp = oms_prop()
	if DESIGN == "layout4":                                  # MMH ahead of the common bulkhead, NTO behind it
		xf, xo, zp = TANK_4[0] - TANK_4_HALF, TANK_4[0] + TANK_4_HALF, TANK_4[2]
	else:
		xf = xo = X_PROP
		zp = mid_z(X_PROP)
	txt = '''<?xml version="1.0"?>
<!-- GENERATED by lv/wr_vehicle.py - edit that file, not this one.
  Step 19 waverider: the step-18 cone-derived waverider (Mach 14 design, 12 deg shock), 2.82 m, 210 kg.
  Subsonic aerodynamics: vortex lattice + Polhamus vortex lift (Mach-independent, slender wing); supersonic and
  hypersonic: tangent-wedge / Prandtl-Meyer panel method; blended Mach %.1f-%.1f. Skin friction on Mach and Reynolds number.
  Structural frame: x aft from the nose, y right, z up [m] (z = 0 on the design cone's axis, above the vehicle).
  Surfaces (command fcs/NAME-cmd-deg, position fcs/NAME-pos-deg): ell, elr elevons and bf body flap (trailing edge down
  positive); rul, rur rudders (trailing edge left positive: together they yaw, apart (rul - rur) / 2 > 0 they brake). -->
<fdm_config name="waverider" version="2.0" release="ALPHA">
  <metrics>
    <wingarea unit="M2"> %.4f </wingarea>
    <wingspan unit="M"> %.4f </wingspan>
    <chord unit="M"> %.4f </chord>
    <location name="AERORP" unit="M"> <x>%.4f</x> <y>0</y> <z>%.4f</z> </location>
  </metrics>
  <mass_balance>
    <ixx unit="KG*M2"> %.3f </ixx>
    <iyy unit="KG*M2"> %.3f </iyy>
    <izz unit="KG*M2"> %.3f </izz>
    <ixz unit="KG*M2"> %.3f </ixz>
    <emptywt unit="KG"> %.3f </emptywt>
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
''' % (M_BLEND[0], M_BLEND[1], S_REF, B_REF, C_REF, X_REF, Z_REF, I[0, 0], I[1, 1], I[2, 2], IXZ_SIGN * I[0, 2], M, cg[0], cg[2],
	       gear_xml(), LENGTH, mid_z(LENGTH), xf, zp, mp / 2, mp / 2, xo, zp, mp / 2, mp / 2,
	       fcs_xml(), aero_xml(T), rcs_xml())
	os.makedirs(os.path.dirname(path), exist_ok=True)
	open(path, "w").write(txt)
	return path


IXZ_SIGN = 1.0                                 # JSBSim's <ixz> vs the tensor's (1,3) element: checked in check_jsbsim()


# ----------------------------------------------------------------------------------- trim, stability, modes
G0 = 9.80665


def cm_about(c, cg):
	"""coefficients about the CG instead of the reference point (forces unchanged)"""
	rx, rz = -(X_REF - cg[0]), -(Z_REF - cg[2])                   # reference point - CG, body axes
	out = c.copy()
	out[4] = c[4] + (rz * c[0] - rx * c[2]) / C_REF
	out[3] = c[3] - rz * c[1] / B_REF                               # roll: Y force at a height
	out[5] = c[5] + rx * c[1] / B_REF                               # yaw: Y force ahead/behind
	return out


def trim_elevon(T, M, alpha, cg, bf=0.0, Re=1e7, h_over_b=None, gear=0.0):
	"""symmetric elevon deflection [deg] that zeros the pitching moment about cg at (M, alpha), body flap at bf; NaN if
	out of range"""
	f = lambda de: cm_about(coeffs(T, M, alpha, 0.0, {"ell": de, "elr": de, "bf": bf}, Re=Re, h_over_b=h_over_b, gear=gear), cg)[4]
	lo, hi = SURF_LIM["elr"]
	flo, fhi = f(lo), f(hi)
	if flo * fhi > 0:
		return float("nan")
	for _ in range(40):
		mid = 0.5 * (lo + hi)
		fm = f(mid)
		if fm * flo > 0:
			lo, flo = mid, fm
		else:
			hi = mid
	return 0.5 * (lo + hi)


def static_derivs(T, M, alpha, cg, Re=1e7, defl=None):
	"""per degree, about cg: Cm_alpha, Cn_beta, Cl_beta, Cn_beta_dynamic, LCDP"""
	d = lambda a, b, df=defl: cm_about(coeffs(T, M, a, b, df, Re=Re), cg)
	cma = (d(alpha + 0.5, 0)[4] - d(alpha - 0.5, 0)[4])
	cb = (d(alpha, 0.5) - d(alpha, -0.5))
	ca = (d(alpha, 0, {"ell": 5.0, "elr": -5.0}) - d(alpha, 0, {"ell": -5.0, "elr": 5.0})) / 20.0     # per deg aileron
	M_, cg_, I = mass_properties()
	a = math.radians(alpha)
	cnb_dyn = cb[5] * math.cos(a) - I[2, 2] / I[0, 0] * cb[3] * math.sin(a)
	lcdp = cb[5] - cb[3] * ca[5] / ca[3] if abs(ca[3]) > 1e-9 else float("nan")
	return cma, cb[5], cb[3], cnb_dyn, lcdp


def isa(h):
	"""US 1976 standard atmosphere to 47 km (as JSBSim's): density [kg/m^3], speed of sound [m/s]. (Up to step 20 it
	stopped at the 11-20 km isothermal layer, which was all the landing needed; TAEM starts at 34 km, where the air is
	14 K warmer than that layer.)"""
	if h <= 11000.0:
		T_ = 288.15 - 0.0065 * h
		p = 101325.0 * (T_ / 288.15) ** 5.2559
	elif h <= 20000.0:
		T_ = 216.65
		p = 22632.0 * math.exp(-(h - 11000.0) / 6341.6)
	elif h <= 32000.0:
		T_ = 216.65 + 0.001 * (h - 20000.0)
		p = 22632.0 * math.exp(-9000.0 / 6341.6) * (T_ / 216.65) ** -34.1632
	else:
		T32 = 228.65
		p32 = 22632.0 * math.exp(-9000.0 / 6341.6) * (T32 / 216.65) ** -34.1632
		T_ = T32 + 0.0028 * (h - 32000.0)
		p = p32 * (T_ / T32) ** -12.2011
	return p / (287.053 * T_), math.sqrt(1.4 * 287.053 * T_)


def reynolds(rho, V, T_=288.15):
	return rho * V * LENGTH / (1.458e-6 * T_ ** 1.5 / (T_ + 110.4))


def eom(T, x, u, mass, cg, I):
	"""flat-earth rigid body (body axes): x = [u v w p q r phi theta psi h], u = deflections (SURF order)"""
	ub, vb, wb, p, q, r, ph, th, ps, h = x
	V = math.sqrt(ub * ub + vb * vb + wb * wb)
	a, b = math.degrees(math.atan2(wb, ub)), math.degrees(math.asin(vb / V))
	rho, sos = isa(h)
	c = cm_about(coeffs(T, V / sos, a, b, dict(zip(SURF, u)), (p, q, r), V, reynolds(rho, V)), cg)
	qS = 0.5 * rho * V * V * S_REF
	F = qS * c[:3]
	Mo = qS * np.array([B_REF * c[3], C_REF * c[4], B_REF * c[5]])
	w = np.array([p, q, r])
	wd = np.linalg.solve(I, Mo - np.cross(w, I @ w))
	du = F[0] / mass - G0 * math.sin(th) - q * wb + r * vb
	dv = F[1] / mass + G0 * math.cos(th) * math.sin(ph) - r * ub + p * wb
	dw = F[2] / mass + G0 * math.cos(th) * math.cos(ph) - p * vb + q * ub
	dph = p + (q * math.sin(ph) + r * math.cos(ph)) * math.tan(th)
	dth = q * math.cos(ph) - r * math.sin(ph)
	dps = (q * math.sin(ph) + r * math.cos(ph)) / math.cos(th)
	dh = ub * math.sin(th) - vb * math.sin(ph) * math.cos(th) - wb * math.cos(ph) * math.cos(th)
	return np.array([du, dv, dw, wd[0], wd[1], wd[2], dph, dth, dps, dh])


def trim_glide(T, V, h, mass=None, cg=None, speedbrake=0.0, gear=0.0, bf=0.0):
	"""steady straight glide at airspeed V [m/s], altitude h [m]: alpha, elevon, flight-path angle [deg], L/D, ok"""
	from scipy.optimize import fsolve
	if mass is None or cg is None:
		mass, cg, _ = mass_properties()
	rho, sos = isa(h)
	qS = 0.5 * rho * V * V * S_REF
	Re = reynolds(rho, V)

	def res(z):
		a, de, gam = z
		d = {"ell": de, "elr": de, "bf": bf, "rul": speedbrake, "rur": -speedbrake}
		c = cm_about(coeffs(T, V / sos, a, 0.0, d, (0, 0, 0), V, Re, gear), cg)
		L, D = lift_drag(c, a)
		g = math.radians(gam)
		W_ = mass * G0
		return [qS * L - W_ * math.cos(g), qS * D + W_ * math.sin(g), c[4] * 50]
	z, info, ok, msg = fsolve(res, [10.0, 5.0, -15.0], full_output=True)
	a, de, gam = z
	return a, de, gam, -1.0 / math.tan(math.radians(gam)), ok == 1


def modes(T, V, h):
	mass, cg, I = mass_properties()
	a, de, gam, _, ok = trim_glide(T, V, h)
	ar, th = math.radians(a), math.radians(a + gam)
	x0 = np.array([V * math.cos(ar), 0, V * math.sin(ar), 0, 0, 0, 0, th, 0, h])
	u0 = np.array([de, de, 0, 0, 0])
	J = np.zeros((10, 10))
	for k in range(10):
		e = np.zeros(10)
		e[k] = 1e-2 if k < 3 or k == 9 else 1e-4
		J[:, k] = (eom(T, x0 + e, u0, mass, cg, I) - eom(T, x0 - e, u0, mass, cg, I)) / (2 * e[k])
	lon, lat = [0, 2, 4, 7], [1, 3, 5, 6]
	return a, de, gam, np.linalg.eigvals(J[np.ix_(lon, lon)]), np.linalg.eigvals(J[np.ix_(lat, lat)])


def describe(ev):
	out = []
	for z in sorted(ev, key=lambda z: -abs(z)):
		if z.imag < -1e-9:
			continue
		if abs(z.imag) > 1e-9:
			out.append("%.2f Hz, damping %.2f" % (z.imag / (2 * math.pi), -z.real / abs(z)))
		else:
			out.append(("time constant %.2f s" % (-1 / z.real)) if z.real < 0 else ("DIVERGENT, doubling %.2f s" % (math.log(2) / z.real)))
	return out


# ----------------------------------------------------------------------------------------- checks, report
def check_jsbsim(T, verbose=True):
	"""JSBSim evaluates the XML at test points; compare with coeffs(). Then the inertia convention: in vacuum with a
	roll rate only, q grows at J13 p^2 / Iyy. Then 20 s of open-loop hypersonic flight, trimmed: does alpha hold?"""
	import jsbsim
	f = jsbsim.FGFDMExec(root_dir=ROOT)
	f.set_debug_level(0)
	f.load_model("waverider")
	names = ("cx", "cy", "cz", "cl", "cm", "cnn")
	worst = 0.0
	for alt, M, a, b, d in ((3000, 0.3, 8, 0, {}), (3000, 0.3, 12, 2, {"elr": 10, "rur": 5}), (200, 0.25, 10, -1, {"bf": 10, "rul": -8}),
	                        (20000, 1.8, 10, 1, {"ell": 6}), (40000, 6, 20, 1, {"bf": -15, "ell": -8}), (60000, 15, 25, 0, {"elr": -10}),
	                        (70000, 25, 35, -2, {"bf": -15, "elr": -12, "ell": -5})):
		f["ic/h-sl-ft"], f["ic/mach"], f["ic/alpha-deg"], f["ic/beta-deg"] = alt / FT, M, a, b
		for s in SURF:
			f["fcs/%s-cmd-deg" % s] = d.get(s, 0.0)
		f.run_ic()
		js = np.array([(1 - f["wr/w-hyp"]) * f["wr/sub-" + n] + f["wr/w-hyp"] * f["wr/hyp-" + n] for n in names])
		js[0] -= f["wr/friction"]
		dd = {s: f["fcs/%s-pos-deg" % s] for s in SURF}
		py = coeffs(T, f["velocities/mach"], f["aero/alpha-deg"], f["aero/beta-deg"], dd, Re=f["aero/Re"], h_over_b=f["wr/h-b"],
		            gear=f["gear/gear-pos-norm"])
		worst = max(worst, float(np.abs(js - py).max()))
	out = {"coeff_err": worst}
	f["ic/h-sl-ft"], f["ic/mach"], f["ic/alpha-deg"], f["ic/beta-deg"] = 300e3 / FT, 0.5, 0.0, 0.0
	f["ic/p-rad_sec"], f["ic/q-rad_sec"], f["ic/r-rad_sec"] = 1.0, 0.0, 0.0
	for s in SURF:
		f["fcs/%s-cmd-deg" % s] = 0.0
	f.run_ic()
	q0 = f["velocities/q-rad_sec"]
	for _ in range(10):
		f.run()
	_, _, I = mass_properties(("orbital-engine propellant",))
	out["ixz"] = ((f["velocities/q-rad_sec"] - q0) / f["simulation/sim-time-sec"], I[0, 2] / I[1, 1])
	# open loop, hypersonic, trimmed
	M, a, h = 15.0, 25.0, 62000.0
	_, cg, _ = mass_properties(("orbital-engine propellant",))
	de = trim_elevon(T, M, a, cg, bf=-15.0, Re=3e5)
	f2 = jsbsim.FGFDMExec(root_dir=ROOT)
	f2.set_debug_level(0)
	f2.load_model("waverider")
	f2["ic/h-sl-ft"], f2["ic/mach"], f2["ic/alpha-deg"], f2["ic/beta-deg"], f2["ic/gamma-deg"] = h / FT, M, a, 0.0, 0.0
	f2["propulsion/tank[0]/contents-lbs"] = f2["propulsion/tank[1]/contents-lbs"] = 0.0
	f2["gear/gear-cmd-norm"] = 0.0
	f2["gear/gear-pos-norm"] = 0.0
	for s, v in (("ell", de), ("elr", de), ("bf", -15.0)):
		f2["fcs/%s-cmd-deg" % s] = v
	f2.run_ic()
	al = []
	while f2["simulation/sim-time-sec"] < 20.0:
		f2.run()
		al.append((f2["simulation/sim-time-sec"], f2["aero/alpha-deg"], f2["aero/beta-deg"], f2["attitude/phi-deg"]))
	out["open_loop"] = (de, np.array(al))
	if verbose:
		A = out["open_loop"][1]
		print("JSBSim: coefficients match coeffs() to %.1e; inertia: dq/dt %.4f rad/s^2 for J13/Iyy %.4f; open loop at Mach 15, "
		      "alpha 25 (elevons %.1f, body flap -15): alpha %.1f..%.1f deg over 20 s, |beta| < %.2f, |bank| < %.2f deg"
		      % (worst, out["ixz"][0], out["ixz"][1], de, A[:, 1].min(), A[:, 1].max(), np.abs(A[:, 2]).max(), np.abs(A[:, 3]).max()))
	return out


def validate_vlm():
	"""the lattice on flat delta wings of aspect ratio 1, 1.5 and 2: Polhamus's potential and vortex-lift constants Kp,
	Kv (CL = Kp sin a cos^2 a + Kv cos a sin^2 a)"""
	g = globals()
	saved = {k: g[k] for k in ("S_REF", "B_REF", "C_REF", "X_REF", "Z_REF", "SPAN", "LENGTH", "X_HINGE")}
	out = []
	try:
		for AR in (1.0, 1.5, 2.0):
			b, c, ns, nc = AR / 2, 1.0, 24, 14
			yq = b / 2 * np.cos(np.linspace(math.pi, 0, ns + 1))
			Gd = np.zeros((ns + 1, nc + 1, 3))
			for j, y in enumerate(yq):
				Gd[j, :, 0], Gd[j, :, 1] = np.linspace(abs(y) / (b / 2) * c, c, nc + 1), y
			g.update(S_REF=b * c / 2, B_REF=b, C_REF=c, X_REF=0.0, Z_REF=0.0, SPAN=b, LENGTH=c, X_HINGE=5.0)
			L = Lattice(fins=False, grid=Gd)
			a5, a20 = math.radians(5), math.radians(20)
			Kp = lift_drag(L.solve(5, polhamus=False), 5)[0] / (math.sin(a5) * math.cos(a5) ** 2)
			cl20 = lift_drag(L.solve(20), 20)[0]
			Kv = (cl20 - Kp * math.sin(a20) * math.cos(a20) ** 2) / (math.cos(a20) * math.sin(a20) ** 2)
			out.append((AR, Kp, Kv, cl20))
	finally:
		g.update(saved)
	return out


def tail_angle():
	"""pitch angle at which the base's keel touches the runway with the main gear on it (struts uncompressed)"""
	j = WR.up.shape[0] // 2
	xm, _, zm = GEAR["main"]
	zt = float(WR.lo[j, -1, 2])
	return math.degrees(math.atan2(zt - zm, LENGTH - xm))


def report(T=None):
	T = build_tables() if T is None else T
	print("WAVERIDER VEHICLE (step 19)")
	print("shape: %.2f m long, span %.2f m, planform %.3f m^2, volume %.3f m^3, base %.3f m^2, wetted %.2f m^2, aspect ratio %.2f"
	      % (LENGTH, SPAN, S_REF, WR.volume, A_BASE, WR.wetted, SPAN ** 2 / S_REF))
	C, N, A, TG = panels()
	ar = {t: float(A[TG == t].sum()) / (2 if t.startswith(("fin", "ru")) else 1) for t in np.unique(TG)}
	print("surfaces: elevons %.3f m^2 each, body flap %.3f m^2, fins %.3f m^2 each (rudder %.3f m^2)" % (
		ar["elr"], ar["bf"], ar["finr"] + ar["rur"], ar["rur"]))
	print("mass budget:")
	for name, m, P, w, grp in mass_budget():
		print("  %6.1f kg  x %.2f m  %s" % (m, (w @ P)[0], name))
	mass, cg, I = mass_properties()
	M = mass
	print("  %6.1f kg  TOTAL; CG x %.3f m (%.1f %% of the length), z %.3f m" % (M, cg[0], 100 * cg[0] / LENGTH, cg[2]))
	print("  inertia about the CG (body axes): Ixx %.1f, Iyy %.1f, Izz %.1f, Ixz %.2f kg m^2" % (I[0, 0], I[1, 1], I[2, 2], -I[0, 2]))
	Me, cge, _ = mass_properties(("propellant",))
	print("  without propellant: %.1f kg, CG %.1f %%" % (Me, 100 * cge[0] / LENGTH))
	print("vortex lattice on flat deltas (Polhamus, NASA TN D-3767, gives Kp ~1.45/1.95/2.3, Kv ~3.2-3.3):")
	for AR_, Kp, Kv, cl in validate_vlm():
		print("  aspect ratio %.1f: Kp %.2f, Kv %.2f, CL(20 deg) %.3f" % (AR_, Kp, Kv, cl))
	print("neutral point (x/L):")
	for M in (0.3, 4.0, 15.0):
		r = []
		for a in (5.0, 15.0, 25.0):
			if M < 1 and a > 20:
				continue
			c0, c1 = coeffs(T, M, a - 1), coeffs(T, M, a + 1)
			r.append("alpha %2.0f: %.3f" % (a, (X_REF + LENGTH * (c1[4] - c0[4]) / (c1[2] - c0[2])) / LENGTH))
		print("  Mach %4.1f: %s" % (M, ", ".join(r)))
	print("glide, sea level (trimmed by the elevons):")
	best = (0, 0)
	for V in (55, 60, 70, 80, 90, 110, 130):
		a, de, gam, ld, ok = trim_glide(T, V, 0.0)
		print("  %3d m/s: alpha %5.1f, elevons %5.1f, glide %5.1f deg, L/D %.2f" % (V, a, de, gam, ld))
		best = max(best, (ld, V))
	print("  best L/D %.2f at %d m/s" % best)
	for sb in (20.0, 30.0):
		a, de, gam, ld, ok = trim_glide(T, 110.0, 3000.0, speedbrake=sb)
		print("  rudders split %d deg (speedbrake) at 110 m/s: glide %.1f deg, L/D %.2f" % (sb, gam, ld))
	ta = tail_angle()
	rho = 1.225
	ml = mass - oms_prop()
	for hb in (None, 0.45):
		c = coeffs(T, 0.18, ta - 2, 0, {"ell": 12, "elr": 12}, h_over_b=hb, gear=1)
		cl = lift_drag(c, ta - 2)[0]
		print("  tail strike at %.1f deg pitch; at %.1f deg alpha, %s, gear down, elevons 12: CL %.3f -> %.0f m/s at %.0f kg"
		      % (ta, ta - 2, "free air" if hb is None else "in ground effect (h/b %.2f)" % hb, cl, math.sqrt(2 * ml * G0 / (rho * S_REF * cl)), ml))
	for V, h in ((70, 500.0), (110, 3000.0), (160, 8000.0)):
		a, de, gam, lo, la = modes(T, V, h)
		print("  modes at %d m/s, %.0f km (alpha %.1f): longitudinal %s; lateral %s" % (V, h / 1e3, a, "; ".join(describe(lo)), "; ".join(describe(la))))
	bfh = 0.0 if DESIGN == "layout4" else -15.0
	print("trim (elevons, body flap %+.0f deg above Mach 3, 0 below) and stability about the CG, per degree:" % bfh)
	for M, a in ((0.3, 8), (0.3, 14), (2.0, 10), (5.0, 20), (10.0, 25), (15.0, 25), (25.0, 25), (25.0, 35)):
		bf = bfh if M >= 3 else 0.0
		de = trim_elevon(T, M, a, cg, bf=bf, Re=3e5 if M > 3 else 1e7)
		d = static_derivs(T, M, a, cg, Re=3e5 if M > 3 else 1e7, defl={"ell": de, "elr": de, "bf": bf})
		cl, cd = lift_drag(coeffs(T, M, a, 0, {"ell": de, "elr": de, "bf": bf}, Re=3e5 if M > 3 else 1e7), a)
		print("  Mach %4.1f alpha %2d: elevons %6.1f, L/D %.2f | Cm_a %+.5f Cn_b %+.5f Cl_b %+.5f Cn_b,dyn %+.5f LCDP %+.5f"
		      % (M, a, de, cl / cd, *d))
	print("rudder (one, +10 deg) yawing moment, per alpha 0/10/20/30 deg:")
	for M in (0.3, 4.0, 15.0):
		print("  Mach %4.1f: %s" % (M, " ".join("%+.5f" % (coeffs(T, M, a, 0, {"rur": 10})[5] - coeffs(T, M, a)[5]) for a in (0, 10, 20, 30) if M > 1 or a < 30)))
	# the fairing, fins included
	P = np.concatenate([WR.up.reshape(-1, 3), WR.lo.reshape(-1, 3)])
	F = np.array([np.asarray(q, float) for s in (1, -1) for part in fin_geometry(s) for q in part])
	zc = 0.5 * (P[:, 2].max() + P[:, 2].min())
	r = np.hypot(F[:, 1], F[:, 2] - zc)
	xf = F[:, 0] + W.BASE_STATION - LENGTH
	Rf = np.where(xf < 1.5, 0.60 * np.sqrt(np.clip(1 - (1 - xf / 1.5) ** 2, 0, 1)), 0.60) - 0.07
	print("fairing: the fins clear the usable radius by %.0f mm (no folding)" % (-1000 * (r - Rf).max()))


if __name__ == "__main__":
	T = build_tables()
	print(make_xml(T))
	report(T)
	if "--jsbsim" in sys.argv:
		check_jsbsim(T)
