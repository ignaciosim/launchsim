"""A replay log of a run, for 3D viewers (FlightGear now, Cesium-Unreal later): README chapter 20.

The simulators log what their analyses need, every 0.1 to 0.5 s. A viewer needs something else: where the vehicle
is and how it is oriented, smoothly, plus what it looks like at that moment (which stages are still attached, which
engines burn, where the control surfaces and the gear are). Recorder wraps the JSBSim object and records exactly
that, straight from JSBSim's properties, at a fixed rate (30 Hz by default), without touching the simulation loops:

  f = replay.Recorder(f, "launcher")       # everything else uses f as before: f[...] = ..., f.run()
  ...
  f.save("results/run/replay.npz")

Columns (all SI, angles in radians, attitude as JSBSim's Euler angles of the body relative to local north-east-down):

  t, lat, lon (geodetic, deg), h (above sea level, m), agl (m), phi, theta, psi, alpha, beta, vt (true airspeed, m/s),
  mach, p, q, r, vn, ve, vd (m/s over the ground)
  launcher:   cg (CG station from the nose, m), s1, s2, fairing (1 while attached), thr0..thr2 (thrust per engine
              [stage 1, stage 2, kick stage], kN)
  spaceplane: wfl, wfr, bful, bfur, bfll, bflr, rud (deg), gear (0 up .. 1 down), wow (any wheel on the ground),
              jets (reaction jets firing)
  waverider:  ell, elr, bf, rul, rur (deg), gear, wow, jets (as the spaceplane's)

The file is a NumPy .npz (float32 columns, plus "kind"): small, and readable from any language with a .npy reader.
"""
import math

import numpy as np

FT, KT = 0.3048, 0.514444
COMMON = ["t", "lat", "lon", "h", "agl", "phi", "theta", "psi", "alpha", "beta", "vt", "mach", "p", "q", "r", "vn", "ve", "vd"]
KINDS = {
	"launcher": ["cg", "s1", "s2", "fairing", "thr0", "thr1", "thr2"],
	"spaceplane": ["wfl", "wfr", "bful", "bfur", "bfll", "bflr", "rud", "gear", "wow", "jets"],
	"waverider": ["ell", "elr", "bf", "rul", "rur", "gear", "wow", "jets"],
}
SURF = {"spaceplane": ("wfl", "wfr", "bful", "bfur", "bfll", "bflr", "rud"), "waverider": ("ell", "elr", "bf", "rul", "rur")}


class Recorder:
	"""a transparent wrapper around a JSBSim FGFDMExec that records a replay row every 1/rate s of simulation time"""

	def __init__(self, f, kind, rate=30.0):
		if kind not in KINDS:
			raise ValueError("kind: one of %s" % sorted(KINDS))
		self._f, self._kind, self._dt = f, kind, 1.0 / rate
		self._next = -1.0
		self._rows = []
		self._jets = None

	# --- everything the simulators use, passed through ---
	def __getitem__(self, k):
		return self._f[k]

	def __setitem__(self, k, v):
		self._f[k] = v

	def __getattr__(self, name):
		return getattr(self._f, name)

	def run(self):
		ok = self._f.run()
		t = self._f["simulation/sim-time-sec"]
		if t >= self._next - 1e-9:
			self._record(t)
			self._next = (self._next if self._next >= 0 else t) + self._dt
		return ok

	# --- recording ---
	def _record(self, t):
		f = self._f
		row = [t, f["position/lat-geod-deg"], f["position/long-gc-deg"], f["position/h-sl-ft"] * FT, f["position/h-agl-ft"] * FT,
		       f["attitude/phi-rad"], f["attitude/theta-rad"], f["attitude/psi-rad"], f["aero/alpha-rad"], f["aero/beta-rad"],
		       f["velocities/vtrue-fps"] * FT, f["velocities/mach"], f["velocities/p-rad_sec"], f["velocities/q-rad_sec"],
		       f["velocities/r-rad_sec"], f["velocities/v-north-fps"] * FT, f["velocities/v-east-fps"] * FT, f["velocities/v-down-fps"] * FT]
		if self._kind == "launcher":
			row += [f["inertia/cg-x-in"] * 0.0254, float(f["inertia/pointmass-weight-lbs[3]"] > 0), float(f["inertia/pointmass-weight-lbs[2]"] > 0),
			        float(f["inertia/pointmass-weight-lbs[1]"] > 0)]
			row += [f["propulsion/engine[%d]/thrust-lbs" % i] * 4.4482216 / 1e3 for i in (0, 1, 2)]
		else:
			if self._jets is None:
				if self._kind == "waverider":
					import wr_vehicle as sp
				else:
					import spaceplane as sp
				self._jets = ["external_reactions/rcs_%s/magnitude" % n.replace("-", "") for n, _, _ in sp.RCS_JETS]
				self._wow = []
				i = 0
				while i < 8 and f.get_property_manager().hasNode("gear/unit[%d]/WOW" % i):
					self._wow.append("gear/unit[%d]/WOW" % i)
					i += 1
			row += [f["fcs/%s-pos-deg" % n] for n in SURF[self._kind]]
			row += [f["gear/gear-pos-norm"], float(any(f[w] > 0 for w in self._wow)), float(sum(1 for j in self._jets if f[j] > 0))]
		self._rows.append(row)

	def save(self, path):
		cols = COMMON + KINDS[self._kind]
		A = np.array(self._rows, dtype=np.float64)
		out = {c: (A[:, i] if c in ("t", "lat", "lon") else A[:, i].astype(np.float32)) for i, c in enumerate(cols)}
		np.savez_compressed(path, kind=np.array(self._kind), **out)
		return len(self._rows)


def load(path):
	"""a replay log as a dict of arrays, with d["kind"] a str"""
	with np.load(path) as z:
		d = {k: z[k] for k in z.files}
	d["kind"] = str(d["kind"])
	return d
