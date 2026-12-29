#!/usr/bin/env python3
"""Fly the entry capsule home (step 9): deorbit, entry, parachutes, landing. JSBSim (6-DOF plant) + the capsule's C
flight software (MIL, build/mil/libcap_gnc.so).

  PYTHONPATH=.pylib python3 lv/entry.py [--out results/entry] [--target -30.9,135.0] [--nav imu] [--set name=value ...]

It starts where a launch run ended (results/electron/final_state.json, else a nominal 500 km sun-synchronous orbit):
  1. the GROUND SEGMENT (this file, as mission planning would) finds the first revolution that can reach the target,
     picks the deorbit delta-v for the wanted entry angle and the ignition time that puts the predicted landing on
     the target, using the flight software's own predictor; that is uplinked as mission data;
  2. the simulation starts 75 minutes before the capsule's pass over the target, with the capsule still on the bus
     (the launcher's kick stage, with its leftover propellant) and runs to touchdown.
Records every 0.5 s (--rec) to CSV (SI) and prints the timeline, the loads, and the landing miss.
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import jsbsim  # noqa: E402
import capsule as cap  # noqa: E402
from capfsw import CapsuleSoftware, MODES, M  # noqa: E402
from fly import FT, LBF, SLUG, SLUGFT2, PSF, MU, RE, OMEGA, J2, IMU, grav, Rz, ned_to_ecef, body_to_ned  # noqa: E402

DT = 1.0 / 120.0
CTRL_EVERY = 2
FLAT = 1.0 / 298.257223563
E2 = 2 * FLAT - FLAT ** 2
TARGET = (-30.9, 135.0, 120.0)     # a desert landing zone in South Australia (illustrative): lat, lon [deg], height [m]
KICK = {"thrust": 150.0, "isp": 320.0}
G0 = 9.80665
JET_ISP = 220.0                    # hydrazine jets, bus and capsule
JET_SPREAD = 0.03
BUS_NAV = {"r": 300.0, "v": 0.4, "att": math.radians(0.005)}   # the bus's stellar-inertial navigation (8.5) at handover
BLACKOUT = {"h": (40e3, 90e3), "v": 5000.0}  # plasma blackout, rule of thumb for LEO returns (ASSUMED)


# ---- geometry ----
def geodetic(r):
	"""(lat, lon, h) of an Earth-fixed position (Bowring, one iteration: millimetres)"""
	x, y, z = r
	lon = math.atan2(y, x)
	p = math.hypot(x, y)
	b = RE * (1 - FLAT)
	ep2 = (RE ** 2 - b ** 2) / b ** 2
	th = math.atan2(z * RE, p * b)
	lat = math.atan2(z + ep2 * b * math.sin(th) ** 3, p - E2 * RE * math.cos(th) ** 3)
	N = RE / math.sqrt(1 - E2 * math.sin(lat) ** 2)
	return lat, lon, p / math.cos(lat) - N


def ecef_of(lat, lon, h):
	N = RE / math.sqrt(1 - E2 * math.sin(lat) ** 2)
	return np.array([(N + h) * math.cos(lat) * math.cos(lon), (N + h) * math.cos(lat) * math.sin(lon), (N * (1 - E2) + h) * math.sin(lat)])


def height(r):                      # the flight software's approximation (cap_gnc.c)
	rn = np.linalg.norm(r)
	c2 = (r[0] ** 2 + r[1] ** 2) / rn ** 2
	return rn - RE * (1 - FLAT) / math.sqrt(1 - E2 * c2)


def gc_dist(lat1, lon1, lat2, lon2):
	a = math.sin((lat2 - lat1) / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin((lon2 - lon1) / 2) ** 2
	return 2 * RE * math.asin(math.sqrt(min(1.0, a)))


def euler_of(C_nb):
	return math.atan2(C_nb[2, 1], C_nb[2, 2]), -math.asin(max(-1.0, min(1.0, C_nb[2, 0]))), math.atan2(C_nb[1, 0], C_nb[0, 0])


# ---- the orbit we start from ----
def load_orbit(path):
	if os.path.exists(path):
		d = json.load(open(path))
		return np.array(d["r_eci"]), np.array(d["v_eci"]), d["epa"], d.get("kick_prop_kg", cap.BUS_PROP), path
	a, inc = RE + 500e3, math.radians(97.39)               # nominal: circular 500 km, node and phase at zero
	v = math.sqrt(MU / a)
	return np.array([a, 0, 0]), np.array([0, v * math.cos(inc), v * math.sin(inc)]), 0.0, cap.BUS_PROP, "nominal"


class Orbit:
	"""a circular orbit with J2's secular drifts (node, argument of latitude): good to a few km over days"""

	def __init__(self, r, v, epa):
		h = np.cross(r, v)
		self.a = 1.0 / (2.0 / np.linalg.norm(r) - np.dot(v, v) / MU)
		self.i = math.acos(h[2] / np.linalg.norm(h))
		self.O = math.atan2(h[0], -h[1])
		nvec = np.array([math.cos(self.O), math.sin(self.O), 0.0])
		self.u0 = math.atan2(np.dot(np.cross(nvec, r), h / np.linalg.norm(h)), np.dot(nvec, r))
		n = math.sqrt(MU / self.a ** 3)
		k = J2 * (RE / self.a) ** 2
		self.Odot = -1.5 * n * k * math.cos(self.i)
		self.udot = n * (1 + 0.75 * k * (8 * math.cos(self.i) ** 2 - 2))
		self.epa = epa

	def state(self, t):
		O, u, i, a = self.O + self.Odot * t, self.u0 + self.udot * t, self.i, self.a
		P = np.array([math.cos(O), math.sin(O), 0.0])
		Q = np.array([-math.sin(O) * math.cos(i), math.cos(O) * math.cos(i), math.sin(i)])
		vc = math.sqrt(MU / a)
		r = a * (math.cos(u) * P + math.sin(u) * Q)
		v = vc * (-math.sin(u) * P + math.cos(u) * Q) + np.cross([0, 0, self.Odot], r)
		return r, v

	def passes(self, tgt_ecef, t0, t1, max_km=600.0):
		"""times and geometric crossranges of the passes near the target"""
		t = np.arange(t0, t1, 5.0)
		O, u = self.O + self.Odot * t, self.u0 + self.udot * t
		ci, si = math.cos(self.i), math.sin(self.i)
		x = np.cos(O) * np.cos(u) - np.sin(O) * np.sin(u) * ci
		y = np.sin(O) * np.cos(u) + np.cos(O) * np.sin(u) * ci
		z = np.sin(u) * si
		th = self.epa + OMEGA * t
		xe, ye = np.cos(th) * x + np.sin(th) * y, -np.sin(th) * x + np.cos(th) * y
		T = tgt_ecef / np.linalg.norm(tgt_ecef)
		ang = np.arccos(np.clip(xe * T[0] + ye * T[1] + z * T[2], -1, 1))
		k = np.where((ang[1:-1] < ang[:-2]) & (ang[1:-1] <= ang[2:]) & (ang[1:-1] * RE / 1e3 < max_km))[0] + 1
		return [(t[j], ang[j] * RE / 1e3) for j in k]


# ---- the ground segment: deorbit planning with the flight software's predictor ----
class Planner:
	def __init__(self, fsw, m_stack, m_prop):
		self.fsw, self.m0, self.prop = fsw, m_stack, m_prop

	def propagate(self, r, v, t, t_end, burn=None, stop_h=None, dt=10.0):
		"""RK4 with J2 (and a constant-thrust burn: (t_on, t_off, unit direction)); stops at t_end or below stop_h"""
		m = self.m0
		x = np.concatenate([r, v])
		mdot = KICK["thrust"] / (KICK["isp"] * G0)

		def f(x, t, m):
			a = grav(x[:3])
			if burn and burn[0] <= t < burn[1]:
				a = a + KICK["thrust"] / m * burn[2]
			return np.concatenate([x[3:], a])
		while t < t_end - 1e-9:
			h = dt
			if burn and t < burn[1] and t + h > burn[0]:
				h = min(h, 1.0)
			h = min(h, t_end - t)
			k1 = f(x, t, m)
			k2 = f(x + 0.5 * h * k1, t + 0.5 * h, m)
			k3 = f(x + 0.5 * h * k2, t + 0.5 * h, m)
			k4 = f(x + h * k3, t + h, m)
			x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
			if burn and burn[0] <= t < burn[1]:
				m -= mdot * h
			t += h
			if stop_h is not None and height(x[:3]) < stop_h:
				break
		return x[:3], x[3:], t

	def burn_time(self, dv):
		return self.m0 * KICK["isp"] * G0 / KICK["thrust"] * (1 - math.exp(-dv / (KICK["isp"] * G0)))

	def to_ei(self, r0, v0, t0, t_ig, dv):
		tb = self.burn_time(dv)
		r, v, t = self.propagate(r0, v0, t0, t_ig + 0.5 * tb)
		u = -v / np.linalg.norm(v)                      # retrograde at mid-burn, held fixed in inertial space
		r, v, t = self.propagate(r0, v0, t0, t_ig)
		r, v, t = self.propagate(r, v, t, t_ig + tb, burn=(t_ig, t_ig + tb, u), dt=1.0)
		r, v, t = self.propagate(r, v, t, t + 4000.0, stop_h=120e3, dt=5.0)
		return r, v, t, u

	def gamma_ei(self, r0, v0, t0, t_ig, dv):
		r, v, t, _ = self.to_ei(r0, v0, t0, t_ig, dv)
		return math.degrees(math.asin(np.dot(r, v) / (np.linalg.norm(r) * np.linalg.norm(v))))

	def plan(self, r0, v0, t0, t_guess, gamma_ei, sigma_ref):
		"""delta-v for the entry angle, then ignition time and bank side for the target"""
		lo, hi = 40.0, 400.0
		for _ in range(25):                             # bisection on the entry angle
			mid = 0.5 * (lo + hi)
			if self.gamma_ei(r0, v0, t0, t_guess, mid) > gamma_ei:
				lo = mid
			else:
				hi = mid
		dv = 0.5 * (lo + hi)
		best, both = None, []
		for sgn in (1.0, -1.0):
			ta, tb = t_guess, t_guess + 60.0
			fa = self.miss(r0, v0, t0, ta, dv, sigma_ref, sgn)[0]
			fb = self.miss(r0, v0, t0, tb, dv, sigma_ref, sgn)[0]
			for _ in range(12):                         # secant on the along-track miss
				tn = tb - fb * (tb - ta) / (fb - fa)
				fn, cr, la, lo_, u, ei = self.miss(r0, v0, t0, tn, dv, sigma_ref, sgn)
				ta, fa, tb, fb = tb, fb, tn, fn
				if abs(fn) < 50.0:
					break
			cand = {"t_ig": tn, "dv": dv, "sign": sgn, "cross": cr, "miss": fn, "u": u, "ei": ei, "lat": la, "lon": lo_}
			both.append(cr)
			if best is None or abs(cr) < abs(best["cross"]):
				best = cand
		best["cross_both"] = both
		return best

	def miss(self, r0, v0, t0, t_ig, dv, sigma, sgn):
		r, v, t, u = self.to_ei(r0, v0, t0, t_ig, dv)
		self.fsw.p.mass_cap = cap.MASS
		m, cr, la, lo, tf = self.fsw.predict(r, v, t, sigma, sgn, 1.0)
		vr = v - np.cross([0, 0, OMEGA], r)
		ei = {"t": t, "h": height(r), "v": float(np.linalg.norm(v)), "v_rel": float(np.linalg.norm(vr)),
		      "gamma": math.degrees(math.asin(np.dot(r, v) / (np.linalg.norm(r) * np.linalg.norm(v))))}
		return m, cr, la, lo, u, ei


# ---- the plant ----
class Plant:
	def __init__(self, r, v, C_bi, prop, tgt_h, rho_k):
		self.f = f = jsbsim.FGFDMExec(root_dir=ROOT)
		f.set_debug_level(0)
		f.set_aircraft_path("aircraft")
		f.set_engine_path("engine")
		f.set_systems_path("systems")
		if not f.load_model("capsule"):
			raise SystemExit("could not load aircraft/capsule (run: python3 lv/capsule.py)")
		f.set_dt(DT)
		lat, lon, h = geodetic(r)                       # at t = 0 the inertial and Earth-fixed frames coincide
		ve = v - np.cross([0, 0, OMEGA], r)
		Cne = ned_to_ecef(lat, lon)
		C_nb = Cne.T @ C_bi
		phi, th, psi = euler_of(C_nb)
		vb = C_nb.T @ (Cne.T @ ve)
		for k, x in {"ic/lat-geod-deg": math.degrees(lat), "ic/long-gc-deg": math.degrees(lon), "ic/h-sl-ft": h / FT,
		             "ic/terrain-elevation-ft": tgt_h / FT, "ic/phi-deg": math.degrees(phi), "ic/theta-deg": math.degrees(th),
		             "ic/psi-true-deg": math.degrees(psi), "ic/u-fps": vb[0] / FT, "ic/v-fps": vb[1] / FT, "ic/w-fps": vb[2] / FT}.items():
			f[k] = x
		f.run_ic()
		# Adams-Bashforth for the rotation: rectangular Euler pumps energy into the capsule's pitch oscillation (README 9)
		f["simulation/integrator/rate/rotational"] = 4
		f["simulation/integrator/position/rotational"] = 4
		for k in (0, 1):
			f["propulsion/tank[%d]/contents-lbs" % k] = prop / 2 / 0.45359237
		self.rho_k = rho_k
		self.sep = False
		self.drogue_t = self.main_t = None
		self.chute = cap.Aero()
		r_chk = np.array([f["position/eci-%s-ft" % a] * FT for a in "xyz"])
		if np.linalg.norm(r_chk - r) > 50.0:
			raise SystemExit("initial position mismatch %.0f m" % np.linalg.norm(r_chk - r))

	def truth(self):
		f = self.f
		lat, lon = math.radians(f["position/lat-geod-deg"]), math.radians(f["position/long-gc-deg"])
		C = Rz(f["position/epa-rad"]) @ ned_to_ecef(lat, lon) @ body_to_ned(f["attitude/phi-rad"], f["attitude/theta-rad"], f["attitude/psi-rad"])
		r = np.array([f["position/eci-%s-ft" % a] * FT for a in "xyz"])
		v = np.array([f["velocities/eci-%s-fps" % a] * FT for a in "xyz"])
		w = np.array([f["velocities/%si-rad_sec" % a] for a in "pqr"])
		return r, v, C, w

	def specific_force(self):
		f = self.f
		m = f["inertia/mass-slugs"] * SLUG
		return np.array([f["forces/fb%s-total-lbs" % a] * LBF for a in "xyz"]) / m

	def act(self, c, jets, sub, t):
		f = self.f
		f["fcs/throttle-cmd-norm[0]"] = 1.0 if (c.engine_on and not self.sep) else 0.0
		for j, F in enumerate(jets.magnitudes(c, sub, DT, not self.sep)):
			f["external_reactions/jet_%s%d/magnitude" % ("A" if j < 8 else "B", j % 8 + 1)] = F / LBF
		if c.sep and not self.sep:                      # the bus leaves with its leftover propellant
			self.sep = True
			self.bus_prop = (f["propulsion/tank[0]/contents-lbs"] + f["propulsion/tank[1]/contents-lbs"]) * 0.45359237
			f["inertia/pointmass-weight-lbs[0]"] = 0.0
			for k in (0, 1):
				f["propulsion/tank[%d]/contents-lbs" % k] = 0.0
		if c.drogue and self.chute.drogue_t is None:
			self.chute.drogue_t = t
		if c.main_chute and self.chute.main_t is None:
			self.chute.main_t = t
		d, m = self.chute.chute_parts(t)
		f["entry/chute-cds-sqft"] = d / FT ** 2
		f["entry/main-cds-sqft"] = m / FT ** 2
		f["entry/rho-k"] = self.rho_k(f["position/h-sl-ft"] * FT)


class Jets:
	"""set A: the bus's eight 5 N jets (gone at separation); set B: the capsule's eight 10 N jets"""

	def __init__(self, p, rng):
		self.F = np.array(p.jet_F[:]) * (1.0 + rng.normal(0, JET_SPREAD, 16))
		self.impulse = {"A": 0.0, "B": 0.0}
		self.pulses = {"A": 0, "B": 0}
		self.was_on = np.zeros(16, bool)

	def magnitudes(self, c, sub, dt, bus_on):
		out = np.zeros(16)
		for j in range(16):
			s = "A" if j < 8 else "B"
			if s == "A" and not bus_on:
				continue
			frac = min(max(c.jet_on[j] - sub * dt, 0.0), dt) / dt
			out[j] = self.F[j] * frac
			self.impulse[s] += out[j] * dt
			on = frac > 0
			if on and not self.was_on[j]:
				self.pulses[s] += 1
			self.was_on[j] = on
		return out


class Imu:
	"""the capsule's IMU: angle and velocity increments with a bias, scale factor and noise drawn once per flight"""

	def __init__(self, grade, rng):
		g = IMU[grade]
		self.bg = rng.normal(0, g["bg"], 3)
		self.ba = rng.normal(0, g["ba"], 3)
		self.sfg, self.sfa = rng.normal(0, g["sfg"], 3), rng.normal(0, g["sfa"], 3)
		self.arw, self.vrw = g["arw"], g["vrw"]
		self.rng = rng

	def measure(self, dth, dv, dt):
		n_g = self.rng.normal(0, self.arw * math.sqrt(dt), 3)
		n_a = self.rng.normal(0, self.vrw * math.sqrt(dt), 3)
		return dth * (1 + self.sfg) + self.bg * dt + n_g, dv * (1 + self.sfa) + self.ba * dt + n_a


def setup_fsw(fsw, a):
	p = fsw.p
	at, CD, LD, lift_b, vel_b = cap.trim_values()
	p.ld = LD
	p.vel_b[:] = list(vel_b)
	p.lift_b[:] = list(lift_b)
	p.sref = cap.S_REF
	p.mass_cap = cap.MASS
	machs = [0.5, 0.8, 1.0, 1.2, 1.5, 2.0, 3.0, 5.0, 10.0, 30.0]
	p.cd_m[:] = machs
	p.cd[:] = [cap.trim_values(mach=m)[1] for m in machs]
	tab = cap.density_table()
	p.log_rho[:] = [math.log(x[1]) for x in tab]
	p.a_snd[:] = [x[2] for x in tab]
	p.cds_drogue = cap.DROGUE["cds"]
	p.cds_main = cap.MAIN["cds"]
	pj, dj = cap.jets()
	pb, db = cap.bus_jets()
	for j, (pos, d) in enumerate(zip(pb + pj, db + dj)):
		p.jet_pos[j][:] = list(pos)
		p.jet_dir[j][:] = list(d)
		p.jet_F[j] = cap.BUS_JET_F if j < 8 else cap.JET_F
	p.tgt_lat, p.tgt_lon, p.tgt_h = math.radians(a.target[0]), math.radians(a.target[1]), a.target[2]
	p.nav_mode = 1 if a.nav == "imu" else 0
	ints = ("guid_on", "nav_mode")
	for kv in a.set:
		k, v = kv.split("=")
		val = float(v)
		if k in ("sigma_init", "sigma_f", "spin_rate", "bank_rate_max"):
			val = math.radians(val)
		setattr(p, k, int(val) if k in ints else val)
	# the main parachute's static pressure: standard pressure at h_main above the target
	f = jsbsim.FGFDMExec(root_dir=ROOT)
	f.set_debug_level(0)
	f.set_aircraft_path("aircraft")
	f.set_engine_path("engine")
	f.load_model("capsule")
	f["ic/h-sl-ft"] = (p.tgt_h + p.h_main) / FT
	f.run_ic()
	p.p_main = f["atmosphere/P-psf"] * PSF


COLS = ["t_s", "mode", "alt_km", "lat_deg", "lon_deg", "v_air_mps", "mach", "gamma_deg", "qbar_kpa", "alpha_t_deg", "bank_deg",
        "bank_cmd_deg", "aero_g", "heat_wcm2", "heat_load_jcm2", "K_rho", "sigma0_deg", "range_err_km", "cross_km", "cross_db_km", "n_rev",
        "pred_lat_deg", "pred_lon_deg", "dist_to_target_km", "nav_pos_err_m", "nav_vel_err_mps", "nav_att_err_deg", "jets_on", "chute_cds_m2",
        "blackout", "att_err_deg", "dv_meas_mps", "roll_rate_dps", "pitch_rate_dps", "yaw_rate_dps"]


def main():
	ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
	ap.add_argument("--out", default="results/entry")
	ap.add_argument("--orbit", default=os.path.join(ROOT, "results", "electron", "final_state.json"), help="launch final state")
	ap.add_argument("--target", default="%.4f,%.4f,%.0f" % TARGET, help="lat,lon[,height m]")
	ap.add_argument("--gamma", type=float, default=-1.6, help="planned entry flight-path angle at 120 km [deg]")
	ap.add_argument("--sigma-ref", type=float, default=60.0, help="bank magnitude the ground plans with [deg]")
	ap.add_argument("--cross-max", type=float, default=25.0, help="accept a pass only if the plan's crossrange is below [km]")
	ap.add_argument("--days", type=float, default=3.0, help="search passes over this many days")
	ap.add_argument("--nav", choices=["truth", "imu"], default="truth")
	ap.add_argument("--imu", choices=list(IMU), default="nav")
	ap.add_argument("--seed", type=int, default=1)
	ap.add_argument("--rho-bias", type=float, default=0.0, help="true density = model x (1 + bias) [fraction]")
	ap.add_argument("--rho-wave", type=float, default=0.0, help="plus a 25 km wavelength ripple of this amplitude")
	ap.add_argument("--wind", type=float, default=0.0, help="steady wind from the west [m/s] (below 30 km)")
	ap.add_argument("--dv-err", type=float, default=0.0, help="deorbit delta-v error (a fraction; the burn cuts off short or long)")
	ap.add_argument("--rec", type=float, default=0.5)
	ap.add_argument("--set", nargs="*", default=[])
	a = ap.parse_args()
	t_ = [float(x) for x in a.target.split(",")]
	a.target = (t_[0], t_[1], t_[2] if len(t_) > 2 else 0.0)
	rng = np.random.default_rng(a.seed)

	fsw = CapsuleSoftware()
	setup_fsw(fsw, a)
	p = fsw.p

	# ---- ground segment ----
	r_l, v_l, epa_l, prop, src = load_orbit(a.orbit)
	orb = Orbit(r_l, v_l, epa_l)
	tgt = ecef_of(p.tgt_lat, p.tgt_lon, p.tgt_h)
	m_stack = cap.MASS + cap.BUS_DRY + prop
	plan = None
	for t_pass, geo_km in orb.passes(tgt, 2 * 3600.0, a.days * 86400.0):
		t_start = t_pass - 4500.0
		r_s, v_s = orb.state(t_start)
		th = epa_l + OMEGA * t_start                     # the entry run's inertial frame = Earth-fixed at its start
		r0, v0 = Rz(-th) @ r_s, Rz(-th) @ v_s
		pl = Planner(fsw, m_stack, prop).plan(r0, v0, 0.0, 4500.0 - 2900.0, a.gamma, math.radians(a.sigma_ref))
		print("pass at launch+%.2f h: geometric crossrange %.0f km, planned crossrange %+.1f / %+.1f km (bank right / left)" % (
			t_pass / 3600, geo_km, pl["cross_both"][0] / 1e3, pl["cross_both"][1] / 1e3))
		if abs(pl["cross"]) < a.cross_max * 1e3:
			plan, start = pl, (t_pass, t_start, r0, v0)
			break
	if plan is None:
		raise SystemExit("no reachable pass in %.1f days" % a.days)
	t_pass, t_start, r0, v0 = start
	p.t_ig, p.dv_cmd, p.u_burn[:] = plan["t_ig"], plan["dv"] * (1 + a.dv_err), list(plan["u"])
	p.sigma_init = plan["sign"] * math.radians(a.sigma_ref)
	print("plan: ignition T+%.1f s, delta-v %.2f m/s (burn %.0f s), entry interface T+%.0f s at %.2f deg, %.0f m/s; bank %s %.0f deg;"
	      " predicted landing %.4f, %.4f (miss %.0f m along, %.0f m across)" % (
		      plan["t_ig"], plan["dv"], Planner(fsw, m_stack, prop).burn_time(plan["dv"]), plan["ei"]["t"], plan["ei"]["gamma"],
		      plan["ei"]["v"], "right" if plan["sign"] > 0 else "left", a.sigma_ref, math.degrees(plan["lat"]), math.degrees(plan["lon"]),
		      plan["miss"], plan["cross"]))

	# ---- plant ----
	vh = v0 / np.linalg.norm(v0)
	zh = -r0 / np.linalg.norm(r0)
	yh = np.cross(zh, vh)
	yh /= np.linalg.norm(yh)
	C0 = np.column_stack([vh, yh, np.cross(vh, yh)])      # nose along the velocity, belly down (LVLH)
	rho_k = lambda h: (1 + a.rho_bias) * (1 + a.rho_wave * math.sin(2 * math.pi * h / 25e3))
	plant = Plant(r0, v0, C0, prop, p.tgt_h, rho_k)
	f = plant.f
	if a.wind:
		f["atmosphere/wind-east-fps"] = a.wind / FT
	jets = Jets(p, rng)
	imu = Imu(a.imu, rng) if a.nav == "imu" else None
	bus_err = (rng.normal(0, BUS_NAV["r"] / math.sqrt(3), 3), rng.normal(0, BUS_NAV["v"] / math.sqrt(3), 3),
	           rng.normal(0, BUS_NAV["att"] / math.sqrt(3), 3))
	s = fsw.s
	rows, mode_log, last_mode = [], [], -1
	stats = {"g": (0.0, 0.0), "q": (0.0, 0.0), "heat": (0.0, 0.0), "Q": 0.0, "blk": [], "ei": None, "chute_g": 0.0}
	acc_th, acc_dv = np.zeros(3), np.zeros(3)
	next_rec, k, c = 0.0, 0, None
	t_land = None
	while True:
		t = f["simulation/sim-time-sec"]
		r, v, C, w = plant.truth()
		fb = plant.specific_force()
		acc_th += w * DT
		acc_dv += fb * DT
		if k % CTRL_EVERY == 0:
			s.t = t
			if a.nav == "imu" and not plant.sep:             # the bus's navigation, handed over at separation
				s.r[:] = (r + bus_err[0]).tolist()
				s.v[:] = (v + bus_err[1]).tolist()
				s.Cbi[:] = (C @ (np.eye(3) + np.array([[0, -bus_err[2][2], bus_err[2][1]], [bus_err[2][2], 0, -bus_err[2][0]],
				                                     [-bus_err[2][1], bus_err[2][0], 0]]))).ravel().tolist()
			else:
				s.r[:], s.v[:], s.Cbi[:] = r.tolist(), v.tolist(), C.ravel().tolist()
			s.w[:] = w.tolist()
			s.fb[:] = fb.tolist()
			if imu:
				dth, dv = imu.measure(acc_th, acc_dv, DT * CTRL_EVERY)
				s.dth[:], s.dv[:] = dth.tolist(), dv.tolist()
				s.w[:] = (dth / (DT * CTRL_EVERY)).tolist()
			acc_th[:], acc_dv[:] = 0.0, 0.0
			s.mass = f["inertia/mass-slugs"] * SLUG
			s.cg_x = f["inertia/cg-x-in"] * 0.0254
			s.inertia[:] = [f["inertia/i%s-slugs_ft2" % x] * SLUGFT2 for x in ("xx", "yy", "zz")]
			s.p_static = f["atmosphere/P-psf"] * PSF * (1 + rng.normal(0, 0.002))
			s.prop = 0.0 if plant.sep else (f["propulsion/tank[0]/contents-lbs"] + f["propulsion/tank[1]/contents-lbs"]) * 0.45359237
			c = fsw.step()
			if c.mode != last_mode:
				mode_log.append((t, MODES[c.mode]))
				last_mode = c.mode
		plant.act(c, jets, k % CTRL_EVERY, t)
		f.run()
		k += 1
		t = f["simulation/sim-time-sec"]
		h = f["position/h-sl-ft"] * FT
		h_agl = f["position/h-agl-ft"] * FT
		Vr = f["velocities/vt-fps"] * FT
		rho = f["atmosphere/rho-slugs_ft3"] * SLUG / FT ** 3 * rho_k(h)
		q = f["aero/qbar-psf"] * PSF * rho_k(h)
		hf = cap.heat_flux(rho, Vr) if plant.sep else 0.0
		stats["Q"] += hf * DT
		g_aero = np.linalg.norm(plant.specific_force()) / G0
		for key, val in (("g", g_aero), ("q", q), ("heat", hf)):
			if val > stats[key][0]:
				stats[key] = (val, t)
		if plant.chute.drogue_t is not None:
			stats["chute_g"] = max(stats["chute_g"], g_aero)
		blk = BLACKOUT["h"][0] < h < BLACKOUT["h"][1] and Vr > BLACKOUT["v"]
		if blk:
			stats["blk"].append(t)
		if stats["ei"] is None and plant.sep and h < 120e3:
			r_, v_ = np.array([f["position/eci-%s-ft" % x] * FT for x in "xyz"]), np.array([f["velocities/eci-%s-fps" % x] * FT for x in "xyz"])
			stats["ei"] = (t, math.degrees(math.asin(np.dot(r_, v_) / (np.linalg.norm(r_) * np.linalg.norm(v_)))), np.linalg.norm(v_))
		if t >= next_rec - 1e-9 or h_agl < 0.5:
			r, v, C, w = plant.truth()
			lat, lon = math.radians(f["position/lat-geod-deg"]), math.radians(f["position/long-gc-deg"])
			ve = v - np.cross([0, 0, OMEGA], r)
			gam = math.degrees(math.asin(np.dot(r, ve) / (np.linalg.norm(r) * np.linalg.norm(ve))))
			uvw = np.array([f["velocities/%s-aero-fps" % x] for x in "uvw"])
			at = math.degrees(math.acos(max(-1, min(1, uvw[0] / max(np.linalg.norm(uvw), 1e-6)))))
			# true bank: the lift direction (body) about the air-relative velocity
			lb = np.array(p.lift_b[:])
			vrel_i = ve
			vhat = vrel_i / np.linalg.norm(vrel_i)
			up = r / np.linalg.norm(r) - np.dot(r / np.linalg.norm(r), vhat) * vhat
			up /= np.linalg.norm(up)
			rt = np.cross(vhat, up)
			li = C @ lb
			li -= np.dot(li, vhat) * vhat
			bank = math.degrees(math.atan2(np.dot(li, rt), np.dot(li, up)))
			dC = np.array(c.nav_Cbi[:]).reshape(3, 3) @ C.T
			rows.append([t, c.mode, h / 1e3, math.degrees(lat), math.degrees(lon), Vr, f["velocities/mach"], gam, q / 1e3, at,
			             bank if plant.sep else float("nan"), math.degrees(c.bank_cmd), g_aero, hf / 1e4, stats["Q"] / 1e4, c.K_rho,
			             math.degrees(c.sigma0), c.range_err / 1e3, c.cross / 1e3, c.cross_db / 1e3, c.n_rev, math.degrees(c.pred_lat),
			             math.degrees(c.pred_lon), gc_dist(lat, lon, p.tgt_lat, p.tgt_lon) / 1e3,
			             np.linalg.norm(np.array(c.nav_r[:]) - r), np.linalg.norm(np.array(c.nav_v[:]) - v),
			             math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(dC) - 1) / 2)))), sum(1 for x in c.jet_on if x > 0),
			             plant.chute.chute_cds(t), int(blk), math.degrees(c.att_err), c.dv_meas] + list(np.degrees(w)))
			next_rec += a.rec
		if h_agl < 0.5 or t > 12000 or not math.isfinite(h):
			t_land = t
			break

	os.makedirs(a.out, exist_ok=True)
	with open(os.path.join(a.out, "trajectory.csv"), "w", newline="") as fh:
		wr = csv.writer(fh)
		wr.writerow(COLS)
		wr.writerows([["%.6g" % x for x in row] for row in rows])
	lat, lon = math.radians(f["position/lat-geod-deg"]), math.radians(f["position/long-gc-deg"])
	miss = gc_dist(lat, lon, p.tgt_lat, p.tgt_lon)
	out = []
	pr = out.append
	pr("orbit: %s; target %.4f, %.4f (%.0f m)" % (src, a.target[0], a.target[1], a.target[2]))
	pr("events: " + ", ".join("%s T+%.1f" % (m_, t_) for t_, m_ in mode_log) + ", LANDED T+%.1f" % t_land)
	pr("deorbit: planned %.2f m/s, measured %.2f m/s; bus propellant left %.2f kg" % (p.dv_cmd, c.dv_meas, getattr(plant, "bus_prop", float("nan"))))
	if stats["ei"]:
		pr("entry interface (120 km): T+%.1f s, flight-path angle %.3f deg (planned %.3f), inertial speed %.0f m/s" % (
			stats["ei"][0], stats["ei"][1], plan["ei"]["gamma"], stats["ei"][2]))
	pr("loads: peak deceleration %.2f g at T+%.0f s; peak dynamic pressure %.1f kPa; peak heat flux %.0f W/cm^2 at T+%.0f s; heat load %.0f J/cm^2 (stagnation point)" % (
		stats["g"][0], stats["g"][1], stats["q"][0] / 1e3, stats["heat"][0] / 1e4, stats["heat"][1], stats["Q"] / 1e4))
	if stats["blk"]:
		pr("blackout (rule of thumb): T+%.0f to T+%.0f s (%.0f s)" % (stats["blk"][0], stats["blk"][-1], stats["blk"][-1] - stats["blk"][0]))
	pr("guidance: %d bank reversals; final density estimate K %.3f (truth %.3f at 40 km)" % (c.n_rev, c.K_rho, rho_k(40e3)))
	pr("parachutes: peak load under the canopies %.1f g" % stats["chute_g"])
	pr("reaction jets: bus %.0f N s in %d pulses (%.3f kg); capsule %.0f N s in %d pulses (%.3f kg)" % (
		jets.impulse["A"], jets.pulses["A"], jets.impulse["A"] / (JET_ISP * G0), jets.impulse["B"], jets.pulses["B"], jets.impulse["B"] / (JET_ISP * G0)))
	if a.nav == "imu":
		r, v, C, w = plant.truth()
		pr("navigation: %s-grade IMU after separation; error at touchdown %.0f m, %.2f m/s" % (
			a.imu, np.linalg.norm(np.array(c.nav_r[:]) - r), np.linalg.norm(np.array(c.nav_v[:]) - v)))
	pr("landing: %.4f, %.4f; miss %.2f km (%.2f km north, %.2f km east)" % (
		math.degrees(lat), math.degrees(lon), miss / 1e3, RE * (lat - p.tgt_lat) / 1e3, RE * math.cos(lat) * (lon - p.tgt_lon) / 1e3))
	print("\n".join(out))
	with open(os.path.join(a.out, "summary.txt"), "w") as fh:
		fh.write("\n".join(out) + "\n")


if __name__ == "__main__":
	main()
