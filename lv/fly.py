#!/usr/bin/env python3
"""Fly the Electron-class launcher: JSBSim (6-DOF plant) + the C flight software (MIL, build/mil/liblv_gnc.so).

  PYTHONPATH=.pylib python3 lv/fly.py [--out results/electron] [--alt 500] [--peri 200] [--incl 97.4] [--set kick_deg=3 ...]

Default: stage 2 inserts into a 200 x 500 km transfer orbit, the kick stage coasts to apogee and circularizes at
500 km (--peri 0: stage 2 straight to the circular orbit, as far as it can reach).

Pad: Mahia LC-1 (New Zealand). The harness turns the flight software's commands into the plant's inputs
(throttles; gimbal angles through an actuator model: lag, rate limit, travel limit; reaction-jet roll moment;
hold-down release; stage-1 and fairing jettison by dropping their point masses) and its state into the sensors
(truth for now: navigation and sensor models come later). Records every 0.5 s (--rec) to CSV (SI) and prints the orbit.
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
from flex import Structure, S_IMU, TANKS, R_TANK  # noqa: E402
from fsw import FlightSoftware, MODES, M, EVENTS, EV_N, JET_NAMES  # noqa: E402

FT, LBF, SLUG, SLUGFT2, PSF = 0.3048, 4.4482216, 14.5939, 1.35582, 47.880259
MU, RE, OMEGA = 3.986004418e14, 6378137.0, 7.292115e-5
PAD = {"lat": -39.2615, "lon": 177.8649, "h_m": 30.0}     # Mahia LC-1 (approx.)
DT = 1.0 / 120.0          # plant step [s]
CTRL_EVERY = 2            # flight software at 60 Hz
GIMBAL = {"tau": 0.04, "rate": math.radians(30.0)}         # actuator: first-order lag [s], rate limit [rad/s]
J2 = 1.08263e-3
DEG, ARCSEC, UG = math.pi / 180.0, math.pi / 180.0 / 3600.0, 9.80665e-6

# IMU grades (1-sigma). nav: ring-laser / fibre-optic navigation grade, as launchers fly; it can find north on the pad by
# gyrocompassing (azimuth error ~ gyro bias / (earth rate x cos latitude)). tactical: a small, cheap unit; too noisy to
# gyrocompass, so the azimuth comes from an optical transfer on the pad.
IMU = {
	"nav": {"bg": 0.01 * DEG / 3600, "arw": 0.003 * DEG / 60, "sfg": 5e-6, "ba": 30 * UG, "vrw": 0.01 / 60, "sfa": 50e-6,
	        "tilt": 30e-6, "az": 0.9e-3},
	"tactical": {"bg": 1.0 * DEG / 3600, "arw": 0.1 * DEG / 60, "sfg": 100e-6, "ba": 300 * UG, "vrw": 0.05 / 60, "sfa": 300e-6,
	             "fd": {"g": [1.5e-4, 6e-4], "a": [0.05, 0.5]},      # FDIR thresholds (short, long window) for this grade
	             "tilt": 300e-6, "az": 1.7e-3},
}
STAR = {"cross": 5 * ARCSEC, "bore": 35 * ARCSEC, "period": 0.2, "latency": 0.1, "sun_excl": 30 * DEG, "limb_excl": 15 * DEG,
        "rate_max": 2 * DEG}
MOUNT_SIG = 20 * ARCSEC      # mounting misalignment left after ground optical alignment, each unit vs the body (1-sigma per axis)
ST_CODES = {None: 0, "fairing": 1, "sun": 2, "earth": 3, "rate": 4}


def grav(r):                     # J2 gravity, inertial (the Earth's axis is z)
	rn = np.linalg.norm(r)
	z2, k, m = r[2] ** 2 / rn ** 2, 1.5 * J2 * (RE / rn) ** 2, -MU / rn ** 3
	return m * r * np.array([1 + k * (1 - 5 * z2), 1 + k * (1 - 5 * z2), 1 + k * (3 - 5 * z2)])


def rotvec(a):                   # rotation matrix of the rotation vector a (active)
	th = np.linalg.norm(a)
	if th < 1e-15:
		return np.eye(3)
	k = a / th
	K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
	return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def C2q(C):                      # rotation matrix (body -> reference) -> quaternion, scalar first
	tr = np.trace(C)
	if tr > 0:
		S = 2 * math.sqrt(tr + 1)
		q = [0.25 * S, (C[2, 1] - C[1, 2]) / S, (C[0, 2] - C[2, 0]) / S, (C[1, 0] - C[0, 1]) / S]
	else:
		i = int(np.argmax(np.diag(C)))
		j, k = (i + 1) % 3, (i + 2) % 3
		S = 2 * math.sqrt(1 + C[i, i] - C[j, j] - C[k, k])
		q = [0.0] * 4
		q[0] = (C[k, j] - C[j, k]) / S
		q[1 + i] = 0.25 * S
		q[1 + j] = (C[j, i] + C[i, j]) / S
		q[1 + k] = (C[k, i] + C[i, k]) / S
	q = np.array(q)
	return q / np.linalg.norm(q) * (1 if q[0] >= 0 else -1)


def frame_j2000(jd_utc):
	"""J2000 -> JSBSim's inertial frame (the Earth-fixed frame frozen at T0): precession (IAU 1976), the main nutation
	term, apparent sidereal time. The truth side always includes nutation; the flight software may leave it out."""
	def R1(a): c, s_ = math.cos(a), math.sin(a); return np.array([[1, 0, 0], [0, c, s_], [0, -s_, c]])
	def R2(a): c, s_ = math.cos(a), math.sin(a); return np.array([[c, 0, -s_], [0, 1, 0], [s_, 0, c]])
	def R3(a): c, s_ = math.cos(a), math.sin(a); return np.array([[c, s_, 0], [-s_, c, 0], [0, 0, 1]])
	d = jd_utc - 2451545.0
	T = (d + 69.184 / 86400) / 36525
	zeta, z, th = [(c1 * T + c2 * T ** 2 + c3 * T ** 3) * ARCSEC for c1, c2, c3 in
	               ((2306.2181, 0.30188, 0.017998), (2306.2181, 1.09468, 0.018203), (2004.3109, -0.42665, -0.041833))]
	eps0 = math.radians(23.439291 - 0.0130042 * T)
	om = math.radians(125.04452 - 1934.136261 * T)
	dpsi, deps = -17.20 * math.sin(om) * ARCSEC, 9.20 * math.cos(om) * ARCSEC
	P = R3(-z) @ R2(th) @ R3(-zeta)
	N = R1(-(eps0 + deps)) @ R3(-dpsi) @ R1(eps0)
	gast = math.radians((280.46061837 + 360.98564736629 * d) % 360.0) + dpsi * math.cos(eps0 + deps)
	return R3(gast) @ N @ P


def sun_j2000(jd_utc):           # low-precision almanac (0.01 deg)
	n = jd_utc - 2451545.0
	L, g = math.radians(280.460 + 0.9856474 * n), math.radians(357.528 + 0.9856003 * n)
	lam, eps = L + math.radians(1.915) * math.sin(g) + math.radians(0.020) * math.sin(2 * g), math.radians(23.439 - 4e-7 * n)
	return np.array([math.cos(lam), math.cos(eps) * math.sin(lam), math.sin(eps) * math.sin(lam)])


def jd_of(utc):
	import datetime
	t = datetime.datetime.strptime(utc, "%Y-%m-%dT%H:%M:%SZ")
	return 2451545.0 + (t - datetime.datetime(2000, 1, 1, 12)).total_seconds() / 86400.0


FAULTS = {
	# IMU: kind -> (what it does, unit of the value)
	"dead": "IMU or tracker: stops (IMU: status invalid; tracker: no messages)",
	"stuck": "IMU: repeats its last message for ever, status valid",
	"zero": "IMU: outputs zero pulses, status valid",
	"bias_g": "IMU: gyro bias step on all axes [deg/h]",
	"bias_a": "IMU: accelerometer bias step on all axes [mg]",
	"drift_g": "IMU: gyro bias ramp on all axes [deg/h per s]",
	"noise": "IMU: noise multiplied [x]",
	"stale": "tracker: repeats its last message (same time tag)",
	"bad": "tracker: attitude off by a fixed rotation [deg] (a corrupted catalogue or a bad match)",
	"tag": "tracker: time tag late by [s] (a clock fault)",
	"open": "reaction jet (jetA1..A8 on stage 2, jetB1..B8 on the kick stage): valve stuck open",
	"closed": "reaction jet: valve failed closed (no thrust when commanded)",
}


def parse_fault(spec):
	"""unit:kind@t[=value], e.g. imu1:bias_g@200=50, st0:bad@600=0.2"""
	unit, rest = spec.split(":", 1)
	kind, rest = rest.split("@", 1)
	t, val = (rest.split("=", 1) + [None])[:2]
	if kind not in FAULTS or not (unit.startswith("imu") or unit.startswith("st") or unit[3:] in JET_NAMES):
		raise SystemExit("bad --fault %r: unit imuN, stN or jetA1..jetB8, kinds %s" % (spec, ", ".join(FAULTS)))
	return unit, kind, float(t), float(val) if val is not None else 1.0


JET_ISP = {"A": 70.0, "B": 220.0}      # cold nitrogen on stage 2, hydrazine on the kick stage (assumed) [s]
JET_SPREAD = 0.03                     # thrust of each jet vs its nominal, 1 sigma, drawn once


class Jets:
	"""The reaction jets as hardware: each jet's actual thrust (nominal plus a fixed spread), its valve (on for the
	commanded time at the start of each frame), the latch valve of its pod (commanded by the flight software), the
	stage it belongs to (set A leaves with stage 2), and injected valve faults (stuck open, failed closed). The
	impulse of each plant step is exact: a pulse shorter than the step is applied as its average force."""

	def __init__(self, p, rng, faults=()):
		self.F = np.array(p.jet_F[:]) * (1.0 + rng.normal(0, JET_SPREAD, len(JET_NAMES)))
		self.faults = {}
		for unit, kind, t, _ in faults:
			self.faults[JET_NAMES.index(unit[3:])] = (kind, t)
		self.impulse = {"A": 0.0, "B": 0.0}
		self.pulses = {"A": 0, "B": 0}
		self.was_on = np.zeros(len(JET_NAMES), bool)

	def magnitudes(self, c, t, sub, dt, stage2_on):
		"""force of each jet over this plant step [N]"""
		out = np.zeros(len(JET_NAMES))
		for j in range(len(JET_NAMES)):
			s = JET_NAMES[j][0]
			if (s == "A" and not stage2_on) or (c.jet_latch >> (j // 2) & 1):
				continue
			frac = min(max(c.jet_on[j] - sub * dt, 0.0), dt) / dt
			kind, t0 = self.faults.get(j, (None, 0.0))
			if kind and t >= t0:
				frac = 1.0 if kind == "open" else 0.0
			out[j] = self.F[j] * frac
			self.impulse[s] += out[j] * dt
			on = frac > 0.0
			if on and not self.was_on[j]:
				self.pulses[s] += 1
			self.was_on[j] = on
		return out


class Imu:
	"""One IMU: angle and velocity pulses in its own case frame, one message per flight-software frame. The true body
	increments (from the Devices) are turned into the case frame through the TRUE mounting (nominal plus an unknown
	misalignment), given this unit's errors (biases and scale factors drawn once, white noise every frame), and
	quantized into pulses; the fraction of a pulse carries over, as in a real pulse counter."""

	def __init__(self, e, rng, C_bc, lsb):
		self.e, self.rng, self.lsb = e, rng, lsb
		self.bg, self.ba = rng.normal(0, e["bg"], 3), rng.normal(0, e["ba"], 3)
		self.sfg, self.sfa = rng.normal(0, e["sfg"], 3), rng.normal(0, e["sfa"], 3)
		self.C_bc = C_bc @ rotvec(rng.normal(0, MOUNT_SIG, 3))     # true case -> body
		self.res_th, self.res_dv = np.zeros(3), np.zeros(3)
		self.faults, self.last = [], (np.zeros(3, int), np.zeros(3, int))

	def message(self, t, dt, dth, dv):
		"""(angle counts, velocity counts, status)"""
		e, rng = self.e, self.rng
		f = {k: (t0, v) for k, t0, v in self.faults if t >= t0}
		if "dead" in f:
			return np.zeros(3, int), np.zeros(3, int), 0
		if "stuck" in f:
			return self.last[0], self.last[1], 1
		th_c, dv_c = self.C_bc.T @ dth, self.C_bc.T @ dv
		if dt > 0:
			kn = f["noise"][1] if "noise" in f else 1.0
			bg = self.bg + (f["bias_g"][1] * DEG / 3600 if "bias_g" in f else 0.0) \
			     + (f["drift_g"][1] * DEG / 3600 * (t - f["drift_g"][0]) if "drift_g" in f else 0.0)
			ba = self.ba + (f["bias_a"][1] * 1e-3 * 9.80665 if "bias_a" in f else 0.0)
			th_c = (1 + self.sfg) * th_c + bg * dt + kn * rng.normal(0, e["arw"] * math.sqrt(dt), 3)
			dv_c = (1 + self.sfa) * dv_c + ba * dt + kn * rng.normal(0, e["vrw"] * math.sqrt(dt), 3)
		if "zero" in f:
			th_c, dv_c = 0 * th_c, 0 * dv_c
		a_th, a_dv = self.res_th + th_c, self.res_dv + dv_c
		n_th, n_dv = np.round(a_th / self.lsb[0]), np.round(a_dv / self.lsb[1])
		self.res_th, self.res_dv = a_th - n_th * self.lsb[0], a_dv - n_dv * self.lsb[1]
		self.last = (n_th.astype(int), n_dv.astype(int))
		return self.last[0], self.last[1], 1


class Tracker:
	"""One star tracker: every STAR period, the attitude of its own frame relative to J2000, time-tagged at the
	exposure (STAR latency before delivery), or a status code saying why there is none (fairing on, Sun or Earth in
	the field of view, rates too high to track)."""

	def __init__(self, rng, C_bt, W, sun, phase):
		self.rng, self.W, self.sun = rng, W, sun
		self.C_bt = C_bt @ rotvec(rng.normal(0, MOUNT_SIG, 3))     # true tracker -> body
		self.t_st = -1e9 + phase
		self.phase = phase
		self.why = {}
		self.faults, self.last = [], (0, 0.0, None)

	def message(self, t, hist):
		"""(new message, status, time tag, quaternion tracker -> J2000)"""
		f = {k: (t0, v) for k, t0, v in self.faults if t >= t0}
		if t - self.t_st < STAR["period"] - 1e-9:
			return 0, 0, 0.0, None
		self.t_st = t
		if "dead" in f:
			return 0, 0, 0.0, None
		if "stale" in f and self.last[2] is not None:
			return (1,) + self.last
		te = t - STAR["latency"]
		h = min(hist, key=lambda x: abs(x[0] - te))
		if abs(h[0] - te) > 0.01:
			return 0, 0, 0.0, None
		_, C, w, r, fairing_off = h
		bs_i = C @ self.C_bt[:, 2]
		rn = np.linalg.norm(r)
		reason = None
		if not fairing_off:
			reason = "fairing"
		elif math.acos(np.clip(bs_i @ self.sun, -1, 1)) < STAR["sun_excl"]:
			reason = "sun"
		elif math.acos(np.clip(bs_i @ (-r / rn), -1, 1)) < math.asin(min(1.0, RE / rn)) + STAR["limb_excl"]:
			reason = "earth"
		elif np.linalg.norm(w) > STAR["rate_max"]:
			reason = "rate"
		self.why[reason] = self.why.get(reason, 0) + 1
		tag = h[0] + (f["tag"][1] if "tag" in f else 0.0)
		if reason:
			return 1, ST_CODES[reason], tag, None
		nu = self.rng.normal(0, 1, 3) * np.array([STAR["cross"], STAR["cross"], STAR["bore"]])   # tracker axes
		if "bad" in f:
			nu = nu + np.array([1.0, 0.6, 0.0]) / math.hypot(1.0, 0.6) * f["bad"][1] * DEG
		C_it = C @ self.C_bt @ rotvec(nu)                            # measured tracker -> inertial
		self.last = (0, tag, C2q(self.W.T @ C_it))
		return (1,) + self.last


class Devices:
	"""The avionics units as the flight computer sees them: n_imu IMUs and n_st star trackers, each with its own
	errors and mounting. The true increments come from the motion itself (the inertial velocity change minus gravity
	is what an accelerometer senses; JSBSim's force sum leaves out the hold-down reaction on the pad); all IMUs sit
	on one plate near the centre of mass (no lever arm between them). Faults are scheduled per unit (--fault)."""

	def __init__(self, p, grade, rng, utc, faults=()):
		e = IMU[grade]
		jd = jd_of(utc)
		self.W = frame_j2000(jd)                                     # J2000 -> inertial (truth)
		self.sun = self.W @ sun_j2000(jd)
		lsb = (p.imu_lsb_th, p.imu_lsb_dv)
		self.imus = [Imu(e, rng, np.array(p.C_bc[k][:]).reshape(3, 3), lsb) for k in range(p.n_imu)]
		self.sts = [Tracker(rng, np.array(p.C_bt[k][:]).reshape(3, 3), self.W, self.sun, 0.1 * k) for k in range(p.n_st)]
		for unit, kind, t, val in faults:
			lst = self.imus if unit.startswith("imu") else self.sts
			k = int(unit[3:] if unit.startswith("imu") else unit[2:])
			if k >= len(lst):
				raise SystemExit("--fault %s: no such unit" % unit)
			lst[k].faults.append((kind, t, val))
		self.dth, self.dv, self.prev = np.zeros(3), np.zeros(3), None
		self.hist = []                                               # (t, C_bi, w, r, fairing_off) per frame
		self.flex_prev = None

	def plant_step(self, r, v, C, w, struct=None):
		"""after each plant step: the true body increments (trapezoid on the rates, gravity at mid-step), plus the
		structure's flex at the IMU station (rotation and lateral velocity increments) when bending is modelled"""
		if self.prev is not None:
			r0, v0, C0, w0 = self.prev
			self.dth += 0.5 * (w0 + w) * DT
			self.dv += 0.5 * (C0 + C).T @ ((v - v0) - grav(0.5 * (r0 + r)) * DT)
		if struct is not None and struct.bend_on and struct.phi is not None:
			ang = struct.angle()
			ph, _ = struct.phi_at(S_IMU)
			vel = np.array([0.0, ph @ struct.qd[1], ph @ struct.qd[0]])
			if self.flex_prev is not None:
				self.dth += ang - self.flex_prev[0]
				self.dv += vel - self.flex_prev[1]
			self.flex_prev = (ang, vel)
		self.prev = (r, v, C, w)

	def frame(self, s, t, dt, C, w, r, fairing_off):
		"""fill the flight computer's input messages for this frame"""
		for k, u in enumerate(self.imus):
			th, dv, ok = u.message(t, dt, self.dth, self.dv)
			s.imu_cnt_th[k][:], s.imu_cnt_dv[k][:], s.imu_status[k] = th.tolist(), dv.tolist(), ok
		self.dth[:], self.dv[:] = 0.0, 0.0
		self.hist.append((t, C, w, r, fairing_off))
		if len(self.hist) > 120:
			self.hist.pop(0)
		for k, u in enumerate(self.sts):
			new, code, tt, q = u.message(t, self.hist)
			s.st_new[k], s.st_status[k], s.st_t[k] = new, code, tt
			if q is not None:
				s.st_q[k][:] = q.tolist()


def Rz(a):
	c, s = math.cos(a), math.sin(a)
	return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def body_to_ned(phi, th, psi):
	cf, sf, ct, st, cp, sp = math.cos(phi), math.sin(phi), math.cos(th), math.sin(th), math.cos(psi), math.sin(psi)
	return np.array([[ct * cp, ct * sp, -st],
	                 [sf * st * cp - cf * sp, sf * st * sp + cf * cp, sf * ct],
	                 [cf * st * cp + sf * sp, cf * st * sp - sf * cp, cf * ct]]).T


def ned_to_ecef(lat, lon):          # geodetic latitude (JSBSim's local frame; checked against its velocities)
	sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
	return np.array([[-sl * co, -so, -cl * co], [-sl * so, co, -cl * so], [cl, 0.0, -sl]])


def elements(r, v):
	"""(perigee alt km, apogee alt km, inclination deg, eccentricity) of an inertial state."""
	rn, vn = np.linalg.norm(r), np.linalg.norm(v)
	h = np.cross(r, v)
	energy = vn * vn / 2.0 - MU / rn
	if energy >= 0:
		return float("nan"), float("inf"), math.degrees(math.acos(h[2] / np.linalg.norm(h))), float("inf")
	a = -MU / (2.0 * energy)
	e = math.sqrt(max(0.0, 1.0 - np.dot(h, h) / (MU * a)))
	return (a * (1 - e) - RE) / 1e3, (a * (1 + e) - RE) / 1e3, math.degrees(math.acos(h[2] / np.linalg.norm(h))), e


def nav_errors(c, plant):
	"""navigation error (estimate vs truth): position [m], velocity [m/s], attitude [deg]"""
	r, v, C, _ = plant.truth()
	dC = np.array(c.nav_Cbi[:]).reshape(3, 3) @ C.T
	ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(dC) - 1) / 2))))
	return np.linalg.norm(np.array(c.nav_r[:]) - r), np.linalg.norm(np.array(c.nav_v[:]) - v), ang


class Plant:
	def __init__(self, payload_kg=None):
		self.f = f = jsbsim.FGFDMExec(root_dir=ROOT)
		f.set_debug_level(0)
		f.set_aircraft_path("aircraft")
		f.set_engine_path("engine")
		f.set_systems_path("systems")
		if not f.load_model("electron"):
			raise SystemExit("could not load aircraft/electron")
		f.set_dt(DT)
		if payload_kg is not None:
			f["inertia/pointmass-weight-lbs[0]"] = payload_kg / 0.45359237
		# the initial altitude is the CG's: put the pad contacts (stage-1 base, x 18 m) 3 cm above the pad
		h_cg = 18.0 - f["inertia/cg-x-in"] * 0.0254 + 0.03
		for k, v in {"ic/lat-geod-deg": PAD["lat"], "ic/long-gc-deg": PAD["lon"], "ic/terrain-elevation-ft": PAD["h_m"] / FT,
		             "ic/h-agl-ft": h_cg / FT, "ic/theta-deg": 89.95, "ic/psi-true-deg": 190.0, "ic/phi-deg": 0.0,
		             "ic/u-fps": 0.0, "ic/v-fps": 0.0, "ic/w-fps": 0.0}.items():
			f[k] = v
		f.run_ic()
		f["forces/hold-down"] = 1
		self.gim = np.zeros((2, 2))      # actuator positions [rad]
		self.sep2 = False
		self.fairing_off = False
		self.struct = None

	def struct_step(self, dt):
		"""advance slosh and bending (lv/flex.py) and apply the slosh forces to the rigid body"""
		st = self.struct
		if st is None:
			return
		f = self.f
		stage = 1 if f["inertia/pointmass-weight-lbs[3]"] > 0 else (2 if not self.sep2 else 3)
		m = f["inertia/mass-slugs"] * SLUG
		fb = np.array([f["forces/fb%s-total-lbs" % a] * LBF / m for a in "xyz"])
		wdot = np.array([f["accelerations/%sdot-rad_sec2" % a] for a in "pqr"])
		w = np.array([f["velocities/%s-rad_sec" % a] for a in "pqr"])
		lat = {}
		for i, s_g in ((0, 18.0), (1, 5.8)):
			T = f["propulsion/engine[%d]/thrust-lbs" % i] * LBF
			if T > 1.0:
				pa, ya = f["propulsion/engine[%d]/pitch-angle-rad" % i], f["propulsion/engine[%d]/yaw-angle-rad" % i]
				lat[s_g] = (T * math.sin(ya), -T * math.sin(pa))
		I = [f["inertia/i%s-slugs_ft2" % a] * SLUGFT2 for a in ("xx", "yy", "zz")]
		st.step(f, f["simulation/sim-time-sec"], dt, stage, f["inertia/cg-x-in"] * 0.0254, fb, wdot, w, lat, m, I)
		for k in TANKS:
			for j, ax in enumerate("yz"):
				f["external_reactions/slosh_%s_%s/magnitude" % (k, ax)] = st.F_slosh[k][j] / LBF
				if st.sm[k] > 0:
					f["external_reactions/slosh_%s_%s/location-x-in" % (k, ax)] = st.ss[k] / 0.0254

	def truth(self):
		"""inertial position, velocity, attitude (body -> inertial) and inertial body rates"""
		f = self.f
		lat, lon = math.radians(f["position/lat-geod-deg"]), math.radians(f["position/long-gc-deg"])
		C = Rz(f["position/epa-rad"]) @ ned_to_ecef(lat, lon) @ body_to_ned(f["attitude/phi-rad"], f["attitude/theta-rad"], f["attitude/psi-rad"])
		r = np.array([f["position/eci-%s-ft" % a] * FT for a in "xyz"])
		v = np.array([f["velocities/eci-%s-fps" % a] * FT for a in "xyz"])
		w = np.array([f["velocities/%si-rad_sec" % a] for a in "pqr"])
		return r, v, C, w

	def sense(self, s):
		f = self.f
		lat, lon = math.radians(f["position/lat-geod-deg"]), math.radians(f["position/long-gc-deg"])
		Ce = Rz(f["position/epa-rad"])
		Cbi = Ce @ ned_to_ecef(lat, lon) @ body_to_ned(f["attitude/phi-rad"], f["attitude/theta-rad"], f["attitude/psi-rad"])
		m = f["inertia/mass-slugs"] * SLUG
		s.t = f["simulation/sim-time-sec"]
		s.r[:] = [f["position/eci-%s-ft" % a] * FT for a in "xyz"]
		s.v[:] = [f["velocities/eci-%s-fps" % a] * FT for a in "xyz"]
		s.Cbi[:] = Cbi.ravel().tolist()
		s.w[:] = [f["velocities/%s-rad_sec" % a] for a in "pqr"]
		fl_rate, fl_acc = self.struct.sensor() if self.struct else (np.zeros(3), np.zeros(3))
		s.w[:] = (np.array(s.w[:]) + fl_rate).tolist()
		s.vab[:] = [f["velocities/%s-aero-fps" % a] * FT for a in "uvw"]
		s.fb[:] = (np.array([f["forces/fb%s-total-lbs" % a] * LBF / m for a in "xyz"]) + fl_acc).tolist()
		s.qbar = f["aero/qbar-psf"] * PSF
		s.alt = f["position/h-sl-ft"] * FT
		s.mass = m
		s.cg_x = f["inertia/cg-x-in"] * 0.0254
		s.inertia[:] = [f["inertia/i%s-slugs_ft2" % a] * SLUGFT2 for a in ("xx", "yy", "zz")]
		s.thrust[:] = [f["propulsion/engine[%d]/thrust-lbs" % i] * LBF for i in (0, 1, 2)]
		s.lat0 = math.atan2(s.r[2], math.hypot(s.r[0], s.r[1]))
		s.prop[:] = [(f["propulsion/tank[%d]/contents-lbs" % i] + f["propulsion/tank[%d]/contents-lbs" % (i + 1)]) * 0.45359237 for i in (0, 2, 4)]

	def act(self, c, gimbal_max, dt, sub=0, jets=None):
		f = self.f
		if jets is not None:
			for j, F in enumerate(jets.magnitudes(c, f["simulation/sim-time-sec"], sub, dt, not self.sep2)):
				f["external_reactions/jet_%s/magnitude" % JET_NAMES[j]] = F / LBF
		f["fcs/throttle-cmd-norm[2]"] = c.throttle[2]
		for i in (0, 1):
			f["fcs/throttle-cmd-norm[%d]" % i] = c.throttle[i]
			for j, ax in ((0, "pitch"), (1, "yaw")):
				cmd = max(-gimbal_max, min(gimbal_max, c.gimbal[i][j]))
				rate = max(-GIMBAL["rate"], min(GIMBAL["rate"], (cmd - self.gim[i, j]) / GIMBAL["tau"]))
				self.gim[i, j] = max(-gimbal_max, min(gimbal_max, self.gim[i, j] + rate * dt))
				tilt = self.struct.engine_tilt(i)[j] if self.struct else 0.0      # the mount bends with the stage
				f["propulsion/engine[%d]/%s-angle-rad" % (i, ax)] = self.gim[i, j] + tilt
		for k, ax in enumerate(("roll", "pitch", "yaw")):
			f["external_reactions/rcs_%s/magnitude-lbsft" % ax] = c.rcs[k] / (LBF * FT)
		if c.release:
			f["forces/hold-down"] = 0
		if c.sep1:
			f["inertia/pointmass-weight-lbs[3]"] = 0.0
		if c.fairing:
			self.fairing_off = True
			f["inertia/pointmass-weight-lbs[1]"] = 0.0
		if c.sep2 and not self.sep2:              # stage 2 leaves with its leftover propellant
			self.sep2 = True
			self.prop2_sep = (f["propulsion/tank[2]/contents-lbs"] + f["propulsion/tank[3]/contents-lbs"]) * 0.45359237
			f["inertia/pointmass-weight-lbs[2]"] = 0.0
			for i in (2, 3):
				f["propulsion/tank[%d]/contents-lbs" % i] = 0.0


COLS = ["t_s", "mode", "alt_km", "downrange_km", "v_inertial_mps", "v_air_mps", "mach", "qbar_kpa", "alpha_deg", "beta_deg",
        "theta_deg", "att_err_deg", "gimbal_pitch_deg", "gimbal_yaw_deg", "rcs_roll_nm", "rcs_pitch_nm", "rcs_yaw_nm", "roll_rate_dps", "mass_kg",
        "thrust_kn", "accel_g", "tgo_s", "vn_mps", "perigee_km", "apogee_km", "incl_deg", "r_alt_km", "sma_alt_km", "throttle", "blend", "peg_limited",
        "nav_pos_err_m", "nav_vel_err_mps", "nav_att_err_deg", "nav_sig_pos_m", "nav_sig_vel_mps", "nav_sig_att_deg", "st_status", "nav_fixes", "imu_ok", "st_ok", "imu_used", "jets_on", "jet_ok", "jet_latch",
        "bend_f1_hz", "bend_nose_mm", "flex_rate_dps", "slosh_o1_mm", "slosh_f1_mm", "slosh_o2_mm", "slosh_f2_mm", "lat_deg", "lon_deg"]


def struct_cols(st):
	if st is None:
		return [0.0] * 7
	fr, _ = st.sensor()
	f1 = st.w[0] / (2 * math.pi) if st.bend_on and len(st.w) and st.phi is not None else 0.0
	return [f1, st.nose_deflection() * 1e3, math.degrees(math.hypot(fr[1], fr[2]))] + \
	       [float(np.hypot(*st.sx[k])) * 1e3 for k in ("o1", "f1", "o2", "f2")]


def main():
	ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
	ap.add_argument("--out", default="results/electron")
	ap.add_argument("--alt", type=float, default=500.0, help="target circular orbit altitude [km]")
	ap.add_argument("--peri", type=float, default=200.0, help="transfer-orbit perigee [km] for the kick stage (0: no kick stage)")
	ap.add_argument("--incl", type=float, default=97.4, help="target inclination [deg]")
	ap.add_argument("--tmax", type=float, default=12000.0)
	ap.add_argument("--payload", type=float, default=None, help="payload mass [kg] (default: the model's 150 kg)")
	ap.add_argument("--rec", type=float, default=0.5, help="CSV record interval [s]")
	ap.add_argument("--replay", action="store_true", help="also write replay.npz: position, attitude and stages at 30 Hz for "
	                                                      "3D viewers (lv/replay.py, lv/fg_replay.py; README chapter 20)")
	ap.add_argument("--struct", choices=("rigid", "slosh", "bending", "both"), default="rigid",
	                help="structural dynamics added to the rigid vehicle (lv/flex.py, README 4.12)")
	ap.add_argument("--EI", type=float, default=1.4e8, help="bending stiffness of the stack [N m2]")
	ap.add_argument("--bend-zeta", type=float, default=0.01, help="structural damping of the bending modes")
	ap.add_argument("--slosh-zeta", type=float, default=0.005, help="slosh damping (bare wall ~0.005, baffles 0.02-0.05)")
	ap.add_argument("--coast", type=float, default=60.0, help="keep flying this long after cutoff [s] (5700: one orbit at 500 km)")
	ap.add_argument("--set", nargs="*", default=[], help="flight software parameters, name=value")
	ap.add_argument("--nav", choices=("truth", "inertial", "stellar"), default="truth",
	                help="navigation: simulator truth; IMU only; IMU with star-tracker updates")
	ap.add_argument("--imu", choices=sorted(IMU), default="nav", help="IMU grade (sets the unit's errors and the filter's model of them)")
	ap.add_argument("--seed", type=int, default=1, help="random draw of the unit errors, alignment and noise")
	ap.add_argument("--utc", default="2027-03-20T22:00:00Z", help="launch time (sets the Sun and the J2000 frame)")
	ap.add_argument("--fault", action="append", default=[], metavar="UNIT:KIND@T[=VALUE]",
	                help="inject a fault, e.g. imu1:bias_g@200=50 or st0:bad@600=0.2 (units imu0..2, st0..1); kinds: "
	                + "; ".join("%s = %s" % kv for kv in FAULTS.items()))
	ap.add_argument("--imus", type=int, default=3, help="IMUs fitted (1-3)")
	ap.add_argument("--trackers", type=int, default=2, help="star trackers fitted (0-2)")
	a = ap.parse_args()
	over = {"target_alt": a.alt * 1e3, "insert_peri": a.peri * 1e3, "target_incl": a.incl}
	for kv in a.set:
		k, v = kv.split("=", 1)
		over[k] = float(v)
	dev = None
	if a.nav != "truth":
		e = IMU[a.imu]
		over.update({"nav_mode": 1 if a.nav == "inertial" else 2, "jd0": jd_of(a.utc),
		             "nav_sig_tilt0": e["tilt"], "nav_sig_az0": e["az"], "nav_sig_bg0": e["bg"], "nav_sig_ba0": e["ba"],
		             "nav_arw": e["arw"], "nav_vrw": e["vrw"], "n_imu": a.imus, "n_st": a.trackers})
	ints = ("nav_mode", "nav_nutation", "southward", "st_rej_max", "nav_coast", "n_imu", "n_st", "fd_persist", "fd_stuck_n", "rcs_ideal", "fd_jet", "fd_jet_win", "fd_jet_persist", "bend_filt")
	fsw = FlightSoftware(**{k: (int(v) if k in ints else v) for k, v in over.items()})
	if a.nav != "truth" and "fd" in IMU[a.imu]:                     # FDIR thresholds for this IMU grade
		fd = IMU[a.imu]["fd"]
		fsw.p.fd_thr_g[:], fsw.p.fd_thr_a[:] = fd["g"], fd["a"]
	plant = Plant(a.payload)
	if a.replay:
		import replay
		plant.f = replay.Recorder(plant.f, "launcher")
	if a.struct != "rigid":
		plant.struct = Structure(bending=a.struct in ("bending", "both"), slosh=a.struct in ("slosh", "both"),
		                         EI=a.EI, zeta_s=a.slosh_zeta, zeta_b=a.bend_zeta)
	plant.sense(fsw.s)
	faults = [parse_fault(x) for x in a.fault]
	jets = Jets(fsw.p, np.random.default_rng(a.seed + 1000), [x for x in faults if x[0].startswith("jet")])
	if a.nav != "truth":
		rng = np.random.default_rng(a.seed)
		dev = Devices(fsw.p, a.imu, rng, a.utc, [x for x in faults if not x[0].startswith("jet")])
		r_, v_, C_, w_ = plant.truth()
		dev.plant_step(r_, v_, C_, w_)
		# pad alignment: levelling leaves a small tilt, gyrocompassing (or an optical transfer) an azimuth error
		up = r_ / np.linalg.norm(r_)
		e1 = np.cross([0.0, 0.0, 1.0], up)
		e1 /= np.linalg.norm(e1)
		e2 = np.cross(up, e1)
		phi0 = IMU[a.imu]["tilt"] * (rng.normal() * e1 + rng.normal() * e2) + IMU[a.imu]["az"] * rng.normal() * up
		fsw.s.Cbi_align[:] = (rotvec(-phi0) @ C_).ravel().tolist()
	fsw.init()
	t_frame = fsw.s.t
	nav_at = {}
	r0 = np.array(fsw.s.r)
	rows, events, step, next_rec, last_mode, t_cut, transfer = [], [], 0, 0.0, -1, None, None
	stats = {"qmax": (0.0, 0.0), "alpha_q": 0.0, "gimbal": 0.0, "att": 0.0, "g": (0.0, 0.0), "att2": (0.0, 0.0), "limited": False, "thr": (1.0, 0.0)}
	t_peg = None
	c = fsw.c
	n_ev, fdir_log = 0, []
	while True:
		f = plant.f
		if step % CTRL_EVERY == 0:
			plant.sense(fsw.s)
			if dev:
				r_, v_, C_, w_ = plant.truth()
				dev.frame(fsw.s, fsw.s.t, fsw.s.t - t_frame, C_, w_, r_, plant.fairing_off)
				t_frame = fsw.s.t
			c = fsw.step()
			if c.n_ev > n_ev:
				for k in range(n_ev, c.n_ev):
					ev = c.ev[k % EV_N]
					fdir_log.append((ev.t, EVENTS.get(ev.code, str(ev.code)), ev.unit, ev.val))
				n_ev = c.n_ev
			if c.mode != last_mode:
				events.append((fsw.s.t, MODES[c.mode]))
				last_mode = c.mode
				if c.mode == M["ORBIT"]:
					t_cut = fsw.s.t
				if c.mode == M["PEG"]:
					t_peg = fsw.s.t
				if c.mode == M["SEP2"]:
					transfer = elements(np.array(fsw.s.r), np.array(fsw.s.v))
				if dev and c.mode in (M["STAGING"], M["SEP2"], M["CIRC"], M["ORBIT"]):
					nav_at[MODES[c.mode]] = nav_errors(c, plant)
		plant.struct_step(DT)
		plant.act(c, fsw.p.gimbal_max, DT, step % CTRL_EVERY, jets)
		f.run()
		step += 1
		if dev:
			dev.plant_step(*plant.truth(), struct=plant.struct)
		if plant.struct:
			st_ = plant.struct
			fr_, _ = st_.sensor()
			stats["nose"] = max(stats.get("nose", 0.0), st_.nose_deflection())
			stats["flexrate"] = max(stats.get("flexrate", 0.0), abs(fr_[1]), abs(fr_[2]))
			for k_ in TANKS:
				stats["sl_" + k_] = max(stats.get("sl_" + k_, 0.0), float(np.hypot(*st_.sx[k_])))
		t = f["simulation/sim-time-sec"]
		alt = f["position/h-sl-ft"] * FT
		qbar = f["aero/qbar-psf"] * PSF
		if t > 20.0 and alt < 0.0:
			events.append((t, "IMPACT"))
			break
		if qbar > stats["qmax"][0]:
			stats["qmax"] = (qbar, t)
		if qbar > 5e3:
			stats["alpha_q"] = max(stats["alpha_q"], abs(f["aero/alpha-deg"]) * qbar / 1e3)
		stats["gimbal"] = max(stats["gimbal"], math.degrees(np.abs(plant.gim).max()))
		if c.mode in (M["GRAVITY_TURN"], M["PEG"], M["CIRC"]):
			stats["att"] = max(stats["att"], c.att_err_deg)
		if t_peg is not None and t - t_peg < 20.0:
			if c.att_err_deg > stats["att2"][0]:
				stats["att2"] = (c.att_err_deg, t)
		if c.mode == M["PEG"]:
			stats["limited"] = bool(c.peg_limited)       # as it stands at cutoff
		m_now = f["inertia/mass-slugs"] * SLUG
		g_now = math.sqrt(sum((f["forces/fb%s-total-lbs" % k] * LBF / m_now) ** 2 for k in "xyz")) / 9.80665
		if g_now > stats["g"][0] and c.mode != M["PAD"]:
			stats["g"] = (g_now, t)
		thr = c.throttle[1] if c.mode >= M["PEG"] else c.throttle[0]
		if c.mode in (M["VERTICAL"], M["KICK"], M["GRAVITY_TURN"], M["PEG"]) and thr < stats["thr"][0]:
			stats["thr"] = (thr, t)
		if t + 1e-9 >= next_rec:
			r = np.array([f["position/eci-%s-ft" % k] * FT for k in "xyz"])
			v = np.array([f["velocities/eci-%s-fps" % k] * FT for k in "xyz"])
			pe, apo, inc, _ = elements(r, v)
			eng = 1 if c.mode >= M["PEG"] else 0
			dr = RE * math.acos(max(-1.0, min(1.0, np.dot(r, r0) / (np.linalg.norm(r) * np.linalg.norm(r0))))) / 1e3
			m = f["inertia/mass-slugs"] * SLUG
			rows.append([t, c.mode, alt / 1e3, dr, np.linalg.norm(v), f["velocities/vt-fps"] * FT, f["velocities/mach"], qbar / 1e3,
			             f["aero/alpha-deg"], f["aero/beta-deg"], f["attitude/theta-deg"], c.att_err_deg,
			             math.degrees(plant.gim[eng, 0]), math.degrees(plant.gim[eng, 1]), c.rcs_dem[0], c.rcs_dem[1], c.rcs_dem[2], math.degrees(f["velocities/p-rad_sec"]),
			             m, sum(f["propulsion/engine[%d]/thrust-lbs" % i] for i in (0, 1, 2)) * LBF / 1e3,
			             math.sqrt(sum((f["forces/fb%s-total-lbs" % k] * LBF / m) ** 2 for k in "xyz")) / 9.80665,
			             c.tgo, c.vn, pe, apo, inc, (np.linalg.norm(r) - RE) / 1e3, (pe + apo) / 2.0,
			             c.throttle[1] if c.mode >= M["PEG"] else c.throttle[0], c.blend, c.peg_limited]
			            + (list(nav_errors(c, plant)) + [c.nav_sig[0], c.nav_sig[1], math.degrees(c.nav_sig[2]), (fsw.s.st_status[0] if fsw.s.st_new[0] else -1), c.nav_fixes, c.imu_ok, c.st_ok, c.imu_used]
			               if dev else [float("nan")] * 6 + [-1, 0, 0, 0, 0])
			            + [sum(1 for x in c.jet_on if x > 0), c.jet_ok, c.jet_latch]
			            + struct_cols(plant.struct) + [f["position/lat-geod-deg"], f["position/long-gc-deg"]])
			next_rec += a.rec
		if t >= a.tmax or (t_cut is not None and t >= t_cut + a.coast):
			break
	os.makedirs(a.out, exist_ok=True)
	if a.replay:
		print("replay: %d frames -> %s" % (plant.f.save(os.path.join(a.out, "replay.npz")), os.path.join(a.out, "replay.npz")))
	path = os.path.join(a.out, "trajectory.csv")
	with open(path, "w", newline="") as fh:
		w = csv.writer(fh)
		w.writerow(COLS)
		w.writerows([["%.6g" % x for x in r] for r in rows])
	f = plant.f
	r = np.array([f["position/eci-%s-ft" % k] * FT for k in "xyz"])
	v = np.array([f["velocities/eci-%s-fps" % k] * FT for k in "xyz"])
	pe, apo, inc, e = elements(r, v)
	with open(os.path.join(a.out, "final_state.json"), "w") as fh:     # the start of an entry run (lv/entry.py)
		json.dump({"t": f["simulation/sim-time-sec"], "r_eci": r.tolist(), "v_eci": v.tolist(), "epa": f["position/epa-rad"],
		           "kick_prop_kg": (f["propulsion/tank[4]/contents-lbs"] + f["propulsion/tank[5]/contents-lbs"]) * 0.45359237}, fh, indent=1)
	prop2 = plant.prop2_sep if plant.sep2 else (f["propulsion/tank[2]/contents-lbs"] + f["propulsion/tank[3]/contents-lbs"]) * 0.45359237
	propk = (f["propulsion/tank[4]/contents-lbs"] + f["propulsion/tank[5]/contents-lbs"]) * 0.45359237
	print("events:", ", ".join("%s T+%.1f" % (n, t) for t, n in events))
	print("max q %.1f kPa at T+%.0f s; max alpha*q %.1f deg*kPa; max gimbal %.2f deg; max attitude error (guided phases) %.2f deg" % (
		stats["qmax"][0] / 1e3, stats["qmax"][1], stats["alpha_q"], stats["gimbal"], stats["att"]))
	print("max acceleration %.2f g at T+%.0f s; lowest throttle %.2f at T+%.0f s; attitude error in the first 20 s of stage-2 guidance %.2f deg (T+%.1f s)%s" % (
		stats["g"][0], stats["g"][1], stats["thr"][0], stats["thr"][1], stats["att2"][0], stats["att2"][1],
		"; PEG WAS PROPELLANT-LIMITED (target out of reach)" if stats["limited"] else ""))
	if dev:
		print("navigation: %s, %d x %s-grade IMU, %d tracker(s), seed %d; star fixes used %d, rejected %d, attitude re-acquisitions %d" % (
			a.nav, a.imus, a.imu, a.trackers, a.seed, c.nav_fixes, c.nav_rej, c.nav_reacq))
		for k, u in enumerate(dev.sts):
			print("  tracker %d messages: %s" % (k, ", ".join("%s %d" % (w or "valid", n) for w, n in sorted(u.why.items(), key=lambda x: -x[1]))))
		for x in a.fault:
			print("  fault injected: %s" % x)
		print("  FDIR: IMUs healthy %s, trackers healthy %s; %d event(s)%s" % (
			[k for k in range(a.imus) if c.imu_ok >> k & 1], [k for k in range(a.trackers) if c.st_ok >> k & 1], len(fdir_log),
			"" if fdir_log else " (none)"))
		for t_, name, unit, val in fdir_log[:40]:
			print("    T+%8.2f  %-13s unit %2d  value %.4g" % (t_, name, unit, val))
		for k in ("STAGING", "SEP2", "CIRC", "ORBIT"):
			if k in nav_at:
				print("  nav error at %-8s position %8.1f m, velocity %6.2f m/s, attitude %7.4f deg" % ((k,) + nav_at[k]))
	if plant.struct:
		st_ = plant.struct
		t_stg = next((t_ for t_, n_ in events if n_ == "STAGING"), 1e9)
		if st_.bend_on and st_.log_f:
			lf = np.array([x[:2] for x in st_.log_f])
			print("bending: first mode %.1f Hz at lift-off, %.1f Hz at stage-1 burnout; peak nose deflection %.1f mm, peak flex rate at the IMU %.3f deg/s" % (
				lf[0, 1], max([x[1] for x in st_.log_f if x[0] < t_stg] or [lf[-1, 1]]), stats.get("nose", 0) * 1e3, math.degrees(stats.get("flexrate", 0))))
		if st_.slosh_on:
			print("slosh: peak amplitude S1 LOX %.0f mm, S1 kerosene %.0f mm, S2 LOX %.0f mm, S2 kerosene %.0f mm (damping %.3f)" % tuple(
				[stats.get("sl_" + k, 0) * 1e3 for k in ("o1", "f1", "o2", "f2")] + [st_.zeta_s]))
			if max(stats.get("sl_" + k, 0) for k in ("o1", "f1", "o2", "f2")) > 0.3 * R_TANK:
				print("  WARNING: slosh beyond 30 % of the tank radius: outside the linear model's range (real slosh would break"
				      " into swirl and wave breaking); treat as a sign of instability, not as a prediction")
	if not fsw.p.rcs_ideal:
		g0 = 9.80665
		print("reaction jets: set A (stage 2) %.0f N s in %d pulses = %.3f kg of cold gas; set B (kick stage) %.0f N s in %d pulses = %.3f kg of hydrazine" % (
			jets.impulse["A"], jets.pulses["A"], jets.impulse["A"] / (JET_ISP["A"] * g0),
			jets.impulse["B"], jets.pulses["B"], jets.impulse["B"] / (JET_ISP["B"] * g0)))
		off = [JET_NAMES[j] for j in range(len(JET_NAMES)) if not c.jet_ok >> j & 1]
		if off:
			print("  jets out of selection: %s; pod latches closed: %s" % (", ".join(off), [p for p in range(8) if c.jet_latch >> p & 1]))
		if not dev:
			for t_, name, unit, val in fdir_log[:20]:
				print("    T+%8.2f  %-13s unit %2d  value %.4g" % (t_, name, unit, val))
	if transfer:
		print("stage-2 cutoff: transfer orbit %.1f x %.1f km, inclination %.3f deg" % transfer[:3])
	print("final: perigee %.1f km, apogee %.1f km, inclination %.3f deg (target %g km circular, %.2f deg); propellant left: stage 2 %.1f kg%s, kick stage %.2f kg" % (
		pe, apo, inc, a.alt, a.incl, prop2, " (at separation)" if plant.sep2 else "", propk))
	post = [row for row in rows if row[1] == M["ORBIT"]]
	if post and post[-1][0] - post[0][0] > 5600.0:
		ra = [row[COLS.index("r_alt_km")] for row in post]
		sm = [row[COLS.index("sma_alt_km")] for row in post]
		print("one orbit after cutoff (radius - %.0f km): altitude %.1f .. %.1f km, osculating semi-major axis %.1f .. %.1f km, mean %.1f km" % (
			RE / 1e3, min(ra), max(ra), min(sm), max(sm), sum(sm) / len(sm)))
	print("trajectory:", path)
	with open(os.path.join(a.out, "summary.txt"), "w") as fh:
		fh.write("events: %s\nperigee_km %.3f\napogee_km %.3f\nincl_deg %.4f\necc %.6f\nprop2_left_kg %.1f\npropk_left_kg %.2f\nqmax_kpa %.2f\n" % (
			", ".join("%s T+%.1f" % (n, t) for t, n in events), pe, apo, inc, e, prop2, propk, stats["qmax"][0] / 1e3))


if __name__ == "__main__":
	main()
