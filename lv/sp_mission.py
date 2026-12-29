#!/usr/bin/env python3
"""Step 14: the spaceplane's whole return, in one run: from the orbit the launch left it in, the ground plans the
deorbit; the flight software slews to the burn attitude, burns, coasts to the entry interface, flies the entry, TAEM
and the landing, to a stop on the runway.

  PYTHONPATH=.pylib python3 lv/sp_mission.py [--orbit results/spaceplane_launch/final_state.json] [--launch]
                                             [--dv 115] [--days 2] [--dpsi-max 10] [--pass N] [--lead 900 | --from-launch]
                                             [--rho 1.0] [--kcx 1.0] [--kcz 1.0] [--dcm 0] [--od-dr 0] [--od-dv 0]
                                             [--out results/sp_mission]

--launch first flies the launch (lv/fly.py --alt 400 --incl 45) to make the orbit file. --from-launch starts the 6-DOF
simulation where the launch ended, so nothing is propagated: liftoff to the stop is flown (best on the first pass,
which comes about an hour after the launch). Together: the whole chain in one command.

The ground segment (all of it in this file, as mission planning would be):
  1. Orbit: the state the launch left (fly.py's final_state.json: inertial position and velocity, Earth rotation
     angle, orbital-engine propellant), propagated with J2.
  2. Passes: every pass within 1500 km of the runway in the next --days days.
  3. For each pass, in time order: the ignition time of a --dv retrograde burn (thrust held against the inertial
     velocity, ended on measured velocity change, as the flight software does it) such that the flight software's own
     range to go at the entry interface equals what the vehicle can fly from there (sp_entry.plan_range for that
     arrival direction). The first pass whose heading error at the entry interface is within --dpsi-max is taken
     (or pass number --pass).
  4. Uplink: ignition time, burn velocity change, mass. The 6-DOF simulation starts --lead seconds before ignition
     from the ground's propagated state: the ground's orbit determination is taken as perfect at that moment, and
     JSBSim's own gravity model flies from there.
The long coast from the end of the launch to the chosen pass is propagated, not simulated in 6-DOF: the vehicle does
nothing there but hold attitude, and a day at 120 Hz would take an hour to compute.
"""
import argparse
import json
import time
import math
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import spaceplane as sp  # noqa: E402
import land  # noqa: E402
import sp_entry  # noqa: E402
from sp_entry import FT, RE_S, OMEGA, azimuth, COLS  # noqa: E402
from spfsw import EntrySoftware, ENTRY_LIB_MODES  # noqa: E402
from fly import grav, Rz, ned_to_ecef, elements  # noqa: E402
from entry import Orbit, geodetic, ecef_of, euler_of, height  # noqa: E402

G0 = 9.80665
OMS = {"thrust": 150.0, "isp": 320.0}           # engine/kick_engine.xml
ORBIT_FILE = os.path.join(sp.ROOT, "results", "spaceplane_launch", "final_state.json")


# ---------------------------------------------------------------------------------------------- the ground segment
class Ground:
	def __init__(self, orbit_file, dv, efs):
		d = json.load(open(orbit_file))
		self.r0, self.v0, self.epa0 = np.array(d["r_eci"]), np.array(d["v_eci"]), d["epa"]
		self.t_launch = d.get("t", 0.0)              # the orbit file's epoch, from liftoff [s]
		self.prop = d.get("kick_prop_kg", sp.OMS_PROP)
		self.mass = sp.MASS - sp.OMS_PROP + self.prop
		self.dv, self.efs = dv, efs
		self.cache = None
		self.base = (self.r0, self.v0, 0.0)

	@property
	def lat_t(self):                                 # the HAC exit, as the flight software has it (after load_vehicle)
		p = self.efs.p
		return p.rw_lat + p.x_hx * math.cos(p.rw_hdg) / RE_S

	@property
	def lon_t(self):
		p = self.efs.p
		return p.rw_lon + p.x_hx * math.sin(p.rw_hdg) / (RE_S * math.cos(p.rw_lat))

	def propagate(self, r, v, t, t_end, burn=False, stop_h=None, dt=10.0, m=None):
		"""RK4 with J2. burn: thrust held against the inertial velocity until the sensed velocity change reaches dv
		(then returns). stop_h: return on crossing that height"""
		x, m, dvs = np.concatenate([r, v]), m or self.mass, 0.0
		F, mdot = OMS["thrust"], OMS["thrust"] / (OMS["isp"] * G0)

		def f(x, m):
			a = grav(x[:3])
			if burn:
				a = a - F / m * x[3:] / np.linalg.norm(x[3:])
			return np.concatenate([x[3:], a])
		while t < t_end - 1e-9:
			h = min(dt, t_end - t)
			if burn:
				h = min(h, max((self.dv - dvs) * m / F, 1e-3))   # land on the cutoff
			k1 = f(x, m)
			k2 = f(x + 0.5 * h * k1, m - 0.5 * h * mdot * burn)
			k3 = f(x + 0.5 * h * k2, m - 0.5 * h * mdot * burn)
			k4 = f(x + h * k3, m - h * mdot * burn)
			x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
			if burn:
				dvs += F / (m - 0.5 * h * mdot) * h
				m -= mdot * h
			t += h
			if burn and dvs >= self.dv - 1e-6:
				break
			if stop_h is not None and height(x[:3]) < stop_h:
				break
		return x[:3], x[3:], t, m

	def earth(self, r, v, t):
		"""inertial -> Earth-fixed position and Earth-relative velocity at time t (from the orbit file's epoch)"""
		R = Rz(self.epa0 + OMEGA * t).T
		re = R @ r
		return re, R @ v - np.cross([0, 0, OMEGA], re)

	def state_at(self, t):
		"""the orbit at t, propagated from the epoch (cached forward)"""
		if self.cache is None or self.cache[2] > t:
			self.cache = self.base if self.base[2] <= t else (self.r0, self.v0, 0.0)
		r, v, t0 = self.cache
		r, v, t1, _ = self.propagate(r, v, t0, t)
		self.cache = (r, v, t1)
		return r, v

	def ei(self, t_ig, r_ig=None, v_ig=None):
		"""burn at t_ig, coast to 120 km: what the flight software will see at the entry interface"""
		if r_ig is None:
			r_ig, v_ig = self.state_at(t_ig)
		r, v, t, m = self.propagate(r_ig, v_ig, t_ig, t_ig + 600.0, burn=True, dt=1.0)
		t_bo = t
		r, v, t, _ = self.propagate(r, v, t, t + 5000.0, stop_h=sp_entry.H_EI, dt=5.0, m=m)
		re, ve = self.earth(r, v, t)
		lat, lon, h = geodetic(re)
		vned = ned_to_ecef(lat, lon).T @ ve
		chi = math.atan2(vned[1], vned[0])
		la_t, lo_t = self.lat_t, self.lon_t
		d = RE_S * math.acos(max(-1.0, min(1.0, math.sin(lat) * math.sin(la_t) + math.cos(lat) * math.cos(la_t) * math.cos(lo_t - lon))))
		az = azimuth(lat, lon, la_t, lo_t)
		V = float(np.linalg.norm(ve))
		return {"t_ig": t_ig, "t_bo": t_bo, "t": t, "lat": lat, "lon": lon, "h": h, "v": V, "gam": math.degrees(math.asin(-vned[2] / V)),
		        "v_in": float(np.linalg.norm(v)), "range": d - self.efs.p.r_taem, "dpsi": math.degrees(math.atan2(math.sin(az - chi), math.cos(az - chi))),
		        "az_arrive": math.degrees(azimuth(la_t, lo_t, lat, lon)) + 180.0, "mass": m}

	def solve(self, t_pass, r_req=None):
		"""the ignition time for which the range to go at the entry interface is r_req (default: planned for the
		arrival direction); a secant on the ignition time"""
		r_req = r_req or 12040e3
		if self.base[2] != t_pass - 9000.0:            # a base state ahead of this pass, so the secant can step back cheaply
			self.cache = None
			self.base = (self.r0, self.v0, 0.0)
			r, v = self.state_at(t_pass - 9000.0)
			self.base = (r, v, t_pass - 9000.0)
		# first guess: the entry interface ~r_req of ground track (~7 km/s) before the pass, after a burn and a coast of
		# about 1900 s
		ta = t_pass - r_req / 7000.0 - 1900.0
		ea = self.ei(ta)
		tb = ta + (ea["range"] - r_req) / 7000.0         # the entry interface moves ~7 km per second of later ignition
		eb = self.ei(tb)
		for _ in range(12):
			if abs(eb["range"] - r_req) < 1e3:
				break
			tn = tb - (eb["range"] - r_req) * (tb - ta) / (eb["range"] - ea["range"])
			ta, ea, tb, eb = tb, eb, tn, self.ei(tn)
		return eb

	def plan(self, days, dpsi_max, pass_no=None, quiet=False):
		orb = Orbit(self.r0, self.v0, self.epa0)
		tgt = ecef_of(self.lat_t, self.lon_t, 0.0)
		passes = orb.passes(tgt, 7000.0, days * 86400.0, max_km=1500.0)
		if not quiet:
			print("ground: %d passes within 1500 km of the runway in %.1f days; mass %.1f kg (%.1f kg of engine propellant)" % (
				len(passes), days, self.mass, self.prop))
		chosen = None
		for n, (tp, dkm) in enumerate(passes):
			e = self.solve(tp)
			if not quiet:
				print("  pass %2d at T+%6.2f h, %4.0f km from the runway: ignition T+%6.2f h, entry interface %.1f, %.1f deg, arriving from "
				      "%3.0f deg, heading error %+5.1f deg" % (n, tp / 3600, dkm, e["t_ig"] / 3600, math.degrees(e["lat"]), math.degrees(e["lon"]),
				                                                e["az_arrive"] % 360, e["dpsi"]))
			if (pass_no is None and abs(e["dpsi"]) <= dpsi_max) or pass_no == n:
				chosen = (n, tp, e)
				break
		if chosen is None:
			raise SystemExit("no pass with a heading error within %.0f deg in %.1f days" % (dpsi_max, days))
		n, tp, e = chosen
		# refine: the range the vehicle can fly from this entry interface, for this arrival direction and heading error
		r_req = sp_entry.plan_range(az_f=e["az_arrive"], cross=e["dpsi"], dv=self.dv)
		e = self.solve(tp, r_req)
		e.update({"pass": n, "t_pass": tp, "r_req": r_req})
		return e


def handover_ic(g, t, od_dr=0.0, od_dv=0.0):
	"""JSBSim initial conditions at time t: the ground's propagated state, nose along the inertial velocity, belly down.
	od_dr [m], od_dv [m/s]: the true state differs from the ground's by this much along the track (an orbit-determination
	error: the plan was made for the ground's state)"""
	r, v = g.state_at(t)
	u = v / np.linalg.norm(v)
	r, v = r + od_dr * u, v + od_dv * u
	re, ve = g.earth(r, v, t)
	lat, lon, h = geodetic(re)
	C = ned_to_ecef(lat, lon)
	vned = C.T @ ve
	vin = vned + np.array([0.0, OMEGA * np.linalg.norm(re) * math.cos(lat), 0.0])
	x = vin / np.linalg.norm(vin)
	z = np.array([0.0, 0.0, 1.0]) - x[2] * x
	z /= np.linalg.norm(z)
	C_nb = np.column_stack([x, np.cross(z, x), z])
	phi, th, psi = euler_of(C_nb)
	vb = C_nb.T @ vned
	return {"ic/lat-geod-deg": math.degrees(lat), "ic/long-gc-deg": math.degrees(lon), "ic/h-sl-ft": h / FT, "ic/terrain-elevation-ft": 0.0,
	        "ic/phi-deg": math.degrees(phi), "ic/theta-deg": math.degrees(th), "ic/psi-true-deg": math.degrees(psi),
	        "ic/u-fps": vb[0] / FT, "ic/v-fps": vb[1] / FT, "ic/w-fps": vb[2] / FT}


# ---------------------------------------------------------------------------------------------- the mission
def run(out="results/sp_mission", orbit_file=ORBIT_FILE, dv=115.0, days=2.0, dpsi_max=10.0, pass_no=None, lead=900.0,
        rho_k=1.0, k_cx=1.0, k_cz=1.0, dcm=0.0, quiet=False, fsw_set=None, entry_only=False, t_max=8000.0, od_dr=0.0, od_dv=0.0,
        onboard=False, cfs=False, pil=False, replay=False):
	rw = land.Runway()
	if pil:                                          # on the emulated LEON3, already booted by cfs/pil/run_pil.sh (chapter 19)
		import spcfs
		efs = spcfs.CfsEntrySoftware(host="10.0.2.2", start=False, big_endian=True, timeout=30.0)
		cfs = True
	elif cfs:                                        # the flight software runs under cFS, in its own process (chapter 18)
		import spcfs
		efs = spcfs.CfsEntrySoftware()
	else:
		efs = EntrySoftware()
	g = Ground(orbit_file, dv, efs)
	efs.load_vehicle(sp, g.mass, rw.rw)
	if fsw_set:
		efs.set(**fsw_set)
	plan = g.plan(days, dpsi_max, pass_no, quiet)
	from_launch = lead is None
	if from_launch:                                  # fly the whole orbit phase: start where the launch ended
		lead = plan["t_ig"]
		t_max = max(t_max, lead + 5000.0)
	t_ho = plan["t_ig"] - lead
	if not quiet:
		print("plan: pass %d; ignition T+%.3f h (%.0f s after the 6-DOF simulation starts), %.0f m/s retrograde, burn %.0f s; entry interface "
		      "T+%.3f h at %.2f, %.2f deg, %.0f m/s Earth-relative at %.2f deg, %.0f km to the TAEM interface (planned %.0f), heading error %+.1f deg" % (
			      plan["pass"], plan["t_ig"] / 3600, lead, dv, plan["t_bo"] - plan["t_ig"], plan["t"] / 3600, math.degrees(plan["lat"]),
			      math.degrees(plan["lon"]), plan["v"], plan["gam"], plan["range"] / 1e3, plan["r_req"] / 1e3, plan["dpsi"]))
	ic = handover_ic(g, t_ho, od_dr, od_dv)
	efs.set(t_ig=lead, dv_burn=dv)
	f = sp_entry.entry_plant(efs, ic, g.prop, rho_k, k_cx, k_cz, dcm)
	if replay:                                   # position, attitude, surfaces at 30 Hz for 3D viewers (README chapter 20)
		import replay as replay_mod
		f = replay_mod.Recorder(f, "spaceplane")
	ob = None
	if onboard:                                      # the flight software plans for itself, from its own navigation input
		sp_entry.sense(f, efs.s, 0.0)
		if od_dr or od_dv:                           # the same orbit-knowledge error on board: it believes the ground's orbit
			r_, v_ = g.state_at(t_ho)
			re_, ve_ = g.earth(r_, v_, t_ho)
			lat_, lon_, h_ = geodetic(re_)
			efs.s.lat, efs.s.lon, efs.s.h = lat_, lon_, h_
			efs.s.v_ned[:] = list(ned_to_ecef(lat_, lon_).T @ ve_)
		t_cpu = time.process_time()
		# from the launch: the same pass numbering as the ground's; mid-orbit: the ground's pass is the next reachable one
		ob_pass = -1 if pass_no is None else (pass_no if from_launch else 0)
		P = efs.plan_deorbit(g.mass, plan_days=days, dpsi_max=math.radians(dpsi_max), pass_no=ob_pass)
		t_cpu = time.process_time() - t_cpu
		if cfs:                                      # computed on the flight computer: its own clock
			t_cpu = efs.plan_us / 1e6
		if not P.ok:
			raise SystemExit("on-board planning found no acceptable pass")
		ob = {"fsw_us": getattr(efs, "plan_us", None), "t_ig": P.t_ig, "t_bo": P.t_bo, "t_ei": P.t_ei, "t_glide": P.t_glide, "mass_bo": P.mass_bo, "lat": math.degrees(P.ei_lat),
		      "lon": math.degrees(P.ei_lon), "v": P.ei_v, "gam": math.degrees(P.ei_gam), "range": P.ei_range, "dpsi": math.degrees(P.ei_dpsi),
		      "glide_v": P.glide_v, "n_pass": P.n_pass, "n_eval": P.n_eval, "cpu_s": t_cpu,
		      "passes": [(P.t_pass[i], P.pass_km[i], math.degrees(P.pass_dpsi[i]), P.pass_tig[i]) for i in range(P.n_pass)]}
		efs.set(t_ig=P.t_ig)
		if not quiet:
			print("on-board plan (%d passes in %.0f days, %d trajectory evaluations, %.1f ms of the planning computer's time): ignition %.1f s after the "
			      "6-DOF start (ground: %.1f s); entry interface %.2f, %.2f deg (ground %.2f, %.2f), %.0f m/s at %.2f deg, range to go %.0f km "
			      "(ground %.0f), heading error %+.1f deg; mass after the burn %.1f kg" % (
				      P.n_pass, days, P.n_eval, t_cpu * 1e3, P.t_ig, lead, ob["lat"], ob["lon"], math.degrees(plan["lat"]), math.degrees(plan["lon"]),
				      P.ei_v, ob["gam"], P.ei_range / 1e3, plan["range"] / 1e3, ob["dpsi"], P.mass_bo))
	res, A = sp_entry.fly_entry(f, efs, t_max, quiet, rho_k)
	res["plan"] = {k: (float(v) if isinstance(v, (float, np.floating)) else v) for k, v in plan.items()}
	res["t_ho"] = t_ho
	res["onboard"] = ob
	res["t_launch"] = g.t_launch
	C = {n: A[:, k] for k, n in enumerate(COLS)}
	pre = np.where(C["mode"] >= ENTRY_LIB_MODES.index("PRE"))[0]
	k_ei = np.where(C["h"] < sp_entry.H_EI)[0]
	if len(k_ei):
		k = k_ei[0]
		res["ei_actual"] = {"t": float(C["t"][k]), "lat": float(C["lat"][k]), "lon": float(C["lon"][k]), "v": float(C["v"][k]),
		                    "gam": float(C["gam"][k]), "range": float(C["range"][k]), "dpsi": float(C["dpsi"][k])}
	k_ei0 = k_ei[0] if len(k_ei) else len(C["t"]) - 1
	res["jets"] = {"orbit_burn": float(C["jet_imp"][pre[0]]) if len(pre) else float("nan"),
	               "coast": float(C["jet_imp"][k_ei0] - (C["jet_imp"][pre[0]] if len(pre) else 0.0)),
	               "entry": float(C["jet_imp"][-1] - C["jet_imp"][k_ei0])}
	res["burn"] = {"dv": float(C["dv"][pre[0]]) if len(pre) else float("nan"), "mass_est": float(C["mass_est"][pre[0]]) if len(pre) else float("nan"),
	               "mass": float(C["mass"][pre[0]]) if len(pre) else float("nan"),
	               "att_err_max": float(np.max(C["att_err"][C["engine_on"] > 0])) if (C["engine_on"] > 0).any() else float("nan"),
	               "jet_imp_pre": float(C["jet_imp"][pre[0]]) if len(pre) else float("nan")}
	if out:
		os.makedirs(out, exist_ok=True)
		land.write_csv(os.path.join(out, "mission.csv"), A, COLS)
		json.dump({"plan": res["plan"], "onboard": ob, "t_ho": t_ho, "ei_actual": res.get("ei_actual"), "burn": res["burn"], "jets": res["jets"]}, open(os.path.join(out, "plan.json"), "w"), indent=1)
	if "DONE" in res["events"] and not entry_only:
		sp_entry.land_after(f, efs, res, 1200.0, quiet, rw, None, out)
	if replay and out:
		n = f.save(os.path.join(out, "replay.npz"))
		if not quiet:
			print("replay: %d frames -> %s" % (n, os.path.join(out, "replay.npz")))
	if cfs:
		res["cfs"] = {"cycles": efs.cycles, "loads": efs.loads, "wall_s": efs.wall}
		if out:                                      # the flight computer's own execution-time measurements (chapter 19.7)
			np.savetxt(os.path.join(out, "timing.csv"), np.array(efs.timing), delimiter=",", fmt=["%.4f", "%d", "%.1f", "%.1f"],
			           header="t_s,mode,gnc_us,frame_us", comments="")

		efs.close()
		if not quiet:
			print("cFS: %d cycles, %d parameter loads, %.1f s in the exchanges (%.0f us per cycle)" % (
				efs.cycles, efs.loads, efs.wall, 1e6 * efs.wall / max(efs.cycles, 1)))
	if not quiet:
		report(res)
	return res, A


def report(r):
	b, ev = r["burn"], r["events"]
	j = r["jets"]
	print("burn: %.1f m/s measured, largest attitude error while burning %.2f deg; mass after %.1f kg (flight software's estimate %.1f kg)" % (
		b["dv"], b["att_err_max"], b["mass"], b["mass_est"]))
	print("jet impulse: slew and burn %.0f N s, coast to the entry interface %.0f N s, entry %.0f N s" % (j["orbit_burn"], j["coast"], j["entry"]))
	if "ei_actual" in r:
		a, p = r["ei_actual"], r["plan"]
		print("entry interface: T+%.0f s in the simulation (planned %.0f), %.2f, %.2f deg (planned %.2f, %.2f), %.0f m/s at %.2f deg, "
		      "range to go %.0f km (planned %.0f), heading error %+.1f deg" % (a["t"], p["t"] - r["t_ho"], a["lat"], a["lon"], math.degrees(p["lat"]),
		                                                                        math.degrees(p["lon"]), a["v"], a["gam"], a["range"] / 1e3, p["range"] / 1e3, a["dpsi"]))
	sp_entry.report(r)


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--orbit", default=ORBIT_FILE)
	ap.add_argument("--launch", action="store_true", help="fly the launch first (writes the orbit file)")
	ap.add_argument("--dv", type=float, default=115.0)
	ap.add_argument("--days", type=float, default=2.0)
	ap.add_argument("--dpsi-max", type=float, default=10.0)
	ap.add_argument("--pass", dest="pass_no", type=int, default=None)
	ap.add_argument("--lead", type=float, default=900.0, help="start the 6-DOF simulation this long before ignition [s]")
	ap.add_argument("--cfs", action="store_true", help="the deorbit and entry flight software runs under cFS (./build_cfs.sh), not in this process")
	ap.add_argument("--pil", action="store_true", help="the flight software runs on the emulated LEON3 (run under cfs/pil/run_pil.sh)")
	ap.add_argument("--onboard", action="store_true", help="the flight software plans the deorbit itself (the ground's plan is printed for comparison)")
	ap.add_argument("--from-launch", action="store_true", help="start the 6-DOF simulation where the launch ended (fly the whole orbit phase)")
	ap.add_argument("--rho", type=float, default=1.0)
	ap.add_argument("--kcx", type=float, default=1.0)
	ap.add_argument("--kcz", type=float, default=1.0)
	ap.add_argument("--dcm", type=float, default=0.0)
	ap.add_argument("--od-dr", type=float, default=0.0, help="orbit-determination error along the track at hand-over [m]")
	ap.add_argument("--od-dv", type=float, default=0.0, help="orbit-determination error along the track at hand-over [m/s]")
	ap.add_argument("--entry-only", action="store_true")
	ap.add_argument("--replay", action="store_true", help="also write replay.npz (and the launch's, with --launch) for 3D viewers (README chapter 20)")
	ap.add_argument("--out", default="results/sp_mission")
	a = ap.parse_args()
	if a.launch:
		subprocess.run([sys.executable, os.path.join(HERE, "fly.py"), "--alt", "400", "--incl", "45", "--out",
		                os.path.dirname(a.orbit)] + (["--replay"] if a.replay else []), check=True)
	r, _ = run(a.out, a.orbit, a.dv, a.days, a.dpsi_max, a.pass_no, None if a.from_launch else a.lead, a.rho, a.kcx, a.kcz, a.dcm,
	           entry_only=a.entry_only, od_dr=a.od_dr, od_dv=a.od_dv, onboard=a.onboard, cfs=a.cfs, pil=a.pil, replay=a.replay)
	timeline(r, os.path.join(os.path.dirname(a.orbit), "summary.txt"))


def timeline(r, launch_summary):
	"""one timeline from liftoff: the launch's events (fly.py's summary) and the return's"""
	ev = []
	if os.path.exists(launch_summary):
		for line in open(launch_summary):
			if line.startswith("events:"):
				for item in line[len("events:"):].split(","):
					nm, tt = item.strip().rsplit(" T+", 1)
					ev.append((float(tt), "launch: " + nm))
	t0 = r["t_launch"] + r["t_ho"]                   # liftoff -> the start of the 6-DOF return
	names = {"ORBIT": "orbit: slew to the burn attitude, hold", "BURN": "deorbit burn", "PRE": "coast, slew to the entry attitude",
	         "GLIDE": "entry: drag-tracking glide", "TRANS": "entry: transition", "DONE": "TAEM interface (Mach 2.5)"}
	for k, tt in r["events"].items():
		if k in names:
			ev.append((t0 + tt, names[k]))
	if "ei_actual" in r:
		ev.append((t0 + r["ei_actual"]["t"], "entry interface (120 km)"))
	for k, tt in r.get("terminal", {}).get("events", {}).items():
		ev.append((t0 + tt, "TAEM/landing: " + k))
	print("\ntimeline from liftoff:")
	for tt, nm in sorted(ev):
		print("  T+%8.1f s  (%5.2f h)  %s" % (tt, tt / 3600, nm))


if __name__ == "__main__":
	main()
