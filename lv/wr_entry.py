"""Entry compared: the HL-20 demonstrator against the waverider, as point masses (step 18, README 22.4).

Both start where the 6-DOF return of chapter 17 meets the atmosphere (119.7 km, 7,562 m/s, -1.62 deg, 190 kg) and
fly to the TAEM interface (Mach 2.5) under the same guidance:
- vertical: a damped equilibrium glide. The bank angle's cosine puts just enough lift in the vertical plane to
  hold the equilibrium-glide sink rate (lift + centrifugal = weight); the rest of the lift turns the vehicle;
- lateral: the bank's sign steers toward a heading offset from the entry heading, with reversals in a 2 deg
  deadband. Offset 0 flies straight (the longest downrange); larger offsets trade downrange for crossrange. The
  endpoints over the offsets, at two angle-of-attack schedules (the vehicle's best L/D and a high-drag one), outline
  the landing footprint;
- along the way: stagnation heating at the nose and the leading edges (Sutton-Graves; swept cylinders), their
  radiative-equilibrium temperatures, the heat loads, deceleration and dynamic pressure.

Spherical rotating Earth, US 1976 atmosphere, untrimmed aerodynamics for both vehicles (trim drag left out of
both). Good for comparison, not for flight: the 6-DOF runs are the reference for the HL-20.

  python3 lv/wr_entry.py          # the comparison table and the chapter's figures (results/waverider, docs/)
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import waverider as W  # noqa: E402

MU, RE = 3.986004418e14, 6.371e6
EI = {"h": 119987.0, "V": 7561.36, "gam": -1.623, "lat": 35.2301, "lon": 44.8951, "psi": 121.715, "mass": 190.41}
# the 6-DOF return's entry interface (results/replay_ret/mission.csv): Earth-relative speed, flight-path angle and
# heading (from north); it reached the TAEM interface 11,988 km (great circle) and 2,120 s later
OMEGA = 7.2921159e-5
MACHS = np.array([2.5, 3, 4, 5, 6, 8, 10, 12, 15, 20, 25, 30.0])
ALPHAS = np.arange(-2.0, 45.01, 1.0)
EMIS = 0.85


class Vehicle:
	name = ""

	def aero(self, mach, rho, T, V):
		"""arrays over ALPHAS: CL, CD (per S)"""
		raise NotImplementedError

	def heat(self, rho, V):
		"""heat fluxes [W/m^2]: nose, leading edge"""
		raise NotImplementedError


def _table_interp(tab, mach):
	m = min(max(mach, MACHS[0]), MACHS[-1])
	k = min(np.searchsorted(MACHS, m), len(MACHS) - 1)
	k = max(k, 1)
	f = (m - MACHS[k - 1]) / (MACHS[k] - MACHS[k - 1])
	return tab[k - 1] * (1 - f) + tab[k] * f


class HL20(Vehicle):
	name = "HL-20 demonstrator"

	def __init__(self):
		import spaceplane as sp
		self.sp = sp
		self.S = sp.S_REF
		cache = os.path.join(ROOT, "results", "waverider", "hl20_tab.npz")
		if os.path.exists(cache):
			d = np.load(cache)
			self.CL, self.CD = d["CL"], d["CD"]
		else:
			tabs = sp.hypersonic_tables()
			CL, CD = np.zeros((len(MACHS), len(ALPHAS))), np.zeros((len(MACHS), len(ALPHAS)))
			for i, m in enumerate(MACHS):
				for j, a in enumerate(ALPHAS):
					c = sp.coeffs(a, 0.0, {}, m, V=m * 300.0, tabs=tabs)
					ar = math.radians(a)
					CL[i, j] = -c[2] * math.cos(ar) + c[0] * math.sin(ar)
					CD[i, j] = -c[0] * math.cos(ar) - c[2] * math.sin(ar)
			self.CL, self.CD = CL, CD
			os.makedirs(os.path.dirname(cache), exist_ok=True)
			np.savez(cache, CL=CL, CD=CD)
		self.r_nose, self.r_le, self.sweep = sp.NOSE_R, sp.LE_R, math.radians(sp.LE_SWEEP)

	def aero(self, mach, rho, T, V):
		return _table_interp(self.CL, mach), _table_interp(self.CD, mach)

	def heat(self, rho, V):
		qn = W.K_SG * math.sqrt(rho / self.r_nose) * V ** 3
		qle = W.K_SG * math.sqrt(rho / self.r_le) * V ** 3 * math.cos(self.sweep) ** 1.2 / math.sqrt(2.0)
		return qn, qle

	def alpha_flown(self, mach):
		"""the 6-DOF return's schedule: 26 deg down to Mach 15, easing to 16 deg at Mach 3 (sp_ent's table)"""
		return float(np.interp(mach, [3.0, 6.0, 10.0, 15.0], [16.3, 19.1, 22.8, 26.0]))


class WaveriderVehicle(Vehicle):
	def __init__(self, w, name="waverider"):
		self.w, self.name, self.S = w, name, w.S
		CL, CD = np.zeros((len(MACHS), len(ALPHAS))), np.zeros((len(MACHS), len(ALPHAS)))
		for i, m in enumerate(MACHS):
			for j, a in enumerate(ALPHAS):
				c = w.inviscid(m, a, "wedge")
				ar = math.radians(a)
				CL[i, j] = -c[2] * math.cos(ar) + c[0] * math.sin(ar)
				CD[i, j] = -c[0] * math.cos(ar) - c[2] * math.sin(ar) + w.blunt_cd(m) * math.cos(ar)
		self.CL, self.CD = CL, CD
		self.le_max_cos = float(w.le_cos_sweep[np.abs(w.le_mid[:, 1]) > 0.02 * w.span].max())

	def aero(self, mach, rho, T, V):
		return _table_interp(self.CL, mach), _table_interp(self.CD, mach) + self.w.friction_cd(mach, rho, T, V)

	def heat(self, rho, V):
		qn = W.K_SG * math.sqrt(rho / self.w.r_le) * V ** 3
		return qn, qn / math.sqrt(2.0) * self.le_max_cos ** 1.2


def track(lat0, lon0, psi0, lat, lon):
	"""along-track and cross-track distance [m] of (lat, lon) from the great circle through (lat0, lon0) at heading
	psi0 (cross-track positive to the right)"""
	d = math.acos(min(1.0, math.sin(lat0) * math.sin(lat) + math.cos(lat0) * math.cos(lat) * math.cos(lon - lon0)))
	brg = math.atan2(math.sin(lon - lon0) * math.cos(lat), math.cos(lat0) * math.sin(lat) - math.sin(lat0) * math.cos(lat) * math.cos(lon - lon0))
	xt = math.asin(math.sin(d) * math.sin(brg - psi0))
	at = math.acos(max(-1.0, min(1.0, math.cos(d) / math.cos(xt))))
	return at * RE, xt * RE


def gc_heading(lat0, lon0, psi0, s, lat, lon):
	"""the heading from (lat, lon) toward the point s [m] along the great circle through (lat0, lon0) at psi0"""
	d = s / RE
	la = math.asin(math.sin(lat0) * math.cos(d) + math.cos(lat0) * math.sin(d) * math.cos(psi0))
	lo = lon0 + math.atan2(math.sin(psi0) * math.sin(d) * math.cos(lat0), math.cos(d) - math.sin(lat0) * math.sin(la))
	return math.atan2(math.sin(lo - lon) * math.cos(la), math.cos(lat) * math.sin(la) - math.sin(lat) * math.cos(la) * math.cos(lo - lon))


def fly(veh, alpha_mode="maxld", dpsi_deg=0.0, f_drag=1.0, dt=0.5, k_h=0.06, k_d=4.0, ei=EI, alpha_fixed=None, record=False):
	"""one entry; alpha_mode 'maxld' (the best L/D at each state), 'flown' (the HL-20's schedule), 'fixed'
	(alpha_fixed [deg], or a function of Mach). Returns the summary dict (and the time history if record)"""
	r = RE + ei["h"]
	lon, lat = math.radians(ei["lon"]), math.radians(ei["lat"])
	V, gam, psi = ei["V"], math.radians(ei["gam"]), math.radians(ei["psi"])
	m = ei["mass"]
	lat0, lon0, psi0 = lat, lon, psi
	sign = 1.0 if dpsi_deg >= 0 else -1.0
	out = {"q_nose": 0.0, "q_le": 0.0, "Q_nose": 0.0, "Q_le": 0.0, "nmax": 0.0, "qbar": 0.0, "t": 0.0}
	hist = []

	def control(r, V, gam, psi, sign, lat=0.0):
		h = r - RE
		rho, T, a = W.atmosphere(h)
		mach = V / a
		CLs, CDs = veh.aero(mach, rho, T, V)
		if alpha_mode == "maxld":
			j = int(np.argmax(CLs / CDs))
		elif alpha_mode == "flown":
			j = veh.alpha_flown(mach)
		elif alpha_mode == "sched":
			# pull out and fly the hypersonic part at a high alpha (more lift, flying higher: less heating), blend
			# to the best L/D between Mach m_hi and m_lo (alpha_fixed = (alpha_hi, m_hi, m_lo))
			a_hi, m_hi, m_lo = alpha_fixed
			a_ld = float(ALPHAS[int(np.argmax(CLs / CDs))])
			f = min(max((mach - m_lo) / (m_hi - m_lo), 0.0), 1.0)
			j = a_ld + f * (a_hi - a_ld)
		else:
			j = alpha_fixed(mach) if callable(alpha_fixed) else alpha_fixed
		if isinstance(j, (int, np.integer)):
			CL, CD = CLs[j], CDs[j]
			j = ALPHAS[j]
		else:                                                   # interpolate between the tabulated angles
			CL, CD = float(np.interp(j, ALPHAS, CLs)), float(np.interp(j, ALPHAS, CDs))
		qd = 0.5 * rho * V * V
		L, D = qd * veh.S * CL, qd * veh.S * CD
		g = MU / r ** 2
		need = m * (g - V * V / r - 2 * OMEGA * V * math.cos(lat) * math.sin(psi))     # weight - centrifugal - Coriolis
		# drag tracking: the reference is the drag of the wings-level equilibrium glide times f_drag (1: the longest
		# glide; more: lower and banked, shorter and with lift to spare for turning)
		d_ref = f_drag * max(need, 0.0) / (CL / CD) / m
		hdot_ref = -7200.0 * 2 * d_ref * (V / (r * max(g - V * V / r, 0.05)) + 1 / V)
		hdot = V * math.sin(gam)
		cs = (need + m * k_d * (D / m - d_ref) - m * k_h * (hdot - hdot_ref)) / max(L, 1e-9)
		cs = min(max(cs, -0.3), 1.0)
		sig = sign * math.acos(cs)
		return L, D, sig, rho, mach, qd, j, CL / CD

	def deriv(s, sig_cmd):
		"""rotating spherical Earth, Earth-relative speed, heading psi from north (e.g. Lu 2008)"""
		r, lon, lat, V, gam, psi = s
		L, D, _, rho, mach, qd, al, ld = control(r, V, gam, psi, 1.0, lat)
		g = MU / r ** 2
		l, d = L / m, D / m
		cg, sg, cp, sp_, cl, sl = math.cos(gam), math.sin(gam), math.cos(psi), math.sin(psi), math.cos(lat), math.sin(lat)
		w = OMEGA
		return np.array([V * sg, V * cg * sp_ / (r * cl), V * cg * cp / r,
		                 -d - g * sg + w * w * r * cl * (sg * cl - cg * sl * cp),
		                 (l * math.cos(sig_cmd) + (V * V / r - g) * cg + 2 * w * V * cl * sp_ + w * w * r * cl * (cg * cl + sg * cp * sl)) / V,
		                 (l * math.sin(sig_cmd) / cg + V * V / r * cg * sp_ * math.tan(lat) - 2 * w * V * (math.tan(gam) * cp * cl - sl)
		                  + w * w * r * sp_ * sl * cl / cg) / V])
	s = np.array([r, lon, lat, V, gam, psi])
	t = 0.0
	ground = 0.0
	while True:
		r, lon, lat, V, gam, psi = s
		h = r - RE
		at, _ = track(lat0, lon0, psi0, lat, lon)
		psi_t = gc_heading(lat0, lon0, psi0, at + 500e3, lat, lon) + math.radians(dpsi_deg)
		err = (psi_t - psi + math.pi) % (2 * math.pi) - math.pi
		if abs(err) > math.radians(2.0):
			sign = 1.0 if err > 0 else -1.0
		L, D, sig, rho, mach, qd, al, ld = control(r, V, gam, psi, sign, lat)
		qn, qle = veh.heat(rho, V)
		out["q_nose"], out["q_le"] = max(out["q_nose"], qn), max(out["q_le"], qle)
		out["Q_nose"] += qn * dt
		out["Q_le"] += qle * dt
		out["nmax"] = max(out["nmax"], math.hypot(L, D) / (m * 9.80665))
		out["qbar"] = max(out["qbar"], qd)
		if record and (len(hist) == 0 or t - hist[-1][0] >= 2.0):
			_, cr = track(lat0, lon0, psi0, lat, lon)
			dn = ground
			hist.append((t, h, V, mach, math.degrees(gam), al, math.degrees(sig), ld, qn, qle, qd, math.hypot(L, D) / (m * 9.80665), dn, cr))
		if mach < 2.5 or h < 15e3 or t > 12000 or (h > 150e3 and t > 100):
			break
		ground += V * math.cos(gam) * RE / r * dt                # ground distance flown
		k1 = deriv(s, sig)
		k2 = deriv(s + dt / 2 * k1, sig)
		k3 = deriv(s + dt / 2 * k2, sig)
		k4 = deriv(s + dt * k3, sig)
		s = s + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
		t += dt
	r, lon, lat, V, gam, psi = s
	gc, cr = track(lat0, lon0, psi0, lat, lon)
	out.update(t=t, h=r - RE, mach=mach, down=ground, gc=gc, cross=cr, dpsi=dpsi_deg, alpha_mode=alpha_mode,
	           lat=math.degrees(lat), lon=math.degrees(lon))
	for k, q in (("nose", out["q_nose"]), ("le", out["q_le"])):
		out["T_" + k] = (q / (EMIS * W.SIGMA)) ** 0.25
	if record:
		out["hist"] = np.array(hist)
	return out


def fly_to_range(veh, target=11988e3, alpha_mode="maxld", alpha_fixed=None, lo=1.0, hi=4.0, **kw):
	"""the drag factor that lands the entry at the target ground distance (bisection), and that flight"""
	o = fly(veh, alpha_mode, f_drag=lo, alpha_fixed=alpha_fixed, **kw)
	if o["down"] < target:
		return lo, o                                          # out of reach: the longest glide
	for _ in range(14):
		f = 0.5 * (lo + hi)
		o = fly(veh, alpha_mode, f_drag=f, alpha_fixed=alpha_fixed, **kw)
		if o["down"] > target:
			lo = f
		else:
			hi = f
	return f, o


def fly_to_range_alpha(veh, target=11988e3, f_drag=1.3, m_hi=12.0, m_lo=6.0, lo=0.0, hi=40.0, **kw):
	"""range control by angle of attack instead of by diving: the alpha flown down to Mach m_hi (easing to the best
	L/D by m_lo) that lands at the target ground distance, at the HL-20's drag factor (bisection)"""
	o = fly(veh, "sched", f_drag=f_drag, alpha_fixed=(hi, m_hi, m_lo), **kw)
	if o["down"] > target:
		return hi, o                                          # cannot shed enough energy this way
	for _ in range(12):
		a = 0.5 * (lo + hi)
		o = fly(veh, "sched", f_drag=f_drag, alpha_fixed=(a, m_hi, m_lo), **kw)
		if o["down"] > target:
			lo = a
		else:
			hi = a
	return a, o


def comparison(out=os.path.join(ROOT, "results", "waverider", "comparison.json"), r_le=0.040):
	"""everything README 22 reports: the nominal flights to the 6-DOF return's landing distance, the footprints,
	the leading-edge radius trade"""
	import json
	res = {"runs": {}, "footprints": [], "radius": []}
	hl = HL20()
	o = fly(hl, "flown", f_drag=1.3, record=True)
	res["runs"]["hl"] = {"label": "HL-20 demonstrator (0.10 m nose)", "hist": o.pop("hist").tolist(), "sum": o}
	w = W.Waverider(r_le=r_le)
	wv = WaveriderVehicle(w)
	a, o = fly_to_range_alpha(wv, record=True)
	o["alpha_hi"] = a
	res["runs"]["wr_b"] = {"label": "waverider, %.0f mm edges" % (r_le * 1e3), "hist": o.pop("hist").tolist(), "sum": o}
	w10 = W.Waverider(r_le=0.010)
	a, o = fly_to_range_alpha(WaveriderVehicle(w10), record=True)
	o["alpha_hi"] = a
	res["runs"]["wr"] = {"label": "waverider, 10 mm edges", "hist": o.pop("hist").tolist(), "sum": o}
	print("nominal flights done", flush=True)
	# best L/D against Mach: the HL-20's tables; the waverider's at the heights it flies each Mach (nominal run)
	H = np.array(res["runs"]["wr_b"]["hist"])
	hl_ld = [float((hl.CL[i] / hl.CD[i]).max()) for i in range(len(MACHS))]
	wr_ld, wr_inv = [], []
	w0 = W.Waverider(r_le=1e-6)
	for i, m in enumerate(MACHS):
		h = float(np.interp(m, H[::-1, 3], H[::-1, 1]))
		rho, T, a_ = W.atmosphere(h)
		wr_ld.append(max(wv.w.coeffs(m, al, rho, T, m * a_, "wedge")[2] for al in np.arange(-2, 16.1, 1.0)))
		wr_inv.append(max(w0.coeffs(m, al, None, None, None, "wedge")[2] for al in np.arange(-2, 16.1, 1.0)))
	res["hl_tab"] = {"mach": MACHS.tolist(), "ld": hl_ld, "ld15": hl_ld[list(MACHS).index(15.0)]}
	res["wr_tab"] = {"mach": MACHS.tolist(), "ld": wr_ld, "ld_inv": wr_inv}
	# footprints: drag factors and heading offsets
	for key, veh, mode, af in (("hl", hl, "flown", None), ("wr_b", wv, "sched", (25.0, 12.0, 6.0))):
		pts = []
		for f in (1.0, 1.3, 1.8, 2.6):
			for dpsi in (0.0, 20.0, 40.0, 60.0, 80.0, 100.0):
				o = fly(veh, mode, dpsi_deg=dpsi, f_drag=f, alpha_fixed=af)
				pts.append((o["down"], abs(o["cross"])))
		res["footprints"].append((key, res["runs"][key]["label"], pts))
		print("footprint", key, "max crossrange %.0f km" % (max(p[1] for p in pts) / 1e3), flush=True)
	# the radius trade, range controlled by alpha
	for r in (0.005, 0.010, 0.020, 0.040, 0.080, 0.150):
		wr = W.Waverider(r_le=r)
		a, o = fly_to_range_alpha(WaveriderVehicle(wr))
		res["radius"].append((r, W.best_ld(wr)[0], o["T_nose"], o["T_le"], o["q_nose"], o["nmax"], o["Q_nose"], o["down"], a))
		print("radius %.0f mm: L/D %.2f, T_nose %.0f K, T_le %.0f K, %.2f g, ground %.0f km" % (r * 1e3, res["radius"][-1][1], o["T_nose"], o["T_le"], o["nmax"], o["down"] / 1e3), flush=True)
	os.makedirs(os.path.dirname(out), exist_ok=True)
	json.dump(res, open(out, "w"))
	return res


if __name__ == "__main__":
	comparison()
