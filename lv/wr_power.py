#!/usr/bin/env python3
"""Chapter 29: the waverider's electrical power. From the surfaces' hinge moments to the battery's state of charge.

  1. Hinge moments of the five surfaces along the logged nominal return (results/wr_ent/wr_entry.csv, entry at 2 Hz;
     results/wr_ent/wr_terminal.csv, TAEM and landing at 10 Hz): Newtonian pressure on the flaps above Mach 3,
     linear supersonic theory down to Mach 1.2, plain-flap hinge coefficients below Mach 0.8, blended between.
  2. An electromechanical actuator per surface: brushless DC motor, gearbox, drive. Sized here from the hinge moments and
     the 60 deg/s rate limit of the flight model; its torque-speed line depends on the bus voltage.
  3. The loads, unit by unit, in each mission mode; the 28 V bus through a power distribution unit (PDU) of latching
     current limiters (LCLs).
  4. The battery: 18650 Li-ion cells, 8 in series, two half-packs in parallel, an equivalent circuit per cell (open-
     circuit voltage against state of charge, a series resistance and one RC pair, all temperature dependent).
  5. The mission from the pad to half an hour after the stop; how long the vehicle can stay in orbit.

Every unit power, every coefficient and every timeline length is ASSUMED and named below.

  python3 lv/wr_power.py          # tables; docs/wr_pwr_*.png
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import wr_vehicle as V  # noqa: E402

DOCS = os.path.join(ROOT, "docs")
D2R = math.pi / 180.0

# ------------------------------------------------------------------------------------------------ surfaces
C_FLAP = V.LENGTH - V.X_HINGE                    # 0.22 m
SURFS = {                                        # area [m2], chord [m]
	"ell": ((V.FLAPS["ell"][1] - V.FLAPS["ell"][0]) * C_FLAP, C_FLAP),
	"elr": ((V.FLAPS["elr"][1] - V.FLAPS["elr"][0]) * C_FLAP, C_FLAP),
	"bf": ((V.FLAPS["bf"][1] - V.FLAPS["bf"][0]) * C_FLAP, C_FLAP),
}
_rud_c = V.FIN["rud"] * 0.5 * (V.FIN["c_root"] + V.FIN["c_tip"])
SURFS["rul"] = SURFS["rur"] = (_rud_c * V.FIN["h"], _rud_c)
THETA_LOWER = 10.8                               # the lower surface at the flaps faces the flow at alpha + 10.8 deg
CP_MAX = 1.83                                    # modified Newtonian stagnation pressure coefficient
CH_A, CH_D = -0.25, -0.55                        # subsonic plain-flap hinge coefficients [1/rad] (ASSUMED, typical)
X_CP = 0.50                                      # centre of pressure on the flap above Mach 1.2, fraction of chord


def flap_pressure_cp(theta, mach):
	"""windward pressure coefficient on a surface inclined theta [rad] to the flow"""
	th = max(theta, 0.0)
	newton = CP_MAX * math.sin(th) ** 2
	if mach >= 3.0:
		return newton
	lin = 2.0 * th / math.sqrt(max(mach * mach - 1.0, 0.44))   # Ackeret (limited near Mach 1)
	if mach <= 1.2:
		return lin
	w = (mach - 1.2) / 1.8
	return (1 - w) * lin + w * newton


def hinge_moment(name, defl, alpha, beta, mach, qbar):
	"""hinge moment [N m], positive = trailing edge up (it opposes a positive, trailing-edge-down deflection)"""
	S, c = SURFS[name]
	d = defl * D2R
	if name in ("ell", "elr", "bf"):
		a_loc = (alpha + THETA_LOWER) * D2R
		shadow = 1.0
	else:                                        # rudders: positive trailing edge left; sideslip gives the local angle
		a_loc = (-beta if name == "rur" else beta) * D2R
		shadow = min(max((6.0 - mach) / 2.0, 0.0), 1.0)         # in the lee above Mach 6, fully out at Mach 4 (26.4)
	ch_sub = CH_A * a_loc + CH_D * d
	h_sub = -ch_sub * qbar * S * c
	if name in ("ell", "elr", "bf"):
		h_sup = flap_pressure_cp(a_loc + d, mach) * qbar * S * X_CP * c
	else:
		h_sup = math.copysign(flap_pressure_cp(abs(a_loc + d), mach), a_loc + d) * qbar * S * X_CP * c
	if mach <= 0.8:
		h = h_sub
	elif mach >= 1.2:
		h = h_sup
	else:
		w = (mach - 0.8) / 0.4
		h = (1 - w) * h_sub + w * h_sup
	return h * shadow


# ------------------------------------------------------------------------------------------------ the actuator (EMA)
class EMA:
	"""brushless DC motor, gearbox, drive. Sized so that at the minimum bus voltage it holds STALL_MARGIN x the largest
	hinge moment and moves at the rate limit against RATE_LOAD x that moment."""
	STALL_MARGIN, RATE_LOAD = 1.5, 0.5
	V_MIN = 24.0                                 # the bus at the end of discharge, cold [V]
	ETA_G, ETA_D = 0.75, 0.92                    # gearbox; drive (inverter)
	R_W = 0.60                                   # motor winding resistance, line to line [ohm]
	P_STBY = 4.0                                 # drive electronics, powered [W]

	def __init__(self, h_max, rate=V.ACT["rate"]):
		self.h_max = h_max
		w_s = rate * D2R                         # surface rate [rad/s]
		h_r = self.RATE_LOAD * h_max
		# choose the gear ratio N and the motor constant k (= Kt = Ke in SI) so that: at V_MIN, the stall current (limited
		# by the drive to I_MAX) gives STALL_MARGIN * h_max, and the speed at h_r is the rate
		best = None
		for N in np.arange(40.0, 400.0, 5.0):
			for k in np.arange(0.010, 0.200, 0.001):
				i_st = self.STALL_MARGIN * h_max / (N * self.ETA_G * k)
				if i_st > 12.0:
					continue
				i_r = h_r / (N * self.ETA_G * k)
				w_m = (self.V_MIN - i_r * self.R_W) / k
				if w_m / N < w_s:
					continue
				score = i_st                             # the smallest motor current that does the job
				if best is None or score < best[0]:
					best = (score, N, k, i_st)
		_, self.N, self.k, self.i_max = best

	def rate_limit(self, v_bus, h):
		"""the surface rate [deg/s] the actuator can reach against hinge moment h at bus voltage v_bus"""
		i = abs(h) / (self.N * self.ETA_G * self.k)
		return max((v_bus - i * self.R_W) / self.k / self.N, 0.0) / D2R

	def power(self, h, rate_dps, powered=True):
		"""electrical power [W] from the bus. h: hinge moment, rate: surface rate; the motor holds the load with current
		(no brake), and power it could regenerate when the load drives it is dumped, not returned"""
		if not powered:
			return 0.0
		w_m = abs(rate_dps) * D2R * self.N
		aiding = h * rate_dps > 0                    # moment positive (TE up) while moving TE up: the air drives it
		t_m = abs(h) / (self.N * self.ETA_G) if not aiding else abs(h) * self.ETA_G / self.N
		i = min(t_m / self.k, self.i_max)
		p_mech = 0.0 if aiding else t_m * w_m
		return self.P_STBY + (i * i * self.R_W + p_mech) / self.ETA_D


# ------------------------------------------------------------------------------------------------ loads
# unit: (power [W], LCL channel). Powers at the unit's input, on the unregulated 28 V bus (each unit has its own DC/DC)
UNITS = {
	"flight computer A": (12.0, 1), "flight computer B": (12.0, 2),
	"flight computer, low-power mode": (4.0, 1),
	"IMU 1": (10.0, 3), "IMU 2": (10.0, 4), "IMU 3": (10.0, 5),
	"star tracker 1": (5.0, 6), "star tracker 2": (5.0, 7),
	"S-band receiver": (4.0, 8), "S-band transmitter": (28.0, 8),
	"recorder": (3.0, 9), "recorder standby": (1.0, 9),
	"air data and radar altimeter electronics": (8.0, 10), "radar altimeters (2)": (16.0, 10),
	"landing aid receiver": (6.0, 10),
	"PDU": (6.0, 0),
	"propellant heaters (tanks, lines, valves)": (20.0, 11), "battery heaters": (5.0, 11), "payload conditioning": (10.0, 12),
	"catalyst-bed heaters (12 jets)": (30.0, 13), "engine valve heater": (5.0, 13),
	"engine valves (2, open)": (24.0, 14),
}
JET_VALVE = 8.0                                  # per jet while open [W]
HARNESS = 0.02                                   # distribution losses, fraction of the load
PASS_MIN, PASSES_PER_DAY = 10.0, 4               # ground-station passes: transmitter on
RX_DUTY_HIBERNATE = 0.10                         # hibernation: the receiver listens 1 minute in 10

MODES = {
	"pad and ascent": ["flight computer A", "IMU 1", "IMU 2", "IMU 3", "S-band receiver", "recorder", "PDU"],
	"orbit, active": ["flight computer A", "IMU 1", "star tracker 1", "S-band receiver", "recorder standby", "PDU",
	                  "propellant heaters (tanks, lines, valves)", "battery heaters", "payload conditioning"],
	"orbit, hibernating": ["flight computer, low-power mode", "recorder standby", "PDU", "propellant heaters (tanks, lines, valves)",
	                       "battery heaters", "payload conditioning"],
	"deorbit preparation": ["flight computer A", "flight computer B", "IMU 1", "IMU 2", "IMU 3", "star tracker 1", "star tracker 2",
	                        "S-band receiver", "S-band transmitter", "recorder", "PDU", "propellant heaters (tanks, lines, valves)",
	                        "battery heaters", "payload conditioning", "catalyst-bed heaters (12 jets)", "engine valve heater"],
	"deorbit burn": ["flight computer A", "flight computer B", "IMU 1", "IMU 2", "IMU 3", "star tracker 1", "star tracker 2",
	                 "S-band receiver", "S-band transmitter", "recorder", "PDU", "propellant heaters (tanks, lines, valves)",
	                 "battery heaters", "payload conditioning", "catalyst-bed heaters (12 jets)", "engine valves (2, open)"],
	"coast to entry": ["flight computer A", "flight computer B", "IMU 1", "IMU 2", "IMU 3", "S-band receiver", "S-band transmitter",
	                   "recorder", "PDU", "propellant heaters (tanks, lines, valves)", "battery heaters", "payload conditioning",
	                   "catalyst-bed heaters (12 jets)"],
	"entry": ["flight computer A", "flight computer B", "IMU 1", "IMU 2", "IMU 3", "S-band receiver", "recorder", "PDU",
	          "battery heaters", "payload conditioning", "catalyst-bed heaters (12 jets)"],
	"TAEM and landing": ["flight computer A", "flight computer B", "IMU 1", "IMU 2", "IMU 3", "S-band receiver", "S-band transmitter",
	                     "recorder", "PDU", "air data and radar altimeter electronics", "landing aid receiver", "payload conditioning"],
	"after the stop": ["flight computer A", "S-band receiver", "S-band transmitter", "recorder", "PDU", "payload conditioning"],
}
EMA_ON = {"deorbit preparation", "deorbit burn", "coast to entry", "entry", "TAEM and landing"}
T_PAD, T_ASCENT = 900.0, 600.0                   # powered on the pad on internal power; launch to separation [s]
T_PREP, T_BURN, T_COAST, T_AFTER = 3600.0, 130.0, 1500.0, 1800.0


def mode_power(mode, extra=()):
	p = sum(UNITS[u][0] for u in MODES[mode]) + sum(extra)
	if mode in ("orbit, active", "orbit, hibernating"):
		p += UNITS["S-band transmitter"][0] * PASSES_PER_DAY * PASS_MIN / 1440.0
	if mode == "orbit, hibernating":
		p += UNITS["S-band receiver"][0] * RX_DUTY_HIBERNATE
	return p


# ------------------------------------------------------------------------------------------------ battery
CELL_AH, CELL_V, CELL_KG = 3.4, 3.6, 0.048       # an 18650 Li-ion NCA cell (ASSUMED, typical)
NS, NP = 8, 18                                   # 8 in series; 18 in parallel = two half-packs of 8s9p
SOC_TAB = np.array([0.0, 0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0])
OCV_TAB = np.array([3.00, 3.30, 3.45, 3.55, 3.62, 3.68, 3.74, 3.82, 3.91, 4.00, 4.08, 4.18])
R0_25, R1_25, TAU1 = 0.030, 0.015, 30.0          # cell: series resistance, RC pair [ohm], its time constant [s] at 25 C
R_FEED = 0.020                                   # battery to PDU and back (harness, connectors, the LCL) [ohm]
PACK_CP, PACK_G = 11.0 * 900.0, 0.35             # heat capacity [J/K]; conductance to the structure [W/K]
PACK_KG = 11.0


def r_factor(T):
	"""cell resistance relative to 25 C (Arrhenius-like: x 2 at 0 C, x 4 at -20 C)"""
	return math.exp(2800.0 * (1.0 / (T + 273.15) - 1.0 / 298.15))


class Battery:
	def __init__(self, soc=1.0, T=20.0):
		self.soc, self.v1, self.T = soc, 0.0, T
		self.Q = CELL_AH * 3600.0 * NP               # pack charge [C]

	def ocv(self):
		return NS * float(np.interp(self.soc, SOC_TAB, OCV_TAB))

	def step(self, p_load, dt, T_struct=15.0):
		"""a constant-power load for dt: solve for the current, then advance the state. Returns (bus voltage, current)"""
		k = r_factor(self.T)
		r0 = NS * R0_25 * k / NP + R_FEED
		r1 = NS * R1_25 * k / NP
		e = self.ocv() - self.v1
		disc = e * e - 4.0 * r0 * p_load
		i = (e - math.sqrt(max(disc, 0.0))) / (2.0 * r0)
		v = e - i * r0
		a = math.exp(-dt / TAU1)
		self.v1 = self.v1 * a + i * r1 * (1.0 - a)
		self.soc -= i * dt / self.Q
		heat = i * i * (r0 - R_FEED) + i * self.v1
		self.T += (heat - PACK_G * (self.T - T_struct)) * dt / PACK_CP
		return v, i


# ------------------------------------------------------------------------------------------------ the return, from the logs
def load_logs():
	e = np.genfromtxt(os.path.join(ROOT, "results", "wr_ent", "wr_entry.csv"), delimiter=",", names=True)
	t = np.genfromtxt(os.path.join(ROOT, "results", "wr_ent", "wr_terminal.csv"), delimiter=",", names=True)
	return e, t


def surface_series(log, kind):
	"""per surface: deflection [deg], rate [deg/s], hinge moment [N m], over the log's time"""
	tt = log["t"]
	out = {}
	for s in ("ell", "elr", "bf", "rul", "rur"):
		d = log[s] if kind == "entry" else log["pos_" + s]
		rate = np.gradient(d, tt)
		h = np.array([hinge_moment(s, d[k], log["alpha"][k], log["beta"][k], log["mach"][k], log["qbar"][k]) for k in range(len(tt))])
		out[s] = (d, rate, h)
	return out


def return_profile(emas, e, tl, se, st):
	"""the return as (t, load [W] without the EMAs, EMA power [W], mode) from the start of the deorbit preparation"""
	rows = []
	t0 = 0.0
	for mode, dur in (("deorbit preparation", T_PREP), ("deorbit burn", T_BURN), ("coast to entry", T_COAST)):
		n = int(dur / 10.0) + 1
		ema_p = sum(m.power(0.0, 0.0) for m in emas.values())
		for k in range(n):
			rows.append((t0 + k * dur / n, dur / n, mode_power(mode), ema_p, mode))
		t0 += dur
	for log, ser, mode, dt in ((e, se, "entry", 0.5), (tl, st, "TAEM and landing", 0.1)):
		tt = log["t"]
		for k in range(len(tt)):
			ema_p = sum(emas[s].power(ser[s][2][k], ser[s][1][k]) for s in emas)
			extra = []
			if mode == "entry":
				extra.append(JET_VALVE * log["jets_on"][k])
			else:
				if log["h"][k] < 1500.0:
					extra.append(UNITS["radar altimeters (2)"][0])
			rows.append((t0 + tt[k] - tt[0], dt, mode_power(mode, extra), ema_p, mode))
		t0 += tt[-1] - tt[0] + dt
	n = int(T_AFTER / 10.0)
	for k in range(n):
		rows.append((t0 + k * 10.0, 10.0, mode_power("after the stop"), 0.0, "after the stop"))
	return rows


T_ORBIT = 1.51 * 3600.0                         # one revolution at 300 km [s]


def fly_mission(rows_return, orbit_h, hibernate=True, soc0=1.0, T0=20.0, waveoff=False, scale=1.0, T_return=None):
	"""pad, ascent, orbit (orbit_h hours), then the return. waveoff: one deorbit preparation called off, one more
	revolution awake, then the return. scale: battery capacity factor. T_return: force the pack temperature at the
	start of the return (a failed heater). Returns rows t, p, v, i, soc, T, mode"""
	b = Battery(soc0, T0)
	b.Q *= scale
	out = []
	t = 0.0
	seg = [("pad and ascent", T_PAD + T_ASCENT, 30.0)]
	if orbit_h > 0:
		seg.append(("orbit, hibernating" if hibernate else "orbit, active", orbit_h * 3600.0, 60.0))
	if waveoff:
		seg += [("deorbit preparation", T_PREP, 30.0), ("orbit, active", T_ORBIT - T_PREP, 30.0)]
	for mode, dur, dt in seg:
		n = int(dur / dt)
		p = mode_power(mode) * (1 + HARNESS)
		for k in range(n):
			v, i = b.step(p, dt)
			out.append((t, p, v, i, b.soc, b.T, mode))
			t += dt
	if T_return is not None:
		b.T = T_return
	for (tr, dt, p, pe, mode) in rows_return:
		pt = (p + pe) * (1 + HARNESS)
		v, i = b.step(pt, dt, T_struct=b.T if T_return is not None else 15.0)
		out.append((t, pt, v, i, b.soc, b.T, mode))
		t += dt
	return out


def endurance(rows_return, hibernate, soc_end=0.20, **kw):
	lo, hi = 0.0, 120.0
	for _ in range(30):
		m = 0.5 * (lo + hi)
		r = fly_mission(rows_return, m, hibernate, **kw)
		if r[-1][4] >= soc_end:
			lo = m
		else:
			hi = m
	return lo


# ------------------------------------------------------------------------------------------------ figures
def plot_return(emas, e, tl, se, st, rows, fn):
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	fig, axs = plt.subplots(3, 2, figsize=(13.0, 9.0), sharex="col")
	cols = {"ell": "#2a6fb0", "elr": "#7fb3e0", "bf": "#c0392b", "rul": "#3c8d5a", "rur": "#8fd19e"}
	for j, (log, ser, title, tm) in enumerate(((e, se, "Entry (Mach 27.5 to 2.5)", 60.0), (tl, st, "TAEM and landing (Mach 2.5 to the stop)", 1.0))):
		tt = (log["t"] - log["t"][0]) / tm
		for s in ("ell", "elr", "bf", "rul", "rur"):
			axs[0, j].plot(tt, ser[s][0], color=cols[s], lw=1, label=s)
			axs[1, j].plot(tt, ser[s][2], color=cols[s], lw=1, label=s)
		p_ema = np.array([sum(emas[s].power(ser[s][2][k], ser[s][1][k]) for s in emas) for k in range(len(tt))])
		axs[2, j].plot(tt, p_ema, color="#333333", lw=1)
		axs[0, j].set_title(title, fontsize=10)
		axs[0, j].set_ylabel("deflection [deg]")
		axs[1, j].set_ylabel("hinge moment [N m]\n(+: trailing edge up)")
		axs[2, j].set_ylabel("five EMAs, electrical [W]")
		axs[2, j].set_xlabel("minutes from entry interface" if tm == 60 else "seconds from the TAEM interface")
		for a in axs[:, j]:
			a.grid(color="0.92")
	axs[0, 0].legend(ncol=5, fontsize=8, loc="upper right")
	fig.suptitle("The surfaces' hinge moments and what the actuators draw along the nominal return (lv/wr_power.py)", fontsize=11)
	fig.tight_layout()
	fig.savefig(fn, dpi=110)
	plt.close(fig)


def plot_mission(runs, fn):
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	fig, axs = plt.subplots(3, 1, figsize=(13.0, 8.5), sharex=True)
	for (label, r, col) in runs:
		a = np.array([(x[0], x[1], x[2], x[4], x[5]) for x in r])
		th = a[:, 0] / 3600.0
		axs[0].plot(th, a[:, 1], color=col, lw=1, label=label)
		axs[1].plot(th, 100 * a[:, 3], color=col, lw=1.4, label=label)
		axs[2].plot(th, a[:, 2], color=col, lw=1, label=label)
	axs[0].set_ylabel("bus load [W]")
	axs[1].set_ylabel("state of charge [%]")
	axs[1].axhline(20, color="0.5", ls="--", lw=0.8)
	axs[1].text(0.2, 22, "20 % reserve at the end", fontsize=8, color="0.4")
	axs[2].set_ylabel("bus voltage at the PDU [V]")
	axs[2].set_xlabel("hours from power-on on the pad")
	for a in axs:
		a.grid(color="0.92")
		a.legend(fontsize=8, loc="upper right")
	fig.suptitle("The whole mission on one battery: pad, orbit, deorbit, entry, landing, half an hour after the stop", fontsize=11)
	fig.tight_layout()
	fig.savefig(fn, dpi=110)
	plt.close(fig)


def main():
	e, tl = load_logs()
	se, st = surface_series(e, "entry"), surface_series(tl, "terminal")
	print("HINGE MOMENTS along the nominal return (N m; + trailing edge up)")
	hmax = {}
	for s in ("ell", "elr", "bf", "rul", "rur"):
		he, ht = se[s][2], st[s][2]
		k = np.argmax(np.abs(np.r_[he, ht]))
		where = "entry" if k < len(he) else "terminal"
		hmax[s] = float(np.abs(np.r_[he, ht]).max())
		print("  %-4s area %.4f m2 chord %.3f m: entry max %6.1f, terminal max %6.1f (peak in %s); rate max %5.1f deg/s"
		      % (s, SURFS[s][0], SURFS[s][1], np.abs(he).max(), np.abs(ht).max(), where, max(np.abs(se[s][1]).max(), np.abs(st[s][1]).max())))
	# one EMA design for the three flaps, one for the two rudders
	h_flap = max(hmax["ell"], hmax["elr"], hmax["bf"])
	h_rud = max(hmax["rul"], hmax["rur"])
	ef, er = EMA(h_flap), EMA(h_rud)
	emas = {"ell": ef, "elr": ef, "bf": ef, "rul": er, "rur": er}
	for lab, m in (("flap EMA", ef), ("rudder EMA", er)):
		print("%s: sized for %.1f N m; gear ratio %.0f, motor constant %.3f N m/A, drive current limit %.1f A; stall %.1f N m at %.0f V;"
		      " no-load rate %.0f deg/s at 28 V, %.0f at %.0f V" % (lab, m.h_max, m.N, m.k, m.i_max, m.STALL_MARGIN * m.h_max, m.V_MIN,
		                                                       m.rate_limit(28.0, 0.0), m.rate_limit(m.V_MIN, 0.0), m.V_MIN))
	rows = return_profile(emas, e, tl, se, st)
	a = np.array([(r[1], r[2], r[3]) for r in rows])
	modes = [r[4] for r in rows]
	print("LOADS by mode (W, at the units; +%.0f %% harness):" % (100 * HARNESS))
	for m in MODES:
		print("  %-22s %6.1f" % (m, mode_power(m)))
	for m in ("entry", "TAEM and landing"):
		sel = np.array([x == m for x in modes])
		print("  %s: EMAs mean %.1f W, peak %.1f W; total peak %.1f W; energy %.0f Wh" % (
			m, (a[sel, 2] * a[sel, 0]).sum() / a[sel, 0].sum(), a[sel, 2].max(), (a[sel, 1] + a[sel, 2]).max(), ((a[sel, 1] + a[sel, 2]) * a[sel, 0]).sum() / 3600))
	ret_wh = ((a[:, 1] + a[:, 2]) * a[:, 0]).sum() / 3600 * (1 + HARNESS)
	cells = NS * NP
	e_pack = cells * CELL_AH * CELL_V
	print("BATTERY: %d cells (%ds%dp as two %ds%dp half-packs), %.0f Wh nominal, cells %.1f kg of the %.1f kg pack (%.0f Wh/kg pack)"
	      % (cells, NS, NP, NS, NP // 2, e_pack, cells * CELL_KG, PACK_KG, e_pack / PACK_KG))
	print("  the return (deorbit preparation to 30 min after the stop) takes %.0f Wh" % ret_wh)
	out = {}
	for hib in (False, True):
		h = endurance(rows, hib)
		out[hib] = h
		print("  orbit %s: %.0f W -> longest stay in orbit with 20 %% left at the end: %.1f h (%.1f orbits)"
		      % ("hibernating" if hib else "active", mode_power("orbit, hibernating" if hib else "orbit, active") * (1 + HARNESS), h, h / 1.51))
	runs = []
	for hib, col in ((False, "#c0392b"), (True, "#2a6fb0")):
		r = fly_mission(rows, out[hib], hib)
		v = np.array([x[2] for x in r])
		T = np.array([x[5] for x in r])
		print("  %s, %.1f h in orbit: bus %.2f V at power-on, lowest %.2f V, end SOC %.0f %%, pack temperature %.1f to %.1f C"
		      % ("active" if not hib else "hibernating", out[hib], v[0], v.min(), 100 * r[-1][4], T.min(), T.max()))
		runs.append(("%s in orbit, %.1f h" % ("hibernating" if hib else "active", out[hib]), r, col))
	for hib in (False, True):
		h = endurance(rows, hib, waveoff=True)
		print("  with one wave-off (a deorbit preparation called off, one more revolution awake): %s %.1f h" % ("hibernating" if hib else "active", h))
	hw = endurance(rows, True, waveoff=True)
	for sc in np.arange(1.0, 1.6, 0.02):
		if endurance(rows, True, waveoff=True, scale=sc) >= 24.0:
			break
	print("  a full day hibernating, with the wave-off reserve: %.0f %% more capacity = about %.1f kg more pack" % (100 * (sc - 1), (sc - 1) * PACK_KG))
	rc = fly_mission(rows, 0.0, True, soc0=0.35, T_return=-10.0)
	vv = np.array([x[2] for x in rc])
	print("  cold case: the return started at 35 %% charge with the pack at -10 C (heater failed): lowest bus %.2f V, pack ends at %.1f C"
	      % (vv.min(), rc[-1][5]))
	print("PDU CHANNELS (latching current limiters; trip at the next standard class above 1.5 x the channel's peak current at 24 V):")
	chans = {}
	for u, (pw, ch) in UNITS.items():
		chans.setdefault(ch, []).append((u, pw))
	# one limiter per actuator: a jammed EMA trips its own channel, not the others (pitch and roll survive on the rest)
	for k, (nm, m) in enumerate((("left elevon EMA", ef), ("right elevon EMA", ef), ("body-flap EMA", ef), ("left rudder EMA", er), ("right rudder EMA", er))):
		chans[15 + k] = [("%s (drive limit %.1f A)" % (nm, m.i_max), m.P_STBY + 24.0 * m.i_max)]
	chans[20] = [("jet valves, left pod (6), 8 W each while open", 6 * JET_VALVE)]
	chans[21] = [("jet valves, right pod (6)", 6 * JET_VALVE)]
	for ch in sorted(chans):
		pk = max(p for u, p in chans[ch]) if ch in (8, 10, 1, 9) else sum(p for u, p in chans[ch])
		i = pk / 24.0
		cls = next(c for c in (0.5, 1.0, 2.0, 3.0, 5.0, 8.0, 10.0, 15.0) if c >= 1.5 * i)
		print("  LCL %2d  %-80s peak %5.1f W = %4.2f A -> class %.1f A" % (ch, ", ".join(u for u, p in chans[ch])[:80], pk, i, cls))
	plot_return(emas, e, tl, se, st, rows, os.path.join(DOCS, "wr_pwr_return.png"))
	plot_mission(runs, os.path.join(DOCS, "wr_pwr_mission.png"))
	return emas, rows, out


if __name__ == "__main__":
	main()
