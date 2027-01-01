"""ctypes binding of the waverider's flight software from Mach 2.5 to the stop (TAEM, approach and landing) (fsw/wr_alg.c -> build/mil/libwr_alg.so).
The structures mirror wr_alg.h; their sizes are checked against the library's at load time. load_vehicle() fills the
onboard aerodynamic tables from the vehicle model (lv/wr_vehicle.py), as a configuration file would on board."""
import ctypes
import math
import os

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
LIB = os.path.join(ROOT, "build", "mil", "libwr_alg.so")
D, I = ctypes.c_double, ctypes.c_int
N_SURF, N_A, N_M, N_REF = 5, 17, 10, 16
ALPHA_GRID = np.arange(-4.0, 28.01, 2.0)
MACH_GRID = np.array([0.2, 0.4, 0.6, 0.8, 0.95, 1.1, 1.5, 2.0, 2.5, 3.0])
MODES = ["ACQ", "STURN", "HAC", "OGS", "PREFLARE", "IGS", "FLARE", "DEROTATE", "ROLLOUT", "STOPPED"]
CACHE = os.path.join(ROOT, "results", "cache", "wr_onboard_tables.npz")


class Sensors(ctypes.Structure):
	_fields_ = [("t", D), ("pos", D * 3), ("vel", D * 3), ("phi", D), ("theta", D), ("psi", D), ("w", D * 3), ("vtas", D), ("qbar", D),
	            ("alpha", D), ("beta", D), ("mach", D), ("h_radar", D), ("wow_main", I), ("wow_nose", I)]


TELEM = ["h_ref", "hdot_cmd", "gam_cmd", "gam", "q_cmd", "phi_cmd", "p_cmd", "r_cmd", "de", "de_i", "de_q", "de_a", "da", "dr", "sb", "bf",
         "v_eas", "h_mg", "ma", "mde", "alpha_cmd", "rtg", "e_ref", "e_err", "n_cmd", "side"]


class Commands(ctypes.Structure):
	_fields_ = [("surf", D * N_SURF), ("gear", D), ("brake", D), ("steer", D), ("mode", I), ("alloc_sat", I)] + [(n, D) for n in TELEM]


_P = ["mass", "ixx", "iyy", "izz", "ixz", "sref", "bref", "cref", "xg_b", "zg_b", "wheelbase"]
_T = ["cm_a", "cm_de", "cm_bf", "cl_da", "cn_da", "cl_dr", "cn_dr", "cl_b", "cn_b", "c_lift"]
_G = ["gam_ogs", "x_ogs", "gam_igs", "x_igs", "r_pf", "v_ref", "k_wind", "tau_flare", "hdot_td", "h_gear", "theta_max", "phi_max",
      "phi_max_low", "h_low", "alpha_max", "alpha0", "cl_alpha",
      "sas", "ma_des", "k_q", "ki_q", "k_gam", "k_h", "k_th", "q_max", "mde_min", "de0",
      "bf0", "bf_min", "bf_max", "k_bf", "de_trim", "bf_rate",
      "k_v", "ki_v", "sb_min", "sb_max", "sb_flare", "sb_rate", "v_td", "a_dec", "x_td",
      "k_y", "k_yd", "k_phi", "p_max", "k_p", "k_r", "k_beta", "w_da", "w_dr", "k_dc", "h_decrab", "beta_max",
      "derot_rate", "elev_rollout", "decel", "k_brake", "ki_brake", "k_ys", "k_yds", "k_psis", "k_rg", "k_nws", "qbar_min", "tau_rdot"]
_TA = ["r_hac", "x_hx", "hac_side", "phi_taem", "k_chi", "k_rad", "k_radd", "k_hh", "hdot_lim", "k_gt", "n_max", "k_al", "alpha_hi",
       "alpha_lo", "qbar_lo", "qbar_hi", "k_qb", "sb_nom", "k_sbe", "de_sturn", "de_sturn_off", "de_low", "t_lead_hac", "sb0", "p_taem",
       "tau_wind", "dn_max", "q_taem", "x_mep", "f_mep", "de_mep", "r_mep", "k_p_sup"]


class Params(ctypes.Structure):
	_fields_ = ([(n, D) for n in _P] + [(n, (D * N_A) * N_M) for n in _T] + [(n, D) for n in _G] + [("taem", D)] +
	            [(n, D * N_REF) for n in ("ref_r", "ref_h", "ref_e")] + [(n, D) for n in _TA] + [("m_kp", D * 2), ("alpha_mld", D * N_M), ("tau_qc", D)])


def onboard_tables(V, T=None):
	"""the onboard model: derivatives about the landing CG at the trimmed elevon (body flap 0), free air, sea level,
	over the flight software's Mach grid"""
	_, cg, _ = V.mass_properties(("orbital-engine propellant",))
	key = "%s|%s|%.5f" % (V.aero_key(), ",".join("%g" % m for m in MACH_GRID), cg[0])
	if os.path.exists(CACHE):
		z = dict(np.load(CACHE))
		if str(z.get("key", "")) == key:
			return z
	T = V.build_tables(False) if T is None else T
	out = {n: np.zeros((N_M, N_A)) for n in _T}
	for j, M in enumerate(MACH_GRID):
		vel = M * 340.29
		Re = V.reynolds(1.225, vel)
		for k, a in enumerate(ALPHA_GRID):
			de = V.trim_elevon(T, M, a, cg, Re=Re)
			if not np.isfinite(de):
				de = float(np.clip(15.0 if a > 10 else -5.0, -30, 30))
			base = {"ell": de, "elr": de, "bf": 0.0}

			def c(da=0.0, b=0.0, dd=0.0, dr=0.0, dbf=0.0, dal=0.0):
				d = {"ell": de + dd + da, "elr": de + dd - da, "bf": dbf, "rul": dr, "rur": dr}
				return V.cm_about(V.coeffs(T, M, a + dal, b, d, Re=Re), cg)
			c0 = c()
			out["cm_a"][j, k] = (c(dal=0.5)[4] - c(dal=-0.5)[4]) / math.radians(1.0)
			out["cm_de"][j, k] = (c(dd=1.0)[4] - c(dd=-1.0)[4]) / 2.0
			out["cm_bf"][j, k] = (c(dbf=1.0)[4] - c(dbf=-1.0)[4]) / 2.0
			ca = (c(da=1.0) - c(da=-1.0)) / 2.0
			cr = (c(dr=1.0) - c(dr=-1.0)) / 2.0
			cb = (c(b=0.5) - c(b=-0.5)) / math.radians(1.0)
			out["cl_da"][j, k], out["cn_da"][j, k] = ca[3], ca[5]
			out["cl_dr"][j, k], out["cn_dr"][j, k] = cr[3], cr[5]
			out["cl_b"][j, k], out["cn_b"][j, k] = cb[3], cb[5]
			out["c_lift"][j, k] = V.lift_drag(c0, a)[0]
	os.makedirs(os.path.dirname(CACHE), exist_ok=True)
	np.savez(CACHE, key=key, **out)
	return out


class LandingSoftware:
	def __init__(self):
		if not os.path.exists(LIB):
			raise SystemExit("flight software library missing: run ./build.sh")
		self.lib = lib = ctypes.CDLL(LIB)
		sz = (I * 4)()
		lib.WR_Sizes(sz)
		for name, cls, n in (("WrSensors", Sensors, sz[0]), ("WrCommands", Commands, sz[1]), ("WrParams", Params, sz[2])):
			if ctypes.sizeof(cls) != n:
				raise SystemExit("%s: Python copy %d bytes, library %d: lv/wrfsw.py is out of date" % (name, ctypes.sizeof(cls), n))
		self.state = ctypes.create_string_buffer(sz[3])
		self.p, self.s, self.c = Params(), Sensors(), Commands()
		lib.WR_Defaults(ctypes.byref(self.p))
		lib.WR_Init(self.state)
		lib.WR_PitchSchedule.argtypes = [ctypes.POINTER(Params), D, D, D, ctypes.POINTER(D), ctypes.POINTER(D)]

	def load_vehicle(self, V, T=None, prop_left=2.0):
		p = self.p
		M, cg, In = V.mass_properties(("orbital-engine propellant",))
		M += prop_left                                # a reserve of a few kg near the CG: the CG moves under 2 mm
		p.mass, p.ixx, p.iyy, p.izz, p.ixz = M, In[0, 0], In[1, 1], In[2, 2], In[0, 2]
		p.sref, p.bref, p.cref = V.S_REF, V.B_REF, V.C_REF
		# body axes (x forward, z down) from the structural frame (x aft, z up)
		p.xg_b = -(V.GEAR["main"][0] - cg[0])
		p.zg_b = -(V.GEAR["main"][2] - cg[2])
		p.wheelbase = V.GEAR["main"][0] - V.GEAR["nose"][0]
		tb = onboard_tables(V, T)
		for n in _T:
			for j in range(N_M):
				getattr(p, n)[j][:] = list(tb[n][j])
		return tb

	def set(self, **kw):
		for k, v in kw.items():
			setattr(self.p, k, v)

	def schedule(self, qbar, alpha, mach):
		mde, ma = D(), D()
		self.lib.WR_PitchSchedule(ctypes.byref(self.p), qbar, alpha, mach, ctypes.byref(mde), ctypes.byref(ma))
		return mde.value, ma.value

	def step(self):
		self.lib.WR_Step(self.state, ctypes.byref(self.p), ctypes.byref(self.s), ctypes.byref(self.c))
		return self.c


# ------------------------------------------------------------------ entry (step 22: fsw/wr_ent.c, same library)
WE_N_V, WE_N_A, WE_N_JET = 16, 11, 12
ENTRY_MODES = ["PRE", "GLIDE", "TRANS", "DONE"]
ENTRY_A = np.arange(0.0, 30.01, 3.0)
ENTRY_CACHE = os.path.join(ROOT, "results", "cache", "wr_entry_tables.npz")
# the I-load speeds [m/s]: dense at the low end, where the supersonic trim changes fast (Mach 2.5 to 3)
ENTRY_V = np.array([760.0, 800.0, 850.0, 920.0, 1000.0, 1100.0, 1250.0, 1450.0, 1700.0, 2000.0, 2500.0, 3100.0, 3800.0, 4800.0, 6200.0, 7600.0])
# jet select (as the HL-20's, the same layout): +roll: left up-force + right down-force (pitch cancels); -roll;
# +pitch (nose up): both down-force pairs; -pitch; +yaw (nose right): right outboard-force jets; -yaw
JET_GROUPS = [[6, 1, 9, 4], [0, 7, 3, 10], [1, 7, 4, 10], [0, 6, 3, 9], [2, 5, -1, -1], [8, 11, -1, -1]]


def entry_alpha(v):
	"""the entry angle-of-attack profile (I-load) [deg] against Earth-relative speed: 26 deg while fast (high drag
	coefficient: the drag the guidance asks for comes higher up, where the air is thinner and the nose cooler), 12 deg
	(L/D ~2.3) by 1.3 km/s, so that the transition still has drag to modulate without banking so far that the heading
	runs away between reversals, then the TAEM reference's 4.5 deg at its interface (760 m/s)"""
	return float(np.interp(v, [760.0, 1300.0, 3000.0, 8000.0], [4.5, 12.0, 26.0, 26.0]))


def entry_mach(v):
	"""the Mach number the I-loads are computed at: Earth-relative speed over a nominal speed of sound (~300 m/s from
	30 to 70 km)"""
	return max(v / 302.0, 2.5)


class EntrySensors(ctypes.Structure):
	_fields_ = [("t", D), ("lat", D), ("lon", D), ("h", D), ("v_ned", D * 3), ("phi", D), ("theta", D), ("psi", D), ("w", D * 3), ("f_b", D * 3)]


class EntryCommands(ctypes.Structure):
	_fields_ = [("surf", D * N_SURF), ("jet_on", D * WE_N_JET), ("mode", I), ("reversals", I)] + [(n, D) for n in (
		"alpha", "beta", "sigma", "alpha_cmd", "sigma_cmd", "v", "gam", "hdot", "drag", "lift", "qbar", "heat", "d_ref", "hdot_ref", "ld_cmd",
		"k_range", "range", "dpsi")] + [("tau", D * 3)] + [(n, D) for n in ("w_roll", "w_pitch", "w_yaw", "da", "da_lim", "jet_imp")]


_EV = ["v_tab", "alpha_tab", "ld_tab", "cd_tab", "de_trim", "cm_de", "cl_da", "cn_da", "cn_dr"]
_EG = ["sig0", "d_c", "v_tr", "v_end", "h_end", "qbar_T", "q_max", "k_sg", "r_nose", "n_max", "h_scale", "wn", "wn_tr", "zeta", "d_pre", "hdot_pre", "k_lo", "k_hi",
       "sig_max", "db_hi", "db_lo", "v_db_hi", "v_db_lo", "dt_guid", "alpha_rate", "qbar_max", "g_min", "tr_lo", "tr_hi", "ki_drag", "i_drag_max",
       "h_pre", "k_sig", "sigdot_max", "k_alpha", "ki_alpha", "k_beta"]


class EntryParams(ctypes.Structure):
	_fields_ = ([(n, D) for n in ("mass", "ixx", "iyy", "izz", "sref", "bref", "cref", "jet_f")] + [("jet_m", (D * 3) * WE_N_JET)] +
	            [(n, D) for n in ("rw_lat", "rw_lon", "rw_hdg", "x_hx", "r_taem", "r_hac")] + [(n, D * WE_N_V) for n in _EV] +
	            [("a_tab", D * WE_N_A), ("c_drag", D * WE_N_A), ("bf_trim", D)] + [(n, D) for n in _EG] +
	            [("k_w", D * 3), ("q_roll", D * 2), ("q_pitch", D * 2)] + [(n, D) for n in ("db_rate", "t_min_on", "da_max", "ki_w", "tau_i_max", "f_ay")] +
	            [("sigdot_lo", D), ("v_sig", D * 2), ("v_rud", D * 2), ("dr_max", D), ("sb_nom", D), ("v_sb", D * 2), ("grp", (I * 4) * 6)])


def entry_tables(V, T=None, cg=None, bf=-20.0):
	"""the entry I-loads from the vehicle model (cached): against speed (ENTRY_V, 760 to 7,600 m/s) along the alpha
	profile, at Mach entry_mach(v): trimmed L/D and drag coefficient, the elevon trim with the body flap at bf, and per
	degree about that trim the pitch (both elevons), roll and yaw (aileron: elevons opposite) and yaw (both rudders)
	coefficients; against alpha (0..30 deg, Mach 10), the drag coefficient the dynamic pressure is estimated from"""
	cg = V.mass_properties(("orbital-engine propellant",))[1] if cg is None else cg
	key = "%s|%s|%s|%.4f|%.1f" % (V.aero_key(), [entry_alpha(v) for v in ENTRY_V], list(ENTRY_V), cg[0], bf)
	if os.path.exists(ENTRY_CACHE):
		z = np.load(ENTRY_CACHE)
		if str(z["key"]) == key:
			return {k: z[k] for k in z.files if k != "key"}
	T = V.build_tables(False) if T is None else T
	co = lambda M, a, d: V.cm_about(V.coeffs(T, M, a, 0.0, d), cg)

	def ld(c, a):
		ar = math.radians(a)
		return -c[2] * math.cos(ar) + c[0] * math.sin(ar), -c[0] * math.cos(ar) - c[2] * math.sin(ar)
	vs = ENTRY_V
	out = {k: np.zeros(WE_N_V) for k in _EV}
	out["v_tab"] = vs
	for k, v in enumerate(vs):
		a, M = entry_alpha(v), entry_mach(v)
		de = V.trim_elevon(T, M, a, cg, bf=bf)
		d0 = {"ell": de, "elr": de, "bf": bf}
		c0 = co(M, a, d0)
		ce = (co(M, a, dict(d0, ell=de + 1, elr=de + 1)) - co(M, a, dict(d0, ell=de - 1, elr=de - 1))) / 2.0
		ca = (co(M, a, dict(d0, ell=de + 1, elr=de - 1)) - co(M, a, dict(d0, ell=de - 1, elr=de + 1))) / 2.0
		cr = (co(M, a, dict(d0, rul=1.0, rur=1.0)) - co(M, a, dict(d0, rul=-1.0, rur=-1.0))) / 2.0
		cl, cd = ld(c0, a)
		out["alpha_tab"][k], out["ld_tab"][k], out["cd_tab"][k], out["de_trim"][k] = a, cl / cd, cd, de
		out["cm_de"][k], out["cl_da"][k], out["cn_da"][k], out["cn_dr"][k] = ce[4], ca[3], ca[5], cr[5]
	out["a_tab"] = ENTRY_A
	out["c_drag"] = np.array([ld(co(10.0, a, {"ell": V.trim_elevon(T, 10.0, a, cg, bf=bf), "elr": V.trim_elevon(T, 10.0, a, cg, bf=bf), "bf": bf}), a)[1]
	                          for a in ENTRY_A])
	os.makedirs(os.path.dirname(ENTRY_CACHE), exist_ok=True)
	np.savez(ENTRY_CACHE, key=key, **out)
	return out


class EntrySoftware:
	def __init__(self):
		if not os.path.exists(LIB):
			raise SystemExit("flight software library missing: run ./build.sh")
		self.lib = lib = ctypes.CDLL(LIB)
		sz = (I * 4)()
		lib.WE_Sizes(sz)
		for name, cls, n in (("WeSensors", EntrySensors, sz[0]), ("WeCommands", EntryCommands, sz[1]), ("WeParams", EntryParams, sz[2])):
			if ctypes.sizeof(cls) != n:
				raise SystemExit("%s: Python copy %d bytes, library %d: lv/wrfsw.py is out of date" % (name, ctypes.sizeof(cls), n))
		self.state = ctypes.create_string_buffer(sz[3])
		self.p, self.s, self.c = EntryParams(), EntrySensors(), EntryCommands()
		lib.WE_Defaults(ctypes.byref(self.p))
		lib.WE_Init(self.state)
		lib.WE_RangePredict.restype = D
		lib.WE_RangePredict.argtypes = [ctypes.POINTER(EntryParams), D, D, D]

	def load_vehicle(self, V, mass, runway, T=None):
		p = self.p
		m_, cg, In = V.mass_properties(("orbital-engine propellant",))
		p.mass, p.ixx, p.iyy, p.izz = mass, In[0, 0], In[1, 1], In[2, 2]
		p.sref, p.bref, p.cref, p.jet_f = V.S_REF, V.B_REF, V.C_REF, V.RCS_F
		for j, (_, _, m) in enumerate(V.rcs_torques(cg)):
			p.jet_m[j][:] = list(m)
		for g in range(6):
			p.grp[g][:] = JET_GROUPS[g]
		p.rw_lat, p.rw_lon, p.rw_hdg = math.radians(runway["lat"]), math.radians(runway["lon"]), math.radians(runway["heading"])
		E = entry_tables(V, T, cg, p.bf_trim)
		for n in _EV + ["a_tab", "c_drag"]:
			getattr(p, n)[:] = list(E[n])
		return E

	def set(self, **kw):
		for k, v in kw.items():
			setattr(self.p, k, v)

	def range_predict(self, v, k=1.0, vrot=0.0):
		return self.lib.WE_RangePredict(ctypes.byref(self.p), v, k, vrot)

	def step(self):
		self.lib.WE_Step(self.state, ctypes.byref(self.p), ctypes.byref(self.s), ctypes.byref(self.c))
		return self.c
