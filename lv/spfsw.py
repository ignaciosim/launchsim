"""ctypes binding of the spaceplane's flight software from Mach 2.5 to the stop (fsw/sp_alg.c -> build/mil/libsp_alg.so):
TAEM, approach and landing. The structures mirror sp_alg.h; their sizes are checked against the library's at load time.
load_vehicle() fills the onboard aerodynamic tables from the vehicle model, as a configuration file would on board."""
import ctypes
import os

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
LIB = os.path.join(ROOT, "build", "mil", "libsp_alg.so")
D, I = ctypes.c_double, ctypes.c_int
N_SURF, N_A, N_M, N_REF = 7, 7, 7, 16
ALPHA_GRID = np.arange(0.0, 30.01, 5.0)
MACH_GRID = np.array([0.6, 0.9, 1.2, 1.5, 2.0, 2.5, 3.0])
MODES = ["ACQ", "STURN", "HAC", "OGS", "PREFLARE", "IGS", "FLARE", "DEROTATE", "ROLLOUT", "STOPPED"]
CACHE = os.path.join(ROOT, "results", "cache", "sp_onboard_tables.npz")


class Sensors(ctypes.Structure):
	_fields_ = [("t", D), ("pos", D * 3), ("vel", D * 3), ("phi", D), ("theta", D), ("psi", D), ("w", D * 3), ("vtas", D), ("qbar", D),
	            ("alpha", D), ("beta", D), ("mach", D), ("h_radar", D), ("wow_main", I), ("wow_nose", I)]


class Commands(ctypes.Structure):
	_fields_ = [("surf", D * N_SURF), ("gear", D), ("brake", D), ("steer", D), ("mode", I), ("alloc_sat", I)] + \
	           [(n, D) for n in ("h_ref", "hdot_cmd", "gam_cmd", "gam", "q_cmd", "phi_cmd", "de", "da", "dr", "ddf", "sb", "v_eas", "h_mg",
	                                                         "rtg", "e_ref", "e_err", "alpha_cmd", "n_cmd", "side")]


_P = ["mass", "ixx", "iyy", "izz", "sref", "bref", "cref", "xg_b", "zg_b"]
_T = ["cm_de", "cl_da", "cn_da", "cl_dr", "cn_dr", "cl_ddf", "cn_ddf", "cl_b", "cn_b", "c_lift"]
_G = ["gam_ogs", "x_ogs", "gam_igs", "x_igs", "r_pf", "v_ref", "tau_flare", "hdot_td", "h_gear", "theta_max", "phi_max", "phi_max_low", "h_low",
      "k_q", "ki_q", "k_gam", "k_h", "q_max", "k_v", "ki_v", "sb_min", "sb_max", "sb_flare", "sb_rate",
      "k_y", "k_yd", "k_phi", "p_max", "k_p", "k_r", "k_beta", "w_da", "w_dr", "w_ddf",
      "derot_rate", "elev_rollout", "decel", "k_brake", "ki_brake", "k_ys", "k_yds", "k_psis", "qbar_min", "alpha0", "cl_alpha", "k_th", "k_wind", "de0", "k_nws", "k_dc", "h_decrab", "beta_max"]
_TA = ["r_hac", "x_hx", "hac_side", "phi_taem", "k_chi", "k_rad", "k_radd", "k_hh", "hdot_lim", "k_gt", "n_max", "k_al", "alpha_hi",
       "alpha_lo_sub", "alpha_lo_sup", "qbar_lo", "qbar_hi", "k_qb", "m_trim", "de_trim", "k_sbt", "sb_nom", "k_sbe", "de_sturn",
       "de_sturn_off", "phi_sturn", "de_low", "t_lead_hac", "sb0", "p_taem", "tau_wind", "g_max", "k_rg"]


class Params(ctypes.Structure):
	_fields_ = [(n, D) for n in _P] + [(n, (D * N_A) * N_M) for n in _T] + [("alpha_mld", D * N_M)] + [(n, D) for n in _G] + \
	           [("taem", D)] + [(n, D * N_REF) for n in ("ref_r", "ref_h", "ref_e")] + [(n, D) for n in _TA]


class LandingSoftware:
	def __init__(self):
		if not os.path.exists(LIB):
			raise SystemExit("flight software library missing: run ./build.sh")
		self.lib = lib = ctypes.CDLL(LIB)
		sz = (I * 4)()
		lib.SP_Sizes(sz)
		for name, cls, n in (("SpSensors", Sensors, sz[0]), ("SpCommands", Commands, sz[1]), ("SpParams", Params, sz[2])):
			if ctypes.sizeof(cls) != n:
				raise SystemExit("%s: Python copy %d bytes, library %d: lv/spfsw.py is out of date" % (name, ctypes.sizeof(cls), n))
		self.state = ctypes.create_string_buffer(sz[3])
		self.p, self.s, self.c = Params(), Sensors(), Commands()
		lib.SP_Defaults(ctypes.byref(self.p))
		lib.SP_Init(self.state)
		lib.SP_Profile.argtypes = [ctypes.c_char_p, ctypes.POINTER(Params), D, ctypes.POINTER(D), ctypes.POINTER(D), ctypes.POINTER(D)]

	def load_vehicle(self, sp):
		"""vehicle data and the onboard aerodynamic tables, from lv/spaceplane.py"""
		p = self.p
		p.mass, (p.ixx, p.iyy, p.izz) = sp.MASS, sp.I_SP
		p.sref, p.bref, p.cref = sp.S_REF, sp.B_REF, sp.C_REF
		p.xg_b = -(sp.GEAR["main"][0] * sp.LENGTH - sp.X_CG)
		p.zg_b = -(sp.GEAR["z"] - sp.Z_CG)
		T = onboard_tables(sp)
		for n in _T:
			for j in range(N_M):
				getattr(p, n)[j][:] = list(T[n][j])
		p.alpha_mld[:] = list(T["alpha_mld"])
	def set(self, **kw):
		for k, v in kw.items():
			setattr(self.p, k, v)

	def step(self):
		self.lib.SP_Step(self.state, ctypes.byref(self.p), ctypes.byref(self.s), ctypes.byref(self.c))
		return self.c


def onboard_tables(sp):
	"""the onboard tables over (Mach, alpha), by finite differences of the full aerodynamic model about neutral elevons
	and a 10 deg speedbrake; cached (the Newtonian part is slow). Control derivatives per degree of the flight
	software's commands, sideslip derivatives per radian, lift coefficient, and the alpha of maximum L/D."""
	src = [os.path.join(ROOT, "lv", "spaceplane.py")]
	if os.path.exists(CACHE) and os.path.getmtime(CACHE) > max(os.path.getmtime(f) for f in src):
		z = np.load(CACHE)
		return {k: z[k] for k in z.files}
	tabs = sp.hypersonic_tables()
	base = {"bfll": 10.0, "bflr": 10.0, "bful": -10.0, "bfur": -10.0}

	def c(a, M, b=0.0, **d):
		dd = dict(base)
		dd.update(d)
		return sp.coeffs(a, b, dd, M, tabs=tabs)
	T = {n: np.zeros((N_M, N_A)) for n in _T}
	T["alpha_mld"] = np.zeros(N_M)
	for j, M in enumerate(MACH_GRID):
		for k, a in enumerate(ALPHA_GRID):
			c0 = c(a, M)
			ce = c(a, M, wfl=5.0, wfr=5.0)
			ca = c(a, M, wfl=5.0, wfr=-5.0)
			cr = c(a, M, rud=5.0)
			cf = c(a, M, bfll=12.5, bful=-7.5, bflr=7.5, bfur=-12.5)    # ddf = +5: the left flaps open more
			cb = c(a, M, b=2.0)
			T["cm_de"][j, k] = (ce[4] - c0[4]) / 5.0
			T["cl_da"][j, k], T["cn_da"][j, k] = (ca[3] - c0[3]) / 5.0, (ca[5] - c0[5]) / 5.0
			T["cl_dr"][j, k], T["cn_dr"][j, k] = (cr[3] - c0[3]) / 5.0, (cr[5] - c0[5]) / 5.0
			T["cl_ddf"][j, k], T["cn_ddf"][j, k] = (cf[3] - c0[3]) / 5.0, (cf[5] - c0[5]) / 5.0
			T["cl_b"][j, k], T["cn_b"][j, k] = (cb[3] - c0[3]) / np.radians(2.0), (cb[5] - c0[5]) / np.radians(2.0)
			ar = np.radians(a)
			T["c_lift"][j, k] = -c0[2] * np.cos(ar) + c0[0] * np.sin(ar)
		al = np.arange(4.0, 26.01, 1.0)
		ld = []
		for a in al:
			c0 = c(a, M)
			ar = np.radians(a)
			ld.append((-c0[2] * np.cos(ar) + c0[0] * np.sin(ar)) / (-c0[0] * np.cos(ar) - c0[2] * np.sin(ar)))
		T["alpha_mld"][j] = np.radians(al[int(np.argmax(ld))])
	os.makedirs(os.path.dirname(CACHE), exist_ok=True)
	np.savez(CACHE, **T)
	return T


# ---------------------------------------------------------------------------------------------- entry (step 13)
ENTRY_LIB_MODES = ["ORBIT", "BURN", "PRE", "GLIDE", "TRANS", "DONE"]
N_V, N_EA, N_JET = 16, 11, 12
ENTRY_A = np.arange(10.0, 30.01, 2.0)
ENTRY_CACHE = os.path.join(ROOT, "results", "cache", "sp_entry_tables.npz")
# jet select table (I-load): jet indices in spaceplane.RCS_JETS order, two pairs per axis and sense
#   0 R-U1  1 R-D1  2 R-S1  3 R-U2  4 R-D2  5 R-S2  6 L-U1  7 L-D1  8 L-S1  9 L-U2  10 L-D2  11 L-S2
JET_GROUPS = [[6, 1, 9, 4], [0, 7, 3, 10],      # +roll: left up-force + right down-force (pitch cancels); -roll
              [1, 7, 4, 10], [0, 6, 3, 9],      # +pitch (nose up): both down-force pairs; -pitch
              [2, 5, -1, -1], [8, 11, -1, -1]]  # +yaw (nose right): right outboard-force jets; -yaw


def alpha_profile(v):
	"""the entry angle-of-attack profile (I-load) [deg] against Earth-relative speed: 26 deg (just inside the trim
	limit of 28, high for low heating) down to 4.5 km/s, then down to 16 deg at the TAEM interface"""
	return 26.0 if v >= 4500.0 else 16.0 + 10.0 * (v - 760.0) / (4500.0 - 760.0)


class EntrySensors(ctypes.Structure):
	_fields_ = [("t", D), ("lat", D), ("lon", D), ("h", D), ("v_ned", D * 3), ("phi", D), ("theta", D), ("psi", D), ("w", D * 3), ("f_b", D * 3)]


class EntryCommands(ctypes.Structure):
	_fields_ = [("surf", D * N_SURF), ("jet_on", D * N_JET), ("mode", I), ("reversals", I)] + \
	           [(n, D) for n in ("alpha", "beta", "sigma", "alpha_cmd", "sigma_cmd", "v", "gam", "hdot", "drag", "lift", "qbar", "heat",
	                             "d_ref", "hdot_ref", "ld_cmd", "k_range", "range", "dpsi")] + [("tau", D * 3), ("w_roll", D), ("w_pitch", D), ("jet_imp", D)] + \
	           [(n, D) for n in ("engine_on", "dv", "att_err", "mass")]


_EG = ["sig0", "d_c", "v_tr", "v_end", "qbar_T", "q_max", "k_sg", "r_nose", "n_max", "h_scale", "wn", "zeta",
       "d_pre", "hdot_pre", "k_lo", "k_hi", "sig_max", "db_hi", "db_lo", "v_db_hi", "v_db_lo", "dt_guid", "alpha_rate"]
_EC = ["k_sig", "sigdot_max", "k_alpha", "ki_alpha", "k_beta"]


class EntryParams(ctypes.Structure):
	_fields_ = [(n, D) for n in ("mass", "ixx", "iyy", "izz", "sref", "bref", "cref", "jet_f")] + [("jet_m", (D * 3) * N_JET)] + \
	           [(n, D) for n in ("rw_lat", "rw_lon", "rw_hdg", "x_hx", "r_taem")] + \
	           [(n, D * N_V) for n in ("v_tab", "alpha_tab", "ld_tab", "cd_tab")] + \
	           [(n, D * N_EA) for n in ("a_tab", "cm_de", "cl_da", "cn_da", "de_trim", "bf_trim", "c_drag")] + \
	           [(n, D) for n in _EG] + [(n, D) for n in ("qbar_max", "g_min", "tr_lo", "tr_hi", "ki_drag", "i_drag_max")] + [(n, D) for n in _EC] + [("k_w", D * 3), ("q_roll", D * 2), ("q_pitch", D * 2)] + \
	           [(n, D) for n in ("db_rate", "t_min_on", "da_max", "ki_w", "tau_i_max")] + [("grp", (I * 4) * 6)] + \
	           [(n, D) for n in ("t_ig", "dv_burn", "isp", "k_att", "w_slew", "att_db", "h_pre")]


def entry_tables(sp):
	"""the entry I-loads and onboard tables, from the vehicle model (cached):
	  against speed (16 points): the alpha profile, and the trimmed L/D and drag coefficient along it (at Mach ~ V/300)
	  against alpha (10..30 deg, hypersonic): elevon and lower body-flap trim (the elevon nearest neutral), and per degree
	  about that trim the pitch (Cm per deg of elevon) and roll/yaw (Cl, Cn per deg of aileron) derivatives, and CD"""
	from scipy.optimize import brentq
	src = os.path.join(ROOT, "lv", "spaceplane.py")
	if os.path.exists(ENTRY_CACHE) and os.path.getmtime(ENTRY_CACHE) > max(os.path.getmtime(src), os.path.getmtime(__file__)):
		z = np.load(ENTRY_CACHE)
		return {k: z[k] for k in z.files}
	tabs = sp.hypersonic_tables()

	def trim(a, M):
		"""elevon trim with the lower body flaps on a smooth schedule (20 deg up to alpha 16, 15 at 20, closed at 26: what
		keeps the elevon near neutral, without the steps a free choice would give); None if it cannot be trimmed"""
		bf = float(np.interp(a, [16.0, 20.0, 26.0], [20.0, 15.0, 0.0]))
		f = lambda de: sp.coeffs(a, 0.0, {"bfll": bf, "bflr": bf, "bful": -bf, "bfur": -bf, "wfl": de, "wfr": de}, M, tabs=tabs)[4]
		try:
			return brentq(f, -30.0, 30.0), bf
		except ValueError:
			return None

	def lift_drag(c, a):
		ar = np.radians(a)
		return -c[2] * np.cos(ar) + c[0] * np.sin(ar), -c[0] * np.cos(ar) - c[2] * np.sin(ar)
	T = {k: np.zeros(N_EA) for k in ("cm_de", "cl_da", "cn_da", "de_trim", "bf_trim", "c_drag")}
	for k, a in enumerate(ENTRY_A):
		de, bf = trim(a, 10.0) or trim(28.0, 10.0)    # above 28 deg the vehicle cannot be trimmed: hold the 28 deg settings
		d0 = {"bfll": bf, "bflr": bf, "bful": -bf, "bfur": -bf, "wfl": de, "wfr": de}
		c0 = sp.coeffs(a, 0.0, d0, 10.0, tabs=tabs)
		ce = sp.coeffs(a, 0.0, dict(d0, wfl=de + 2.0, wfr=de + 2.0), 10.0, tabs=tabs)
		ca = sp.coeffs(a, 0.0, dict(d0, wfl=de + 2.0, wfr=de - 2.0), 10.0, tabs=tabs)
		T["de_trim"][k], T["bf_trim"][k] = de, bf
		T["cm_de"][k] = (ce[4] - c0[4]) / 2.0
		T["cl_da"][k], T["cn_da"][k] = (ca[3] - c0[3]) / 2.0, (ca[5] - c0[5]) / 2.0
		T["c_drag"][k] = lift_drag(c0, a)[1]
	V = np.linspace(700.0, 7900.0, N_V)
	T["v_tab"], T["alpha_tab"], T["ld_tab"], T["cd_tab"] = V, np.array([alpha_profile(v) for v in V]), np.zeros(N_V), np.zeros(N_V)
	for k, v in enumerate(V):
		a, M = T["alpha_tab"][k], max(v / 300.0, 1.5)
		de, bf = trim(a, M) or trim(a, 10.0)
		cl, cd = lift_drag(sp.coeffs(a, 0.0, {"bfll": bf, "bflr": bf, "bful": -bf, "bfur": -bf, "wfl": de, "wfr": de}, M, tabs=tabs), a)
		T["ld_tab"][k], T["cd_tab"][k] = cl / cd, cd
	os.makedirs(os.path.dirname(ENTRY_CACHE), exist_ok=True)
	np.savez(ENTRY_CACHE, **T)
	return T


SE_N_ATM, SE_N_CK, SE_N_PASS = 12, 600, 16


class DeorbitParams(ctypes.Structure):
	_fields_ = [(n, D) for n in ("f_oms", "h_ei", "plan_days", "pass_km", "dpsi_max", "t_min_lead")] + [("pass_no", I)] + \
	           [("atm_h", D * SE_N_ATM), ("atm_lnrho", D * SE_N_ATM)]


class DeorbitPlan(ctypes.Structure):
	_fields_ = [(n, I) for n in ("ok", "pass_no", "n_pass", "n_ck", "n_eval")] + \
	           [(n, D) for n in ("t_plan", "t_ig", "t_bo", "t_ei", "t_glide", "mass_bo", "ei_lat", "ei_lon", "ei_v", "ei_gam", "ei_range", "ei_dpsi",
	                             "glide_v", "glide_range", "glide_predict")] + \
	           [(n, D * SE_N_PASS) for n in ("t_pass", "pass_km", "pass_dpsi", "pass_tig")] + [("ck", D * 6 * SE_N_CK)]


class EntrySoftware:
	def __init__(self):
		if not os.path.exists(LIB):
			raise SystemExit("flight software library missing: run ./build.sh")
		self.lib = lib = ctypes.CDLL(LIB)
		sz = (I * 4)()
		lib.SE_Sizes(sz)
		for name, cls, n in (("SeSensors", EntrySensors, sz[0]), ("SeCommands", EntryCommands, sz[1]), ("SeParams", EntryParams, sz[2])):
			if ctypes.sizeof(cls) != n:
				raise SystemExit("%s: Python copy %d bytes, library %d: lv/spfsw.py is out of date" % (name, ctypes.sizeof(cls), n))
		self.state = ctypes.create_string_buffer(sz[3])
		self.p, self.s, self.c = EntryParams(), EntrySensors(), EntryCommands()
		lib.SE_Defaults(ctypes.byref(self.p))
		lib.SE_Init(self.state)
		lib.SE_RangePredict.restype = D
		lib.SE_RangePredict.argtypes = [ctypes.POINTER(EntryParams), D, D, D]
		sz2 = (I * 2)()
		lib.SD_Sizes(sz2)
		for name, cls, n in (("SdParams", DeorbitParams, sz2[0]), ("SePlan", DeorbitPlan, sz2[1])):
			if ctypes.sizeof(cls) != n:
				raise SystemExit("%s: Python copy %d bytes, library %d: lv/spfsw.py is out of date" % (name, ctypes.sizeof(cls), n))
		self.sd, self.plan = DeorbitParams(), DeorbitPlan()
		lib.SD_Defaults(ctypes.byref(self.sd))

	def load_vehicle(self, sp, mass, runway):
		p = self.p
		p.mass, (p.ixx, p.iyy, p.izz) = mass, sp.I_SP
		p.sref, p.bref, p.cref, p.jet_f = sp.S_REF, sp.B_REF, sp.C_REF, sp.RCS_F
		for j, (_, _, m) in enumerate(sp.rcs_torques()):
			p.jet_m[j][:] = list(m)
		for g in range(6):
			p.grp[g][:] = JET_GROUPS[g]
		p.rw_lat, p.rw_lon, p.rw_hdg = np.radians(runway["lat"]), np.radians(runway["lon"]), np.radians(runway["heading"])
		T = entry_tables(sp)
		p.a_tab[:] = list(ENTRY_A)
		for n in ("v_tab", "alpha_tab", "ld_tab", "cd_tab", "cm_de", "cl_da", "cn_da", "de_trim", "bf_trim", "c_drag"):
			getattr(p, n)[:] = list(T[n])

	def set(self, **kw):
		for k, v in kw.items():
			setattr(self.p, k, v)

	def range_predict(self, v, k=1.0, vrot=0.0):
		return self.lib.SE_RangePredict(ctypes.byref(self.p), v, k, vrot)

	def plan_deorbit(self, mass, **kw):
		"""the on-board planner, run once from the current navigation input (self.s); returns the plan"""
		for k, v in kw.items():
			setattr(self.sd, k, v)
		self.lib.SE_PlanDeorbit(ctypes.byref(self.p), ctypes.byref(self.sd), ctypes.byref(self.s), ctypes.c_double(mass), ctypes.byref(self.plan))
		return self.plan

	def step(self):
		self.lib.SE_Step(self.state, ctypes.byref(self.p), ctypes.byref(self.s), ctypes.byref(self.c))
		return self.c
