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
