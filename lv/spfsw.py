"""ctypes binding of the spaceplane's approach and landing software (fsw/sp_alg.c -> build/mil/libsp_alg.so). The
structures mirror sp_alg.h; their sizes are checked against the library's at load time."""
import ctypes
import os

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
LIB = os.path.join(ROOT, "build", "mil", "libsp_alg.so")
D, I = ctypes.c_double, ctypes.c_int
N_SURF, N_A = 7, 7
MODES = ["OGS", "PREFLARE", "IGS", "FLARE", "DEROTATE", "ROLLOUT", "STOPPED"]


class Sensors(ctypes.Structure):
	_fields_ = [("t", D), ("pos", D * 3), ("vel", D * 3), ("phi", D), ("theta", D), ("psi", D), ("w", D * 3), ("vtas", D), ("qbar", D),
	            ("alpha", D), ("beta", D), ("h_radar", D), ("wow_main", I), ("wow_nose", I)]


class Commands(ctypes.Structure):
	_fields_ = [("surf", D * N_SURF), ("gear", D), ("brake", D), ("steer", D), ("mode", I), ("alloc_sat", I)] + \
	           [(n, D) for n in ("h_ref", "hdot_cmd", "gam_cmd", "gam", "q_cmd", "phi_cmd", "de", "da", "dr", "ddf", "sb", "v_eas", "h_mg")]


_P = ["mass", "ixx", "iyy", "izz", "sref", "bref", "cref", "xg_b", "zg_b"]
_T = ["cm_de", "cl_da", "cn_da", "cl_dr", "cn_dr", "cl_ddf", "cn_ddf"]
_G = ["gam_ogs", "x_ogs", "gam_igs", "x_igs", "r_pf", "v_ref", "tau_flare", "hdot_td", "h_gear", "theta_max", "phi_max", "phi_max_low", "h_low",
      "k_q", "ki_q", "k_gam", "k_h", "q_max", "k_v", "ki_v", "sb_min", "sb_max", "sb_flare", "sb_rate",
      "k_y", "k_yd", "k_phi", "p_max", "k_p", "k_r", "k_beta", "w_da", "w_dr", "w_ddf",
      "derot_rate", "elev_rollout", "decel", "k_brake", "ki_brake", "k_ys", "k_yds", "k_psis", "qbar_min", "alpha0", "cl_alpha", "k_th", "k_wind", "de0", "cl_beta", "cn_beta", "k_nws", "k_dc", "h_decrab", "beta_max"]


class Params(ctypes.Structure):
	_fields_ = [(n, D) for n in _P] + [(n, D * N_A) for n in _T] + [(n, D) for n in _G]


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
		"""vehicle data and the onboard control-derivative table, from lv/spaceplane.py"""
		p = self.p
		p.mass, (p.ixx, p.iyy, p.izz) = sp.MASS, sp.I_SP
		p.sref, p.bref, p.cref = sp.S_REF, sp.B_REF, sp.C_REF
		p.xg_b = -(sp.GEAR["main"][0] * sp.LENGTH - sp.X_CG)
		p.zg_b = -(sp.GEAR["z"] - sp.Z_CG)
		al = np.arange(0.0, 30.01, 5.0)
		de = np.array([sp._poly(sp.P_DE, a) for a in al])
		da = np.array([sp._poly(sp.P_DA, a) for a in al])
		dr = np.array([sp._poly(sp.P_DR, a) for a in al])
		df = np.array([sp._poly(sp.P_DF, a) for a in al])
		for name, col in (("cm_de", de[:, 1]), ("cl_da", da[:, 5]), ("cn_da", da[:, 4]), ("cl_dr", dr[:, 5]), ("cn_dr", dr[:, 4]),
		                  ("cl_ddf", df[:, 3]), ("cn_ddf", df[:, 2])):
			getattr(p, name)[:] = list(col)

	def set(self, **kw):
		for k, v in kw.items():
			setattr(self.p, k, v)

	def step(self):
		self.lib.SP_Step(self.state, ctypes.byref(self.p), ctypes.byref(self.s), ctypes.byref(self.c))
		return self.c
