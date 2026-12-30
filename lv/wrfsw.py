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
       "tau_wind", "dn_max", "q_taem", "x_mep", "f_mep", "de_mep", "r_mep"]


class Params(ctypes.Structure):
	_fields_ = ([(n, D) for n in _P] + [(n, (D * N_A) * N_M) for n in _T] + [(n, D) for n in _G] + [("taem", D)] +
	            [(n, D * N_REF) for n in ("ref_r", "ref_h", "ref_e")] + [(n, D) for n in _TA] + [("alpha_mld", D * N_M)])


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
		M += prop_left                                # the tanks sit at the CG: the CG and the inertia barely change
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
