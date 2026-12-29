"""ctypes binding of the launcher flight software (fsw/lv_gnc.c -> build/mil/liblv_gnc.so): one FlightSoftware per
vehicle. The structures mirror lv_gnc.h; their sizes are checked against the library's at load time."""
import ctypes
import os

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
LIB = os.path.join(ROOT, "build", "mil", "liblv_gnc.so")
D, I = ctypes.c_double, ctypes.c_int
N_IMU, N_ST, EV_N = 3, 2, 64      # lv_fdir.h
N_JET = 16                         # lv_rcs.h


class Event(ctypes.Structure):
	_fields_ = [("t", D), ("code", I), ("unit", I), ("val", D)]


EVENTS = {1: "IMU_INVALID", 2: "IMU_STUCK", 3: "IMU_ISOLATED", 4: "IMU_DISAGREE", 5: "IMU_LOST", 6: "NAV_RECONFIG",
          7: "ST_STALE", 8: "ST_ISOLATED", 9: "NAV_REACQ", 10: "ST_SUSPECT", 11: "IMU_SOFT", 12: "NAV_DEGRADED", 13: "ST_XCHECK",
          14: "JET_OPEN", 15: "JET_CLOSED", 16: "RCS_LATCH", 17: "RCS_TEST", 18: "RCS_NOTFOUND"}
JET_NAMES = ["A%d" % (k + 1) for k in range(8)] + ["B%d" % (k + 1) for k in range(8)]


class Sensors(ctypes.Structure):
	_fields_ = [("t", D), ("r", D * 3), ("v", D * 3), ("Cbi", D * 9), ("w", D * 3), ("vab", D * 3), ("fb", D * 3),
	            ("qbar", D), ("alt", D), ("mass", D), ("cg_x", D), ("inertia", D * 3), ("thrust", D * 3), ("lat0", D), ("prop", D * 3),
	            ("imu_cnt_th", (I * 3) * N_IMU), ("imu_cnt_dv", (I * 3) * N_IMU), ("imu_status", I * N_IMU), ("Cbi_align", D * 9),
	            ("st_new", I * N_ST), ("st_status", I * N_ST), ("st_t", D * N_ST), ("st_q", (D * 4) * N_ST)]


class Commands(ctypes.Structure):
	_fields_ = [("throttle", D * 3), ("gimbal", (D * 2) * 2), ("rcs", D * 3), ("release", I), ("sep1", I), ("fairing", I),
	            ("sep2", I), ("mode", I), ("dcmd", D * 3), ("att_err_deg", D), ("tgo", D), ("peg_A", D), ("peg_B", D), ("vn", D), ("peg_limited", I), ("blend", I),
	            ("nav_r", D * 3), ("nav_v", D * 3), ("nav_Cbi", D * 9), ("nav_bg", D * 3), ("nav_ba", D * 3), ("nav_sig", D * 3),
	            ("nav_fixes", I), ("nav_rej", I), ("nav_reacq", I),
	            ("imu_ok", I), ("st_ok", I), ("imu_used", I), ("n_ev", I), ("ev", Event * EV_N),
	            ("rcs_dem", D * 3), ("jet_on", D * N_JET), ("jet_ok", I), ("jet_latch", I)]


class Params(ctypes.Structure):
	_fields_ = [("target_alt", D), ("insert_peri", D), ("target_incl", D), ("southward", I), ("kick_t", D), ("kick_deg", D), ("kick_rate", D),
	            ("ve", D * 3), ("x_eng", D * 2), ("kick_thrust", D), ("circ_tol", D), ("gimbal_max", D), ("wn", D), ("zeta", D),
	            ("rate_max", D), ("rcs_max", D), ("rcs_max_py", D), ("wn_rcs", D), ("rate_max_rcs", D), ("wn_roll", D), ("fairing_alt", D), ("fairing_qbar", D), ("sep_delay", D), ("ign_delay", D),
	            ("peg_cycle", D), ("peg_freeze", D), ("fn_max", D), ("mu", D), ("re", D), ("omega_e", D),
	            ("g_max", D), ("q_max", D), ("q_lead", D), ("q_gain", D), ("thr_min", D), ("prop_reserve", D), ("m2_ign", D), ("thrust2", D),
	            ("q_blend", D), ("aq_blend", D), ("blend_rate", D),
	            ("nav_mode", I), ("n_imu", I), ("n_st", I), ("C_bc", (D * 9) * N_IMU), ("C_bt", (D * 9) * N_ST), ("imu_lsb_th", D), ("imu_lsb_dv", D), ("jd0", D), ("nav_nutation", I),
	            ("nav_sig_r0", D), ("nav_sig_v0", D), ("nav_sig_tilt0", D), ("nav_sig_az0", D), ("nav_sig_bg0", D), ("nav_sig_ba0", D),
	            ("nav_arw", D), ("nav_vrw", D), ("nav_bg_rw", D), ("nav_ba_rw", D), ("st_sig_cross", D), ("st_sig_bore", D), ("st_period", D), ("st_gate", D), ("nav_sig_mis", D), ("st_sig_mount", D), ("st_rej_max", I),
	            ("fd_win", I * 2), ("fd_thr_g", D * 2), ("fd_thr_a", D * 2), ("fd_persist", I), ("fd_stuck_n", I), ("fd_rate_max", D), ("fd_acc_max", D), ("st_age_max", D), ("st_xgate", D), ("st_hold", D),
	            ("nav_coast", I),
	            ("rcs_ideal", I), ("jet_pos", (D * 3) * N_JET), ("jet_dir", (D * 3) * N_JET), ("jet_F", D * N_JET), ("jet_tmin", D), ("rcs_wf", D),
	            ("fd_jet", I), ("fd_jet_win", I), ("fd_jet_persist", I), ("fd_jet_thr", D),
	            ("bend_filt", I), ("bend_fc", D), ("bend_zeta", D), ("bend_zz", D), ("bend_zp", D), ("bend_tab_m", D * 8), ("bend_tab_f", D * 8), ("bend_tab_f2", D * 8)]


MODES = ["PAD", "VERTICAL", "KICK", "GRAVITY_TURN", "STAGING", "PEG", "SEP2", "COAST", "CIRC", "ORBIT"]
M = {name: i for i, name in enumerate(MODES)}


class FlightSoftware:
	def __init__(self, **overrides):
		if not os.path.exists(LIB):
			raise SystemExit("no %s: run ./build.sh" % LIB)
		self.lib = lib = ctypes.CDLL(LIB)
		for fn, st in (("LV_ParamsSize", Params), ("LV_SensorsSize", Sensors), ("LV_CommandsSize", Commands)):
			getattr(lib, fn).restype = I
			assert getattr(lib, fn)() == ctypes.sizeof(st), fn + ": layout mismatch with lv_gnc.h"
		lib.LV_StateSize.restype = I
		self.state = ctypes.create_string_buffer(lib.LV_StateSize())
		self.p = Params()
		lib.LV_DefaultParams(ctypes.byref(self.p))
		for k, v in overrides.items():
			if not hasattr(self.p, k):
				raise KeyError("no flight software parameter %r" % k)
			setattr(self.p, k, v)
		self.s = Sensors()
		self.c = Commands()

	def init(self):
		self.lib.LV_Init(self.state, ctypes.byref(self.p), ctypes.byref(self.s))

	def step(self):
		self.lib.LV_Step(self.state, ctypes.byref(self.p), ctypes.byref(self.s), ctypes.byref(self.c))
		return self.c
