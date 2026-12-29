"""ctypes binding of the entry capsule's flight software (fsw/cap_gnc.c -> build/mil/libcap_gnc.so). The structures
mirror cap_gnc.h; their sizes are checked against the library's at load time."""
import ctypes
import os

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
LIB = os.path.join(ROOT, "build", "mil", "libcap_gnc.so")
D, I = ctypes.c_double, ctypes.c_int
N_JET, N_RHO, N_CD = 16, 53, 10
MODES = ["COAST", "BURN", "SEP", "EXO", "ENTRY", "TERMINAL", "DROGUE", "MAIN"]
M = {name: i for i, name in enumerate(MODES)}


class Sensors(ctypes.Structure):
	_fields_ = [("t", D), ("r", D * 3), ("v", D * 3), ("Cbi", D * 9), ("w", D * 3), ("fb", D * 3), ("dth", D * 3), ("dv", D * 3),
	            ("mass", D), ("cg_x", D), ("inertia", D * 3), ("p_static", D), ("prop", D)]


class Commands(ctypes.Structure):
	_fields_ = [("mode", I), ("engine_on", I), ("sep", I), ("drogue", I), ("main_chute", I), ("jet_on", D * N_JET), ("jet_latch", I),
	            ("M_dem", D * 3), ("att_err", D), ("dv_meas", D), ("aero_g", D), ("K_rho", D), ("bank_cmd", D), ("bank", D), ("sigma0", D),
	            ("range_err", D), ("cross", D), ("cross_db", D), ("mach_est", D), ("h_nav", D), ("pred_lat", D), ("pred_lon", D), ("pred_tf", D),
	            ("guid_iter", I), ("guid_sat", I), ("n_rev", I), ("nav_r", D * 3), ("nav_v", D * 3), ("nav_Cbi", D * 9)]


class Params(ctypes.Structure):
	_fields_ = [("mu", D), ("re", D), ("j2", D), ("flat", D), ("omega_e", D), ("theta0", D),
	            ("t_ig", D), ("dv_cmd", D), ("u_burn", D * 3), ("sep_delay", D), ("tgt_lat", D), ("tgt_lon", D), ("tgt_h", D),
	            ("mass_cap", D), ("sref", D), ("ld", D), ("vel_b", D * 3), ("lift_b", D * 3), ("cd_m", D * N_CD), ("cd", D * N_CD),
	            ("log_rho", D * N_RHO), ("a_snd", D * N_RHO), ("cds_drogue", D), ("cds_main", D),
	            ("sigma_init", D), ("sigma_f", D), ("v_f", D), ("g_start", D), ("db0", D), ("db1", D), ("dt_guid", D), ("dt_pred", D), ("tau_rho", D),
	            ("mach_drogue", D), ("p_main", D), ("h_main", D), ("guid_on", I), ("spin_rate", D),
	            ("k_att", D), ("att_rate_max", D), ("k_rate", D), ("bank_rate_max", D), ("k_bank", D), ("rate_db", D), ("bank_db", D),
	            ("jet_pos", (D * 3) * N_JET), ("jet_dir", (D * 3) * N_JET), ("jet_F", D * N_JET), ("jet_tmin", D), ("rcs_wf", D), ("nav_mode", I)]


class CapsuleSoftware:
	def __init__(self):
		if not os.path.exists(LIB):
			raise SystemExit("flight software library missing: run ./build.sh")
		self.lib = lib = ctypes.CDLL(LIB)
		sz = (I * 4)()
		lib.CAP_Sizes(sz)
		for name, cls, n in (("CapSensors", Sensors, sz[0]), ("CapCommands", Commands, sz[1]), ("CapParams", Params, sz[2])):
			if ctypes.sizeof(cls) != n:
				raise SystemExit("%s: Python copy %d bytes, library %d: lv/capfsw.py is out of date" % (name, ctypes.sizeof(cls), n))
		self.state = ctypes.create_string_buffer(sz[3])
		self.p, self.s, self.c = Params(), Sensors(), Commands()
		lib.CAP_Defaults(ctypes.byref(self.p))
		lib.CAP_Init(self.state)
		lib.CAP_Predict.restype = D
		lib.CAP_Predict.argtypes = [ctypes.POINTER(Params), D * 3, D * 3, D, D, D, D,
		                            ctypes.POINTER(D), ctypes.POINTER(D), ctypes.POINTER(D), ctypes.POINTER(D), ctypes.POINTER(D)]

	def step(self):
		self.lib.CAP_Step(self.state, ctypes.byref(self.p), ctypes.byref(self.s), ctypes.byref(self.c))
		return self.c

	def predict(self, r, v, t, sigma0, sgn=1.0, K=1.0):
		"""(along-track miss [m], target crossrange from the predicted landing [m], landing lat, lon [rad], landing time [s])"""
		cr, cl, la, lo, tf = D(), D(), D(), D(), D()
		miss = self.lib.CAP_Predict(ctypes.byref(self.p), (D * 3)(*r), (D * 3)(*v), t, sigma0, sgn, K,
		                            ctypes.byref(cr), ctypes.byref(cl), ctypes.byref(la), ctypes.byref(lo), ctypes.byref(tf))
		return miss, cl.value, la.value, lo.value, tf.value
