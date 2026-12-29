/*
 * lv_gnc: guidance, navigation inputs, control and sequencing of a two-stage launcher (Electron class).
 *
 * Called once per control cycle by the harness (MIL: lv/fly.py through ctypes; later on a target). Units SI;
 * inertial frame = JSBSim's ECI (Earth-centred, aligned with ECEF at t = 0, z to the north pole).
 *
 *   LV_DefaultParams(&p);  LV_Init(state, &p, &sensors);  every cycle: LV_Step(state, &p, &sensors, &cmd);
 *
 * Phases: PAD (stage-1 ignition, release when thrust > 1.1 weight) -> VERTICAL -> KICK (pitch over towards the
 * launch azimuth) -> GRAVITY_TURN (zero angle of attack, air-relative) -> STAGING (cutoff, separation, coast,
 * stage-2 ignition) -> PEG (closed-loop Powered Explicit Guidance; plane steering; fairing jettison above the
 * atmosphere). With a kick stage (insert_peri below target_alt) PEG inserts into the transfer orbit insert_peri x
 * target_alt at its perigee, then SEP2 (stage-2 cutoff, kick-stage separation) -> COAST (half an orbit, attitude on
 * the local horizontal) -> CIRC (kick-stage burn centred on apogee, velocity-to-be-gained steering to circular)
 * -> ORBIT. Without one PEG goes straight to the circular orbit -> ORBIT.
 * Attitude: thrust-vector control on stages 1 and 2 (engine pitch and yaw angles); reaction jets for roll always and
 * for pitch and yaw when no gimballed engine is burning (coasts, the fixed kick-stage engine).
 * Navigation (nav_mode): truth, or strapdown inertial from the IMU, optionally with star-tracker updates (lv_nav.h),
 * after sensor processing of the raw device messages (lv_sp.h); guidance and control then run on the estimate (attitude, rates, position, velocity, specific force,
 * air-relative velocity assuming no wind, altitude). Dynamic pressure, mass, thrust and propellant stay truth.
 * Throttle (stages 1 and 2): an acceleration cap (g_max) and, on stage 1, a dynamic-pressure limiter on the predicted
 * q (q_max); PEG knows the cap (full thrust, then constant acceleration). PEG's burn time is limited to the
 * propellant above a reserve (prop sensor); cutoff on the target orbital energy. Late in stage 1, below q_blend,
 * the attitude blends from zero angle of attack towards the predicted stage-2 PEG direction (angle of attack limited
 * by aq_blend / q), so stage 2 starts near its first command.
 */
#ifndef LV_GNC_H
#define LV_GNC_H

#include "lv_fdir.h"   /* LV_N_IMU, LV_N_ST, LvEvent */
#include "lv_rcs.h"    /* LV_N_JET */

enum { LV_PAD = 0, LV_VERTICAL, LV_KICK, LV_GRAVITY_TURN, LV_STAGING, LV_PEG, LV_SEP2, LV_COAST, LV_CIRC, LV_ORBIT };

typedef struct {
	double t;            /* time since the start [s] */
	double r[3], v[3];   /* inertial position [m] and velocity [m/s] */
	double Cbi[9];       /* body -> inertial, row-major: x_i = Cbi * x_b (body x forward, y right, z down) */
	double w[3];         /* body rates p, q, r [rad/s] */
	double vab[3];       /* air-relative velocity in body axes [m/s] */
	double fb[3];        /* specific force in body axes [m/s2] (accelerometers) */
	double qbar;         /* dynamic pressure [Pa] */
	double alt;          /* altitude above the ellipsoid [m] */
	double mass;         /* [kg] (truth for now) */
	double cg_x;         /* centre of gravity, from the nose [m] */
	double inertia[3];   /* Ixx, Iyy, Izz [kg m2] */
	double thrust[3];    /* engine thrust [N]: stage 1, stage 2, kick stage (truth for now) */
	double lat0;         /* launch site geocentric latitude [rad] (used by LV_Init) */
	double prop[3];      /* usable propellant left per stage [kg] (tank gauging) */
	/* raw device messages for the navigation (nav_mode > 0), as the units deliver them */
	int imu_cnt_th[LV_N_IMU][3]; /* IMU k: angle pulses this frame, case axes (x lsb_th) */
	int imu_cnt_dv[LV_N_IMU][3]; /* IMU k: velocity pulses this frame, case axes (x lsb_dv) */
	int imu_status[LV_N_IMU];    /* IMU k: bit 0 = data valid */
	double Cbi_align[9];         /* attitude from the pad alignment (used by LV_Init) */
	int st_new[LV_N_ST];         /* star tracker k: a message arrived this frame */
	int st_status[LV_N_ST];      /* ... 0 = attitude valid; 1 no stars (fairing on), 2 Sun, 3 Earth, 4 rate too high */
	double st_t[LV_N_ST];        /* ... time tag of the exposure [s] */
	double st_q[LV_N_ST][4];     /* ... tracker frame -> J2000 quaternion, scalar first */
} LvSensors;

typedef struct {
	double throttle[3];      /* engine 0 (stage 1), 1 (stage 2), 2 (kick stage): 0..1 */
	double gimbal[2][2];     /* [engine 0/1][0 pitch, 1 yaw] [rad], JSBSim's engine angles (+pitch: nose down) */
	double rcs[3];           /* reaction-jet moments about body x, y, z [N m] */
	int release;             /* hold-down released */
	int sep1;                /* stage 1 separated */
	int fairing;             /* fairing jettisoned */
	int sep2;                /* stage 2 separated (kick stage flying) */
	int mode;                /* LV_PAD .. LV_ORBIT */
	double dcmd[3];          /* commanded thrust direction (inertial) */
	double att_err_deg;      /* angle between body x and dcmd */
	double tgo;              /* time to go [s]: PEG; to kick-stage ignition while coasting; |vg| / accel in CIRC */
	double peg_A, peg_B;     /* PEG steering coefficients */
	double vn;               /* out-of-plane inertial velocity [m/s] */
	int peg_limited;         /* PEG's burn time limited by the propellant: the target is out of reach */
	int blend;               /* stage-1 attitude blending towards the stage-2 command */
	/* navigation telemetry (nav_mode > 0) */
	double nav_r[3], nav_v[3], nav_Cbi[9], nav_bg[3], nav_ba[3];
	double nav_sig[3];       /* filter 1-sigma: position [m], velocity [m/s], attitude [rad] (RSS of the 3 axes) */
	int nav_fixes, nav_rej;  /* star fixes used, rejected */
	int nav_reacq;           /* attitude re-acquisitions after consecutive rejections */
	/* FDIR telemetry */
	int imu_ok, st_ok;       /* healthy units, bit k = unit k */
	int imu_used;            /* IMUs blended this frame */
	int n_ev;                /* events so far; the last LV_EV_N are in ev[n % LV_EV_N] */
	LvEvent ev[LV_EV_N];
	/* reaction jets (step 7) */
	double rcs_dem[3];       /* moment demanded by attitude control [N m]; rcs[] is what goes to the ideal actuator */
	double jet_on[LV_N_JET]; /* on-time of each jet in this frame [s] */
	int jet_ok;              /* jets available for selection, bit j */
	int jet_latch;           /* latch valves commanded closed, bit = pod */
} LvCommands;

typedef struct {
	double target_alt;       /* circular target orbit altitude [m] */
	double insert_peri;      /* transfer-orbit perigee altitude [m]; kick stage used when below target_alt */
	double target_incl;      /* inclination [deg] */
	int southward;           /* launch towards the south (1) or the north (0) */
	double kick_t;           /* start the pitch-over this long after release [s] */
	double kick_deg;         /* pitch-over angle [deg] */
	double kick_rate;        /* [deg/s] */
	double ve[3];            /* effective exhaust velocities (Isp * g0) [m/s] */
	double x_eng[2];         /* gimballed engines' pivot points, from the nose [m] */
	double kick_thrust;      /* kick-stage engine thrust (for the ignition time) [N] */
	double circ_tol;         /* circularization cutoff: velocity still to gain [m/s] */
	double gimbal_max;       /* [rad] */
	double wn, zeta;         /* attitude loop natural frequency [rad/s] and damping */
	double rate_max;         /* attitude slew rate limit [rad/s] */
	double rcs_max;          /* reaction-jet roll moment limit [N m] */
	double rcs_max_py;       /* reaction-jet pitch / yaw moment limit [N m] */
	double wn_rcs;           /* pitch / yaw loop on reaction jets: natural frequency [rad/s] */
	double rate_max_rcs;     /* ... slew rate limit [rad/s] */
	double wn_roll;          /* roll loop natural frequency [rad/s] */
	double fairing_alt, fairing_qbar;   /* jettison when above this altitude [m] and below this q [Pa] */
	double sep_delay, ign_delay;        /* after stage-1 cutoff: separation, stage-2 ignition [s] (sep_delay also
	                                     * after stage-2 cutoff) */
	double peg_cycle;        /* PEG update interval [s] */
	double peg_freeze;       /* stop updating PEG below this time to go [s] */
	double fn_max;           /* plane-steering limit (out-of-plane share of the thrust) */
	double mu, re;           /* gravitational parameter [m3/s2], equatorial radius [m] */
	double omega_e;          /* Earth rotation rate [rad/s] */
	double g_max;            /* acceleration cap, stages 1 and 2 [g] (0: none) */
	double q_max;            /* stage-1 dynamic-pressure limit [Pa] (0: none) */
	double q_lead, q_gain;   /* q limiter: prediction time [s], throttle per unit of relative excess */
	double thr_min;          /* lowest throttle */
	double prop_reserve;     /* stage-2 propellant PEG leaves unburnt [kg] */
	double m2_ign, thrust2;  /* stage-2 ignition mass [kg] and vacuum thrust [N] (the blend's PEG prediction) */
	double q_blend;          /* start blending towards the stage-2 command below this q [Pa] (0: no blend) */
	double aq_blend;         /* angle-of-attack limit while blending, as alpha * q [deg kPa] */
	double blend_rate;       /* ... and growing from zero at this rate [deg/s] */
	/* navigation (lv_nav.h) */
	int nav_mode;            /* 0: truth; 1: inertial only; 2: stellar-inertial (star-tracker updates) */
	/* mission data load: unit mountings, scale factors, launch epoch */
	int n_imu, n_st;         /* units fitted (1..LV_N_IMU, 0..LV_N_ST) */
	double C_bc[LV_N_IMU][9];    /* IMU case -> body, nominal (row-major) */
	double C_bt[LV_N_ST][9];     /* star tracker frame -> body, nominal; the boresight is the tracker's z axis */
	double imu_lsb_th, imu_lsb_dv;   /* IMU pulse weights [rad, m/s] */
	double jd0;              /* Julian date (UTC) of T0: fixes J2000 -> the launch inertial frame */
	int nav_nutation;        /* include the main nutation term in that conversion */
	double nav_sig_r0, nav_sig_v0, nav_sig_tilt0, nav_sig_az0, nav_sig_bg0, nav_sig_ba0;
	double nav_arw, nav_vrw, nav_bg_rw, nav_ba_rw;
	double st_sig_cross, st_sig_bore, st_period, st_gate;
	double nav_sig_mis, st_sig_mount;
	int st_rej_max;          /* FDIR: consecutive rejections of a tracker before deciding (isolate or re-acquire) */
	/* FDIR (lv_fdir.h) */
	int fd_win[2];           /* IMU cross-channel windows, short and long [frames] */
	double fd_thr_g[2], fd_thr_a[2];   /* ... thresholds on the window sums [rad, m/s] */
	int fd_persist, fd_stuck_n;
	double fd_rate_max, fd_acc_max, st_age_max;
	double st_xgate, st_hold;    /* tracker-to-tracker agreement [rad]; longest wait for a second opinion [s] */
	int nav_coast;           /* ignore the accelerometers in the unpowered coast (COAST, ORBIT) */
	/* reaction jets (lv_rcs.h) */
	int rcs_ideal;           /* 1: ideal moments throughout (steps 1-6); 0: individual jets after stage 1 */
	double jet_pos[LV_N_JET][3];     /* structural frame [m] (mission data) */
	double jet_dir[LV_N_JET][3];     /* push direction, body axes */
	double jet_F[LV_N_JET];          /* nominal thrust [N] */
	double jet_tmin, rcs_wf;         /* minimum on-time [s]; net-force weight in selection [m] */
	int fd_jet, fd_jet_win, fd_jet_persist;
	double fd_jet_thr;               /* stuck-open threshold [N m] */
	/* bending filter (step 8): on the pitch and yaw moment commands while stage 1's engines steer */
	int bend_filt;                   /* sections, bits: 1 low-pass, 2 notch on mode 1, 4 notch on mode 2 (0: none) */
	double bend_fc, bend_zeta;       /* low-pass corner [Hz] and damping */
	double bend_zz, bend_zp;         /* notch: zero damping (depth) and pole damping (width) */
	double bend_tab_m[8], bend_tab_f[8];   /* mission data: predicted first-mode frequency [Hz] vs stage-1 propellant [kg] */
	double bend_tab_f2[8];                 /* ... and the second mode's [Hz] */
} LvParams;

int LV_ParamsSize(void);
int LV_SensorsSize(void);
int LV_CommandsSize(void);
int LV_StateSize(void);
void LV_DefaultParams(LvParams *p);
void LV_Init(void *state, const LvParams *p, const LvSensors *s);
void LV_Step(void *state, const LvParams *p, const LvSensors *s, LvCommands *c);

#endif
