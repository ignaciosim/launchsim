/*
 * cap_gnc: the entry capsule's flight software (step 9, README chapter 12).
 *
 * The capsule rides to orbit as the launcher's payload, on the kick stage, which then serves as its "bus". Weeks
 * (here: hours) later, on the revolution that passes over the landing site, this software:
 *   1. turns the stack so the bus engine points along the planned deorbit direction (mission data from the ground:
 *      ignition time, delta-v, direction), fires it, and cuts it off when the accelerometers have measured the
 *      planned delta-v;
 *   2. separates from the bus, turns the capsule heat shield forward at its trim angle (exo-atmospheric phase);
 *   3. once the air is felt (0.05 g of sensed aerodynamic acceleration), flies ENTRY GUIDANCE: a numerical
 *      predictor-corrector that, once per second, simulates the rest of the flight on board and adjusts the bank
 *      angle so the predicted landing point falls on the target. The bank angle tilts the capsule's small lift
 *      (L/D 0.25) out of the vertical plane: lift up flies longer, lift down shorter, the sideways part steers left
 *      or right. Its sign is reversed whenever the target drifts outside a crossrange corridor (bank reversals). The
 *      predictor's air density is corrected in flight from the drag the accelerometers measure;
 *   4. below a set speed flies lift up (terminal phase), fires the drogue parachute below Mach 1.6 (the capsule is
 *      dynamically unstable in the low supersonic range), and the main parachute at a set static pressure (a
 *      barometric altitude: inertial altitude has drifted by then).
 * Attitude: the reaction jets (the launcher's jet-selection module, lv_rcs, with the bus's jets as set A and the
 * capsule's as set B) hold the burn attitude, turn the capsule, and in the atmosphere roll it about the airflow to
 * the commanded bank angle and damp its pitch and yaw rates. Pitch and yaw themselves are held by aerodynamics:
 * the capsule flies at its trim angle without being told to.
 * Navigation: truth (nav_mode 0), or the bus's navigation until separation and then the capsule's IMU alone
 * (nav_mode 1): strapdown integration through the plasma blackout, with no external fix.
 */
#ifndef CAP_GNC_H
#define CAP_GNC_H

#include "lv_rcs.h"

#define CAP_N_RHO 53             /* onboard atmosphere: 0 to 130 km in 2.5 km steps */
#define CAP_N_CD 10

enum { CAP_COAST, CAP_BURN, CAP_SEP, CAP_EXO, CAP_ENTRY, CAP_TERMINAL, CAP_DROGUE, CAP_MAIN };

typedef struct {
	double t;
	double r[3], v[3], Cbi[9], w[3]; /* inertial position, velocity, attitude (body to inertial), body rates: truth
	                                    (nav_mode 0), or the bus's navigation while attached (nav_mode 1) */
	double fb[3];                    /* specific force, body [m/s^2] (nav_mode 0) */
	double dth[3], dv[3];            /* IMU angle and velocity increments since the last frame, body (nav_mode 1) */
	double mass, cg_x, inertia[3];   /* mass-properties model [kg, m, kg m^2] */
	double p_static;                 /* static pressure from the back-shell vent port [Pa] */
	double prop;                     /* bus propellant [kg] */
} CapSensors;

typedef struct {
	int mode, engine_on, sep, drogue, main_chute;
	double jet_on[LV_N_JET];
	int jet_latch;
	double M_dem[3];
	/* telemetry */
	double att_err, dv_meas, aero_g, K_rho, bank_cmd, bank, sigma0, range_err, cross, cross_db, mach_est, h_nav;
	double pred_lat, pred_lon, pred_tf;
	int guid_iter, guid_sat, n_rev;
	double nav_r[3], nav_v[3], nav_Cbi[9];
} CapCommands;

typedef struct {
	/* the Earth */
	double mu, re, j2, flat, omega_e, theta0;   /* theta0: Earth rotation angle at t = 0 (ECEF = Rz(-theta) ECI) */
	/* mission data, from the ground */
	double t_ig, dv_cmd, u_burn[3];  /* deorbit ignition time, delta-v [m/s], thrust direction (inertial) */
	double sep_delay;                /* separation after cutoff [s] */
	double tgt_lat, tgt_lon, tgt_h;  /* landing target: geodetic latitude, longitude [rad], height [m] */
	/* vehicle model */
	double mass_cap, sref, ld, vel_b[3], lift_b[3];   /* at trim: air-relative velocity and lift directions, body */
	double cd_m[CAP_N_CD], cd[CAP_N_CD];              /* drag coefficient at trim vs Mach */
	double log_rho[CAP_N_RHO], a_snd[CAP_N_RHO];      /* standard atmosphere: ln density, speed of sound */
	double cds_drogue, cds_main;
	/* guidance */
	double sigma_init, sigma_f, v_f;  /* initial bank (its sign: the side, from the ground plan), bank magnitude at the
	                                     end of the guided phase [rad], speed at which the guided phase ends [m/s] */
	double g_start;                   /* sensed aerodynamic acceleration that starts entry guidance [m/s^2] */
	double db0, db1;                  /* crossrange corridor half-width: db0 + db1 * V [m, s] */
	double dt_guid, dt_pred, tau_rho; /* guidance cycle, predictor step [s], density-estimate time constant [s] */
	double mach_drogue, p_main;       /* drogue below this Mach number; main above this static pressure [Pa] */
	double h_main;                    /* the predictor's main-deploy height above the target [m] (p_main's) */
	int guid_on;                      /* 1: guided; 0: hold sigma_init (unguided); 2: roll steadily (ballistic) */
	double spin_rate;                 /* the ballistic roll rate [rad/s] */
	/* attitude control */
	double k_att, att_rate_max, k_rate, bank_rate_max, k_bank, rate_db, bank_db;
	/* reaction jets: set A on the bus, set B on the capsule (same module and layout format as the launcher) */
	double jet_pos[LV_N_JET][3], jet_dir[LV_N_JET][3], jet_F[LV_N_JET], jet_tmin, rcs_wf;
	int nav_mode;
} CapParams;

typedef struct {
	int mode, init;
	double t_prev, t_mode, t_cut, t_guid;
	double r[3], v[3], C[9], w[3], fb[3];   /* navigation */
	double dv_meas, K_rho, sigma0, bank_sign, bank_cmd;
	int have_sigma, n_rev;
	LvRcs rcs;
	LvFdir fdir;                      /* unused here (jet FDIR off); lv_rcs wants one */
} CapState;

/* sizes of the four structures, for the harness's binding to check its copies against */
void CAP_Sizes(int *sz);
void CAP_Defaults(CapParams *p);
void CAP_Init(CapState *st);
void CAP_Step(CapState *st, const CapParams *p, const CapSensors *s, CapCommands *c);

/* the on-board predictor, also used by the ground planner: fly from (r, v) at time t to the ground with bank
 * magnitude sigma0 now, falling linearly with speed to sigma_f at v_f, sign sgn, density scale K. Returns the
 * along-track miss [m] (positive: the target lies beyond the predicted landing); cross: the target's distance from
 * the current plane of flight, cross_land: from the predicted landing point [m] (left of the flight positive);
 * lat, lon, tf: predicted landing point and time */
double CAP_Predict(const CapParams *p, const double *r, const double *v, double t, double sigma0, double sgn, double K,
                   double *cross, double *cross_land, double *lat, double *lon, double *tf);

#endif
