/*
 * lv_nav: strapdown inertial navigation with stellar (star-tracker) updates, for lv_gnc.
 *
 * Strapdown: the IMU's angle and velocity increments (body axes, since the last cycle), minus the estimated biases,
 * propagate attitude (quaternion, body -> inertial), velocity and position in the inertial frame with J2 gravity.
 *
 * Filter: an error-state Kalman filter with 15 states
 *   dr (3), dv (3)     position and velocity errors, estimate - truth, inertial [m, m/s]
 *   phi (3)            attitude error, inertial: C_est = (I - [phi x]) C_true [rad]
 *   dbg (3), dba (3)   gyro and accelerometer bias errors, body [rad/s, m/s2]
 * Error dynamics: dr' = dv; dv' = G dr + [f_i x] phi - C dba; phi' = C dbg; biases constant (random walk).
 * The [f_i x] phi term is the point: under thrust an attitude error becomes a velocity error, and the filter keeps
 * the correlation, so a later star fix (which measures phi only) also corrects the velocity and position error the
 * misalignment caused during the boost.
 * Star tracker: a measured attitude, time-tagged at its exposure (a fraction of a second before it arrives). It is
 * compared with the estimate at that time (a short attitude history); since the attitude error changes slowly, the
 * correction is then applied to the current state. Residual phi - noise; noise small across the boresight, larger
 * about it, plus the tracker's mounting uncertainty. Fixes whose normalized residual exceeds the gate are rejected.
 * Deciding what persistent rejections mean (a faulty tracker, or navigation itself wrong: re-acquire) is FDIR's
 * job (lv_fdir.h); NAV_Star(force) carries out a re-acquisition.
 */
#ifndef LV_NAV_H
#define LV_NAV_H

#define NAV_N 15
#define NAV_HIST 64              /* attitude history for time-tagged fixes (about 1 s at 60 Hz) */

typedef struct {
	int init;
	double t;
	double r[3], v[3], q[4];   /* q: body -> inertial, scalar first */
	double bg[3], ba[3];       /* bias estimates, body */
	double P[NAV_N][NAV_N];
	double w[3], f[3];         /* compensated body rate and specific force of the last cycle */
	double t_fix;
	int n_fix, n_rej, n_reacq;
	double rw_boost;              /* bias random-walk multiplier (1; raised in a degraded IMU configuration) */
	double hist_t[NAV_HIST], hist_q[NAV_HIST][4];
	int hist_i;
} LvNav;

typedef struct {
	double sig_r0, sig_v0;        /* initial position [m] and velocity [m/s] uncertainty */
	double sig_tilt0, sig_az0;    /* initial attitude uncertainty: tilt (about horizontal axes), azimuth (about the
	                               * vertical) [rad] */
	double sig_bg0, sig_ba0;      /* initial gyro [rad/s] and accelerometer [m/s2] bias uncertainty */
	double arw, vrw;              /* angle and velocity random walk [rad/sqrt(s), m/s/sqrt(s)] */
	double bg_rw, ba_rw;          /* bias random walks [rad/s/sqrt(s), m/s2/sqrt(s)] */
	double st_sig_cross, st_sig_bore;   /* star tracker noise across and about the boresight [rad] */
	double st_period;             /* use a fix at most this often [s] */
	double st_gate;               /* reject a fix whose normalized residual exceeds this (chi-square, 3 dof) */
	double sig_mis;               /* attitude error per radian of rotation (IMU misalignment and scale factor left
	                               * after calibration) [rad/rad] */
	double st_sig_mount;          /* tracker mounting knowledge (added to its noise) [rad] */
	double mu, re, omega_e;
} LvNavParams;

/* sensors the navigation reads */
typedef struct {
	double t;
	double dtheta[3], dvel[3];    /* IMU increments since the last call (body) [rad, m/s] */
	int coast;                    /* unpowered flight: propagate on gravity alone, accelerometers ignored (their bias
	                               * would otherwise integrate into velocity for the whole coast) */
} LvNavIn;

void NAV_Init(LvNav *n, const LvNavParams *p, double t, const double *r, const double *v, const double *Cbi);
void NAV_Step(LvNav *n, const LvNavParams *p, const LvNavIn *in);   /* strapdown and covariance, one frame */

/* a star-tracker fix: body -> inertial attitude C_meas at time t_tag, boresight bs (body). Gated (chi-square);
 * force: use it even if it fails the gate, after resetting the attitude uncertainty to the residual
 * (re-acquisition, decided by FDIR). d2_out: the normalized residual. */
#define NAV_FIX_USED 0
#define NAV_FIX_REJECTED 1
#define NAV_FIX_DROPPED (-1)
int NAV_Star(LvNav *n, const LvNavParams *p, double t_tag, const double *C_meas, const double *bs, int force, double *d2_out,
             double *z_out);   /* z_out: the attitude residual (estimate vs fix, inertial, rad) */

/* the IMU set changed (FDIR isolated a unit, or found two that disagree): the blended bias is no longer the one
 * estimated. Reopen its uncertainty to at least sig_bg, sig_ba, cut its correlations, and multiply the bias random
 * walk by rw_boost (a fault that cannot be isolated may still be drifting; the star fixes then track it) */
void NAV_Reconfig(LvNav *n, double sig_bg, double sig_ba, double rw_boost);
void NAV_Cbi(const LvNav *n, double *C);   /* body -> inertial, row-major */
void NAV_Sigmas(const LvNav *n, double *sig);   /* 1-sigma: position, velocity, attitude (RSS of 3 axes) */

#endif
