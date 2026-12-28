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
 * about it, plus the tracker's mounting uncertainty. Fixes whose normalized residual exceeds the gate are rejected;
 * after st_rej_max in a row the filter concludes that its own attitude is wrong rather than the tracker
 * (an over-confident filter rejects every fix for ever otherwise) and re-acquires: the attitude uncertainty is reset
 * to the residual and its correlations cut, then the fix is used.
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
	int n_fix, n_rej, rej_run, n_reacq;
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
	int st_rej_max;               /* after this many consecutive rejections, re-acquire the attitude from the tracker */
	double mu, re, omega_e;
} LvNavParams;

/* sensors the navigation reads */
typedef struct {
	double t;
	double dtheta[3], dvel[3];    /* IMU increments since the last call (body) [rad, m/s] */
	int st_valid;                 /* a star-tracker attitude this cycle */
	double st_t;                  /* ... its time tag (the exposure, earlier than now) */
	double st_C[9];               /* ... body -> inertial matrix, row-major */
	double st_bs[3];              /* its boresight in body axes */
	int coast;                    /* unpowered flight: propagate on gravity alone, accelerometers ignored (their bias
	                               * would otherwise integrate into velocity for the whole coast) */
} LvNavIn;

void NAV_Init(LvNav *n, const LvNavParams *p, double t, const double *r, const double *v, const double *Cbi);
void NAV_Step(LvNav *n, const LvNavParams *p, const LvNavIn *in, int use_star);
void NAV_Cbi(const LvNav *n, double *C);   /* body -> inertial, row-major */
void NAV_Sigmas(const LvNav *n, double *sig);   /* 1-sigma: position, velocity, attitude (RSS of 3 axes) */

#endif
