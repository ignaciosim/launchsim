/* lv_gnc: see lv_gnc.h */
#include <math.h>
#include <string.h>
#include "lv_gnc.h"
#include "lv_nav.h"
#include "lv_sp.h"
#include "lv_fdir.h"
#include "lv_rcs.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define G0 9.80665
#define J2 1.08263e-3
#define DEG (M_PI / 180.0)

typedef struct {
	int mode;
	double t_release, t_kick, t_meco;
	double n[3];             /* target orbital plane normal (inertial) */
	double kick_dir[3];      /* pitch-over direction (inertial horizontal at the pad, ground-track azimuth) */
	double nroll[3];         /* roll reference: body y kept along +/- the plane normal */
	double hold[3];          /* direction held while coasting */
	double rT, vT;           /* target radius and speed */
	/* PEG */
	double A, B, T, t_upd, t_cut;
	int peg_ok;
	double thrust1_max;      /* stage-1 thrust seen, for the cutoff detection */
	double roll_sign;
	int sep_done, fairing_done, released;
	/* kick stage */
	int use_kick, sep2_done;
	double t_cut2, t_circ;
	double ra_aim;           /* transfer-orbit apogee radius the PEG target is built from (J2-corrected) */
	double ra_pred;          /* apogee radius predicted with J2 for the current target */
	/* throttle, q estimate */
	double thr_last[2];      /* last throttle command, stages 1 and 2 */
	double t_prev, q_prev, qdot;
	int peg_limited, blend;
	double t_blend;          /* blend start */
	LvNav nav;
	int s2_ok;               /* stage-2 thrust confirmed */
	double a_filt, t_a;      /* filtered acceleration for PEG */
	double t_s2ok;
	double W[9];             /* J2000 -> launch inertial frame */
	LvFdir fdir;
	LvRcs rcs;
	double bf_x[3][2][2], bf_y[3][2][2];   /* bending filter state: section, axis (pitch, yaw); direct form I */
	double t_bf;
	int bf_on;
	int jets_fired;          /* jets fired in the last frame (the IMU's data this frame contains their push) */
	double t_rcs;
} LvState;

int LV_ParamsSize(void) { return (int)sizeof(LvParams); }
int LV_SensorsSize(void) { return (int)sizeof(LvSensors); }
int LV_CommandsSize(void) { return (int)sizeof(LvCommands); }
int LV_StateSize(void) { return (int)sizeof(LvState); }

/* ---- small vector helpers */
static double dot(const double *a, const double *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static double norm(const double *a) { return sqrt(dot(a, a)); }
static void cross(const double *a, const double *b, double *o)
{
	double t[3];
	t[0] = a[1] * b[2] - a[2] * b[1];
	t[1] = a[2] * b[0] - a[0] * b[2];
	t[2] = a[0] * b[1] - a[1] * b[0];
	o[0] = t[0]; o[1] = t[1]; o[2] = t[2];
}
static void unit(const double *a, double *o)
{
	double n = norm(a);
	int i;
	for (i = 0; i < 3; i++)
		o[i] = n > 0.0 ? a[i] / n : 0.0;
}
static void comb(double ka, const double *a, double kb, const double *b, double *o)
{
	int i;
	for (i = 0; i < 3; i++)
		o[i] = ka * a[i] + kb * b[i];
}
static void to_body(const double *Cbi, const double *xi, double *xb)      /* x_b = Cbi^T x_i */
{
	int i;
	for (i = 0; i < 3; i++)
		xb[i] = Cbi[i] * xi[0] + Cbi[3 + i] * xi[1] + Cbi[6 + i] * xi[2];
}
static void to_inertial(const double *Cbi, const double *xb, double *xi)  /* x_i = Cbi x_b */
{
	int i;
	for (i = 0; i < 3; i++)
		xi[i] = Cbi[3 * i] * xb[0] + Cbi[3 * i + 1] * xb[1] + Cbi[3 * i + 2] * xb[2];
}
static double clamp(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }

void LV_DefaultParams(LvParams *p)
{
	memset(p, 0, sizeof(*p));
	p->target_alt = 500e3;
	p->insert_peri = 200e3;
	p->target_incl = 97.4;          /* sun-synchronous at 500 km */
	p->southward = 1;
	p->kick_t = 8.0;
	p->kick_deg = 4.0;
	p->kick_rate = 1.0;
	p->ve[0] = 330.0 * G0;
	p->ve[1] = 343.0 * G0;
	p->ve[2] = 320.0 * G0;
	p->kick_thrust = 150.0;
	p->circ_tol = 0.1;
	p->x_eng[0] = 18.0;
	p->x_eng[1] = 5.8;
	p->gimbal_max = 6.0 * DEG;
	p->wn = 2.5;
	p->zeta = 0.8;
	p->rate_max = 5.0 * DEG;
	p->rcs_max = 50.0;
	p->rcs_max_py = 50.0;
	p->wn_rcs = 0.5;
	p->rate_max_rcs = 2.0 * DEG;
	p->wn_roll = 1.0;
	p->fairing_alt = 110e3;
	p->fairing_qbar = 50.0;
	p->sep_delay = 1.0;
	p->ign_delay = 3.0;
	p->peg_cycle = 1.0;
	p->peg_freeze = 8.0;
	p->fn_max = 0.3;
	p->mu = 3.986004418e14;
	p->re = 6378137.0;
	p->omega_e = 7.292115e-5;
	p->g_max = 4.5;
	p->q_max = 30e3;
	p->q_lead = 3.0;
	p->q_gain = 8.0;
	p->thr_min = 0.5;               /* ASSUMED deep-throttle limit */
	p->prop_reserve = 10.0;
	p->m2_ign = 2662.0;
	p->thrust2 = 25.8e3;
	p->q_blend = 1000.0;
	p->aq_blend = 5.0;
	p->blend_rate = 1.0;
	/* navigation: truth by default; the harness sets the IMU profile (--nav, --imu) */
	p->nav_mode = 0;
	p->nav_sig_r0 = 5.0;
	p->nav_sig_v0 = 0.01;
	p->nav_sig_tilt0 = 30e-6;
	p->nav_sig_az0 = 0.9e-3;
	p->nav_sig_bg0 = 0.01 * DEG / 3600.0;
	p->nav_sig_ba0 = 30e-6 * G0;
	p->nav_arw = 0.003 * DEG / 60.0;
	p->nav_vrw = 0.01 / 60.0;
	p->nav_bg_rw = 1e-9;
	p->nav_ba_rw = 1e-7;
	p->st_sig_cross = 5.0 / 3600.0 * DEG;
	p->st_sig_bore = 35.0 / 3600.0 * DEG;
	p->st_period = 0.2;
	p->st_gate = 25.0;
	p->nav_sig_mis = 20.0 / 3600.0 * DEG;   /* per radian of rotation */
	p->st_sig_mount = 20.0 / 3600.0 * DEG;
	p->st_rej_max = 25;
	p->nav_coast = 1;
	/* redundancy: three IMUs side by side on one plate, each upside down on its shelf (case y, z = body -y, -z); two
	 * star trackers: A looking along body -z (the zenith side in the coast: body z points at the Earth with the roll
	 * law of 5.4), B along body +y (the orbit-normal side), so that the Sun or the Earth rarely blinds both */
	p->n_imu = 3;
	p->n_st = 2;
	{
		double Cbc[9] = {1, 0, 0, 0, -1, 0, 0, 0, -1};
		double CbtA[9] = {1, 0, 0, 0, -1, 0, 0, 0, -1}, CbtB[9] = {1, 0, 0, 0, 0, 1, 0, -1, 0};
		int k;
		for (k = 0; k < LV_N_IMU; k++)
			memcpy(p->C_bc[k], Cbc, sizeof(Cbc));
		memcpy(p->C_bt[0], CbtA, sizeof(CbtA));
		memcpy(p->C_bt[1], CbtB, sizeof(CbtB));
	}
	/* FDIR thresholds for navigation-grade IMUs (the harness widens them for tactical grade), on a unit's difference
	 * from the others' median, twice in a row. Short window 0.5 s: 5e-5 rad (a 20 deg/h gyro difference) or 0.02 m/s
	 * (4 mg). Long window 10 s: 2e-4 rad (4 deg/h) or 0.15 m/s (1.5 mg). The healthy differences (mountings 2 x 20"
	 * times the rotation and velocity gained in a window, scale factors, biases, quantization) stay below them */
	p->fd_win[0] = 30;
	p->fd_win[1] = 600;
	p->fd_thr_g[0] = 5e-5;
	p->fd_thr_a[0] = 0.02;
	p->fd_thr_g[1] = 2e-4;
	p->fd_thr_a[1] = 0.15;
	p->fd_persist = 2;
	p->fd_stuck_n = 120;
	p->fd_rate_max = 1.0;
	p->fd_acc_max = 150.0;
	p->st_age_max = 0.5;
	/* reaction jets (README 4.5): four pods at 90 deg, two tangential jets each. Set A on stage 2's aft skirt
	 * (x 5.9 m, 15 N, cold gas), set B on the kick stage's aft ring (x 3.1 m, 5 N); radius 0.6 m. Pod order:
	 * +y, -y, +z, -z (body); in each pod the first jet pushes +z (or +y), the second -z (or -y) */
	{
		static const double pod_yz[4][2] = {{0.6, 0.0}, {-0.6, 0.0}, {0.0, 0.6}, {0.0, -0.6}};
		int set, q, k;
		for (set = 0; set < 2; set++)
			for (q = 0; q < 4; q++)
				for (k = 0; k < 2; k++) {
					int j = 8 * set + 2 * q + k;
					double sgn = k ? -1.0 : 1.0;
					p->jet_pos[j][0] = set ? 3.1 : 5.9;
					p->jet_pos[j][1] = pod_yz[q][0];
					p->jet_pos[j][2] = -pod_yz[q][1];          /* structural z is up, body z down */
					p->jet_dir[j][0] = 0.0;
					p->jet_dir[j][1] = q < 2 ? 0.0 : sgn;
					p->jet_dir[j][2] = q < 2 ? sgn : 0.0;
					p->jet_F[j] = set ? 5.0 : 15.0;
				}
	}
	p->bend_filt = 1;                    /* low-pass: robust to mode-frequency error, unlike the notches (README 4.12) */
	p->bend_fc = 9.0;
	p->bend_zeta = 0.7;
	p->bend_zz = 0.1;
	p->bend_zp = 0.5;
	{   /* from the structural model (lv/flex.py, README 4.12): first bending mode vs stage-1 propellant */
		static const double m[8] = {0.0, 463.0, 1110.0, 2313.0, 3700.0, 5550.0, 7400.0, 9250.0};
		static const double fz[8] = {13.03, 12.09, 10.83, 9.20, 7.98, 7.02, 6.52, 6.31};
		static const double f2[8] = {32.73, 27.81, 25.37, 24.20, 24.03, 23.46, 21.12, 18.29};
		memcpy(p->bend_tab_m, m, sizeof(m));
		memcpy(p->bend_tab_f, fz, sizeof(fz));
		memcpy(p->bend_tab_f2, f2, sizeof(f2));
	}
	p->rcs_ideal = 0;
	p->jet_tmin = 0.010;
	p->rcs_wf = 0.1;
	p->fd_jet = 1;
	p->fd_jet_win = 30;
	p->fd_jet_persist = 2;
	p->fd_jet_thr = 2.0;
	/* two trackers' residuals differ by their mounting and noise errors: about 70" (3-D, 1 sigma) here */
	p->st_xgate = 200.0 / 3600.0 * DEG;
	p->st_hold = 1800.0;   /* a wrong re-acquisition is worse than coasting on the gyros (0.01 deg/h) */
	p->imu_lsb_th = 1.0 / 3600.0 * DEG;     /* 1 arcsec per pulse (ring-laser gyro class) */
	p->imu_lsb_dv = 0.5e-3;                 /* 0.5 mm/s per pulse */
	p->jd0 = 2461485.416667;                /* 2027-03-20 22:00 UTC */
	p->nav_nutation = 1;
}

/* inertial launch azimuth for the inclination at the latitude of r, the horizontal direction u along it and the
 * plane normal n = r x u (the plane through r with that inclination, RAAN free) */
static double plane_through(const double *r, double incl, int southward, double *u, double *n)
{
	double r_hat[3], zax[3] = {0.0, 0.0, 1.0}, east[3], north[3], lat, sa, az;
	unit(r, r_hat);
	cross(zax, r_hat, east);
	unit(east, east);
	cross(r_hat, east, north);
	lat = asin(clamp(r_hat[2], -1.0, 1.0));
	sa = clamp(cos(incl) / cos(lat), -1.0, 1.0);
	az = southward ? M_PI - asin(sa) : asin(sa);
	comb(cos(az), north, sin(az), east, u);
	cross(r_hat, u, n);
	unit(n, n);
	return az;
}

static void fdir_cfg(const LvParams *p, LvFdirCfg *c);

static void nav_params(const LvParams *p, LvNavParams *np)
{
	np->sig_r0 = p->nav_sig_r0; np->sig_v0 = p->nav_sig_v0;
	np->sig_tilt0 = p->nav_sig_tilt0; np->sig_az0 = p->nav_sig_az0;
	np->sig_bg0 = p->nav_sig_bg0; np->sig_ba0 = p->nav_sig_ba0;
	np->arw = p->nav_arw; np->vrw = p->nav_vrw; np->bg_rw = p->nav_bg_rw; np->ba_rw = p->nav_ba_rw;
	np->st_sig_cross = p->st_sig_cross; np->st_sig_bore = p->st_sig_bore;
	np->st_period = p->st_period; np->st_gate = p->st_gate;
	np->sig_mis = p->nav_sig_mis; np->st_sig_mount = p->st_sig_mount;
	np->mu = p->mu; np->re = p->re; np->omega_e = p->omega_e;
}

void LV_Init(void *state, const LvParams *p, const LvSensors *s)
{
	LvState *st = (LvState *)state;
	double r_hat[3], zax[3] = {0.0, 0.0, 1.0}, east[3], north[3], u[3], az_i, az_r, vorb, veq, yb[3], yi[3];
	memset(st, 0, sizeof(*st));
	st->mode = LV_PAD;
	st->use_kick = p->insert_peri > 0.0 && p->insert_peri < p->target_alt;
	if (st->use_kick) {                      /* PEG target: perigee of the transfer orbit */
		st->rT = p->re + p->insert_peri;
		st->ra_aim = p->re + p->target_alt;
		st->vT = sqrt(p->mu * (2.0 / st->rT - 2.0 / (st->rT + st->ra_aim)));
	} else {
		st->rT = p->re + p->target_alt;
		st->vT = sqrt(p->mu / st->rT);
	}
	unit(s->r, r_hat);
	cross(zax, r_hat, east);
	unit(east, east);
	cross(r_hat, east, north);
	/* inertial launch azimuth for the inclination, then the ground-track azimuth that absorbs the pad's
	 * rotation speed (the pitch-over goes that way; stage 2 steers out the rest of the plane error) */
	az_i = plane_through(s->r, p->target_incl * DEG, p->southward, u, st->n);
	vorb = st->vT;
	veq = p->omega_e * norm(s->r) * cos(s->lat0);
	az_r = atan2(vorb * sin(az_i) - veq, vorb * cos(az_i));
	comb(cos(az_r), north, sin(az_r), east, st->kick_dir);
	/* roll reference: the plane normal, signed as the body y axis at the pad */
	yb[0] = 0.0; yb[1] = 1.0; yb[2] = 0.0;
	to_inertial(s->Cbi, yb, yi);
	st->roll_sign = dot(yi, st->n) >= 0.0 ? 1.0 : -1.0;
	comb(st->roll_sign, st->n, 0.0, st->n, st->nroll);
	memcpy(st->hold, r_hat, sizeof(r_hat));
	st->thr_last[0] = st->thr_last[1] = 1.0;
	st->t_prev = s->t;
	if (p->nav_mode) {
		LvNavParams np;
		nav_params(p, &np);
		NAV_Init(&st->nav, &np, s->t, s->r, s->v, s->Cbi_align);
		{
			LvFdirCfg fc;
			fdir_cfg(p, &fc);
			FDIR_Init(&st->fdir, &fc);
		}
		SP_FrameJ2000(p->jd0, p->nav_nutation, st->W);
	}
	RCS_Init(&st->rcs);
}

static void rcs_cfg(const LvParams *p, LvRcsCfg *c)
{
	memcpy(c->pos, p->jet_pos, sizeof(c->pos));
	memcpy(c->dir, p->jet_dir, sizeof(c->dir));
	memcpy(c->F, p->jet_F, sizeof(c->F));
	c->tmin = p->jet_tmin;
	c->wf = p->rcs_wf;
	c->fd_on = p->fd_jet;
	c->fd_win = p->fd_jet_win;
	c->fd_persist = p->fd_jet_persist;
	c->fd_thr = p->fd_jet_thr;
}

/* the reaction-jet stage after attitude control: stage 1 keeps the ideal moments (a clustered first stage rolls
 * by differential gimbal; launchsim's single-engine stage 1 stands in with the moment); afterwards the demand goes
 * to the jets of the stage that is flying */
static void rcs_actuate(LvState *st, const LvParams *p, const LvSensors *s, LvCommands *c)
{
	LvRcsCfg rc;
	double dt = s->t - st->t_rcs;
	int j, set, fd;
	memcpy(c->rcs_dem, c->rcs, sizeof(c->rcs_dem));
	memset(c->jet_on, 0, sizeof(c->jet_on));
	st->t_rcs = s->t;
	st->jets_fired = 0;
	if (!(p->rcs_ideal || st->mode <= LV_GRAVITY_TURN) && dt > 0.0) {
		rcs_cfg(p, &rc);
		set = st->mode <= LV_SEP2 ? 0 : 1;
		fd = set == 1 && (st->mode == LV_COAST || st->mode == LV_CIRC || st->mode == LV_ORBIT) ? 1
		   : set == 0 && st->mode == LV_PEG ? 2 : 0;
		RCS_Step(&st->rcs, &rc, set, fd, s->t, dt, c->rcs_dem, s->cg_x, s->inertia, s->w, c->jet_on, &st->fdir);
		c->rcs[0] = c->rcs[1] = c->rcs[2] = 0.0;
		for (j = 0; j < LV_N_JET; j++)
			st->jets_fired |= c->jet_on[j] > 0.0;
	}
	c->jet_ok = c->jet_latch = 0;
	for (j = 0; j < LV_N_JET; j++)
		c->jet_ok |= st->rcs.ok[j] << j;
	for (j = 0; j < LV_N_POD; j++)
		c->jet_latch |= st->rcs.latch_closed[j] << j;
	c->n_ev = st->fdir.n_ev;
	memcpy(c->ev, st->fdir.ev, sizeof(c->ev));
}

/* gravity with J2 (the Earth's axis is the inertial z axis) */
static void grav_j2(const LvParams *p, const double *r, double *g)
{
	double rn = norm(r), z2 = r[2] * r[2] / (rn * rn), k = 1.5 * J2 * (p->re / rn) * (p->re / rn), m = -p->mu / (rn * rn * rn);
	g[0] = m * r[0] * (1.0 + k * (1.0 - 5.0 * z2));
	g[1] = m * r[1] * (1.0 + k * (1.0 - 5.0 * z2));
	g[2] = m * r[2] * (1.0 + k * (3.0 - 5.0 * z2));
}

/* coast from (r, v) with J2 until the radial speed turns negative: the apogee radius actually reached (RK4, 10 s) */
static double apogee_j2(const LvParams *p, const double *r0, const double *v0)
{
	double x[6], k[4][6], y[6], h = 10.0, t, vr, vr_prev = 0.0, rn = 0.0, rn_prev;
	int i, n;
	memcpy(x, r0, 3 * sizeof(double));
	memcpy(x + 3, v0, 3 * sizeof(double));
	rn_prev = norm(x);
	for (t = 0.0; t < 6000.0; t += h) {
		for (n = 0; n < 4; n++) {
			for (i = 0; i < 6; i++)
				y[i] = x[i] + (n == 0 ? 0.0 : (n == 3 ? h : 0.5 * h) * k[n - 1][i]);
			for (i = 0; i < 3; i++)
				k[n][i] = y[3 + i];
			grav_j2(p, y, k[n] + 3);
		}
		for (i = 0; i < 6; i++)
			x[i] += h / 6.0 * (k[0][i] + 2.0 * k[1][i] + 2.0 * k[2][i] + k[3][i]);
		rn = norm(x);
		vr = dot(x, x + 3) / rn;
		if (t > 60.0 && vr_prev > 0.0 && vr <= 0.0) {
			/* the maximum of r between the last two samples: parabola through r with slopes vr_prev, vr */
			double s = vr_prev / (vr_prev - vr);
			return rn_prev + vr_prev * s * h * 0.5;
		}
		vr_prev = vr;
		rn_prev = rn;
	}
	return rn;
}

/* Burn integrals b[n] = int_0^T a(t) t^n dt, n = 0..2, of the thrust acceleration: full thrust (a = ve / (tau - t))
 * until T1, where it reaches the cap, then constant acceleration amax (throttling down as the mass drops). */
static void burn_ints(double T, double tau, double ve, double T1, double amax, double *b)
{
	double t1 = T < T1 ? T : T1;
	b[0] = -ve * log(1.0 - t1 / tau);
	b[1] = b[0] * tau - ve * t1;
	b[2] = b[1] * tau - ve * t1 * t1 / 2.0;
	if (T > T1) {
		b[0] += amax * (T - T1);
		b[1] += amax * (T * T - T1 * T1) / 2.0;
		b[2] += amax * (T * T * T - T1 * T1 * T1) / 3.0;
	}
}

/* burn time for a velocity gain dv (the same profile) */
static double t_of_dv(double dv, double tau, double ve, double T1, double amax)
{
	double dv1 = T1 < tau ? -ve * log(1.0 - T1 / tau) : 1e30;
	if (dv <= dv1)
		return tau * (1.0 - exp(-dv / ve));
	return T1 + (dv - dv1) / amax;
}

/* Powered Explicit Guidance (in-plane, linear-tangent radial steering) to (rT, vr = 0, vT): updates A, B, T.
 * a: full-thrust acceleration now; amax: the acceleration cap (0: none); dv_avail: the velocity the propellant above
 * the reserve can still give. When the target needs more, peg_limited is set but the steering keeps the burn time
 * the target needs (a nominal-shaped trajectory; clamping it would force r and vr into the shorter burn and steer
 * steeply); the reserve then ends the burn, short on speed. */
static void peg_update(LvState *st, double mu, double r, double vr, double vt, double a, double ve, double amax, double dv_avail)
{
	double tau = ve / a, T = st->T, b[3], c0, c1, det, A, B, h, hT, dh, rm, C, CT, aT, fr, frT, frd, ft, ftd, ftdd, dv, T1, Tmax;
	int it;
	T1 = amax > 0.0 ? (a < amax ? tau * (1.0 - a / amax) : 0.0) : 1e30;
	Tmax = T1 > 1e29 ? 0.98 * tau : 2.0 * t_of_dv(dv_avail, tau, ve, T1, amax) + 60.0;
	if (!st->peg_ok || T <= 0.0) {             /* first guess from the speed still to gain */
		dv = sqrt((st->vT - vt) * (st->vT - vt) + vr * vr);
		T = t_of_dv(dv, tau, ve, T1, amax);
	}
	A = st->A; B = st->B;
	st->peg_limited = 0;
	for (it = 0; it < 5; it++) {
		T = clamp(T, 1.0, Tmax);
		burn_ints(T, tau, ve, T1, amax, b);
		c0 = b[0] * T - b[1];
		c1 = b[1] * T - b[2];
		det = b[0] * c1 - b[1] * c0;
		if (fabs(det) < 1e-9)
			break;
		/* [b0 b1; c0 c1] [A; B] = [-vr; rT - r - vr T] */
		A = ((-vr) * c1 - b[1] * (st->rT - r - vr * T)) / det;
		B = (b[0] * (st->rT - r - vr * T) - c0 * (-vr)) / det;
		/* time to go from the angular momentum still to gain */
		h = r * vt;
		hT = st->rT * st->vT;
		dh = hT - h;
		rm = 0.5 * (r + st->rT);
		C = (mu / (r * r) - vt * vt / r) / a;
		aT = T < T1 ? a / (1.0 - T / tau) : amax;
		CT = (mu / (st->rT * st->rT) - st->vT * st->vT / st->rT) / aT;
		fr = A + C;
		frT = A + B * T + CT;
		frd = (frT - fr) / T;
		ft = 1.0 - fr * fr / 2.0;
		ftd = -fr * frd;
		ftdd = -frd * frd / 2.0;
		/* int a (ft + ftd t + ftdd t^2) dt = dh / rm, for the velocity gain b0 */
		if (T <= T1) {                         /* full thrust throughout: closed form */
			dv = dh / rm + ve * T * (ftd + ftdd * tau) + ftdd * ve * T * T / 2.0;
			dv /= (ft + ftd * tau + ftdd * tau * tau);
		} else {                               /* with the capped phase: Newton on T */
			double Tn = T, g, dg, aTn;
			int k;
			for (k = 0; k < 4; k++) {
				burn_ints(Tn, tau, ve, T1, amax, b);
				g = ft * b[0] + ftd * b[1] + ftdd * b[2] - dh / rm;
				aTn = Tn < T1 ? a / (1.0 - Tn / tau) : amax;
				dg = aTn * (ft + ftd * Tn + ftdd * Tn * Tn);
				if (!(dg > 1e-9))
					break;
				Tn = clamp(Tn - g / dg, 1.0, Tmax);
			}
			burn_ints(Tn, tau, ve, T1, amax, b);
			dv = b[0];
		}
		if (!(dv > 0.0))
			break;
		st->peg_limited = dv > dv_avail;
		T = t_of_dv(dv, tau, ve, T1, amax);
	}
	if (isfinite(A) && isfinite(B) && isfinite(T)) {
		st->A = A; st->B = B; st->T = clamp(T, 1.0, Tmax);
		st->peg_ok = 1;
	}
}

/* PEG steering direction d: re-plan every peg_cycle (the target plane through the current position; with the kick
 * stage, the J2 apogee correction when correct_j2), then the linear-tangent law with plane steering.
 * a_full: full-thrust acceleration; a_now: the acceleration flown now. */
static void peg_steer(LvState *st, const LvParams *p, const LvSensors *s, double a_full, double a_now, double dv_avail,
                      int correct_j2, LvCommands *c, double *d)
{
	double r_hat[3], h_hat[3], r, vr, vt, C, fr, fn, ft, u[3], amax = p->g_max * G0;
	int i;
	unit(s->r, r_hat);
	r = norm(s->r);
	vr = dot(s->v, r_hat);
	/* re-plan every peg_cycle; every 0.1 s during the first 2 s of stage-2 guidance, while the acceleration settles */
	double cyc = (st->s2_ok && s->t - st->t_s2ok < 2.0) ? 0.1 : p->peg_cycle;
	if (s->t - st->t_upd >= cyc && (!st->peg_ok || st->t_upd < -1e8 || st->T - (s->t - st->t_upd) > p->peg_freeze)) {
		plane_through(s->r, p->target_incl * DEG, p->southward, u, st->n);
		comb(st->roll_sign, st->n, 0.0, st->n, st->nroll);
		cross(st->n, r_hat, h_hat);
		unit(h_hat, h_hat);
		vt = dot(s->v, h_hat);
		peg_update(st, p->mu, r, vr, vt, a_full, p->ve[1], amax, dv_avail);
		if (correct_j2 && st->use_kick && st->peg_ok) {
			/* predicted insertion state (target perigee, ahead along the plane by the downrange still to fly),
			 * coasted with J2 to apogee: move the aim point by the miss, rebuild the target speed */
			double phi = 0.5 * (vt + st->vT) * st->T / r, rc[3], vc[3];
			for (i = 0; i < 3; i++) {
				rc[i] = st->rT * (cos(phi) * r_hat[i] + sin(phi) * h_hat[i]);
				vc[i] = st->vT * (-sin(phi) * r_hat[i] + cos(phi) * h_hat[i]);
			}
			st->ra_pred = apogee_j2(p, rc, vc);
			st->ra_aim += clamp(p->re + p->target_alt - st->ra_pred, -20e3, 20e3);
			st->vT = sqrt(p->mu * (2.0 / st->rT - 2.0 / (st->rT + st->ra_aim)));
		}
		st->t_upd = s->t;
		st->t_cut = s->t + st->T;
	}
	cross(st->n, r_hat, h_hat);
	unit(h_hat, h_hat);
	vt = dot(s->v, h_hat);
	c->vn = dot(s->v, st->n);
	C = (p->mu / (r * r) - vt * vt / r) / a_now;
	fr = clamp(st->A + st->B * (s->t - st->t_upd) + C, -0.9, 0.9);
	c->tgo = st->t_cut - s->t;
	fn = clamp(-c->vn / (a_now * (c->tgo > 10.0 ? c->tgo : 10.0)), -p->fn_max, p->fn_max);
	ft = sqrt(clamp(1.0 - fr * fr - fn * fn, 0.0, 1.0));
	for (i = 0; i < 3; i++)
		d[i] = fr * r_hat[i] + ft * h_hat[i] + fn * st->n[i];
	unit(d, d);
	c->peg_A = st->A;
	c->peg_B = st->B;
}

/* throttle for engine eng: the acceleration cap (the full thrust from the sensed thrust and the last command) and,
 * when q_on, the dynamic-pressure limiter on the predicted q */
static double throttle(LvState *st, const LvParams *p, const LvSensors *s, int eng, int q_on)
{
	double thr = 1.0, tl = st->thr_last[eng], qp;
	if (p->g_max > 0.0 && tl > 0.05 && s->thrust[eng] > 100.0) {
		double afull = s->thrust[eng] / tl / s->mass;
		if (afull * thr > p->g_max * G0)
			thr = p->g_max * G0 / afull;
	}
	if (q_on && p->q_max > 0.0) {
		qp = s->qbar + st->qdot * p->q_lead;
		thr = fmin(thr, 1.0 - p->q_gain * (qp - p->q_max) / p->q_max);
	}
	thr = clamp(thr, p->thr_min, 1.0);
	st->thr_last[eng] = thr;
	return thr;
}

/* the velocity the stage-2 propellant above the reserve can give, at mass m */
static double dv_left(const LvParams *p, double m, double prop)
{
	double mp = prop - p->prop_reserve;
	if (mp <= 0.0)
		return 1.0;
	if (mp > 0.99 * m)
		mp = 0.99 * m;
	return p->ve[1] * log(m / (m - mp));
}

/* attitude: put body x on d (inertial); roll body y on the plane normal. Gimbal and reaction-jet commands. */
/* a second-order section H(s) = (n2 s^2 + n1 s + n0) / (s^2 + d1 s + d0), by the bilinear transform prewarped at w0,
 * applied to u with state x (inputs), y (outputs) */
static double biquad(double n2, double n1, double n0, double d1, double d0, double w0, double dt, double u, double *x, double *y)
{
	double K = w0 / tan(w0 * dt / 2.0), K2 = K * K;
	double a0 = K2 + d1 * K + d0;
	double b0 = (n2 * K2 + n1 * K + n0) / a0, b1 = 2.0 * (n0 - n2 * K2) / a0, b2 = (n2 * K2 - n1 * K + n0) / a0;
	double a1 = 2.0 * (d0 - K2) / a0, a2 = (K2 - d1 * K + d0) / a0;
	double out = b0 * u + b1 * x[0] + b2 * x[1] - a1 * y[0] - a2 * y[1];
	x[1] = x[0];
	x[0] = u;
	y[1] = y[0];
	y[0] = out;
	return out;
}

/* predicted mode frequency [Hz] from the propellant left in stage 1 (table interpolation) */
static double bend_freq(const LvParams *p, const double *tab, double prop)
{
	int k;
	for (k = 0; k < 7; k++)
		if (prop <= p->bend_tab_m[k + 1]) {
			double a = clamp((prop - p->bend_tab_m[k]) / (p->bend_tab_m[k + 1] - p->bend_tab_m[k]), 0.0, 1.0);
			return tab[k] + a * (tab[k + 1] - tab[k]);
		}
	return tab[7];
}

/* the bending filter: a cascade of sections on the moment command, so the loop doesn't feed the bending modes the
 * gyros pick up. Low-pass: attenuates everything above its corner (gain stabilization). Notches: cut a band around
 * each mode's predicted frequency, which moves as propellant burns (the table is mission data) */
static double bend_filter(LvState *st, const LvParams *p, const LvSensors *s, int ax, double u, double dt)
{
	double w, f_nyq = 0.45 / dt;
	if (p->bend_filt & 1) {
		w = 2.0 * M_PI * fmin(p->bend_fc, f_nyq);
		u = biquad(0.0, 0.0, w * w, 2.0 * p->bend_zeta * w, w * w, w, dt, u, st->bf_x[0][ax], st->bf_y[0][ax]);
	}
	if (p->bend_filt & 2) {
		w = 2.0 * M_PI * fmin(bend_freq(p, p->bend_tab_f, s->prop[0]), f_nyq);
		u = biquad(1.0, 2.0 * p->bend_zz * w, w * w, 2.0 * p->bend_zp * w, w * w, w, dt, u, st->bf_x[1][ax], st->bf_y[1][ax]);
	}
	if (p->bend_filt & 4) {
		w = 2.0 * M_PI * fmin(bend_freq(p, p->bend_tab_f2, s->prop[0]), f_nyq);
		u = biquad(1.0, 2.0 * p->bend_zz * w, w * w, 2.0 * p->bend_zp * w, w * w, w, dt, u, st->bf_x[2][ax], st->bf_y[2][ax]);
	}
	return u;
}

static void attitude(LvState *st, const LvParams *p, const LvSensors *s, LvCommands *c, int eng)
{
	double xb[3] = {1.0, 0.0, 0.0}, xi[3], e_i[3], e_b[3], yb[3] = {0.0, 1.0, 0.0}, yi[3], er_i[3], cang, ang, sang;
	double my, mz, T, l, wcmd, ax, roll_e, wn, rmax;
	int k;
	to_inertial(s->Cbi, xb, xi);
	cross(xi, c->dcmd, e_i);
	sang = norm(e_i);
	cang = dot(xi, c->dcmd);
	ang = atan2(sang, cang);
	c->att_err_deg = ang / DEG;
	if (sang > 1e-12)
		for (k = 0; k < 3; k++)
			e_i[k] *= ang / sang;          /* rotation vector body x -> d */
	to_body(s->Cbi, e_i, e_b);
	/* pitch (body y) and yaw (body z): rate-limited PD -> angular acceleration -> moment -> gimbal angle of the
	 * burning stage-1 / stage-2 engine, or reaction jets when none is (coasts, the fixed kick-stage engine) */
	T = eng < 2 ? s->thrust[eng] : 0.0;
	l = eng < 2 ? p->x_eng[eng] - s->cg_x : 0.0;
	c->gimbal[0][0] = c->gimbal[0][1] = c->gimbal[1][0] = c->gimbal[1][1] = 0.0;
	c->rcs[1] = c->rcs[2] = 0.0;
	if (T > 100.0 && l > 0.1) {
		wn = p->wn;
		rmax = p->rate_max;
	} else {
		wn = p->wn_rcs;
		rmax = p->rate_max_rcs;
	}
	wcmd = clamp(wn / (2.0 * p->zeta) * e_b[1], -rmax, rmax);
	ax = 2.0 * p->zeta * wn * (wcmd - s->w[1]);
	my = s->inertia[1] * ax;
	wcmd = clamp(wn / (2.0 * p->zeta) * e_b[2], -rmax, rmax);
	ax = 2.0 * p->zeta * wn * (wcmd - s->w[2]);
	mz = s->inertia[2] * ax;
	if (eng == 0 && T > 100.0 && p->bend_filt) {    /* stage 1 steering: bending filter on the commands */
		double dt = s->t - st->t_bf;
		if (!st->bf_on || dt <= 0.0 || dt > 0.1) {        /* (re)start at steady state on the current command */
			int a, i, sec;
			for (sec = 0; sec < 3; sec++)
				for (a = 0; a < 2; a++)
					for (i = 0; i < 2; i++)
						st->bf_x[sec][a][i] = st->bf_y[sec][a][i] = a ? mz : my;
			st->bf_on = 1;
		} else {
			my = bend_filter(st, p, s, 0, my, dt);
			mz = bend_filter(st, p, s, 1, mz, dt);
		}
		st->t_bf = s->t;
	} else
		st->bf_on = 0;
	if (T > 100.0 && l > 0.1) {
		/* JSBSim engine angles: M_y = -T l sin(pitch), M_z = -T l sin(yaw) */
		c->gimbal[eng][0] = asin(clamp(-my / (T * l), -sin(p->gimbal_max), sin(p->gimbal_max)));
		c->gimbal[eng][1] = asin(clamp(-mz / (T * l), -sin(p->gimbal_max), sin(p->gimbal_max)));
	} else {
		c->rcs[1] = clamp(my, -p->rcs_max_py, p->rcs_max_py);
		c->rcs[2] = clamp(mz, -p->rcs_max_py, p->rcs_max_py);
	}
	/* roll: rotate body y towards the plane normal about body x */
	to_inertial(s->Cbi, yb, yi);
	cross(yi, st->nroll, er_i);
	roll_e = dot(er_i, xi);
	c->rcs[0] = clamp(s->inertia[0] * (p->wn_roll * p->wn_roll * roll_e - 2.0 * 0.8 * p->wn_roll * s->w[0]), -p->rcs_max, p->rcs_max);
}

static void gnc_step(LvState *st, const LvParams *p, const LvSensors *s, LvCommands *c);

/* the navigated sensors: the estimate replaces the truth guidance and control would otherwise read */
static void navigated(const LvState *st, const LvParams *p, const LvSensors *s, LvSensors *o)
{
	const LvNav *n = &st->nav;
	double vrel[3], rn, sl, rl;
	*o = *s;
	memcpy(o->r, n->r, sizeof(o->r));
	memcpy(o->v, n->v, sizeof(o->v));
	NAV_Cbi(n, o->Cbi);
	memcpy(o->w, n->w, sizeof(o->w));
	memcpy(o->fb, n->f, sizeof(o->fb));
	vrel[0] = n->v[0] + p->omega_e * n->r[1];          /* v - omega_e x r: air-relative, no wind */
	vrel[1] = n->v[1] - p->omega_e * n->r[0];
	vrel[2] = n->v[2];
	to_body(o->Cbi, vrel, o->vab);
	rn = norm(n->r);
	sl = n->r[2] / rn;                                 /* altitude over the ellipsoid (geocentric approximation) */
	rl = p->re * (1.0 - 0.0033528107 * sl * sl);
	o->alt = rn - rl;
}

static void fdir_cfg(const LvParams *p, LvFdirCfg *c)
{
	int L;
	c->n_imu = p->n_imu; c->n_st = p->n_st;
	for (L = 0; L < 2; L++) {
		c->win[L] = p->fd_win[L];
		c->thr_g[L] = p->fd_thr_g[L];
		c->thr_a[L] = p->fd_thr_a[L];
	}
	c->persist = p->fd_persist;
	c->stuck_n = p->fd_stuck_n; c->rate_max = p->fd_rate_max; c->acc_max = p->fd_acc_max;
	c->st_period = p->st_period; c->st_age_max = p->st_age_max; c->st_isol_n = p->st_rej_max;
	c->st_xgate = p->st_xgate; c->st_hold = p->st_hold;
}

void LV_Step(void *state, const LvParams *p, const LvSensors *s, LvCommands *c)
{
	LvState *st = (LvState *)state;
	if (p->nav_mode) {
		LvNavParams np;
		LvNavIn in;
		LvSensors sn;
		LvFdirCfg fc;
		double dth[LV_N_IMU][3], dv[LV_N_IMU][3], dt = s->t - st->nav.t;
		int k, j, ok[LV_N_IMU], raw[LV_N_IMU][6], reconfig;
		nav_params(p, &np);
		fdir_cfg(p, &fc);
		in.t = s->t;
		/* 1. sensor processing, each IMU: counts -> body increments */
		for (k = 0; k < LV_N_IMU; k++) {
			ok[k] = k < p->n_imu && SP_Imu(s->imu_cnt_th[k], s->imu_cnt_dv[k], s->imu_status[k], p->imu_lsb_th, p->imu_lsb_dv,
			                               p->C_bc[k], dth[k], dv[k]);
			for (j = 0; j < 3; j++) {
				raw[k][j] = s->imu_cnt_th[k][j];
				raw[k][3 + j] = s->imu_cnt_dv[k][j];
			}
		}
		/* 2. FDIR: checks, vote, blend of the healthy units */
		c->imu_used = FDIR_Imu(&st->fdir, &fc, s->t, dt, dth, dv, ok, (const int (*)[6])raw, in.dtheta, in.dvel, &reconfig);
		if (reconfig == 1)            /* a unit isolated: the blend changed by up to the units' bias spread */
			NAV_Reconfig(&st->nav, np.sig_bg0 * 2.0, np.sig_ba0 * 2.0, 1.0);
		else if (reconfig == 2)       /* degraded: the blend may carry a fault up to the detection thresholds */
			NAV_Reconfig(&st->nav, p->fd_thr_g[0] * 60.0 / p->fd_win[0], p->fd_thr_a[0] * 60.0 / p->fd_win[0], 100.0);
		/* 3. navigation: strapdown and covariance */
		/* coast mode, except in frames whose IMU data contains a jet pulse (the jets push the stage sideways) */
		in.coast = p->nav_coast && (st->mode == LV_COAST || st->mode == LV_ORBIT) && !st->jets_fired;
		NAV_Step(&st->nav, &np, &in);
		/* 4. star trackers: sensor processing, FDIR checks, navigation's gated update, FDIR's verdict */
		if (p->nav_mode == 2)
			for (k = 0; k < p->n_st && k < LV_N_ST; k++) {
				double Cm[9], d2 = 0.0, bs[3], z[3] = {0.0, 0.0, 0.0};
				int sp_ok = s->st_new[k] && SP_Star(s->st_q[k], s->st_status[k], st->W, p->C_bt[k], Cm), res;
				if (!FDIR_StarPre(&st->fdir, &fc, k, s->t, s->st_new[k], sp_ok, s->st_t[k]))
					continue;
				bs[0] = p->C_bt[k][2]; bs[1] = p->C_bt[k][5]; bs[2] = p->C_bt[k][8];   /* tracker z in body */
				res = NAV_Star(&st->nav, &np, s->st_t[k], Cm, bs, 0, &d2, z);
				if (FDIR_StarPost(&st->fdir, &fc, k, s->t, res, d2, z))
					NAV_Star(&st->nav, &np, s->st_t[k], Cm, bs, 1, &d2, NULL);
			}
		/* 5. guidance and control on the estimate */
		navigated(st, p, s, &sn);
		gnc_step(st, p, &sn, c);
		rcs_actuate(st, p, &sn, c);
		/* telemetry */
		memcpy(c->nav_r, st->nav.r, sizeof(c->nav_r));
		memcpy(c->nav_v, st->nav.v, sizeof(c->nav_v));
		NAV_Cbi(&st->nav, c->nav_Cbi);
		memcpy(c->nav_bg, st->nav.bg, sizeof(c->nav_bg));
		memcpy(c->nav_ba, st->nav.ba, sizeof(c->nav_ba));
		NAV_Sigmas(&st->nav, c->nav_sig);
		c->nav_fixes = st->nav.n_fix;
		c->nav_rej = st->nav.n_rej;
		c->nav_reacq = st->nav.n_reacq;
		c->imu_ok = c->st_ok = 0;
		for (k = 0; k < LV_N_IMU; k++)
			c->imu_ok |= st->fdir.imu_ok[k] << k;
		for (k = 0; k < LV_N_ST; k++)
			c->st_ok |= st->fdir.st_ok[k] << k;
		c->n_ev = st->fdir.n_ev;
		memcpy(c->ev, st->fdir.ev, sizeof(c->ev));
	} else {
		gnc_step(st, p, s, c);
		rcs_actuate(st, p, s, c);
	}
}

static void gnc_step(LvState *st, const LvParams *p, const LvSensors *s, LvCommands *c)
{
	double r_hat[3], h_hat[3], r, a, k, vair[3], d[3], hv[3], vg[3], v2, sma, ev[3], e, cE, sE, M, ra, dv, tb;
	int eng, i;
	unit(s->r, r_hat);
	cross(st->n, r_hat, h_hat);              /* downrange horizontal in the target plane */
	unit(h_hat, h_hat);
	r = norm(s->r);
	c->vn = dot(s->v, st->n);
	c->tgo = 0.0;
	c->throttle[0] = c->throttle[1] = c->throttle[2] = 0.0;
	if (s->thrust[0] > st->thrust1_max && st->thr_last[0] > 0.05)
		st->thrust1_max = s->thrust[0] / st->thr_last[0];   /* full-throttle thrust seen */
	if (s->t > st->t_prev) {                 /* dq/dt, filtered (0.5 s) */
		double dt = s->t - st->t_prev;
		st->qdot += ((s->qbar - st->q_prev) / dt - st->qdot) * fmin(1.0, dt / 0.5);
	}
	st->t_prev = s->t;
	st->q_prev = s->qbar;
	c->blend = 0;

	switch (st->mode) {
	case LV_PAD:
		c->throttle[0] = 1.0;
		memcpy(c->dcmd, r_hat, sizeof(r_hat));
		if (s->thrust[0] > 1.1 * s->mass * G0) {
			st->released = 1;
			st->t_release = s->t;
			st->mode = LV_VERTICAL;
		}
		break;
	case LV_VERTICAL:
		c->throttle[0] = throttle(st, p, s, 0, 1);
		memcpy(c->dcmd, r_hat, sizeof(r_hat));
		if (s->t - st->t_release >= p->kick_t) {
			st->t_kick = s->t;
			st->mode = LV_KICK;
		}
		break;
	case LV_KICK:
		c->throttle[0] = throttle(st, p, s, 0, 1);
		k = clamp((s->t - st->t_kick) * p->kick_rate, 0.0, p->kick_deg) * DEG;
		comb(cos(k), r_hat, sin(k), st->kick_dir, c->dcmd);
		/* hand over to the gravity turn once the air-relative velocity has followed the kick */
		to_inertial(s->Cbi, s->vab, vair);
		unit(vair, vair);
		if (k >= p->kick_deg * DEG && acos(clamp(dot(vair, r_hat), -1.0, 1.0)) >= k)
			st->mode = LV_GRAVITY_TURN;
		break;
	case LV_GRAVITY_TURN:
		c->throttle[0] = throttle(st, p, s, 0, 1);
		to_inertial(s->Cbi, s->vab, vair);
		unit(vair, c->dcmd);
		if (p->q_blend > 0.0 && s->qbar < p->q_blend && s->alt > 30e3) {
			/* blend towards the stage-2 command PEG predicts (stage-2 ignition mass and thrust), the angle of
			 * attack limited by aq_blend / q */
			double a2 = p->thrust2 / p->m2_ign, d2[3], w[3], cang, ang, lim, kb;
			peg_steer(st, p, s, a2, a2, dv_left(p, p->m2_ign, s->prop[1]), 0, c, d2);
			cang = clamp(dot(c->dcmd, d2), -1.0, 1.0);
			ang = acos(cang);
			if (!st->blend)
				st->t_blend = s->t;
			lim = fmin(p->aq_blend / fmax(s->qbar / 1e3, 1e-3), p->blend_rate * (s->t - st->t_blend)) * DEG;
			kb = ang < lim ? ang : lim;
			comb(1.0, d2, -cang, c->dcmd, w);
			if (norm(w) > 1e-9) {
				unit(w, w);
				comb(cos(kb), c->dcmd, sin(kb), w, d);
				memcpy(c->dcmd, d, sizeof(d));
			}
			st->blend = c->blend = 1;
			c->tgo = 0.0;
		}
		memcpy(st->hold, c->dcmd, sizeof(st->hold));
		if (s->t - st->t_release > 30.0 && s->thrust[0] < 0.05 * st->thrust1_max) {
			st->t_meco = s->t;
			st->mode = LV_STAGING;
		}
		break;
	case LV_STAGING:
		memcpy(c->dcmd, st->hold, sizeof(st->hold));
		if (s->t - st->t_meco >= p->sep_delay)
			st->sep_done = 1;
		if (s->t - st->t_meco >= p->ign_delay) {
			c->throttle[1] = 1.0;
			st->mode = LV_PEG;
			st->peg_ok = st->blend;            /* the blend's solution seeds the first iteration */
			st->a_filt = 0.0;
			st->t_a = s->t;
			st->t_upd = -1e9;
		}
		break;
	case LV_PEG:
		/* PEG plans with a filtered acceleration (0.1 s): a single frame of accelerometer data can carry a transient
		 * (an ignition step, vibration) that a one-second plan would otherwise keep */
		st->a_filt += (norm(s->fb) - st->a_filt) * fmin(1.0, (s->t - st->t_a) / 0.1);
		st->t_a = s->t;
		a = st->a_filt;
		/* "thrust OK": closed-loop guidance engages once that acceleration has settled at 95 % of the expected stage-2
		 * value (or 3 s after ignition); until then the attitude is held */
		if (!st->s2_ok && (a > 0.95 * p->thrust2 / s->mass || s->t - st->t_meco - p->ign_delay > 3.0)) {
			st->s2_ok = 1;
			st->t_s2ok = s->t;
		}
		if (st->s2_ok && a > 0.5) {
			double a_full = a / (st->thr_last[1] > 0.05 ? st->thr_last[1] : 1.0);
			peg_steer(st, p, s, a_full, a, dv_left(p, s->mass, s->prop[1]), 1, c, c->dcmd);
			memcpy(st->hold, c->dcmd, sizeof(st->hold));
		} else
			memcpy(c->dcmd, st->hold, sizeof(st->hold));
		c->peg_limited = st->peg_limited;
		c->throttle[1] = throttle(st, p, s, 1, 0);
		if (!st->fairing_done && s->alt > p->fairing_alt && s->qbar < p->fairing_qbar)
			st->fairing_done = 1;
		{
			/* cutoff: the target orbital energy reached (half a cycle ahead), or the reserve reached; the predicted
			 * time as a backstop; propellant out */
			double v2c = dot(s->v, s->v), E = 0.5 * v2c - p->mu / r, ET = 0.5 * st->vT * st->vT - p->mu / st->rT, fi[3], Ed, dtc;
			to_inertial(s->Cbi, s->fb, fi);
			Ed = dot(s->v, fi);
			dtc = 1.0 / 60.0;
			if ((st->peg_ok && c->tgo < p->peg_freeze + 5.0 && E + 0.5 * Ed * dtc >= ET)
			    || (st->peg_ok && s->prop[1] <= p->prop_reserve)
			    || (st->peg_ok && s->t >= st->t_cut + 5.0)
			    || (st->peg_ok && s->t - st->t_upd > 2.0 && s->thrust[1] < 1.0 && a < 0.5)) {
				c->throttle[1] = 0.0;
				st->t_cut2 = s->t;
				st->mode = st->use_kick ? LV_SEP2 : LV_ORBIT;
			}
		}
		break;
	case LV_SEP2:
	case LV_COAST:
	case LV_CIRC:
		/* orbit plane and local horizontal from the current state; transfer-orbit elements */
		cross(s->r, s->v, hv);
		unit(hv, hv);
		cross(hv, r_hat, h_hat);
		unit(h_hat, h_hat);
		v2 = dot(s->v, s->v);
		sma = 1.0 / (2.0 / r - v2 / p->mu);
		for (i = 0; i < 3; i++)
			ev[i] = ((v2 - p->mu / r) * s->r[i] - dot(s->r, s->v) * s->v[i]) / p->mu;
		e = norm(ev);
		if (st->mode == LV_SEP2) {
			memcpy(c->dcmd, st->hold, sizeof(st->hold));
			if (s->t - st->t_cut2 >= p->sep_delay) {
				st->sep2_done = 1;
				st->mode = LV_COAST;
			}
		} else if (st->mode == LV_COAST) {
			memcpy(c->dcmd, h_hat, sizeof(h_hat));           /* ready for the burn: along the local horizontal */
			memcpy(st->hold, h_hat, sizeof(h_hat));
			if (sma > 0.0 && e > 1e-4) {
				/* time to apogee, the circularization speed change there, its burn time */
				cE = (1.0 - r / sma) / e;
				sE = dot(s->r, s->v) / (e * sqrt(p->mu * sma));
				M = atan2(sE, cE) - e * sE;
				ra = sma * (1.0 + e);
				dv = sqrt(p->mu / ra) - sqrt(p->mu * (2.0 / ra - 1.0 / sma));
				tb = s->mass * p->ve[2] / p->kick_thrust * (1.0 - exp(-dv / p->ve[2]));
				c->tgo = (M_PI - M) / sqrt(p->mu / (sma * sma * sma)) - 0.5 * tb;    /* to ignition */
				if (c->tgo < 60.0) {                          /* pre-align on the burn direction */
					for (i = 0; i < 3; i++)
						vg[i] = sqrt(p->mu / r) * h_hat[i] - s->v[i];
					unit(vg, c->dcmd);
					memcpy(st->hold, c->dcmd, sizeof(st->hold));
				}
				if (c->tgo <= 0.0) {
					st->t_circ = s->t;
					st->mode = LV_CIRC;
				}
			}
		} else {
			/* velocity-to-be-gained steering: circular speed along the local horizontal at the current radius */
			c->throttle[2] = 1.0;
			for (i = 0; i < 3; i++)
				vg[i] = sqrt(p->mu / r) * h_hat[i] - s->v[i];
			a = s->thrust[2] / s->mass;
			c->tgo = a > 1e-3 ? norm(vg) / a : 0.0;
			if (norm(vg) > 2.0 * p->circ_tol)
				unit(vg, c->dcmd);                            /* near the end, hold: vg's direction gets noisy */
			else
				memcpy(c->dcmd, st->hold, sizeof(st->hold));
			memcpy(st->hold, c->dcmd, sizeof(st->hold));
			if ((norm(vg) < p->circ_tol || dot(vg, c->dcmd) < 0.0)
			    || (s->t - st->t_circ > 5.0 && s->thrust[2] < 0.01)) {    /* done, overshoot or propellant out */
				c->throttle[2] = 0.0;
				st->mode = LV_ORBIT;
			}
		}
		break;
	default:                                   /* LV_ORBIT */
		memcpy(c->dcmd, st->hold, sizeof(st->hold));
		break;
	}
	eng = st->mode <= LV_STAGING ? 0 : (st->mode <= LV_SEP2 ? 1 : 2);
	attitude(st, p, s, c, eng);
	c->release = st->released;
	c->sep1 = st->sep_done;
	c->fairing = st->fairing_done;
	c->sep2 = st->sep2_done;
	c->mode = st->mode;
	c->peg_A = st->A;
	c->peg_B = st->B;
}
