/* sp_alg.c -- the spaceplane's approach and landing flight software (step 11). See sp_alg.h.
 *
 * Credit: the cascade (guidance -> flight-path command -> pitch loop), the exponential flare with its one-way
 * nose-down limit, derotation, rollout and the autobrake follow the autoland project's 737 law (al_law.c), rewritten
 * for an unpowered vehicle. The approach geometry (steep outer glideslope flown at constant speed on the speedbrake,
 * a circular pre-flare, a shallow inner glideslope) is the Space Shuttle's, scaled to this vehicle's speeds.
 */
#include <math.h>
#include <string.h>
#include "sp_alg.h"

#define PI 3.14159265358979323846
#define D2R (PI / 180.0)
#define G0 9.80665
#define RHO0 1.225

static double clampd(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }

static double tab(const double *t, double alpha)
{
	double a = clampd(alpha / D2R, 0.0, 30.0) / 5.0;
	int k = (int)a;
	if (k >= SP_N_A - 1)
		k = SP_N_A - 2;
	return t[k] + (t[k + 1] - t[k]) * (a - k);
}

void SP_Sizes(int *out)
{
	out[0] = (int)sizeof(SpSensors);
	out[1] = (int)sizeof(SpCommands);
	out[2] = (int)sizeof(SpParams);
	out[3] = (int)sizeof(SpState);
}

void SP_Defaults(SpParams *p)
{
	memset(p, 0, sizeof(*p));
	p->gam_ogs = 22.0 * D2R;
	p->x_ogs = -400.0;
	p->gam_igs = 1.5 * D2R;
	p->x_igs = 300.0;
	p->r_pf = 2500.0;
	p->v_ref = 105.0;
	p->tau_flare = 2.0;
	p->hdot_td = 0.4;
	p->h_gear = 40.0;
	p->theta_max = 16.0 * D2R;
	p->phi_max = 30.0 * D2R;
	p->phi_max_low = 8.0 * D2R;
	p->h_low = 40.0;
	p->k_q = 14.0;
	p->ki_q = 60.0;
	p->k_gam = 1.5;
	p->k_h = 0.25;
	p->q_max = 12.0 * D2R;
	p->k_v = 1.5;
	p->ki_v = 0.4;
	p->sb_min = 4.0;
	p->sb_max = 30.0;
	p->sb_flare = 0.0;
	p->sb_rate = 10.0;
	p->k_y = 0.004;
	p->k_yd = 0.04;
	p->k_phi = 2.5;
	p->p_max = 40.0 * D2R;
	p->k_p = 10.0;
	p->k_r = 6.0;
	p->k_beta = 25.0;
	p->w_da = 1.0;
	p->w_dr = 1.0;
	p->w_ddf = 1.0;
	p->derot_rate = 5.0 * D2R;
	p->elev_rollout = 10.0;
	p->decel = 3.0;
	p->k_brake = 0.15;
	p->ki_brake = 0.3;
	p->k_ys = 0.02;
	p->k_yds = 0.15;
	p->k_psis = 1.0;
	p->qbar_min = 300.0;
	p->alpha0 = 2.4 * D2R;
	p->cl_alpha = 2.4;
	p->k_th = 2.5;
	p->k_wind = 1.0;
	p->k_dc = 1.0;
	p->cl_beta = -0.0079 / D2R;
	p->cn_beta = 0.0030 / D2R;
	p->k_nws = 0.5;
	p->h_decrab = 10.0;
	p->beta_max = 3.0 * D2R;
}

void SP_Init(SpState *s)
{
	memset(s, 0, sizeof(*s));
}

/* the pre-flare circle: tangent to both glideslopes */
static void geometry(SpState *s, const SpParams *p)
{
	double t1 = tan(s->g1), t2 = tan(p->gam_igs);
	double xi = (t1 * p->x_ogs - t2 * p->x_igs) / (t1 - t2), hi = t2 * (p->x_igs - xi);
	double T = p->r_pf * tan(0.5 * (s->g1 - p->gam_igs));
	double x1 = xi - T * cos(s->g1), h1 = hi + T * sin(s->g1);
	s->x_pf0 = x1;
	s->x_pf1 = xi + T * cos(p->gam_igs);
	s->xc = x1 + p->r_pf * sin(s->g1);
	s->hc = h1 + p->r_pf * cos(s->g1);
}

void SP_Profile(const SpState *s, const SpParams *p, double x, double *h, double *gam, double *dgam_dx)
{
	if (x < s->x_pf0) {
		*h = tan(s->g1) * (p->x_ogs - x);
		*gam = -s->g1;
		*dgam_dx = 0.0;
	} else if (x < s->x_pf1) {
		double dx = x - s->xc, r = sqrt(fmax(p->r_pf * p->r_pf - dx * dx, 1.0));
		*h = s->hc - r;
		*gam = atan(dx / r);
		*dgam_dx = 1.0 / (p->r_pf * cos(*gam));
	} else {
		*h = tan(p->gam_igs) * (p->x_igs - x);
		*gam = -p->gam_igs;
		*dgam_dx = 0.0;
	}
}

/* weighted least-norm allocation of two moment coefficients over three effectors, with limits: solve, clip the
 * worst violator, solve again for the rest (at most three passes). Returns 1 if it could not meet the demand. */
static int allocate(double B[2][3], const double c[2], const double w[3], const double lo[3], const double hi[3],
                    double u[3])
{
	int fixed[3] = {0, 0, 0}, pass, k, sat = 0;
	for (k = 0; k < 3; k++)
		u[k] = 0.0;
	for (pass = 0; pass < 3; pass++) {
		double r[2] = {c[0], c[1]}, M[2][2] = {{0, 0}, {0, 0}}, det, y[2];
		int worst = -1;
		double over = 0.0;
		for (k = 0; k < 3; k++)
			if (fixed[k]) {
				r[0] -= B[0][k] * u[k];
				r[1] -= B[1][k] * u[k];
			} else {
				M[0][0] += B[0][k] * B[0][k] / w[k];
				M[0][1] += B[0][k] * B[1][k] / w[k];
				M[1][1] += B[1][k] * B[1][k] / w[k];
			}
		M[1][0] = M[0][1];
		det = M[0][0] * M[1][1] - M[0][1] * M[1][0];
		if (fabs(det) < 1e-18) {
			/* one free effector or a degenerate pair: least squares on what is left */
			for (k = 0; k < 3; k++)
				if (!fixed[k]) {
					double n = B[0][k] * B[0][k] + B[1][k] * B[1][k];
					u[k] = n > 0 ? (B[0][k] * r[0] + B[1][k] * r[1]) / n : 0.0;
				}
		} else {
			y[0] = (M[1][1] * r[0] - M[0][1] * r[1]) / det;
			y[1] = (-M[1][0] * r[0] + M[0][0] * r[1]) / det;
			for (k = 0; k < 3; k++)
				if (!fixed[k])
					u[k] = (B[0][k] * y[0] + B[1][k] * y[1]) / w[k];
		}
		for (k = 0; k < 3; k++) {
			double v = u[k] > hi[k] ? u[k] - hi[k] : (u[k] < lo[k] ? lo[k] - u[k] : 0.0);
			if (!fixed[k] && v > over) {
				over = v;
				worst = k;
			}
		}
		if (worst < 0)
			break;
		u[worst] = clampd(u[worst], lo[worst], hi[worst]);
		fixed[worst] = 1;
	}
	for (k = 0; k < 3; k++)
		u[k] = clampd(u[k], lo[k], hi[k]);
	/* saturated means the demand is not met, not merely that an effector sits on a limit */
	for (k = 0; k < 2; k++) {
		double got = B[k][0] * u[0] + B[k][1] * u[1] + B[k][2] * u[2];
		if (fabs(got - c[k]) > 0.02 * fabs(c[k]) + 1e-6)
			sat = 1;
	}
	return sat;
}

static double move(double x, double target, double rate, double dt)
{
	return x + clampd(target - x, -rate * dt, rate * dt);
}

void SP_Step(SpState *s, const SpParams *p, const SpSensors *in, SpCommands *out)
{
	double dt, x = in->pos[0], y = in->pos[1], h = in->pos[2];
	double vx = in->vel[0], vy = in->vel[1], hdot = in->vel[2];
	double vg = fmax(hypot(vx, vy), 1.0), v = fmax(in->vtas, 1.0), qb = fmax(in->qbar, p->qbar_min);
	double ph = in->phi, th = in->theta, a = in->alpha;
	double pr = in->w[0], q = in->w[1], r = in->w[2];
	double gam = atan2(hdot, vg), h_mg, hr, href = 0.0, gref = 0.0, dg = 0.0, hdot_cmd = 0.0, gam_cmd = 0.0, q_cmd = 0.0;
	double de, da = 0.0, dr = 0.0, ddf = 0.0, phi_cmd = 0.0, sb_t, brake = 0.0, steer = 0.0;
	int airborne;

	if (!s->init) {
		/* the outer glideslope is designed as a path through the air (gam_ogs). Over the ground it must be steeper in a
		 * headwind (the Shuttle chose between glideslopes for the same reason): tan g1 = tan gam_ogs * Vh / (Vh - hw) */
		double vh = sqrt(fmax(in->vtas * in->vtas - in->vel[2] * in->vel[2], 1.0));
		double gs = hypot(in->vel[0], in->vel[1]);
		double hw = clampd(vh - gs, -0.3 * vh, 0.3 * vh);
		s->g1 = atan(tan(p->gam_ogs) * vh / (vh - hw));
		geometry(s, p);
		s->mode = SP_OGS;
		s->t_prev = in->t;
		s->t_mode = in->t;
		s->sb = p->sb_min;
		s->sb_i = p->sb_min;
		s->de_i = p->de0;
		s->init = 1;
	}
	dt = in->t - s->t_prev;
	if (dt <= 0.0 || dt > 0.2)
		dt = 1.0 / 60.0;
	s->t_prev = in->t;

	/* main-gear height: from the radar altimeter (or navigation) and the attitude */
	hr = in->h_radar >= 0.0 ? in->h_radar : h;
	h_mg = hr + p->xg_b * sin(th) - p->zg_b * cos(th) * cos(ph);

	/* ---------------- mode logic ---------------- */
	{
		int m = s->mode;
		if (m == SP_OGS && x >= s->x_pf0)
			m = SP_PREFLARE;
		if (m == SP_PREFLARE && x >= s->x_pf1)
			m = SP_IGS;
		if ((m == SP_OGS || m == SP_PREFLARE || m == SP_IGS) && h_mg < 15.0 &&
		    h_mg <= p->tau_flare * (-hdot - p->hdot_td))
			m = SP_FLARE;
		if (m <= SP_FLARE && in->wow_main)
			m = SP_DEROTATE;
		if (m == SP_DEROTATE && in->wow_nose)
			m = SP_ROLLOUT;
		if (m == SP_ROLLOUT && hypot(vx, vy) < 0.5)
			m = SP_STOPPED;
		if (m != s->mode) {
			s->mode = m;
			s->t_mode = in->t;
			if (m == SP_ROLLOUT)
				s->brake_i = 0.0;
			if (m == SP_FLARE)   /* start the exponential where the vehicle is: no step in the commanded sink */
				s->tau_f = clampd(h_mg / fmax(-hdot - p->hdot_td, 0.3), 1.0, 2.0 * p->tau_flare);
		}
	}
	airborne = s->mode <= SP_FLARE;

	/* ---------------- vertical guidance -> pitch-rate command ---------------- */
	if (s->mode == SP_OGS || s->mode == SP_PREFLARE || s->mode == SP_IGS || s->mode == SP_FLARE) {
		double gdot;   /* commanded rate of change of the flight-path angle [rad/s] */
		if (s->mode != SP_FLARE) {
			SP_Profile(s, p, x, &href, &gref, &dg);
			hdot_cmd = vx * tan(gref) + clampd(p->k_h * (href - h), -15.0, 15.0);   /* capture gently: <= ~8 deg of path */
			gdot = vx * dg;
		} else {
			hdot_cmd = -fmax(h_mg, 0.0) / s->tau_f - p->hdot_td;
			gdot = (-hdot / s->tau_f) / vg;
		}
		gam_cmd = atan2(hdot_cmd, vg);
		if (s->mode == SP_OGS) {
			q_cmd = gdot + p->k_gam * (gam_cmd - gam);
		} else {
			/* below the pre-flare: command the pitch attitude that gives the lift the path needs. The attitude loop is
			 * fast; the path follows through alpha. As the vehicle slows, qbar falls and the alpha asked for rises. */
			double n = cos(gam) + v * gdot / G0;
			double a_req = p->alpha0 + p->mass * G0 * n / (qb * p->sref * p->cl_alpha);
			/* pitch attitude = flight path through the AIR + alpha (in a headwind the path over the ground is steeper) */
			double ga = asin(clampd(hdot / v, -1.0, 1.0)), ga_cmd = asin(clampd(hdot_cmd / v, -1.0, 1.0));
			double th_cmd = ga_cmd + a_req + p->k_gam * (ga_cmd - ga);
			q_cmd = gdot + p->k_th * (th_cmd - th);
		}
		if (s->mode == SP_FLARE)
			q_cmd = fmax(q_cmd, -1.0 * D2R);            /* one-way flare: never pitch down quickly near the runway */
	} else if (s->mode == SP_DEROTATE) {
		q_cmd = -p->derot_rate;
	}
	if (airborne) {
		q_cmd += G0 / v * sin(ph) * tan(ph) * cos(gam);   /* extra pitch rate to hold the path in a bank */
		q_cmd = clampd(q_cmd, -p->q_max, p->q_max);
		if (th + 0.5 * q_cmd > p->theta_max)
			q_cmd = fmin(q_cmd, 2.0 * (p->theta_max - th));
	}

	/* ---------------- pitch loop: rate command, attitude hold, gains scaled by dynamic pressure ---------------- */
	if (s->mode == SP_ROLLOUT || s->mode == SP_STOPPED) {
		de = p->elev_rollout;
	} else {
		double G = p->iyy / (qb * p->sref * p->cref * tab(p->cm_de, a));   /* deg per rad/s^2 */
		double e = q_cmd - q;
		de = s->de_i + G * p->k_q * e;
		if (fabs(de) < 30.0)
			s->de_i = clampd(s->de_i + G * p->ki_q * e * dt, -30.0, 30.0);
		de = clampd(de, -30.0, 30.0);
	}

	/* ---------------- speedbrake ---------------- */
	{
		double veas = sqrt(2.0 * in->qbar / RHO0);
		out->v_eas = veas;
		if (s->mode == SP_OGS) {
			/* wind additive: a headwind costs ground covered and steepens the path through the air, and the flare
			 * bleeds speed for longer; fly faster by the headwind (airspeed minus ground speed) */
			double hw = fmax(sqrt(fmax(in->vtas * in->vtas - hdot * hdot, 0.0)) - vg, 0.0);   /* horizontal airspeed - ground speed */
			double e = veas - (p->v_ref + p->k_wind * hw);
			sb_t = s->sb_i + p->k_v * e;
			if (sb_t > p->sb_min && sb_t < p->sb_max)
				s->sb_i = clampd(s->sb_i + p->ki_v * e * dt, p->sb_min, p->sb_max);
			sb_t = clampd(sb_t, p->sb_min, p->sb_max);
		} else if (airborne) {
			sb_t = p->sb_flare;
		} else {
			sb_t = p->sb_max;
		}
		s->sb = move(s->sb, sb_t, p->sb_rate, dt);
	}

	/* ---------------- lateral: guidance, roll and yaw laws, allocation ---------------- */
	{
		double rdot, pdot = 0.0, B[2][3], c[2], w[3] = {p->w_da, p->w_dr, p->w_ddf}, lo[3], hi[3], u[3];
		double kq = 1.0 / (qb * p->sref * p->bref);
		if (s->mode == SP_DEROTATE) {
			/* main gear down, nose still up (or bounced): wings level, keep the nose on the runway heading with the
			 * rudder; the ground law (nose-wheel steering) waits for the nose wheel */
			pdot = p->k_p * (clampd(p->k_phi * (0.0 - ph), -p->p_max, p->p_max) - pr);
			/* the wing still carries most of the weight, so the tyres hold little side force: steer for the centreline
			 * with the rudder now, as in the rollout, not just hold the heading */
			rdot = p->k_r * (clampd(-(p->k_ys * y + p->k_yds * vy) - p->k_psis * in->psi, -0.1, 0.1) - r);
		} else if (airborne) {
			double lim = (h < p->h_low || s->mode == SP_FLARE) ? p->phi_max_low : p->phi_max;
			if (s->mode == SP_FLARE)   /* nearly wings level at the touchdown: 2 deg + 1 deg per metre of gear height */
				lim = fmin(lim, 2.0 * D2R + D2R * fmax(h_mg, 0.0));
			double pc;
			phi_cmd = clampd(-(p->k_y * y + p->k_yd * vy), -lim, lim);
			pc = clampd(p->k_phi * (phi_cmd - ph), -p->p_max, p->p_max);
			pdot = p->k_p * (pc - pr);
			if (s->mode == SP_FLARE && h_mg < p->h_decrab)
				/* decrab: in a crosswind the vehicle has been flying crabbed into the wind. Before the wheels touch, yaw
				 * the nose onto the runway heading with the rudder and let the sideslip build; the track loop above
				 * banks a little into the wind to stop the drift (a wing-low landing) */
				/* partial decrab: stop where the sideslip reaches beta_max (cancelling it would eat the roll authority) */
				rdot = p->k_r * (-p->k_dc * in->psi + p->k_dc * 3.0 * (in->beta - clampd(in->beta, -p->beta_max, p->beta_max)) - r);
			else
				rdot = p->k_r * (G0 * sin(ph) * cos(th) / v - r) + p->k_beta * in->beta;
		} else {
			/* on the runway: wings level, yaw toward the centreline (rudder while it works, nose wheel always) */
			double rc = clampd(-(p->k_ys * y + p->k_yds * vy) - p->k_psis * in->psi, -0.1, 0.1);   /* <= ~6 deg/s */
			double wb = 0.82;                      /* wheelbase [m] */
			pdot = p->k_p * (p->k_phi * (0.0 - ph) - pr);
			rdot = p->k_r * (rc - r);
			/* kinematic steer angle for the yaw rate, plus a gain: tyre slip and the crosswind's side force need more */
			{
				/* the main wheels are only 0.6 m apart under a CG 0.4 m up: the vehicle tips over near 0.7 g sideways.
				 * Steer no harder than ~0.15 g of turn (at speed the rudder does the work) */
				double dmax = fmin(atan(0.15 * G0 * wb / (vg * vg)), 10.0 * D2R);
				double d = clampd(atan(rc * wb / vg) + p->k_nws * rc, -dmax, dmax);
				steer = s->mode == SP_STOPPED ? 0.0 : d / (10.0 * D2R);
			}
		}
		c[0] = p->ixx * pdot * kq;
		c[1] = p->izz * rdot * kq;
		if (airborne || s->mode == SP_DEROTATE) {
			/* the airframe makes its own moments from sideslip (rolling away from it, yawing into it); in a crosswind
			 * decrab or a sideslipping landing these are large, so cancel them rather than leave it to the loops */
			c[0] -= p->cl_beta * in->beta;
			c[1] -= p->cn_beta * in->beta;
		}
		if (!airborne) {
			/* on the runway the aerodynamic surfaces fade out with the dynamic pressure */
			double fade = clampd((in->qbar - p->qbar_min) / 1000.0, 0.0, 1.0);
			c[0] *= fade;
			c[1] *= fade;
		}
		B[0][0] = tab(p->cl_da, a); B[0][1] = tab(p->cl_dr, a); B[0][2] = tab(p->cl_ddf, a);
		B[1][0] = tab(p->cn_da, a); B[1][1] = tab(p->cn_dr, a); B[1][2] = tab(p->cn_ddf, a);
		hi[0] = fmax(30.0 - fabs(de), 0.0); lo[0] = -hi[0];
		hi[1] = 30.0; lo[1] = -30.0;
		hi[2] = 2.0 * fmin(s->sb, 30.0 - s->sb); lo[2] = -hi[2];
		/* roll has priority: if the demand cannot be met, give up yaw first (halving it), never roll */
		{
			double cy = c[1];
			int k;
			for (k = 0; k < 4; k++) {
				out->alloc_sat = allocate(B, c, w, lo, hi, u);
				if (!out->alloc_sat)
					break;
				c[1] = cy * (k < 2 ? 0.5 / (k + 1) : 0.0);
			}
		}
		da = u[0];
		dr = u[1];
		ddf = u[2];
	}

	/* ---------------- ground: autobrake ---------------- */
	if (s->mode == SP_ROLLOUT) {
		double decel = s->vg_prev > 0.0 ? (s->vg_prev - vg) / dt : 0.0;
		if (in->t - s->t_mode > 1.0) {
			double e = p->decel - decel;
			s->brake_i = clampd(s->brake_i + p->ki_brake * e * dt, 0.0, 1.0);
			brake = clampd(s->brake_i + p->k_brake * e, 0.0, 1.0);
		}
	} else if (s->mode == SP_STOPPED) {
		brake = 1.0;
	}
	s->vg_prev = vg;
	if (h < p->h_gear || !airborne || s->mode == SP_FLARE)
		s->gear = 1.0;

	/* ---------------- outputs ---------------- */
	memset(out->surf, 0, sizeof(out->surf));
	out->surf[0] = clampd(de + da, -30.0, 30.0);
	out->surf[1] = clampd(de - da, -30.0, 30.0);
	out->surf[2] = clampd(-s->sb + 0.5 * ddf, -30.0, 0.0);
	out->surf[3] = clampd(-s->sb - 0.5 * ddf, -30.0, 0.0);
	out->surf[4] = clampd(s->sb + 0.5 * ddf, 0.0, 30.0);
	out->surf[5] = clampd(s->sb - 0.5 * ddf, 0.0, 30.0);
	out->surf[6] = clampd(dr, -30.0, 30.0);
	out->gear = s->gear;
	out->brake = brake;
	out->steer = steer;
	out->mode = s->mode;
	out->h_ref = href;
	out->hdot_cmd = hdot_cmd;
	out->gam_cmd = gam_cmd;
	out->gam = gam;
	out->q_cmd = q_cmd;
	out->phi_cmd = phi_cmd;
	out->de = de;
	out->da = da;
	out->dr = dr;
	out->ddf = ddf;
	out->sb = s->sb;
	out->h_mg = h_mg;
}
