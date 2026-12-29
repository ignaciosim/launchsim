/* sp_alg.c -- the spaceplane's flight software from Mach 2.5 to the stop: TAEM (step 12), approach and landing
 * (step 11). See sp_alg.h.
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

static const double MACH_GRID[SP_N_M] = {0.6, 0.9, 1.2, 1.5, 2.0, 2.5, 3.0};

static double wrap(double a) { return atan2(sin(a), cos(a)); }

/* bilinear lookup in an onboard [Mach][alpha] table, clamped at the edges */
static double tab(const double t[SP_N_M][SP_N_A], double alpha, double mach)
{
	double a = clampd(alpha / D2R, 0.0, 30.0) / 5.0, fm, r0, r1;
	int k = (int)a, j = 0;
	if (k >= SP_N_A - 1)
		k = SP_N_A - 2;
	mach = clampd(mach, MACH_GRID[0], MACH_GRID[SP_N_M - 1]);
	while (j < SP_N_M - 2 && mach > MACH_GRID[j + 1])
		j++;
	fm = (mach - MACH_GRID[j]) / (MACH_GRID[j + 1] - MACH_GRID[j]);
	r0 = t[j][k] + (t[j][k + 1] - t[j][k]) * (a - k);
	r1 = t[j + 1][k] + (t[j + 1][k + 1] - t[j + 1][k]) * (a - k);
	return r0 + (r1 - r0) * fm;
}

static double tab1m(const double *t, double mach)
{
	int j = 0;
	mach = clampd(mach, MACH_GRID[0], MACH_GRID[SP_N_M - 1]);
	while (j < SP_N_M - 2 && mach > MACH_GRID[j + 1])
		j++;
	return t[j] + (t[j + 1] - t[j]) * (mach - MACH_GRID[j]) / (MACH_GRID[j + 1] - MACH_GRID[j]);
}

/* the angle of attack that gives a lift coefficient, from the onboard lift table (monotonic over 0..30 deg) */
static double alpha_for_cl(const SpParams *p, double cl, double mach)
{
	double lo = 0.0, hi = 30.0 * D2R;
	int i;
	if (cl <= tab(p->c_lift, lo, mach))
		return lo;
	if (cl >= tab(p->c_lift, hi, mach))
		return hi;
	for (i = 0; i < 30; i++) {
		double m = 0.5 * (lo + hi);
		if (tab(p->c_lift, m, mach) < cl)
			lo = m;
		else
			hi = m;
	}
	return 0.5 * (lo + hi);
}

/* the reference profile (I-loads) at a range to go: altitude, its slope dh/dR, energy height; linear beyond the ends */
static void ref_at(const SpParams *p, double R, double *h, double *dhdr, double *e)
{
	int k = 0;
	double f;
	while (k < SP_N_REF - 2 && R > p->ref_r[k + 1])
		k++;
	f = (R - p->ref_r[k]) / (p->ref_r[k + 1] - p->ref_r[k]);
	*dhdr = (p->ref_h[k + 1] - p->ref_h[k]) / (p->ref_r[k + 1] - p->ref_r[k]);
	/* the slope is blended towards the neighbouring segments' so that the sink-rate command has no steps at the
	 * table's breakpoints (each step would kick the angle of attack) */
	{
		double fc = clampd(f, 0.0, 1.0);
		if (fc < 0.5 && k > 0) {
			double s0 = (p->ref_h[k] - p->ref_h[k - 1]) / (p->ref_r[k] - p->ref_r[k - 1]);
			*dhdr = s0 + (*dhdr - s0) * (0.5 + fc);
		} else if (fc >= 0.5 && k < SP_N_REF - 2) {
			double s2 = (p->ref_h[k + 2] - p->ref_h[k + 1]) / (p->ref_r[k + 2] - p->ref_r[k + 1]);
			*dhdr = *dhdr + (s2 - *dhdr) * (fc - 0.5);
		}
	}
	*h = p->ref_h[k] + f * (p->ref_h[k + 1] - p->ref_h[k]);
	*e = p->ref_e[k] + f * (p->ref_e[k + 1] - p->ref_e[k]);
}

/* HAC geometry for a side: the tangent point from (x, y), and the range to go along tangent + arc + final leg.
 * Runway frame x along the runway, y right; course chi = atan2(vy, vx); side +1 = centre right of the centreline,
 * flown as a right turn (chi increasing), exiting at (x_hx, 0) on course 0. */
static double hac_range(const SpParams *p, double side, double x, double y, double *tx, double *ty, double *arc)
{
	double cx = p->x_hx, cy = side * p->r_hac, dx = x - cx, dy = y - cy, d = hypot(dx, dy), R = p->r_hac;
	double b = atan2(dy, dx), a, best = 1e30, l = 0.0;
	int k;
	*tx = x;
	*ty = y;
	*arc = 0.0;
	if (d <= R * 1.0001) {            /* inside the circle: treat as on it */
		double chi = b + side * 0.5 * PI;
		*arc = fmod(fmod(-side * chi, 2 * PI) + 2 * PI, 2 * PI);
		return R * *arc - p->x_hx;
	}
	a = acos(R / d);
	for (k = -1; k <= 1; k += 2) {
		double px = cx + R * cos(b + k * a), py = cy + R * sin(b + k * a);
		double chi = atan2(py - y, px - x);                  /* course from the vehicle to that point */
		double chi_c = atan2(py - cy, px - cx) + side * 0.5 * PI;   /* course of the circle there, in the turn sense */
		if (fabs(wrap(chi - chi_c)) < 0.1) {
			double ar = fmod(fmod(-side * chi, 2 * PI) + 2 * PI, 2 * PI);
			double len = hypot(px - x, py - y) + R * ar - p->x_hx;
			if (len < best) {
				best = len;
				*tx = px;
				*ty = py;
				*arc = ar;
				l = len;
			}
		}
	}
	return l;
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
	p->k_nws = 0.5;
	p->h_decrab = 10.0;
	p->beta_max = 3.0 * D2R;
	/* TAEM */
	p->taem = 0.0;
	p->r_hac = 4000.0;
	p->x_hx = -9000.0;
	p->hac_side = 0.0;
	p->phi_taem = 45.0 * D2R;
	p->k_chi = 1.5;
	p->k_rad = 0.0004;
	p->k_radd = 0.012;
	p->k_hh = 0.08;
	p->hdot_lim = 40.0;
	p->k_gt = 0.8;
	p->n_max = 2.5;
	p->k_al = 2.0;
	p->alpha_hi = 22.0 * D2R;
	p->alpha_lo_sub = 3.0 * D2R;
	p->alpha_lo_sup = 14.0 * D2R;
	p->qbar_lo = 3000.0;
	p->qbar_hi = 10000.0;
	p->k_qb = 0.01;
	p->m_trim = 1.3;
	p->de_trim = 0.0;
	p->k_sbt = 0.3;
	p->sb_nom = 15.0;
	p->k_sbe = 0.02;
	p->de_sturn = 1500.0;
	p->de_sturn_off = 400.0;
	p->phi_sturn = 35.0 * D2R;
	p->de_low = 2500.0;
	p->t_lead_hac = 2.0;
	p->k_rg = 3.0;
	p->p_taem = 10.0 * D2R;
	p->g_max = 3.0;
	p->tau_wind = 10.0;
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
	double M = in->mach, chi = atan2(vy, vx), rtg = 0.0, e_ref = 0.0, e_err = 0.0, alpha_cmd = 0.0, n_cmd = 0.0, arc = 0.0;
	double s_thr = 1e30, s_off = 0.0;
	int airborne, taem;

	if (!s->init) {
		s->mode = p->taem > 0.5 ? SP_ACQ : SP_OGS;
		s->t_prev = in->t;
		s->t_mode = in->t;
		s->sb = p->taem > 0.5 ? p->sb0 : p->sb_min;
		s->sb_i = s->sb;
		s->de_i = p->de0;
		if (s->mode == SP_ACQ) {
			/* choose the side of the HAC: the one whose range to go best matches the energy on board */
			double tx, ty, arc0, e = h + in->vtas * in->vtas / (2.0 * G0), r_e;
			int k = 0;
			while (k < SP_N_REF - 2 && e > p->ref_e[k + 1])
				k++;
			r_e = p->ref_r[k] + (e - p->ref_e[k]) / (p->ref_e[k + 1] - p->ref_e[k]) * (p->ref_r[k + 1] - p->ref_r[k]);
			if (p->hac_side != 0.0)
				s->side = p->hac_side > 0 ? 1.0 : -1.0;
			else
				s->side = fabs(hac_range(p, 1.0, x, y, &tx, &ty, &arc0) - r_e) <= fabs(hac_range(p, -1.0, x, y, &tx, &ty, &arc0) - r_e)
				        ? 1.0 : -1.0;
		}
		s->init = 1;
	}
	dt = in->t - s->t_prev;
	if (dt <= 0.0 || dt > 0.2)
		dt = 1.0 / 60.0;
	s->t_prev = in->t;

	/* main-gear height: from the radar altimeter (or navigation) and the attitude */
	hr = in->h_radar >= 0.0 ? in->h_radar : h;
	h_mg = hr + p->xg_b * sin(th) - p->zg_b * cos(th) * cos(ph);

	/* ---------------- TAEM: range to go and energy against the reference ---------------- */
	if (s->mode < SP_OGS) {
		/* The reference was computed in still air; what the energy buys is range through the AIR. Estimate the wind
		 * (ground velocity minus air velocity) and stretch each leg by airspeed / ground speed along it: the leg to the
		 * HAC by the wind along it, the final leg by the wind along the runway (the turn roughly averages out). */
		double hh, dh, vh = sqrt(fmax(v * v - hdot * hdot, 1.0)), tan_len, fac_t = 1.0, fac_f, ux, uy;
		/* air velocity: body axes from alpha and beta, rotated into the runway frame by the attitude (in a steep bank at
		 * high alpha the velocity is far from the nose's heading) */
		double ca = cos(a), sa = sin(a), cb = cos(in->beta), sbt = sin(in->beta);
		double ub = v * ca * cb, vb = v * sbt, wb = v * sa * cb;
		double cf = cos(ph), sf = sin(ph), ct = cos(th), st = sin(th), cp = cos(in->psi), sp = sin(in->psi);
		double ax = ct * cp * ub + (sf * st * cp - cf * sp) * vb + (cf * st * cp + sf * sp) * wb;
		double ay = ct * sp * ub + (sf * st * sp + cf * cp) * vb + (cf * st * sp - sf * cp) * wb;
		double wx = vx - ax, wy = vy - ay, kf = clampd(dt / p->tau_wind, 0.0, 1.0);
		if (in->t - s->t_mode < 1e-9 && s->mode == SP_ACQ && s->wind[0] == 0.0 && s->wind[1] == 0.0) {
			s->wind[0] = wx;
			s->wind[1] = wy;
		}
		s->wind[0] += kf * (wx - s->wind[0]);
		s->wind[1] += kf * (wy - s->wind[1]);
		fac_f = clampd(vh / (vh + s->wind[0]), 0.7, 1.6);    /* headwind along the runway = -wind x */
		if (s->mode == SP_HAC) {
			double dx = x - p->x_hx, dy = y - s->side * p->r_hac;
			double chi_c = atan2(dy, dx) + s->side * 0.5 * PI;
			arc = fmod(fmod(-s->side * chi_c, 2 * PI) + 2 * PI, 2 * PI);
			tan_len = 0.0;
		} else {
			double r0 = hac_range(p, s->side, x, y, &s->tx, &s->ty, &arc);
			tan_len = fmax(r0 - p->r_hac * arc + p->x_hx, 0.0);
			if (tan_len > 1.0) {
				ux = (s->tx - x) / tan_len;
				uy = (s->ty - y) / tan_len;
				fac_t = clampd(vh / (vh - (-(s->wind[0] * ux + s->wind[1] * uy))), 0.7, 1.6);
			}
		}
		rtg = tan_len * fac_t + p->r_hac * arc - p->x_hx * fac_f;   /* range to go through the air [m] */
		ref_at(p, rtg, &hh, &dh, &e_ref);
		/* the outer glideslope will want v_ref plus the headwind (k_wind): ask for that energy too */
		{
			double dv = p->k_wind * fmax(-s->wind[0], 0.0);
			e_ref += ((p->v_ref + dv) * (p->v_ref + dv) - p->v_ref * p->v_ref) / (2.0 * G0) * 1.4;   /* TAS^2/EAS^2 ~1.4 at ~3.5 km */
		}
		e_err = h + v * v / (2.0 * G0) - e_ref;
		/* thresholds grow with the range to go: far out there is time to correct by the altitude profile alone (the
		 * Shuttle's S-turn and low-energy limits widened with range too) */
		{
			double scale = fmax(1.0, rtg / 40000.0);
			s_thr = p->de_sturn * scale;
			s_off = p->de_sturn_off * scale;
			if (e_err < -p->de_low * scale)
				s->low_e = 1;
			else if (e_err > -0.5 * p->de_low * scale)
				s->low_e = 0;
		}
	}

	/* ---------------- mode logic ---------------- */
	{
		int m = s->mode;
		if (m == SP_ACQ && e_err > s_thr && rtg > 2.0 * (p->r_hac * 2.0 * PI - p->x_hx)) {
			m = SP_STURN;              /* too much energy for the range left: turn away from the HAC to lengthen the path */
			s->sturn_dir = -s->side;
		}
		if (m == SP_STURN && e_err < s_off)
			m = SP_ACQ;
		if ((m == SP_ACQ || m == SP_STURN) && hypot(s->tx - x, s->ty - y) < vg * p->t_lead_hac)
			m = SP_HAC;
		/* already on the circle and turning its way (e.g. after an S-turn ends close in): the steering to a tangent
		 * point that moves ahead as the vehicle turns would otherwise chase it round the circle without capturing */
		if (m == SP_ACQ || m == SP_STURN) {
			double dx = x - p->x_hx, dy = y - s->side * p->r_hac;
			double chi_c = atan2(dy, dx) + s->side * 0.5 * PI;
			if (fabs(hypot(dx, dy) - p->r_hac) < 0.15 * p->r_hac && fabs(wrap(chi - chi_c)) < 0.5)
				m = SP_HAC;
		}
		if (m == SP_HAC && s->mode == SP_HAC && (arc < 0.03 || (arc > 2.0 * PI - 0.3 && in->t - s->t_mode > 5.0)))
			m = SP_OGS;                /* lined up: the approach and landing take over */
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
	if (s->mode >= SP_OGS && !s->ogs_ready) {
		/* the outer glideslope is designed as a path through the air (gam_ogs). Over the ground it must be steeper in a
		 * headwind (the Shuttle chose between glideslopes for the same reason): tan g1 = tan gam_ogs * Vh / (Vh - hw) */
		double vh = sqrt(fmax(in->vtas * in->vtas - in->vel[2] * in->vel[2], 1.0));
		double gs = hypot(in->vel[0], in->vel[1]);
		double hw = clampd(vh - gs, -0.3 * vh, 0.3 * vh);
		s->g1 = atan(tan(p->gam_ogs) * vh / (vh - hw));
		geometry(s, p);
		s->sb_i = clampd(s->sb, p->sb_min, p->sb_max);
		s->ogs_ready = 1;
	}
	airborne = s->mode <= SP_FLARE;
	taem = s->mode < SP_OGS;

	/* ---------------- vertical guidance -> pitch-rate command ---------------- */
	if (taem) {
		/* follow the reference altitude for the range to go; the lift the path needs gives the angle of attack */
		double dhdr, ee, ga, ga_cmd, gdot, n, cl, a_lo, f;
		ref_at(p, rtg, &href, &dhdr, &ee);
		hdot_cmd = -vg * dhdr + clampd(p->k_hh * (href - h), -p->hdot_lim, p->hdot_lim);
		if (in->qbar > p->qbar_hi)          /* too fast for the structure or the heating: climb a little */
			hdot_cmd += p->k_qb * (in->qbar - p->qbar_hi);
		if (in->qbar < p->qbar_lo)          /* too slow for control authority: dive a little */
			hdot_cmd -= p->k_qb * (p->qbar_lo - in->qbar);
		ga = asin(clampd(hdot / v, -1.0, 1.0));
		ga_cmd = asin(clampd(hdot_cmd / v, -0.9, 0.9));
		gam_cmd = ga_cmd;
		gdot = p->k_gt * (ga_cmd - ga);
		n = clampd((cos(ga) + v * gdot / G0) / fmax(cos(ph), 0.3), 0.0, p->n_max);
		cl = n * p->mass * G0 / (qb * p->sref);
		alpha_cmd = s->low_e ? tab1m(p->alpha_mld, M) : alpha_for_cl(p, cl, M);
		/* above Mach ~2 the vehicle is directionally stable only at high alpha (13.5): a floor that rises with Mach */
		f = clampd((M - 1.2) / (2.5 - 1.2), 0.0, 1.0);
		a_lo = p->alpha_lo_sub + (p->alpha_lo_sup - p->alpha_lo_sub) * f;
		alpha_cmd = clampd(alpha_cmd, a_lo, p->alpha_hi);
		n_cmd = qb * p->sref * tab(p->c_lift, alpha_cmd, M) / (p->mass * G0);
		/* pitch rate that turns the path at the commanded lift, plus the alpha error */
		q_cmd = G0 / v * (n_cmd - cos(ga) * cos(ph)) + p->k_al * (alpha_cmd - a);
		q_cmd = clampd(q_cmd, -p->q_max, p->q_max);
	} else if (s->mode == SP_OGS || s->mode == SP_PREFLARE || s->mode == SP_IGS || s->mode == SP_FLARE) {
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
	if (airborne && !taem) {
		q_cmd += G0 / v * sin(ph) * tan(ph) * cos(gam);   /* extra pitch rate to hold the path in a bank */
		q_cmd = clampd(q_cmd, -p->q_max, p->q_max);
		if (th + 0.5 * q_cmd > p->theta_max)
			q_cmd = fmin(q_cmd, 2.0 * (p->theta_max - th));
	}

	/* ---------------- pitch loop: rate command, attitude hold, gains scaled by dynamic pressure ---------------- */
	if (s->mode == SP_ROLLOUT || s->mode == SP_STOPPED) {
		de = p->elev_rollout;
	} else {
		double G = fmax(p->iyy / (qb * p->sref * p->cref * tab(p->cm_de, a, M)), -p->g_max);   /* deg per rad/s^2 (< 0) */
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
		if (taem && M > p->m_trim) {
			/* supersonic: the body flaps trim pitch (13.5): open them while the elevons sit trailing-edge down, close them
			 * while they sit up, so the elevons keep their range for roll */
			sb_t = clampd(s->sb + p->k_sbt * (s->de_i - p->de_trim) * dt, 0.0, 25.0);   /* integrating: k_sbt deg/s per deg */
		} else if (taem) {
			/* subsonic: the speedbrake is the energy control */
			sb_t = s->low_e ? 0.0 : clampd(p->sb_nom + p->k_sbe * e_err, 0.0, p->sb_max);
		} else if (s->mode == SP_OGS) {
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
			rdot = p->k_rg * (clampd(-(p->k_ys * y + p->k_yds * vy) - p->k_psis * in->psi, -0.1, 0.1) - r);
		} else if (taem) {
			double pc, rc;
			if (s->mode == SP_HAC) {
				/* around the circle: the bank for the radius at this ground speed, plus radial error and rate */
				double dx = x - p->x_hx, dy = y - s->side * p->r_hac, d = fmax(hypot(dx, dy), 1.0);
				double rr = (dx * vx + dy * vy) / d;
				phi_cmd = s->side * (atan(vg * vg / (G0 * p->r_hac)) + p->k_rad * (d - p->r_hac) + p->k_radd * rr);
			} else {
				double chi_t = atan2(s->ty - y, s->tx - x);
				if (s->mode == SP_STURN)   /* fly 80 deg off the direct course, away from the HAC turn */
					chi_t += s->sturn_dir * 80.0 * D2R;
				phi_cmd = p->k_chi * wrap(chi_t - chi);
			}
			phi_cmd = clampd(phi_cmd, -p->phi_taem, p->phi_taem);
			pc = clampd(p->k_phi * (phi_cmd - ph), -p->p_taem, p->p_taem);
			pdot = p->k_p * (pc - pr);
			/* coordinated: the turn rate of the bank, and roll about the velocity vector, not the body axis (at 15-20 deg
			 * of alpha a body-axis roll turns angle of attack into sideslip) */
			rc = G0 * sin(ph) * cos(th) / v + pr * tan(a);
			rdot = p->k_r * (rc - r) + p->k_beta * in->beta;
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
			rdot = p->k_rg * (rc - r);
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
			c[0] -= tab(p->cl_b, a, M) * in->beta;
			/* the yawing part only in the air: on the main wheels the tyres hold the weathervane moment, and cancelling
			 * it as well sets the rudder against the tyres (a ground loop after a bounce) */
			if (airborne)
				c[1] -= tab(p->cn_b, a, M) * in->beta;
		}
		if (!airborne) {
			/* on the runway the aerodynamic surfaces fade out with the dynamic pressure */
			double fade = clampd((in->qbar - p->qbar_min) / 1000.0, 0.0, 1.0);
			c[0] *= fade;
			c[1] *= fade;
		}
		B[0][0] = tab(p->cl_da, a, M); B[0][1] = tab(p->cl_dr, a, M); B[0][2] = tab(p->cl_ddf, a, M);
		B[1][0] = tab(p->cn_da, a, M); B[1][1] = tab(p->cn_dr, a, M); B[1][2] = tab(p->cn_ddf, a, M);
		hi[0] = fmax(30.0 - fabs(de), 0.0); lo[0] = -hi[0];
		hi[1] = 30.0; lo[1] = -30.0;
		hi[2] = 2.0 * fmin(s->sb, 30.0 - s->sb); lo[2] = -hi[2];
		/* if the demand cannot be met, something must give. Near the ground roll has priority (bank keeps the vehicle
		 * over the runway): give up yaw first. In TAEM yaw has priority: at high alpha an unmet yaw demand becomes
		 * sideslip, and the dihedral effect turns sideslip into a roll larger than anything the surfaces can make */
		{
			int k, give = taem ? 0 : 1;
			double c0 = c[give];
			for (k = 0; k < 4; k++) {
				out->alloc_sat = allocate(B, c, w, lo, hi, u);
				if (!out->alloc_sat)
					break;
				c[give] = c0 * (k < 2 ? 0.5 / (k + 1) : 0.0);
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
	out->rtg = rtg;
	out->e_ref = e_ref;
	out->e_err = e_err;
	out->alpha_cmd = alpha_cmd;
	out->n_cmd = n_cmd;
	out->side = s->side;
}
