/* wr_alg.c -- the waverider's flight software from Mach 2.5 to the stop: TAEM (step 21), approach and landing
 * (step 20). See wr_alg.h.
 *
 * TAEM follows the HL-20's (sp_alg.c, chapter 15) and shares its geometry (taem_geo.c). The guidance (outer glideslope, pre-flare, inner glideslope, flare, derotation, rollout, autobrake) has the HL-20's
 * structure (sp_alg.c, chapter 15), retuned for this vehicle. The control laws are the waverider's own.
 */
#include <math.h>
#include <string.h>
#include "wr_alg.h"
#include "taem_geo.h"

#define PI 3.14159265358979323846
#define D2R (PI / 180.0)
#define G0 9.80665
#define RHO0 1.225
#define SURF_MAX 30.0      /* elevon and rudder travel [deg] */

static double clampd(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }

static const double MACH_GRID[WR_N_M] = {0.2, 0.4, 0.6, 0.8, 0.95, 1.1, 1.5, 2.0, 2.5, 3.0};

static double wrap(double a) { return atan2(sin(a), cos(a)); }
#define A0_DEG (-4.0)
#define DA_DEG 2.0

/* bilinear lookup in an onboard [Mach][alpha] table, clamped at the edges */
static double tab(const double t[WR_N_M][WR_N_A], double alpha, double mach)
{
	double fa = clampd((alpha / D2R - A0_DEG) / DA_DEG, 0.0, WR_N_A - 1.000001), fm;
	int ia = (int)fa, im = 0;
	double wa = fa - ia, wm, lo, hi;
	mach = clampd(mach, MACH_GRID[0], MACH_GRID[WR_N_M - 1]);
	while (im < WR_N_M - 2 && mach > MACH_GRID[im + 1])
		im++;
	fm = (mach - MACH_GRID[im]) / (MACH_GRID[im + 1] - MACH_GRID[im]);
	wm = clampd(fm, 0.0, 1.0);
	lo = t[im][ia] + wa * (t[im][ia + 1] - t[im][ia]);
	hi = t[im + 1][ia] + wa * (t[im + 1][ia + 1] - t[im + 1][ia]);
	return lo + wm * (hi - lo);
}

void WR_Sizes(int *out)
{
	out[0] = (int)sizeof(WrSensors);
	out[1] = (int)sizeof(WrCommands);
	out[2] = (int)sizeof(WrParams);
	out[3] = (int)sizeof(WrState);
}

void WR_Defaults(WrParams *p)
{
	memset(p, 0, sizeof(*p));
	/* approach (chapter 24.4): an 18 deg outer glideslope at 110 m/s equivalent, on the speedbrake */
	p->gam_ogs = 18.0 * D2R;
	p->x_ogs = -500.0;
	p->gam_igs = 4.5 * D2R;
	p->x_igs = 350.0;
	p->r_pf = 2000.0;
	p->tau_qc = 0.0;
	p->v_ref = 110.0;
	p->k_wind = 1.0;
	p->tau_flare = 2.2;
	p->hdot_td = 0.5;
	p->h_gear = 40.0;
	p->theta_max = 12.5 * D2R;          /* the tail touches the runway at 14.7 deg */
	p->phi_max = 30.0 * D2R;
	p->phi_max_low = 8.0 * D2R;
	p->h_low = 40.0;
	p->alpha_max = 16.0 * D2R;
	p->alpha0 = -1.0 * D2R;
	p->cl_alpha = 2.6;
	/* pitch (chapter 24.2) */
	p->sas = 1.0;
	p->ma_des = -25.0;                  /* a 5 rad/s "spring" in angle of attack (chapter 24.2) */
	p->k_q = 16.0;
	p->ki_q = 16.0;
	p->k_gam = 1.5;
	p->k_h = 0.25;
	p->k_th = 2.5;
	p->q_max = 12.0 * D2R;
	p->mde_min = 0.20;                  /* the floor on the elevon effectiveness the gains are scaled by (chapter 25): at
	                                       Mach 2.8 the elevons have a third of their Mach-2 power, the scaled gains asked
	                                       for more rate than the 60 deg/s actuators have and the vehicle departed in a
	                                       pitch limit cycle. Where they are this weak the loop accepts less bandwidth
	                                       (the airframe is nearly neutral there) (0.15 until step 23: the fold-free
	                                       vehicle's elevons are weaker at Mach 2.5, and the -0.005 pitching-moment case
	                                       departed there) */
	/* trim */
	p->bf0 = 0.0;
	p->bf_min = -20.0;
	p->bf_max = 30.0;
	p->k_bf = 0.3;
	p->de_trim = 2.0;
	p->bf_rate = 3.0;
	/* speed */
	p->k_v = 1.5;
	p->ki_v = 0.4;
	p->sb_min = 0.0;
	p->sb_max = 28.0;
	p->sb_flare = 20.0;                 /* the start of the speed profile's integrator */
	p->v_td = 64.0;
	p->a_dec = 2.0;
	p->x_td = 250.0;
	p->sb_rate = 10.0;
	/* lateral (chapter 24.3) */
	p->k_y = 0.016;                    /* track loop: y'' = g phi, so omega = sqrt(g k_y) = 0.4 rad/s */
	p->k_yd = 0.08;                    /* damping g k_yd / (2 omega) = 1 */
	p->k_phi = 2.5;
	p->p_max = 40.0 * D2R;
	p->k_p = 10.0;
	p->k_r = 5.0;
	p->k_beta = 25.0;
	p->w_da = 1.0;
	p->w_dr = 1.0;
	p->k_dc = 1.0;
	p->h_decrab = 10.0;
	p->beta_max = 3.0 * D2R;
	/* ground */
	p->derot_rate = 4.0 * D2R;
	p->elev_rollout = 10.0;
	p->decel = 3.0;
	p->k_brake = 0.15;
	p->ki_brake = 0.3;
	p->k_ys = 0.02;
	p->k_yds = 0.15;
	p->k_psis = 1.0;
	p->k_rg = 3.0;
	p->k_nws = 0.5;
	p->qbar_min = 300.0;
	p->tau_rdot = 0.03;
	/* TAEM (chapter 25) */
	p->taem = 0.0;
	p->r_hac = 4000.0;
	p->x_hx = -10000.0;                /* the HAC exit: the outer glideslope there is 3.1 km up */
	p->x_mep = -6000.0;                /* the minimum entry point's HAC exit: 1.8 km up, 1.3 km lower */
	p->f_mep = 0.1;                    /* the max-L/D glide gains ~20 % of the reference's loss; count on half of it */
	p->de_mep = 300.0;
	p->r_mep = 60000.0;
	p->k_p_sup = 7.0;
	p->m_kp[0] = 2.0;
	p->m_kp[1] = 2.4;
	p->hac_side = 0.0;
	p->phi_taem = 45.0 * D2R;
	p->k_chi = 1.5;
	/* radial loop on the circle: r'' = -g dphi, so omega = sqrt(g k_rad) = 0.1 rad/s, damping g k_radd / (2 omega) = 0.8
	 * (the HL-20's 1e-4 and 2e-3 give 0.03 rad/s: a 200 s period, for a turn that lasts 20-60 s) */
	p->k_rad = 1.0e-3;
	p->k_radd = 0.016;
	p->k_hh = 0.05;
	p->hdot_lim = 40.0;
	p->k_gt = 0.5;
	p->n_max = 2.5;
	p->k_al = 1.0;
	p->alpha_hi = 16.0 * D2R;
	p->alpha_lo = 0.0;
	p->qbar_lo = 1500.0;
	p->qbar_hi = 9000.0;
	p->k_qb = 0.01;
	p->sb_nom = 15.0;
	p->k_sbe = 0.02;
	p->de_sturn = 1500.0;
	p->de_sturn_off = 300.0;
	p->de_low = 800.0;                 /* max-L/D glide below this energy deficit (x range/40 km): at 1500 m a 15 % drag
	                                      error flew 1.2 km short all the way at the reference speed, never gliding at
	                                      max L/D, and the minimum entry point could not save it */
	p->t_lead_hac = 5.0;
	p->sb0 = 15.0;
	p->p_taem = 10.0 * D2R;
	p->tau_wind = 10.0;
	p->dn_max = 0.5;
	p->q_taem = 6.0 * D2R;
	{
		int k;
		for (k = 0; k < WR_N_M; k++)
			p->alpha_mld[k] = 8.0 * D2R;
	}
}

static double tab1m(const double *t, double mach)
{
	int j = 0;
	mach = clampd(mach, MACH_GRID[0], MACH_GRID[WR_N_M - 1]);
	while (j < WR_N_M - 2 && mach > MACH_GRID[j + 1])
		j++;
	return t[j] + (t[j + 1] - t[j]) * (mach - MACH_GRID[j]) / (MACH_GRID[j + 1] - MACH_GRID[j]);
}

void WR_Init(WrState *s)
{
	memset(s, 0, sizeof(*s));
}

/* the pre-flare circle: tangent to both glideslopes */
static void geometry(WrState *s, const WrParams *p)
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

/* the reference's energy height at the nominal HAC exit (the end of TAEM) */
static double e_hx(const WrParams *p)
{
	double h, d, e;
	TG_RefAt(p->ref_r, p->ref_h, p->ref_e, WR_N_REF, -p->x_hx, &h, &d, &e);
	return e;
}

void WR_Profile(const WrState *s, const WrParams *p, double x, double *h, double *gam, double *dgam_dx)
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

void WR_PitchSchedule(const WrParams *p, double qbar, double alpha, double mach, double *mde, double *ma)
{
	double k = fmax(qbar, p->qbar_min) * p->sref * p->cref / p->iyy;
	double m = k * tab(p->cm_de, alpha, mach);                  /* rad/s^2 per deg */
	*mde = m > -p->mde_min ? -p->mde_min : m;                  /* elevons trailing edge down pitch the nose down */
	*ma = k * tab(p->cm_a, alpha, mach);
}

/* two moment coefficients (roll, yaw) over two effectors (aileron, rudder) with limits. Solve; if an effector is
 * beyond its limit, clip it and give up the axis with lower priority (pri: 0 roll first, 1 yaw first), using the
 * other effector for the axis kept. Returns 1 if the demand could not be met. */
static int allocate2(double B[2][2], const double c[2], const double lo[2], const double hi[2], int pri, double u[2])
{
	double det = B[0][0] * B[1][1] - B[0][1] * B[1][0];
	int k, sat = 0;
	if (fabs(det) > 1e-12) {
		u[0] = (B[1][1] * c[0] - B[0][1] * c[1]) / det;
		u[1] = (-B[1][0] * c[0] + B[0][0] * c[1]) / det;
	} else {
		u[0] = u[1] = 0.0;
	}
	for (k = 0; k < 2; k++)
		if (u[k] > hi[k] || u[k] < lo[k]) {
			/* clip effector k; the other one serves the priority axis alone */
			int o = 1 - k;
			u[k] = clampd(u[k], lo[k], hi[k]);
			if (fabs(B[pri][o]) > 1e-12)
				u[o] = clampd((c[pri] - B[pri][k] * u[k]) / B[pri][o], lo[o], hi[o]);
			sat = 1;
			break;
		}
	for (k = 0; k < 2; k++)
		u[k] = clampd(u[k], lo[k], hi[k]);
	return sat;
}

/* the angle of attack that gives lift coefficient cl, from the onboard (trimmed, free-air) lift table */
static double alpha_for_cl(const WrParams *p, double cl, double mach)
{
	int k;
	double c0 = tab(p->c_lift, A0_DEG * D2R, mach), c1;
	if (cl <= c0)
		return A0_DEG * D2R;
	for (k = 1; k < WR_N_A; k++) {
		double ak = (A0_DEG + DA_DEG * k) * D2R;
		c1 = tab(p->c_lift, ak, mach);
		if (cl <= c1)
			return ak - DA_DEG * D2R + DA_DEG * D2R * (cl - c0) / fmax(c1 - c0, 1e-6);
		c0 = c1;
	}
	return (A0_DEG + DA_DEG * (WR_N_A - 1)) * D2R;
}

static double move(double x, double target, double rate, double dt)
{
	return x + clampd(target - x, -rate * dt, rate * dt);
}

void WR_Step(WrState *s, const WrParams *p, const WrSensors *in, WrCommands *out)
{
	double dt, x = in->pos[0], y = in->pos[1], h = in->pos[2];
	double vx = in->vel[0], vy = in->vel[1], hdot = in->vel[2];
	double vg = fmax(hypot(vx, vy), 1.0), v = fmax(in->vtas, 1.0), qb = fmax(in->qbar, p->qbar_min);
	double ph = in->phi, th = in->theta, a = in->alpha, M = in->mach;
	double pr = in->w[0], q = in->w[1], r = in->w[2];
	double gam = atan2(hdot, vg), h_mg, hr, href = 0.0, gref = 0.0, dg = 0.0, hdot_cmd = 0.0, gam_cmd = 0.0, q_cmd = 0.0;
	double de, de_q = 0.0, de_a = 0.0, mde, ma, da = 0.0, dr = 0.0, phi_cmd = 0.0, p_cmd = 0.0, r_cmd = 0.0, sb_t, sb_eff;
	double brake = 0.0, steer = 0.0, alpha_cmd = 0.0, n_cmd = 0.0;
	double chi = atan2(vy, vx), rtg = 0.0, e_ref = 0.0, e_err = 0.0, arc = 0.0, s_thr = 1e30, s_off = 0.0;
	int airborne, taem;

	if (!s->init) {
		s->mode = p->taem > 0.5 ? WR_ACQ : WR_OGS;
		s->x_hx = p->x_hx;
		s->t_prev = in->t;
		s->t_mode = in->t;
		s->sb = s->sb_i = p->taem > 0.5 ? p->sb0 : p->sb_min;
		s->de_i = p->de0;
		s->bf = p->bf0;
		if (s->mode == WR_ACQ) {
			/* the HAC side: the one whose range to go best matches the energy on board */
			double tx, ty, arc0, r_e = TG_RangeForEnergy(p->ref_r, p->ref_e, WR_N_REF, h + v * v / (2.0 * G0));
			if (p->hac_side != 0.0)
				s->side = p->hac_side > 0 ? 1.0 : -1.0;
			else
				s->side = fabs(TG_HacRange(s->x_hx, p->r_hac, 1.0, x, y, &tx, &ty, &arc0) - r_e) <=
				          fabs(TG_HacRange(s->x_hx, p->r_hac, -1.0, x, y, &tx, &ty, &arc0) - r_e) ? 1.0 : -1.0;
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
	if (s->mode < WR_OGS) {
		/* the reference was computed in still air; energy buys range through the AIR. Estimate the wind (ground
		 * velocity minus air velocity) and stretch each leg by airspeed over ground speed along it */
		double mep_dh, ax, ay, hh, dh, vh = sqrt(fmax(v * v - hdot * hdot, 1.0)), tan_len, fac_t = 1.0, fac_f;
		double kf = clampd(dt / p->tau_wind, 0.0, 1.0);
		TG_AirVelocity(v, a, in->beta, ph, th, in->psi, &ax, &ay);
		if (in->t - s->t_mode < 1e-9 && s->mode == WR_ACQ && s->wind[0] == 0.0 && s->wind[1] == 0.0) {
			s->wind[0] = vx - ax;
			s->wind[1] = vy - ay;
		}
		s->wind[0] += kf * (vx - ax - s->wind[0]);
		s->wind[1] += kf * (vy - ay - s->wind[1]);
		fac_f = clampd(vh / (vh + s->wind[0]), 0.7, 1.6);    /* headwind along the runway = -wind x */
		if (s->mode == WR_HAC) {
			arc = TG_HacArc(s->x_hx, p->r_hac, s->side, x, y);
			tan_len = 0.0;
		} else {
			double r0 = TG_HacRange(s->x_hx, p->r_hac, s->side, x, y, &s->tx, &s->ty, &arc);
			tan_len = fmax(r0 - p->r_hac * arc + s->x_hx, 0.0);
			if (tan_len > 1.0) {
				double ux = (s->tx - x) / tan_len, uy = (s->ty - y) / tan_len;
				fac_t = clampd(vh / (vh + s->wind[0] * ux + s->wind[1] * uy), 0.7, 1.6);
			}
		}
		rtg = tan_len * fac_t + p->r_hac * arc - s->x_hx * fac_f;   /* range to go through the air [m] */
		/* at the minimum entry point the reference still ends at the nominal HAC exit: look it up as if the last leg were
		 * the nominal one, and ask for the glideslope's lower height there */
		mep_dh = 0.0;
		if (s->mep) {
			rtg += (s->x_hx - p->x_hx) * fac_f;
			mep_dh = tan(p->gam_ogs) * (s->x_hx - p->x_hx);
		}
		TG_RefAt(p->ref_r, p->ref_h, p->ref_e, WR_N_REF, rtg, &hh, &dh, &e_ref);
		e_ref -= mep_dh;
		{
			/* the outer glideslope will want v_ref plus the headwind: ask for that energy too (TAS^2 / EAS^2 ~1.35 at
			 * the HAC exit's 3 km) */
			double dv = p->k_wind * fmax(-s->wind[0], 0.0);
			e_ref += ((p->v_ref + dv) * (p->v_ref + dv) - p->v_ref * p->v_ref) / (2.0 * G0) * 1.35;
		}
		e_err = h + v * v / (2.0 * G0) - e_ref;
		{
			double scale = fmax(1.0, rtg / 40000.0);
			s_thr = p->de_sturn * scale;
			s_off = p->de_sturn_off * scale;
			if (e_err < -p->de_low * scale)
				s->low_e = 1;
			/* minimum entry point (the Shuttle's MEP): short of energy by more than even the max-L/D glide can make up
			 * (it beats the reference by ~20 % of the energy still to lose; count on half), move the HAC 4 km closer and
			 * join the glideslope 1.3 km lower. Decided before the HAC, inside r_mep (further out the supersonic glide
			 * still recovers deficits quickly), and latched */
			if (!s->mep && s->mode != WR_HAC && rtg < p->r_mep &&
			    e_err < -(p->de_mep + p->f_mep * fmax(e_ref - e_hx(p), 0.0))) {
				s->mep = 1;
				s->x_hx = p->x_mep;
			}
			else if (e_err > -0.5 * p->de_low * scale)
				s->low_e = 0;
		}
	}

	/* ---------------- mode logic ---------------- */
	{
		int m = s->mode;
		if (m == WR_ACQ && e_err > s_thr && rtg > 2.0 * (p->r_hac * 2.0 * PI - s->x_hx)) {
			m = WR_STURN;              /* too much energy for the range left: turn away from the HAC, lengthen the path */
			s->sturn_dir = -s->side;
		}
		if (m == WR_STURN && e_err < s_off)
			m = WR_ACQ;
		if ((m == WR_ACQ || m == WR_STURN) && hypot(s->tx - x, s->ty - y) < vg * p->t_lead_hac)
			m = WR_HAC;
		if (m == WR_ACQ || m == WR_STURN) {
			/* already on the circle and flying along it (after an S-turn ends close in): capture it, or the steering to
			 * a tangent point that moves ahead as the vehicle turns would chase it round the circle. Along it means
			 * within 0.2 rad of the circle's course: the HL-20's 0.5 rad also caught an ordinary tangent leg 2 km early,
			 * still crossing towards the centre at 28 deg, and the turn then cut 800 m inside the circle */
			double dx = x - s->x_hx, dy = y - s->side * p->r_hac;
			double chi_c = atan2(dy, dx) + s->side * 0.5 * PI;
			if (fabs(hypot(dx, dy) - p->r_hac) < 0.15 * p->r_hac && fabs(wrap(chi - chi_c)) < 0.2)
				m = WR_HAC;
		}
		if (m == WR_HAC && s->mode == WR_HAC && (arc < 0.03 || (arc > 2.0 * PI - 0.3 && in->t - s->t_mode > 5.0)))
			m = WR_OGS;                /* lined up: the approach and landing take over */
		if (m == WR_OGS && x >= s->x_pf0 && s->ogs_ready)
			m = WR_PREFLARE;
		if (m == WR_PREFLARE && x >= s->x_pf1)
			m = WR_IGS;
		if ((m == WR_OGS || m == WR_PREFLARE || m == WR_IGS) && h_mg < 15.0 && h_mg <= p->tau_flare * (-hdot - p->hdot_td))
			m = WR_FLARE;
		if (m <= WR_FLARE && in->wow_main)
			m = WR_DEROTATE;
		if (m == WR_DEROTATE && in->wow_nose)
			m = WR_ROLLOUT;
		if (m == WR_ROLLOUT && hypot(vx, vy) < 0.5)
			m = WR_STOPPED;
		if (m != s->mode) {
			s->mode = m;
			s->t_mode = in->t;
			if (m == WR_ROLLOUT)
				s->brake_i = 0.0;
			if (m == WR_PREFLARE || m == WR_OGS)
				s->sb_i = s->sb;
			if (m == WR_FLARE)   /* start the exponential where the vehicle is: no step in the commanded sink */
				s->tau_f = clampd(h_mg / fmax(-hdot - p->hdot_td, 0.3), 0.8, 2.0 * p->tau_flare);
		}
	}
	if (s->mode >= WR_OGS && !s->ogs_ready) {
		/* the outer glideslope is a path through the air; over the ground it is steeper in a headwind */
		double vh = sqrt(fmax(in->vtas * in->vtas - hdot * hdot, 1.0));
		double hw = clampd(vh - vg, -0.3 * vh, 0.3 * vh);
		s->g1 = atan(tan(p->gam_ogs) * vh / (vh - hw));
		geometry(s, p);
		s->ogs_ready = 1;
	}
	airborne = s->mode <= WR_FLARE;
	taem = s->mode < WR_OGS;

	/* ---------------- vertical guidance -> pitch-rate command ---------------- */
	if (taem) {
		/* follow the reference altitude for the range to go; the lift the path needs gives the angle of attack */
		double dhdr, ee, ga, ga_cmd, gdot, n, cl;
		TG_RefAt(p->ref_r, p->ref_h, p->ref_e, WR_N_REF, rtg, &href, &dhdr, &ee);
		if (s->mep)                         /* the minimum entry point's glideslope is lower: so is the whole profile */
			href -= tan(p->gam_ogs) * (s->x_hx - p->x_hx);
		/* short of energy, aim that much below the reference altitude: since E = h + V^2/2g, that keeps the reference
		 * SPEED and accepts being low. Climbing back to the reference altitude can only be paid for with speed: the first
		 * long-range case did, reached the 16 deg alpha limit at 1.3 kPa and lost energy faster, on the back side of the
		 * drag curve. (Too much energy stays on the reference altitude: the excess is speed, for the speedbrake.) */
		hdot_cmd = -vg * dhdr + clampd(p->k_hh * (href + fmin(e_err, 0.0) - h), -p->hdot_lim, p->hdot_lim);
		if (in->qbar > p->qbar_hi)          /* too fast: climb a little */
			hdot_cmd += p->k_qb * (in->qbar - p->qbar_hi);
		if (in->qbar < p->qbar_lo)          /* too slow for control authority: dive a little */
			hdot_cmd -= p->k_qb * (p->qbar_lo - in->qbar);
		ga = asin(clampd(hdot / v, -1.0, 1.0));
		ga_cmd = asin(clampd(hdot_cmd / v, -0.9, 0.9));
		gam_cmd = ga_cmd;
		/* the path loop asks for a load factor n - cos(gamma) = V gdot / g: at 750 m/s a gain k_gt of 0.5 1/s makes that
		 * 38 g per radian of path error, and the first supersonic flights pulled the elevons onto their stops. Limit the
		 * demand in g: far out, the path converges in tens of seconds, which TAEM has */
		gdot = clampd(p->k_gt * (ga_cmd - ga), -p->dn_max * G0 / v, p->dn_max * G0 / v);
		n = clampd((cos(ga) + v * gdot / G0) / fmax(cos(ph), 0.3), 0.0, p->n_max);
		cl = n * p->mass * G0 / (qb * p->sref);
		alpha_cmd = alpha_for_cl(p, cl, M);
		/* the maximum-L/D glide holds alpha, not the path: at high dynamic pressure that is more lift than weight and the
		 * vehicle zooms (a phugoid), the 2 km low and Mach 2.8 cases up to the alpha limit at 0.9 kPa. Below qbar_lo the
		 * path command, with its dive guard, has the last word */
		if (s->low_e)
			alpha_cmd = in->qbar < p->qbar_lo ? fmin(tab1m(p->alpha_mld, M), alpha_cmd) : tab1m(p->alpha_mld, M);
		alpha_cmd = clampd(alpha_cmd, p->alpha_lo, p->alpha_hi);
		n_cmd = qb * p->sref * tab(p->c_lift, alpha_cmd, M) / (p->mass * G0);
		/* the pitch rate that turns the path at the commanded lift, plus the alpha error */
		q_cmd = G0 / v * (n_cmd - cos(ga) * cos(ph)) + p->k_al * (alpha_cmd - a);
		q_cmd = clampd(q_cmd, -p->q_taem, p->q_taem);
		if (a + 0.3 * (q_cmd - q) > p->alpha_max)         /* angle-of-attack limit */
			q_cmd = fmin(q_cmd, 2.0 * (p->alpha_max - a));
	} else if (airborne) {
		double gdot;   /* commanded rate of change of the flight-path angle [rad/s] */
		if (s->mode != WR_FLARE) {
			WR_Profile(s, p, x, &href, &gref, &dg);
			hdot_cmd = vx * tan(gref) + clampd(p->k_h * (href - h), -15.0, 15.0);
			gdot = vx * dg;
		} else {
			hdot_cmd = -fmax(h_mg, 0.0) / s->tau_f - p->hdot_td;
			gdot = (-hdot / s->tau_f) / vg;
		}
		gam_cmd = atan2(hdot_cmd, vg);
		if (s->mode == WR_OGS) {
			q_cmd = gdot + p->k_gam * (gam_cmd - gam);
			alpha_cmd = a;
		} else {
			/* below the pre-flare: command the pitch attitude that gives the lift the path needs (flight path through the
			 * air + angle of attack); the attitude loop is fast, the path follows through alpha */
			double n = cos(gam) + v * gdot / G0;
			double a_req = clampd(alpha_for_cl(p, p->mass * G0 * n / (qb * p->sref), M), -2.0 * D2R, p->alpha_max);
			double ga = asin(clampd(hdot / v, -1.0, 1.0)), ga_cmd = asin(clampd(hdot_cmd / v, -1.0, 1.0));
			double th_cmd = ga_cmd + a_req + p->k_gam * (ga_cmd - ga);
			alpha_cmd = a_req;
			q_cmd = gdot + p->k_th * (th_cmd - th);
		}
		if (p->tau_qc > 0.0) {                          /* prefilter: a step in the command becomes a ramp */
			if (!s->qc_on)
				s->qc_f = q_cmd;
			s->qc_f += (q_cmd - s->qc_f) * dt / (p->tau_qc + dt);
			q_cmd = s->qc_f;
			s->qc_on = 1;
		}
		if (s->mode == WR_FLARE)
			q_cmd = fmax(q_cmd, -1.0 * D2R);            /* one-way flare: never pitch down quickly near the runway */
		q_cmd += G0 / v * sin(ph) * tan(ph) * cos(gam);   /* extra pitch rate to hold the path in a bank */
		q_cmd = clampd(q_cmd, -p->q_max, p->q_max);
		if (th + 0.5 * q_cmd > p->theta_max)              /* pitch limit (tail clearance) */
			q_cmd = fmin(q_cmd, 2.0 * (p->theta_max - th));
		if (a + 0.3 * (q_cmd - q) > p->alpha_max)         /* angle-of-attack limit */
			q_cmd = fmin(q_cmd, 2.0 * (p->alpha_max - a));
	} else if (s->mode == WR_DEROTATE) {
		q_cmd = -p->derot_rate;
	}

	/* ---------------- pitch control law ----------------
	 * The airframe, linearised: q' = Ma alpha + Mq q + Mde de. Ma > 0 is the instability. The law:
	 *   de = de_i + (k_q (q_cmd - q)) / Mde  -  (Ma - Ma_des) / Mde * alpha  -  Ma_des / Mde * a_m
 *   de_i' = ki_q (q_cmd - q) / Mde,      a_m' = q_cmd - Z_alpha a_m   (the command model)
	 * The second term cancels the stiffness the onboard model predicts and replaces it with Ma_des (a stiffness chosen
	 * by the designer, the same at every speed); the first two make a rate-command / attitude-hold loop around the result. Mde and Ma
	 * scale with the dynamic pressure, so dividing by them schedules every gain at once. */
	WR_PitchSchedule(p, in->qbar, a, M, &mde, &ma);
	if (s->mode == WR_ROLLOUT || s->mode == WR_STOPPED) {
		de = p->elev_rollout;
	} else {
		double e = q_cmd - q;
		de_q = p->k_q * e / mde;
		de_a = p->sas > 0.5 ? -(ma - p->ma_des) / mde * a : 0.0;
		if (p->sas > 0.5) {
			/* command model: a pitch rate q_cmd builds angle of attack above trim as the lift curves the path,
			 * a_m' = q_cmd - Z_alpha a_m (steady state q_cmd / Z_alpha). Centre the spring on it, or the spring fights the
			 * very change the command asks for */
			double cla = fmax((tab(p->c_lift, a + 2.0 * D2R, M) - tab(p->c_lift, a - 2.0 * D2R, M)) / (4.0 * D2R), 1.0);
			double zal = fmax(qb * p->sref * cla / (p->mass * v), 0.3);
			de_a += -p->ma_des * s->a_m / mde;
			s->a_m += (q_cmd - zal * s->a_m) * dt;
		}
		de = s->de_i + de_q + de_a;
		if (fabs(de) < SURF_MAX)                        /* anti-windup: hold the integrator while the elevons are at a stop */
			s->de_i = clampd(s->de_i + p->ki_q * e / mde * dt, -2.0 * SURF_MAX, 2.0 * SURF_MAX);
		de = clampd(de, -SURF_MAX, SURF_MAX);
	}

	/* ---------------- body flap: slow trim, keeps the elevons near de_trim ---------------- */
	if (airborne && s->mode != WR_FLARE)   /* frozen in the flare: a trim move there is a disturbance to the fast loop */
		s->bf = clampd(s->bf + clampd(p->k_bf * (de - p->de_trim), -p->bf_rate, p->bf_rate) * dt, p->bf_min, p->bf_max);
	else if (!airborne)
		s->bf = move(s->bf, 0.0, p->bf_rate, dt);

	/* ---------------- speedbrake target ---------------- */
	{
		double veas = sqrt(2.0 * in->qbar / RHO0);
		out->v_eas = veas;
		if (taem) {
			/* the speedbrake is the fine energy control (the altitude profile is the coarse one); closed in the
			 * maximum-L/D glide */
			sb_t = s->low_e ? 0.0 : clampd(p->sb_nom + p->k_sbe * e_err, 0.0, p->sb_max);
		} else if (s->mode == WR_OGS) {
			/* a headwind costs ground covered and steepens the path through the air: fly faster by the headwind */
			double hw = fmax(sqrt(fmax(in->vtas * in->vtas - hdot * hdot, 0.0)) - vg, 0.0);
			double e = veas - (p->v_ref + p->k_wind * hw);
			sb_t = s->sb_i + p->k_v * e;
			if (sb_t > p->sb_min && sb_t < p->sb_max)
				s->sb_i = clampd(s->sb_i + p->ki_v * e * dt, p->sb_min, p->sb_max);
			sb_t = clampd(sb_t, p->sb_min, p->sb_max);
		} else if (s->mode == WR_PREFLARE || s->mode == WR_IGS) {
			/* the energy to lose before the touchdown: a speed profile V(x) = sqrt(v_td^2 + 2 a_dec (x_td - x)), true
			 * airspeed, no faster than the approach speed. Too slow: the speedbrake closes (it cannot add energy) */
			double vt = fmin(sqrt(p->v_td * p->v_td + 2.0 * p->a_dec * fmax(p->x_td - x, 0.0)), in->vtas + 50.0);
			double e = in->vtas - vt;
			sb_t = s->sb_i + p->k_v * e;
			if (sb_t > 0.0 && sb_t < p->sb_max)
				s->sb_i = clampd(s->sb_i + p->ki_v * e * dt, 0.0, p->sb_max);
			sb_t = clampd(sb_t, 0.0, p->sb_max);
		} else if (airborne) {
			sb_t = s->sb;                                  /* flare: hold (a speedbrake change now is a pitch disturbance) */
		} else {
			sb_t = SURF_MAX;
		}
		s->sb = move(s->sb, sb_t, p->sb_rate, dt);
	}

	/* ---------------- lateral: guidance, roll and yaw laws, allocation ---------------- */
	{
		double ps = pr * cos(a) + r * sin(a), rs = r * cos(a) - pr * sin(a);   /* stability-axis rates */
		double psd = 0.0, rsd = 0.0, pdot, rdot, B[2][2], c[2], lo[2], hi[2], u[2];
		double kq = 1.0 / (qb * p->sref * p->bref);
		int pri = 0;
		/* where the nose wheel is going over the ground, relative to the body's axis. The nose wheel carries a third of
		 * the weight 0.8 m ahead of the CG: held straight, its side force in a sideslip cancels the main wheels' stabilising
		 * one and the vehicle has no directional stability on the runway (a crosswind then turns it until it tips over
		 * its 0.6 m track). Steered along this direction it carries no side force: a castor, emulated by the software */
		double ug = vx * cos(in->psi) + vy * sin(in->psi), vgb = -vx * sin(in->psi) + vy * cos(in->psi);
		double castor = atan2(vgb + r * (p->wheelbase + p->xg_b), fmax(ug, 1.0));
		/* ... but faded out below 25 m/s: there the yaw-rate term's gain (0.8 m / ground speed) grows without bound and
		 * the wheel shimmies, and at low speed ordinary steering can no longer tip the vehicle over */
		castor *= clampd((vg - 10.0) / 15.0, 0.0, 1.0);
		if (s->mode == WR_DEROTATE) {
			steer = clampd(castor, -10.0 * D2R, 10.0 * D2R) / (10.0 * D2R);
			psd = p->k_p * (clampd(p->k_phi * (0.0 - ph), -p->p_max, p->p_max) - ps);
			rsd = p->k_rg * (clampd(-(p->k_ys * y + p->k_yds * vy) - p->k_psis * in->psi, -0.1, 0.1) - rs);
		} else if (taem) {
			if (s->mode == WR_HAC) {
				/* around the circle: the bank for the radius at this ground speed, plus radial error and rate */
				double dx = x - s->x_hx, dy = y - s->side * p->r_hac, d = fmax(hypot(dx, dy), 1.0);
				double rr = (dx * vx + dy * vy) / d;
				phi_cmd = s->side * (atan(vg * vg / (G0 * p->r_hac)) + p->k_rad * (d - p->r_hac) + p->k_radd * rr);
			} else {
				double chi_t = atan2(s->ty - y, s->tx - x);
				if (s->mode == WR_STURN)   /* fly 80 deg off the direct course, away from the HAC turn */
					chi_t += s->sturn_dir * 80.0 * D2R;
				phi_cmd = p->k_chi * wrap(chi_t - chi);
			}
			phi_cmd = clampd(phi_cmd, -p->phi_taem, p->phi_taem);
			p_cmd = clampd(p->k_phi * (phi_cmd - ph), -p->p_taem, p->p_taem);
			/* the roll-rate gain, lower above Mach 2.4 where the ailerons are weak: roll phase margin 41 -> 50 deg at
			 * Mach 2.5 (chapter 26: the entry hands over rolling to acquire the HAC; TAEM's own start never did) */
			{
				double kp = p->k_p + (p->k_p_sup - p->k_p) * clampd((M - p->m_kp[0]) / (p->m_kp[1] - p->m_kp[0]), 0.0, 1.0);
				psd = kp * (p_cmd - ps);
			}
			r_cmd = G0 * sin(ph) * cos(th) / v;
			rsd = p->k_r * (r_cmd - rs) + p->k_beta * in->beta;
		} else if (airborne) {
			double lim = (h < p->h_low || s->mode == WR_FLARE) ? p->phi_max_low : p->phi_max;
			if (s->mode == WR_FLARE)   /* nearly wings level at the touchdown */
				lim = fmin(lim, 2.0 * D2R + D2R * fmax(h_mg, 0.0));
			phi_cmd = clampd(-(p->k_y * y + p->k_yd * vy), -lim, lim);
			/* roll about the velocity vector: at 12-16 deg of alpha a body-axis roll trades alpha for sideslip */
			p_cmd = clampd(p->k_phi * (phi_cmd - ph), -p->p_max, p->p_max);
			psd = p->k_p * (p_cmd - ps);
			if (s->mode == WR_FLARE && h_mg < p->h_decrab) {
				/* decrab: yaw the nose onto the runway heading, let the sideslip build up to beta_max */
				r_cmd = -p->k_dc * in->psi + p->k_dc * 3.0 * (in->beta - clampd(in->beta, -p->beta_max, p->beta_max));
				rsd = p->k_r * (r_cmd - rs);
			} else {
				/* coordinated turn rate for the bank; yaw damping on the rate error; sideslip stiffness */
				r_cmd = G0 * sin(ph) * cos(th) / v;
				rsd = p->k_r * (r_cmd - rs) + p->k_beta * in->beta;
			}
		} else {
			double rc = clampd(-(p->k_ys * y + p->k_yds * vy) - p->k_psis * in->psi, -0.1, 0.1);
			double dmax = fmin(atan(0.15 * G0 * p->wheelbase / (vg * vg)), 10.0 * D2R);
			double d = clampd(atan(rc * p->wheelbase / vg) + p->k_nws * rc, -dmax, dmax);
			psd = p->k_p * (p->k_phi * (0.0 - ph) - ps);
			rsd = p->k_rg * (rc - rs);
			/* the nose wheel follows its own ground velocity (a castor, emulated), plus the steering command */
			steer = s->mode == WR_STOPPED ? 0.0 : clampd(castor + d, -10.0 * D2R, 10.0 * D2R) / (10.0 * D2R);
		}
		/* body-axis angular accelerations, then moments through the full inertia tensor. In the air the product of
		 * inertia (larger than the roll inertia itself) means every yaw acceleration needs a rolling moment as well, and
		 * the law supplies it, from the yaw acceleration it demands. On the runway the tyres make yawing moments the law
		 * never demanded (and the demanded one is not what happens): using the demand there rocked the vehicle on its
		 * 0.6 m track, leaving the term out let a crosswind's tyre forces roll it over. So on the ground the roll channel
		 * compensates the MEASURED yaw acceleration instead (the idea of incremental dynamic inversion). */
		pdot = psd * cos(a) - rsd * sin(a);
		rdot = psd * sin(a) + rsd * cos(a);
		/* the measured yaw acceleration (yaw-rate gyro, differentiated and filtered) */
		if (s->r_prev == 0.0 && s->rdot_f == 0.0)
			s->r_prev = r;
		s->rdot_f += clampd(dt / p->tau_rdot, 0.0, 1.0) * ((r - s->r_prev) / dt - s->rdot_f);
		s->r_prev = r;
		c[0] = (p->ixx * pdot + p->ixz * (airborne ? rdot : s->rdot_f)) * kq;
		c[1] = ((airborne ? p->ixz * pdot : 0.0) + p->izz * rdot) * kq;
		if (airborne || s->mode == WR_DEROTATE) {
			/* the airframe's own sideslip moments, from the onboard model: cancel them (the law imposes k_beta) */
			c[0] -= tab(p->cl_b, a, M) * in->beta;
			if (airborne)
				c[1] -= tab(p->cn_b, a, M) * in->beta;
		}
		if (!airborne) {
			double fade = clampd((in->qbar - p->qbar_min) / 1000.0, 0.0, 1.0);
			c[0] *= fade;
			c[1] *= fade;
		}
		B[0][0] = tab(p->cl_da, a, M); B[0][1] = tab(p->cl_dr, a, M);
		B[1][0] = tab(p->cn_da, a, M); B[1][1] = tab(p->cn_dr, a, M);
		/* pitch first: the ailerons get what the elevons have left; the rudders get their full travel (the
		 * speedbrake gives way to them below) */
		hi[0] = fmax(SURF_MAX - fabs(de), 0.0); lo[0] = -hi[0];
		hi[1] = SURF_MAX; lo[1] = -SURF_MAX;
		pri = (airborne && h_mg > p->h_low) ? 1 : 0;   /* high up yaw first (sideslip turns into roll); near the runway roll */
		out->alloc_sat = allocate2(B, c, lo, hi, pri, u);
		da = u[0];
		dr = u[1];
	}
	sb_eff = fmin(s->sb, SURF_MAX - fabs(dr));          /* the speedbrake yields to yaw control */

	/* ---------------- ground: autobrake ---------------- */
	if (s->mode == WR_ROLLOUT) {
		double decel = s->vg_prev > 0.0 ? (s->vg_prev - vg) / dt : 0.0;
		if (in->t - s->t_mode > 1.0) {
			double e = p->decel - decel;
			s->brake_i = clampd(s->brake_i + p->ki_brake * e * dt, 0.0, 1.0);
			brake = clampd(s->brake_i + p->k_brake * e, 0.0, 1.0);
		}
	} else if (s->mode == WR_STOPPED) {
		brake = 1.0;
	}
	s->vg_prev = vg;
	if (h < p->h_gear || !airborne || s->mode == WR_FLARE)
		s->gear = 1.0;

	/* ---------------- outputs ---------------- */
	out->surf[0] = clampd(de + da, -SURF_MAX, SURF_MAX);     /* ell */
	out->surf[1] = clampd(de - da, -SURF_MAX, SURF_MAX);     /* elr */
	out->surf[2] = s->bf;
	out->surf[3] = clampd(dr + sb_eff, -SURF_MAX, SURF_MAX); /* rul */
	out->surf[4] = clampd(dr - sb_eff, -SURF_MAX, SURF_MAX); /* rur */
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
	out->p_cmd = p_cmd;
	out->r_cmd = r_cmd;
	out->de = de;
	out->de_i = s->de_i;
	out->de_q = de_q;
	out->de_a = de_a;
	out->da = da;
	out->dr = dr;
	out->sb = sb_eff;
	out->bf = s->bf;
	out->h_mg = h_mg;
	out->ma = ma;
	out->mde = mde;
	out->alpha_cmd = alpha_cmd;
	out->rtg = rtg;
	out->e_ref = e_ref;
	out->e_err = e_err;
	out->n_cmd = n_cmd;
	out->side = s->side;
}
