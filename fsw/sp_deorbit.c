/* sp_deorbit.c -- on-board deorbit planning (step 14b). See sp_ent.h (SE_PlanDeorbit).
 *
 * From the navigated state, with nothing from the ground but the runway (in the parameters):
 *   1. the state in an inertial frame (aligned with the Earth-fixed frame at the time of planning);
 *   2. a J2 propagation over the look-ahead window, keeping checkpoints; the passes near the target (the HAC exit)
 *      are the local minima of the distance from the ground track;
 *   3. for each pass in time order, the ignition time by a secant: each evaluation propagates to ignition, flies the
 *      burn as the flight software will (thrust against the inertial velocity, ended on the velocity change), coasts
 *      to the entry interface, then integrates a point-mass pre-entry (wings level, the on-board L/D and drag tables,
 *      the on-board atmosphere) to the point where the glide will start; there the range to go must equal the
 *      software's own range prediction at range factor 1;
 *   4. the first pass whose heading error at the entry interface is within dpsi_max.
 * About 10^6 to 10^7 floating-point operations: a background task on a flight computer (cFS: a low-priority app).
 * The atmosphere and the aerodynamics are the software's own tables (nominal): the real air may differ.
 */
#include <math.h>
#include <string.h>
#include "sp_ent.h"

#define PI 3.14159265358979323846
#define MU 3.986004418e14
#define J2 1.08262668e-3
#define RE_EQ 6378137.0                 /* WGS84 */
#define FLAT (1.0 / 298.257223563)
#define E2 (FLAT * (2.0 - FLAT))
#define RE_S 6371000.0                 /* the guidance's spherical Earth for ranges (as sp_ent.c) */
#define OMEGA_E 7.292115e-5
#define G0 9.80665
#define DT_COARSE 30.0
#define CK_EVERY 10                    /* a checkpoint every 300 s */

static double ck[SE_N_CK][6];  /* propagation checkpoints: static working memory (one planning task at a time) */

static double clampd(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }

static double interp(double x, const double *xs, const double *ys, int n)
{
	int k;
	if (x <= xs[0])
		return ys[0];
	if (x >= xs[n - 1])
		return ys[n - 1];
	for (k = 0; k < n - 2 && x > xs[k + 1]; k++)
		;
	return ys[k] + (ys[k + 1] - ys[k]) * (x - xs[k]) / (xs[k + 1] - xs[k]);
}

static double dot3(const double *a, const double *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static double norm3(const double *a) { return sqrt(dot3(a, a)); }

static void ecef_of(double lat, double lon, double h, double *r)
{
	double n = RE_EQ / sqrt(1.0 - E2 * sin(lat) * sin(lat));
	r[0] = (n + h) * cos(lat) * cos(lon);
	r[1] = (n + h) * cos(lat) * sin(lon);
	r[2] = (n * (1.0 - E2) + h) * sin(lat);
}

static void geodetic(const double *r, double *lat, double *lon, double *h)
{
	double p = sqrt(r[0] * r[0] + r[1] * r[1]), b = RE_EQ * (1.0 - FLAT), ep2 = (RE_EQ * RE_EQ - b * b) / (b * b);
	double th = atan2(r[2] * RE_EQ, p * b), n;
	*lon = atan2(r[1], r[0]);
	*lat = atan2(r[2] + ep2 * b * pow(sin(th), 3), p - E2 * RE_EQ * pow(cos(th), 3));
	n = RE_EQ / sqrt(1.0 - E2 * sin(*lat) * sin(*lat));
	*h = p / cos(*lat) - n;
}

static double height(const double *r)       /* height over the ellipsoid, to metres at these altitudes */
{
	double rn = norm3(r), c2 = (r[0] * r[0] + r[1] * r[1]) / (rn * rn);
	return rn - RE_EQ * (1.0 - FLAT) / sqrt(1.0 - E2 * c2);
}

/* NED -> ECEF at geodetic (lat, lon) */
static void ned2ecef(double lat, double lon, double M[3][3])
{
	double sl = sin(lat), cl = cos(lat), so = sin(lon), co = cos(lon);
	M[0][0] = -sl * co; M[0][1] = -so; M[0][2] = -cl * co;
	M[1][0] = -sl * so; M[1][1] = co;  M[1][2] = -cl * so;
	M[2][0] = cl;       M[2][1] = 0.0; M[2][2] = -sl;
}

/* the inertial frame coincides with the Earth-fixed one at the time of planning: Earth-fixed at tau seconds later */
static void to_earth(const double *ri, const double *vi, double tau, double *re, double *ve)
{
	double a = OMEGA_E * tau, c = cos(a), s = sin(a);
	re[0] = c * ri[0] + s * ri[1];
	re[1] = -s * ri[0] + c * ri[1];
	re[2] = ri[2];
	if (ve) {
		double vr[3] = {c * vi[0] + s * vi[1], -s * vi[0] + c * vi[1], vi[2]};
		ve[0] = vr[0] + OMEGA_E * re[1];             /* less omega x r */
		ve[1] = vr[1] - OMEGA_E * re[0];
		ve[2] = vr[2];
	}
}

typedef struct {
	const SeParams *p;
	const SdParams *sd;
	double mass, thrust;                         /* thrust > 0: burning, against the inertial velocity */
	int aero;                                    /* pre-entry: aerodynamic forces, wings level */
} Dyn;

static void deriv(const Dyn *d, const double *x, double m, double *dx)
{
	double rn = norm3(x), z2 = x[2] * x[2] / (rn * rn), k = 1.5 * J2 * (RE_EQ / rn) * (RE_EQ / rn), g = -MU / (rn * rn * rn);
	int i;
	dx[0] = x[3];
	dx[1] = x[4];
	dx[2] = x[5];
	dx[3] = g * x[0] * (1.0 + k * (1.0 - 5.0 * z2));
	dx[4] = g * x[1] * (1.0 + k * (1.0 - 5.0 * z2));
	dx[5] = g * x[2] * (1.0 + k * (3.0 - 5.0 * z2));
	if (d->thrust > 0.0) {
		double vn = norm3(x + 3);
		for (i = 0; i < 3; i++)
			dx[3 + i] -= d->thrust / m * x[3 + i] / vn;
	}
	if (d->aero) {
		const SeParams *p = d->p;
		double vr[3] = {x[3] + OMEGA_E * x[1], x[4] - OMEGA_E * x[0], x[5]}, V = norm3(vr), h = height(x), rho, D, ld, ur[3], uv[3], l[3], c;
		rho = exp(interp(h, d->sd->atm_h, d->sd->atm_lnrho, SE_N_ATM));
		D = 0.5 * rho * V * V * p->sref * interp(V, p->v_tab, p->cd_tab, SE_N_V) / m;
		ld = interp(V, p->v_tab, p->ld_tab, SE_N_V);
		for (i = 0; i < 3; i++) {
			ur[i] = x[i] / rn;
			uv[i] = vr[i] / V;
		}
		c = dot3(ur, uv);
		for (i = 0; i < 3; i++)
			l[i] = ur[i] - c * uv[i];
		c = norm3(l);
		for (i = 0; i < 3; i++)
			dx[3 + i] += -D * uv[i] + D * ld * l[i] / c;
	}
}

static void rk4(const Dyn *d, double *x, double m, double mdot, double h)
{
	double k1[6], k2[6], k3[6], k4[6], y[6];
	int i;
	deriv(d, x, m, k1);
	for (i = 0; i < 6; i++)
		y[i] = x[i] + 0.5 * h * k1[i];
	deriv(d, y, m - 0.5 * h * mdot, k2);
	for (i = 0; i < 6; i++)
		y[i] = x[i] + 0.5 * h * k2[i];
	deriv(d, y, m - 0.5 * h * mdot, k3);
	for (i = 0; i < 6; i++)
		y[i] = x[i] + h * k3[i];
	deriv(d, y, m - h * mdot, k4);
	for (i = 0; i < 6; i++)
		x[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
}

static void coast(const SeParams *p, double *x, double *tau, double tau_end, double dt)
{
	Dyn d = {p, NULL, 0.0, 0.0, 0};
	while (*tau < tau_end - 1e-9) {
		double h = fmin(dt, tau_end - *tau);
		rk4(&d, x, 1.0, 0.0, h);
		*tau += h;
	}
}

/* the state at tau from the nearest checkpoint */
static void state_at(const SeParams *p, const SePlan *pl, double tau, double *x)
{
	int k = (int)floor(tau / (DT_COARSE * CK_EVERY));
	double t0;
	if (k < 0)
		k = 0;
	if (k >= pl->n_ck)
		k = pl->n_ck - 1;
	memcpy(x, ck[k], 6 * sizeof(double));
	t0 = k * DT_COARSE * CK_EVERY;
	coast(p, x, &t0, tau, 10.0);
}

/* range to go and heading error to the HAC exit, as sp_ent.c computes them */
static void range_dpsi(const SeParams *p, double lat, double lon, double chi, double *range, double *dpsi)
{
	double lat_t = p->rw_lat + p->x_hx * cos(p->rw_hdg) / RE_S, lon_t = p->rw_lon + p->x_hx * sin(p->rw_hdg) / (RE_S * cos(p->rw_lat));
	double dl = lon_t - lon, az;
	*range = RE_S * acos(clampd(sin(lat) * sin(lat_t) + cos(lat) * cos(lat_t) * cos(dl), -1.0, 1.0)) - p->r_taem;
	az = atan2(sin(dl) * cos(lat_t), cos(lat) * sin(lat_t) - sin(lat) * cos(lat_t) * cos(dl));
	*dpsi = atan2(sin(az - chi), cos(az - chi));
}

typedef struct {
	double f, tau_ig, t_bo, t_ei, t_glide, m_bo, ei_lat, ei_lon, ei_v, ei_gam, ei_range, ei_dpsi, glide_range, glide_predict, glide_v;
} Eval;

static void nav_of(const double *x, double tau, double *lat, double *lon, double *V, double *chi, double *gam, double *re)
{
	double ve[3], M[3][3], vn[3], h;
	int i;
	to_earth(x, x + 3, tau, re, ve);
	geodetic(re, lat, lon, &h);
	ned2ecef(*lat, *lon, M);
	for (i = 0; i < 3; i++)
		vn[i] = M[0][i] * ve[0] + M[1][i] * ve[1] + M[2][i] * ve[2];
	*V = norm3(vn);
	*chi = atan2(vn[1], vn[0]);
	*gam = asin(clampd(-vn[2] / *V, -1.0, 1.0));
}

/* burn at tau_ig, coast to the entry interface, pre-entry to the glide: f = range to go - predicted range there */
static void evaluate(const SeParams *p, const SdParams *sd, SePlan *pl, double mass, double tau_ig, Eval *e)
{
	double x[6], tau = tau_ig, m = mass, dvs = 0.0, mdot = sd->f_oms / (p->isp * G0), re[3], lat, lon, V, chi, gam;
	Dyn d = {p, sd, mass, sd->f_oms, 0};
	SeParams pb = *p;
	int n;
	pl->n_eval++;
	e->tau_ig = tau_ig;
	state_at(p, pl, tau_ig, x);
	for (n = 0; n < 4000 && dvs < p->dv_burn - 1e-6; n++) {           /* the burn, ended on the velocity change */
		double hh = fmin(1.0, (p->dv_burn - dvs) * m / sd->f_oms);
		rk4(&d, x, m, mdot, hh);
		dvs += sd->f_oms / (m - 0.5 * hh * mdot) * hh;
		m -= mdot * hh;
		tau += hh;
	}
	e->t_bo = tau;
	e->m_bo = m;
	d.thrust = 0.0;
	for (n = 0; n < 4000; n++) {                                       /* the coast to the entry interface */
		double xo[6], ho = height(x), hn;
		memcpy(xo, x, sizeof(xo));
		rk4(&d, x, m, 0.0, 5.0);
		hn = height(x);
		if (hn <= sd->h_ei) {                                          /* land on it */
			double fr = (ho - sd->h_ei) / (ho - hn);
			memcpy(x, xo, sizeof(xo));
			rk4(&d, x, m, 0.0, 5.0 * fr);
			tau += 5.0 * fr;
			break;
		}
		tau += 5.0;
	}
	e->t_ei = tau;
	nav_of(x, tau, &lat, &lon, &V, &chi, &gam, re);
	e->ei_lat = lat;
	e->ei_lon = lon;
	e->ei_v = V;
	e->ei_gam = gam;
	range_dpsi(p, lat, lon, chi, &e->ei_range, &e->ei_dpsi);
	d.aero = 1;
	d.mass = m;
	for (n = 0; n < 3000; n++) {                                       /* pre-entry, wings level, to the glide */
		double vr[3] = {x[3] + OMEGA_E * x[1], x[4] - OMEGA_E * x[0], x[5]}, Vr = norm3(vr), hdot = dot3(x, vr) / norm3(x), hh = height(x);
		double D = 0.5 * exp(interp(hh, sd->atm_h, sd->atm_lnrho, SE_N_ATM)) * Vr * Vr * p->sref * interp(Vr, p->v_tab, p->cd_tab, SE_N_V) / m;
		if (D > p->d_pre && hdot > p->hdot_pre && hh < p->h_pre)
			break;
		rk4(&d, x, m, 0.0, 1.0);
		tau += 1.0;
	}
	e->t_glide = tau;
	nav_of(x, tau, &lat, &lon, &V, &chi, &gam, re);
	{
		double dps, vrot = OMEGA_E * norm3(re) * cos(lat) * sin(chi);
		range_dpsi(p, lat, lon, chi, &e->glide_range, &dps);
		e->glide_v = V;
		pb.mass = m;                                                   /* the profile at the mass after the burn */
		e->glide_predict = SE_RangePredict(&pb, V, 1.0, vrot);
	}
	e->f = e->glide_range - e->glide_predict;
}

/* the ignition time for the pass at t_pass, by secant; 1 if solved with an acceptable geometry */
static int solve(const SeParams *p, const SdParams *sd, SePlan *pl, double mass, double t_pass, Eval *eb)
{
	Eval ea;
	SeParams pb = *p;
	double ta, tb, r_guess;
	int it;
	pb.mass = mass * exp(-p->dv_burn / (p->isp * G0));
	r_guess = SE_RangePredict(&pb, 7400.0, 1.0, 0.0) + 500e3;        /* range from the entry interface, roughly */
	ta = t_pass - r_guess / 7000.0 - 1900.0;                         /* burn to entry interface ~1900 s */
	if (ta < sd->t_min_lead)
		return 0;
	evaluate(p, sd, pl, mass, ta, &ea);
	tb = ta + ea.f / 7000.0;                                         /* ~7 km further per second of later ignition */
	if (tb < sd->t_min_lead)
		return 0;
	evaluate(p, sd, pl, mass, tb, eb);
	for (it = 0; it < 15 && fabs(eb->f) > 500.0; it++) {
		double tn;
		if (fabs(eb->f - ea.f) < 1.0)
			return 0;
		tn = tb - eb->f * (tb - ta) / (eb->f - ea.f);
		if (tn < sd->t_min_lead)
			return 0;
		ta = tb;
		ea = *eb;
		tb = tn;
		evaluate(p, sd, pl, mass, tb, eb);
	}
	return fabs(eb->f) <= 500.0 && fabs(eb->ei_dpsi) < 0.5 * PI;
}

void SD_Defaults(SdParams *d)
{
	/* ln(density [kg/m3]) at 40 ... 150 km: the 1976 standard atmosphere as the simulator's model gives it */
	static const double rho[SE_N_ATM] = {3.996e-3, 1.027e-3, 3.097e-4, 8.283e-5, 1.846e-5, 3.417e-6, 5.796e-7, 9.888e-8,
	                                     1.696e-8, 2.925e-9, 5.071e-10, 8.840e-11};
	int i;
	memset(d, 0, sizeof(*d));
	d->f_oms = 150.0;
	d->h_ei = 120e3;
	d->plan_days = 2.0;
	d->pass_km = 1500.0;
	d->dpsi_max = 10.0 * PI / 180.0;
	d->t_min_lead = 300.0;
	d->pass_no = -1;
	for (i = 0; i < SE_N_ATM; i++) {
		d->atm_h[i] = 40e3 + 10e3 * i;
		d->atm_lnrho[i] = log(rho[i]);
	}
}

void SD_Sizes(int *out)
{
	out[0] = (int)sizeof(SdParams);
	out[1] = (int)sizeof(SePlan);
}

int SE_PlanDeorbit(const SeParams *p, const SdParams *sd, const SeSensors *in, double mass, SePlan *pl)
{
	double re[3], M[3][3], ve[3], x[6], T[3], tau = 0.0, a_prev2 = 1e9, a_prev = 1e9, lat_t, lon_t, tn;
	Dyn d = {p, sd, mass, 0.0, 0};
	int i, k, n, n_steps = (int)(sd->plan_days * 86400.0 / DT_COARSE);
	memset(pl, 0, sizeof(*pl));
	pl->t_plan = in->t;
	pl->pass_no = -1;
	/* the navigated state, inertial (= Earth-fixed now, with the Earth's rotation added to the velocity) */
	ecef_of(in->lat, in->lon, in->h, re);
	ned2ecef(in->lat, in->lon, M);
	for (i = 0; i < 3; i++)
		ve[i] = M[i][0] * in->v_ned[0] + M[i][1] * in->v_ned[1] + M[i][2] * in->v_ned[2];
	x[0] = re[0];
	x[1] = re[1];
	x[2] = re[2];
	x[3] = ve[0] - OMEGA_E * re[1];
	x[4] = ve[1] + OMEGA_E * re[0];
	x[5] = ve[2];
	/* the target: the HAC exit */
	lat_t = p->rw_lat + p->x_hx * cos(p->rw_hdg) / RE_S;
	lon_t = p->rw_lon + p->x_hx * sin(p->rw_hdg) / (RE_S * cos(p->rw_lat));
	ecef_of(lat_t, lon_t, 0.0, T);
	tn = norm3(T);
	for (i = 0; i < 3; i++)
		T[i] /= tn;
	/* propagate the look-ahead window: checkpoints, and the passes (closest approaches of the ground track) */
	for (n = 0; n <= n_steps; n++) {
		double r_e[3], ang;
		if (n % CK_EVERY == 0 && pl->n_ck < SE_N_CK) {
			memcpy(ck[pl->n_ck], x, 6 * sizeof(double));
			pl->n_ck++;
		}
		to_earth(x, NULL, tau, r_e, NULL);
		ang = acos(clampd(dot3(r_e, T) / norm3(r_e), -1.0, 1.0));
		if (n >= 2 && a_prev < a_prev2 && a_prev <= ang && a_prev * RE_S / 1e3 < sd->pass_km && pl->n_pass < SE_N_PASS) {
			pl->t_pass[pl->n_pass] = tau - DT_COARSE;
			pl->pass_km[pl->n_pass] = a_prev * RE_S / 1e3;
			pl->pass_dpsi[pl->n_pass] = NAN;
			pl->pass_tig[pl->n_pass] = NAN;
			pl->n_pass++;
		}
		a_prev2 = a_prev;
		a_prev = ang;
		rk4(&d, x, mass, 0.0, DT_COARSE);
		tau += DT_COARSE;
	}
	/* the passes in time order: the first whose heading error at the entry interface is acceptable, or the
	 * pass_no-th that can still be reached (whatever its heading error) */
	for (i = 0, k = 0; i < pl->n_pass; i++) {
		Eval e;
		if (!solve(p, sd, pl, mass, pl->t_pass[i], &e))
			continue;
		pl->pass_dpsi[i] = e.ei_dpsi;
		pl->pass_tig[i] = e.tau_ig;
		if (sd->pass_no >= 0 ? k++ == sd->pass_no : fabs(e.ei_dpsi) <= sd->dpsi_max) {
			pl->ok = 1;
			pl->pass_no = i;
			pl->t_ig = in->t + e.tau_ig;
			pl->t_bo = in->t + e.t_bo;
			pl->t_ei = in->t + e.t_ei;
			pl->t_glide = in->t + e.t_glide;
			pl->mass_bo = e.m_bo;
			pl->ei_lat = e.ei_lat;
			pl->ei_lon = e.ei_lon;
			pl->ei_v = e.ei_v;
			pl->ei_gam = e.ei_gam;
			pl->ei_range = e.ei_range;
			pl->ei_dpsi = e.ei_dpsi;
			pl->glide_v = e.glide_v;
			pl->glide_range = e.glide_range;
			pl->glide_predict = e.glide_predict;
			break;
		}
	}
	return pl->ok;
}
