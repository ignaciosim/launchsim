/*
 * cap_gnc: the entry capsule's flight software (step 9). See cap_gnc.h for the overview and README chapter 12 for
 * the ideas behind each part.
 */
#include <math.h>
#include <string.h>

#include "cap_gnc.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ---- small vector helpers (row-major 3x3) ---- */
static double dot(const double *a, const double *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static double norm(const double *a) { return sqrt(dot(a, a)); }
static void cross(const double *a, const double *b, double *c)
{
	double t[3];
	t[0] = a[1] * b[2] - a[2] * b[1];
	t[1] = a[2] * b[0] - a[0] * b[2];
	t[2] = a[0] * b[1] - a[1] * b[0];
	memcpy(c, t, sizeof(t));
}
static void unit(const double *a, double *u)
{
	double n = norm(a);
	int i;
	for (i = 0; i < 3; i++)
		u[i] = n > 0.0 ? a[i] / n : 0.0;
}
static void mv(const double *C, const double *x, double *y)    /* y = C x */
{
	double t[3];
	int i;
	for (i = 0; i < 3; i++)
		t[i] = C[3 * i] * x[0] + C[3 * i + 1] * x[1] + C[3 * i + 2] * x[2];
	memcpy(y, t, sizeof(t));
}
static void mtv(const double *C, const double *x, double *y)   /* y = C' x */
{
	double t[3];
	int i;
	for (i = 0; i < 3; i++)
		t[i] = C[i] * x[0] + C[3 + i] * x[1] + C[6 + i] * x[2];
	memcpy(y, t, sizeof(t));
}
static double clamp(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }
static double wrap(double a)
{
	while (a > M_PI)
		a -= 2.0 * M_PI;
	while (a < -M_PI)
		a += 2.0 * M_PI;
	return a;
}
static void limit_norm(double *x, double m)
{
	double n = norm(x);
	int i;
	if (n > m)
		for (i = 0; i < 3; i++)
			x[i] *= m / n;
}

/* ---- the Earth and the atmosphere ---- */
static void gravity(const CapParams *p, const double *r, double *g)    /* point mass + J2, inertial */
{
	double rn = norm(r), z2 = r[2] * r[2] / (rn * rn), k = 1.5 * p->j2 * (p->re / rn) * (p->re / rn);
	double m = -p->mu / (rn * rn * rn);
	g[0] = m * r[0] * (1.0 + k * (1.0 - 5.0 * z2));
	g[1] = m * r[1] * (1.0 + k * (1.0 - 5.0 * z2));
	g[2] = m * r[2] * (1.0 + k * (3.0 - 5.0 * z2));
}

static double height(const CapParams *p, const double *r)   /* above the ellipsoid (radial; within metres) */
{
	double rn = norm(r), c2 = (r[0] * r[0] + r[1] * r[1]) / (rn * rn), e2 = 2.0 * p->flat - p->flat * p->flat;
	return rn - p->re * (1.0 - p->flat) / sqrt(1.0 - e2 * c2);
}

static void atmos(const CapParams *p, double h, double *rho, double *a)
{
	double x = clamp(h / 2500.0, 0.0, CAP_N_RHO - 1.000001);
	int i = (int)x;
	double w = x - i, lr;
	if (i >= CAP_N_RHO - 1)
		i = CAP_N_RHO - 2;
	lr = p->log_rho[i] + w * (p->log_rho[i + 1] - p->log_rho[i]);
	if (h > 2500.0 * (CAP_N_RHO - 1))      /* above the table: continue with its last scale height */
		lr = p->log_rho[CAP_N_RHO - 1] + (h - 2500.0 * (CAP_N_RHO - 1)) / 2500.0 * (p->log_rho[CAP_N_RHO - 1] - p->log_rho[CAP_N_RHO - 2]);
	*rho = exp(lr);
	*a = p->a_snd[i] + w * (p->a_snd[i + 1] - p->a_snd[i]);
}

static double cd_of(const CapParams *p, double mach)
{
	int i;
	if (mach <= p->cd_m[0])
		return p->cd[0];
	for (i = 0; i < CAP_N_CD - 1; i++)
		if (mach <= p->cd_m[i + 1])
			return p->cd[i] + (mach - p->cd_m[i]) / (p->cd_m[i + 1] - p->cd_m[i]) * (p->cd[i + 1] - p->cd[i]);
	return p->cd[CAP_N_CD - 1];
}

static void vrel_of(const CapParams *p, const double *r, const double *v, double *vr)   /* velocity relative to the air */
{
	vr[0] = v[0] + p->omega_e * r[1];
	vr[1] = v[1] - p->omega_e * r[0];
	vr[2] = v[2];
}

static void target_eci(const CapParams *p, double t, double *T)
{
	double e2 = 2.0 * p->flat - p->flat * p->flat, sl = sin(p->tgt_lat), cl = cos(p->tgt_lat);
	double N = p->re / sqrt(1.0 - e2 * sl * sl), th = p->theta0 + p->omega_e * t;
	double xe = (N + p->tgt_h) * cl * cos(p->tgt_lon), ye = (N + p->tgt_h) * cl * sin(p->tgt_lon);
	T[0] = cos(th) * xe - sin(th) * ye;
	T[1] = sin(th) * xe + cos(th) * ye;
	T[2] = (N * (1.0 - e2) + p->tgt_h) * sl;
}

/* local frame about the air-relative velocity: u = "up" perpendicular to it, e = to its right */
static void wind_frame(const double *r, const double *vr, double *vh, double *u, double *e)
{
	double rh[3], k;
	int i;
	unit(vr, vh);
	unit(r, rh);
	k = dot(rh, vh);
	for (i = 0; i < 3; i++)
		u[i] = rh[i] - k * vh[i];
	unit(u, u);
	cross(vh, u, e);
}

/* ---- the on-board predictor ---- */
typedef struct {
	double sigma0, sigma_f, V0, sgn, K;
	int drogue;
} Pcfg;

static void deriv(const CapParams *p, const Pcfg *q, const double *x, double *dx)
{
	double vr[3], vh[3], u[3], e[3], g[3], rho, a, Vr, D, L, sig, h;
	int i;
	vrel_of(p, x, x + 3, vr);
	Vr = norm(vr);
	h = height(p, x);
	atmos(p, h, &rho, &a);
	rho *= q->K;
	gravity(p, x, g);
	wind_frame(x, vr, vh, u, e);
	if (q->drogue) {
		D = 0.5 * rho * Vr * Vr * (cd_of(p, Vr / a) * p->sref + p->cds_drogue) / p->mass_cap;
		L = 0.0;
		sig = 0.0;
	} else {
		D = 0.5 * rho * Vr * Vr * cd_of(p, Vr / a) * p->sref / p->mass_cap;
		L = p->ld * D;
		if (Vr > p->v_f && q->V0 > p->v_f)
			sig = q->sigma0 + (q->sigma_f - q->sigma0) * (q->V0 - Vr) / (q->V0 - p->v_f);
		else
			sig = 0.0;               /* terminal phase: lift up */
	}
	for (i = 0; i < 3; i++) {
		dx[i] = x[3 + i];
		dx[3 + i] = g[i] - D * vh[i] + L * (cos(sig) * u[i] + q->sgn * sin(sig) * e[i]);
	}
}

double CAP_Predict(const CapParams *p, const double *r, const double *v, double t, double sigma0, double sgn, double K,
                   double *crossr, double *cross_land, double *lat, double *lon, double *tf)
{
	double x[6], k1[6], k2[6], k3[6], k4[6], tmp[6], vr[3], rh[3], hh[3], T[3], Th[3], xh[3], c[3], rho, a, dt;
	double tt = t, ang_t, ang_x, e2 = 2.0 * p->flat - p->flat * p->flat, th, xe, ye;
	Pcfg q;
	int i, n = 0;
	memcpy(x, r, 3 * sizeof(double));
	memcpy(x + 3, v, 3 * sizeof(double));
	vrel_of(p, r, v, vr);
	q.sigma0 = sigma0;
	q.sigma_f = p->sigma_f;
	q.V0 = norm(vr);
	q.sgn = sgn;
	q.K = K;
	q.drogue = 0;
	while (n++ < 4000) {
		double h = height(p, x);
		if (h < p->tgt_h + p->h_main)
			break;
		vrel_of(p, x, x + 3, vr);
		atmos(p, h, &rho, &a);
		if (!q.drogue && norm(vr) / a < p->mach_drogue && h < 60e3)
			q.drogue = 1;
		dt = h > 125e3 ? 10.0 : (q.drogue ? 2.0 * p->dt_pred : p->dt_pred);
		deriv(p, &q, x, k1);
		for (i = 0; i < 6; i++)
			tmp[i] = x[i] + 0.5 * dt * k1[i];
		deriv(p, &q, tmp, k2);
		for (i = 0; i < 6; i++)
			tmp[i] = x[i] + 0.5 * dt * k2[i];
		deriv(p, &q, tmp, k3);
		for (i = 0; i < 6; i++)
			tmp[i] = x[i] + dt * k3[i];
		deriv(p, &q, tmp, k4);
		for (i = 0; i < 6; i++)
			x[i] += dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
		tt += dt;
	}
	/* misses: angles in the current orbit plane (inertial), the target where it will be at landing */
	target_eci(p, tt, T);
	unit(r, rh);
	cross(r, v, hh);
	unit(hh, hh);
	unit(T, Th);
	unit(x, xh);
	cross(rh, Th, c);
	ang_t = atan2(dot(c, hh), dot(rh, Th));
	cross(rh, xh, c);
	ang_x = atan2(dot(c, hh), dot(rh, xh));
	if (crossr)                  /* the target's distance from the current plane (left positive) */
		*crossr = p->re * asin(clamp(dot(Th, hh), -1.0, 1.0));
	if (cross_land)              /* ... and from the predicted landing point */
		*cross_land = p->re * (asin(clamp(dot(Th, hh), -1.0, 1.0)) - asin(clamp(dot(xh, hh), -1.0, 1.0)));
	th = p->theta0 + p->omega_e * tt;
	xe = cos(th) * x[0] + sin(th) * x[1];
	ye = -sin(th) * x[0] + cos(th) * x[1];
	if (lat)
		*lat = atan2(x[2], (1.0 - e2) * sqrt(xe * xe + ye * ye));
	if (lon)
		*lon = atan2(ye, xe);
	if (tf)
		*tf = tt;
	return p->re * (ang_t - ang_x);
}

void CAP_Sizes(int *sz)
{
	sz[0] = (int)sizeof(CapSensors);
	sz[1] = (int)sizeof(CapCommands);
	sz[2] = (int)sizeof(CapParams);
	sz[3] = (int)sizeof(CapState);
}

/* ---- defaults ---- */
void CAP_Defaults(CapParams *p)
{
	int i;
	memset(p, 0, sizeof(*p));
	p->mu = 3.986004418e14;
	p->re = 6378137.0;
	p->j2 = 1.08263e-3;
	p->flat = 1.0 / 298.257223563;
	p->omega_e = 7.292115e-5;
	p->sep_delay = 30.0;
	p->mass_cap = 150.0;
	p->sref = M_PI * 0.45 * 0.45;
	p->ld = 0.247;
	p->vel_b[0] = cos(16.0 * M_PI / 180.0);
	p->vel_b[2] = sin(16.0 * M_PI / 180.0);
	p->lift_b[0] = -sin(16.0 * M_PI / 180.0);
	p->lift_b[2] = cos(16.0 * M_PI / 180.0);
	for (i = 0; i < CAP_N_CD; i++) {
		p->cd_m[i] = 1.0 + i;
		p->cd[i] = 1.47;
	}
	for (i = 0; i < CAP_N_RHO; i++) {             /* placeholder exponential atmosphere; the harness loads US 1976 */
		p->log_rho[i] = log(1.225) - 2500.0 * i / 7200.0;
		p->a_snd[i] = 300.0;
	}
	p->cds_drogue = 0.55 * M_PI * 0.8 * 0.8;
	p->cds_main = 0.8 * M_PI * 4.0 * 4.0;
	p->sigma_init = 65.0 * M_PI / 180.0;
	p->sigma_f = 65.0 * M_PI / 180.0;
	p->v_f = 900.0;
	p->g_start = 0.05 * 9.80665;
	p->db0 = 1000.0;
	p->db1 = 3.3;                    /* corridor: 1 km + 3.3 s x V (25 km at 7.4 km/s, 4 km at 0.9 km/s) */
	p->spin_rate = 10.0 * M_PI / 180.0;
	p->dt_guid = 1.0;
	p->dt_pred = 2.0;
	p->tau_rho = 5.0;
	p->mach_drogue = 1.6;
	p->p_main = 75000.0;
	p->h_main = 2500.0;
	p->guid_on = 1;
	p->k_att = 0.3;
	p->att_rate_max = 3.0 * M_PI / 180.0;
	p->k_rate = 1.5;
	p->bank_rate_max = 15.0 * M_PI / 180.0;
	p->k_bank = 1.0;
	p->rate_db = 0.3 * M_PI / 180.0;
	p->bank_db = 2.0 * M_PI / 180.0;
	p->jet_tmin = 0.01;
	p->rcs_wf = 0.1;
	p->nav_mode = 0;
}

void CAP_Init(CapState *st)
{
	memset(st, 0, sizeof(*st));
	RCS_Init(&st->rcs);
	st->K_rho = 1.0;
	st->bank_sign = 1.0;
	st->t_cut = -1.0;
}

/* ---- navigation ---- */
static void rot_apply(double *C, const double *a)   /* C <- C exp([a x]) (body rotation by the rotation vector a) */
{
	double th = norm(a), k[3], K[9], R[9], Cn[9], s, c;
	int i, j, m;
	if (th < 1e-12)
		return;
	for (i = 0; i < 3; i++)
		k[i] = a[i] / th;
	s = sin(th);
	c = 1.0 - cos(th);
	K[0] = 0.0; K[1] = -k[2]; K[2] = k[1];
	K[3] = k[2]; K[4] = 0.0; K[5] = -k[0];
	K[6] = -k[1]; K[7] = k[0]; K[8] = 0.0;
	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++) {
			double kk = 0.0;
			for (m = 0; m < 3; m++)
				kk += K[3 * i + m] * K[3 * m + j];
			R[3 * i + j] = (i == j) + s * K[3 * i + j] + c * kk;
		}
	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++)
			Cn[3 * i + j] = C[3 * i] * R[j] + C[3 * i + 1] * R[3 + j] + C[3 * i + 2] * R[6 + j];
	memcpy(C, Cn, sizeof(Cn));
}

static void navigate(CapState *st, const CapParams *p, const CapSensors *s, double dt)
{
	int i;
	if (p->nav_mode == 0 || st->mode < CAP_SEP || !st->init) {
		memcpy(st->r, s->r, sizeof(st->r));
		memcpy(st->v, s->v, sizeof(st->v));
		memcpy(st->C, s->Cbi, sizeof(st->C));
		memcpy(st->w, s->w, sizeof(st->w));
		if (p->nav_mode == 0)
			memcpy(st->fb, s->fb, sizeof(st->fb));
		else if (dt > 0.0)
			for (i = 0; i < 3; i++)
				st->fb[i] = s->dv[i] / dt;
		st->init = 1;
		return;
	}
	/* strapdown: attitude from the angle increments, velocity from the velocity increments plus gravity */
	if (dt > 0.0) {
		double half[3], Ch[9], dvi[3], g[3], v0[3];
		for (i = 0; i < 3; i++) {
			half[i] = 0.5 * s->dth[i];
			st->w[i] = s->dth[i] / dt;
			st->fb[i] = s->dv[i] / dt;
		}
		memcpy(Ch, st->C, sizeof(Ch));
		rot_apply(Ch, half);
		mv(Ch, s->dv, dvi);
		rot_apply(st->C, s->dth);
		gravity(p, st->r, g);
		memcpy(v0, st->v, sizeof(v0));
		for (i = 0; i < 3; i++) {
			st->v[i] += dvi[i] + g[i] * dt;
			st->r[i] += 0.5 * (v0[i] + st->v[i]) * dt;
		}
	}
}

/* ---- attitude ---- */
static void rotvec_of(const double *R, double *a)    /* rotation vector of a rotation matrix */
{
	double c = clamp(0.5 * (R[0] + R[4] + R[8] - 1.0), -1.0, 1.0), th = acos(c), s = sin(th);
	int i;
	if (s > 1e-3) {
		a[0] = (R[7] - R[5]) / (2.0 * s) * th;
		a[1] = (R[2] - R[6]) / (2.0 * s) * th;
		a[2] = (R[3] - R[1]) / (2.0 * s) * th;
	} else if (c > 0.0) {
		a[0] = 0.5 * (R[7] - R[5]);
		a[1] = 0.5 * (R[2] - R[6]);
		a[2] = 0.5 * (R[3] - R[1]);
	} else {                     /* half a turn: the axis from the diagonal */
		int k = R[0] > R[4] ? (R[0] > R[8] ? 0 : 2) : (R[4] > R[8] ? 1 : 2);
		double ax[3];
		for (i = 0; i < 3; i++)
			ax[i] = (i == k) ? sqrt(0.5 * (R[4 * k] + 1.0)) : 0.5 * R[3 * k + i] / sqrt(0.5 * (R[4 * k] + 1.0));
		for (i = 0; i < 3; i++)
			a[i] = ax[i] * th;
	}
}

static void entry_attitude(const CapParams *p, const double *r, const double *vr, double sigma, double *Cd)
{
	double vh[3], u[3], e[3], l[3], n[3], nb[3], A[9], B[9];
	int i, j;
	wind_frame(r, vr, vh, u, e);
	for (i = 0; i < 3; i++)
		l[i] = cos(sigma) * u[i] + sin(sigma) * e[i];
	cross(vh, l, n);
	cross(p->vel_b, p->lift_b, nb);
	for (i = 0; i < 3; i++) {
		A[3 * i] = vh[i]; A[3 * i + 1] = l[i]; A[3 * i + 2] = n[i];
		B[3 * i] = p->vel_b[i]; B[3 * i + 1] = p->lift_b[i]; B[3 * i + 2] = nb[i];
	}
	for (i = 0; i < 3; i++)          /* Cd = A B' */
		for (j = 0; j < 3; j++)
			Cd[3 * i + j] = A[3 * i] * B[3 * j] + A[3 * i + 1] * B[3 * j + 1] + A[3 * i + 2] * B[3 * j + 2];
}

static double bank_of(const CapParams *p, const double *r, const double *vr, const double *C)
{
	double vh[3], u[3], e[3], l[3], k;
	int i;
	wind_frame(r, vr, vh, u, e);
	mv(C, p->lift_b, l);
	k = dot(l, vh);
	for (i = 0; i < 3; i++)
		l[i] -= k * vh[i];
	return atan2(dot(l, e), dot(l, u));
}

static void rcs_cfg(const CapParams *p, LvRcsCfg *c)
{
	memset(c, 0, sizeof(*c));
	memcpy(c->pos, p->jet_pos, sizeof(c->pos));
	memcpy(c->dir, p->jet_dir, sizeof(c->dir));
	memcpy(c->F, p->jet_F, sizeof(c->F));
	c->tmin = p->jet_tmin;
	c->wf = p->rcs_wf;
}

/* ---- entry guidance: correct the bank magnitude so the predicted landing falls on the target ---- */
static void guidance(CapState *st, const CapParams *p, double t, CapCommands *c)
{
	double sa, sb, fa, fb, sn, fn = 0.0, cr = 0.0, lat = 0.0, lon = 0.0, tf = 0.0, vr[3], db;
	int it = 0, sat = 0;
	if (!st->have_sigma) {
		st->sigma0 = fabs(p->sigma_init);
		st->have_sigma = 1;
	}
	sa = st->sigma0;
	fa = CAP_Predict(p, st->r, st->v, t, sa, st->bank_sign, st->K_rho, &cr, NULL, &lat, &lon, &tf);
	sb = sa < M_PI - 0.2 ? sa + 0.1 : sa - 0.1;
	fb = CAP_Predict(p, st->r, st->v, t, sb, st->bank_sign, st->K_rho, &cr, NULL, &lat, &lon, &tf);
	sn = sb;
	fn = fb;
	while (it++ < 8 && fabs(fn) > 300.0 && fabs(fb - fa) > 1e-6) {
		sn = clamp(sb - fb * (sb - sa) / (fb - fa), 0.0, M_PI);
		fn = CAP_Predict(p, st->r, st->v, t, sn, st->bank_sign, st->K_rho, &cr, NULL, &lat, &lon, &tf);
		if ((sn <= 0.0 && fn > 0.0) || (sn >= M_PI && fn < 0.0)) {    /* target out of reach on that side */
			sat = 1;
			break;
		}
		sa = sb;
		fa = fb;
		sb = sn;
		fb = fn;
	}
	st->sigma0 = sn;
	/* lateral: the bank's sideways lift pushes the plane of flight toward one side; reverse it when the target lies
	 * outside the corridor on the other side (the corridor narrows with speed, so the reversals converge) */
	vrel_of(p, st->r, st->v, vr);
	db = p->db0 + p->db1 * norm(vr);
	{   /* the target's crossrange from the plane of the Earth-relative velocity, both where they are now */
		double T[3], hr[3];
		target_eci(p, t, T);
		unit(T, T);
		cross(st->r, vr, hr);
		unit(hr, hr);
		cr = p->re * asin(clamp(dot(T, hr), -1.0, 1.0));
	}
	if (st->bank_sign > 0.0 && cr > db) {
		st->bank_sign = -1.0;
		st->n_rev++;
	} else if (st->bank_sign < 0.0 && cr < -db) {
		st->bank_sign = 1.0;
		st->n_rev++;
	}
	c->range_err = fn;
	c->cross = cr;
	c->cross_db = db;
	c->pred_lat = lat;
	c->pred_lon = lon;
	c->pred_tf = tf;
	c->guid_iter = it;
	c->guid_sat = sat;
}

/* ---- one frame ---- */
void CAP_Step(CapState *st, const CapParams *p, const CapSensors *s, CapCommands *c)
{
	double dt = st->init ? s->t - st->t_prev : 0.0, wc[3] = {0.0, 0.0, 0.0}, M[3] = {0.0, 0.0, 0.0}, vr[3], Vr, rho, a;
	double a_aero, Cd[9], R[9], e[3], x_i[3], xb[3] = {1.0, 0.0, 0.0}, ax[3], h;
	int i, j, jets = 1, set;
	LvRcsCfg rc;

	memset(c->jet_on, 0, sizeof(c->jet_on));
	navigate(st, p, s, dt);
	st->t_prev = s->t;
	vrel_of(p, st->r, st->v, vr);
	Vr = norm(vr);
	h = height(p, st->r);
	atmos(p, h, &rho, &a);
	a_aero = norm(st->fb);

	/* ---- sequencing ---- */
	switch (st->mode) {
	case CAP_COAST:
		if (s->t >= p->t_ig) {
			st->mode = CAP_BURN;
			st->t_mode = s->t;
			st->dv_meas = 0.0;
		}
		break;
	case CAP_BURN:
		st->dv_meas += a_aero * dt;          /* sensed acceleration: the engine's (no air up here) */
		if (st->dv_meas >= p->dv_cmd || s->prop <= 0.01) {
			st->mode = CAP_SEP;
			st->t_mode = s->t;
			st->t_cut = s->t;
		}
		break;
	case CAP_SEP:
		if (s->t - st->t_cut >= p->sep_delay + 5.0) {
			st->mode = CAP_EXO;
			st->t_mode = s->t;
			st->bank_sign = p->sigma_init < 0.0 ? -1.0 : 1.0;   /* the planned side */
		}
		break;
	case CAP_EXO:
		if (a_aero > p->g_start) {
			st->mode = CAP_ENTRY;
			st->t_mode = s->t;
			st->t_guid = -1e9;
		}
		break;
	case CAP_ENTRY:
		if (Vr < p->v_f) {
			st->mode = CAP_TERMINAL;
			st->t_mode = s->t;
		}
		break;
	case CAP_TERMINAL:
		if (Vr / a < p->mach_drogue) {
			st->mode = CAP_DROGUE;
			st->t_mode = s->t;
		}
		break;
	case CAP_DROGUE:
		if (s->p_static > p->p_main) {
			st->mode = CAP_MAIN;
			st->t_mode = s->t;
		}
		break;
	default:
		break;
	}

	/* ---- density estimate: measured aerodynamic acceleration vs the model's ---- */
	if (st->mode >= CAP_EXO && st->mode <= CAP_TERMINAL && a_aero > p->g_start && dt > 0.0) {
		double a_mod = 0.5 * rho * Vr * Vr * cd_of(p, Vr / a) * p->sref / p->mass_cap * sqrt(1.0 + p->ld * p->ld);
		double k = clamp(a_aero / a_mod, 0.3, 3.0);
		st->K_rho += (k - st->K_rho) * fmin(1.0, dt / p->tau_rho);
	}

	/* ---- guidance ---- */
	if (st->mode == CAP_ENTRY && p->guid_on == 1 && s->t - st->t_guid >= p->dt_guid) {
		st->t_guid = s->t;
		guidance(st, p, s->t, c);
	}
	if (p->guid_on == 2 && st->mode >= CAP_ENTRY && st->mode <= CAP_TERMINAL)    /* ballistic: roll steadily */
		st->bank_cmd = wrap(st->bank_cmd + p->spin_rate * dt);
	else if (st->mode == CAP_EXO || st->mode == CAP_ENTRY)
		st->bank_cmd = st->bank_sign * (p->guid_on == 1 && st->have_sigma ? st->sigma0 : fabs(p->sigma_init));
	else if (st->mode == CAP_TERMINAL)
		st->bank_cmd = 0.0;

	/* ---- attitude ---- */
	c->att_err = 0.0;
	switch (st->mode) {
	case CAP_COAST:
	case CAP_BURN:
		if (s->t > p->t_ig - 900.0) {        /* turn the stack onto the burn direction */
			mv(st->C, xb, x_i);
			cross(x_i, p->u_burn, e);
			c->att_err = atan2(norm(e), dot(x_i, p->u_burn));
			if (norm(e) > 1e-9) {
				unit(e, e);
				for (i = 0; i < 3; i++)
					e[i] *= c->att_err;
				mtv(st->C, e, wc);
				for (i = 0; i < 3; i++)
					wc[i] *= p->k_att;
				wc[0] = 0.0;                  /* roll is free: just damp it */
				limit_norm(wc, p->att_rate_max);
			}
		}
		break;
	case CAP_SEP:
		jets = s->t - st->t_cut >= p->sep_delay + 1.0;   /* jets quiet while the bus backs away */
		break;
	case CAP_EXO:                              /* heat shield forward at trim, lift at the initial bank */
		entry_attitude(p, st->r, vr, st->bank_cmd, Cd);
		for (i = 0; i < 3; i++)            /* R = C' Cd: from the current to the desired attitude, body axes */
			for (j = 0; j < 3; j++)
				R[3 * i + j] = st->C[i] * Cd[j] + st->C[3 + i] * Cd[3 + j] + st->C[6 + i] * Cd[6 + j];
		rotvec_of(R, ax);
		c->att_err = norm(ax);
		for (i = 0; i < 3; i++)
			wc[i] = p->k_att * ax[i];
		limit_norm(wc, p->att_rate_max);
		break;
	case CAP_ENTRY:
	case CAP_TERMINAL: {                       /* roll about the airflow to the commanded bank; damp the rest */
		double bank = bank_of(p, st->r, vr, st->C), err = wrap(st->bank_cmd - bank), rate, vh[3], wi[3];
		c->bank = bank;
		c->att_err = err;
		rate = fabs(err) < p->bank_db ? 0.0 : clamp(p->k_bank * err, -p->bank_rate_max, p->bank_rate_max);
		unit(vr, vh);
		for (i = 0; i < 3; i++)
			wi[i] = rate * vh[i];
		mtv(st->C, wi, wc);
		break;
	}
	default:
		jets = 0;                              /* under the parachutes */
	}
	if (jets) {
		double dw[3];
		for (i = 0; i < 3; i++)
			dw[i] = wc[i] - st->w[i];
		if (norm(dw) > p->rate_db)
			for (i = 0; i < 3; i++)
				M[i] = s->inertia[i] * p->k_rate * dw[i];
		rcs_cfg(p, &rc);
		set = st->mode < CAP_SEP || (st->mode == CAP_SEP && s->t - st->t_cut < p->sep_delay) ? 0 : 1;
		RCS_Step(&st->rcs, &rc, set, 0, s->t, dt, M, s->cg_x, s->inertia, st->w, c->jet_on, &st->fdir);
	}

	/* ---- outputs ---- */
	c->mode = st->mode;
	c->engine_on = st->mode == CAP_BURN;
	c->sep = st->mode >= CAP_SEP && s->t - st->t_cut >= p->sep_delay;
	c->drogue = st->mode >= CAP_DROGUE;
	c->main_chute = st->mode >= CAP_MAIN;
	c->jet_latch = 0;
	memcpy(c->M_dem, M, sizeof(M));
	c->dv_meas = st->dv_meas;
	c->aero_g = a_aero / 9.80665;
	c->K_rho = st->K_rho;
	c->bank_cmd = st->bank_cmd;
	c->sigma0 = st->sigma0;
	c->n_rev = st->n_rev;
	c->mach_est = Vr / a;
	c->h_nav = h;
	memcpy(c->nav_r, st->r, sizeof(st->r));
	memcpy(c->nav_v, st->v, sizeof(st->v));
	memcpy(c->nav_Cbi, st->C, sizeof(st->C));
}
