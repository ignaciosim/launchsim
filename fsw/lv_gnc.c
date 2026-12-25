/* lv_gnc: see lv_gnc.h */
#include <math.h>
#include <string.h>
#include "lv_gnc.h"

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

/* Powered Explicit Guidance (in-plane, linear-tangent radial steering) to (rT, vr = 0, vT): updates A, B, T. */
static void peg_update(LvState *st, const LvParams *p, double r, double vr, double vt, double a, double ve)
{
	double tau = ve / a, T = st->T, b0, b1, c0, c1, det, A, B, h, hT, dh, rm, C, CT, aT, fr, frT, frd, ft, ftd, ftdd, dv;
	int it;
	if (!st->peg_ok || T <= 0.0) {             /* first guess from the speed still to gain */
		dv = sqrt((st->vT - vt) * (st->vT - vt) + vr * vr);
		T = tau * (1.0 - exp(-dv / ve));
	}
	A = st->A; B = st->B;
	for (it = 0; it < 5; it++) {
		T = clamp(T, 1.0, 0.98 * tau);
		b0 = -ve * log(1.0 - T / tau);
		b1 = b0 * tau - ve * T;
		c0 = b0 * T - b1;
		c1 = c0 * tau - ve * T * T / 2.0;
		det = b0 * c1 - b1 * c0;
		if (fabs(det) < 1e-9)
			break;
		/* [b0 b1; c0 c1] [A; B] = [-vr; rT - r - vr T] */
		A = ((-vr) * c1 - b1 * (st->rT - r - vr * T)) / det;
		B = (b0 * (st->rT - r - vr * T) - c0 * (-vr)) / det;
		/* time to go from the angular momentum still to gain */
		h = r * vt;
		hT = st->rT * st->vT;
		dh = hT - h;
		rm = 0.5 * (r + st->rT);
		C = (p->mu / (r * r) - vt * vt / r) / a;
		aT = a / (1.0 - T / tau);
		CT = (p->mu / (st->rT * st->rT) - st->vT * st->vT / st->rT) / aT;
		fr = A + C;
		frT = A + B * T + CT;
		frd = (frT - fr) / T;
		ft = 1.0 - fr * fr / 2.0;
		ftd = -fr * frd;
		ftdd = -frd * frd / 2.0;
		dv = dh / rm + ve * T * (ftd + ftdd * tau) + ftdd * ve * T * T / 2.0;
		dv /= (ft + ftd * tau + ftdd * tau * tau);
		if (!(dv > 0.0))
			break;
		T = tau * (1.0 - exp(-dv / ve));
	}
	if (isfinite(A) && isfinite(B) && isfinite(T)) {
		st->A = A; st->B = B; st->T = T;
		st->peg_ok = 1;
	}
}

/* attitude: put body x on d (inertial); roll body y on the plane normal. Gimbal and reaction-jet commands. */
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

void LV_Step(void *state, const LvParams *p, const LvSensors *s, LvCommands *c)
{
	LvState *st = (LvState *)state;
	double r_hat[3], h_hat[3], r, vr, vt, a, k, vair[3], d[3], fn, fr, ft, C, hv[3], vg[3], v2, sma, ev[3], e, cE, sE, M, ra, dv, tb;
	int eng, i;
	unit(s->r, r_hat);
	cross(st->n, r_hat, h_hat);              /* downrange horizontal in the target plane */
	unit(h_hat, h_hat);
	r = norm(s->r);
	vr = dot(s->v, r_hat);
	vt = dot(s->v, h_hat);
	c->vn = dot(s->v, st->n);
	c->tgo = 0.0;
	c->throttle[0] = c->throttle[1] = c->throttle[2] = 0.0;
	if (s->thrust[0] > st->thrust1_max)
		st->thrust1_max = s->thrust[0];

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
		c->throttle[0] = 1.0;
		memcpy(c->dcmd, r_hat, sizeof(r_hat));
		if (s->t - st->t_release >= p->kick_t) {
			st->t_kick = s->t;
			st->mode = LV_KICK;
		}
		break;
	case LV_KICK:
		c->throttle[0] = 1.0;
		k = clamp((s->t - st->t_kick) * p->kick_rate, 0.0, p->kick_deg) * DEG;
		comb(cos(k), r_hat, sin(k), st->kick_dir, c->dcmd);
		/* hand over to the gravity turn once the air-relative velocity has followed the kick */
		to_inertial(s->Cbi, s->vab, vair);
		unit(vair, vair);
		if (k >= p->kick_deg * DEG && acos(clamp(dot(vair, r_hat), -1.0, 1.0)) >= k)
			st->mode = LV_GRAVITY_TURN;
		break;
	case LV_GRAVITY_TURN:
		c->throttle[0] = 1.0;
		to_inertial(s->Cbi, s->vab, vair);
		unit(vair, c->dcmd);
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
			st->peg_ok = 0;
			st->t_upd = -1e9;
		}
		break;
	case LV_PEG:
		c->throttle[1] = 1.0;
		a = norm(s->fb);
		if (a < 0.5)                           /* engine still building up thrust: hold */
			a = s->thrust[1] / s->mass;
		if (a > 0.5) {
			if (s->t - st->t_upd >= p->peg_cycle && (!st->peg_ok || st->T - (s->t - st->t_upd) > p->peg_freeze)) {
				/* the target plane: through the current position with the target inclination */
				plane_through(s->r, p->target_incl * DEG, p->southward, d, st->n);
				comb(st->roll_sign, st->n, 0.0, st->n, st->nroll);
				cross(st->n, r_hat, h_hat);
				unit(h_hat, h_hat);
				vt = dot(s->v, h_hat);
				c->vn = dot(s->v, st->n);
				peg_update(st, p, r, vr, vt, a, p->ve[1]);
				if (st->use_kick && st->peg_ok) {
					/* predicted insertion state (target perigee, ahead along the plane by the downrange still to
					 * fly), coasted with J2 to apogee: move the aim point by the miss, rebuild the target speed */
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
			C = (p->mu / (r * r) - vt * vt / r) / a;
			fr = clamp(st->A + st->B * (s->t - st->t_upd) + C, -0.9, 0.9);
			c->tgo = st->t_cut - s->t;
			fn = clamp(-c->vn / (a * (c->tgo > 10.0 ? c->tgo : 10.0)), -p->fn_max, p->fn_max);
			ft = sqrt(clamp(1.0 - fr * fr - fn * fn, 0.0, 1.0));
			for (i = 0; i < 3; i++)
				d[i] = fr * r_hat[i] + ft * h_hat[i] + fn * st->n[i];
			unit(d, c->dcmd);
			memcpy(st->hold, c->dcmd, sizeof(st->hold));
		} else
			memcpy(c->dcmd, st->hold, sizeof(st->hold));
		if (!st->fairing_done && s->alt > p->fairing_alt && s->qbar < p->fairing_qbar)
			st->fairing_done = 1;
		if ((st->peg_ok && s->t >= st->t_cut)                                            /* predicted cutoff */
		    || (st->peg_ok && s->t - st->t_upd > 2.0 && s->thrust[1] < 1.0 && a < 0.5)) {   /* propellant out */
			c->throttle[1] = 0.0;
			st->t_cut2 = s->t;
			st->mode = st->use_kick ? LV_SEP2 : LV_ORBIT;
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
