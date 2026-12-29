/* sp_ent.c -- the spaceplane's hypersonic entry flight software (step 13). See sp_ent.h. */
#include <math.h>
#include <string.h>
#include "sp_ent.h"

#define PI 3.14159265358979323846
#define D2R (PI / 180.0)
#define RE 6371000.0           /* spherical Earth for the range to go [m] */
#define MU 3.986004418e14
#define G0 9.80665
#define OMEGA_E 7.292115e-5    /* Earth's rotation [rad/s] */

static double clampd(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }
static double wrap(double a) { return atan2(sin(a), cos(a)); }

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

static double smooth(double x, const double *e)     /* 0 below e[0], 1 above e[1], smoothstep between */
{
	double u = clampd((x - e[0]) / (e[1] - e[0]), 0.0, 1.0);
	return u * u * (3.0 - 2.0 * u);
}

/* ---------------- the reference drag profile ---------------- */
static double d_shape(const SeParams *p, double v, double k, double vrot)
{
	double ld = interp(v, p->v_tab, p->ld_tab, SE_N_V), cd = interp(v, p->v_tab, p->cd_tab, SE_N_V);
	double r = RE + 60e3, geff = fmax(MU / (r * r) - (v + vrot) * (v + vrot) / r, p->g_min);
	/* vrot: the Earth's rotation along the track. g_min: near orbital speed the equilibrium glide would be far above
	 * where the first pull-up leaves the vehicle (it would have to climb); the profile does not ask for less drag */
	double d = k * fmin(geff / (ld * cos(p->sig0)), p->d_c);
	double rho_q = pow(p->q_max / (p->k_sg * v * v * v), 2.0) * p->r_nose;   /* density at which the nose sees q_max */
	double dq = 0.5 * rho_q * v * v * p->sref * cd / p->mass, dqb = p->qbar_max * p->sref * cd / p->mass;
	double dn = p->n_max * G0 / sqrt(1.0 + ld * ld);
	return fmin(fmin(d, dqb), fmin(dq, dn));
}

static double d_taem(const SeParams *p)
{
	return p->qbar_T * p->sref * interp(p->v_end, p->v_tab, p->cd_tab, SE_N_V) / p->mass;
}

static double d_ref_k(const SeParams *p, double v, double k, double vrot)   /* the profile for factor k, transition included */
{
	double d1, dt, f;
	if (v >= p->v_tr)
		return d_shape(p, v, k, vrot);
	d1 = d_shape(p, p->v_tr, k, vrot);
	dt = d_taem(p);
	f = (v * v - p->v_end * p->v_end) / (p->v_tr * p->v_tr - p->v_end * p->v_end);
	return dt + (d1 - dt) * clampd(f, 0.0, 1.0);
}

double SE_RangePredict(const SeParams *p, double v, double k, double vrot)
{
	int n = 40, i;
	double r = 0.0, h = (v - p->v_end) / n;
	if (v <= p->v_end)
		return 0.0;
	for (i = 0; i <= n; i++) {
		double vi = p->v_end + i * h, w = (i == 0 || i == n) ? 0.5 : 1.0;
		r += w * vi / d_ref_k(p, vi, k, vrot) * h;
	}
	return r;
}

/* transition: drag linear in kinetic energy E from here to the TAEM drag DT at v_end covers
 * R = dE ln(D/DT) / (D - DT); solve for D */
static double d_trans(const SeParams *p, double v, double range)
{
	double dt = d_taem(p), de = 0.5 * (v * v - p->v_end * p->v_end), lo = 0.2 * dt, hi = 4.0 * dt;
	int i;
	for (i = 0; i < 40; i++) {
		double m = 0.5 * (lo + hi);
		double f = fabs(m - dt) > 1e-6 ? de * log(m / dt) / (m - dt) : de / dt;
		if (f > range)
			lo = m;
		else
			hi = m;
	}
	return 0.5 * (lo + hi);
}

/* ---------------- interface ---------------- */
void SE_Sizes(int *out)
{
	out[0] = (int)sizeof(SeSensors);
	out[1] = (int)sizeof(SeCommands);
	out[2] = (int)sizeof(SeParams);
	out[3] = (int)sizeof(SeState);
}

void SE_Defaults(SeParams *p)
{
	int i, j;
	memset(p, 0, sizeof(*p));
	p->jet_f = 5.0;
	p->x_hx = -9000.0;
	p->r_taem = 109e3;
	p->sig0 = 40.0 * D2R;
	p->d_c = 6.0;
	p->v_tr = 1500.0;
	p->v_end = 760.0;
	p->qbar_T = 6000.0;
	p->q_max = 110e4;            /* nose heating rate the profile is capped at [W/m^2] */
	p->k_sg = 1.7415e-4;         /* Sutton-Graves */
	p->r_nose = 0.10;
	p->n_max = 2.5;
	p->qbar_max = 8000.0;
	p->g_min = 1.0;
	p->tr_lo = 0.6;
	p->tr_hi = 1.5;
	p->ki_drag = 0.01;
	p->i_drag_max = 20.0;
	p->ki_w = 0.5;
	p->tau_i_max = 100.0;
	p->h_scale = 7200.0;
	p->wn = 0.04;
	p->zeta = 0.7;
	p->d_pre = 0.5;
	p->hdot_pre = -20.0;
	p->k_lo = 0.3;
	p->k_hi = 3.0;
	p->sig_max = 80.0 * D2R;
	p->db_hi = 10.0 * D2R;
	p->db_lo = 17.5 * D2R;
	p->v_db_hi = 5000.0;
	p->v_db_lo = 1000.0;
	p->dt_guid = 1.0;
	p->alpha_rate = 0.5 * D2R;
	p->k_sig = 0.5;
	p->sigdot_max = 5.0 * D2R;
	p->k_alpha = 0.5;
	p->ki_alpha = 0.05;
	p->k_beta = 0.5;
	p->k_w[0] = p->k_w[1] = p->k_w[2] = 1.0;
	p->q_roll[0] = 300.0;
	p->q_roll[1] = 700.0;
	p->q_pitch[0] = 700.0;
	p->q_pitch[1] = 1300.0;
	p->isp = 320.0;
	p->h_pre = 100e3;
	p->k_att = 0.2;
	p->w_slew = 2.0 * D2R;
	p->att_db = 3.0 * D2R;
	p->db_rate = 0.3 * D2R;
	p->t_min_on = 0.004;
	p->da_max = 15.0;
	for (i = 0; i < 6; i++)
		for (j = 0; j < 4; j++)
			p->grp[i][j] = -1;
}

void SE_Init(SeState *s)
{
	memset(s, 0, sizeof(*s));
	s->mode = SE_PRE;                              /* ORBIT instead if a burn is uplinked (first step) */
	s->side = 1.0;
	s->k = 1.0;
	s->t_guid = -1e9;
	s->t_prev = -1.0;
}

/* slew: the body rate that turns the body toward a desired attitude (desired x and z axes in NED), about the
 * eigenaxis, at k x angle up to wmax; returns the angle left [rad]. C: body -> NED */
static double slew(double C[3][3], const double *xd, const double *zd, double k, double wmax, double *wc)
{
	double yd[3] = {zd[1] * xd[2] - zd[2] * xd[1], zd[2] * xd[0] - zd[0] * xd[2], zd[0] * xd[1] - zd[1] * xd[0]};
	double R[3][3], q0, q[3], n, ang;
	int i;
	for (i = 0; i < 3; i++) {                       /* R = C^T D: the desired axes in body coordinates (columns) */
		R[i][0] = C[0][i] * xd[0] + C[1][i] * xd[1] + C[2][i] * xd[2];
		R[i][1] = C[0][i] * yd[0] + C[1][i] * yd[1] + C[2][i] * yd[2];
		R[i][2] = C[0][i] * zd[0] + C[1][i] * zd[1] + C[2][i] * zd[2];
	}
	q0 = 0.5 * sqrt(fmax(1.0 + R[0][0] + R[1][1] + R[2][2], 0.0));
	if (q0 > 0.1) {
		q[0] = (R[2][1] - R[1][2]) / (4.0 * q0);
		q[1] = (R[0][2] - R[2][0]) / (4.0 * q0);
		q[2] = (R[1][0] - R[0][1]) / (4.0 * q0);
	} else {                                        /* near 180 deg: the axis from the largest diagonal term */
		int a = (R[0][0] >= R[1][1] && R[0][0] >= R[2][2]) ? 0 : (R[1][1] >= R[2][2] ? 1 : 2), b = (a + 1) % 3, c = (a + 2) % 3;
		double qa = 0.5 * sqrt(fmax(1.0 + R[a][a] - R[b][b] - R[c][c], 1e-12));
		q[a] = qa;
		q[b] = (R[b][a] + R[a][b]) / (4.0 * qa);
		q[c] = (R[c][a] + R[a][c]) / (4.0 * qa);
		q0 = (R[c][b] - R[b][c]) / (4.0 * qa);
		if (q0 < 0.0) {
			q0 = -q0;
			for (i = 0; i < 3; i++)
				q[i] = -q[i];
		}
	}
	n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
	ang = 2.0 * atan2(n, q0);
	for (i = 0; i < 3; i++)
		wc[i] = n > 1e-9 ? q[i] / n * fmin(k * ang, wmax) : 0.0;
	return ang;
}

static void unit(double *a)
{
	double n = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
	if (n > 1e-12) {
		a[0] /= n;
		a[1] /= n;
		a[2] /= n;
	}
}

static void jets(SeState *s, const SeParams *p, const double *tj, const double *ew, double dt, double *on)
{
	int ax, j;
	for (j = 0; j < SE_N_JET; j++)
		on[j] = 0.0;
	for (ax = 0; ax < 3; ax++) {
		int g = 2 * ax + (tj[ax] < 0.0), go = 2 * ax + (tj[ax] >= 0.0), pr;
		double cap = 0.0;
		if (fabs(ew[ax]) < p->db_rate) {          /* inside the rate deadband: no firing on this axis */
			s->resid[2 * ax] = s->resid[2 * ax + 1] = 0.0;
			continue;
		}
		s->resid[go] = 0.0;
		s->resid[g] += fabs(tj[ax]) * dt;
		for (pr = 0; pr < 2; pr++) {               /* primary pair, then the second pair */
			int a = p->grp[g][2 * pr], b = p->grp[g][2 * pr + 1];
			double tq, t_on;
			if (a < 0 || b < 0)
				continue;
			tq = fabs(p->jet_m[a][ax] + p->jet_m[b][ax]);
			cap += tq * dt;
			if (tq <= 0.0 || s->resid[g] < tq * p->t_min_on)
				break;
			t_on = fmin(s->resid[g] / tq, dt);
			on[a] += t_on;
			on[b] += t_on;
			s->resid[g] -= tq * t_on;
			if (t_on < dt)
				break;
		}
		s->resid[g] = fmin(s->resid[g], cap);      /* no wind-up beyond one cycle of full authority */
	}
	for (j = 0; j < SE_N_JET; j++)
		on[j] = fmin(on[j], dt);
}

void SE_Step(SeState *s, const SeParams *p_in, const SeSensors *in, SeCommands *out)
{
	SeParams pm = *p_in;                           /* the parameters, with the current mass estimate */
	const SeParams *p = &pm;
	double dt = s->t_prev < 0.0 ? 1.0 / 60.0 : clampd(in->t - s->t_prev, 1e-4, 0.1);
	double cf = cos(in->phi), sf = sin(in->phi), ct = cos(in->theta), st = sin(in->theta), cp = cos(in->psi), sp = sin(in->psi);
	/* body -> NED */
	double C[3][3] = {{ct * cp, sf * st * cp - cf * sp, cf * st * cp + sf * sp},
	                  {ct * sp, sf * st * sp + cf * cp, cf * st * sp - sf * cp},
	                  {-st, sf * ct, cf * ct}};
	double vb[3], vh[3], vn[3], V, alpha, beta, drag, lift, lv[3], r, g, hdot, gam, chi, sigma, qbar, cd, heat;
	double lat_t, lon_t, dlon, d, az, range, dpsi, tq[3], ew[3], wc[3], tj[3], on[SE_N_JET], geff, vei, vrot;
	int i, j;
	memset(out, 0, sizeof(*out));
	s->t_prev = in->t;
	if (!s->init)
		s->mass = p_in->mass;
	pm.mass = s->mass;
	for (i = 0; i < 3; i++)
		vb[i] = C[0][i] * in->v_ned[0] + C[1][i] * in->v_ned[1] + C[2][i] * in->v_ned[2];
	V = fmax(sqrt(vb[0] * vb[0] + vb[1] * vb[1] + vb[2] * vb[2]), 1.0);
	for (i = 0; i < 3; i++) {
		vh[i] = vb[i] / V;
		vn[i] = in->v_ned[i] / V;
	}
	alpha = atan2(vb[2], vb[0]);
	beta = asin(clampd(vh[1], -1.0, 1.0));
	drag = -(in->f_b[0] * vh[0] + in->f_b[1] * vh[1] + in->f_b[2] * vh[2]);
	for (i = 0; i < 3; i++)
		lv[i] = in->f_b[i] + drag * vh[i];
	lift = sqrt(lv[0] * lv[0] + lv[1] * lv[1] + lv[2] * lv[2]);
	r = RE + in->h;
	g = MU / (r * r);
	hdot = -in->v_ned[2];
	gam = asin(clampd(-vn[2], -1.0, 1.0));
	chi = atan2(in->v_ned[1], in->v_ned[0]);
	/* gravity less the centrifugal relief of the inertial horizontal speed (the Earth's rotation adds ~400 m/s
	 * eastward at these latitudes: an entry is closer to orbital speed than its Earth-relative speed suggests) */
	vei = in->v_ned[1] + OMEGA_E * r * cos(in->lat);
	geff = g - (in->v_ned[0] * in->v_ned[0] + vei * vei) / r;
	vrot = OMEGA_E * r * cos(in->lat) * sin(chi);
	{   /* bank about the velocity vector: the lift direction (body -z) against the vertical plane through v */
		double up[3] = {0.0, 0.0, -1.0}, uv = -vn[2], upp[3], er[3], zb[3], l[3], n1, zv;
		for (i = 0; i < 3; i++)
			upp[i] = up[i] - uv * vn[i];
		n1 = fmax(sqrt(upp[0] * upp[0] + upp[1] * upp[1] + upp[2] * upp[2]), 1e-9);
		for (i = 0; i < 3; i++)
			upp[i] /= n1;
		er[0] = vn[1] * upp[2] - vn[2] * upp[1];
		er[1] = vn[2] * upp[0] - vn[0] * upp[2];
		er[2] = vn[0] * upp[1] - vn[1] * upp[0];
		for (i = 0; i < 3; i++)
			zb[i] = -C[i][2];
		zv = zb[0] * vn[0] + zb[1] * vn[1] + zb[2] * vn[2];
		for (i = 0; i < 3; i++)
			l[i] = zb[i] - zv * vn[i];
		sigma = atan2(l[0] * er[0] + l[1] * er[1] + l[2] * er[2], l[0] * upp[0] + l[1] * upp[1] + l[2] * upp[2]);
	}
	cd = interp(alpha / D2R, p->a_tab, p->c_drag, SE_N_A);
	qbar = p->mass * fmax(drag, 0.0) / (p->sref * cd);        /* dynamic pressure from the measured drag */
	if (s->mode <= SE_BURN || in->h > p->h_pre)
		qbar = 0.0;    /* in orbit, while burning and just after (the accelerometers still see the engine's thrust, which
		                * would read as drag and hand roll and pitch to the surfaces in vacuum) there is no air to use */
	heat = p->k_sg * sqrt(2.0 * qbar / (V * V) / p->r_nose) * V * V * V;

	/* range and heading error to the HAC exit */
	lat_t = p->rw_lat + p->x_hx * cos(p->rw_hdg) / RE;
	lon_t = p->rw_lon + p->x_hx * sin(p->rw_hdg) / (RE * cos(p->rw_lat));
	dlon = lon_t - in->lon;
	d = RE * acos(clampd(sin(in->lat) * sin(lat_t) + cos(in->lat) * cos(lat_t) * cos(dlon), -1.0, 1.0));
	az = atan2(sin(dlon) * cos(lat_t), cos(in->lat) * sin(lat_t) - sin(in->lat) * cos(lat_t) * cos(dlon));
	range = d - p->r_taem;
	dpsi = wrap(az - chi);

	if (!s->init) {
		s->init = 1;
		s->alpha_cmd = alpha;
		s->side = dpsi >= 0.0 ? 1.0 : -1.0;
		if (p->dv_burn > 0.0) {
			s->mode = SE_ORBIT;
			s->slew = 1;
		}
	}

	/* ---------------- deorbit ---------------- */
	if (s->mode == SE_ORBIT && in->t >= p->t_ig)
		s->mode = SE_BURN;
	if (s->mode == SE_BURN) {
		s->dv += in->f_b[0] * dt;                  /* the engine thrusts along +x: the accelerometers measure it */
		if (s->dv >= p->dv_burn) {
			s->mode = SE_PRE;
			s->mass = p_in->mass * exp(-s->dv / (p->isp * G0));
			pm.mass = s->mass;
			s->slew = 1;
			s->alpha_cmd = interp(V, p->v_tab, p->alpha_tab, SE_N_V) * D2R;
			s->side = dpsi >= 0.0 ? 1.0 : -1.0;
			s->t_guid = -1e9;
		}
	}

	/* ---------------- guidance ---------------- */
	if (s->mode >= SE_PRE && s->mode != SE_DONE && in->t - s->t_guid >= p->dt_guid - 1e-9) {
		double dg = in->t - s->t_guid > 10.0 ? p->dt_guid : in->t - s->t_guid, at;
		s->t_guid = in->t;
		/* below h_pre only: at burn cutoff the accelerometers still see the engine's thrust, which looks like drag */
		if (s->mode == SE_PRE && drag > p->d_pre && hdot > p->hdot_pre && in->h < p->h_pre)
			s->mode = SE_GLIDE;
		if (s->mode == SE_GLIDE && V < p->v_tr)
			s->mode = SE_TRANS;
		if (V < p->v_end)
			s->mode = SE_DONE;
		if (s->mode == SE_PRE) {
			s->sigma_cmd = 0.0;
		} else if (s->mode != SE_DONE) {
			double dr, dddv, vdot = -drag - g * sin(gam), dm = fmax(drag, 0.05), ldm, ldc, sm, db;
			if (s->mode == SE_GLIDE) {
				double lo = p->k_lo, hi = p->k_hi;
				int it;
				for (it = 0; it < 30; it++) {        /* range factor: predicted range = range to go */
					double m = sqrt(lo * hi);
					if (SE_RangePredict(p, V, m, vrot) > fmax(range, 1e3))
						lo = m;
					else
						hi = m;
				}
				s->k = sqrt(lo * hi);
				dr = d_ref_k(p, V, s->k, vrot);
				dddv = (d_ref_k(p, V + 5.0, s->k, vrot) - d_ref_k(p, V - 5.0, s->k, vrot)) / 10.0;
			} else {
				/* bounded around the TAEM drag: close in, the range left is TAEM's to absorb, not worth a dive */
				dr = clampd(d_trans(p, V, fmax(range, 1e3)), p->tr_lo * d_taem(p), p->tr_hi * d_taem(p));
				dddv = (dr - d_taem(p)) / (0.5 * (V * V - p->v_end * p->v_end) + 1.0) * V;
			}
			s->d_ref = dr;
			s->hdot_ref = clampd(-p->h_scale * (dddv * vdot / dr - 2.0 * vdot / V), -150.0, 50.0);
			/* integral of the relative drag error: the proportional law alone leaves a standing error */
			s->i_drag = clampd(s->i_drag + (drag - dr) / dr * dg, -p->i_drag_max, p->i_drag_max);
			ldc = geff / dm + p->wn * p->wn * p->h_scale / (dm * dm) * (drag - dr) - 2.0 * p->zeta * p->wn / dm * (hdot - s->hdot_ref)
			      + p->ki_drag * s->i_drag;
			ldm = fmax(lift / dm, 0.3);
			s->ld_cmd = ldc;
			sm = fmin(acos(clampd(ldc / ldm, -1.0, 1.0)), p->sig_max);
			db = p->db_lo + (p->db_hi - p->db_lo) * clampd((V - p->v_db_lo) / (p->v_db_hi - p->v_db_lo), 0.0, 1.0);
			if (s->side * dpsi < -db) {                 /* bank reversal */
				s->side = -s->side;
				s->reversals++;
			}
			s->sigma_cmd = s->side * sm;
		}
		at = interp(V, p->v_tab, p->alpha_tab, SE_N_V) * D2R;
		s->alpha_cmd += clampd(at - s->alpha_cmd, -p->alpha_rate * dg, p->alpha_rate * dg);
		s->range = range;
		s->dpsi = dpsi;
	}

	/* ---------------- control ---------------- */
	{
		double e_sig = wrap(s->sigma_cmd - sigma), sigdot = clampd(p->k_sig * e_sig, -p->sigdot_max, p->sigdot_max);
		double e_a = s->alpha_cmd - alpha, gd, cd_, wt[3], I[3] = {p->ixx, p->iyy, p->izz};
		double wr = smooth(qbar, p->q_roll), wp = smooth(qbar, p->q_pitch), ac = s->alpha_cmd / D2R;
		double qsc = qbar * p->sref * p->cref, qsb = qbar * p->sref * p->bref, de_t, bf_t, de_i = 0.0, da = 0.0, tys = 0.0, txs = 0.0, tya = 0.0;
		double cmde = interp(ac, p->a_tab, p->cm_de, SE_N_A), clda = interp(ac, p->a_tab, p->cl_da, SE_N_A), cnda = interp(ac, p->a_tab, p->cn_da, SE_N_A);
		if (s->mode >= SE_PRE && s->mode != SE_DONE)
			s->i_alpha = clampd(s->i_alpha + e_a * dt, -0.3, 0.3);
		/* the velocity vector's own rotation, so a steady turn needs no alpha or beta error */
		gd = (lift * cos(sigma) - geff * cos(gam)) / V;
		cd_ = lift * sin(sigma) / (V * fmax(cos(gam), 0.1));
		{
			double wn_[3] = {-sin(chi) * gd, cos(chi) * gd, cd_};
			for (i = 0; i < 3; i++)
				wt[i] = C[0][i] * wn_[0] + C[1][i] * wn_[1] + C[2][i] * wn_[2];
		}
		wc[0] = sigdot * vh[0] + wt[0];
		wc[1] = sigdot * vh[1] + p->k_alpha * e_a + p->ki_alpha * s->i_alpha + wt[1];
		wc[2] = sigdot * vh[2] + p->k_beta * beta + wt[2];
		s->att_err = 0.0;
		if (s->mode == SE_ORBIT || s->mode == SE_BURN) {
			/* burn attitude: nose against the inertial velocity, belly down */
			double xd[3] = {-in->v_ned[0], -(in->v_ned[1] + OMEGA_E * r * cos(in->lat)), -in->v_ned[2]}, zd[3], dz;
			unit(xd);
			dz = xd[2];
			zd[0] = -dz * xd[0];
			zd[1] = -dz * xd[1];
			zd[2] = 1.0 - dz * xd[2];
			unit(zd);
			s->att_err = slew(C, xd, zd, p->k_att, p->w_slew, wc);
			s->i_alpha = 0.0;
		} else if (s->mode == SE_PRE && s->slew) {
			/* entry attitude: alpha from the profile about the Earth-relative velocity, wings level */
			double up[3] = {0.0, 0.0, -1.0}, l[3], xd[3], zd[3], ca = cos(s->alpha_cmd), sa = sin(s->alpha_cmd), uv = -vn[2];
			for (i = 0; i < 3; i++)
				l[i] = up[i] - uv * vn[i];
			unit(l);
			for (i = 0; i < 3; i++) {
				xd[i] = ca * vn[i] + sa * l[i];
				zd[i] = sa * vn[i] - ca * l[i];
			}
			s->att_err = slew(C, xd, zd, p->k_att, p->w_slew, wc);
			s->i_alpha = 0.0;
			if (s->att_err < p->att_db)
				s->slew = 0;
		}
		for (i = 0; i < 3; i++) {
			ew[i] = wc[i] - in->w[i];
			tq[i] = I[i] * p->k_w[i] * ew[i];
		}
		/* pitch: integral of the moment demand once the surfaces fly it (trim changes as the flow leaves the
		 * hypersonic regime); held while the jets fly pitch */
		if (s->mode >= SE_PRE && s->mode != SE_DONE && wp > 0.5)
			s->tau_i = clampd(s->tau_i + I[1] * p->ki_w * ew[1] * dt, -p->tau_i_max, p->tau_i_max);
		tq[1] += s->tau_i;
		/* surfaces: pitch trim scheduled with alpha; increments as their share of the moment grows */
		de_t = interp(ac, p->a_tab, p->de_trim, SE_N_A);
		bf_t = interp(ac, p->a_tab, p->bf_trim, SE_N_A);
		if (wp > 0.0 && qsc > 1.0 && fabs(cmde) > 1e-6) {
			de_i = clampd(wp * tq[1] / (qsc * cmde), -15.0, 15.0);
			tys = qsc * cmde * de_i;
		}
		if (wr > 0.0 && qsb > 1.0 && fabs(clda) > 1e-6) {
			da = clampd(wr * tq[0] / (qsb * clda), -p->da_max, p->da_max);
			txs = qsb * clda * da;
			tya = qsb * cnda * da;                       /* the ailerons' adverse yaw: the yaw jets take it out */
		}
		out->surf[0] = clampd(de_t + de_i + da, -30.0, 30.0);
		out->surf[1] = clampd(de_t + de_i - da, -30.0, 30.0);
		/* the body flaps as a speedbrake: the upper pair is in the body's shadow hypersonically (no effect), and below
		 * Mach 3 it balances the lower pair's nose-down moment */
		out->surf[2] = out->surf[3] = -clampd(bf_t, 0.0, 30.0);
		out->surf[4] = out->surf[5] = clampd(bf_t, 0.0, 30.0);
		out->surf[6] = 0.0;
		tj[0] = tq[0] - txs;
		tj[1] = tq[1] - tys;
		tj[2] = tq[2] - tya;
		if (s->mode != SE_DONE)
			jets(s, p, tj, ew, dt, on);
		else
			for (j = 0; j < SE_N_JET; j++)
				on[j] = 0.0;
		for (j = 0; j < SE_N_JET; j++) {
			out->jet_on[j] = on[j];
			s->jet_imp += p->jet_f * on[j];
		}
		out->w_roll = wr;
		out->w_pitch = wp;
		for (i = 0; i < 3; i++)
			out->tau[i] = tq[i];
	}

	out->mode = s->mode;
	out->reversals = s->reversals;
	out->alpha = alpha;
	out->beta = beta;
	out->sigma = sigma;
	out->alpha_cmd = s->alpha_cmd;
	out->sigma_cmd = s->sigma_cmd;
	out->v = V;
	out->gam = gam;
	out->hdot = hdot;
	out->drag = drag;
	out->lift = lift;
	out->qbar = qbar;
	out->heat = heat;
	out->d_ref = s->d_ref;
	out->hdot_ref = s->hdot_ref;
	out->ld_cmd = s->ld_cmd;
	out->k_range = s->k;
	out->range = range;
	out->dpsi = dpsi;
	out->jet_imp = s->jet_imp;
	out->engine_on = s->mode == SE_BURN ? 1.0 : 0.0;
	out->dv = s->dv;
	out->att_err = s->att_err;
	out->mass = s->mass;
}
