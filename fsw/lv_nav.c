/* lv_nav: see lv_nav.h */
#include <math.h>
#include <string.h>
#include "lv_nav.h"

#define J2N 1.08263e-3

/* ---- small helpers */
static double dot3(const double *a, const double *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static double norm3(const double *a) { return sqrt(dot3(a, a)); }

/* quaternion (scalar first) product o = a * b */
static void qmul(const double *a, const double *b, double *o)
{
	double t[4];
	t[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
	t[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
	t[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
	t[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
	memcpy(o, t, sizeof(t));
}

static void qnorm(double *q)
{
	double n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
	int i;
	for (i = 0; i < 4; i++)
		q[i] /= n;
}

/* rotation vector -> quaternion */
static void qrot(const double *a, double *q)
{
	double th = norm3(a), s = th > 1e-12 ? sin(0.5 * th) / th : 0.5;
	q[0] = cos(0.5 * th);
	q[1] = s * a[0]; q[2] = s * a[1]; q[3] = s * a[2];
}

/* quaternion (body -> inertial) -> matrix, row-major */
static void q2C(const double *q, double *C)
{
	double w = q[0], x = q[1], y = q[2], z = q[3];
	C[0] = 1 - 2 * (y * y + z * z); C[1] = 2 * (x * y - w * z);     C[2] = 2 * (x * z + w * y);
	C[3] = 2 * (x * y + w * z);     C[4] = 1 - 2 * (x * x + z * z); C[5] = 2 * (y * z - w * x);
	C[6] = 2 * (x * z - w * y);     C[7] = 2 * (y * z + w * x);     C[8] = 1 - 2 * (x * x + y * y);
}

/* matrix (row-major, body -> inertial) -> quaternion */
static void C2q(const double *C, double *q)
{
	double tr = C[0] + C[4] + C[8], s;
	if (tr > 0.0) {
		s = 2.0 * sqrt(tr + 1.0);
		q[0] = 0.25 * s; q[1] = (C[7] - C[5]) / s; q[2] = (C[2] - C[6]) / s; q[3] = (C[3] - C[1]) / s;
	} else if (C[0] > C[4] && C[0] > C[8]) {
		s = 2.0 * sqrt(1.0 + C[0] - C[4] - C[8]);
		q[0] = (C[7] - C[5]) / s; q[1] = 0.25 * s; q[2] = (C[1] + C[3]) / s; q[3] = (C[2] + C[6]) / s;
	} else if (C[4] > C[8]) {
		s = 2.0 * sqrt(1.0 + C[4] - C[0] - C[8]);
		q[0] = (C[2] - C[6]) / s; q[1] = (C[1] + C[3]) / s; q[2] = 0.25 * s; q[3] = (C[5] + C[7]) / s;
	} else {
		s = 2.0 * sqrt(1.0 + C[8] - C[0] - C[4]);
		q[0] = (C[3] - C[1]) / s; q[1] = (C[2] + C[6]) / s; q[2] = (C[5] + C[7]) / s; q[3] = 0.25 * s;
	}
	if (q[0] < 0.0) {
		int i;
		for (i = 0; i < 4; i++)
			q[i] = -q[i];
	}
	qnorm(q);
}

static void mv3(const double *C, const double *x, double *o)   /* o = C x */
{
	int i;
	for (i = 0; i < 3; i++)
		o[i] = C[3 * i] * x[0] + C[3 * i + 1] * x[1] + C[3 * i + 2] * x[2];
}

static void gravity(const LvNavParams *p, const double *r, double *g)
{
	double rn = norm3(r), z2 = r[2] * r[2] / (rn * rn), k = 1.5 * J2N * (p->re / rn) * (p->re / rn), m = -p->mu / (rn * rn * rn);
	g[0] = m * r[0] * (1.0 + k * (1.0 - 5.0 * z2));
	g[1] = m * r[1] * (1.0 + k * (1.0 - 5.0 * z2));
	g[2] = m * r[2] * (1.0 + k * (3.0 - 5.0 * z2));
}

/* 3x3 inverse (symmetric positive definite in practice); returns 0 if singular */
static int inv3(const double *A, double *B)
{
	double d = A[0] * (A[4] * A[8] - A[5] * A[7]) - A[1] * (A[3] * A[8] - A[5] * A[6]) + A[2] * (A[3] * A[7] - A[4] * A[6]);
	if (fabs(d) < 1e-300)
		return 0;
	B[0] = (A[4] * A[8] - A[5] * A[7]) / d; B[1] = (A[2] * A[7] - A[1] * A[8]) / d; B[2] = (A[1] * A[5] - A[2] * A[4]) / d;
	B[3] = (A[5] * A[6] - A[3] * A[8]) / d; B[4] = (A[0] * A[8] - A[2] * A[6]) / d; B[5] = (A[2] * A[3] - A[0] * A[5]) / d;
	B[6] = (A[3] * A[7] - A[4] * A[6]) / d; B[7] = (A[1] * A[6] - A[0] * A[7]) / d; B[8] = (A[0] * A[4] - A[1] * A[3]) / d;
	return 1;
}

void NAV_Init(LvNav *n, const LvNavParams *p, double t, const double *r, const double *v, const double *Cbi)
{
	double rh[3], rr = norm3(r);
	int i, j;
	memset(n, 0, sizeof(*n));
	n->init = 1;
	n->t = t;
	memcpy(n->r, r, sizeof(n->r));
	memcpy(n->v, v, sizeof(n->v));
	C2q(Cbi, n->q);
	for (i = 0; i < 3; i++)
		rh[i] = r[i] / rr;
	for (i = 0; i < 3; i++) {
		n->P[i][i] = p->sig_r0 * p->sig_r0;
		n->P[3 + i][3 + i] = p->sig_v0 * p->sig_v0;
		n->P[9 + i][9 + i] = p->sig_bg0 * p->sig_bg0;
		n->P[12 + i][12 + i] = p->sig_ba0 * p->sig_ba0;
		for (j = 0; j < 3; j++)   /* tilt across the vertical, azimuth about it */
			n->P[6 + i][6 + j] = p->sig_tilt0 * p->sig_tilt0 * ((i == j) - rh[i] * rh[j]) + p->sig_az0 * p->sig_az0 * rh[i] * rh[j];
	}
	n->t_fix = -1e9;
	n->rw_boost = 1.0;
	for (i = 0; i < NAV_HIST; i++)
		n->hist_t[i] = -1e9;
}

void NAV_Cbi(const LvNav *n, double *C) { q2C(n->q, C); }

void NAV_Sigmas(const LvNav *n, double *sig)
{
	int k;
	for (k = 0; k < 3; k++)
		sig[k] = sqrt(n->P[3 * k][3 * k] + n->P[3 * k + 1][3 * k + 1] + n->P[3 * k + 2][3 * k + 2]);
}

/* star-tracker update: residual z = phi - noise (inertial); H = [0 0 I 0 0] */
int NAV_Star(LvNav *n, const LvNavParams *p, double t_tag, const double *C_meas, const double *bs, int force, double *d2_out, double *z_out)
{
	double Ce[9], M[9], z[3], bs_i[3], R[9], S[9], Si[9], K[NAV_N][3], dx[NAV_N], d2, a[3], dq[4], qn[4], Pn[NAV_N][NAV_N];
	double sc2 = p->st_sig_cross * p->st_sig_cross + p->st_sig_mount * p->st_sig_mount;
	double sb2 = p->st_sig_bore * p->st_sig_bore + p->st_sig_mount * p->st_sig_mount;
	int i, j, k;
	{                             /* the estimate at the fix's time tag */
		int b = -1;
		double best = 1e9;
		for (i = 0; i < NAV_HIST; i++)
			if (n->hist_t[i] > -1e8 && fabs(n->hist_t[i] - t_tag) < best) {
				best = fabs(n->hist_t[i] - t_tag);
				b = i;
			}
		if (b < 0 || best > 0.02)
			return NAV_FIX_DROPPED;       /* older than the history */
		q2C(n->hist_q[b], Ce);
	}
	/* M = C_est C_meas^T ~ I - [(phi - nu) x] */
	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++)
			M[3 * i + j] = Ce[3 * i] * C_meas[3 * j] + Ce[3 * i + 1] * C_meas[3 * j + 1] + Ce[3 * i + 2] * C_meas[3 * j + 2];
	z[0] = -0.5 * (M[7] - M[5]);
	z[1] = -0.5 * (M[2] - M[6]);
	z[2] = -0.5 * (M[3] - M[1]);
	/* noise covariance, inertial: sc2 across the boresight, sb2 along it */
	mv3(Ce, bs, bs_i);
	d2 = norm3(bs_i);
	for (i = 0; i < 3; i++)
		bs_i[i] /= d2;
	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++)
			R[3 * i + j] = sc2 * ((i == j) - bs_i[i] * bs_i[j]) + sb2 * bs_i[i] * bs_i[j];
	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++)
			S[3 * i + j] = n->P[6 + i][6 + j] + R[3 * i + j];
	if (!inv3(S, Si))
		return NAV_FIX_DROPPED;
	for (i = 0, d2 = 0.0; i < 3; i++)
		for (j = 0; j < 3; j++)
			d2 += z[i] * Si[3 * i + j] * z[j];
	if (d2_out)
		*d2_out = d2;
	if (z_out)
		for (i = 0; i < 3; i++)
			z_out[i] = z[i];
	if (d2 > p->st_gate) {
		if (!force) {
			n->n_rej++;
			return NAV_FIX_REJECTED;
		}
		/* re-acquisition (FDIR's decision): attitude uncertainty from the residual, correlations cut */
		d2 = dot3(z, z) + sc2 + sb2;
		for (i = 0; i < NAV_N; i++)
			for (j = 6; j < 9; j++)
				n->P[i][j] = n->P[j][i] = 0.0;
		for (j = 6; j < 9; j++)
			n->P[j][j] = d2;
		for (i = 0; i < 3; i++)
			for (j = 0; j < 3; j++)
				S[3 * i + j] = n->P[6 + i][6 + j] + R[3 * i + j];
		if (!inv3(S, Si))
			return NAV_FIX_DROPPED;
		n->n_reacq++;
	}
	for (i = 0; i < NAV_N; i++)
		for (j = 0; j < 3; j++) {
			K[i][j] = 0.0;
			for (k = 0; k < 3; k++)
				K[i][j] += n->P[i][6 + k] * Si[3 * k + j];
		}
	for (i = 0; i < NAV_N; i++)
		dx[i] = K[i][0] * z[0] + K[i][1] * z[1] + K[i][2] * z[2];
	/* P = (I - K H) P (I - K H)^T + K R K^T  (Joseph form) */
	{
		static double A[NAV_N][NAV_N];
		for (i = 0; i < NAV_N; i++)
			for (j = 0; j < NAV_N; j++)
				A[i][j] = (i == j) - (j >= 6 && j < 9 ? K[i][j - 6] : 0.0);
		for (i = 0; i < NAV_N; i++)
			for (j = 0; j < NAV_N; j++) {
				double s = 0.0;
				for (k = 0; k < NAV_N; k++)
					s += A[i][k] * n->P[k][j];
				Pn[i][j] = s;
			}
		for (i = 0; i < NAV_N; i++)
			for (j = i; j < NAV_N; j++) {
				double s = 0.0, kr = 0.0;
				int l;
				for (k = 0; k < NAV_N; k++)
					s += Pn[i][k] * A[j][k];
				for (k = 0; k < 3; k++)
					for (l = 0; l < 3; l++)
						kr += K[i][k] * R[3 * k + l] * K[j][l];
				n->P[i][j] = n->P[j][i] = s + kr;
			}
	}
	/* apply the correction (estimate - truth = dx): r, v, biases subtract; attitude C_true = (I + [phi x]) C_est */
	for (i = 0; i < 3; i++) {
		n->r[i] -= dx[i];
		n->v[i] -= dx[3 + i];
		n->bg[i] -= dx[9 + i];
		n->ba[i] -= dx[12 + i];
		a[i] = dx[6 + i];
	}
	qrot(a, dq);                  /* inertial-frame rotation applied on the left */
	qmul(dq, n->q, qn);
	memcpy(n->q, qn, sizeof(qn));
	qnorm(n->q);
	n->n_fix++;
	return NAV_FIX_USED;
}

void NAV_Reconfig(LvNav *n, double sig_bg, double sig_ba, double rw_boost)
{
	int i, j;
	for (i = 0; i < NAV_N; i++)
		for (j = 9; j < NAV_N; j++)
			if (i != j)
				n->P[i][j] = n->P[j][i] = 0.0;
	for (j = 0; j < 3; j++) {
		n->P[9 + j][9 + j] = fmax(n->P[9 + j][9 + j], sig_bg * sig_bg);
		n->P[12 + j][12 + j] = fmax(n->P[12 + j][12 + j], sig_ba * sig_ba);
	}
	if (rw_boost > n->rw_boost)
		n->rw_boost = rw_boost;
}

void NAV_Step(LvNav *n, const LvNavParams *p, const LvNavIn *in)
{
	double dt = in->t - n->t, dth[3], dvb[3], dq[4], qh[4], qm[4], Cm[9], dvi[3], rm[3], g[3], vn[3], fi[3], G[9], rr, r5;
	double F[NAV_N][NAV_N], Phi[NAV_N][NAV_N], T[NAV_N][NAV_N];
	int i, j, k;
	if (dt <= 0.0)
		return;
	/* ---- strapdown */
	for (i = 0; i < 3; i++) {
		dth[i] = in->dtheta[i] - n->bg[i] * dt;
		dvb[i] = in->coast ? 0.0 : in->dvel[i] - n->ba[i] * dt;
		n->w[i] = dth[i] / dt;
		n->f[i] = dvb[i] / dt;
	}
	for (i = 0; i < 3; i++)
		dq[i] = 0.5 * dth[i];
	qrot(dq, qh);
	qmul(n->q, qh, qm);           /* attitude at mid-interval: the velocity increment is rotated with it */
	q2C(qm, Cm);
	mv3(Cm, dvb, dvi);
	qrot(dth, dq);
	qmul(n->q, dq, qh);
	memcpy(n->q, qh, sizeof(qh));
	qnorm(n->q);
	for (i = 0; i < 3; i++)
		rm[i] = n->r[i] + 0.5 * n->v[i] * dt;
	gravity(p, rm, g);
	for (i = 0; i < 3; i++) {
		vn[i] = n->v[i] + dvi[i] + g[i] * dt;
		n->r[i] += 0.5 * (n->v[i] + vn[i]) * dt;
		n->v[i] = vn[i];
		fi[i] = dvi[i] / dt;
	}
	n->t = in->t;
	n->hist_i = (n->hist_i + 1) % NAV_HIST;
	n->hist_t[n->hist_i] = n->t;
	memcpy(n->hist_q[n->hist_i], n->q, sizeof(n->q));
	/* ---- covariance: Phi = I + F dt + (F dt)^2 / 2 */
	memset(F, 0, sizeof(F));
	rr = norm3(rm);
	r5 = p->mu / (rr * rr * rr);
	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++)
			G[3 * i + j] = r5 * (3.0 * rm[i] * rm[j] / (rr * rr) - (i == j));
	for (i = 0; i < 3; i++) {
		F[i][3 + i] = 1.0;
		for (j = 0; j < 3; j++) {
			F[3 + i][j] = G[3 * i + j];
			F[3 + i][12 + j] = in->coast ? 0.0 : -Cm[3 * i + j];
			F[6 + i][9 + j] = Cm[3 * i + j];
		}
	}
	/* [f x] */
	F[3][7] = -fi[2]; F[3][8] = fi[1];
	F[4][6] = fi[2];  F[4][8] = -fi[0];
	F[5][6] = -fi[1]; F[5][7] = fi[0];
	for (i = 0; i < NAV_N; i++)
		for (j = 0; j < NAV_N; j++) {
			double s = 0.0;
			for (k = 0; k < NAV_N; k++)
				s += F[i][k] * F[k][j];
			Phi[i][j] = (i == j) + F[i][j] * dt + 0.5 * s * dt * dt;
		}
	for (i = 0; i < NAV_N; i++)
		for (j = 0; j < NAV_N; j++) {
			double s = 0.0;
			for (k = 0; k < NAV_N; k++)
				s += Phi[i][k] * n->P[k][j];
			T[i][j] = s;
		}
	for (i = 0; i < NAV_N; i++)
		for (j = i; j < NAV_N; j++) {
			double s = 0.0;
			for (k = 0; k < NAV_N; k++)
				s += T[i][k] * Phi[j][k];
			n->P[i][j] = n->P[j][i] = s;
		}
	{
		double rot = norm3(dth) * p->sig_mis;     /* rotation-dependent attitude error */
		for (i = 0; i < 3; i++)
			n->P[6 + i][6 + i] += rot * rot;
	}
	for (i = 0; i < 3; i++) {
		n->P[3 + i][3 + i] += in->coast ? 0.0 : p->vrw * p->vrw * dt;
		n->P[6 + i][6 + i] += p->arw * p->arw * dt;
		n->P[9 + i][9 + i] += n->rw_boost * n->rw_boost * p->bg_rw * p->bg_rw * dt;
		n->P[12 + i][12 + i] += n->rw_boost * n->rw_boost * p->ba_rw * p->ba_rw * dt;
	}
}
