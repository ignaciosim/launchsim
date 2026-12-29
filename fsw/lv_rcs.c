/* lv_rcs: see lv_rcs.h */
#include <math.h>
#include <string.h>
#include "lv_rcs.h"

void RCS_Init(LvRcs *r)
{
	int j;
	memset(r, 0, sizeof(*r));
	for (j = 0; j < LV_N_JET; j++)
		r->ok[j] = 1;
	r->set_prev = -1;
}

static int avail(const LvRcs *r, int j)
{
	return r->ok[j] && !r->latch_closed[j / 2];
}

void RCS_Arm(const LvRcsCfg *c, int j, double cg_x, double *m)
{
	/* structural -> body: x_b = -(x_s - x_cg), y_b = y_s, z_b = -z_s */
	double rb[3] = {-(c->pos[j][0] - cg_x), c->pos[j][1], -c->pos[j][2]};
	const double *d = c->dir[j];
	m[0] = rb[1] * d[2] - rb[2] * d[1];
	m[1] = rb[2] * d[0] - rb[0] * d[2];
	m[2] = rb[0] * d[1] - rb[1] * d[0];
}

/* solve the n x n system A x = b (n <= 4) by Gaussian elimination with pivoting; 0 if singular */
static int solve(double A[4][4], double *b, int n)
{
	int i, j, k, piv;
	for (k = 0; k < n; k++) {
		piv = k;
		for (i = k + 1; i < n; i++)
			if (fabs(A[i][k]) > fabs(A[piv][k]))
				piv = i;
		if (fabs(A[piv][k]) < 1e-12)
			return 0;
		if (piv != k) {
			double t;
			for (j = 0; j < n; j++) {
				t = A[k][j]; A[k][j] = A[piv][j]; A[piv][j] = t;
			}
			t = b[k]; b[k] = b[piv]; b[piv] = t;
		}
		for (i = k + 1; i < n; i++) {
			double f = A[i][k] / A[k][k];
			for (j = k; j < n; j++)
				A[i][j] -= f * A[k][j];
			b[i] -= f * b[k];
		}
	}
	for (k = n - 1; k >= 0; k--) {
		for (j = k + 1; j < n; j++)
			b[k] -= A[k][j] * b[j];
		b[k] /= A[k][k];
	}
	return 1;
}

/* selection: duty u_j in [0, 1] (fraction of the frame) for the jets of [j0, j0 + 8) */
static void select_jets(const LvRcs *r, const LvRcsCfg *c, int j0, double cg_x, const double *M, double *u)
{
	double col[8][6], best = 1e30, Mn = sqrt(M[0] * M[0] + M[1] * M[1] + M[2] * M[2]);
	int av[8], na = 0, i, k, best_mask = 0, mask;
	double best_u[8];
	for (i = 0; i < 8; i++)
		u[i] = 0.0;
	if (Mn < 1e-6)
		return;
	for (i = 0; i < 8; i++) {
		int j = j0 + i;
		double m[3];
		if (!avail(r, j))
			continue;
		RCS_Arm(c, j, cg_x, m);
		for (k = 0; k < 3; k++) {
			col[na][k] = c->F[j] * m[k];
			col[na][3 + k] = c->wf * c->F[j] * c->dir[j][k];
		}
		av[na++] = i;
	}
	/* every subset of up to four available jets: least squares, keep the best with all duties positive */
	for (mask = 1; mask < (1 << na); mask++) {
		int idx[4], n = 0;
		double A[4][4], b[4], cost = 0.0, x[4];
		for (i = 0; i < na; i++)
			n += mask >> i & 1;
		if (n > 4)
			continue;
		for (i = 0, n = 0; i < na; i++)
			if (mask >> i & 1)
				idx[n++] = i;
		for (i = 0; i < n; i++) {
			b[i] = 0.0;
			for (k = 0; k < 3; k++)
				b[i] += col[idx[i]][k] * M[k];
			for (k = 0; k < n; k++) {
				int q;
				A[i][k] = 0.0;
				for (q = 0; q < 6; q++)
					A[i][k] += col[idx[i]][q] * col[idx[k]][q];
			}
		}
		if (!solve(A, b, n))
			continue;
		for (i = 0; i < n; i++) {
			if (b[i] <= 0.0)
				break;
			x[i] = b[i];
		}
		if (i < n)
			continue;
		for (k = 0; k < 6; k++) {
			double e = k < 3 ? -M[k] : 0.0;
			for (i = 0; i < n; i++)
				e += col[idx[i]][k] * x[i];
			cost += e * e;
		}
		cost *= 1.0 + 1e-3 * n;        /* among equals, fewer jets */
		if (cost < best) {
			best = cost;
			best_mask = mask;
			for (i = 0; i < n; i++)
				best_u[i] = x[i];
		}
	}
	if (!best_mask)
		return;
	{
		int n = 0;
		double umax = 0.0;
		for (i = 0; i < na; i++)
			if (best_mask >> i & 1) {
				u[av[i]] = best_u[n++];
				umax = fmax(umax, u[av[i]]);
			}
		if (umax > 1.0)                  /* saturation: keep the moment's direction */
			for (i = 0; i < 8; i++)
				u[i] /= umax;
	}
}

/* FDIR at the end of a window: residual angular momentum, matched against each jet's signature */
static void fdir_window(LvRcs *r, const LvRcsCfg *c, int j0, double t, double cg_x, const double *I, const double *w, LvFdir *f)
{
	double T = t - r->t0, res[3], rn, m[3], mn, best_cos = 0.0;
	int k, j, kind = 0, cand = -1;
	for (k = 0; k < 3; k++)
		res[k] = I[k] * (w[k] - r->w0[k]) - r->H_exp[k];
	rn = sqrt(res[0] * res[0] + res[1] * res[1] + res[2] * res[2]);
	if (T <= 0.0)
		return;
	for (j = j0; j < j0 + 8; j++) {
		double cs, E;
		if (!avail(r, j))
			continue;
		RCS_Arm(c, j, cg_x, m);
		mn = sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
		cs = (res[0] * m[0] + res[1] * m[1] + res[2] * m[2]) / (rn * mn + 1e-12);
		/* stuck open: a large residual along the jet's own moment */
		if (rn > c->fd_thr * T && cs > 0.9 && cs > best_cos) {
			best_cos = cs;
			cand = j;
			kind = 1;
		}
		/* failed closed: the jet was asked for impulse and the residual takes it all back */
		E = r->imp[j] * c->F[j] * mn;
		if (kind != 1 && E > 0.5 && -cs > 0.8 && rn * (-cs) > 0.6 * E && -cs > best_cos) {
			best_cos = -cs;
			cand = j;
			kind = 2;
		}
	}
	if (cand >= 0 && cand == r->cand && kind == r->cand_kind)
		r->cand_n++;
	else {
		r->cand = cand;
		r->cand_kind = kind;
		r->cand_n = cand >= 0;
	}
	if (cand >= 0 && r->cand_n >= c->fd_persist) {
		if (kind == 1) {
			int pod = cand / 2;
			r->latch_closed[pod] = 1;
			r->ok[2 * pod] = r->ok[2 * pod + 1] = 0;
			FDIR_Event(f, t, EV_JET_OPEN, cand, rn / T);
			FDIR_Event(f, t, EV_RCS_LATCH, pod, cand);
		} else {
			r->ok[cand] = 0;
			FDIR_Event(f, t, EV_JET_CLOSED, cand, rn / T);
		}
		r->cand = -1;
		r->cand_n = 0;
	}
}

/* mode 2: roll residual only, and the latch-valve isolation search */
static void fdir_roll(LvRcs *r, const LvRcsCfg *c, int j0, double t, double cg_x, const double *I, const double *w, LvFdir *f)
{
	double T = t - r->t0, rr, m[3];
	int j, pod;
	if (T <= 0.0)
		return;
	rr = (I[0] * (w[0] - r->w0[0]) - r->H_exp[0]) / T;
	if (r->srch) {
		if (r->srch_settle) {             /* the window after a valve change is not clean */
			r->srch_settle = 0;
			return;
		}
		j = r->srch_c[r->srch_i];
		pod = j / 2;
		if (fabs(rr) < 0.5 * c->fd_thr) {           /* gone: this pod holds the stuck jet */
			r->ok[2 * pod] = r->ok[2 * pod + 1] = 0;
			FDIR_Event(f, t, EV_JET_OPEN, j, rr);
			FDIR_Event(f, t, EV_RCS_LATCH, pod, j);
			r->srch = 0;
			return;
		}
		r->latch_closed[pod] = 0;                 /* not this one: reopen, try the next */
		if (++r->srch_i >= r->srch_n) {
			FDIR_Event(f, t, EV_RCS_NOTFOUND, -1, rr);
			r->srch = 0;
			r->srch_cnt = 0;
			return;
		}
		j = r->srch_c[r->srch_i];
		r->latch_closed[j / 2] = 1;
		r->srch_settle = 1;
		FDIR_Event(f, t, EV_RCS_TEST, j / 2, rr);
		return;
	}
	if (fabs(rr) > c->fd_thr) {
		int sg = rr > 0.0 ? 1 : -1;
		r->srch_cnt = sg == r->srch_sign ? r->srch_cnt + 1 : 1;
		r->srch_sign = sg;
	} else
		r->srch_cnt = 0;
	if (r->srch_cnt < c->fd_persist)
		return;
	/* candidates: available jets whose roll moment has the residual's sign */
	r->srch_n = r->srch_i = 0;
	for (j = j0; j < j0 + 8 && r->srch_n < 4; j++) {
		if (!avail(r, j))
			continue;
		RCS_Arm(c, j, cg_x, m);
		if (m[0] * r->srch_sign > 0.1)
			r->srch_c[r->srch_n++] = j;
	}
	r->srch_cnt = 0;
	if (!r->srch_n)
		return;
	r->srch = 1;
	r->srch_settle = 1;
	r->latch_closed[r->srch_c[0] / 2] = 1;
	FDIR_Event(f, t, EV_RCS_TEST, r->srch_c[0] / 2, rr);
}

void RCS_Step(LvRcs *r, const LvRcsCfg *c, int set, int fdir, double t, double dt, const double *M_dem, double cg_x,
              const double *I, const double *w, double *on, LvFdir *f)
{
	int j, k, j0 = 8 * set;
	double u[8], m[3];
	if (set != r->set_prev) {             /* new set: fresh modulators and FDIR window */
		memset(r->acc, 0, sizeof(r->acc));
		memset(r->on_prev, 0, sizeof(r->on_prev));
		r->win_n = 0;
		r->have_prev = 0;
		r->set_prev = set;
		r->t_set = t;
	}
	if (t - r->t_set <= 3.0)              /* let separation transients pass */
		fdir = 0;
	/* FDIR: last frame's pulses against the rates measured since */
	if (fdir && c->fd_on) {
		if (r->win_n == 0) {
			r->t0 = t;
			memcpy(r->w0, w, sizeof(r->w0));
			memset(r->H_exp, 0, sizeof(r->H_exp));
			memset(r->imp, 0, sizeof(r->imp));
			r->win_n = 1;
		} else {
			for (j = j0; j < j0 + 8; j++)
				if (r->on_prev[j] > 0.0) {
					RCS_Arm(c, j, cg_x, m);
					for (k = 0; k < 3; k++)
						r->H_exp[k] += r->on_prev[j] * c->F[j] * m[k];
					r->imp[j] += r->on_prev[j];
				}
			if (++r->win_n > c->fd_win) {
				if (fdir == 2)
					fdir_roll(r, c, j0, t, cg_x, I, w, f);
				else
					fdir_window(r, c, j0, t, cg_x, I, w, f);
				r->win_n = 0;
			}
		}
	} else {
		r->win_n = 0;
		if (r->srch) {                        /* phase ended mid-search: reopen the pod under test */
			r->latch_closed[r->srch_c[r->srch_i] / 2] = 0;
			r->srch = 0;
		}
	}
	/* selection and modulation */
	select_jets(r, c, j0, cg_x, M_dem, u);
	for (j = 0; j < LV_N_JET; j++)
		on[j] = 0.0;
	for (k = 0; k < 8; k++) {
		j = j0 + k;
		if (!avail(r, j)) {
			r->acc[j] = 0.0;
			continue;
		}
		if (u[k] > 0.0)
			r->acc[j] += u[k] * dt;
		else
			r->acc[j] *= 0.8;            /* no demand: let a leftover fraction fade */
		if (r->acc[j] >= c->tmin) {
			on[j] = fmin(r->acc[j], dt);
			r->acc[j] -= on[j];
			if (r->on_prev[j] <= 0.0)
				r->pulses[j]++;
			r->t_on[j] += on[j];
		}
	}
	memcpy(r->on_prev, on, sizeof(r->on_prev));
}
