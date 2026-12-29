/* lv_fdir: see lv_fdir.h */
#include <math.h>
#include <string.h>
#include "lv_fdir.h"
#include "lv_nav.h"

void FDIR_Event(LvFdir *f, double t, int code, int unit, double val)
{
	LvEvent *e = &f->ev[f->n_ev % LV_EV_N];
	e->t = t;
	e->code = code;
	e->unit = unit;
	e->val = val;
	f->n_ev++;
}

void FDIR_Init(LvFdir *f, const LvFdirCfg *c)
{
	int k;
	memset(f, 0, sizeof(*f));
	for (k = 0; k < LV_N_IMU; k++)
		f->imu_ok[k] = k < c->n_imu;
	for (k = 0; k < LV_N_ST; k++) {
		f->st_ok[k] = k < c->n_st;
		f->st_last_tag[k] = -1e9;
		f->st_t_offer[k] = -1e9;
		f->st_t_acc[k] = -1e9;
		f->st_t_rej[k] = -1e9;
		f->st_t_z[k] = -1e9;
	}
}

static double median3(double a, double b, double c)
{
	if (a > b) { double t = a; a = b; b = t; }
	if (b > c) { double t = b; b = c; c = t; }
	if (a > b) { double t = a; a = b; b = t; }
	return b;
}

static int n_healthy(const LvFdir *f)
{
	int k, n = 0;
	for (k = 0; k < LV_N_IMU; k++)
		n += f->imu_ok[k];
	return n;
}

static void isolate(LvFdir *f, double t, int code, int k, double val, int *reconfig)
{
	f->imu_ok[k] = 0;
	FDIR_Event(f, t, code, k, val);
	FDIR_Event(f, t, EV_NAV_RECONFIG, k, n_healthy(f));
	*reconfig = 1;
}

/* level L's cross-channel check at the end of its window: deviation of each healthy unit from the others */
static void cross_check(LvFdir *f, const LvFdirCfg *c, int L, double t, int *reconfig)
{
	int idx[LV_N_IMU], m = 0, k, j, worst = -1;
	double dev[LV_N_IMU], ref[6], worst_dev = 0.0, (*th)[3] = f->win_th[L], (*dv)[3] = f->win_dv[L];
	for (k = 0; k < c->n_imu; k++)
		if (f->imu_ok[k] && f->win_cnt[L][k] == f->win_n[L])   /* only units valid over the whole window */
			idx[m++] = k;
	if (m < 2)
		return;
	if (m >= 3) {
		/* median of the three (a triplex vote), component by component */
		for (j = 0; j < 3; j++) {
			ref[j] = median3(th[idx[0]][j], th[idx[1]][j], th[idx[2]][j]);
			ref[3 + j] = median3(dv[idx[0]][j], dv[idx[1]][j], dv[idx[2]][j]);
		}
		for (k = 0; k < m; k++) {
			double eg = 0.0, ea = 0.0;
			for (j = 0; j < 3; j++) {
				eg += pow(th[idx[k]][j] - ref[j], 2);
				ea += pow(dv[idx[k]][j] - ref[3 + j], 2);
			}
			dev[k] = fmax(sqrt(eg) / c->thr_g[L], sqrt(ea) / c->thr_a[L]);   /* 1 = at the threshold */
			if (dev[k] > worst_dev) {
				worst_dev = dev[k];
				worst = k;
			}
		}
		for (k = 0; k < m; k++) {
			if (k == worst && dev[k] > 1.0) {
				if (++f->over[L][idx[k]] >= c->persist)
					isolate(f, t, L ? EV_IMU_SOFT : EV_IMU_ISOLATED, idx[k], dev[k], reconfig);
			} else
				f->over[L][idx[k]] = 0;
		}
	} else {
		/* two units: their difference shows a fault, but not whose */
		double eg = 0.0, ea = 0.0, d;
		for (j = 0; j < 3; j++) {
			eg += pow(th[idx[0]][j] - th[idx[1]][j], 2);
			ea += pow(dv[idx[0]][j] - dv[idx[1]][j], 2);
		}
		d = fmax(sqrt(eg) / c->thr_g[L], sqrt(ea) / c->thr_a[L]);
		if (d > 1.0) {
			if (++f->over[L][idx[0]] >= c->persist && !f->disagree) {
				f->disagree = 1;
				FDIR_Event(f, t, EV_IMU_DISAGREE, -1, d);
				FDIR_Event(f, t, EV_NAV_DEGRADED, -1, 2);
				*reconfig = 2;
			}
		} else
			f->over[L][idx[0]] = 0;
	}
}

int FDIR_Imu(LvFdir *f, const LvFdirCfg *c, double t, double dt, double dth[LV_N_IMU][3], double dv[LV_N_IMU][3],
             const int *msg_ok, const int raw[LV_N_IMU][6], double *dth_o, double *dv_o, int *reconfig)
{
	int k, j, L, n = 0, use[LV_N_IMU];
	*reconfig = 0;
	for (j = 0; j < 3; j++)
		dth_o[j] = dv_o[j] = 0.0;
	for (k = 0; k < c->n_imu; k++) {
		int ok = msg_ok[k], same = 1, nonzero = 0;
		use[k] = 0;
		if (!f->imu_ok[k])
			continue;
		/* range */
		if (ok && dt > 0.0) {
			double w = sqrt(dth[k][0] * dth[k][0] + dth[k][1] * dth[k][1] + dth[k][2] * dth[k][2]) / dt;
			double a = sqrt(dv[k][0] * dv[k][0] + dv[k][1] * dv[k][1] + dv[k][2] * dv[k][2]) / dt;
			if (w > c->rate_max || a > c->acc_max)
				ok = 0;
		}
		/* stuck: identical non-zero counts */
		for (j = 0; j < 6; j++) {
			same &= raw[k][j] == f->last[k][j];
			nonzero |= raw[k][j] != 0;
			f->last[k][j] = raw[k][j];
		}
		if (ok && same && nonzero) {
			if (++f->stuck[k] == c->stuck_n) {
				isolate(f, t, EV_IMU_STUCK, k, f->stuck[k], reconfig);
				continue;
			}
		} else
			f->stuck[k] = 0;
		if (!ok) {
			/* an invalid message is skipped; one that stays invalid isolates the unit */
			if (++f->imu_inv[k] == c->win[0])
				isolate(f, t, EV_IMU_INVALID, k, f->imu_inv[k], reconfig);
			continue;
		}
		f->imu_inv[k] = 0;
		use[k] = 1;
		for (L = 0; L < 2; L++) {
			for (j = 0; j < 3; j++) {
				f->win_th[L][k][j] += dth[k][j];
				f->win_dv[L][k][j] += dv[k][j];
			}
			f->win_cnt[L][k]++;
		}
	}
	for (L = 0; L < 2; L++)
		if (++f->win_n[L] >= c->win[L]) {
			cross_check(f, c, L, t, reconfig);
			memset(f->win_th[L], 0, sizeof(f->win_th[L]));
			memset(f->win_dv[L], 0, sizeof(f->win_dv[L]));
			memset(f->win_cnt[L], 0, sizeof(f->win_cnt[L]));
			f->win_n[L] = 0;
		}
	{
		int u[LV_N_IMU], m = 0, healthy[LV_N_IMU];
		for (k = 0; k < c->n_imu; k++) {
			if (f->imu_ok[k])
				healthy[m++] = k;
			if (use[k] && f->imu_ok[k])
				u[n++] = k;
		}
		if (n > 0)                       /* mean of this frame's valid units (also fills in a skipped frame) */
			for (j = 0; j < 3; j++)
				for (k = 0; k < n; k++) {
					dth_o[j] += dth[u[k]][j] / n;
					dv_o[j] += dv[u[k]][j] / n;
				}
		if (m == 3) {
			/* mid-value select on the accumulated outputs; a unit that skipped this frame is carried on the mean */
			if (*reconfig)
				memset(f->cum_th, 0, sizeof(f->cum_th)), memset(f->cum_dv, 0, sizeof(f->cum_dv)),
				memset(f->med_th, 0, sizeof(f->med_th)), memset(f->med_dv, 0, sizeof(f->med_dv));
			for (k = 0; k < 3; k++)
				for (j = 0; j < 3; j++) {
					int i = healthy[k];
					f->cum_th[i][j] += use[i] ? dth[i][j] : dth_o[j];
					f->cum_dv[i][j] += use[i] ? dv[i][j] : dv_o[j];
				}
			if (n > 0)
				for (j = 0; j < 3; j++) {
					double mt = median3(f->cum_th[healthy[0]][j], f->cum_th[healthy[1]][j], f->cum_th[healthy[2]][j]);
					double mv = median3(f->cum_dv[healthy[0]][j], f->cum_dv[healthy[1]][j], f->cum_dv[healthy[2]][j]);
					dth_o[j] = mt - f->med_th[j];
					dv_o[j] = mv - f->med_dv[j];
					f->med_th[j] = mt;
					f->med_dv[j] = mv;
				}
		}
	}
	if (n == 0 && !f->lost) {
		f->lost = 1;
		FDIR_Event(f, t, EV_IMU_LOST, -1, 0.0);
	}
	return n;
}

int FDIR_StarPre(LvFdir *f, const LvFdirCfg *c, int k, double t, int is_new, int sp_ok, double t_tag)
{
	if (k >= c->n_st || !f->st_ok[k] || !is_new || !sp_ok)
		return 0;
	if (t_tag <= f->st_last_tag[k] || t - t_tag > c->st_age_max) {
		/* stale: the same exposure again, or too old; persistently stale isolates the unit */
		f->st_stale[k]++;
		if (f->st_stale[k] == 1 || f->st_stale[k] % 25 == 0)
			FDIR_Event(f, t, EV_ST_STALE, k, f->st_stale[k]);
		if (f->st_stale[k] >= c->st_isol_n) {
			f->st_ok[k] = 0;
			FDIR_Event(f, t, EV_ST_ISOLATED, k, -1.0);
		}
		return 0;
	}
	f->st_stale[k] = 0;
	f->st_last_tag[k] = t_tag;
	if (t_tag - f->st_t_offer[k] < c->st_period - 1e-9)
		return 0;
	f->st_t_offer[k] = t_tag;
	return 1;
}

int FDIR_StarPost(LvFdir *f, const LvFdirCfg *c, int k, double t, int result, double d2, const double *z)
{
	int j, i, other = -1, others = 0;
	double dz = 0.0, nk = 0.0, nj = 0.0;
	if (result == NAV_FIX_DROPPED)
		return 0;
	for (i = 0; i < 3; i++)
		f->st_z[k][i] = z[i];
	f->st_t_z[k] = t;
	if (result == NAV_FIX_USED) {
		f->st_rej[k] = 0;
		f->st_suspect[k] = 0;
		f->st_t_acc[k] = t;
		return 0;
	}
	f->st_t_rej[k] = t;
	if (++f->st_rej[k] < c->st_isol_n)
		return 0;
	for (j = 0; j < c->n_st; j++)
		if (j != k && f->st_ok[j]) {
			others++;
			if (t - f->st_t_z[j] < 2.0 && (other < 0 || f->st_t_z[j] > f->st_t_z[other]))
				other = j;
		}
	if (other >= 0) {
		/* tracker-to-tracker: the same residual means navigation is off; different residuals mean a tracker is */
		for (i = 0; i < 3; i++) {
			dz += pow(z[i] - f->st_z[other][i], 2);
			nk += z[i] * z[i];
			nj += f->st_z[other][i] * f->st_z[other][i];
		}
		dz = sqrt(dz);
		FDIR_Event(f, t, EV_ST_XCHECK, k, dz * 206264.8);
		f->st_rej[k] = 0;
		f->st_suspect[k] = 0;
		if (dz > c->st_xgate) {
			int bad = nk >= nj ? k : other;
			f->st_ok[bad] = 0;
			FDIR_Event(f, t, EV_ST_ISOLATED, bad, d2);
			return 0;
		}
		FDIR_Event(f, t, EV_NAV_REACQ, k, d2);
		return 1;
	}
	if (others) {
		/* the others are silent (blinded): wait for a second opinion, but not for ever */
		if (!f->st_suspect[k]) {
			f->st_suspect[k] = 1;
			f->st_t_susp[k] = t;
			FDIR_Event(f, t, EV_ST_SUSPECT, k, d2);
		}
		if (t - f->st_t_susp[k] < c->st_hold)
			return 0;
	}
	/* single string (or the wait ran out): trust the tracker over the navigation */
	f->st_rej[k] = 0;
	f->st_suspect[k] = 0;
	FDIR_Event(f, t, EV_NAV_REACQ, k, d2);
	return 1;
}
