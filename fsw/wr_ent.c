/* wr_ent.c -- the waverider's hypersonic entry flight software (step 22). See wr_ent.h. */
#include <math.h>
#include <string.h>
#include "wr_ent.h"
#include "ent_common.h"
#include "taem_geo.h"

#define PI 3.14159265358979323846
#define D2R (PI / 180.0)
#define RE EC_RE
#define MU 3.986004418e14
#define G0 9.80665
#define OMEGA_E 7.292115e-5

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

/* ---------------- the reference drag profile (as sp_ent.c) ---------------- */
static double d_shape(const WeParams *p, double v, double k, double vrot)
{
	double ld = interp(v, p->v_tab, p->ld_tab, WE_N_V), cd = interp(v, p->v_tab, p->cd_tab, WE_N_V);
	double r = RE + 60e3, geff = fmax(MU / (r * r) - (v + vrot) * (v + vrot) / r, p->g_min);
	double d = k * fmin(geff / (ld * cos(p->sig0)), p->d_c);
	double rho_q = pow(p->q_max / (p->k_sg * v * v * v), 2.0) * p->r_nose;   /* density at which the nose sees q_max */
	double dq = 0.5 * rho_q * v * v * p->sref * cd / p->mass, dqb = p->qbar_max * p->sref * cd / p->mass;
	double dn = p->n_max * G0 / sqrt(1.0 + ld * ld);
	return fmin(fmin(d, dqb), fmin(dq, dn));
}

static double d_taem(const WeParams *p)
{
	return p->qbar_T * p->sref * interp(p->v_end, p->v_tab, p->cd_tab, WE_N_V) / p->mass;
}

static double d_ref_k(const WeParams *p, double v, double k, double vrot)
{
	double d1, dt, f;
	if (v >= p->v_tr)
		return d_shape(p, v, k, vrot);
	d1 = d_shape(p, p->v_tr, k, vrot);
	dt = d_taem(p);
	f = (v * v - p->v_end * p->v_end) / (p->v_tr * p->v_tr - p->v_end * p->v_end);
	return dt + (d1 - dt) * clampd(f, 0.0, 1.0);
}

double WE_RangePredict(const WeParams *p, double v, double k, double vrot)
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

/* the transition's reference drag: linear in specific energy E = V^2/2 + g h from here to the TAEM interface (v_end
 * at h_end), the drag now chosen so that the range it gives, dE/ds = -D, integrates to the range to go:
 * range = (E - E_T) ln(D / D_T) / (D - D_T). Potential energy counts: from 38 km at 1.5 km/s it is a third of it */
static double e_spec(double v, double h) { return 0.5 * v * v + G0 * h; }

static double d_trans(const WeParams *p, double v, double h, double range)
{
	double dt = d_taem(p), de = fmax(e_spec(v, h) - e_spec(p->v_end, p->h_end), 1.0), lo = 0.2 * dt, hi = 4.0 * dt;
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
void WE_Sizes(int *out)
{
	out[0] = (int)sizeof(WeSensors);
	out[1] = (int)sizeof(WeCommands);
	out[2] = (int)sizeof(WeParams);
	out[3] = (int)sizeof(WeState);
}

void WE_Defaults(WeParams *p)
{
	int i, j;
	memset(p, 0, sizeof(*p));
	p->jet_f = 5.0;
	p->x_hx = -10000.0;          /* the TAEM software's HAC exit */
	p->r_taem = 137.9e3;         /* the TAEM reference's start: range to go via the HAC (set from wr_alg's reference) */
	p->r_hac = 4000.0;           /* the TAEM software's HAC radius */
	p->bf_trim = -20.0;          /* the body flap trims nose up at every Mach and alpha of the entry (chapter 26) */
	p->sig0 = 40.0 * D2R;
	p->d_c = 6.0;
	p->v_tr = 1500.0;
	p->v_end = 760.0;            /* Mach 2.5 at the TAEM interface's 32.5 km */
	p->qbar_T = 3500.0;          /* the TAEM reference's dynamic pressure */
	p->h_end = 32500.0;          /* and its height there */
	p->q_max = 160e4;            /* nose heating rate the profile is capped at [W/m^2]: 40 mm nose (chapter 22) */
	p->k_sg = 1.7415e-4;
	p->r_nose = 0.040;
	p->n_max = 2.5;
	p->qbar_max = 8000.0;
	p->g_min = 1.0;
	p->tr_lo = 0.6;
	p->tr_hi = 2.0;
	p->ki_drag = 0.01;
	p->i_drag_max = 20.0;
	p->h_pre = 100e3;
	p->h_scale = 7200.0;
	p->wn = 0.04;
	p->wn_tr = 0.08;
	p->zeta = 0.7;
	p->d_pre = 0.5;
	p->hdot_pre = -20.0;
	p->k_lo = 0.3;
	p->k_hi = 3.0;
	p->sig_max = 80.0 * D2R;
	p->db_hi = 10.0 * D2R;
	p->db_lo = 10.0 * D2R;
	p->v_db_hi = 5000.0;
	p->v_db_lo = 760.0;
	p->dt_guid = 1.0;
	p->alpha_rate = 0.5 * D2R;
	p->k_sig = 0.5;
	p->sigdot_max = 5.0 * D2R;
	p->sigdot_lo = 15.0 * D2R;
	p->v_sig[0] = 1500.0;
	p->v_sig[1] = 3000.0;
	p->k_alpha = 0.5;
	p->ki_alpha = 0.05;
	p->k_beta = 0.5;
	/* rate-loop bandwidths [rad/s] (roll, pitch, yaw): the yaw loop is what damps the airframe's Dutch roll (open loop
	 * undamped above Mach 4); 3 rad/s gives it ~0.3, and roll at 2 keeps the roll loop's margins (chapter 26) */
	p->k_w[0] = 2.0;
	p->k_w[1] = 1.0;
	p->k_w[2] = 3.0;
	p->q_roll[0] = 300.0;
	p->q_roll[1] = 1000.0;
	p->q_pitch[0] = 300.0;
	p->q_pitch[1] = 700.0;
	p->db_rate = 0.3 * D2R;
	p->t_min_on = 0.004;
	p->da_max = 15.0;
	p->ki_w = 0.5;
	p->tau_i_max = 300.0;
	p->f_ay = 0.6;
	p->v_rud[0] = 1200.0;
	p->v_rud[1] = 1800.0;
	p->dr_max = 10.0;
	p->sb_nom = 15.0;
	p->v_sb[0] = 800.0;
	p->v_sb[1] = 1200.0;
	for (i = 0; i < 6; i++)
		for (j = 0; j < 4; j++)
			p->grp[i][j] = -1;
}

void WE_Init(WeState *s)
{
	memset(s, 0, sizeof(*s));
	s->mode = WE_PRE;
	s->side = 1.0;
	s->k = 1.0;
	s->t_guid = -1e9;
	s->t_prev = -1.0;
}

void WE_Step(WeState *s, const WeParams *p, const WeSensors *in, WeCommands *out)
{
	double dt = s->t_prev < 0.0 ? 1.0 / 60.0 : clampd(in->t - s->t_prev, 1e-4, 0.1);
	double C[3][3];
	EcAir air;
	const double *vh;
	double V, alpha, beta, drag, lift, r, g, hdot, gam, chi, sigma, qbar, cd, heat;
	double d, az, range, dpsi, tq[3], ew[3], wc[3], tj[3], on[WE_N_JET], geff, vei, vrot;
	int i, j;
	memset(out, 0, sizeof(*out));
	s->t_prev = in->t;
	EC_BodyToNed(in->phi, in->theta, in->psi, C);
	EC_Air(C, in->v_ned, in->f_b, &air);
	vh = air.vh;
	V = air.V;
	alpha = air.alpha;
	beta = air.beta;
	drag = air.drag;
	lift = air.lift;
	gam = air.gam;
	chi = air.chi;
	sigma = air.sigma;
	r = RE + in->h;
	g = MU / (r * r);
	hdot = -in->v_ned[2];
	vei = in->v_ned[1] + OMEGA_E * r * cos(in->lat);
	geff = g - (in->v_ned[0] * in->v_ned[0] + vei * vei) / r;
	vrot = OMEGA_E * r * cos(in->lat) * sin(chi);
	/* the drag coefficient at this alpha (hypersonic table), corrected by the Mach effect along the profile (at Mach 3
	 * and low alpha, wave drag makes it ~2.5 times the hypersonic value) */
	cd = interp(alpha / D2R, p->a_tab, p->c_drag, WE_N_A) * interp(V, p->v_tab, p->cd_tab, WE_N_V)
	     / interp(interp(V, p->v_tab, p->alpha_tab, WE_N_V), p->a_tab, p->c_drag, WE_N_A);
	qbar = in->h > p->h_pre ? 0.0 : p->mass * fmax(drag, 0.0) / (p->sref * cd);
	heat = p->k_sg * sqrt(2.0 * qbar / (V * V) / p->r_nose) * V * V * V;
	EC_Target(in->lat, in->lon, p->rw_lat, p->rw_lon, p->rw_hdg, p->x_hx, &d, &az);
	/* range to go as the TAEM software measures it: around the shorter heading-alignment circle, the vehicle placed in
	 * the runway frame at its true distance and bearing from the HAC exit; the entry ends where that equals the TAEM
	 * reference's start (r_taem), so the hand-over arrives on the TAEM reference's energy */
	{
		double lat_t = p->rw_lat + p->x_hx * cos(p->rw_hdg) / RE, lon_t = p->rw_lon + p->x_hx * sin(p->rw_hdg) / (RE * cos(p->rw_lat));
		double dl = in->lon - lon_t, tx, ty, arc;
		double bk = atan2(sin(dl) * cos(in->lat), cos(lat_t) * sin(in->lat) - sin(lat_t) * cos(in->lat) * cos(dl)) - p->rw_hdg;
		double x = p->x_hx + d * cos(bk), y = d * sin(bk);
		double r1 = TG_HacRange(p->x_hx, p->r_hac, 1.0, x, y, &tx, &ty, &arc), r2 = TG_HacRange(p->x_hx, p->r_hac, -1.0, x, y, &tx, &ty, &arc);
		range = fmin(r1, r2) - p->r_taem;
	}
	dpsi = wrap(az - chi);

	if (!s->init) {
		s->init = 1;
		s->alpha_cmd = alpha;
		s->side = dpsi >= 0.0 ? 1.0 : -1.0;
	}

	/* ---------------- guidance (as sp_ent.c) ---------------- */
	if (s->mode != WE_DONE && in->t - s->t_guid >= p->dt_guid - 1e-9) {
		double dg = in->t - s->t_guid > 10.0 ? p->dt_guid : in->t - s->t_guid, at;
		s->t_guid = in->t;
		if (s->mode == WE_PRE && drag > p->d_pre && hdot > p->hdot_pre && in->h < p->h_pre)
			s->mode = WE_GLIDE;
		if (s->mode == WE_GLIDE && V < p->v_tr)
			s->mode = WE_TRANS;
		if (V < p->v_end)
			s->mode = WE_DONE;
		if (s->mode == WE_PRE) {
			s->sigma_cmd = 0.0;
		} else if (s->mode != WE_DONE) {
			double dr, dddv, vdot = -drag - g * sin(gam), dm = fmax(drag, 0.05), ldm, ldc, sm, db;
			if (s->mode == WE_GLIDE) {
				double lo = p->k_lo, hi = p->k_hi;
				int it;
				for (it = 0; it < 30; it++) {
					double m = sqrt(lo * hi);
					if (WE_RangePredict(p, V, m, vrot) > fmax(range, 1e3))
						lo = m;
					else
						hi = m;
				}
				s->k = sqrt(lo * hi);
				dr = d_ref_k(p, V, s->k, vrot);
				dddv = (d_ref_k(p, V + 5.0, s->k, vrot) - d_ref_k(p, V - 5.0, s->k, vrot)) / 10.0;
			} else {
				double dfree = d_trans(p, V, in->h, fmax(range, 1e3));
				dr = clampd(dfree, p->tr_lo * d_taem(p), p->tr_hi * d_taem(p));
				/* the slope of the energy-linear profile; flat while the reference is held at a bound (the profile's
				 * slope, (D - D_T)/(E - E_T), would otherwise grow without limit as the energy runs out) */
				dddv = dr != dfree ? 0.0 : (dr - d_taem(p)) / (e_spec(V, in->h) - e_spec(p->v_end, p->h_end) + 1.0) * V;
			}
			s->d_ref = dr;
			/* the sink rate that keeps the drag on its reference: D = rho V^2 S CD / 2m with rho ~ exp(-h/H) gives
			 * Ddot/D = -hdot/H + 2 Vdot/V + CDdot/CD. The last term is the alpha profile's: pitching down from 26 to
			 * 12 deg halves CD in ~100 s, which the vehicle must make up by sinking faster */
			{
				double cdv = interp(V, p->v_tab, p->cd_tab, WE_N_V);
				double dcdv = (interp(V + 5.0, p->v_tab, p->cd_tab, WE_N_V) - interp(V - 5.0, p->v_tab, p->cd_tab, WE_N_V)) / 10.0;
				s->hdot_ref = clampd(-p->h_scale * (dddv * vdot / dr - 2.0 * vdot / V - dcdv * vdot / cdv), -200.0, 50.0);
			}
			s->i_drag = clampd(s->i_drag + (drag - dr) / dr * dg, -p->i_drag_max, p->i_drag_max);
			{
			double wn = s->mode == WE_TRANS ? p->wn_tr : p->wn;   /* the transition is shorter than the glide's drag-loop period */
			ldc = geff / dm + wn * wn * p->h_scale / (dm * dm) * (drag - dr) - 2.0 * p->zeta * wn / dm * (hdot - s->hdot_ref)
			      + p->ki_drag * s->i_drag;
			}
			ldm = fmax(lift / dm, 0.3);
			s->ld_cmd = ldc;
			sm = fmin(acos(clampd(ldc / ldm, -1.0, 1.0)), p->sig_max);
			db = p->db_lo + (p->db_hi - p->db_lo) * clampd((V - p->v_db_lo) / (p->v_db_hi - p->v_db_lo), 0.0, 1.0);
			if (s->side * dpsi < -db) {
				s->side = -s->side;
				s->reversals++;
			}
			s->sigma_cmd = s->side * sm;
		}
		at = interp(V, p->v_tab, p->alpha_tab, WE_N_V) * D2R;
		s->alpha_cmd += clampd(at - s->alpha_cmd, -p->alpha_rate * dg, p->alpha_rate * dg);
		s->range = range;
		s->dpsi = dpsi;
	}

	/* ---------------- control ---------------- */
	{
		/* the bank (and reversal) rate limit: low while the jets and weak surfaces roll the vehicle, higher once the
		 * ailerons are strong, so that the low-speed reversals lose less drag */
		double sdm = p->sigdot_lo + (p->sigdot_max - p->sigdot_lo) * smooth(V, p->v_sig);
		double e_sig = wrap(s->sigma_cmd - sigma), sigdot = clampd(p->k_sig * e_sig, -sdm, sdm);
		double e_a = s->alpha_cmd - alpha, gd, cd_, wt[3], I[3] = {p->ixx, p->iyy, p->izz};
		double wr = smooth(qbar, p->q_roll), wp = smooth(qbar, p->q_pitch), wy = 1.0 - smooth(V, p->v_rud);
		double sbw = 1.0 - smooth(V, p->v_sb);
		double qsc = qbar * p->sref * p->cref, qsb = qbar * p->sref * p->bref, de_t, de_i = 0.0, da = 0.0, dr = 0.0;
		double tys = 0.0, txs = 0.0, tza = 0.0, tzr = 0.0, da_lim = p->da_max, yaw_cap;
		double cmde = interp(V, p->v_tab, p->cm_de, WE_N_V), clda = interp(V, p->v_tab, p->cl_da, WE_N_V);
		double cnda = interp(V, p->v_tab, p->cn_da, WE_N_V), cndr = interp(V, p->v_tab, p->cn_dr, WE_N_V);
		if (s->mode != WE_DONE)
			s->i_alpha = clampd(s->i_alpha + e_a * dt, -0.3, 0.3);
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
		for (i = 0; i < 3; i++) {
			ew[i] = wc[i] - in->w[i];
			tq[i] = I[i] * p->k_w[i] * ew[i];
		}
		if (s->mode != WE_DONE && wp > 0.5)
			s->tau_i = clampd(s->tau_i + I[1] * p->ki_w * ew[1] * dt, -p->tau_i_max, p->tau_i_max);
		tq[1] += s->tau_i;
		/* pitch: elevons about the trim I-load */
		de_t = interp(V, p->v_tab, p->de_trim, WE_N_V);
		if (wp > 0.0 && qsc > 1.0 && fabs(cmde) > 1e-6) {
			de_i = clampd(wp * tq[1] / (qsc * cmde), -15.0, 15.0);
			tys = qsc * cmde * de_i;
		}
		/* yaw: what the yaw jets can give one way (both pairs) */
		yaw_cap = 0.0;
		for (j = 0; j < 4; j++)
			if (p->grp[4][j] >= 0)
				yaw_cap += fabs(p->jet_m[p->grp[4][j]][2]);
		/* yaw: the rudders take a growing share as alpha comes down and they come out of the body's shadow */
		if (wy > 0.0 && qsb > 1.0 && fabs(cndr) > 1e-6) {
			dr = clampd(wy * tq[2] / (qsb * cndr), -p->dr_max, p->dr_max);
			tzr = qsb * cndr * dr;
		}
		/* roll: the ailerons, limited to what the yaw that is left can cancel of their adverse yaw */
		if (wr > 0.0 && qsb > 1.0 && fabs(clda) > 1e-6) {
			double y_left = p->f_ay * yaw_cap + fabs(qsb * cndr) * p->dr_max * wy;
			if (fabs(cnda) > 1e-9 && p->f_ay >= 0.0)      /* f_ay < 0: no limit (a test switch, chapter 26's ablation) */
				da_lim = fmin(p->da_max, y_left / fabs(qsb * cnda));
			da = clampd(wr * tq[0] / (qsb * clda), -da_lim, da_lim);
			txs = qsb * clda * da;
			tza = qsb * cnda * da;
		}
		out->surf[0] = clampd(de_t + de_i + da, -30.0, 30.0);
		out->surf[1] = clampd(de_t + de_i - da, -30.0, 30.0);
		out->surf[2] = p->bf_trim;
		/* rudders: speedbrake split (left out, right in, as wr_alg.c) plus the yaw command */
		out->surf[3] = clampd(p->sb_nom * sbw + dr, -30.0, 30.0);
		out->surf[4] = clampd(-p->sb_nom * sbw + dr, -30.0, 30.0);
		tj[0] = tq[0] - txs;
		tj[1] = tq[1] - tys;
		tj[2] = tq[2] - tza - tzr;
		if (s->mode != WE_DONE)
			EC_Jets(s->resid, p->grp, p->jet_m, WE_N_JET, p->db_rate, p->t_min_on, tj, ew, dt, on);
		else
			for (j = 0; j < WE_N_JET; j++)
				on[j] = 0.0;
		for (j = 0; j < WE_N_JET; j++) {
			out->jet_on[j] = on[j];
			s->jet_imp += p->jet_f * on[j];
		}
		out->w_roll = wr;
		out->w_pitch = wp;
		out->w_yaw = wy;
		out->da = da;
		out->da_lim = da_lim;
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
}
