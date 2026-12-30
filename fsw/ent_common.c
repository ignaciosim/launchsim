/* ent_common.c -- entry flight software shared by the HL-20 demonstrator and the waverider. See ent_common.h. */
#include <math.h>
#include "ent_common.h"

static double clampd(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }

void EC_BodyToNed(double phi, double theta, double psi, double C[3][3])
{
	double cf = cos(phi), sf = sin(phi), ct = cos(theta), st = sin(theta), cp = cos(psi), sp = sin(psi);
	C[0][0] = ct * cp;
	C[0][1] = sf * st * cp - cf * sp;
	C[0][2] = cf * st * cp + sf * sp;
	C[1][0] = ct * sp;
	C[1][1] = sf * st * sp + cf * cp;
	C[1][2] = cf * st * sp - sf * cp;
	C[2][0] = -st;
	C[2][1] = sf * ct;
	C[2][2] = cf * ct;
}

void EC_Air(double C[3][3], const double *v_ned, const double *f_b, EcAir *a)
{
	double lv[3];
	int i;
	for (i = 0; i < 3; i++)
		a->vb[i] = C[0][i] * v_ned[0] + C[1][i] * v_ned[1] + C[2][i] * v_ned[2];
	a->V = fmax(sqrt(a->vb[0] * a->vb[0] + a->vb[1] * a->vb[1] + a->vb[2] * a->vb[2]), 1.0);
	for (i = 0; i < 3; i++) {
		a->vh[i] = a->vb[i] / a->V;
		a->vn[i] = v_ned[i] / a->V;
	}
	a->alpha = atan2(a->vb[2], a->vb[0]);
	a->beta = asin(clampd(a->vh[1], -1.0, 1.0));
	a->drag = -(f_b[0] * a->vh[0] + f_b[1] * a->vh[1] + f_b[2] * a->vh[2]);
	for (i = 0; i < 3; i++)
		lv[i] = f_b[i] + a->drag * a->vh[i];
	a->lift = sqrt(lv[0] * lv[0] + lv[1] * lv[1] + lv[2] * lv[2]);
	a->gam = asin(clampd(-a->vn[2], -1.0, 1.0));
	a->chi = atan2(v_ned[1], v_ned[0]);
	{   /* bank about the velocity vector: the lift direction (body -z) against the vertical plane through v */
		const double *vn = a->vn;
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
		a->sigma = atan2(l[0] * er[0] + l[1] * er[1] + l[2] * er[2], l[0] * upp[0] + l[1] * upp[1] + l[2] * upp[2]);
	}
}

void EC_Target(double lat, double lon, double rw_lat, double rw_lon, double rw_hdg, double x_hx, double *range, double *az)
{
	double lat_t = rw_lat + x_hx * cos(rw_hdg) / EC_RE;
	double lon_t = rw_lon + x_hx * sin(rw_hdg) / (EC_RE * cos(rw_lat));
	double dlon = lon_t - lon;
	*range = EC_RE * acos(clampd(sin(lat) * sin(lat_t) + cos(lat) * cos(lat_t) * cos(dlon), -1.0, 1.0));
	*az = atan2(sin(dlon) * cos(lat_t), cos(lat) * sin(lat_t) - sin(lat) * cos(lat_t) * cos(dlon));
}

double EC_Slew(double C[3][3], const double *xd, const double *zd, double k, double wmax, double *wc)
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

void EC_Unit(double *a)
{
	double n = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
	if (n > 1e-12) {
		a[0] /= n;
		a[1] /= n;
		a[2] /= n;
	}
}

void EC_Jets(double *resid, const int grp[6][4], const double (*jet_m)[3], int n_jet, double db_rate, double t_min_on,
             const double *tj, const double *ew, double dt, double *on)
{
	int ax, j;
	for (j = 0; j < n_jet; j++)
		on[j] = 0.0;
	for (ax = 0; ax < 3; ax++) {
		int g = 2 * ax + (tj[ax] < 0.0), go = 2 * ax + (tj[ax] >= 0.0), pr;
		double cap = 0.0;
		if (fabs(ew[ax]) < db_rate) {             /* inside the rate deadband: no firing on this axis */
			resid[2 * ax] = resid[2 * ax + 1] = 0.0;
			continue;
		}
		resid[go] = 0.0;
		resid[g] += fabs(tj[ax]) * dt;
		for (pr = 0; pr < 2; pr++) {               /* primary pair, then the second pair */
			int a = grp[g][2 * pr], b = grp[g][2 * pr + 1];
			double tq, t_on;
			if (a < 0 || b < 0)
				continue;
			tq = fabs(jet_m[a][ax] + jet_m[b][ax]);
			cap += tq * dt;
			if (tq <= 0.0 || resid[g] < tq * t_min_on)
				break;
			t_on = fmin(resid[g] / tq, dt);
			on[a] += t_on;
			on[b] += t_on;
			resid[g] -= tq * t_on;
			if (t_on < dt)
				break;
		}
		resid[g] = fmin(resid[g], cap);            /* no wind-up beyond one cycle of full authority */
	}
	for (j = 0; j < n_jet; j++)
		on[j] = fmin(on[j], dt);
}
