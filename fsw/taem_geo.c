/* taem_geo.c -- terminal-area energy management, the vehicle-independent parts. See taem_geo.h.
 * (Moved out of sp_alg.c, step 12, unchanged, when the waverider's TAEM (step 21) needed the same geometry.)
 */
#include <math.h>
#include "taem_geo.h"

#define PI 3.14159265358979323846

static double clampd(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }
static double wrap(double a) { return atan2(sin(a), cos(a)); }

double TG_HacArc(double x_hx, double r_hac, double side, double x, double y)
{
	double dx = x - x_hx, dy = y - side * r_hac;
	double chi_c = atan2(dy, dx) + side * 0.5 * PI;      /* course of the circle at the vehicle's radial, in the turn sense */
	return fmod(fmod(-side * chi_c, 2 * PI) + 2 * PI, 2 * PI);
}

double TG_HacRange(double x_hx, double r_hac, double side, double x, double y, double *tx, double *ty, double *arc)
{
	double cx = x_hx, cy = side * r_hac, dx = x - cx, dy = y - cy, d = hypot(dx, dy), R = r_hac;
	double b = atan2(dy, dx), a, best = 1e30, l = 0.0;
	int k;
	*tx = x;
	*ty = y;
	*arc = 0.0;
	if (d <= R * 1.0001) {            /* inside the circle: treat as on it */
		double chi = b + side * 0.5 * PI;
		*arc = fmod(fmod(-side * chi, 2 * PI) + 2 * PI, 2 * PI);
		return R * *arc - x_hx;
	}
	a = acos(R / d);
	for (k = -1; k <= 1; k += 2) {
		double px = cx + R * cos(b + k * a), py = cy + R * sin(b + k * a);
		double chi = atan2(py - y, px - x);                  /* course from the vehicle to that point */
		double chi_c = atan2(py - cy, px - cx) + side * 0.5 * PI;   /* course of the circle there, in the turn sense */
		if (fabs(wrap(chi - chi_c)) < 0.1) {
			double ar = fmod(fmod(-side * chi, 2 * PI) + 2 * PI, 2 * PI);
			double len = hypot(px - x, py - y) + R * ar - x_hx;
			if (len < best) {
				best = len;
				*tx = px;
				*ty = py;
				*arc = ar;
				l = len;
			}
		}
	}
	return l;
}

void TG_RefAt(const double *ref_r, const double *ref_h, const double *ref_e, int n, double R, double *h, double *dhdr,
              double *e)
{
	int k = 0;
	double f;
	while (k < n - 2 && R > ref_r[k + 1])
		k++;
	f = (R - ref_r[k]) / (ref_r[k + 1] - ref_r[k]);
	*dhdr = (ref_h[k + 1] - ref_h[k]) / (ref_r[k + 1] - ref_r[k]);
	/* the slope is blended towards the neighbouring segments' so that the sink-rate command has no steps at the
	 * table's breakpoints (each step would kick the angle of attack) */
	{
		double fc = clampd(f, 0.0, 1.0);
		if (fc < 0.5 && k > 0) {
			double s0 = (ref_h[k] - ref_h[k - 1]) / (ref_r[k] - ref_r[k - 1]);
			*dhdr = s0 + (*dhdr - s0) * (0.5 + fc);
		} else if (fc >= 0.5 && k < n - 2) {
			double s2 = (ref_h[k + 2] - ref_h[k + 1]) / (ref_r[k + 2] - ref_r[k + 1]);
			*dhdr = *dhdr + (s2 - *dhdr) * (fc - 0.5);
		}
	}
	*h = ref_h[k] + f * (ref_h[k + 1] - ref_h[k]);
	*e = ref_e[k] + f * (ref_e[k + 1] - ref_e[k]);
}

double TG_RangeForEnergy(const double *ref_r, const double *ref_e, int n, double e)
{
	int k = 0;
	while (k < n - 2 && e > ref_e[k + 1])
		k++;
	return ref_r[k] + (e - ref_e[k]) / (ref_e[k + 1] - ref_e[k]) * (ref_r[k + 1] - ref_r[k]);
}

void TG_AirVelocity(double v, double alpha, double beta, double phi, double theta, double psi, double *ax, double *ay)
{
	double ca = cos(alpha), sa = sin(alpha), cb = cos(beta), sbt = sin(beta);
	double ub = v * ca * cb, vb = v * sbt, wb = v * sa * cb;
	double cf = cos(phi), sf = sin(phi), ct = cos(theta), st = sin(theta), cp = cos(psi), sp = sin(psi);
	*ax = ct * cp * ub + (sf * st * cp - cf * sp) * vb + (cf * st * cp + sf * sp) * wb;
	*ay = ct * sp * ub + (sf * st * sp + cf * cp) * vb + (cf * st * sp - sf * cp) * wb;
}
