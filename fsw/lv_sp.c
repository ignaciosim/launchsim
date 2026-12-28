/* lv_sp: see lv_sp.h */
#include <math.h>
#include <string.h>
#include "lv_sp.h"

#define AS2R (3.14159265358979323846 / 180.0 / 3600.0)
#define D2R (3.14159265358979323846 / 180.0)

static void mm3(const double *A, const double *B, double *O)   /* O = A B */
{
	double T[9];
	int i, j;
	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++)
			T[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j];
	memcpy(O, T, sizeof(T));
}

/* frame (passive) rotations about x, y, z */
static void R1(double a, double *M) { double c = cos(a), s = sin(a); double t[9] = {1, 0, 0, 0, c, s, 0, -s, c}; memcpy(M, t, sizeof(t)); }
static void R2(double a, double *M) { double c = cos(a), s = sin(a); double t[9] = {c, 0, -s, 0, 1, 0, s, 0, c}; memcpy(M, t, sizeof(t)); }
static void R3(double a, double *M) { double c = cos(a), s = sin(a); double t[9] = {c, s, 0, -s, c, 0, 0, 0, 1}; memcpy(M, t, sizeof(t)); }

void SP_FrameJ2000(double jd_utc, int nutation, double *W)
{
	double d = jd_utc - 2451545.0, T = (d + 69.184 / 86400.0) / 36525.0;     /* TT ~ UTC + 69.184 s */
	double zeta = (2306.2181 * T + 0.30188 * T * T + 0.017998 * T * T * T) * AS2R;
	double z = (2306.2181 * T + 1.09468 * T * T + 0.018203 * T * T * T) * AS2R;
	double th = (2004.3109 * T - 0.42665 * T * T - 0.041833 * T * T * T) * AS2R;
	double eps0 = (23.439291 - 0.0130042 * T) * D2R, dpsi = 0.0, deps = 0.0, gmst, A[9], B[9];
	if (nutation) {                          /* the 18.6-year term: 17 arcsec in longitude, 9 in obliquity */
		double om = (125.04452 - 1934.136261 * T) * D2R;
		dpsi = -17.20 * sin(om) * AS2R;
		deps = 9.20 * cos(om) * AS2R;
	}
	/* precession P = R3(-z) R2(th) R3(-zeta) */
	R3(-zeta, W);
	R2(th, A);
	mm3(A, W, W);
	R3(-z, A);
	mm3(A, W, W);
	/* nutation N = R1(-(eps0 + deps)) R3(-dpsi) R1(eps0) */
	R1(eps0, A);
	R3(-dpsi, B);
	mm3(B, A, A);
	R1(-(eps0 + deps), B);
	mm3(B, A, A);
	mm3(A, W, W);
	/* Earth rotation: apparent sidereal time = mean + equation of the equinoxes */
	gmst = fmod(280.46061837 + 360.98564736629 * d, 360.0) * D2R + dpsi * cos(eps0 + deps);
	R3(gmst, A);
	mm3(A, W, W);
}

int SP_Imu(const int *cnt_th, const int *cnt_dv, int status, double lsb_th, double lsb_dv, const double *C_bc,
           double *dth_b, double *dv_b)
{
	double th[3], dv[3];
	int i;
	if (!(status & 1))
		return 0;
	for (i = 0; i < 3; i++) {
		th[i] = cnt_th[i] * lsb_th;
		dv[i] = cnt_dv[i] * lsb_dv;
	}
	for (i = 0; i < 3; i++) {
		dth_b[i] = C_bc[3 * i] * th[0] + C_bc[3 * i + 1] * th[1] + C_bc[3 * i + 2] * th[2];
		dv_b[i] = C_bc[3 * i] * dv[0] + C_bc[3 * i + 1] * dv[1] + C_bc[3 * i + 2] * dv[2];
	}
	return 1;
}

int SP_Star(const double *q, int status, const double *W, const double *C_bt, double *C_bi)
{
	double w = q[0], x = q[1], y = q[2], z = q[3], n = sqrt(w * w + x * x + y * y + z * z), Cjt[9], Ctb[9];
	int i, j;
	if (status != 0 || n < 0.5)
		return 0;
	w /= n; x /= n; y /= n; z /= n;
	Cjt[0] = 1 - 2 * (y * y + z * z); Cjt[1] = 2 * (x * y - w * z);     Cjt[2] = 2 * (x * z + w * y);
	Cjt[3] = 2 * (x * y + w * z);     Cjt[4] = 1 - 2 * (x * x + z * z); Cjt[5] = 2 * (y * z - w * x);
	Cjt[6] = 2 * (x * z - w * y);     Cjt[7] = 2 * (y * z + w * x);     Cjt[8] = 1 - 2 * (x * x + y * y);
	for (i = 0; i < 3; i++)               /* C_tb = C_bt^T */
		for (j = 0; j < 3; j++)
			Ctb[3 * i + j] = C_bt[3 * j + i];
	/* C_bi = W C_jt C_tb */
	mm3(W, Cjt, C_bi);
	mm3(C_bi, Ctb, C_bi);
	return 1;
}
