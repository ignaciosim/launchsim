/* taem_geo.h -- terminal-area energy management: the parts that do not depend on the vehicle, shared by the HL-20's
 * flight software (sp_alg.c, step 12) and the waverider's (wr_alg.c, step 21).
 *
 *   - the heading-alignment circle (HAC): the tangent point from the vehicle, the arc left, the range to go;
 *   - the reference profile (I-loads): altitude, its slope and energy height against range to go;
 *   - the air velocity in the runway frame (for the wind estimate), from airspeed, alpha, beta and the attitude.
 *
 * Runway frame: x along the runway from the threshold, y right; course chi = atan2(vy, vx). A HAC on side +1 has its
 * centre right of the extended centreline and is flown as a right turn; both exit at (x_hx, 0) on course 0.
 */
#ifndef TAEM_GEO_H
#define TAEM_GEO_H

/* range to go [m] via the HAC on one side: the tangent leg from (x, y), the arc, the final leg from the exit point to
 * the threshold. Also the tangent point (tx, ty) and the arc [rad]. Inside the circle: treated as on it. */
double TG_HacRange(double x_hx, double r_hac, double side, double x, double y, double *tx, double *ty, double *arc);

/* the arc [rad] left to fly from (x, y) on (or near) the circle on one side, measured from the radial direction */
double TG_HacArc(double x_hx, double r_hac, double side, double x, double y);

/* the reference at range to go R from n-point tables (range ascending): altitude, slope dh/dR, energy height; linear
 * beyond the ends, with the slope blended across breakpoints so that a sink-rate command built on it has no steps */
void TG_RefAt(const double *ref_r, const double *ref_h, const double *ref_e, int n, double R, double *h, double *dhdr,
              double *e);

/* the range to go at which the reference has energy height e (for choosing the HAC side at the start) */
double TG_RangeForEnergy(const double *ref_r, const double *ref_e, int n, double e);

/* the horizontal air velocity [m/s] in the runway frame: body axes from airspeed, alpha, beta, rotated by the attitude
 * (psi relative to the runway). In a steep bank at high alpha the velocity is far from the nose's heading. */
void TG_AirVelocity(double v, double alpha, double beta, double phi, double theta, double psi, double *ax, double *ay);

#endif
