/* ent_common.h -- entry flight software shared by the HL-20 demonstrator (sp_ent.c) and the waverider (wr_ent.c).
 * What does not depend on the vehicle: the attitude kinematics an entry needs (air angles and bank about the velocity
 * vector, from navigation and the accelerometers), the range and heading to the target, the eigenaxis slew, and the
 * reaction-jet selection with pulse modulation. Moved verbatim from sp_ent.c (step 22); the HL-20's entry is
 * bit-identical before and after. C99, no dependency on the simulator.
 */
#ifndef ENT_COMMON_H
#define ENT_COMMON_H

#define EC_RE 6371000.0        /* spherical Earth for the range to go [m] */

/* what navigation and the accelerometers say about the flight, with no air data (above Mach 5 there are none):
 * C: body -> NED; v_ned: Earth-relative velocity [m/s]; f_b: specific force, body axes [m/s^2] */
typedef struct {
	double vb[3], vh[3], vn[3];   /* velocity in body axes [m/s]; its direction in body axes and in NED */
	double V;                     /* Earth-relative speed [m/s] */
	double alpha, beta, sigma;    /* angle of attack, sideslip, bank about the velocity vector [rad] (no wind aloft) */
	double drag, lift;            /* measured [m/s^2] */
	double gam, chi;              /* flight-path angle, course [rad] */
} EcAir;

void EC_BodyToNed(double phi, double theta, double psi, double C[3][3]);
void EC_Air(double C[3][3], const double *v_ned, const double *f_b, EcAir *a);
/* great-circle range [m] and initial azimuth [rad] from (lat, lon) to the point x_hx [m] along the runway heading from
 * the threshold (rw_lat, rw_lon, rw_hdg) */
void EC_Target(double lat, double lon, double rw_lat, double rw_lon, double rw_hdg, double x_hx, double *range, double *az);
/* slew: the body rate that turns the body toward a desired attitude (desired x and z axes in NED), about the
 * eigenaxis, at k x angle up to wmax; returns the angle left [rad] */
double EC_Slew(double C[3][3], const double *xd, const double *zd, double k, double wmax, double *wc);
void EC_Unit(double *a);
/* reaction jets: per axis and sense a group of up to two pairs (grp: +roll, -roll, +pitch, -pitch, +yaw, -yaw; jet
 * indices, -1 unused), the primary pair first; sigma-delta modulation of the torque demand tj [N m] with a minimum
 * on-time and a rate deadband on the rate error ew; resid[6]: residual impulse per group [N m s] (state); on[n_jet]:
 * on-time within this cycle [s] */
void EC_Jets(double *resid, const int grp[6][4], const double (*jet_m)[3], int n_jet, double db_rate, double t_min_on,
             const double *tj, const double *ew, double dt, double *on);

#endif
