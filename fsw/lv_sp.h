/*
 * lv_sp: sensor processing. Turns the raw device messages into what the navigation needs, the way a real flight
 * computer does:
 *   IMU:          pulse counts in the IMU's case frame -> angle and velocity increments in body axes (scale factors
 *                 and the nominal mounting from the mission data); status check.
 *   Star tracker: attitude of the tracker's own frame relative to J2000 (what real trackers output) -> attitude of
 *                 the body relative to the flight software's inertial frame, with the time tag of the exposure;
 *                 status check.
 *   Frames:       the flight software's inertial frame is the Earth-fixed frame frozen at T0 (= JSBSim's ECI). From
 *                 J2000 to it: precession (IAU 1976), optionally the main nutation term, then the Earth's rotation
 *                 angle at T0 (Greenwich sidereal time from the launch epoch, UT1 taken as UTC).
 */
#ifndef LV_SP_H
#define LV_SP_H

/* W: J2000 -> launch inertial frame, row-major (x_I = W x_J2000). jd_utc: Julian date of T0. */
void SP_FrameJ2000(double jd_utc, int nutation, double *W);

/* IMU message -> body increments; returns 0 if the message is not valid */
int SP_Imu(const int *cnt_th, const int *cnt_dv, int status, double lsb_th, double lsb_dv, const double *C_bc,
           double *dth_b, double *dv_b);

/* star-tracker message (q: tracker frame -> J2000, scalar first) -> body -> inertial matrix; returns 0 if not valid */
int SP_Star(const double *q_jt, int status, const double *W, const double *C_bt, double *C_bi);

#endif
