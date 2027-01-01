/* wr_alg.h -- the waverider's flight software from Mach 2.5 to the stop: terminal-area energy management (TAEM, step
 * 21), approach and landing (step 20). Guidance, control laws, control allocation, landing-gear and ground sequencing.
 * C99, no dependency on the simulator; the TAEM geometry is shared with the HL-20 (taem_geo.c).
 *
 * The vehicle (chapter 23) is unstable in pitch below Mach ~2: its centre of gravity is 6 % of the length behind the
 * subsonic neutral point, and a disturbance in angle of attack doubles in 0.13-0.21 s. Its Dutch roll is lightly
 * damped (0.02-0.04). The control laws make it fly like a stable, well-damped aircraft:
 *
 *   pitch:  pitch-rate command / attitude hold, as on the HL-20 (PI on the rate error), plus angle-of-attack feedback
 *           that cancels the airframe's measured instability and imposes a chosen stiffness (a partial dynamic
 *           inversion: the onboard model says what dCm/dalpha the airframe has; the law adds what is missing to reach
 *           the one wanted). All gains are scheduled with the dynamic pressure and the onboard control
 *           effectiveness, so the closed loop has the same dynamics at every speed.
 *   lateral: roll-rate command about the velocity vector, turn coordination, yaw damping and sideslip stiffness, all
 *           as demanded angular accelerations; the inertia tensor (including its large product of inertia) turns
 *           them into moments, the onboard aerodynamic model cancels the airframe's own sideslip moments, and an
 *           allocation solves for differential elevon and rudder (the aileron-rudder interconnect falls out of it).
 *   trim:   the body flap moves slowly to bring the elevons back towards neutral, keeping their range for control.
 *   speed:  the two rudders split as a speedbrake; the split always yields to yaw control.
 *   priority: pitch first (the airframe diverges without it), then roll, then yaw, then the speedbrake.
 *
 * TAEM guidance (the HL-20's, chapter 15, with this vehicle's own reference profile): fly to the tangent point of a
 * heading-alignment circle, around it onto the extended centreline; altitude against range to go from a reference
 * computed on the ground, the angle of attack from the onboard lift table; S-turns when the energy is too high, the
 * glide of maximum L/D when it is too low; the speedbrake on the energy error.
 *
 * Approach and landing guidance (the HL-20's, chapter 14, retuned): steep outer glideslope at constant speed on the speedbrake, circular
 * pre-flare, shallow inner glideslope, exponential flare on main-gear height, derotation, rollout with nose-wheel
 * steering and an autobrake. Runway frame: x along the runway from the threshold, y right, h up.
 */
#ifndef WR_ALG_H
#define WR_ALG_H

#define WR_N_SURF 5        /* ell elr bf rul rur [deg]: flaps trailing edge down positive, rudders trailing edge left */
#define WR_N_A 17          /* onboard aerodynamic tables: alpha -4, -2, ... 28 deg */
#define WR_N_M 10          /*                         x Mach 0.2, 0.4, 0.6, 0.8, 0.95, 1.1, 1.5, 2.0, 2.5, 3.0 */
#define WR_N_REF 16        /* TAEM reference profile: points */

enum { WR_ACQ, WR_STURN, WR_HAC, WR_OGS, WR_PREFLARE, WR_IGS, WR_FLARE, WR_DEROTATE, WR_ROLLOUT, WR_STOPPED };

typedef struct {
	double t;
	double pos[3];        /* runway frame: x, y, h of the CG above the runway [m] */
	double vel[3];        /* ground velocity in the runway frame: vx, vy, hdot [m/s] */
	double phi, theta, psi;   /* attitude [rad]; psi relative to the runway heading */
	double w[3];          /* body rates p, q, r [rad/s] */
	double vtas, qbar;    /* true airspeed [m/s], dynamic pressure [Pa] */
	double alpha, beta;   /* [rad] */
	double mach;
	double h_radar;       /* radar altimeter: height of the CG above the ground [m] (< 0: no data) */
	int wow_main, wow_nose;   /* weight on wheels */
} WrSensors;

typedef struct {
	double surf[WR_N_SURF];
	double gear, brake, steer;        /* gear 0 up, 1 down; brake 0..1 (both mains); steer -1..1 */
	int mode, alloc_sat;
	/* telemetry */
	double h_ref, hdot_cmd, gam_cmd, gam, q_cmd, phi_cmd, p_cmd, r_cmd, de, de_i, de_q, de_a, da, dr, sb, bf, v_eas, h_mg;
	double ma, mde, alpha_cmd;        /* onboard pitch stiffness [1/s^2] and elevon effectiveness [rad/s^2 per deg] */
	double rtg, e_ref, e_err, n_cmd, side;   /* TAEM: range to go [m], energy height reference and error [m], load
	                                            factor commanded, HAC side */
} WrCommands;

typedef struct {
	/* vehicle */
	double mass, ixx, iyy, izz, ixz, sref, bref, cref;   /* ixz: the inertia tensor's (1,3) element, body axes */
	double xg_b, zg_b;                 /* main-gear contact point in body axes from the CG [m] (x fwd, z down) */
	double wheelbase;                  /* nose to main gear [m] */
	/* onboard aerodynamic tables [Mach][alpha], about the CG: pitch stiffness dCm/dalpha [1/rad] and elevon
	 * effectiveness [1/deg, both elevons]; lateral control derivatives [1/deg] (aileron: left elevon down, right up;
	 * rudder: both rudders trailing edge left); sideslip derivatives [1/rad]; the lift coefficient, trimmed */
	double cm_a[WR_N_M][WR_N_A], cm_de[WR_N_M][WR_N_A], cm_bf[WR_N_M][WR_N_A];
	double cl_da[WR_N_M][WR_N_A], cn_da[WR_N_M][WR_N_A], cl_dr[WR_N_M][WR_N_A], cn_dr[WR_N_M][WR_N_A];
	double cl_b[WR_N_M][WR_N_A], cn_b[WR_N_M][WR_N_A], c_lift[WR_N_M][WR_N_A];
	/* approach geometry */
	double gam_ogs, x_ogs;             /* outer glideslope angle [rad] (positive down) and aim point [m] */
	double gam_igs, x_igs;             /* inner glideslope */
	double r_pf;                       /* pre-flare circle radius [m] */
	double v_ref;                      /* equivalent airspeed held on the OGS [m/s] */
	double k_wind;                     /* approach-speed additive per m/s of headwind */
	double tau_flare, hdot_td, h_gear; /* flare time constant [s], touchdown sink rate [m/s], gear-down height [m] */
	double theta_max, phi_max, phi_max_low, h_low;   /* limits [rad]; bank limit phi_max_low below h_low [m] */
	double alpha_max;                  /* angle-of-attack limit [rad] */
	double alpha0, cl_alpha;           /* zero-lift angle of attack [rad] and lift-curve slope [1/rad], landing */
	/* pitch control */
	double sas;                        /* 1: angle-of-attack feedback on (0: off, to show the divergence) */
	double ma_des;                     /* the pitch stiffness the law imposes: angular acceleration per radian of angle of
	                                      attack [1/s^2] (< 0: stable; the same at every speed) */
	double k_q, ki_q;                  /* pitch-rate loop: proportional [1/s] and integral [1/s^2] */
	double k_gam, k_h, k_th, q_max;    /* guidance: flight path [1/s], height [1/s], attitude [1/s]; rate limit [rad/s] */
	double mde_min;                    /* floor on the elevon effectiveness used to schedule [rad/s^2 per deg] */
	double de0;                        /* elevon at the hand-over, to start the pitch integrator [deg] */
	/* trim */
	double bf0, bf_min, bf_max, k_bf, de_trim, bf_rate;   /* body flap: start, range [deg], gain [1/s], target elevon
	                                                          [deg], rate [deg/s] */
	/* speed */
	double k_v, ki_v, sb_min, sb_max, sb_flare, sb_rate;  /* speedbrake [deg per m/s, deg/s per m/s, deg, deg/s] */
	double v_td, a_dec, x_td;          /* after the pre-flare the speedbrake flies a constant-deceleration speed profile:
	                                      touchdown airspeed [m/s], deceleration [m/s^2], expected touchdown point [m] */
	/* lateral */
	double k_y, k_yd, k_phi, p_max, k_p, k_r, k_beta;     /* track [rad/m, rad s/m]; bank [1/s]; roll-rate limit; roll
	                                                          and yaw rate loops [1/s]; sideslip stiffness [1/s^2] */
	double w_da, w_dr;                 /* allocation weights (larger: used less) */
	double k_dc, h_decrab, beta_max;   /* decrab: heading gain [1/s], main-gear height [m], sideslip allowed [rad] */
	/* ground */
	double derot_rate, elev_rollout, decel, k_brake, ki_brake, k_ys, k_yds, k_psis, k_rg, k_nws;
	double qbar_min;
	double tau_rdot;                   /* filter on the measured yaw acceleration (ground roll compensation) [s] */
	/* ---- TAEM (step 21) ---- */
	double taem;                       /* 1: start in TAEM (ACQ); 0: start on the outer glideslope */
	double ref_r[WR_N_REF], ref_h[WR_N_REF], ref_e[WR_N_REF];   /* I-loads: range to go [m] (ascending), altitude [m],
	                                                               energy height h + V^2/2g [m] */
	double r_hac, x_hx, hac_side;      /* HAC radius [m], exit point on the extended centreline [m], side (+1 right, -1
	                                      left, 0: choose at the start from the energy) */
	double phi_taem, k_chi, k_rad, k_radd;   /* bank limit [rad]; course gain; HAC radial gains [rad/m, rad s/m] */
	double k_hh, hdot_lim, k_gt, n_max;      /* altitude -> sink-rate gain [1/s], its limit [m/s], path gain [1/s], load
	                                            factor limit */
	double k_al, alpha_hi, alpha_lo;   /* angle-of-attack term [1/s]; the band TAEM flies in [rad] */
	double qbar_lo, qbar_hi, k_qb;     /* dynamic-pressure guards [Pa], and how hard they push the sink rate [m/s per Pa] */
	double sb_nom, k_sbe;              /* speedbrake on the energy: nominal [deg], gain [deg per m of energy height] */
	double de_sturn, de_sturn_off, de_low;   /* S-turn on / off at this energy excess [m]; max-L/D glide below this
	                                            deficit [m] (both widen beyond 40 km to go) */
	double t_lead_hac;                 /* lead for the roll into the HAC [s] */
	double sb0;                        /* speedbrake at the TAEM interface [deg] */
	double p_taem;                     /* roll-rate limit in TAEM [rad/s] */
	double tau_wind;                   /* wind estimate filter time constant [s] */
	double dn_max;                     /* the path loop's incremental load factor limit [g]: at Mach 2.5 a flight-path
	                                      gain of 0.5 1/s asks for 40 g per radian, so the demand is limited in g */
	double q_taem;                     /* pitch-rate limit in TAEM [rad/s] */
	double x_mep, f_mep, de_mep, r_mep; /* minimum entry point: its HAC exit [m]; taken when the energy is short by more
	                                       than f_mep of the energy still to lose plus de_mep [m], inside r_mep [m] */
	double k_p_sup, m_kp[2];            /* TAEM roll-rate gain above Mach m_kp[1] (k_p below m_kp[0]; blended between):
	                                       lower where the ailerons are weak (chapter 26) */
	double alpha_mld[WR_N_M];          /* angle of attack of maximum L/D, trimmed, by Mach [rad] */
	double tau_qc;                     /* approach and landing: time constant of the pitch-rate command's prefilter [s]
	                                      (0: none). Smooths the steps at the pre-flare (curvature 0 -> V^2/r) so the
	                                      elevons stay off their rate limit (chapter 29.9) */
} WrParams;

typedef struct {
	int mode, init;
	double t_prev, t_mode;
	double de_i, a_m, sb, sb_i, bf, brake_i, gear, vg_prev;   /* a_m: the command model's angle of attack above trim [rad] */
	double x_pf0, x_pf1, xc, hc;       /* pre-flare arc: start, end, centre */
	double tau_f;                      /* flare time constant, fixed at flare entry [s] */
	double g1;                         /* outer glideslope over the ground, chosen at OGS entry from the wind [rad] */
	int ogs_ready;
	double r_prev, rdot_f;              /* yaw rate at the previous cycle [rad/s], filtered yaw acceleration [rad/s^2] */
	double side, tx, ty, sturn_dir;     /* TAEM: HAC side, tangent point [m], S-turn direction */
	int low_e;                          /* in the maximum-L/D glide */
	double wind[2];                     /* wind estimate, runway frame [m/s] */
	int mep;                            /* the HAC moved to the minimum entry point */
	double x_hx;                        /* the HAC exit in use [m]: x_hx, or x_mep */
	double qc_f;                        /* the prefiltered pitch-rate command [rad/s] */
	int qc_on;                          /* the prefilter holds a value */
} WrState;

void WR_Sizes(int *out);               /* sizeof WrSensors, WrCommands, WrParams, WrState */
void WR_Defaults(WrParams *p);
void WR_Init(WrState *s);
void WR_Step(WrState *s, const WrParams *p, const WrSensors *in, WrCommands *out);
/* the reference profile: height [m], flight-path angle [rad] (positive up) and its curvature d(gamma)/dx at x */
void WR_Profile(const WrState *s, const WrParams *p, double x, double *h, double *gam, double *dgam_dx);
/* the pitch law's elevon effectiveness and stiffness at (qbar, alpha, Mach), as scheduled [rad/s^2 per deg, 1/s^2] */
void WR_PitchSchedule(const WrParams *p, double qbar, double alpha, double mach, double *mde, double *ma);

#endif
