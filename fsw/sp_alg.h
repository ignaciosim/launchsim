/* sp_alg.h -- the spaceplane's approach and landing flight software (step 11): guidance, control laws, control
 * allocation, landing-gear and ground sequencing, from the end of energy management (~3 km, lined up with the
 * runway) to a stop on the runway. C99, no dependency on the simulator.
 *
 * Structure (adapted from the autoland project's 737 law: cascaded loops, a flare on radar height, derotation,
 * rollout on the centreline, autobrake; the approach geometry is the Space Shuttle's, scaled):
 *   vertical: OGS (steep outer glideslope, speed on the speedbrake) -> PREFLARE (circular pull-up) -> IGS
 *             (shallow inner glideslope) -> FLARE (exponential on main-gear height) -> DEROTATE -> ROLLOUT
 *             guidance gives a flight-path command; the pitch loop is rate command / attitude hold
 *   lateral:  centreline guidance -> bank command -> roll-rate command; yaw damper + turn coordination;
 *             roll and yaw moments allocated over ailerons, rudder and differential body flaps
 *   ground:   speedbrake open, nose-wheel steering + rudder on the centreline, autobrake to a deceleration
 * Runway frame: x along the runway from the threshold (the vehicle arrives from x < 0), y right, h up.
 */
#ifndef SP_ALG_H
#define SP_ALG_H

#define SP_N_SURF 7        /* wfl wfr bful bfur bfll bflr rud [deg]: TED positive, rudder TEL */
#define SP_N_A 7           /* onboard control-derivative table: alpha 0, 5, ... 30 deg */

enum { SP_OGS, SP_PREFLARE, SP_IGS, SP_FLARE, SP_DEROTATE, SP_ROLLOUT, SP_STOPPED };

typedef struct {
	double t;
	double pos[3];        /* runway frame: x, y, h of the CG above the runway [m] */
	double vel[3];        /* ground velocity in the runway frame: vx, vy, hdot [m/s] */
	double phi, theta, psi;   /* attitude [rad]; psi relative to the runway heading */
	double w[3];          /* body rates p, q, r [rad/s] */
	double vtas, qbar;    /* true airspeed [m/s], dynamic pressure [Pa] */
	double alpha, beta;   /* [rad] */
	double h_radar;       /* radar altimeter: height of the CG above the ground [m] (< 0: no data) */
	int wow_main, wow_nose;   /* weight on wheels */
} SpSensors;

typedef struct {
	double surf[SP_N_SURF];
	double gear, brake, steer;        /* gear 0 up, 1 down; brake 0..1 (both mains); steer -1..1 */
	int mode, alloc_sat;
	/* telemetry */
	double h_ref, hdot_cmd, gam_cmd, gam, q_cmd, phi_cmd, de, da, dr, ddf, sb, v_eas, h_mg;
} SpCommands;

typedef struct {
	/* vehicle */
	double mass, ixx, iyy, izz, sref, bref, cref;
	double xg_b, zg_b;                 /* main-gear contact point in body axes from the CG [m] (x fwd, z down) */
	double cm_de[SP_N_A], cl_da[SP_N_A], cn_da[SP_N_A], cl_dr[SP_N_A], cn_dr[SP_N_A], cl_ddf[SP_N_A], cn_ddf[SP_N_A];
	/* approach geometry */
	double gam_ogs, x_ogs;             /* outer glideslope angle [rad] (positive down) and aim point [m] */
	double gam_igs, x_igs;             /* inner glideslope */
	double r_pf;                       /* pre-flare circle radius [m] */
	double v_ref;                      /* equivalent airspeed held on the OGS [m/s] */
	double tau_flare, hdot_td, h_gear; /* flare time constant [s], touchdown sink rate [m/s], gear-down height [m] */
	double theta_max, phi_max, phi_max_low, h_low;   /* limits [rad]; bank limit phi_max_low below h_low [m] */
	/* gains */
	double k_q, ki_q, k_gam, k_h, q_max;              /* pitch */
	double k_v, ki_v, sb_min, sb_max, sb_flare, sb_rate;   /* speedbrake [deg, deg/s] */
	double k_y, k_yd, k_phi, p_max, k_p, k_r, k_beta;  /* lateral */
	double w_da, w_dr, w_ddf;          /* allocation weights (larger: used less) */
	double derot_rate, elev_rollout, decel, k_brake, ki_brake, k_ys, k_yds, k_psis;   /* ground */
	double qbar_min;
	double alpha0;      /* zero-lift angle of attack, landing configuration [rad] */
	double cl_alpha;    /* lift-curve slope, landing configuration [1/rad] */
	double k_th;        /* pitch-attitude loop gain [1/s] */
	double k_wind;      /* approach-speed additive per m/s of headwind */
	double de0;         /* elevator at the hand-over (from the previous phase), to start the pitch integrator [deg] */
	double cl_beta, cn_beta;   /* the airframe's own sideslip moments (dihedral effect, weathervane) [1/rad] */
	double k_nws;       /* nose-wheel steering: steer angle per rad/s of yaw-rate demand [s] */
	double k_dc, h_decrab, beta_max;   /* + the sideslip the decrab may build: beyond it, land with some crab [rad] */   /* decrab: heading-alignment gain [1/s], main-gear height where it starts [m] */
} SpParams;

typedef struct {
	int mode, init;
	double t_prev, t_mode;
	double de_i, sb, sb_i, brake_i, gear, vg_prev;
	double x_pf0, x_pf1, xc, hc;       /* pre-flare arc: start, end, centre */
	double tau_f;                      /* flare time constant, fixed at flare entry [s] */
	double g1;                         /* outer glideslope over the ground, chosen at start from the wind [rad] */
} SpState;

void SP_Sizes(int *out);               /* sizeof SpSensors, SpCommands, SpParams, SpState */
void SP_Defaults(SpParams *p);
void SP_Init(SpState *s);
void SP_Step(SpState *s, const SpParams *p, const SpSensors *in, SpCommands *out);
/* the reference profile: height [m], flight-path angle [rad] (positive up) and its curvature d(gamma)/dx at x */
void SP_Profile(const SpState *s, const SpParams *p, double x, double *h, double *gam, double *dgam_dx);

#endif
