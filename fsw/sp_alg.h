/* sp_alg.h -- the spaceplane's flight software from Mach 2.5 to a stop on the runway: terminal-area energy
 * management (TAEM, step 12) and approach and landing (step 11). Guidance, control laws, control allocation,
 * landing-gear and ground sequencing. C99, no dependency on the simulator.
 *
 * TAEM (the Space Shuttle's scheme, simplified): from the end of entry (~Mach 2.5, ~27 km, ~100 km out) to the
 * outer glideslope.
 *   ACQ    acquisition: fly to the tangent point of the heading-alignment circle (HAC)
 *   STURN  S-turn: too much energy for the range left, turn away until it is burnt off
 *   HAC    fly around the circle; it ends lined up with the runway, on the outer glideslope extended
 *   vertical: follow a reference altitude and energy against range-to-go (computed on the ground: I-loads), through
 *             an angle-of-attack command from the onboard lift table, inside alpha, qbar and load-factor limits
 *   speedbrake: pitch trim above Mach m_trim (it moves the elevons back towards neutral), energy below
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
#define SP_N_A 7           /* onboard aerodynamic tables: alpha 0, 5, ... 30 deg */
#define SP_N_M 7           /*                         x Mach 0.6, 0.9, 1.2, 1.5, 2.0, 2.5, 3.0 */
#define SP_N_REF 16        /* reference profile (I-load) points */

enum { SP_ACQ, SP_STURN, SP_HAC, SP_OGS, SP_PREFLARE, SP_IGS, SP_FLARE, SP_DEROTATE, SP_ROLLOUT, SP_STOPPED };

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
} SpSensors;

typedef struct {
	double surf[SP_N_SURF];
	double gear, brake, steer;        /* gear 0 up, 1 down; brake 0..1 (both mains); steer -1..1 */
	int mode, alloc_sat;
	/* telemetry */
	double h_ref, hdot_cmd, gam_cmd, gam, q_cmd, phi_cmd, de, da, dr, ddf, sb, v_eas, h_mg;
	double rtg, e_ref, e_err, alpha_cmd, n_cmd, side;   /* TAEM: range to go [m], energy height ref and error [m], ... */
} SpCommands;

typedef struct {
	/* vehicle */
	double mass, ixx, iyy, izz, sref, bref, cref;
	double xg_b, zg_b;                 /* main-gear contact point in body axes from the CG [m] (x fwd, z down) */
	/* onboard aerodynamic tables [Mach][alpha]: control derivatives [1/deg], sideslip derivatives [1/rad], and the lift
	 * coefficient at neutral elevons, speedbrake 10 deg (for the angle of attack the lift needs) */
	double cm_de[SP_N_M][SP_N_A], cl_da[SP_N_M][SP_N_A], cn_da[SP_N_M][SP_N_A], cl_dr[SP_N_M][SP_N_A], cn_dr[SP_N_M][SP_N_A];
	double cl_ddf[SP_N_M][SP_N_A], cn_ddf[SP_N_M][SP_N_A], cl_b[SP_N_M][SP_N_A], cn_b[SP_N_M][SP_N_A], c_lift[SP_N_M][SP_N_A];
	double alpha_mld[SP_N_M];          /* angle of attack of maximum L/D [rad] (the low-energy glide) */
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
	double k_nws;       /* nose-wheel steering: steer angle per rad/s of yaw-rate demand [s] */
	double k_dc, h_decrab, beta_max;   /* decrab: heading gain [1/s], main-gear height where it starts [m], the sideslip
	                                      it may build: beyond it, land with some crab [rad] */
	/* ---- TAEM (step 12) ---- */
	double taem;                       /* 1: start in TAEM (ACQ); 0: start on the outer glideslope */
	double ref_r[SP_N_REF], ref_h[SP_N_REF], ref_e[SP_N_REF];   /* I-loads: range to go [m] (ascending), altitude and
	                                                               energy height h + V^2/2g [m] */
	double r_hac, x_hx, hac_side;      /* HAC radius [m], exit point on the extended centreline [m], side (+1 right of the
	                                      centreline seen from the approach, -1 left, 0 choose at start from the energy) */
	double phi_taem, k_chi, k_rad, k_radd;   /* bank limit [rad]; course gain; HAC radial gains [rad/m, rad s/m] */
	double k_hh, hdot_lim, k_gt, n_max;      /* altitude -> sink-rate gain [1/s], its limit [m/s], path gain, load limit */
	double k_al, alpha_hi, alpha_lo_sub, alpha_lo_sup;   /* alpha loop [1/s]; alpha limits [rad] (low limit subsonic, at M>=2.5) */
	double qbar_lo, qbar_hi, k_qb;     /* dynamic-pressure limits [Pa] and how hard they push the sink rate [m/s per Pa] */
	double m_trim, de_trim, k_sbt;     /* speedbrake trims pitch above Mach m_trim: target elevon [deg], rate [1/s] */
	double sb_nom, k_sbe;              /* below m_trim: nominal speedbrake [deg], energy gain [deg/m] */
	double de_sturn, de_sturn_off, phi_sturn, de_low;   /* S-turn on/off at this energy excess [m], its bank; low-energy
	                                                       glide (max L/D) below this deficit [m] */
	double t_lead_hac;                 /* lead for the roll into the HAC [s] */
	double sb0;                        /* speedbrake at the TAEM hand-over [deg] */
	double p_taem;                     /* roll-rate limit in TAEM [rad/s]: supersonic rolls are slow */
	double tau_wind;                   /* wind estimate filter time constant [s] */
	double g_max;                      /* cap on the pitch loop's effectiveness scaling [deg per rad/s^2]: where the elevons
	                                      are weak, accept less bandwidth rather than outrun the actuators' rate limit */
	double k_rg;                       /* yaw-rate gain once the main wheels are down [1/s] (the tyres add yaw stiffness) */
} SpParams;

typedef struct {
	int mode, init;
	double t_prev, t_mode;
	double de_i, sb, sb_i, brake_i, gear, vg_prev;
	double x_pf0, x_pf1, xc, hc;       /* pre-flare arc: start, end, centre */
	double tau_f;                      /* flare time constant, fixed at flare entry [s] */
	double g1;                         /* outer glideslope over the ground, chosen at OGS entry from the wind [rad] */
	int ogs_ready, low_e;
	double side, sturn_dir, tx, ty;    /* HAC side, S-turn bank sign, tangent point */
	double wind[2];                    /* wind estimate in the runway frame (ground velocity - air velocity), filtered [m/s] */
} SpState;

void SP_Sizes(int *out);               /* sizeof SpSensors, SpCommands, SpParams, SpState */
void SP_Defaults(SpParams *p);
void SP_Init(SpState *s);
void SP_Step(SpState *s, const SpParams *p, const SpSensors *in, SpCommands *out);
/* the reference profile: height [m], flight-path angle [rad] (positive up) and its curvature d(gamma)/dx at x */
void SP_Profile(const SpState *s, const SpParams *p, double x, double *h, double *gam, double *dgam_dx);

#endif
