/* sp_ent.h -- the spaceplane's hypersonic entry flight software (step 13): from entry interface (~120 km, ~7.5 km/s)
 * to the TAEM interface (760 m/s Earth-relative, about Mach 2.5, ~29 km), where sp_alg.c takes over.
 * C99, no dependency on the simulator.
 *
 * Deorbit (step 14; only when the ground has uplinked a burn, dv_burn > 0):
 *   ORBIT  slew on the jets to the burn attitude and hold it: nose against the inertial velocity (the engine
 *          thrusts along +x), belly down
 *   BURN   at t_ig: engine on, attitude held, until the accelerometers have measured dv_burn; the mass estimate
 *          is then reduced by the rocket equation
 *   then PRE starts with a slew to the entry attitude (alpha from the profile, wings level, about the
 *   Earth-relative velocity)
 *
 * Guidance (the Space Shuttle's scheme, simplified; ~1 Hz):
 *   PRE    pre-entry: wings level, alpha held, until the first pull-up is over (drag > d_pre and hdot > hdot_pre)
 *   GLIDE  drag tracking: a reference drag profile against speed (capped by the nose heating rate and the load
 *          factor; an equilibrium glide at a nominal bank sig0, then constant drag d_c), scaled by one factor k
 *          solved each cycle so the predicted range (integral of V dV / D) equals the range to go
 *   TRANS  transition (below v_tr): drag linear in kinetic energy down to the TAEM interface's drag, solved
 *          each cycle from the range to go
 *   the drag error and the sink rate give the vertical L/D needed; bank magnitude = acos(that / measured L/D);
 *   bank sign: reversals keep the heading error to the target inside a deadband that widens as speed drops
 *   alpha: a profile against speed (I-load)
 * Control (60 Hz):
 *   rate command: bank about the velocity vector, alpha through pitch rate, sideslip through yaw rate, plus the
 *   velocity vector's own turn rate; moment demand from the rate errors x inertia
 *   allocation: each axis blends from the reaction jets to the surfaces with dynamic pressure (estimated from the
 *   measured drag): roll at q_roll, pitch at q_pitch; yaw stays on the jets (the rudder is in the body's shadow at
 *   these angles of attack), which also cancel the ailerons' adverse yaw. Pitch trim: elevons and lower body flaps
 *   scheduled with alpha. Jets: a jet-select table per axis and sense, minimum impulse bit, sigma-delta modulation.
 * Navigation is an input (truth in this step): position, Earth-relative velocity, attitude, rates, specific force.
 * No air data are used: above Mach 5 there are none (13.6). alpha, beta and bank come from the inertial velocity and
 * the attitude (no wind aloft), dynamic pressure from the drag.
 */
#ifndef SP_ENT_H
#define SP_ENT_H

#define SE_N_V 16      /* I-load tables against Earth-relative speed */
#define SE_N_A 11      /* onboard hypersonic aerodynamic tables: alpha 10, 12, ... 30 deg */
#define SE_N_JET 12
#define SE_N_SURF 7    /* wfl wfr bful bfur bfll bflr rud [deg], as sp_alg.h */

enum { SE_ORBIT, SE_BURN, SE_PRE, SE_GLIDE, SE_TRANS, SE_DONE };

typedef struct {
	double t;
	double lat, lon, h;        /* geodetic latitude, longitude [rad], height [m] */
	double v_ned[3];           /* Earth-relative velocity, north east down [m/s] */
	double phi, theta, psi;    /* attitude, NED Euler angles [rad] */
	double w[3];               /* body rates p, q, r [rad/s] */
	double f_b[3];             /* specific force, body axes [m/s^2] (accelerometers) */
} SeSensors;

typedef struct {
	double surf[SE_N_SURF];
	double jet_on[SE_N_JET];   /* on-time within this cycle [s] */
	int mode, reversals;
	double alpha, beta, sigma; /* navigation-derived [rad] */
	double alpha_cmd, sigma_cmd;
	double v, gam, hdot, drag, lift, qbar, heat;   /* [m/s], [rad], [m/s], [m/s^2], [m/s^2], estimated [Pa], [W/m^2] */
	double d_ref, hdot_ref, ld_cmd, k_range, range, dpsi;
	double tau[3];             /* moment demand [N m] */
	double w_roll, w_pitch;    /* surface share of roll and pitch */
	double jet_imp;            /* jet impulse since the start [N s] */
	double engine_on;          /* orbital engine: 1 on, 0 off */
	double dv;                 /* burn velocity change measured so far [m/s] */
	double att_err;            /* attitude error to the slew target [rad] (0 when not slewing) */
	double mass;               /* mass estimate [kg] */
} SeCommands;

typedef struct {
	double mass, ixx, iyy, izz, sref, bref, cref;
	double jet_f;                          /* thrust per jet [N] */
	double jet_m[SE_N_JET][3];             /* moment of each jet about the CG, body axes [N m] */
	/* target: the runway and the TAEM interface */
	double rw_lat, rw_lon, rw_hdg;         /* [rad] */
	double x_hx;                           /* the HAC exit, on the extended centreline [m] (negative: before the threshold) */
	double r_taem;                         /* entry ends this far (great circle) from the HAC exit [m] */
	/* I-loads against Earth-relative speed */
	double v_tab[SE_N_V], alpha_tab[SE_N_V], ld_tab[SE_N_V], cd_tab[SE_N_V];
	/* onboard hypersonic aerodynamics against alpha */
	double a_tab[SE_N_A], cm_de[SE_N_A], cl_da[SE_N_A], cn_da[SE_N_A], de_trim[SE_N_A], bf_trim[SE_N_A], c_drag[SE_N_A];
	/* guidance */
	double sig0, d_c, v_tr, v_end, qbar_T, q_max, k_sg, r_nose, n_max, h_scale, wn, zeta;
	double d_pre, hdot_pre, k_lo, k_hi, sig_max, db_hi, db_lo, v_db_hi, v_db_lo, dt_guid, alpha_rate;
	/* control */
	double qbar_max;                       /* dynamic-pressure cap on the drag profile [Pa] */
	double g_min;                          /* floor on gravity less centrifugal relief in the profile [m/s2] */
	double tr_lo, tr_hi, ki_drag, i_drag_max;   /* transition drag bounds (x TAEM drag); drag-error integral gain, limit */
	double k_sig, sigdot_max, k_alpha, ki_alpha, k_beta, k_w[3], q_roll[2], q_pitch[2], db_rate, t_min_on, da_max, ki_w, tau_i_max;
	int grp[6][4];                         /* jet select: +roll, -roll, +pitch, -pitch, +yaw, -yaw; jet indices, -1 unused */
	/* deorbit (uplinked by the ground; dv_burn 0: start in PRE at entry interface) */
	double t_ig, dv_burn;                  /* ignition time [s], burn velocity change [m/s] */
	double isp;                            /* orbital engine [s] */
	double k_att, w_slew, att_db;          /* slew: rate per attitude error [1/s], rate limit [rad/s], done below [rad] */
	double h_pre;                          /* pre-entry ends only below this height [m] */
} SeParams;

typedef struct {
	int mode, reversals, init;
	double side, k, t_guid, alpha_cmd, sigma_cmd, d_ref, hdot_ref, ld_cmd, range, dpsi;
	double i_alpha, t_prev, jet_imp, tau_i, i_drag;
	double mass, dv, att_err;
	int slew;
	double resid[6];                       /* sigma-delta residual impulse per jet group [N m s] */
} SeState;

/* ---------------- on-board deorbit planning (step 14b, sp_deorbit.c) ----------------
 * A background task, run once in ORBIT before the burn (the harness plays the scheduler; in cFS a low-priority app):
 * from the navigated state, find the passes near the target, solve the ignition time for each (burn, coast, a
 * point-mass pre-entry, then the guidance's own range prediction), take the first acceptable one. */
#define SE_N_ATM 12    /* on-board atmosphere: ln(density) at 40, 50, ... 150 km */
#define SE_N_CK 600    /* propagation checkpoints, every 300 s (2 days) */
#define SE_N_PASS 16

typedef struct {
	double f_oms;                          /* orbital engine thrust [N] */
	double h_ei;                           /* entry interface [m] */
	double plan_days;                      /* look-ahead window [day] */
	double pass_km;                        /* a pass: the ground track comes this close to the target [km] */
	double dpsi_max;                       /* largest acceptable heading error at the entry interface [rad] */
	double t_min_lead;                     /* earliest ignition after planning (time to slew) [s] */
	int pass_no;                           /* -1: the first pass with an acceptable heading error; else the pass_no-th
	                                        * reachable pass (0: the next), whatever its heading error */
	double atm_h[SE_N_ATM], atm_lnrho[SE_N_ATM];
} SdParams;

typedef struct {
	int ok, pass_no, n_pass, n_ck, n_eval;
	double t_plan, t_ig, t_bo, t_ei, t_glide;      /* flight-software time [s] */
	double mass_bo;                                /* mass after the burn [kg] */
	double ei_lat, ei_lon, ei_v, ei_gam, ei_range, ei_dpsi;   /* entry interface: [rad], [m/s], [rad], [m], [rad] */
	double glide_v, glide_range, glide_predict;    /* where the glide starts: speed, range to go, predicted range */
	double t_pass[SE_N_PASS], pass_km[SE_N_PASS], pass_dpsi[SE_N_PASS], pass_tig[SE_N_PASS];   /* [s from planning], [km], [rad], [s] */
} SePlan;                                          /* (the propagation checkpoints are static working memory in sp_deorbit.c) */

void SD_Defaults(SdParams *d);
int SE_PlanDeorbit(const SeParams *p, const SdParams *d, const SeSensors *in, double mass, SePlan *pl);
void SD_Sizes(int *out);                   /* sizeof SdParams, SePlan */

void SE_Sizes(int *out);                   /* sizeof SeSensors, SeCommands, SeParams, SeState */
void SE_Defaults(SeParams *p);
void SE_Init(SeState *s);
void SE_Step(SeState *s, const SeParams *p, const SeSensors *in, SeCommands *out);
double SE_RangePredict(const SeParams *p, double v, double k, double vrot);   /* the guidance's range prediction [m]
                                           * from Earth-relative speed v, range factor k, the Earth's rotation along the track vrot */

#endif
