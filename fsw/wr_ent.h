/* wr_ent.h -- the waverider's hypersonic entry flight software (step 22): from the entry interface (120 km,
 * ~7.5 km/s) to the TAEM interface (Mach 2.5, ~32 km), where wr_alg.c takes over. C99, no dependency on the simulator.
 *
 * Guidance (the Space Shuttle's scheme, as the HL-20's in sp_ent.c; ~1 Hz):
 *   PRE    pre-entry: wings level, alpha held, until the first pull-up is over
 *   GLIDE  drag tracking against a reference drag profile against speed (capped by the nose heating rate, the dynamic
 *          pressure and the load; an equilibrium glide at a nominal bank, then constant drag), scaled by one range
 *          factor k solved each cycle so the predicted range (integral of V dV / D) equals the range to go
 *   TRANS  transition (below v_tr): drag linear in kinetic energy down to the TAEM interface's drag
 *   bank magnitude from the vertical L/D the drag error needs; its sign from reversals in a heading deadband
 *   alpha: a profile against speed (I-load): high while fast (low heating for the drag), down to the TAEM interface's
 * Control (60 Hz): what is the waverider's own
 *   rate command: bank about the velocity vector, alpha through pitch rate, sideslip through yaw rate, plus the
 *   velocity vector's own turn rate; moment demand from the rate errors x inertia
 *   allocation, per axis, between the reaction jets and the surfaces by estimated dynamic pressure:
 *     pitch: elevons (collectively) about the trim I-load; body flap fixed at its trim
 *     roll: elevons differentially, but only as much as the yaw jets can cancel their adverse yaw (the hypersonic
 *           lateral-control departure parameter is negative: rolling with the elevons alone yaws the vehicle the wrong
 *           way, and their yaw grows faster with dynamic pressure than the yaw jets' fixed torque); the roll jets do
 *           the rest
 *     yaw: the jets, blending to the rudders as the angle of attack comes down (below v_rud), with the speedbrake
 *           (rudders split) opening towards the TAEM interface's setting
 * Navigation is an input (truth in this step). No air data: alpha, beta and bank from the inertial velocity and the
 * attitude (no wind aloft), dynamic pressure from the measured drag.
 */
#ifndef WR_ENT_H
#define WR_ENT_H

#define WE_N_V 16      /* I-loads against Earth-relative speed */
#define WE_N_A 11      /* onboard drag coefficient against alpha: 0, 3, ... 30 deg */
#define WE_N_JET 12
#define WE_N_SURF 5    /* ell elr bf rul rur [deg], as wr_alg.h */

enum { WE_PRE, WE_GLIDE, WE_TRANS, WE_DONE };

typedef struct {
	double t;
	double lat, lon, h;        /* geodetic latitude, longitude [rad], height [m] */
	double v_ned[3];           /* Earth-relative velocity, north east down [m/s] */
	double phi, theta, psi;    /* attitude, NED Euler angles [rad] */
	double w[3];               /* body rates p, q, r [rad/s] */
	double f_b[3];             /* specific force, body axes [m/s^2] (accelerometers) */
} WeSensors;

typedef struct {
	double surf[WE_N_SURF];
	double jet_on[WE_N_JET];   /* on-time within this cycle [s] */
	int mode, reversals;
	double alpha, beta, sigma; /* navigation-derived [rad] */
	double alpha_cmd, sigma_cmd;
	double v, gam, hdot, drag, lift, qbar, heat;   /* [m/s], [rad], [m/s], [m/s^2], [m/s^2], estimated [Pa], [W/m^2] */
	double d_ref, hdot_ref, ld_cmd, k_range, range, dpsi;
	double tau[3];             /* moment demand [N m] */
	double w_roll, w_pitch, w_yaw;   /* surface share of roll, pitch, yaw */
	double da, da_lim;         /* aileron (differential elevon) and its yaw-jet limit [deg] */
	double jet_imp;            /* jet impulse since the start [N s] */
} WeCommands;

typedef struct {
	double mass, ixx, iyy, izz, sref, bref, cref;
	double jet_f;                          /* thrust per jet [N] */
	double jet_m[WE_N_JET][3];             /* moment of each jet about the CG, body axes [N m] */
	double rw_lat, rw_lon, rw_hdg;         /* the runway [rad] */
	double x_hx;                           /* the HAC exit, on the extended centreline [m] */
	double r_taem;                         /* entry ends at this range to go via the HAC (the TAEM reference's start) [m] */
	double r_hac;                          /* the HAC radius [m] */
	/* I-loads against Earth-relative speed, along the alpha profile: trimmed L/D and drag coefficient; elevon trim
	 * (body flap at bf_trim); per degree about that trim: pitch (Cm per deg of both elevons), roll and yaw (Cl, Cn per
	 * deg of aileron), yaw (Cn per deg of differential rudder) */
	double v_tab[WE_N_V], alpha_tab[WE_N_V], ld_tab[WE_N_V], cd_tab[WE_N_V];
	double de_trim[WE_N_V], cm_de[WE_N_V], cl_da[WE_N_V], cn_da[WE_N_V], cn_dr[WE_N_V];
	double a_tab[WE_N_A], c_drag[WE_N_A];  /* hypersonic drag coefficient against alpha (dynamic pressure from drag) */
	double bf_trim;                        /* body flap [deg] */
	/* guidance */
	double sig0, d_c, v_tr, v_end, h_end, qbar_T, q_max, k_sg, r_nose, n_max, h_scale, wn, wn_tr, zeta;
	double d_pre, hdot_pre, k_lo, k_hi, sig_max, db_hi, db_lo, v_db_hi, v_db_lo, dt_guid, alpha_rate;
	double qbar_max, g_min, tr_lo, tr_hi, ki_drag, i_drag_max, h_pre;
	/* control */
	double k_sig, sigdot_max, k_alpha, ki_alpha, k_beta, k_w[3], q_roll[2], q_pitch[2], db_rate, t_min_on, da_max, ki_w, tau_i_max;
	double f_ay;                           /* share of the yaw jets' torque the ailerons' adverse yaw may use (< 0: no limit) */
	double sigdot_lo, v_sig[2];            /* bank-rate limit below v_sig[0] (sigdot_max above v_sig[1]) */
	double v_rud[2];                       /* yaw blends from the jets to the rudders between these speeds [m/s] (low, high) */
	double dr_max, sb_nom, v_sb[2];        /* rudder yaw limit [deg]; speedbrake opens to sb_nom between v_sb (low, high) */
	int grp[6][4];                         /* jet select: +roll, -roll, +pitch, -pitch, +yaw, -yaw */
} WeParams;

typedef struct {
	int mode, reversals, init;
	double side, k, t_guid, alpha_cmd, sigma_cmd, d_ref, hdot_ref, ld_cmd, range, dpsi;
	double i_alpha, t_prev, jet_imp, tau_i, i_drag;
	double resid[6];
} WeState;

void WE_Sizes(int *out);               /* sizeof WeSensors, WeCommands, WeParams, WeState */
void WE_Defaults(WeParams *p);
void WE_Init(WeState *s);
void WE_Step(WeState *s, const WeParams *p, const WeSensors *in, WeCommands *out);
double WE_RangePredict(const WeParams *p, double v, double k, double vrot);

#endif
