/*
 * lv_gnc: guidance, navigation inputs, control and sequencing of a two-stage launcher (Electron class).
 *
 * Called once per control cycle by the harness (MIL: lv/fly.py through ctypes; later on a target). Units SI;
 * inertial frame = JSBSim's ECI (Earth-centred, aligned with ECEF at t = 0, z to the north pole).
 *
 *   LV_DefaultParams(&p);  LV_Init(state, &p, &sensors);  every cycle: LV_Step(state, &p, &sensors, &cmd);
 *
 * Phases: PAD (stage-1 ignition, release when thrust > 1.1 weight) -> VERTICAL -> KICK (pitch over towards the
 * launch azimuth) -> GRAVITY_TURN (zero angle of attack, air-relative) -> STAGING (cutoff, separation, coast,
 * stage-2 ignition) -> PEG (closed-loop Powered Explicit Guidance to the target orbit; plane steering; fairing
 * jettison above the atmosphere) -> ORBIT (cutoff at the predicted time, attitude hold).
 * Attitude: thrust-vector control on the burning stage's engine (pitch and yaw gimbal angles), roll by reaction jets.
 */
#ifndef LV_GNC_H
#define LV_GNC_H

enum { LV_PAD = 0, LV_VERTICAL, LV_KICK, LV_GRAVITY_TURN, LV_STAGING, LV_PEG, LV_ORBIT };

typedef struct {
	double t;            /* time since the start [s] */
	double r[3], v[3];   /* inertial position [m] and velocity [m/s] */
	double Cbi[9];       /* body -> inertial, row-major: x_i = Cbi * x_b (body x forward, y right, z down) */
	double w[3];         /* body rates p, q, r [rad/s] */
	double vab[3];       /* air-relative velocity in body axes [m/s] */
	double fb[3];        /* specific force in body axes [m/s2] (accelerometers) */
	double qbar;         /* dynamic pressure [Pa] */
	double alt;          /* altitude above the ellipsoid [m] */
	double mass;         /* [kg] (truth for now) */
	double cg_x;         /* centre of gravity, from the nose [m] */
	double inertia[3];   /* Ixx, Iyy, Izz [kg m2] */
	double thrust[2];    /* engine thrust [N] (truth for now) */
	double lat0;         /* launch site geocentric latitude [rad] (used by LV_Init) */
} LvSensors;

typedef struct {
	double throttle[2];      /* engine 0 (stage 1), engine 1 (stage 2): 0..1 */
	double gimbal[2][2];     /* [engine][0 pitch, 1 yaw] [rad], JSBSim's engine angles (+pitch: nose down) */
	double rcs_roll;         /* reaction-jet moment about body x [N m] */
	int release;             /* hold-down released */
	int sep1;                /* stage 1 separated */
	int fairing;             /* fairing jettisoned */
	int mode;                /* LV_PAD .. LV_ORBIT */
	double dcmd[3];          /* commanded thrust direction (inertial) */
	double att_err_deg;      /* angle between body x and dcmd */
	double tgo;              /* PEG time to go [s] (0 outside PEG) */
	double peg_A, peg_B;     /* PEG steering coefficients */
	double vn;               /* out-of-plane inertial velocity [m/s] */
} LvCommands;

typedef struct {
	double target_alt;       /* circular target orbit altitude [m] */
	double target_incl;      /* inclination [deg] */
	int southward;           /* launch towards the south (1) or the north (0) */
	double kick_t;           /* start the pitch-over this long after release [s] */
	double kick_deg;         /* pitch-over angle [deg] */
	double kick_rate;        /* [deg/s] */
	double ve[2];            /* effective exhaust velocities (Isp * g0) [m/s] */
	double x_eng[2];         /* engine gimbal points, from the nose [m] */
	double gimbal_max;       /* [rad] */
	double wn, zeta;         /* attitude loop natural frequency [rad/s] and damping */
	double rate_max;         /* attitude slew rate limit [rad/s] */
	double rcs_max;          /* reaction-jet moment limit [N m] */
	double wn_roll;          /* roll loop natural frequency [rad/s] */
	double fairing_alt, fairing_qbar;   /* jettison when above this altitude [m] and below this q [Pa] */
	double sep_delay, ign_delay;        /* after stage-1 cutoff: separation, stage-2 ignition [s] */
	double peg_cycle;        /* PEG update interval [s] */
	double peg_freeze;       /* stop updating PEG below this time to go [s] */
	double fn_max;           /* plane-steering limit (out-of-plane share of the thrust) */
	double mu, re;           /* gravitational parameter [m3/s2], equatorial radius [m] */
	double omega_e;          /* Earth rotation rate [rad/s] */
} LvParams;

int LV_ParamsSize(void);
int LV_SensorsSize(void);
int LV_CommandsSize(void);
int LV_StateSize(void);
void LV_DefaultParams(LvParams *p);
void LV_Init(void *state, const LvParams *p, const LvSensors *s);
void LV_Step(void *state, const LvParams *p, const LvSensors *s, LvCommands *c);

#endif
