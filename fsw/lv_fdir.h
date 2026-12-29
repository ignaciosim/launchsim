/*
 * lv_fdir: fault detection, isolation and recovery for the navigation sensors.
 *
 * Redundancy: up to LV_N_IMU IMUs (triplex: one failure is isolated by majority vote, a second is detected but can
 * no longer be attributed) and up to LV_N_ST star trackers.
 *
 * IMU, every frame:
 *   message checks:   status bit; range (rate and acceleration a launcher cannot have); stuck output (the same
 *                     non-zero pulse counts frame after frame)
 *   cross-channel:    each unit's increments (body axes), summed over a window, are compared with the median of the
 *                     healthy units; a unit off by more than the threshold in fd_persist consecutive windows is
 *                     isolated (needs three healthy units to tell which). Two levels run side by side: a short
 *                     window with a wide threshold isolates hard failures within a second, a long window with a
 *                     tight threshold catches slow, soft ones (a bias shift or a drift too small to see quickly).
 *                     With two units left a disagreement is logged (degraded: detected, not isolated)
 *   selection:        with three healthy units, the median of the three, component by component (mid-value select:
 *                     a failed unit cannot pull the output even before it is isolated). The median is taken of each
 *                     unit's ACCUMULATED output, and the selected increment is the change of that median: the units'
 *                     pulse counts are quantized with carry-over, exact only when summed, and a median of raw
 *                     per-frame counts would mix three rounding sequences into a rate error. With two units, mean;
 *                     when the set changes the caller reconfigures the navigation (its bias estimate belonged to the
 *                     old blend). Two units that disagree cannot be told apart: the configuration is declared
 *                     degraded and the navigation told to treat the blended bias as unknown and wandering, so that
 *                     the star fixes estimate it (the trackers become the arbiter)
 *   isolation is permanent for the flight.
 * Star trackers, per message:
 *   message checks:   status (a "no fix" status is not a fault: fairing, Sun, Earth, rate); stale data (time tag not
 *                     advancing, or too old); unit isolated
 *   after navigation's chi-square gate, st_isol_n consecutive rejections of one tracker: compare its residual
 *   (navigation vs tracker, inertial) with another healthy tracker's recent one. The comparison does not depend
 *   on navigation: if navigation is wrong, every tracker sees the same residual; if a tracker is wrong, the
 *   residuals differ.
 *                     residuals agree (within st_xgate)          => navigation is wrong: re-acquire the attitude
 *                     residuals differ                           => the tracker with the larger residual is faulty:
 *                                                                   isolate it
 *                     no recent residual from another tracker    => suspect: wait for a second opinion, at most
 *                     (blinded)                                     st_hold s, then re-acquire
 *                     no other healthy tracker                   => re-acquire (one tracker cannot tell its own fault
 *                                                                   from a navigation fault: the single-string risk)
 * Every decision is logged as an event (time, code, unit, value) for telemetry.
 */
#ifndef LV_FDIR_H
#define LV_FDIR_H

#define LV_N_IMU 3
#define LV_N_ST 2
#define LV_EV_N 64

enum {
	EV_IMU_INVALID = 1,      /* message status bad or out of range (value: frames so far) */
	EV_IMU_STUCK,            /* output frozen (value: frames) */
	EV_IMU_ISOLATED,         /* isolated by the cross-channel vote (value: deviation, rad or m/s per window) */
	EV_IMU_DISAGREE,         /* two units left and they disagree: detected, cannot isolate (value: deviation) */
	EV_IMU_LOST,             /* no healthy IMU left: navigation coasts */
	EV_NAV_RECONFIG,         /* the IMU set changed: navigation bias uncertainty reopened (value: units left) */
	EV_ST_STALE,             /* stale star-tracker data rejected (value: count) */
	EV_ST_ISOLATED,          /* tracker isolated: persistently rejected while another agreed (value: last d2) */
	EV_NAV_REACQ,            /* attitude re-acquired from a tracker (value: last d2) */
	EV_ST_SUSPECT,           /* tracker persistently rejected, no second opinion yet (value: last d2) */
	EV_IMU_SOFT,             /* isolated by the long-window (soft fault) test (value: normalized deviation) */
	EV_NAV_DEGRADED,         /* two IMUs disagree: navigation told the blended bias is unknown (value: units) */
	EV_ST_XCHECK,            /* tracker-to-tracker check made (value: residual difference, arcsec) */
	EV_JET_OPEN,             /* reaction jet stuck open (unit: jet; value: residual moment, N m) */
	EV_JET_CLOSED,           /* reaction jet failed closed (unit: jet; value: residual moment, N m) */
	EV_RCS_LATCH,            /* latch valve closed on a pod (unit: pod; value: the jet that caused it) */
	EV_RCS_TEST,             /* isolation search: pod latch closed to test it (unit: pod; value: roll residual, N m) */
	EV_RCS_NOTFOUND          /* isolation search tried every candidate pod without the residual going away */
};

typedef struct {
	double t;
	int code, unit;
	double val;
} LvEvent;

typedef struct {
	int n_imu, n_st;
	int win[2];              /* cross-channel windows, short and long [frames] */
	double thr_g[2], thr_a[2];   /* thresholds on the window sums [rad, m/s] */
	int persist;             /* consecutive windows over the threshold before isolation */
	int stuck_n;             /* identical non-zero frames to declare an IMU stuck */
	double rate_max, acc_max;    /* range limits [rad/s, m/s2] */
	double st_period;        /* offer a tracker's fixes to navigation at most this often [s] */
	double st_age_max;       /* oldest usable fix [s] */
	int st_isol_n;           /* consecutive rejections before deciding (isolate or re-acquire) */
	double st_xgate;         /* tracker-to-tracker residual agreement [rad] */
	double st_hold;          /* longest wait for a second opinion [s] */
} LvFdirCfg;

typedef struct {
	int imu_ok[LV_N_IMU];            /* healthy (not isolated) */
	int imu_inv[LV_N_IMU];           /* consecutive invalid frames */
	int stuck[LV_N_IMU], last[LV_N_IMU][6];
	double win_th[2][LV_N_IMU][3], win_dv[2][LV_N_IMU][3];
	int win_n[2], win_cnt[2][LV_N_IMU];
	int over[2][LV_N_IMU];
	int disagree;
	int lost;
	int st_ok[LV_N_ST];
	double st_last_tag[LV_N_ST], st_t_offer[LV_N_ST];
	int st_stale[LV_N_ST], st_rej[LV_N_ST], st_suspect[LV_N_ST];
	double st_t_acc[LV_N_ST];        /* last time a fix from this tracker was accepted */
	double st_t_rej[LV_N_ST];        /* ... rejected */
	double st_z[LV_N_ST][3], st_t_z[LV_N_ST];   /* last residual and its time */
	double st_t_susp[LV_N_ST];       /* when the wait for a second opinion began */
	double cum_th[LV_N_IMU][3], cum_dv[LV_N_IMU][3];   /* accumulated outputs, for mid-value select */
	double med_th[3], med_dv[3];     /* their median at the previous frame */
	int n_ev;
	LvEvent ev[LV_EV_N];             /* ring: event k is ev[k % LV_EV_N] */
} LvFdir;

void FDIR_Init(LvFdir *f, const LvFdirCfg *c);

/* IMU: per-unit body increments and message validity (status) for this frame, raw counts for the stuck check.
 * Outputs the blended increments; returns the number of units used (0: none); *reconfig set when the set changed. */
int FDIR_Imu(LvFdir *f, const LvFdirCfg *c, double t, double dt, double dth[LV_N_IMU][3], double dv[LV_N_IMU][3],
             const int *msg_ok, const int raw[LV_N_IMU][6], double *dth_o, double *dv_o, int *reconfig);
/* *reconfig: 1 = a unit was isolated, 2 = degraded (two units disagree) */

/* tracker k before navigation: 1 if this message should be offered to navigation */
int FDIR_StarPre(LvFdir *f, const LvFdirCfg *c, int k, double t, int is_new, int sp_ok, double t_tag);

/* tracker k after navigation's gate (NAV_FIX_*): returns 1 if the caller should re-acquire with this fix */
int FDIR_StarPost(LvFdir *f, const LvFdirCfg *c, int k, double t, int result, double d2, const double *z);

void FDIR_Event(LvFdir *f, double t, int code, int unit, double val);

#endif
