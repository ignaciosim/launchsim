/*
 * lv_rcs: the reaction-jet subsystem of the flight software (step 7).
 *
 * Attitude control asks for a moment (N m, body axes). This module turns it into on-times for individual jets:
 *   selection    the demand is split over the available jets of the active set (stage 2's set A until stage-2
 *                separation, then the kick stage's set B). Each jet's moment about the current CG comes from its
 *                position and direction (mission data) and the mass-properties model. The split is a small
 *                non-negative least-squares problem: every subset of up to four jets is tried, and the one that
 *                best matches the moment, with a light penalty on the net force (so that couples are preferred),
 *                wins. A failed or isolated jet simply leaves the candidate list.
 *   modulation   a jet can only be on or off, and not for less than its minimum on-time. The wanted on-time is
 *                accumulated; a pulse fires once the accumulator reaches the minimum, and the remainder carries to
 *                the next frame (a pulse-width/pulse-frequency modulator: the average impulse is right, delivered in
 *                pulses no shorter than the valve allows).
 *   FDIR (mode 1) on the kick stage, in the unpowered phases where nothing else makes a torque: over each window,
 *                the angular-momentum change the commanded pulses should have made is compared with the one the
 *                gyros measured. Each jet has its own moment direction, so the residual's direction says which jet:
 *                a residual along jet j's moment while j was not (fully) commanded = j stuck open; a residual
 *                opposite to j's moment, the size of what j was asked to give = j failed closed.
 *                Recovery: a stuck-open jet's pod is cut off by closing its latch valve (two jets lost); a
 *                failed-closed jet is removed from selection. The layout keeps every axis controllable either way.
 *   FDIR (mode 2) on stage 2 while its engine burns: the gimbal's moment is only roughly known, so pitch and yaw
 *                residuals say little, but the engine makes no roll moment. A persistent roll residual says "a jet
 *                pushing that way is stuck open" - one of four, each in a different pod. The latch-valve isolation
 *                search closes the candidate pods one at a time and watches the residual: when it goes away, the pod
 *                stays closed; otherwise the pod reopens and the next one is tried.
 */
#ifndef LV_RCS_H
#define LV_RCS_H

#include "lv_fdir.h"

#define LV_N_JET 16              /* 0-7: set A (stage 2), 8-15: set B (kick stage); pod = jet / 2 */
#define LV_N_POD (LV_N_JET / 2)

typedef struct {
	double pos[LV_N_JET][3];     /* structural frame: x aft from the nose, y right, z up [m] */
	double dir[LV_N_JET][3];     /* push direction, body axes */
	double F[LV_N_JET];          /* nominal thrust [N] */
	double tmin;                 /* minimum on-time [s] */
	double wf;                   /* weight of the net force in selection [m] */
	int fd_on, fd_win, fd_persist;
	double fd_thr;               /* stuck-open detection threshold [N m] */
} LvRcsCfg;

typedef struct {
	double acc[LV_N_JET];        /* modulator accumulators [s] */
	double on_prev[LV_N_JET];    /* on-times commanded last frame (what the gyros measure now) */
	int ok[LV_N_JET];            /* available for selection */
	int latch_closed[LV_N_POD];
	int set_prev;
	/* isolation search (mode 2) */
	int srch, srch_n, srch_i, srch_settle, srch_c[4], srch_sign, srch_cnt;
	double t_set;                /* when the active set last changed */
	/* FDIR window */
	int win_n, cand, cand_kind, cand_n;
	double t0, w0[3], H_exp[3], imp[LV_N_JET];
	int have_prev;
	/* telemetry */
	int pulses[LV_N_JET];
	double t_on[LV_N_JET];
} LvRcs;

void RCS_Init(LvRcs *r);

/* one frame: set 0 (A) or 1 (B); M_dem: demanded moment (body, N m); cg_x: CG from the nose [m]; I: principal
 * inertias; w: measured body rates (navigated); on: jet on-times for this frame [s]; fdir: jet FDIR mode now
 * (0 off, 1 full residual, 2 roll residual with latch-valve search) */
void RCS_Step(LvRcs *r, const LvRcsCfg *c, int set, int fdir, double t, double dt, const double *M_dem, double cg_x,
              const double *I, const double *w, double *on, LvFdir *f);

/* a jet's moment per newton about a CG at cg_x (body axes) */
void RCS_Arm(const LvRcsCfg *c, int j, double cg_x, double *m);

#endif
