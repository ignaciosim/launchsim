/*
 * sp_icd.h -- the interface between the simulator (lv/spcfs.py) and the spaceplane flight software under cFS
 * (README chapter 18). The pattern (a lock-step UDP bridge into an I/O app, which publishes on the Software Bus) is
 * adapted from the autoland project's SIM_IO.
 *
 * Every UDP packet: SpWireHeader_t, then a payload that is one of the flight software's own structures (fsw/sp_ent.h)
 * in the flight computer's native byte order and layout. The ground side adapts to the target (as ground systems do
 * from their telemetry database): on x86 it sends little-endian, on the LEON3 big-endian. The flight software copies
 * the bytes and needs no conversion code.
 *
 *   type          direction       payload                         reply
 *   SP_W_SENS     sim -> FSW      SeSensors (one cycle)           SP_W_CMDS: SeCommands, then SpTiming_t
 *   SP_W_PARAMS   sim -> FSW      SeParams (table image)          SP_W_ACK: status (int32) and the table size
 *   SP_W_RESET    sim -> FSW      none                            SP_W_ACK
 *   SP_W_PLAN     sim -> FSW      SpPlanReq_t (navigation, settings)  SP_W_PLANNED: SePlan, then the execution time (double, us)
 *
 * Execution times are measured on board with the system clock (OS_GetLocalTime, 1 us). On the emulated LEON3 the
 * clock is Renode's virtual time, which advances with the executed instructions at the CPU's nominal 100 MIPS:
 * there, 1 us is 100 instructions (README 19.7).
 */
#ifndef SP_ICD_H
#define SP_ICD_H

#include <stdint.h>

#define SP_ICD_VERSION 2u
#define SP_WIRE_MAGIC  0x53505731u /* "SPW1" */

#define SP_UDP_PORT_FSW    50200   /* SP_IO listens here */
#define SP_UDP_PORT_BRIDGE 50201   /* the simulator listens here */

enum { SP_W_SENS = 1, SP_W_CMDS = 2, SP_W_PARAMS = 3, SP_W_ACK = 4, SP_W_RESET = 5, SP_W_PLAN = 6, SP_W_PLANNED = 7 };

typedef struct
{
    uint32_t magic;
    uint32_t type;
    uint32_t seq;    /* echoed in the reply */
    uint32_t len;    /* payload bytes */
} SpWireHeader_t;

typedef struct
{
    int32_t  status;  /* 0: done; negative: the cFE status of the failed load */
    uint32_t size;    /* the flight software's sizeof of the structure concerned */
} SpAck_t;

typedef struct
{
    double gnc_us;    /* SP_GNC: SE_Step alone */
    double frame_us;  /* SP_IO: from the sensor packet received to the commands sent (the software bus, two task
                       * switches, SE_Step, and whatever interrupts ran meanwhile) */
} SpTiming_t;

/* SP_W_PLAN: run the deorbit planner (SE_PlanDeorbit) on board */
#include "sp_ent.h"
typedef struct
{
    SeSensors nav;    /* the navigation frame to plan from */
    SdParams sd;
    double   mass;    /* the mass estimate to plan with [kg] */
} SpPlanReq_t;

#endif
