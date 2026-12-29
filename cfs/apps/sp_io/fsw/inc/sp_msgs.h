/*
 * sp_msgs.h -- Software Bus message IDs and layouts shared by SP_IO and SP_GNC. Topic IDs 0xE0-0xE7 are unused by
 * the cFS lab apps (commands from 0x1800, telemetry from 0x0800 on cpu1).
 */
#ifndef SP_MSGS_H
#define SP_MSGS_H

#include "cfe.h"
#include "sp_icd.h"
#include "sp_ent.h"

#define SP_GNC_CMD_MID      0x18E0   /* SP_GNC commands (function codes below) */
#define SP_GNC_SEND_HK_MID  0x18E1
#define SP_IO_CMD_MID       0x18E4
#define SP_IO_SEND_HK_MID   0x18E5

#define SP_GNC_HK_TLM_MID   0x08E0
#define SP_GNC_OUT_MID      0x08E2   /* SeCommands, every cycle, SP_GNC -> SP_IO */
#define SP_GNC_ACK_MID      0x08E3   /* acknowledgement of RESET / LOAD_PARAMS */
#define SP_IO_HK_TLM_MID    0x08E4
#define SP_IO_SENS_MID      0x08E5   /* SeSensors, every cycle, SP_IO -> SP_GNC */
#define SP_GNC_PLAN_MID     0x08E6   /* the deorbit plan, SP_GNC -> SP_IO, in answer to SP_GNC_PLAN_CC */

/* SP_GNC function codes */
#define SP_GNC_NOOP_CC        0
#define SP_GNC_RESET_CC       1   /* SE_Init: the flight software's state back to power-on */
#define SP_GNC_LOAD_PARAMS_CC 2   /* load the parameter table (I-loads, target, uplinked burn) from the message */
#define SP_GNC_PLAN_CC        3   /* run the deorbit planner from the navigation frame in the command */

typedef struct { CFE_MSG_TelemetryHeader_t TelemetryHeader; SeSensors Payload; } SpSensMsg_t;
typedef struct { CFE_MSG_TelemetryHeader_t TelemetryHeader; SeCommands Payload; double ExecUs; } SpOutMsg_t;
typedef struct { CFE_MSG_CommandHeader_t CommandHeader; SpPlanReq_t Payload; } SpPlanCmd_t;
typedef struct { CFE_MSG_TelemetryHeader_t TelemetryHeader; SePlan Plan; double ExecUs; } SpPlanMsg_t;
typedef struct { CFE_MSG_TelemetryHeader_t TelemetryHeader; SpAck_t Payload; } SpAckMsg_t;
typedef struct { CFE_MSG_CommandHeader_t CommandHeader; } SpNoArgsCmd_t;
typedef struct { CFE_MSG_CommandHeader_t CommandHeader; SeParams Payload; } SpLoadParamsCmd_t;

#endif
