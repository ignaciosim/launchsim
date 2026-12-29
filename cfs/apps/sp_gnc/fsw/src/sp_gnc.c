/*
 * SP_GNC -- the spaceplane's deorbit and entry flight software as a cFS application (README chapter 18).
 *
 * The algorithms are fsw/sp_ent.c and fsw/sp_deorbit.c, compiled in unchanged: the same source as the library the
 * Python harness calls directly (build/mil/libsp_alg.so). This file only adds what a flight program needs around
 * them:
 *   - the parameters (I-loads, target, the uplinked burn) are a cFE table, "SP_GNC.PARAMS". It is loaded by command
 *     (SP_GNC_LOAD_PARAMS_CC, from the ground through SP_IO), validated here first; until a valid table is loaded the
 *     application refuses to fly (it answers with zero commands);
 *   - one SE_Step per sensor message from SP_IO (lock-step with the simulator), the commands back on the bus;
 *   - mode changes and reversals as cFE events; housekeeping telemetry;
 *   - its own execution time, measured with the system clock around SE_Step and sent with the commands (on the
 *     emulated LEON3 that clock is virtual time: instructions / 100 MIPS; README 19.7);
 *   - on command, the deorbit planner (SE_PlanDeorbit), from the navigation frame in the command. It runs in this task, so the cycle
 *     waits for it: acceptable in lock-step; a flight program would give it its own low-priority task.
 */
#include <string.h>
#include "cfe.h"
#include "sp_msgs.h"

#define SP_GNC_PIPE_DEPTH 32

enum
{
    SP_GNC_INIT_INF_EID = 1,
    SP_GNC_TBL_ERR_EID,
    SP_GNC_TBL_INF_EID,
    SP_GNC_MODE_INF_EID,
    SP_GNC_NOPARAM_ERR_EID,
    SP_GNC_CMD_INF_EID,
    SP_GNC_CMD_ERR_EID,
    SP_GNC_PLAN_INF_EID
};

static double SP_GNC_NowUs(void)
{
    OS_time_t t;
    OS_GetLocalTime(&t);
    return (double)OS_TimeGetTotalMicroseconds(t);
}

typedef struct
{
    uint8  CommandCounter, CommandErrorCounter, Loaded, Mode;
    uint32 Cycles, Loads, LoadErrors, Reversals;
    double JetImpulse, Dv;
} SP_GNC_HkPayload_t;

typedef struct
{
    CFE_MSG_TelemetryHeader_t TelemetryHeader;
    SP_GNC_HkPayload_t        Payload;
} SP_GNC_HkTlm_t;

static const char *const ModeName[] = {"ORBIT", "BURN", "PRE", "GLIDE", "TRANS", "DONE"};

static struct
{
    uint32           RunStatus;
    CFE_SB_PipeId_t  Pipe;
    CFE_TBL_Handle_t Tbl;
    bool             Loaded, Warned;
    SeState          State;
    int              ModePrev;
    SpOutMsg_t       Out;
    SpAckMsg_t       Ack;
    SpPlanMsg_t      PlanMsg;
    SP_GNC_HkTlm_t   Hk;
} G;

/* the checks a flight program makes before it accepts a parameter table; returns NULL if acceptable */
static const char *SP_GNC_Check(const SeParams *p)
{
    int i, j;
    if (!(p->mass > 0.0 && p->sref > 0.0 && p->ixx > 0.0 && p->iyy > 0.0 && p->izz > 0.0))
        return "mass, reference area and inertia must be positive";
    for (i = 1; i < SE_N_V; i++)
        if (!(p->v_tab[i] > p->v_tab[i - 1]))
            return "speed breakpoints (v_tab) must increase";
    for (i = 1; i < SE_N_A; i++)
        if (!(p->a_tab[i] > p->a_tab[i - 1]))
            return "alpha breakpoints (a_tab) must increase";
    for (i = 0; i < 6; i++)
        for (j = 0; j < 4; j++)
            if (p->grp[i][j] < -1 || p->grp[i][j] >= SE_N_JET)
                return "jet-select table refers to a jet that does not exist";
    if (!(p->dt_guid > 0.0 && p->jet_f > 0.0))
        return "guidance period and jet thrust must be positive";
    if (p->dv_burn < 0.0 || (p->dv_burn > 0.0 && !(p->isp > 0.0 && p->k_att > 0.0 && p->w_slew > 0.0)))
        return "an uplinked burn needs a positive specific impulse and slew gains";
    return NULL;
}

/* cFE validation callback (also used on loads that do not come through our command) */
static int32 SP_GNC_Validate(void *TblPtr)
{
    return SP_GNC_Check((const SeParams *)TblPtr) ? CFE_STATUS_VALIDATION_FAILURE : CFE_SUCCESS;
}

static void SP_GNC_Acknowledge(int32 status)
{
    G.Ack.Payload.status = status;
    G.Ack.Payload.size   = sizeof(SeParams);
    CFE_SB_TimeStampMsg(CFE_MSG_PTR(G.Ack.TelemetryHeader));
    CFE_SB_TransmitMsg(CFE_MSG_PTR(G.Ack.TelemetryHeader), true);
}

static void SP_GNC_Command(const CFE_SB_Buffer_t *Buf)
{
    CFE_MSG_FcnCode_t fc  = 0;
    CFE_MSG_Size_t    len = 0;
    CFE_MSG_GetFcnCode(&Buf->Msg, &fc);
    CFE_MSG_GetSize(&Buf->Msg, &len);
    switch (fc)
    {
        case SP_GNC_NOOP_CC:
            G.Hk.Payload.CommandCounter++;
            CFE_EVS_SendEvent(SP_GNC_CMD_INF_EID, CFE_EVS_EventType_INFORMATION, "SP_GNC: NOOP");
            break;
        case SP_GNC_RESET_CC:
            SE_Init(&G.State);
            G.ModePrev = -1;
            G.Hk.Payload.CommandCounter++;
            CFE_EVS_SendEvent(SP_GNC_CMD_INF_EID, CFE_EVS_EventType_INFORMATION, "SP_GNC: state reset");
            SP_GNC_Acknowledge(CFE_SUCCESS);
            break;
        case SP_GNC_LOAD_PARAMS_CC:
        {
            const SeParams *p = &((const SpLoadParamsCmd_t *)Buf)->Payload;
            const char     *why;
            int32           st;
            if (len != sizeof(SpLoadParamsCmd_t))
            {
                G.Hk.Payload.CommandErrorCounter++;
                G.Hk.Payload.LoadErrors++;
                CFE_EVS_SendEvent(SP_GNC_TBL_ERR_EID, CFE_EVS_EventType_ERROR, "SP_GNC: parameter load of %u bytes, expected %u",
                                  (unsigned int)len, (unsigned int)sizeof(SpLoadParamsCmd_t));
                SP_GNC_Acknowledge(CFE_STATUS_WRONG_MSG_LENGTH);
                break;
            }
            why = SP_GNC_Check(p);
            if (why)
            {
                G.Hk.Payload.CommandErrorCounter++;
                G.Hk.Payload.LoadErrors++;
                CFE_EVS_SendEvent(SP_GNC_TBL_ERR_EID, CFE_EVS_EventType_ERROR, "SP_GNC: parameter table rejected: %s", why);
                SP_GNC_Acknowledge(CFE_STATUS_VALIDATION_FAILURE);
                break;
            }
            st = CFE_TBL_Load(G.Tbl, CFE_TBL_SRC_ADDRESS, p);
            if (st < 0)
            {
                G.Hk.Payload.CommandErrorCounter++;
                G.Hk.Payload.LoadErrors++;
                CFE_EVS_SendEvent(SP_GNC_TBL_ERR_EID, CFE_EVS_EventType_ERROR, "SP_GNC: table load failed 0x%08x", (unsigned int)st);
                SP_GNC_Acknowledge(st);
                break;
            }
            if (!G.Loaded || G.Hk.Payload.Loads < 3)
                CFE_EVS_SendEvent(SP_GNC_TBL_INF_EID, CFE_EVS_EventType_INFORMATION,
                                  "SP_GNC: parameters loaded (%u bytes; burn %.1f m/s at t %.1f s)", (unsigned int)sizeof(SeParams),
                                  p->dv_burn, p->t_ig);
            G.Loaded = true;
            G.Hk.Payload.Loaded = 1;
            G.Hk.Payload.Loads++;
            G.Hk.Payload.CommandCounter++;
            SP_GNC_Acknowledge(CFE_SUCCESS);
            break;
        }
        case SP_GNC_PLAN_CC:
        {
            const SpPlanReq_t *rq = &((const SpPlanCmd_t *)Buf)->Payload;
            SeParams          *p  = NULL;
            double             t0;
            memset(&G.PlanMsg.Plan, 0, sizeof(G.PlanMsg.Plan));
            G.PlanMsg.ExecUs = -1.0;
            if (len == sizeof(SpPlanCmd_t) && G.Loaded && CFE_TBL_GetAddress((void **)&p, G.Tbl) >= 0 && p)
            {
                t0 = SP_GNC_NowUs();
                SE_PlanDeorbit(p, &rq->sd, &rq->nav, rq->mass, &G.PlanMsg.Plan);
                G.PlanMsg.ExecUs = SP_GNC_NowUs() - t0;
                CFE_TBL_ReleaseAddress(G.Tbl);
                G.Hk.Payload.CommandCounter++;
                CFE_EVS_SendEvent(SP_GNC_PLAN_INF_EID, CFE_EVS_EventType_INFORMATION,
                                  "SP_GNC: deorbit plan %s: pass %d, ignition t %.1f s, %d evaluations, %.0f us",
                                  G.PlanMsg.Plan.ok ? "found" : "NOT found", G.PlanMsg.Plan.pass_no, G.PlanMsg.Plan.t_ig,
                                  G.PlanMsg.Plan.n_eval, G.PlanMsg.ExecUs);
            }
            else
            {
                G.Hk.Payload.CommandErrorCounter++;
                CFE_EVS_SendEvent(SP_GNC_CMD_ERR_EID, CFE_EVS_EventType_ERROR, "SP_GNC: cannot plan (no parameter table, or bad length)");
            }
            CFE_SB_TimeStampMsg(CFE_MSG_PTR(G.PlanMsg.TelemetryHeader));
            CFE_SB_TransmitMsg(CFE_MSG_PTR(G.PlanMsg.TelemetryHeader), true);
            break;
        }
        default:
            G.Hk.Payload.CommandErrorCounter++;
            CFE_EVS_SendEvent(SP_GNC_CMD_ERR_EID, CFE_EVS_EventType_ERROR, "SP_GNC: bad command code %u", (unsigned int)fc);
            break;
    }
}

static void SP_GNC_Cycle(const SpSensMsg_t *m)
{
    SeParams *p = NULL;
    int32     st;
    double    t0;
    memset(&G.Out.Payload, 0, sizeof(G.Out.Payload));
    G.Out.ExecUs = 0.0;
    st = G.Loaded ? CFE_TBL_GetAddress((void **)&p, G.Tbl) : CFE_TBL_ERR_NEVER_LOADED;
    if (st < 0 || p == NULL)
    {
        if (!G.Warned)
            CFE_EVS_SendEvent(SP_GNC_NOPARAM_ERR_EID, CFE_EVS_EventType_ERROR,
                              "SP_GNC: no valid parameter table (0x%08x): not flying", (unsigned int)st);
        G.Warned = true;
        G.Out.Payload.mode = -1;
    }
    else
    {
        t0 = SP_GNC_NowUs();
        SE_Step(&G.State, p, &m->Payload, &G.Out.Payload);
        G.Out.ExecUs = SP_GNC_NowUs() - t0;
        CFE_TBL_ReleaseAddress(G.Tbl);
        G.Hk.Payload.Cycles++;
        if (G.Out.Payload.mode != G.ModePrev && G.Out.Payload.mode >= 0 && G.Out.Payload.mode <= SE_DONE)
            CFE_EVS_SendEvent(SP_GNC_MODE_INF_EID, CFE_EVS_EventType_INFORMATION, "SP_GNC: mode %s at t %.1f s, h %.1f km",
                              ModeName[G.Out.Payload.mode], m->Payload.t, m->Payload.h / 1e3);
        G.ModePrev = G.Out.Payload.mode;
        G.Hk.Payload.Mode = (uint8)G.Out.Payload.mode;
        G.Hk.Payload.Reversals = (uint32)G.Out.Payload.reversals;
        G.Hk.Payload.JetImpulse = G.Out.Payload.jet_imp;
        G.Hk.Payload.Dv = G.Out.Payload.dv;
    }
    CFE_SB_TimeStampMsg(CFE_MSG_PTR(G.Out.TelemetryHeader));
    CFE_SB_TransmitMsg(CFE_MSG_PTR(G.Out.TelemetryHeader), true);
}

static CFE_Status_t SP_GNC_Init(void)
{
    int32 st;
    memset(&G, 0, sizeof(G));
    G.RunStatus = CFE_ES_RunStatus_APP_RUN;
    G.ModePrev  = -1;
    CFE_EVS_Register(NULL, 0, CFE_EVS_EventFilter_BINARY);
    CFE_MSG_Init(CFE_MSG_PTR(G.Out.TelemetryHeader), CFE_SB_ValueToMsgId(SP_GNC_OUT_MID), sizeof(G.Out));
    CFE_MSG_Init(CFE_MSG_PTR(G.Ack.TelemetryHeader), CFE_SB_ValueToMsgId(SP_GNC_ACK_MID), sizeof(G.Ack));
    CFE_MSG_Init(CFE_MSG_PTR(G.Hk.TelemetryHeader), CFE_SB_ValueToMsgId(SP_GNC_HK_TLM_MID), sizeof(G.Hk));
    CFE_MSG_Init(CFE_MSG_PTR(G.PlanMsg.TelemetryHeader), CFE_SB_ValueToMsgId(SP_GNC_PLAN_MID), sizeof(G.PlanMsg));
    st = CFE_SB_CreatePipe(&G.Pipe, SP_GNC_PIPE_DEPTH, "SP_GNC_PIPE");
    if (st != CFE_SUCCESS)
        return st;
    CFE_SB_Subscribe(CFE_SB_ValueToMsgId(SP_IO_SENS_MID), G.Pipe);
    CFE_SB_Subscribe(CFE_SB_ValueToMsgId(SP_GNC_CMD_MID), G.Pipe);
    CFE_SB_Subscribe(CFE_SB_ValueToMsgId(SP_GNC_SEND_HK_MID), G.Pipe);
    st = CFE_TBL_Register(&G.Tbl, "PARAMS", sizeof(SeParams), CFE_TBL_OPT_DEFAULT, SP_GNC_Validate);
    if (st != CFE_SUCCESS)
    {
        CFE_EVS_SendEvent(SP_GNC_TBL_ERR_EID, CFE_EVS_EventType_ERROR, "SP_GNC: table register failed 0x%08x", (unsigned int)st);
        return st;
    }
    SE_Init(&G.State);
    CFE_EVS_SendEvent(SP_GNC_INIT_INF_EID, CFE_EVS_EventType_INFORMATION,
                      "SP_GNC initialized: deorbit and entry flight software; waiting for the parameter table (%u bytes)",
                      (unsigned int)sizeof(SeParams));
    return CFE_SUCCESS;
}

void SP_GNC_AppMain(void)
{
    CFE_SB_Buffer_t *Buf;
    if (SP_GNC_Init() != CFE_SUCCESS)
        G.RunStatus = CFE_ES_RunStatus_APP_ERROR;
    while (CFE_ES_RunLoop(&G.RunStatus))
    {
        CFE_SB_MsgId_t id = CFE_SB_INVALID_MSG_ID;
        if (CFE_SB_ReceiveBuffer(&Buf, G.Pipe, CFE_SB_PEND_FOREVER) != CFE_SUCCESS)
            continue;
        CFE_MSG_GetMsgId(&Buf->Msg, &id);
        if (CFE_SB_MsgId_Equal(id, CFE_SB_ValueToMsgId(SP_IO_SENS_MID)))
            SP_GNC_Cycle((const SpSensMsg_t *)Buf);
        else if (CFE_SB_MsgId_Equal(id, CFE_SB_ValueToMsgId(SP_GNC_CMD_MID)))
            SP_GNC_Command(Buf);
        else if (CFE_SB_MsgId_Equal(id, CFE_SB_ValueToMsgId(SP_GNC_SEND_HK_MID)))
        {
            CFE_TBL_Manage(G.Tbl);
            CFE_SB_TimeStampMsg(CFE_MSG_PTR(G.Hk.TelemetryHeader));
            CFE_SB_TransmitMsg(CFE_MSG_PTR(G.Hk.TelemetryHeader), true);
        }
    }
    CFE_ES_ExitApp(G.RunStatus);
}
