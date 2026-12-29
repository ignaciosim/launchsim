/*
 * SP_IO -- the spaceplane flight computer's I/O card towards the simulator (README chapter 18).
 *
 * Lock-step protocol, one exchange per flight-software cycle (60 Hz of simulated time):
 *   simulator --UDP SP_W_SENS--> SP_IO --SB SP_IO_SENS_MID--> SP_GNC
 *   SP_GNC --SB SP_GNC_OUT_MID--> SP_IO --UDP SP_W_CMDS--> simulator
 * The simulator does not advance until the reply arrives, so the closed loop is deterministic and runs as fast as
 * the two processes allow. Parameter loads (SP_W_PARAMS) and resets (SP_W_RESET) become SP_GNC commands; their
 * acknowledgement goes back as SP_W_ACK.
 * Adapted from the autoland project's SIM_IO (same lock-step idea, generalised to several packet types; the wire
 * carries the flight computer's native structures, sp_icd.h).
 */
#include <string.h>
#include "cfe.h"
#include "sp_msgs.h"

#define SP_IO_PIPE_DEPTH     32
#define SP_IO_UDP_TIMEOUT_MS 100
#define SP_IO_REPLY_TIMEOUT_MS 3000
#define SP_IO_PLAN_TIMEOUT_MS  60000   /* the deorbit planner can take seconds on a slow processor */

enum
{
    SP_IO_INIT_INF_EID = 1,
    SP_IO_SOCKET_ERR_EID,
    SP_IO_PKT_ERR_EID,
    SP_IO_TIMEOUT_EID,
    SP_IO_LINK_INF_EID,
    SP_IO_CMD_INF_EID
};

typedef struct
{
    uint32 FramesIn, FramesOut, BadPackets, Timeouts, Loads, LastSeq;
} SP_IO_HkPayload_t;

typedef struct
{
    CFE_MSG_TelemetryHeader_t TelemetryHeader;
    SP_IO_HkPayload_t         Payload;
} SP_IO_HkTlm_t;

static struct
{
    uint32            RunStatus;
    CFE_SB_PipeId_t   Pipe;
    osal_id_t         Sock;
    SpSensMsg_t       Sens;
    SpLoadParamsCmd_t Load;
    SpNoArgsCmd_t     Reset;
    SpPlanCmd_t       Plan;
    SP_IO_HkTlm_t     Hk;
    bool              LinkUp;
} G;

static union { double align; uint8_t b[4096]; } RxBuf;
static union { double align; uint8_t b[sizeof(SpWireHeader_t) + sizeof(SePlan) + sizeof(double) + sizeof(SeCommands)]; } TxBuf;

static double SP_IO_NowUs(void)
{
    OS_time_t t;
    OS_GetLocalTime(&t);
    return (double)OS_TimeGetTotalMicroseconds(t);
}

static void SP_IO_Reply(const OS_SockAddr_t *to, uint32 type, uint32 seq, const void *payload, uint32 len)
{
    SpWireHeader_t h = {SP_WIRE_MAGIC, type, seq, len};
    memcpy(TxBuf.b, &h, sizeof(h));
    memcpy(TxBuf.b + sizeof(h), payload, len);
    if (OS_SocketSendTo(G.Sock, TxBuf.b, sizeof(h) + len, to) >= 0)
        G.Hk.Payload.FramesOut++;
}

static void SP_IO_SendHk(void)
{
    CFE_SB_TimeStampMsg(CFE_MSG_PTR(G.Hk.TelemetryHeader));
    CFE_SB_TransmitMsg(CFE_MSG_PTR(G.Hk.TelemetryHeader), true);
}

/* empty the pipe before a request: a reply that arrived after an earlier timeout must not answer this one */
static void SP_IO_Drain(void)
{
    CFE_SB_Buffer_t *Buf;
    while (CFE_SB_ReceiveBuffer(&Buf, G.Pipe, CFE_SB_POLL) == CFE_SUCCESS)
    {
        CFE_SB_MsgId_t id = CFE_SB_INVALID_MSG_ID;
        CFE_MSG_GetMsgId(&Buf->Msg, &id);
        if (CFE_SB_MsgId_Equal(id, CFE_SB_ValueToMsgId(SP_IO_SEND_HK_MID)))
            SP_IO_SendHk();
    }
}

/* serve the pipe until the message `want` arrives; returns it, or NULL on timeout. Housekeeping requests are served
 * meanwhile. */
static const CFE_SB_Buffer_t *SP_IO_Await(CFE_SB_MsgId_Atom_t want, int32 timeout_ms)
{
    CFE_SB_Buffer_t *Buf;
    for (;;)
    {
        int32          st = CFE_SB_ReceiveBuffer(&Buf, G.Pipe, timeout_ms);
        CFE_SB_MsgId_t id = CFE_SB_INVALID_MSG_ID;
        if (st != CFE_SUCCESS)
        {
            G.Hk.Payload.Timeouts++;
            CFE_EVS_SendEvent(SP_IO_TIMEOUT_EID, CFE_EVS_EventType_ERROR, "SP_IO: no reply from SP_GNC (MID 0x%04x)",
                              (unsigned int)want);
            return NULL;
        }
        CFE_MSG_GetMsgId(&Buf->Msg, &id);
        if (CFE_SB_MsgId_Equal(id, CFE_SB_ValueToMsgId(want)))
            return Buf;
        if (CFE_SB_MsgId_Equal(id, CFE_SB_ValueToMsgId(SP_IO_SEND_HK_MID)))
            SP_IO_SendHk();
    }
}

static CFE_Status_t SP_IO_Init(void)
{
    OS_SockAddr_t addr;
    int32         st;

    memset(&G, 0, sizeof(G));
    G.RunStatus = CFE_ES_RunStatus_APP_RUN;
    CFE_EVS_Register(NULL, 0, CFE_EVS_EventFilter_BINARY);
    CFE_MSG_Init(CFE_MSG_PTR(G.Sens.TelemetryHeader), CFE_SB_ValueToMsgId(SP_IO_SENS_MID), sizeof(G.Sens));
    CFE_MSG_Init(CFE_MSG_PTR(G.Hk.TelemetryHeader), CFE_SB_ValueToMsgId(SP_IO_HK_TLM_MID), sizeof(G.Hk));
    CFE_MSG_Init(CFE_MSG_PTR(G.Load.CommandHeader), CFE_SB_ValueToMsgId(SP_GNC_CMD_MID), sizeof(G.Load));
    CFE_MSG_SetFcnCode(CFE_MSG_PTR(G.Load.CommandHeader), SP_GNC_LOAD_PARAMS_CC);
    CFE_MSG_Init(CFE_MSG_PTR(G.Reset.CommandHeader), CFE_SB_ValueToMsgId(SP_GNC_CMD_MID), sizeof(G.Reset));
    CFE_MSG_SetFcnCode(CFE_MSG_PTR(G.Reset.CommandHeader), SP_GNC_RESET_CC);
    CFE_MSG_Init(CFE_MSG_PTR(G.Plan.CommandHeader), CFE_SB_ValueToMsgId(SP_GNC_CMD_MID), sizeof(G.Plan));
    CFE_MSG_SetFcnCode(CFE_MSG_PTR(G.Plan.CommandHeader), SP_GNC_PLAN_CC);

    st = CFE_SB_CreatePipe(&G.Pipe, SP_IO_PIPE_DEPTH, "SP_IO_PIPE");
    if (st != CFE_SUCCESS)
        return st;
    CFE_SB_Subscribe(CFE_SB_ValueToMsgId(SP_IO_SEND_HK_MID), G.Pipe);
    CFE_SB_Subscribe(CFE_SB_ValueToMsgId(SP_GNC_OUT_MID), G.Pipe);
    CFE_SB_Subscribe(CFE_SB_ValueToMsgId(SP_GNC_ACK_MID), G.Pipe);
    CFE_SB_Subscribe(CFE_SB_ValueToMsgId(SP_GNC_PLAN_MID), G.Pipe);

    st = OS_SocketOpen(&G.Sock, OS_SocketDomain_INET, OS_SocketType_DATAGRAM);
    if (st != OS_SUCCESS)
    {
        CFE_EVS_SendEvent(SP_IO_SOCKET_ERR_EID, CFE_EVS_EventType_ERROR, "SP_IO: socket open failed %d", (int)st);
        return CFE_STATUS_EXTERNAL_RESOURCE_FAIL;
    }
    OS_SocketAddrInit(&addr, OS_SocketDomain_INET);
    OS_SocketAddrSetPort(&addr, SP_UDP_PORT_FSW);
    st = OS_SocketBind(G.Sock, &addr);
    if (st != OS_SUCCESS)
    {
        CFE_EVS_SendEvent(SP_IO_SOCKET_ERR_EID, CFE_EVS_EventType_ERROR, "SP_IO: bind to UDP %d failed %d",
                          SP_UDP_PORT_FSW, (int)st);
        return CFE_STATUS_EXTERNAL_RESOURCE_FAIL;
    }
    CFE_EVS_SendEvent(SP_IO_INIT_INF_EID, CFE_EVS_EventType_INFORMATION,
                      "SP_IO initialized: UDP %d (ICD v%u; SeSensors %u, SeCommands %u, SeParams %u bytes)",
                      SP_UDP_PORT_FSW, (unsigned int)SP_ICD_VERSION, (unsigned int)sizeof(SeSensors),
                      (unsigned int)sizeof(SeCommands), (unsigned int)sizeof(SeParams));
    return CFE_SUCCESS;
}

static void SP_IO_Packet(int32 n, const OS_SockAddr_t *from, double t_in)
{
    SpWireHeader_t         h;
    const CFE_SB_Buffer_t *r;
    SpAck_t                nak = {-1, 0};
    uint32                 need;

    memcpy(&h, RxBuf.b, sizeof(h));
    need = h.type == SP_W_SENS ? sizeof(SeSensors)
                               : (h.type == SP_W_PARAMS ? sizeof(SeParams) : (h.type == SP_W_PLAN ? sizeof(SpPlanReq_t) : 0));
    if (n < (int32)sizeof(h) || h.magic != SP_WIRE_MAGIC || h.len != need || n != (int32)(sizeof(h) + need)
        || (h.type != SP_W_SENS && h.type != SP_W_PARAMS && h.type != SP_W_RESET && h.type != SP_W_PLAN))
    {
        G.Hk.Payload.BadPackets++;
        CFE_EVS_SendEvent(SP_IO_PKT_ERR_EID, CFE_EVS_EventType_ERROR,
                          "SP_IO: bad packet (%d bytes, magic 0x%08lx, type %lu, len %lu; expected len %lu)", (int)n,
                          (unsigned long)h.magic, (unsigned long)h.type, (unsigned long)h.len, (unsigned long)need);
        nak.size = need;
        SP_IO_Reply(from, SP_W_ACK, h.seq, &nak, sizeof(nak));
        return;
    }
    if (!G.LinkUp)
    {
        G.LinkUp = true;
        CFE_EVS_SendEvent(SP_IO_LINK_INF_EID, CFE_EVS_EventType_INFORMATION, "SP_IO: simulator link up");
    }
    G.Hk.Payload.FramesIn++;
    G.Hk.Payload.LastSeq = h.seq;
    SP_IO_Drain();
    if (h.type == SP_W_SENS)
    {
        memcpy(&G.Sens.Payload, RxBuf.b + sizeof(h), sizeof(SeSensors));
        CFE_SB_TimeStampMsg(CFE_MSG_PTR(G.Sens.TelemetryHeader));
        CFE_SB_TransmitMsg(CFE_MSG_PTR(G.Sens.TelemetryHeader), true);
        r = SP_IO_Await(SP_GNC_OUT_MID, SP_IO_REPLY_TIMEOUT_MS);
        if (r)
        {
            static union { double align; uint8_t b[sizeof(SeCommands) + sizeof(SpTiming_t)]; } out;
            SpTiming_t tm;
            tm.gnc_us = ((const SpOutMsg_t *)r)->ExecUs;
            memcpy(out.b, &((const SpOutMsg_t *)r)->Payload, sizeof(SeCommands));
            tm.frame_us = SP_IO_NowUs() - t_in;
            memcpy(out.b + sizeof(SeCommands), &tm, sizeof(tm));
            SP_IO_Reply(from, SP_W_CMDS, h.seq, out.b, sizeof(out.b));
        }
        return;
    }
    if (h.type == SP_W_PLAN)
    {
        memcpy(&G.Plan.Payload, RxBuf.b + sizeof(h), sizeof(SpPlanReq_t));
        CFE_SB_TransmitMsg(CFE_MSG_PTR(G.Plan.CommandHeader), true);
        r = SP_IO_Await(SP_GNC_PLAN_MID, SP_IO_PLAN_TIMEOUT_MS);
        if (r)
        {
            static union { double align; uint8_t b[sizeof(SePlan) + sizeof(double)]; } out;
            memcpy(out.b, &((const SpPlanMsg_t *)r)->Plan, sizeof(SePlan));
            memcpy(out.b + sizeof(SePlan), &((const SpPlanMsg_t *)r)->ExecUs, sizeof(double));
            SP_IO_Reply(from, SP_W_PLANNED, h.seq, out.b, sizeof(out.b));
        }
        return;
    }
    if (h.type == SP_W_PARAMS)
    {
        memcpy(&G.Load.Payload, RxBuf.b + sizeof(h), sizeof(SeParams));
        CFE_SB_TransmitMsg(CFE_MSG_PTR(G.Load.CommandHeader), true);
        G.Hk.Payload.Loads++;
    }
    else
        CFE_SB_TransmitMsg(CFE_MSG_PTR(G.Reset.CommandHeader), true);
    r = SP_IO_Await(SP_GNC_ACK_MID, SP_IO_REPLY_TIMEOUT_MS);
    if (r)
        SP_IO_Reply(from, SP_W_ACK, h.seq, &((const SpAckMsg_t *)r)->Payload, sizeof(SpAck_t));
}

void SP_IO_AppMain(void)
{
    OS_SockAddr_t from;
    int32         n;

    if (SP_IO_Init() != CFE_SUCCESS)
        G.RunStatus = CFE_ES_RunStatus_APP_ERROR;
    while (CFE_ES_RunLoop(&G.RunStatus))
    {
        n = OS_SocketRecvFrom(G.Sock, RxBuf.b, sizeof(RxBuf.b), &from, SP_IO_UDP_TIMEOUT_MS);
        if (n > 0)
            SP_IO_Packet(n, &from, SP_IO_NowUs());
        SP_IO_Drain();   /* idle: housekeeping requests */
    }
    CFE_ES_ExitApp(G.RunStatus);
}
