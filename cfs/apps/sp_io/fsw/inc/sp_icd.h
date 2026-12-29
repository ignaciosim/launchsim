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
 *   type          direction       payload                 reply
 *   SP_W_SENS     sim -> FSW      SeSensors (one cycle)   SP_W_CMDS: SeCommands
 *   SP_W_PARAMS   sim -> FSW      SeParams (table image)  SP_W_ACK: status (int32) and the table size
 *   SP_W_RESET    sim -> FSW      none                    SP_W_ACK
 */
#ifndef SP_ICD_H
#define SP_ICD_H

#include <stdint.h>

#define SP_ICD_VERSION 1u
#define SP_WIRE_MAGIC  0x53505731u /* "SPW1" */

#define SP_UDP_PORT_FSW    50200   /* SP_IO listens here */
#define SP_UDP_PORT_BRIDGE 50201   /* the simulator listens here */

enum { SP_W_SENS = 1, SP_W_CMDS = 2, SP_W_PARAMS = 3, SP_W_ACK = 4, SP_W_RESET = 5 };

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

#endif
