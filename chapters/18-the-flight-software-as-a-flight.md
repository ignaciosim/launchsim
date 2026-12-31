*launchsim · [Contents](../README.md#contents) · [← 17. The whole return: from orbit to the runway (step 14)](17-the-whole-return-from-orbit-to.md) · [19. Processor in the loop: the flight software on an emulated LEON3 (step 15) →](19-processor-in-the-loop-the-flight.md)*

## 18. The flight software as a flight program: cFS (step 15)

Until now the spaceplane's flight software has been a C library that the Python harness calls once per cycle: the
right algorithms, but not a flight program. A flight program has a framework around the algorithms: tasks and
priorities, a message bus between them, commands and telemetry, parameter tables that are loaded, validated and
dumped, events that tell the ground what happened. This chapter puts the spaceplane's flight software into NASA's
**core Flight System (cFS)**, the open-source framework of many NASA and other missions. The next chapter runs the
same build on an emulated LEON3 processor under RTEMS.

The steps:

| Level | Where the flight software runs | Here |
|---|---|---|
| MIL (model in the loop) | the C library, called from Python each cycle | chapters 11–17 |
| **SIL (software in the loop)** | **the cFS executive with the flight software as applications, a separate process on the same Linux machine** | **this chapter** |
| PIL (processor in the loop) | the same sources cross-compiled for a LEON3, on RTEMS, in an emulator | chapter 19 |
| HIL (hardware in the loop) | a real board with real I/O | not here |

The approach, and parts of the configuration, are adapted from the autoland project, which did the same for a
JSBSim airliner (a lock-step UDP bridge into an I/O application, cFS v7.0.1, then RCC and Renode for the LEON3).

### 18.1 cFS in one page

cFS has three layers:

- **OSAL** (operating system abstraction layer): tasks, queues, semaphores, sockets, files, the same API on Linux,
  RTEMS or VxWorks.
- **PSP** (platform support package): what depends on the board, such as memory areas, resets and the boot sequence.
- **cFE** (core Flight Executive): the services every application uses.
  - **ES** (executive services) starts the applications listed in a startup script, each as a task with its own
    priority and stack.
  - **SB** (software bus) carries every message: CCSDS packets, identified by a message ID. Applications subscribe
    to the IDs they want; a sender does not know who receives.
  - **EVS** (event services) sends numbered, typed text events (information, error) to the ground.
  - **TBL** (table services) manages parameter tables: registered by the application, loaded from a file or from
    memory, validated by the application's own function, and dumped back.
  - **TIME** keeps spacecraft time.

Applications are the mission's code. The cFS distribution comes with "lab" applications for a test bench: CI_LAB
receives commands over UDP, TO_LAB sends telemetry over UDP, SCH_LAB sends scheduled messages (for example the
requests for housekeeping telemetry).

### 18.2 The spaceplane's applications

```mermaid
flowchart LR
  subgraph SIM["Simulator (Python, JSBSim)"]
    H["lv/sp_mission.py --cfs<br/>lv/spcfs.py"]
  end
  subgraph CFS["cFS executive (build/cfs/exe/cpu1/core-cpu1)"]
    IO["SP_IO<br/>the I/O card"]
    GNC["SP_GNC<br/>deorbit and entry<br/>(fsw/sp_ent.c, sp_deorbit.c)"]
    TBL[("SP_GNC.PARAMS<br/>table")]
    LAB["CI_LAB, TO_LAB, SCH_LAB"]
  end
  H -- "UDP: sensors / table image / reset" --> IO
  IO -- "UDP: commands / acknowledgement" --> H
  IO -- "SB: SP_IO_SENS_MID<br/>SB: LOAD_PARAMS, RESET commands" --> GNC
  GNC -- "SB: SP_GNC_OUT_MID<br/>SB: SP_GNC_ACK_MID" --> IO
  GNC --- TBL
```

- **SP_IO** plays the avionics interface unit: it turns the simulator's packets into software-bus messages and
  back. The exchange is **lock-step**: the simulator sends the sensors of one cycle and waits for the commands, so
  the closed loop is deterministic and runs as fast as the two processes allow (about 120 µs per cycle here).
- **SP_GNC** is the deorbit and entry flight software. Its algorithms are `fsw/sp_ent.c` and `fsw/sp_deorbit.c`,
  **compiled in unchanged**: the same files as the library the harness calls. The application adds what a flight
  program needs around them: the parameter table, one `SE_Step` per sensor message, mode changes as events,
  housekeeping telemetry.
- **The parameters are a cFE table,** `SP_GNC.PARAMS` (2040 bytes: the I-loads, the target, the uplinked burn). The
  ground side prepares it as before and uploads the image. SP_GNC checks it before it accepts it: positive mass and
  inertia, increasing table breakpoints, jet-select entries that name real jets, slew gains if a burn is uplinked.
  Only then does it load it (`CFE_TBL_Load`). Until a valid table is loaded, SP_GNC refuses to fly. The deorbit
  uplink (the ignition time and Δv) is an update of this table, as deorbit targets were loads for the Space Shuttle.
- **The wire carries the flight computer's own structures,** in its own byte order, behind a 16-byte header
  (`cfs/apps/sp_io/fsw/inc/sp_icd.h`). The ground side adapts to the target, as ground systems do from their
  telemetry database; the flight software copies bytes and has no conversion code. (autoland chose the other way:
  little-endian on the wire, converted on board. Both are common.)

The run prints the mode changes as cFS events:

```
SP_IO 1: SP_IO initialized: UDP 50200 (ICD v1; SeSensors 128, SeCommands 384, SeParams 2040 bytes)
SP_GNC 6: SP_GNC: state reset
SP_GNC 3: SP_GNC: parameters loaded (2040 bytes; burn 115.0 m/s at t 900.0 s)
SP_GNC 4: SP_GNC: mode ORBIT at t 0.0 s, h 411.9 km
SP_GNC 4: SP_GNC: mode BURN at t 900.0 s, h 404.7 km
SP_GNC 4: SP_GNC: mode PRE at t 1048.7 s, h 404.0 km
SP_GNC 4: SP_GNC: mode GLIDE at t 3011.7 s, h 76.6 km
SP_GNC 4: SP_GNC: mode TRANS at t 4764.7 s, h 38.3 km
SP_GNC 4: SP_GNC: mode DONE at t 4875.7 s, h 28.7 km
```

### 18.3 The test: the same flight, bit for bit

The nominal return (17.1), flown once with the library in the harness's process and once with SP_GNC under cFS,
gives **byte-identical logs**: the 9750 rows of the return to the TAEM interface, the 6427 rows of TAEM and landing,
and the plan. 292 483 cycles, each one a UDP round trip and two software-bus messages.

It was not identical at the first try. The first 1160 s matched exactly, then values began to differ in their last
bit, and the closed loop amplified the difference (the flight ended one second later). The cause: cFS builds in debug
mode without optimisation, the harness's library with `-O2`, and at different optimisation levels gcc evaluates some
expressions differently (for example, it fuses `sin` and `cos` of the same angle into one `sincos` call, whose last
bit can differ). Compiling SP_GNC with `-O2` made the runs identical. The lesson is general: a "same source" claim
must include the compiler, its flags and the maths library, or the comparison has to allow for differences in the
last bits. On the LEON3 (chapter 19) the compiler and the maths library both change.

### 18.4 Running it

```bash
./build_cfs.sh                                          # cmake (pip, no root) and cFS v7.0.1, then the build (about 1 min the first time)
(cd build/cfs/exe/cpu1 && ./core-cpu1)                  # the executive alone: boots, waits for the simulator (Ctrl-C to stop)
PYTHONPATH=.pylib python3 lv/sp_mission.py --cfs        # the return with the flight software under cFS (about 2 min)
```

`--cfs` starts the executive itself and stops it at the end (`--pil` instead talks to the LEON3 of chapter 19); its console, with the events, goes to
`build/cfs/run.log`.

### 18.5 What is next

- **TAEM and landing into SP_GNC.** The harness still switches to the TAEM and landing library (`sp_alg`) in Python
  at the TAEM interface, and computes the TAEM reference profile there. In a flight program the application makes
  that hand-over itself, with the reference profile as an I-load.
- **The planner as its own application,** SP_PLAN, at low priority, delivering the ignition time to SP_GNC on the
  bus: the on-board planning of 17.6 without the ground in the loop.
- **The scheduler.** In lock-step the simulator's packets set the pace. A real flight computer runs from its own
  clock (SCH, a 60 Hz major frame) and reads its sensors through drivers; with the LEON3, timing starts to matter.
- **Processor in the loop:** done in chapter 19.

---

*[Contents](../README.md#contents) · [← 17. The whole return: from orbit to the runway (step 14)](17-the-whole-return-from-orbit-to.md) · [19. Processor in the loop: the flight software on an emulated LEON3 (step 15) →](19-processor-in-the-loop-the-flight.md)*
