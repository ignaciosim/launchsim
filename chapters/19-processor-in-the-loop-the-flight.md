*launchsim · [Contents](../README.md#contents) · [← 18. The flight software as a flight program: cFS (step 15)](18-the-flight-software-as-a-flight.md) · [20. Seeing it: replay in FlightGear (step 16) →](20-seeing-it-replay-in-flightgear-step.md)*

## 19. Processor in the loop: the flight software on an emulated LEON3 (step 15)

Chapter 18 ran the flight software as cFS applications on the development machine. This chapter runs the **same
sources** on the kind of processor a European spacecraft would fly: a **LEON3** (SPARC V8, big-endian), under the
**RTEMS 5** real-time operating system, in an emulator. Nothing in the flight software changes. What changes is
everything around it: the processor, its byte order, the compiler and its maths library, the operating system, the
boot sequence, the network driver.

The recipe is the autoland project's (its README, chapter 11), which did this for the same cFS version; launchsim
reuses its configuration files, adapted and credited in each file.

### 19.1 The pieces

| Piece | What | Here |
|---|---|---|
| Processor | LEON3: SPARC V8 from Gaisler (GRLIB VHDL), the basis of radiation-tolerant parts such as the GR712RC. Big-endian; its peripherals (UART, timers, interrupt controller, GRETH Ethernet) sit on an AMBA bus with a plug-and-play area | emulated |
| Operating system | RTEMS 5: open source, used on many missions; cFS's OSAL and PSP already support it | `leon3_bsp_rtems_cfg.h`: tasks, queues, semaphores, the GRLIB drivers |
| Toolchain | Gaisler's RCC 1.3.3: GCC 10.5 cross compiler with RTEMS 5.3 and the LEON drivers pre-built | `~/vp/rcc-1.3.3-gcc`, `toolchain-leon3-rtems5.cmake` |
| Emulator | Renode 1.17.1 (Antmicro): a LEON3 board with GRETH Ethernet, described in text files, with virtual time (the emulated clock advances with the executed instructions). It executes every instruction exactly but does not model pipeline cycles or caches. (QEMU also emulates a LEON3, but without Ethernet.) | `~/vp/renode`, `cfs/pil/leon3.resc` |
| Network | the emulated GRETH on a virtual switch, bridged to a TAP device on the host, inside a private user and network namespace, so no root is needed. LEON3 10.0.2.2, simulator 10.0.2.1 | `cfs/pil/run_pil.sh`, `cfs/psp/net_leon3_rtems` |

What the build does differently from chapter 18 (`build_pil.sh`, mission configuration `sp_pil` in
`cfs/sp_defs/targets.cmake`):

- **One static image.** RTEMS has no dynamic loader here, so RTEMS, cFE and the five applications are linked into one
  executable: 904 KB of code, of which the spaceplane's applications are 15 KB (`SE_Step` alone 9 KB). The
  applications need a static symbol table under the names the startup script uses.
- **`/cf` in PROM.** The startup script and tables are a tar image that Renode loads into the PROM area, separately
  from the code, as a real board keeps its configuration separate from its program.
- **A PSP module brings up the network** (the RTEMS BSD stack on the GRETH controller) before cFE starts, so SP_IO
  finds a working socket as it does on Linux. SP_IO itself is unchanged: it replies to whoever sent the packet.
- **Boot PROM duties** are done by the Renode script: the stack pointer at the top of RAM (RTEMS sizes its heap from
  it), the timer prescaler, the UART.

The boot, on the emulated UART:

```
rtems-5.0.0 (SPARC/w/FPU-detect/leon3)
Populating Root file system from TAR file.
CFE_PSP: Host CPU Endian=BIG
CFE_PSP: LEON3 network: GRETH, 10.0.2.2/24, gateway 10.0.2.1
greth: driver attached
SP_GNC 1: SP_GNC initialized: deorbit and entry flight software; waiting for the parameter table (2040 bytes)
SP_IO 1: SP_IO initialized: UDP 50200 (ICD v1; SeSensors 128, SeCommands 384, SeParams 2040 bytes)
CFE_ES_Main: CFE_ES_Main entering OPERATIONAL state
```

The structure sizes the LEON3 reports are the same as on x86-64 (128, 384 and 2040 bytes): with doubles aligned to
8 bytes on both, the layouts are identical, and only the byte order differs.

### 19.2 Byte order: the ground adapts

The wire carries the flight computer's own structures (18.2). For the LEON3 the simulator's side (`lv/spcfs.py`)
builds the same ctypes layouts as big-endian structures (`ctypes.BigEndianStructure` with the same field list) and
copies field by field; the header becomes big-endian too. Nothing changes on board. A round trip through the
big-endian image returns the parameter table byte for byte. autoland took the other route, a little-endian wire
with byte-by-byte conversion on board, and its first PIL flight found a byte-order bug there (its 11.4). Either way,
one side has to know the other's byte order; here it is the ground, which already has the structure definitions.

### 19.3 The flight

```bash
cfs/pil/run_pil.sh python3 lv/sp_mission.py --pil
```

The nominal return of 17.1, from 15 minutes before the burn to the stop, flown by cFS on the emulated LEON3 in
lock-step with JSBSim: 292 483 cycles, about 1.3 ms of wall time each (the emulator, the virtual network and the
simulator together), so 6 minutes of exchanges for 81 minutes of flight software.

| | x86, in-process (MIL) | x86, cFS (SIL) | LEON3, cFS (PIL) |
|---|---|---|---|
| Burn | 115.0 m/s, 1.51° | identical (bit for bit) | 115.0 m/s, 1.51° |
| Entry interface | T+2755 s, 35.23°, 44.90°, 11 981 km to go | identical | T+2755 s, 35.23°, 44.90°, 11 981 km |
| Peak heating, load, jets | 130 W/cm², 1.55 g, 372 N·s | identical | 130 W/cm², 1.54 g, 369 N·s |
| Bank reversals | T+4221, 4505, 4702 s | identical | T+4220, 4503, 4700 s |
| TAEM interface | range left −7.5 km, heading error −11° | identical | −7.1 km, −13° |
| Touchdown | 164 m past the threshold, 1.15 m/s | identical | 164 m, 1.16 m/s |
| Stop | 1034 m | identical | 1034 m |

### 19.4 Why the LEON3 run is not bit-identical, and why that is fine

![MIL against PIL](../docs/pil_divergence.png)

*The position difference between the LEON3 run and the x86 run, and when each kind of output first differs.*

On x86, SIL was bit-identical to MIL once both were compiled alike (18.3). On the LEON3 the compiler and, above all,
the maths library are different (RTEMS's newlib against Linux's glibc): `sin`, `cos`, `atan2`, `exp` and `pow` may
round their last bit differently. From there, the story of the run:

1. **From the first cycle** the navigation-derived angle of attack differs in its last bit (trigonometry).
2. **9 s:** the moment demand to the jets differs in the 16th digit. **101 s:** one jet pulse is a little longer or
   shorter: the jets are on-off actuators with a minimum impulse, so a last-bit difference in the demand eventually
   tips a threshold.
3. **964 s:** the trajectory itself parts, during the burn, by 10⁻⁹ m.
4. **1655 s:** the jets fire in a different pattern; the difference grows to 10⁻⁵ m.
5. **The first pull-up (about 47 min)** amplifies it a thousandfold, and the drag-tracking glide grows it to kilometres
   (an entry is sensitive to its initial conditions: that is why it needs closed-loop guidance).
   **3045 s:** the bank command differs. **4220 s:** the bank reversals come 1 to 2 s earlier.
6. **The guidance absorbs it:** the TAEM interface is 0.4 km from the x86 run's, and the landing is the same.

This is the normal result of a processor-in-the-loop test, and what it is for: the flight software does the same
thing on the flight processor, within the differences that its arithmetic allows, and the closed loop does not care.
The test of "the same" is then a tolerance on the outcome, not bit equality. (autoland saw differences of 10⁻¹² in
an approach of 6.5 minutes; this flight is 81 minutes long, through an entry and with on-off jets, so the same
last-bit differences have far more time and far more thresholds to grow through.)

### 19.5 Running it

```bash
./build_cfs.sh                                    # once: cFS and cmake (chapter 18)
./build_pil.sh                                    # cross-compile for the LEON3 (needs RCC in ~/vp/rcc-1.3.3-gcc, or RCC_DIR)
cfs/pil/run_pil.sh                                # boot the LEON3 alone (console: build/pil/uart.log; Ctrl-C to stop)
cfs/pil/run_pil.sh python3 lv/sp_mission.py --pil --out results/cfs_pil    # fly the return on it (about 8 min)
python3 lv/pil_compare.py                         # the comparison with an in-process run (results/cfs_ref)
```

`run_pil.sh` creates the TAP device inside a private user and network namespace (`unshare -rn`), boots Renode with
the image, waits for SP_IO, runs the command in the same namespace, and stops the emulator.

### 19.6 The deorbit planner on the flight computer

Until now `--onboard` (17.6) ran the planner in the simulator's process, even when the rest of the flight software
ran under cFS. Now it runs where it belongs: with `--cfs` or `--pil`, the simulator sends a plan request (wire type
`SP_W_PLAN`, ICD version 2, carrying the navigation state and the planner's settings), SP_IO hands it to SP_GNC as a
command (`SP_GNC_PLAN_CC`), SP_GNC runs `SE_PlanDeorbit` against its parameter table and publishes the plan
(`SP_GNC_PLAN_MID`), with an event (`deorbit plan found: pass 0, ignition t 878.1 s, 4 evaluations`), and SP_IO
returns it. The planner runs inside SP_GNC's task, between two cycles: lock-step allows it; a flight program would
give it a background task (19.7). SP_IO waits up to 60 s for it instead of the usual 3 s.

The plan computed on the LEON3 gives the same ignition time as the in-process one (878.1 s after the start of the
simulation), and the return flown with it lands as before: touchdown 164 m past the threshold, sink 1.15 m/s, stop
1034 m. The ICD change leaves the cFS-on-x86 run byte-identical to the in-process one (18.3).

### 19.7 The execution budget: how much of the LEON3 does a cycle take?

Chapter 19 so far showed that the flight software computes the same things on the LEON3. A flight computer also has
to compute them **in time**: 60 cycles a second, each finished well within its 16.7 ms frame, alongside everything
else the processor does.

**Measuring on board.** The flight software times itself with its own clock (`OS_GetLocalTime`, 1 µs):

- SP_GNC around `SE_Step`: the algorithm alone;
- SP_IO from the moment the sensor packet is received to the moment the commands leave: the whole frame, including
  the software bus, two task switches, and whatever interrupts ran meanwhile.

Both numbers travel back with the commands (ICD version 2: a `SpTiming_t` after `SeCommands`), and the simulator
logs them per cycle (`timing.csv`). The same code measures on x86 and on the LEON3.

**What the LEON3's clock measures.** In Renode, time is *virtual*: it advances with the executed instructions, at
the CPU model's nominal 100 MIPS. One microsecond on the LEON3's clock is therefore **100 instructions**. That makes
the clock an instruction counter, which is what is wanted. It is not a cycle counter: Renode executes every
instruction exactly but models no pipeline, caches or memory waits (19.1).

One catch, found on the first try: Renode advances its timers once per **global quantum**, 100 µs by default, so
every measurement came out as 0, 100, 200 µs and so on. The run script now takes the quantum as a setting
(`PIL_QUANTUM=1e-6`, in `leon3.resc`). At 1 µs the clock resolves 100 instructions, and the emulation runs 3.5 times
slower: 22 minutes for the return instead of 6. (autoland used Renode hooks on instruction addresses instead: exact,
but at 8 hours per 6-minute approach it would take days here.) The clock calls themselves cost a few hundred
instructions, in the noise.

**The result,** the whole on-board-planned return (burn, entry, glide, TAEM, landing):

![The execution budget on the LEON3](../docs/pil_budget.png)

*Instructions per `SE_Step` on the LEON3, cycle by cycle. The lines are a whole 60 Hz frame at two processor speeds.*

| | Median | 99th percentile | Largest |
|---|---:|---:|---:|
| `SE_Step`, a 60 Hz cycle (navigation, attitude control, surface and jet commands) | 8 500 to 9 200 instructions, by mode | 9 400 to 10 900 | 56 300 |
| `SE_Step`, a 1 Hz guidance cycle before the glide | 11 000 | | |
| `SE_Step`, a 1 Hz guidance cycle in the glide | **about 970 000** | 988 700 | 1 010 600 |
| The whole frame, sensor packet in to commands out | 40 300 | 63 900 | 1 066 300 |
| The deorbit planner, once (17.6) | 14.4 million | | |

Four things stand out.

1. **cFS is most of an ordinary frame.** `SE_Step` is about 9 000 of the frame's 40 000 instructions; the other
   31 000 are the software bus, the pipes and the task switches of 18.2. autoland found the same (33 000 per frame,
   its control law 6 % of it). The middleware sets the floor of the budget.
2. **The trigonometry dominates `SE_Step`.** The LEON3 has a hardware FPU (the image uses `fmuld`, `fdivd`, and an
   inline `fsqrtd`), but `sin`, `cos`, `atan2`, `asin` and `acos` are software routines in RTEMS's maths library,
   newlib: 31 `sin` and `cos` call sites in `SE_Step` alone, each of order a hundred instructions or more.
3. **The clock interrupt shows up.** About 0.8 % of the steps take about 17 000 instructions instead of about
   9 000. That matches the chance that RTEMS's 100 Hz tick falls inside a 90 µs step (0.9 %): the tick costs about
   8 000 instructions. Rarer steps of 30 000 to 56 000 instructions catch other system activity (the 1 Hz cFE
   time and housekeeping messages, the network task). A per-task measurement always includes what preempted it.
4. **The glide guidance is the budget's problem.** Once a second in the glide, guidance finds the range factor by
   bisection: 30 halvings, each evaluating the range prediction, a 41-point integration over velocity (17.2). That
   is about 1 230 drag-profile evaluations, about a million instructions, a hundred times an ordinary cycle.

**From instructions to time** (the bracket of autoland's 11.7, since the emulator has no cycle model: a real LEON3
needs 1 to 2 cycles per instruction, and runs at 50 to 100 MHz):

| Instructions | 100 MHz, 1 cycle per instruction | 50 MHz, 2 cycles per instruction |
|---|---:|---:|
| An ordinary frame, 40 300 | 0.4 ms (2 % of 16.7 ms) | 1.6 ms (10 %) |
| A glide-guidance frame, about 1 020 000 | 10.2 ms (61 %) | **41 ms (2.4 frames)** |
| The deorbit planner, 14.4 million | 0.14 s | 0.58 s |

On a fast LEON3 the flight software as written fits, with 39 % left in its worst frames. On a slow one, the glide
guidance overruns its frame by more than two frames, once a second: the 60 Hz attitude control would stall for
40 ms every second during the most demanding phase of the flight. In lock-step simulation that is invisible (the
simulator waits for the flight computer); on a flight computer it is a missed deadline. This is what a PIL budget
is for. The algorithm is right, and the MIL, SIL and PIL runs all land, yet the software is not flyable on a slow
processor as structured.

The two classic remedies, both for a later step:

- **Take guidance out of the 60 Hz task.** Real flight software runs its loops in rate groups: the Shuttle's
  entry guidance ran at about 0.5 Hz, below the flight control at 25 Hz, in a lower-priority task that can be
  preempted. Guidance then has a whole second (or two) to finish, and the attitude loop keeps its deadline. The
  cFS shape is a separate application or task, scheduled by SCH, publishing the bank command on the software bus.
- **Make it cheaper.** Bisection to 30 halvings resolves the range factor to one part in a billion; the range
  prediction is smooth and nearly proportional to 1/k, so a secant or Newton step from last second's k would
  converge in 2 to 3 predictions, a tenth of the cost. (Any change to guidance changes the trajectory, so the
  campaigns of 17.4 would be rerun.)

The planner, at 0.6 s even on a slow LEON3, is no problem: it runs once, minutes before the burn, and belongs in a
background task (here it runs inside SP_GNC between two cycles, which lock-step allows).

```bash
PIL_QUANTUM=1e-6 cfs/pil/run_pil.sh python3 lv/sp_mission.py --pil --onboard --out results/cfs_pil_ob   # about 25 min
python3 lv/sp_mission.py --cfs --onboard --out results/cfs_sil_ob     # the same on x86 (cFS), for comparison
python3 lv/pil_budget.py                                              # the tables above and docs/pil_budget.png
```

### 19.8 What is next

- **Guidance out of the 60 Hz task** (19.7): a guidance task or application at 1 Hz, below the attitude loop, or a
  cheaper range-factor solver. Then the budget closes on a slow LEON3 too.
- **TAEM and landing into SP_GNC**, and the planner as a background task (18.5): then the whole return, from the burn
  to the stop, runs on the LEON3.
- **A real scheduler.** In lock-step the simulator sets the pace; a flight computer runs from its own clock (SCH at
  60 Hz), and the budget of 19.7 becomes deadlines that can be missed.

---

*[Contents](../README.md#contents) · [← 18. The flight software as a flight program: cFS (step 15)](18-the-flight-software-as-a-flight.md) · [20. Seeing it: replay in FlightGear (step 16) →](20-seeing-it-replay-in-flightgear-step.md)*
