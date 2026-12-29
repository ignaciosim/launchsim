/*
 * RTEMS configuration of the processor-in-the-loop image (LEON3, RTEMS 5; README chapter 19).
 * From the autoland project's leon3_bsp_rtems_cfg.h.
 * Replaces OSAL's default_bsp_rtems_cfg.h, which configures a PC: its IDE/ATA
 * drivers are dropped and the GRLIB drivers of the LEON3 board are added.
 * Included by the OSAL BSP (bsp_init.c) before <rtems/confdefs.h>.
 */
#ifndef BSP_RTEMS_CFG_H
#define BSP_RTEMS_CFG_H

#include "osconfig.h"

#define TASK_INTLEVEL 0
#define CONFIGURE_INIT
#define CONFIGURE_INIT_TASK_ATTRIBUTES \
    (RTEMS_FLOATING_POINT | RTEMS_PREEMPT | RTEMS_NO_TIMESLICE | RTEMS_ASR | RTEMS_INTERRUPT_LEVEL(TASK_INTLEVEL))
#define CONFIGURE_INIT_TASK_STACK_SIZE (64 * 1024)
#define CONFIGURE_INIT_TASK_PRIORITY   10

/* OSAL objects, plus margin for RTEMS's own: the network stack adds tasks and semaphores */
#define CONFIGURE_MAXIMUM_TASKS          (OS_MAX_TASKS + 16)
#define CONFIGURE_MAXIMUM_TIMERS         (OS_MAX_TIMERS + 2)
#define CONFIGURE_MAXIMUM_SEMAPHORES     (OS_MAX_BIN_SEMAPHORES + OS_MAX_COUNT_SEMAPHORES + OS_MAX_MUTEXES + 32)
#define CONFIGURE_MAXIMUM_MESSAGE_QUEUES (OS_MAX_QUEUES + 4)
#define CONFIGURE_MAXIMUM_DRIVERS        10
#define CONFIGURE_MAXIMUM_POSIX_KEYS     4
#define CONFIGURE_MAXIMUM_FILE_DESCRIPTORS (OS_MAX_NUM_OPEN_FILES + 8 + 16)

#define CONFIGURE_RTEMS_INIT_TASKS_TABLE
#define CONFIGURE_APPLICATION_NEEDS_CONSOLE_DRIVER
#define CONFIGURE_APPLICATION_NEEDS_CLOCK_DRIVER
#define CONFIGURE_USE_IMFS_AS_BASE_FILESYSTEM
#define CONFIGURE_FILESYSTEM_RFS /* cFE formats its RAM disk with RFS */
#define CONFIGURE_FILESYSTEM_IMFS
#define CONFIGURE_FILESYSTEM_DEVFS
#define CONFIGURE_APPLICATION_NEEDS_LIBBLOCK

#define CONFIGURE_UNIFIED_WORK_AREAS /* one heap for RTEMS objects and malloc (also keeps the
                                        default configuration out of the link, autoland README 11.3) */
#define CONFIGURE_EXECUTIVE_RAM_SIZE    (8 * 1024 * 1024)
#define CONFIGURE_MICROSECONDS_PER_TICK 10000 /* 100 Hz system tick */
#define CONFIGURE_STACK_CHECKER_ENABLED /* fill stacks with a pattern: stack use in the task report */

#include <rtems/confdefs.h>

/* GRLIB drivers, found on the AMBA plug-and-play bus by the driver manager */
#define CONFIGURE_DRIVER_AMBAPP_GAISLER_GPTIMER
#define CONFIGURE_DRIVER_AMBAPP_GAISLER_APBUART
#define CONFIGURE_DRIVER_AMBAPP_GAISLER_GRETH
#include <drvmgr/drvmgr_confdefs.h>

#endif
