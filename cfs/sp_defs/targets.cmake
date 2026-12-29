# launchsim spaceplane flight software under cFS (README chapter 18).
# One flight computer, cpu1: the cFS lab apps for commanding (CI_LAB), telemetry (TO_LAB) and scheduling (SCH_LAB),
# then the spaceplane's apps as they are added. Structure adapted from the autoland project's cFS mission (autoland_defs).
SET(MISSION_NAME "LaunchsimSP")
SET(SPACECRAFT_ID 0x53)
SET(FT_INSTALL_SUBDIR "host/functional-test")
SET(MISSION_CPUNAMES cpu1)
SET(cpu1_PROCESSORID 1)
SET(cpu1_APPLIST ci_lab to_lab sch_lab sp_io sp_gnc)
SET(cpu1_FILELIST cfe_es_startup.scr)

# Processor-in-the-loop build (./build_pil.sh, MISSIONCONFIG=sp_pil; README chapter 19): the same apps cross-compiled
# for an emulated LEON3 running RTEMS 5. There is no dynamic loader, so the apps are linked into the image (and need a
# static symbol table under the names the startup script uses), and a PSP module brings up the GRETH Ethernet
# controller. As in the autoland project's PIL build.
if (MISSIONCONFIG STREQUAL "sp_pil")
  SET(cpu1_SYSTEM leon3-rtems5)
  SET(cpu1_STATIC_APPLIST ${cpu1_APPLIST})
  SET(cpu1_APPLIST)
  SET(cpu1_PSP_MODULELIST net_leon3_rtems)
  foreach(APP ci_lab to_lab sch_lab sp_io sp_gnc)
    string(TOUPPER ${APP} UAPP)
    list(APPEND cpu1_STATIC_SYMLIST ${UAPP}_AppMain,${UAPP} ${UAPP}_AppMain,${APP})
  endforeach()
endif()
