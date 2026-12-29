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
