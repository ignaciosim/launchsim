project(SP_GNC C)
# the deorbit and entry flight software: fsw/sp_ent.c, fsw/ent_common.c and fsw/sp_deorbit.c are the same sources as the library the
# Python harness calls (build.sh -> build/mil/libsp_alg.so), compiled in unchanged
set(LS_FSW ${CMAKE_CURRENT_SOURCE_DIR}/../../../fsw)
add_cfe_app(sp_gnc fsw/src/sp_gnc.c ${LS_FSW}/sp_ent.c ${LS_FSW}/ent_common.c ${LS_FSW}/sp_deorbit.c)
target_include_directories(sp_gnc PUBLIC ${LS_FSW} ${CMAKE_CURRENT_SOURCE_DIR}/../sp_io/fsw/inc)
target_link_libraries(sp_gnc m)
# the same optimisation as the harness's library (build.sh): at another level gcc evaluates some expressions
# differently (for example sin and cos fused into sincos), the last bits differ, and the closed loop amplifies them
target_compile_options(sp_gnc PRIVATE -O2)
