project(SP_IO C)
# the I/O card towards the simulator (lock-step UDP bridge; README chapter 18)
add_cfe_app(sp_io fsw/src/sp_io.c)
target_include_directories(sp_io PUBLIC fsw/inc ${CMAKE_CURRENT_SOURCE_DIR}/../../../fsw)
