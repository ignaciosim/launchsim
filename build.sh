#!/bin/sh
# Build the launcher flight software as a shared library for the Python MIL harness (lv/fsw.py).
set -e
cd "$(dirname "$0")"
mkdir -p build/mil
CFLAGS="-std=c99 -pedantic -Wall -Wextra -Werror -Wstrict-prototypes -Wcast-align -Wshadow -O2 -fPIC -shared"
gcc $CFLAGS -Ifsw fsw/lv_gnc.c fsw/lv_nav.c fsw/lv_sp.c fsw/lv_fdir.c fsw/lv_rcs.c -lm -o build/mil/liblv_gnc.so
echo "built build/mil/liblv_gnc.so"
gcc $CFLAGS -Ifsw fsw/cap_gnc.c fsw/lv_rcs.c fsw/lv_fdir.c -lm -o build/mil/libcap_gnc.so
echo "built build/mil/libcap_gnc.so (the entry capsule, step 9)"
gcc $CFLAGS -Ifsw fsw/sp_alg.c fsw/taem_geo.c fsw/sp_ent.c fsw/ent_common.c fsw/sp_deorbit.c -lm -o build/mil/libsp_alg.so
echo "built build/mil/libsp_alg.so (the spaceplane: deorbit, entry, TAEM, approach and landing, steps 11-14)"
gcc $CFLAGS -Ifsw fsw/wr_alg.c fsw/taem_geo.c fsw/wr_ent.c fsw/ent_common.c -lm -o build/mil/libwr_alg.so
echo "built build/mil/libwr_alg.so (the waverider: approach and landing, step 20)"
