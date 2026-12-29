#!/bin/sh
# Build the processor-in-the-loop image (README chapter 19): the same flight software as build_cfs.sh, cross-compiled
# for a LEON3 running RTEMS 5 with Gaisler's RCC 1.3.3 (in ~/vp/rcc-1.3.3-gcc, or set RCC_DIR).
# Output: build/pil/exe/cpu1/core-cpu1.exe. Adapted from the autoland project's build_pil.sh.
set -e
ROOT="$(cd "$(dirname "$0")" && pwd)"
[ -d "$ROOT/cfs/bundle/cfe" ] || { echo "run ./build_cfs.sh first (it fetches cFS and cmake)"; exit 1; }
export PATH="$ROOT/.tools/cmake/data/bin:$PATH"
ln -sfn ../sp_defs "$ROOT/cfs/bundle/sp_pil_defs"                  # same mission config, PIL targets
export CFS_APP_PATH="$ROOT/cfs/apps:$ROOT/cfs/psp:$ROOT/cfs/bundle/apps"
B="$ROOT/build/pil"
if [ ! -f "$B/Makefile" ]; then
  mkdir -p "$B"
  cmake -S "$ROOT/cfs/bundle/cfe" -B "$B" -DMISSIONCONFIG=sp_pil \
        -DENABLE_UNIT_TESTS=FALSE -DCFE_EDS_ENABLED=OFF -DCMAKE_BUILD_TYPE=release \
        -DCMAKE_INSTALL_PREFIX=/exe > "$ROOT/build/pil_cmake.log"
fi
make --no-print-directory -C "$B" -j2 mission-all
make --no-print-directory -C "$B" DESTDIR="$B" mission-install >/dev/null
echo "PIL image installed in $B/exe/cpu1"
