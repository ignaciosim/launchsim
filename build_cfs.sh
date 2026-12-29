#!/bin/sh
# Build the spaceplane flight software under cFS (README chapter 18): upstream cFS v7.0.1 (cfs/bundle, not in the
# repository: fetched here), our mission configuration (cfs/sp_defs) and our apps (cfs/apps).
# Output: build/cfs/exe/cpu1 (run ./core-cpu1 there). Structure adapted from the autoland project's build_cfs.sh.
set -e
ROOT="$(cd "$(dirname "$0")" && pwd)"
CMAKE_DIR="$ROOT/.tools/cmake/data/bin"
if [ ! -x "$CMAKE_DIR/cmake" ]; then
  python3 -m pip install -q --target "$ROOT/.tools" "cmake<4"        # cFS v7.0.1 needs cmake < 4; no root needed
fi
export PATH="$CMAKE_DIR:$PATH"
if [ ! -d "$ROOT/cfs/bundle/cfe" ]; then
  git clone -q --depth 1 --branch v7.0.1 --recurse-submodules --shallow-submodules https://github.com/nasa/cFS.git "$ROOT/cfs/bundle"
fi
ln -sfn ../sp_defs "$ROOT/cfs/bundle/sp_defs"                       # cFS expects <mission>_defs next to cfe/
mkdir -p "$ROOT/cfs/apps"
export CFS_APP_PATH="$ROOT/cfs/apps:$ROOT/cfs/bundle/apps"
B="$ROOT/build/cfs"
if [ ! -f "$B/Makefile" ]; then
  cmake -S "$ROOT/cfs/bundle/cfe" -B "$B" -DMISSIONCONFIG=sp -DSIMULATION=native \
        -DENABLE_UNIT_TESTS=FALSE -DCFE_EDS_ENABLED=OFF -DCMAKE_BUILD_TYPE=debug \
        -DCMAKE_INSTALL_PREFIX=/exe > "$ROOT/build/cfs_cmake.log"
fi
make --no-print-directory -C "$B" -j2 mission-all
make --no-print-directory -C "$B" DESTDIR="$B" mission-install >/dev/null
echo "flight software installed in $B/exe/cpu1"
