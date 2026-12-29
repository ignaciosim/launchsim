#!/bin/bash
# Processor-in-the-loop (README chapter 19): boot the LEON3 flight software image in Renode and run a command (the
# simulator) on the same virtual network.
#
#   cfs/pil/run_pil.sh [command ...]     e.g. cfs/pil/run_pil.sh python3 lv/sp_mission.py --pil
#
# Everything runs inside a private user + network namespace (unshare -rn), where a TAP device can be created without
# root: host side 10.0.2.1, LEON3 10.0.2.2. With no command, the target boots and runs until Ctrl-C.
# PIL_QUANTUM=1e-6 makes the on-board clock resolve 1 us (100 instructions) for execution times, at a cost in speed.
# Adapted from the autoland project's pil/run_pil.sh.
set -e
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
RENODE="${RENODE:-$HOME/vp/renode/renode}"
EXE="$ROOT/build/pil/exe/cpu1"
OUT="$ROOT/build/pil"
[ -f "$EXE/core-cpu1.exe" ] || { echo "build the image first: ./build_pil.sh"; exit 1; }
unshare -rn true 2>/dev/null || { echo "PIL: unprivileged user namespaces are not available here"; exit 1; }

# 1. the /cf file system image (what would be programmed into the board's PROM/EEPROM): a tar archive, unpacked by
#    the OSAL BSP at boot; /cf maps to /mnt/eeprom
STAGE="$OUT/cf_stage"
rm -rf "$STAGE" && mkdir -p "$STAGE/mnt/eeprom"
cp "$EXE"/eeprom/*.scr "$EXE"/eeprom/*.tbl "$STAGE/mnt/eeprom/"
(cd "$STAGE" && tar --format=ustar --owner=0 --group=0 -cf "$OUT/cf.tar" mnt)

# 2. boot in a private network namespace, wait for the apps, run the command, stop the target
export ROOT RENODE EXE OUT
BODY='
set -e
ip link set lo up
ip tuntap add dev sptap0 mode tap
ip addr add 10.0.2.1/24 dev sptap0
ip link set sptap0 up
UART="$OUT/uart.log"; rm -f "$UART"
"$RENODE" --disable-gui --plain -P -1 \
   -e "\$image=@$EXE/core-cpu1.exe; \$cfimage=@$OUT/cf.tar; \$uartlog=@$UART; \$tap=\"sptap0\"; \$quantum=\"${PIL_QUANTUM:-0.0001}\"; include @$ROOT/cfs/pil/leon3.resc" \
   > "$OUT/renode.log" 2>&1 &
RPID=$!
trap "kill $RPID 2>/dev/null; wait $RPID 2>/dev/null" EXIT
echo "PIL: booting the LEON3 (console: $UART)"
for i in $(seq 1 600); do
  grep -q "SP_IO initialized" "$UART" 2>/dev/null && break
  kill -0 $RPID 2>/dev/null || { echo "PIL: Renode exited (see $OUT/renode.log)"; exit 1; }
  sleep 0.5
done
grep -q "SP_IO initialized" "$UART" || { echo "PIL: flight software did not come up"; exit 1; }
echo "PIL: flight software up"
[ $# -gt 0 ] || { wait $RPID; exit; }
rc=0; "$@" || rc=$?
exit $rc
'
exec unshare -rn bash -c "$BODY" pil "$@"
