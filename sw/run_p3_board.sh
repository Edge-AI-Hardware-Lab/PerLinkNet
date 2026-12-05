#!/bin/sh
# run_p3_board.sh -- Board run steps for the PerLinkNet array (load, weights, replay, checks).
# PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

set -u
D=$(cd "$(dirname "$0")" && pwd)
STEP=${1:-}
BIT=$(ls "$D"/p3hw_*.bit.bin 2>/dev/null | head -1)
[ -n "$BIT" ] || { echo "no p3hw_*.bit.bin next to this script"; exit 1; }
NAME=$(basename "$BIT")
FNODE=$(cat "$D/node_hz.txt")
R=$D/results/$(date +%Y%m%d_%H%M%S)_$STEP
mkdir -p "$R"
P() { c=$1; shift; "$D/p3ctl" "$c" --fnode "$FNODE" "$@"; }

run() {
case "$STEP" in
load)
  if ps | grep -E "afdm_radio|p1ctl|p3ctl (replay|radio)" | grep -v grep; then
    echo "REFUSED: another radio/PL session is running (see above)"; return 1
  fi
  echo "previous loads:"; dmesg | grep "fpga0: writing" | tail -3
  "$D/p3ctl" fixup || return 1                     # PS registers only, before any PL exists
  mkdir -p /lib/firmware
  cp "$BIT" /lib/firmware/ || return 1
  echo 0 > /sys/class/fpga_manager/fpga0/flags
  echo "$NAME" > /sys/class/fpga_manager/fpga0/firmware
  echo "fpga0 state: $(cat /sys/class/fpga_manager/fpga0/state)"
  sha256sum "/lib/firmware/$NAME"
  sleep 1                                          # MMCM lock + proc_sys_reset release
  P status
  P radio
  ;;
bitexact)
  P weights "$D/p3_weights.hex" || return 1
  for k in 1 2; do
    P replay "$D/p3hw_scene.hex" --once --chunk 1024 --out "$R/recs_$k.bin"
    P cmp "$D/golden_records.hex" "$R/recs_$k.bin"
  done ;;
rate)
  P weights "$D/p3_weights.hex" || return 1
  P replay "$D/p3hw_scene.hex" --secs "${SECS:-60}" --chunk 8192 ;;
td)
  P weights "$D/p3_weights.hex" || return 1
  P replay "$D/p3hw_scene.hex" --once --chunk 1024 --out "$R/recs_td.bin"
  P cmp "$D/golden_records.hex" "$R/recs_td.bin"
  P td "$R/recs_td.bin" --csv "$R/td.csv" ;;
radio)
  P radio --hold ;;
status)
  P status ;;
*)
  echo "usage: run_p3_board.sh load|bitexact|rate|td|radio|status"; return 2 ;;
esac
}
run > "$R/console.log" 2>&1
rc=$?
cat "$R/console.log"
echo "STEP_DONE $STEP rc=$rc -> $R"
