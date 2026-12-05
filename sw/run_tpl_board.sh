#!/bin/sh
# run_tpl_board.sh -- Board run steps for the template array (load, template table, replay, checks).
# PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

set -u
D=$(cd "$(dirname "$0")" && pwd)
STEP=${1:-}; SC=${2:-}
BIT=$(ls "$D"/p3tpl_*.bit.bin 2>/dev/null | head -1)
[ -n "$BIT" ] || { echo "no p3tpl_*.bit.bin next to this script"; exit 1; }
NAME=$(basename "$BIT")
FNODE=$(cat "$D/node_hz.txt")
R=$D/results/$(date +%Y%m%d_%H%M%S)_$STEP${SC:+_$SC}
mkdir -p "$R"
P() { c=$1; shift; "$D/p3ctl" "$c" --fnode "$FNODE" "$@"; }

run() {
case "$STEP" in
load)
  if ps | grep -E "afdm_radio|p1ctl|p3ctl (replay|radio|live)|npu_|dpu" | grep -v grep; then
    echo "REFUSED: another radio/PL/NPU session is running (see above)"; return 1
  fi
  if lsmod 2>/dev/null | grep -q xlnx_dpu; then echo "REFUSED: xlnx_dpu is loaded"; return 1; fi
  echo "previous loads:"; dmesg | grep "fpga0: writing" | tail -3
  echo "PL0_REF_CTRL before: $(devmem 0xFF5E00C0 32)"
  devmem 0xFF5E00C0 32 0x01010F00
  echo "PL0_REF_CTRL set:    $(devmem 0xFF5E00C0 32)"
  "$D/p3ctl" fixup || return 1
  mkdir -p /lib/firmware; cp "$BIT" /lib/firmware/ || return 1
  echo 0 > /sys/class/fpga_manager/fpga0/flags
  echo "$NAME" > /sys/class/fpga_manager/fpga0/firmware
  echo "fpga0 state: $(cat /sys/class/fpga_manager/fpga0/state)"
  sha256sum "/lib/firmware/$NAME"
  sleep 1
  devmem 0xFF0A0304 32 $(printf '0x%08X' $(( $(devmem 0xFF0A0304 32) | 0x4000 )))
  devmem 0xFF0A0308 32 $(printf '0x%08X' $(( $(devmem 0xFF0A0308 32) | 0x4000 )))
  devmem 0xFF0A0020 32 0xBFFF0000
  echo "radio parked: DATA_4_RO $(devmem 0xFF0A0070 32) (RESETB low, TX off)"
  P status ;;
tplload)
  if [ -n "${CORRUPT:-}" ]; then P tplload "$D/tbl" --corrupt "$CORRUPT"; else P tplload "$D/tbl"; fi ;;
tplcheck)
  P tplcheck "$D/tbl" ;;
bitexact)
  [ -f "$D/scenes/$SC.hex" ] || { echo "no scenes/$SC.hex"; return 2; }
  for k in 1 2; do
    P replay "$D/scenes/$SC.hex" --once --chunk 8192 --out "$R/recs_$k.bin"
    P cmp "$D/golden/${SC}_golden_records.hex" "$R/recs_$k.bin"
  done ;;
rate)
  [ -f "$D/scenes/$SC.hex" ] || { echo "no scenes/$SC.hex"; return 2; }
  P replay "$D/scenes/$SC.hex" --secs "${SECS:-60}" --chunk 8192 ;;
status)
  P status ;;
*)
  echo "usage: run_tpl_board.sh load|tplload|tplcheck|bitexact SCENE|rate SCENE|status"; return 2 ;;
esac
}
run > "$R/console.log" 2>&1
rc=$?
cat "$R/console.log"
echo "STEP_DONE $STEP rc=$rc -> $R"
