#!/bin/sh
# Analyse + simulate each interface block with GHDL, then try a
# generic GHDL synthesis of each RTL top (no target, no timing:
# this only proves the RTL is synthesisable-shaped).
# GHDL=/path/to/ghdl ./run_tests.sh
set -eu
cd "$(dirname "$0")"
GHDL=${GHDL:-ghdl}
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT
STD="--std=08 --workdir=$WORK"

run_tb() {
  echo "== $1 =="
  # shellcheck disable=SC2086
  $GHDL -a $STD $2
  # shellcheck disable=SC2086
  $GHDL -e $STD "$1"
  # shellcheck disable=SC2086
  $GHDL -r $STD "$1" --assert-level=error
}

run_tb tb_tmds_encoder "f64_tmds_encoder.vhd tb_tmds_encoder.vhd"
run_tb tb_i2s_tx       "f64_i2s_tx.vhd tb_i2s_tx.vhd"
run_tb tb_rmii_shim    "f64_async_fifo.vhd f64_rmii_shim.vhd tb_rmii_shim.vhd"
run_tb tb_ddr3_ctrl    "f64_ddr3_ctrl.vhd tb_ddr3_ctrl.vhd"

for top in f64_tmds_encoder f64_i2s_tx f64_rmii_shim f64_ddr3_ctrl; do
  echo "== synth $top =="
  # shellcheck disable=SC2086
  $GHDL --synth $STD "$top" > "$WORK/$top.netlist.vhd"
  wc -l < "$WORK/$top.netlist.vhd"
done
echo "ALL INTERFACE TESTS PASS"
