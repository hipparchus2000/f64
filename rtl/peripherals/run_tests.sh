#!/bin/sh
# Analyse + simulate each peripheral block with GHDL, then try a
# generic GHDL synthesis of each RTL top (no target, no timing:
# this only proves the RTL is synthesisable-shaped).  The DDR3
# device model is simulation-only and is not synthesised.
# GHDL=/path/to/ghdl ./run_tests.sh
set -eu
cd "$(dirname "$0")"
GHDL=${GHDL:-ghdl}
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT
STD="--std=08 --workdir=$WORK"
IF=../interfaces

run_tb() {
  echo "== $1 =="
  # shellcheck disable=SC2086
  $GHDL -a $STD $2
  # shellcheck disable=SC2086
  $GHDL -e $STD "$1"
  # shellcheck disable=SC2086
  $GHDL -r $STD "$1" --assert-level=error
}

run_tb tb_ddr3_system \
  "$IF/f64_ddr3_ctrl.vhd f64_ddr3_model.vhd tb_ddr3_system.vhd"
run_tb tb_sd_spi_host "f64_sd_spi_host.vhd tb_sd_spi_host.vhd"
run_tb tb_eth_mac \
  "$IF/f64_async_fifo.vhd $IF/f64_rmii_shim.vhd f64_eth_mac.vhd tb_eth_mac.vhd"
run_tb tb_hdmi_tx \
  "$IF/f64_tmds_encoder.vhd f64_hdmi_tx.vhd tb_hdmi_tx.vhd"
run_tb tb_dma \
  "$IF/f64_ddr3_ctrl.vhd f64_ddr3_model.vhd f64_dma.vhd tb_dma.vhd"

# Synthesis-shape check.  Re-analyse the RTL tops together so
# each --synth sees its dependencies.
# shellcheck disable=SC2086
$GHDL -a $STD "$IF/f64_async_fifo.vhd" "$IF/f64_tmds_encoder.vhd" \
  f64_sd_spi_host.vhd f64_eth_mac.vhd f64_hdmi_tx.vhd f64_dma.vhd
for top in f64_sd_spi_host f64_eth_mac f64_hdmi_tx f64_dma; do
  echo "== synth $top =="
  # shellcheck disable=SC2086
  $GHDL --synth $STD "$top" > "$WORK/$top.netlist.vhd"
  wc -l < "$WORK/$top.netlist.vhd"
done
echo "ALL PERIPHERAL TESTS PASS"
