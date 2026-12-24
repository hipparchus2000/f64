# Gowin build script. Usage (from this directory):
#   F64_TOP=tang_mega_bringup_top DEVICE_VERSION=C gw_sh build.tcl
# Tops: tang_mega_bringup_top | tang_mega_single_top |
#       tang_mega_multi_top (N_HARTS generic default 2;
#       edit generic or use IDE parameter override for 1/4,
#       INCLUDE_ACCEL default false on single/multi)
# DEVICE_VERSION must match chip marking (B or C). PART
# defaults to the C1/I0 grade; override if marking differs.
set top $env(F64_TOP)
set version $env(DEVICE_VERSION)
if {$version ne "B" && $version ne "C"} {
  error "DEVICE_VERSION must be B or C from chip marking"
}
set part "GW5AST-LV138PG484AC1/I0"
if {[info exists env(PART)]} { set part $env(PART) }
set here [file dirname [file normalize [info script]]]
set root [file normalize "$here/../../.."]
create_project -name "f64_$top" -dir "$here/work" -pn $part \
  -device_version $version -force
foreach f {
  rtl/f64_bootrom_pkg.vhd
  rtl/inference/f64_inference.vhd
  rtl/blitter/f64_blitter.vhd
  rtl/f64_soc.vhd
  rtl/f64_core.vhd
  rtl/quad/f64_quad_arbiter.vhd
  rtl/quad/f64_quad_top.vhd
  rtl/memory/f64_mem_arbiter.vhd
  rtl/memory/f64_bram_backend.vhd
  rtl/tang_mega/tang_uart.vhd
  rtl/tang_mega/tang_ps2_rx.vhd
  rtl/tang_mega/tang_mega_top.vhd
  rtl/tang_mega/tang_mega_bringup_top.vhd
  rtl/tang_mega/tang_mega_single_top.vhd
  rtl/tang_mega/tang_mega_multi_top.vhd
} { add_file "$root/$f" }
add_file "$here/tang_mega_minimal.cst"
add_file "$here/tang_mega_minimal.sdc"
set_option -synthesis_tool gowinsynthesis
set_option -vhdl_std vhd2008
set_option -top_module $top
set_option -output_base_name "f64_$top"
set_option -print_all_synthesis_warning 1
set_option -use_sspi_as_gpio 1
set_option -use_cpu_as_gpio 1
run all
