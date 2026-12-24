# Gowin bring-up-only build (no core).  Usage (from this dir):
#   DEVICE_VERSION=C gw_sh build_bringup.tcl
# DEVICE_VERSION must match chip marking (B or C).  PART
# defaults to the C1/I0 grade; override if marking differs.
#
# Fallback pack for the f64_core synthesis OOM (docs/GOWIN-OOM.md):
# the project contains ONLY tang_uart.vhd +
# tang_bringup_standalone.vhd + constraints.  No f64_core,
# f64_soc or quad file is added, so Gowin cannot OOM compiling
# them (it compiles every file in the project, reachable or
# not).  Same pins/ports as the single top, so the minimal
# .cst/.sdc apply unchanged.  Expected: banner + echo on UART,
# LED[0] heartbeat, LED[1..2] button mirrors.
set version $env(DEVICE_VERSION)
if {$version ne "B" && $version ne "C"} {
  error "DEVICE_VERSION must be B or C from chip marking"
}
set part "GW5AST-LV138PG484AC1/I0"
if {[info exists env(PART)]} { set part $env(PART) }
set here [file dirname [file normalize [info script]]]
set root [file normalize "$here/../../.."]
create_project -name "f64_bringup" -dir "$here/work_bringup" \
  -pn $part -device_version $version -force
add_file "$root/rtl/tang_mega/tang_uart.vhd"
add_file "$root/rtl/tang_mega/tang_bringup_standalone.vhd"
add_file "$here/tang_mega_minimal.cst"
add_file "$here/tang_mega_minimal.sdc"
set_option -synthesis_tool gowinsynthesis
set_option -vhdl_std vhd2008
set_option -top_module tang_bringup_standalone
set_option -output_base_name "f64_bringup"
set_option -print_all_synthesis_warning 1
set_option -use_sspi_as_gpio 1
set_option -use_cpu_as_gpio 1
run all
