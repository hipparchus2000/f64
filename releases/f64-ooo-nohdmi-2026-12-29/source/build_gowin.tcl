# F64 out-of-order, no HDMI — Gowin build (29 December 2026)
# Run with gw_sh (Gowin EDA V1.9.11.03 Education) from this folder,
# or adapt $d to where the source files live.
#
# IMPORTANT: replicate_resources and clock_route_order must stay 0.
# With replicate_resources 1 and clock_route_order 1 together, Gowin
# V1.9.11.03 crashes deterministically at routing start (access
# violation in gowin.dll, exception 0xc0000005, same fault offset
# four times: three IDE runs and one gw_sh reproduction). Which of
# the two options, or their combination, triggers the crash was not
# isolated — both were removed together. Do not re-enable either
# without testing.
set d {.}
create_project -name f64_ooo -dir $d -pn GW5AST-LV138PG484AC1/I0 -device_version B -force
foreach f {f64_bootrom_pkg f64_inference f64_blitter f64_tmds_encoder f64_hdmi_fb f64_soc f64_core f64_mem_arbiter f64_bram_backend tang_uart tang_ps2_rx tang_mega_top tang_mega_single_top} { add_file $d/$f.vhd }
add_file $d/ooo_nohdmi.cst
add_file $d/ooo_nohdmi4.sdc
set_option -top_module tang_mega_single_top
set_option -vhdl_std vhd2008
set_option -global_freq 50
set_option -use_sspi_as_gpio 1
set_option -use_cpu_as_gpio 1
set_option -replicate_resources 0
set_option -maxfan 1000
set_option -clock_route_order 0
set_option -place_option 0
set_option -route_option 0
run all
