# F64 bring-up options. Source in Gowin IDE Tcl console after
# opening f64_bringup_138b.gprj, then Run All.
set_option -synthesis_tool gowinsynthesis
set_option -vhdl_std vhd2008
set_option -top_module tang_bringup_standalone
set_option -output_base_name f64_bringup
set_option -print_all_synthesis_warning 1
set_option -use_sspi_as_gpio 1
set_option -use_cpu_as_gpio 1
puts "F64 bringup options applied: top tang_bringup_standalone"
