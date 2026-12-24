# F64 single-OOO options. Source in Gowin IDE Tcl console after
# opening f64_single_138b.gprj, then Run All.
set_option -synthesis_tool gowinsynthesis
set_option -vhdl_std vhd2008
set_option -top_module tang_mega_single_top
set_option -output_base_name f64_single
set_option -print_all_synthesis_warning 1
set_option -use_sspi_as_gpio 1
set_option -use_cpu_as_gpio 1
puts "F64 single options applied: top tang_mega_single_top"
