# F64 OOO no-HDMI clock constraints, run4 29 Dec 2026.
# Board clock 50 MHz; clk_div_r is fabric divide-by-16 = 3.125 MHz.
# Declaring it as a generated clock stops PnR treating the whole
# core domain as an unconstrained 50 MHz (global_freq) domain.
create_clock -name clk_in -period 20.000 [get_ports {clk_in}]
create_generated_clock -name clk_sys -source [get_ports {clk_in}] -divide_by 16 [get_nets {clk_div_r}]
set_false_path -from [get_ports {rst_n_in uart_rx btn_in[*]}]
