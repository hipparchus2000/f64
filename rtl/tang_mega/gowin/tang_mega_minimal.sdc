# 50 MHz oscillator on V22 (proved, board research doc).
create_clock -name clk_in -period 20.000 [get_ports {clk_in}]
set_false_path -from [get_ports {rst_n_in uart_rx btn_in[*]}]
