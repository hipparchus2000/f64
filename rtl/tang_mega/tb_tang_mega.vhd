-- tb_tang_mega: simulation checks for the Tang Mega bring-up
-- top and the PS/2 receiver.  Covers: reset release, heartbeat
-- LED toggling, UART banner bytes at the configured baud, UART
-- RX->TX echo, PS/2 good-frame decode and bad-parity drop.
-- Does NOT cover f64_core/f64_soc (their gate is the golden
-- trace-diff harness) or anything board-level (pins, PLL, DDR,
-- HDMI, Ethernet are stubs -- see README.md).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_tang_mega is
end entity tb_tang_mega;

architecture sim of tb_tang_mega is
  -- CLKS_PER_BIT = 10000/1000 = 10 sys clocks per UART bit.
  constant BIT_CYCLES : natural := 10;
  signal clk : std_logic := '0';
  signal rst_n : std_logic := '0';
  signal uart_tx, uart_rx : std_logic := '1';
  signal led : std_logic_vector(7 downto 0);
  signal led0_seen_0, led0_seen_1 : std_logic := '0';

  signal ps2_clk, ps2_data : std_logic := '1';
  signal ps2_byte : std_logic_vector(7 downto 0);
  signal ps2_valid : std_logic;
  signal ps2_count : natural := 0;
  signal ps2_last : std_logic_vector(7 downto 0) := (others => '0');
  signal ps2_rst : std_logic := '1';
begin
  clk <= not clk after 5 ns;

  dut : entity work.tang_mega_bringup_top
    generic map (CLK_FREQ_HZ => 10_000, BAUD => 1_000,
                 HEARTBEAT_CYCLES => 50)
    port map (clk_in => clk, rst_n_in => rst_n,
              uart_tx => uart_tx, uart_rx => uart_rx,
              led_out => led, btn_in => (others => '0'),
              sw_in => (others => '0'));

  ps2_dut : entity work.tang_ps2_rx
    generic map (TIMEOUT_CYCLES => 200)
    port map (clk => clk, rst => ps2_rst,
              ps2_clk => ps2_clk, ps2_data => ps2_data,
              byte_data => ps2_byte, byte_valid => ps2_valid);

  led_monitor : process (clk)
  begin
    if rising_edge(clk) then
      if led(0) = '0' then led0_seen_0 <= '1'; end if;
      if led(0) = '1' then led0_seen_1 <= '1'; end if;
    end if;
  end process;

  ps2_monitor : process (clk)
  begin
    if rising_edge(clk) and ps2_valid = '1' then
      ps2_count <= ps2_count + 1;
      ps2_last  <= ps2_byte;
    end if;
  end process;

  main : process
    variable b : std_logic_vector(7 downto 0);
    variable banner : string(1 to 18);

    procedure wait_cycles(n : natural) is
    begin
      for i in 1 to n loop
        wait until rising_edge(clk);
      end loop;
    end procedure;

    -- Decode one 8N1 byte from uart_tx, sampling mid-bit.
    procedure uart_recv(variable byte_out
                        : out std_logic_vector(7 downto 0)) is
    begin
      wait until falling_edge(uart_tx);
      wait_cycles(BIT_CYCLES + BIT_CYCLES / 2);  -- mid data bit 0
      for i in 0 to 7 loop
        byte_out(i) := uart_tx;
        wait_cycles(BIT_CYCLES);
      end loop;
      assert uart_tx = '1'
        report "UART stop bit not high" severity failure;
    end procedure;

    procedure uart_send(byte_in : std_logic_vector(7 downto 0)) is
    begin
      uart_rx <= '0';                            -- start
      wait_cycles(BIT_CYCLES);
      for i in 0 to 7 loop
        uart_rx <= byte_in(i);
        wait_cycles(BIT_CYCLES);
      end loop;
      uart_rx <= '1';                            -- stop
      wait_cycles(BIT_CYCLES);
    end procedure;

    -- One PS/2 frame; parity_bit is explicit so the TB can send
    -- a deliberately bad frame.
    procedure ps2_send(byte_in : std_logic_vector(7 downto 0);
                       parity_bit : std_logic) is
      variable frame : std_logic_vector(10 downto 0);
    begin
      frame := '1' & parity_bit & byte_in & '0';
      for i in 0 to 10 loop
        ps2_data <= frame(i);
        wait_cycles(20);
        ps2_clk <= '0';
        wait_cycles(20);
        ps2_clk <= '1';
      end loop;
      wait_cycles(40);
    end procedure;
  begin
    -- Reset, then banner.
    wait_cycles(20);
    rst_n <= '1';
    for i in 1 to 18 loop
      uart_recv(b);
      banner(i) := character'val(to_integer(unsigned(b)));
    end loop;
    assert banner = "F64 TANG BRINGUP" & CR & LF
      report "banner mismatch: [" & banner & "]" severity failure;
    report "banner OK";

    -- Heartbeat must have toggled during the banner.
    assert led0_seen_0 = '1' and led0_seen_1 = '1'
      report "heartbeat LED did not toggle" severity failure;
    report "heartbeat OK";

    -- Echo: 0xA5 in, 0xA5 back.
    uart_send(x"A5");
    uart_recv(b);
    assert b = x"A5"
      report "echo mismatch" severity failure;
    report "echo OK";

    -- PS/2: 0x1C has three 1 bits, so odd parity bit is 0.
    ps2_rst <= '0';
    wait_cycles(5);
    ps2_send(x"1C", '0');
    wait_cycles(10);
    assert ps2_count = 1 and ps2_last = x"1C"
      report "PS/2 good frame not decoded" severity failure;
    -- Same byte, wrong parity: must be dropped.
    ps2_send(x"1C", '1');
    wait_cycles(10);
    assert ps2_count = 1
      report "PS/2 bad-parity frame not dropped" severity failure;
    report "ps2 OK";

    report "TB_TANG_MEGA PASS";
    finish;
  end process;
end architecture sim;
