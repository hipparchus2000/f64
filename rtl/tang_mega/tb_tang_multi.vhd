-- tb_tang_multi: single-OOO Tang top simulation.  No SD card
-- (MISO high): boot ROM must print its banner over the real
-- UART pin, attempt SD INIT through the SoC, and park with the
-- documented fallback.  This exercises core fetch from ROM,
-- D-cache fills/writebacks through the wait-state arbiter/BRAM,
-- MMIO UART/timer/PLIC/SD, and reset synchronisation together.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_tang_multi is
end entity tb_tang_multi;

architecture sim of tb_tang_multi is
  constant BIT_CYCLES : natural := 10;
  signal clk : std_logic := '0';
  signal rst_n : std_logic := '0';
  signal uart_tx, uart_rx : std_logic := '1';
  signal led : std_logic_vector(7 downto 0);
  signal halted : std_logic_vector(3 downto 0);
begin
  clk <= not clk after 5 ns;

  dut : entity work.tang_mega_multi_top
    generic map (CLK_FREQ_HZ => 50_000_000, BAUD => 5_000_000,
                 RAM_BYTES => 262_144, INCLUDE_ACCEL => false, N_HARTS => 2,
                 HEARTBEAT_CYCLES => 100_000)
    port map (clk_in => clk, rst_n_in => rst_n,
              uart_tx => uart_tx, uart_rx => uart_rx,
              led_out => led, btn_in => (others => '0'));

  main : process
    variable b : std_logic_vector(7 downto 0);
    variable got : string(1 to 64) := (others => ' ');
    variable n : natural := 0;

    procedure wait_cycles(cnt : natural) is
    begin
      for i in 1 to cnt loop
        wait until rising_edge(clk);
      end loop;
    end procedure;

    procedure uart_recv(byte_out : out std_logic_vector(7 downto 0)) is
    begin
      wait until falling_edge(uart_tx) for 20 ms;
      assert uart_tx = '0'
        report "timeout waiting UART byte, got so far: "
          & got(1 to n) severity failure;
      wait_cycles(BIT_CYCLES + BIT_CYCLES / 2);
      for i in 0 to 7 loop
        byte_out(i) := uart_tx;
        wait_cycles(BIT_CYCLES);
      end loop;
      assert uart_tx = '1'
        report "UART stop bit not high" severity failure;
    end procedure;
  begin
    wait_cycles(20);
    rst_n <= '1';
    -- Banner + fallback line, byte exact.
    while n < 64 loop
      uart_recv(b);
      n := n + 1;
      got(n) := character'val(to_integer(unsigned(b)));
      exit when got(1 to n) = "f64 boot" & LF
        & "no valid image (1)" & LF;
    end loop;
    assert got(1 to n) = "f64 boot" & LF
      & "no valid image (1)" & LF
      report "boot UART mismatch: [" & got(1 to n) & "]"
      severity failure;
    report "TB_TANG_MULTI PASS uart=" & got(1 to n - 1);
    finish;
  end process;
end architecture sim;
