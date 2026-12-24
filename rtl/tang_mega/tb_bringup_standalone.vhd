-- tb_bringup_standalone: no-core bring-up top simulation.
-- Banner byte-exact, echo, heartbeat toggle, button LEDs.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_bringup_standalone is
end entity tb_bringup_standalone;

architecture sim of tb_bringup_standalone is
  constant BIT_CYCLES : natural := 10;  -- 50 MHz / 5 Mbaud
  signal clk : std_logic := '0';
  signal rst_n : std_logic := '0';
  signal uart_tx, uart_rx : std_logic := '1';
  signal led : std_logic_vector(7 downto 0);
  signal btn : std_logic_vector(1 downto 0) := "11";
begin
  clk <= not clk after 5 ns;

  dut : entity work.tang_bringup_standalone
    generic map (CLK_FREQ_HZ => 50_000_000, BAUD => 5_000_000,
                 HEARTBEAT_CYCLES => 200)
    port map (clk_in => clk, rst_n_in => rst_n,
              uart_tx => uart_tx, uart_rx => uart_rx,
              led_out => led, btn_in => btn);

  main : process
    variable b : std_logic_vector(7 downto 0);
    variable got : string(1 to 32) := (others => ' ');
    variable n : natural := 0;
    variable hb0 : std_logic;

    procedure wait_cycles(cnt : natural) is
    begin
      for i in 1 to cnt loop
        wait until rising_edge(clk);
      end loop;
    end procedure;

    procedure uart_recv(byte_out : out std_logic_vector(7 downto 0)) is
    begin
      wait until falling_edge(uart_tx) for 5 ms;
      assert uart_tx = '0'
        report "timeout waiting UART byte, got: " & got(1 to n)
        severity failure;
      wait_cycles(BIT_CYCLES + BIT_CYCLES / 2);
      for i in 0 to 7 loop
        byte_out(i) := uart_tx;
        wait_cycles(BIT_CYCLES);
      end loop;
      assert uart_tx = '1'
        report "UART stop bit not high" severity failure;
    end procedure;

    procedure uart_send(byte_in : std_logic_vector(7 downto 0)) is
    begin
      uart_rx <= '0';
      wait_cycles(BIT_CYCLES);
      for i in 0 to 7 loop
        uart_rx <= byte_in(i);
        wait_cycles(BIT_CYCLES);
      end loop;
      uart_rx <= '1';
      wait_cycles(BIT_CYCLES);
    end procedure;
  begin
    wait_cycles(20);
    rst_n <= '1';
    while n < 18 loop
      uart_recv(b);
      n := n + 1;
      got(n) := character'val(to_integer(unsigned(b)));
    end loop;
    assert got(1 to 18) = "F64 TANG BRINGUP" & CR & LF
      report "banner mismatch: [" & got(1 to 18) & "]"
      severity failure;

    -- Echo one byte.
    uart_send(x"51");  -- 'Q'
    uart_recv(b);
    assert b = x"51" report "echo mismatch" severity failure;

    -- Heartbeat toggles; button LEDs mirror pressed (low) btn.
    hb0 := led(0);
    wait_cycles(250);
    assert led(0) /= hb0 report "heartbeat stuck" severity failure;
    btn <= "10";
    wait_cycles(2);
    assert led(2 downto 1) = "01"
      report "button LED mismatch" severity failure;
    assert led(7 downto 3) = "00000"
      report "upper LEDs not dark" severity failure;

    report "TB_BRINGUP_STANDALONE PASS";
    finish;
  end process;
end architecture sim;
