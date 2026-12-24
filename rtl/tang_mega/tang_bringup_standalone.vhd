-- tang_bringup_standalone: no-core Tang Mega 138K bring-up top.
--
-- Fallback pack for the Gowin OOM on f64_core (24 Dec 2026,
-- docs/GOWIN-OOM.md): this file plus tang_uart.vhd is the WHOLE
-- design.  Unlike tang_mega_bringup_top (which lives in
-- tang_mega_top.vhd and therefore drags f64_core/f64_soc/quad
-- into the Gowin project file list, where Gowin compiles every
-- added file), nothing here references the core, SoC or quad,
-- so synthesis cannot OOM on them.  Behaviour matches the
-- bring-up configuration of tang_mega_top: reset synchroniser
-- + hold, LED[0] heartbeat (~1 Hz at HEARTBEAT_CYCLES = clk/2),
-- UART banner "F64 TANG BRINGUP" once after reset, then RX->TX
-- echo.  LED[1]/LED[2] mirror the two buttons (active-low in,
-- lit when pressed) so KEY.1/S2 pins can be checked too;
-- LED[7:3] dark.  Same port names as tang_mega_bringup_top /
-- tang_mega_single_top, so gowin/tang_mega_minimal.cst/.sdc
-- apply unchanged.
--
-- Build: rtl/tang_mega/gowin/build_bringup.tcl
-- Sim:   rtl/tang_mega/tb_bringup_standalone.vhd

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tang_bringup_standalone is
  generic (
    CLK_FREQ_HZ      : natural := 50_000_000;  -- V22 proved
    BAUD             : natural := 115_200;
    HEARTBEAT_CYCLES : natural := 25_000_000;
    RST_CYCLES       : natural := 16
  );
  port (
    clk_in   : in  std_logic;
    rst_n_in : in  std_logic;   -- active-low button (AA13)
    uart_tx  : out std_logic;
    uart_rx  : in  std_logic;
    led_out  : out std_logic_vector(7 downto 0);
    btn_in   : in  std_logic_vector(1 downto 0)  -- active-low
  );
end entity tang_bringup_standalone;

architecture rtl of tang_bringup_standalone is
  signal rst_sys    : std_logic := '1';
  signal rst_sync_r : std_logic_vector(1 downto 0) := (others => '0');
  signal rst_cnt_r  : natural range 0 to RST_CYCLES := 0;

  signal heartbeat_r : std_logic := '0';
  signal hb_cnt_r    : natural range 0 to HEARTBEAT_CYCLES := 0;

  signal uart_wr_en    : std_logic;
  signal uart_wr_data  : std_logic_vector(7 downto 0);
  signal uart_tx_ready : std_logic;
  signal uart_rd_en    : std_logic;
  signal uart_rd_data  : std_logic_vector(7 downto 0);
  signal uart_rx_ready : std_logic;

  constant BANNER : string := "F64 TANG BRINGUP" & CR & LF;
  signal banner_idx_r : natural range 0 to BANNER'length := 0;
  signal banner_wr : std_logic;
  signal echo_wr   : std_logic;
begin

  reset_proc : process (clk_in)
  begin
    if rising_edge(clk_in) then
      rst_sync_r <= rst_sync_r(0) & rst_n_in;
      if rst_sync_r(1) = '0' then
        rst_cnt_r <= 0;
        rst_sys   <= '1';
      elsif rst_cnt_r < RST_CYCLES then
        rst_cnt_r <= rst_cnt_r + 1;
        rst_sys   <= '1';
      else
        rst_sys <= '0';
      end if;
    end if;
  end process;

  heartbeat_proc : process (clk_in)
  begin
    if rising_edge(clk_in) then
      if rst_sys = '1' then
        hb_cnt_r    <= 0;
        heartbeat_r <= '0';
      elsif hb_cnt_r >= HEARTBEAT_CYCLES - 1 then
        hb_cnt_r    <= 0;
        heartbeat_r <= not heartbeat_r;
      else
        hb_cnt_r <= hb_cnt_r + 1;
      end if;
    end if;
  end process;

  led_out(0)          <= heartbeat_r;
  led_out(2 downto 1) <= not btn_in;  -- lit while pressed
  led_out(7 downto 3) <= (others => '0');

  uart : entity work.tang_uart
    generic map (CLKS_PER_BIT => CLK_FREQ_HZ / BAUD)
    port map (clk => clk_in, rst => rst_sys,
              wr_en => uart_wr_en, wr_data => uart_wr_data,
              tx_ready => uart_tx_ready,
              rd_en => uart_rd_en, rd_data => uart_rd_data,
              rx_ready => uart_rx_ready,
              uart_tx => uart_tx, uart_rx => uart_rx);

  -- Banner once after reset, then echo.  Exactly one writer at
  -- a time by construction (banner finishes before echo starts).
  banner_wr <= '1' when rst_sys = '0'
               and banner_idx_r < BANNER'length
               and uart_tx_ready = '1' else '0';
  echo_wr <= '1' when rst_sys = '0'
             and banner_idx_r >= BANNER'length
             and uart_rx_ready = '1'
             and uart_tx_ready = '1' else '0';

  uart_wr_en <= banner_wr or echo_wr;
  uart_wr_data <= uart_rd_data when echo_wr = '1'
                  else std_logic_vector(to_unsigned(
                         character'pos(BANNER(banner_idx_r + 1)), 8))
                       when banner_idx_r < BANNER'length
                  else (others => '0');
  uart_rd_en <= echo_wr;

  banner_proc : process (clk_in)
  begin
    if rising_edge(clk_in) then
      if rst_sys = '1' then
        banner_idx_r <= 0;
      elsif banner_wr = '1' then
        banner_idx_r <= banner_idx_r + 1;
      end if;
    end if;
  end process;

end architecture rtl;
