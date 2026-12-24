-- Split out of tang_mega_top.vhd 24 Dec 2026 (Gowin OOM slice,
-- docs/GOWIN-OOM.md): one wrapper per file so a Gowin project
-- only compiles the top it is building -- Gowin compiles every
-- added file, and the multi wrapper drags in the quad top.

--------------------------------------------------------------------
-- tang_mega_single_top: single-OOO board-day top.  Minimal pin
-- set (clock/reset/UART/LED/buttons/switches/SD SPI); HDMI,
-- Ethernet, DDR and audio stubs stay internal until pinout and
-- controllers are verified, so PnR cannot auto-assign an
-- unverified pin.  INCLUDE_ACCEL=false is the first fit trial;
-- true adds inference/blitter behind the same DMA channel.
--------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tang_mega_single_top is
  generic (
    CLK_FREQ_HZ      : natural := 50_000_000;  -- V22 proved
    BAUD             : natural := 115_200;
    RAM_BYTES        : natural := 262_144;
    INCLUDE_ACCEL    : boolean := false;
    HEARTBEAT_CYCLES : natural := 25_000_000
  );
  port (
    clk_in   : in  std_logic;
    rst_n_in : in  std_logic;
    uart_tx  : out std_logic;
    uart_rx  : in  std_logic;
    led_out  : out std_logic_vector(7 downto 0);
    btn_in   : in  std_logic_vector(1 downto 0)
  );
end entity tang_mega_single_top;

architecture rtl of tang_mega_single_top is
  signal ps2_kbd_clk_s, ps2_kbd_data_s     : std_logic := 'Z';
  signal ps2_mouse_clk_s, ps2_mouse_data_s : std_logic := 'Z';
  signal hdmi_scl_s, hdmi_sda_s, eth_mdio_s : std_logic := 'Z';
  signal ddr_dq_s    : std_logic_vector(15 downto 0) := (others => 'Z');
  signal ddr_dqs_p_s : std_logic_vector(1 downto 0)  := (others => 'Z');
  signal ddr_dqs_n_s : std_logic_vector(1 downto 0)  := (others => 'Z');
begin
  top : entity work.tang_mega_top
    generic map (CLK_FREQ_HZ => CLK_FREQ_HZ, BAUD => BAUD,
                 INCLUDE_CORE => true, INCLUDE_SOC => true,
                 RAM_BYTES => RAM_BYTES,
                 INCLUDE_ACCEL => INCLUDE_ACCEL,
                 HEARTBEAT_CYCLES => HEARTBEAT_CYCLES)
    port map (
      clk_in => clk_in, rst_n_in => rst_n_in,
      uart_tx => uart_tx, uart_rx => uart_rx,
      led_out => led_out, btn_in => "00" & btn_in,
      sw_in => (others => '0'),
      ext_gpio_in => (others => '0'),
      ext_gpio_out => open, ext_gpio_oe => open,
      sd_cs_n => open, sd_sck => open,
      sd_mosi => open, sd_miso => '1',
      sd_cd_n => '1',
      ps2_kbd_clk => ps2_kbd_clk_s, ps2_kbd_data => ps2_kbd_data_s,
      ps2_mouse_clk => ps2_mouse_clk_s,
      ps2_mouse_data => ps2_mouse_data_s,
      hdmi_tmds_clk_p => open, hdmi_tmds_clk_n => open,
      hdmi_tmds_data_p => open, hdmi_tmds_data_n => open,
      hdmi_scl => hdmi_scl_s, hdmi_sda => hdmi_sda_s,
      hdmi_hpd => '0',
      eth_ref_clk_in => '0', eth_rxd => (others => '0'),
      eth_crs_dv => '0', eth_txd => open, eth_tx_en => open,
      eth_mdc => open, eth_mdio => eth_mdio_s,
      eth_rst_n => open, eth_int_n => '1',
      aud_bclk => open, aud_lrck => open, aud_sdata => open,
      ddr_ck_p => open, ddr_ck_n => open, ddr_cke => open,
      ddr_cs_n => open, ddr_ras_n => open, ddr_cas_n => open,
      ddr_we_n => open, ddr_addr => open, ddr_ba => open,
      ddr_dm => open, ddr_dq => ddr_dq_s,
      ddr_dqs_p => ddr_dqs_p_s, ddr_dqs_n => ddr_dqs_n_s,
      dbg_halted => open);
end architecture rtl;
