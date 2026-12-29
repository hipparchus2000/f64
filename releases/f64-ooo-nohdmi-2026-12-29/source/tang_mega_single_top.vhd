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
-- Fit5 (27 Dec 2026) cache/crossbar narrowed: CACHE4, BTB8/TLB2/PHT64, RAM64KiB. Fit4 labelled reduced configuration: CACHE16, ROB8/IQ4/LSQ4, BTB16/TLB4/FQ2/PHT128,
-- FP/vector illegal, trace/perf off, lane-B multiplier off,
-- backend flush port omitted, byte-lane BSRAM backend, minimal
-- SoC buffers depth-1.  Integer ISA + OOO structure preserved;
-- full configuration remains the simulation default.
-- Fit3 (24 Dec 2026) also selects the minimal SoC
-- (INCLUDE_PERIPH=false: no SD/PS2/display/eth/audio state,
-- timer/GPIO/PLIC/boot-ROM/UART kept, SD absent-stub so boot
-- takes its no-image fallback) and BTB32/TLB8/FQ4/PHT256; see
-- docs/GOWIN-OOM.md.  This is a labelled reduced configuration,
-- not the full SoC.
--------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tang_mega_single_top is
  generic (
    CLK_FREQ_HZ      : natural := 3_125_000;  -- fit12-3mhz: 50MHz/16 divider, Jeff 28 Dec correction 3MHz
    BAUD             : natural := 115_200;
    RAM_BYTES        : natural := 65_536;
    INCLUDE_ACCEL    : boolean := false;
    -- Fit-trial OOO window (24 Dec 2026): the full 96/32/32
    -- single+SoC design synthesised to 226,506 DFF vs the
    -- 139,095 device limit. 16/8/8 keeps the same ISA and
    -- 2-wide OOO structure with a quarter of the ROB state;
    -- scale back up once PnR/Fmax exist. See docs/GOWIN-OOM.md.
    ROB_ENTRIES      : natural := 4; -- fit10
    IQ_ENTRIES       : natural := 2; -- fit10
    LSQ_ENTRIES      : natural := 2; -- fit10
    BTB_ENTRIES      : natural := 8;
    TLB_ENTRIES      : natural := 2;
    FQ_ENTRIES       : natural := 2;
    PHT_ENTRIES      : natural := 64;
    CACHE_SETS       : natural := 2; -- fit10
    CACHE_WAYS       : natural := 1; -- fit11 direct-mapped
    INCLUDE_FP_VEC   : boolean := false;
    TRACE_ENABLE     : boolean := false;
    PERF_COUNTERS    : boolean := false;
    LANE_B_MUL       : boolean := false;
    FETCH_PER_CYCLE  : natural := 1; -- fit6 single fetch
    VALUE_WIDTH      : natural := 64; -- fit7
    -- Fit9 labelled bring-up core: paging/PMP/atomics/predictor
    -- gated out, 1-wide issue/dispatch/commit (fetch already 1).
    INCLUDE_PAGING    : boolean := false;
    INCLUDE_PMP       : boolean := false;
    INCLUDE_ATOMICS   : boolean := false;
    INCLUDE_PREDICTOR : boolean := false;
    ISSUE_PER_CYCLE    : natural := 1;
    DISPATCH_PER_CYCLE : natural := 1;
    COMMIT_PER_CYCLE   : natural := 1;
    SERIAL_MUL         : boolean := true; -- fit10 serial mul
    INCLUDE_HDMI       : boolean := false; -- fit12: Jeff 28 Dec drop HDMI/PLL, USB serial only
    INCLUDE_FLUSH    : boolean := false;
    INCLUDE_PERIPH   : boolean := false;
    HEARTBEAT_CYCLES : natural := 1_562_500
  );
  port (
    clk_in   : in  std_logic;
    rst_n_in : in  std_logic;
    uart_tx  : out std_logic;
    uart_rx  : in  std_logic;
    led_out  : out std_logic_vector(7 downto 0);
    btn_in   : in  std_logic_vector(1 downto 0)
    -- fit12: no HDMI ports (dropped 28 Dec); UART is the console.
  );
end entity tang_mega_single_top;

architecture rtl of tang_mega_single_top is
  -- fit12-3mhz clock divider: 50 MHz / 16 = 3.125 MHz clk_sys.
  -- UART divisor CLK_FREQ_HZ/BAUD = 3125000/115200 = 27 (115740 baud).
  signal div_cnt_r : natural range 0 to 15 := 0;
  signal clk_div_r : std_logic := '0';
  signal ps2_kbd_clk_s, ps2_kbd_data_s     : std_logic := 'Z';
  signal ps2_mouse_clk_s, ps2_mouse_data_s : std_logic := 'Z';
  signal hdmi_scl_s, hdmi_sda_s, eth_mdio_s : std_logic := 'Z';
  signal hdmi_clk_p_s, hdmi_clk_n_s : std_logic;
  signal hdmi_data_p_s, hdmi_data_n_s : std_logic_vector(2 downto 0);
  signal ddr_dq_s    : std_logic_vector(15 downto 0) := (others => 'Z');
  signal ddr_dqs_p_s : std_logic_vector(1 downto 0)  := (others => 'Z');
  signal ddr_dqs_n_s : std_logic_vector(1 downto 0)  := (others => 'Z');
begin
  div_proc : process (clk_in)
  begin
    if rising_edge(clk_in) then
      if div_cnt_r = 15 then div_cnt_r <= 0; else div_cnt_r <= div_cnt_r + 1; end if;
      if div_cnt_r < 8 then clk_div_r <= '1'; else clk_div_r <= '0'; end if;
    end if;
  end process;
  top : entity work.tang_mega_top
    generic map (CLK_FREQ_HZ => CLK_FREQ_HZ, BAUD => BAUD,
                 INCLUDE_CORE => true, INCLUDE_SOC => true,
                 RAM_BYTES => RAM_BYTES,
                 INCLUDE_ACCEL => INCLUDE_ACCEL,
                 ROB_ENTRIES => ROB_ENTRIES,
                 IQ_ENTRIES => IQ_ENTRIES,
                 LSQ_ENTRIES => LSQ_ENTRIES,
                 BTB_ENTRIES => BTB_ENTRIES,
                 TLB_ENTRIES => TLB_ENTRIES,
                 FQ_ENTRIES => FQ_ENTRIES,
                 PHT_ENTRIES => PHT_ENTRIES,
                 CACHE_SETS => CACHE_SETS,
                 CACHE_WAYS => CACHE_WAYS,
                 INCLUDE_FP_VEC => INCLUDE_FP_VEC,
                 TRACE_ENABLE => TRACE_ENABLE,
                 PERF_COUNTERS => PERF_COUNTERS,
                 LANE_B_MUL => LANE_B_MUL,
                 FETCH_PER_CYCLE => FETCH_PER_CYCLE,
                 VALUE_WIDTH => VALUE_WIDTH,
                 INCLUDE_PAGING => INCLUDE_PAGING,
                 INCLUDE_PMP => INCLUDE_PMP,
                 INCLUDE_ATOMICS => INCLUDE_ATOMICS,
                 INCLUDE_PREDICTOR => INCLUDE_PREDICTOR,
                 ISSUE_PER_CYCLE => ISSUE_PER_CYCLE,
                 DISPATCH_PER_CYCLE => DISPATCH_PER_CYCLE,
                 COMMIT_PER_CYCLE => COMMIT_PER_CYCLE,
                 SERIAL_MUL => SERIAL_MUL,
                 INCLUDE_HDMI => INCLUDE_HDMI,
                 INCLUDE_FLUSH => INCLUDE_FLUSH,
                 INCLUDE_PERIPH => INCLUDE_PERIPH,
                 HEARTBEAT_CYCLES => HEARTBEAT_CYCLES)
    port map (
      clk_in => clk_div_r, rst_n_in => rst_n_in,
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
      hdmi_tmds_clk_p => hdmi_clk_p_s,
      hdmi_tmds_clk_n => hdmi_clk_n_s,
      hdmi_tmds_data_p => hdmi_data_p_s,
      hdmi_tmds_data_n => hdmi_data_n_s,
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
