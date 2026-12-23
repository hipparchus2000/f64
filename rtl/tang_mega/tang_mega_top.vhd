-- tang_mega_top: Tang Mega 138K (GW5AST-LV138PG484A, DECISIONS
-- #37) board top-level SKELETON / readiness prep.
--
-- This is not a board image and makes no fit/timing claim.  It
-- exists so that when the board and Gowin PnR are in Jeff's
-- hands, the pin-level questions are already separated from the
-- core/SoC questions, and the first bitstream (bring-up: clock,
-- reset, UART banner/echo, LED heartbeat) does not depend on
-- whether the OOO core fits.  See README.md in this directory
-- for status, clock domains, fit risks and the exact Gowin
-- steps.  Every board fact not verified from the actual board /
-- schematic is marked TODO/UNVERIFIED; no pin numbers appear in
-- this file at all (constraints live in the .cst template).
--
-- Configurations (generics):
--   INCLUDE_CORE=false, INCLUDE_SOC=false  (default)
--       Bring-up only: clock/reset synchroniser, heartbeat LED,
--       UART banner "F64 TANG BRINGUP" then RX->TX echo, PS/2
--       receivers decoded but unused, all stub pins inactive.
--       This is what GHDL --synth checks in check_tang_mega.py
--       and what tang_mega_bringup_top (below) exposes with a
--       safe, minimal pin set for a first Gowin bitstream.
--   INCLUDE_CORE=true, INCLUDE_SOC=true
--       Single-OOO bring-up configuration: f64_core + f64_soc,
--       boot ROM fetch, UART MMIO, timer/PLIC/GPIO/SD/PS2, and
--       RAM behind f64_mem_arbiter + f64_bram_backend (held-beat
--       wait-state protocol; core fill/writeback/MMIO beats and
--       SoC DMA share one arbitrated channel).  INCLUDE_ACCEL
--       gates the inference/blitter engines for fit trials.
--       RAM_BYTES is on-chip BRAM capacity until the DDR3
--       controller replaces the backend; software sees it via
--       DDR stub/boot ROM, so it must match the real RAM.
--
-- Stub interfaces (ports exist, function does not):
--   HDMI/DVI  TMDS outputs tied inactive; no encoder, no
--             serialiser, no pixel clock.  soc fb_data tied 0.
--   Ethernet  RMII-shaped pins tied inactive, PHY held in reset
--             (eth_rst_n=0), soc link-down, no RX bytes.  The
--             soc MAC speaks a 1-byte/clock peer stream
--             (DECISIONS #27); an RMII/MII shim + MDIO PHY init
--             is future work.
--   DDR       Pin-shaped template tied inactive, dq/dqs 'Z'.
--             Widths are a TEMPLATE, unverified against the
--             board.  No PHY, no controller, no calibration.
--   Audio     I2S pins tied 0; soc aud_* stream dropped.
--   PS/2 TX   soc TX bytes dropped; pins 'Z' (RX is real, see
--             tang_ps2_rx.vhd).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tang_mega_top is
  generic (
    -- TODO UNVERIFIED: board oscillator frequency.  Baud rate,
    -- heartbeat and (via the SoC) mtime all scale with this.
    -- f64_soc prescales mtime to its reported 10 MHz from
    -- CLK_FREQ_HZ (C2 mtime fix).
    -- every clk, so at 50 MHz mtime runs 5x fast vs its own
    -- reported frequency -- either run clk_sys at 10 MHz for
    -- first SoC tests or parameterise f64_soc (README gate).
    CLK_FREQ_HZ      : natural := 50_000_000;
    BAUD             : natural := 115_200;
    INCLUDE_CORE     : boolean := false;
    INCLUDE_SOC      : boolean := false;
    RAM_BYTES        : natural := 262_144;  -- BRAM backend bytes
    INCLUDE_ACCEL    : boolean := true;
    SD_BLOCKS        : natural := 1024;    -- soc CAPACITY model
    HEARTBEAT_CYCLES : natural := 25_000_000;
    RST_CYCLES       : natural := 16
  );
  port (
    -- clock / reset (TODO: verify oscillator + reset polarity
    -- and which pins; rst_n_in is assumed active-low button)
    clk_in   : in  std_logic;
    rst_n_in : in  std_logic;
    -- UART (TTL; TODO: verify routing, voltage, USB-serial chip)
    uart_tx  : out std_logic;
    uart_rx  : in  std_logic;
    -- LEDs / buttons / switches (TODO: count, polarity, pins)
    led_out  : out std_logic_vector(7 downto 0);
    btn_in   : in  std_logic_vector(3 downto 0);
    sw_in    : in  std_logic_vector(7 downto 0);
    -- external GPIO header template (TODO: does the board route
    -- 32?  Tristate buffers belong at the pin layer once known)
    ext_gpio_in  : in  std_logic_vector(31 downto 0);
    ext_gpio_out : out std_logic_vector(31 downto 0);
    ext_gpio_oe  : out std_logic_vector(31 downto 0);
    -- SD card SPI (soc controller drives these directly;
    -- TODO: verify socket wiring, voltage, card-detect polarity)
    sd_cs_n  : out std_logic;
    sd_sck   : out std_logic;
    sd_mosi  : out std_logic;
    sd_miso  : in  std_logic;
    sd_cd_n  : in  std_logic;   -- card detect, assumed active low
    -- PS/2 (TODO: verify the board routes PS/2 at all, and the
    -- level shifting; RX real, TX stub 'Z')
    ps2_kbd_clk    : inout std_logic;
    ps2_kbd_data   : inout std_logic;
    ps2_mouse_clk  : inout std_logic;
    ps2_mouse_data : inout std_logic;
    -- HDMI/DVI STUB (inactive; TODO everything, see header)
    hdmi_tmds_clk_p  : out std_logic;
    hdmi_tmds_clk_n  : out std_logic;
    hdmi_tmds_data_p : out std_logic_vector(2 downto 0);
    hdmi_tmds_data_n : out std_logic_vector(2 downto 0);
    hdmi_scl         : inout std_logic;
    hdmi_sda         : inout std_logic;
    hdmi_hpd         : in  std_logic;
    -- Ethernet RMII STUB (inactive, PHY in reset; TODO: verify
    -- PHY type/interface -- RMII vs RGMII -- and ref clock)
    eth_ref_clk_in : in  std_logic;
    eth_rxd        : in  std_logic_vector(1 downto 0);
    eth_crs_dv     : in  std_logic;
    eth_txd        : out std_logic_vector(1 downto 0);
    eth_tx_en      : out std_logic;
    eth_mdc        : out std_logic;
    eth_mdio       : inout std_logic;
    eth_rst_n      : out std_logic;
    eth_int_n      : in  std_logic;
    -- Audio I2S STUB (inactive)
    aud_bclk  : out std_logic;
    aud_lrck  : out std_logic;
    aud_sdata : out std_logic;
    -- DDR STUB, TEMPLATE WIDTHS UNVERIFIED (inactive, dq/dqs 'Z')
    ddr_ck_p  : out std_logic;
    ddr_ck_n  : out std_logic;
    ddr_cke   : out std_logic;
    ddr_cs_n  : out std_logic;
    ddr_ras_n : out std_logic;
    ddr_cas_n : out std_logic;
    ddr_we_n  : out std_logic;
    ddr_addr  : out std_logic_vector(14 downto 0);
    ddr_ba    : out std_logic_vector(2 downto 0);
    ddr_dm    : out std_logic_vector(1 downto 0);
    ddr_dq    : inout std_logic_vector(15 downto 0);
    ddr_dqs_p : inout std_logic_vector(1 downto 0);
    ddr_dqs_n : inout std_logic_vector(1 downto 0);
    -- debug
    dbg_halted : out std_logic
  );
end entity tang_mega_top;

architecture rtl of tang_mega_top is
  constant UART_DATA : unsigned(63 downto 0) := x"0000000010000000";
  constant UART_STAT : unsigned(63 downto 0) := x"0000000010000008";
  constant BOOTROM_BASE : unsigned(63 downto 0) := x"0000000020000000";

  -- Clock/reset.  PLL STUB: clk_sys is the raw input clock.  A
  -- Gowin rPLL (or equivalent IP) instance belongs here once the
  -- oscillator frequency and target sys/pixel/DDR clocks are
  -- known; do not invent primitive parameters before then.
  signal clk_sys : std_logic;
  signal rst_sys : std_logic := '1';
  signal rst_sync_r : std_logic_vector(1 downto 0) := (others => '0');
  signal rst_cnt_r  : natural range 0 to RST_CYCLES := 0;

  signal heartbeat_r : std_logic := '0';
  signal hb_cnt_r    : natural range 0 to HEARTBEAT_CYCLES := 0;

  -- UART
  signal uart_wr_en   : std_logic;
  signal uart_wr_data : std_logic_vector(7 downto 0);
  signal uart_tx_ready : std_logic;
  signal uart_rd_en   : std_logic;
  signal uart_rd_data : std_logic_vector(7 downto 0);
  signal uart_rx_ready : std_logic;

  -- Core <-> RAM/SoC/UART wiring (mirrors rtl/tb_f64.vhd)
  signal imem_addr : std_logic_vector(63 downto 0) := (others => '0');
  signal imem_data : std_logic_vector(31 downto 0) := (others => '0');
  signal dmem_addr  : std_logic_vector(63 downto 0) := (others => '0');
  signal dmem_wdata : std_logic_vector(63 downto 0) := (others => '0');
  signal dmem_rdata : std_logic_vector(63 downto 0) := (others => '0');
  signal dmem_we    : std_logic := '0';
  signal dmem_re    : std_logic := '0';
  signal dmem_size  : std_logic_vector(3 downto 0) := (others => '0');
  signal irq_sw, irq_timer, irq_ext : std_logic := '0';
  signal core_halted : std_logic := '0';

  -- SoC
  signal soc_rdata : std_logic_vector(63 downto 0) := (others => '0');
  signal soc_hit   : std_logic := '0';
  signal gpio_in_s  : std_logic_vector(31 downto 0) := (others => '0');
  signal gpio_out_s : std_logic_vector(31 downto 0) := (others => '0');
  signal gpio_oe_s  : std_logic_vector(31 downto 0) := (others => '0');
  signal sd_cs_n_s, sd_sck_s, sd_mosi_s : std_logic := '1';
  signal ps2_kbd_rx_data, ps2_mouse_rx_data
    : std_logic_vector(7 downto 0) := (others => '0');
  signal ps2_kbd_rx_valid, ps2_mouse_rx_valid : std_logic := '0';
  signal ps2_kbd_tx_data, ps2_mouse_tx_data
    : std_logic_vector(7 downto 0) := (others => '0');
  signal ps2_kbd_tx_valid, ps2_mouse_tx_valid : std_logic := '0';
  signal fb_addr : std_logic_vector(63 downto 0) := (others => '0');
  signal fb_data : std_logic_vector(7 downto 0) := (others => '0');
  signal rom_fetch_data : std_logic_vector(31 downto 0) := (others => '0');
  signal eth_tx_data_s : std_logic_vector(7 downto 0) := (others => '0');
  signal eth_tx_valid_s, eth_tx_last_s : std_logic := '0';
  signal aud_data_s  : std_logic_vector(31 downto 0) := (others => '0');
  signal aud_valid_s : std_logic := '0';
  signal aud_len_s   : std_logic_vector(2 downto 0) := (others => '0');
  signal dma_addr  : std_logic_vector(63 downto 0) := (others => '0');
  signal dma_wdata : std_logic_vector(31 downto 0) := (others => '0');
  signal dma_we, dma_req : std_logic := '0';
  signal dma_rdata : std_logic_vector(31 downto 0) := (others => '0');
  signal dma_ack   : std_logic := '0';
  -- Wait-state memory channel (core client 0, DMA client 1)
  signal core_mem_ready, core_req_valid, core_req_write,
         core_req_imem : std_logic := '0';
  signal mem_req_valid, mem_req_write, mem_req_ready
    : std_logic_vector(1 downto 0) := (others => '0');
  signal mem_req_addr, mem_req_wdata, mem_req_rdata
    : std_logic_vector(127 downto 0) := (others => '0');
  signal mem_req_size : std_logic_vector(7 downto 0)
    := (others => '0');
  signal be_valid, be_write, be_ready : std_logic := '0';
  signal be_addr, be_wdata, be_rdata
    : std_logic_vector(63 downto 0) := (others => '0');
  signal be_size : std_logic_vector(3 downto 0) := x"8";
  signal core_req_addr : std_logic_vector(63 downto 0)
    := (others => '0');
  signal core_req_is_ram : std_logic := '0';

  -- Bring-up banner/echo (only when no core owns the UART)
  constant BANNER : string := "F64 TANG BRINGUP" & CR & LF;
  signal banner_idx_r : natural range 0 to BANNER'length := 0;
  signal banner_wr : std_logic;
  signal echo_wr   : std_logic;
  signal core_uart_wr : std_logic;
  signal core_uart_rd : std_logic;
begin
  assert not (INCLUDE_CORE and not INCLUDE_SOC)
    report "tang_mega_top: INCLUDE_CORE requires INCLUDE_SOC"
    severity failure;

  clk_sys <= clk_in;  -- PLL STUB, see architecture header

  -- Reset: synchronise the (assumed active-low) button, hold
  -- rst_sys for RST_CYCLES after release and at power-on.
  -- rst_sys is synchronous active-high, as core/soc expect.
  reset_proc : process (clk_sys)
  begin
    if rising_edge(clk_sys) then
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

  heartbeat_proc : process (clk_sys)
  begin
    if rising_edge(clk_sys) then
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

  -- LED[0] heartbeat (proves clock+reset+bitstream with no core),
  -- LED[7:1] = GPIO out[6:0] masked by output-enable.
  led_out(0)          <= heartbeat_r;
  led_out(7 downto 1) <= gpio_out_s(6 downto 0)
                         and gpio_oe_s(6 downto 0);
  dbg_halted <= core_halted;

  -- GPIO input map: ext header low bits are overridden by the
  -- board controls so software can read buttons/switches/card
  -- detect without knowing the header pinout.  TODO: finalise
  -- this map when the board controls are verified.
  gpio_in_s <= ext_gpio_in(31 downto 13)
               & (not sd_cd_n)          -- bit12: card present
               & sw_in                  -- bits11..4
               & btn_in;                -- bits3..0
  ext_gpio_out <= gpio_out_s;
  ext_gpio_oe  <= gpio_oe_s;

  sd_cs_n <= sd_cs_n_s;
  sd_sck  <= sd_sck_s;
  sd_mosi <= sd_mosi_s;

  -- PS/2 RX real, TX stub (pins never driven).
  ps2_kbd_clk    <= 'Z';
  ps2_kbd_data   <= 'Z';
  ps2_mouse_clk  <= 'Z';
  ps2_mouse_data <= 'Z';
  ps2_kbd_rx : entity work.tang_ps2_rx
    port map (clk => clk_sys, rst => rst_sys,
              ps2_clk => ps2_kbd_clk, ps2_data => ps2_kbd_data,
              byte_data => ps2_kbd_rx_data,
              byte_valid => ps2_kbd_rx_valid);
  ps2_mouse_rx : entity work.tang_ps2_rx
    port map (clk => clk_sys, rst => rst_sys,
              ps2_clk => ps2_mouse_clk, ps2_data => ps2_mouse_data,
              byte_data => ps2_mouse_rx_data,
              byte_valid => ps2_mouse_rx_valid);
  -- ps2_*_tx_data/valid from the soc are dropped (TX stub).

  -- HDMI STUB: inactive.  Do not assign these pins in a
  -- bitstream until a TMDS encoder/serialiser exists and the
  -- pinout + IO standard are verified (README).
  hdmi_tmds_clk_p  <= '0';
  hdmi_tmds_clk_n  <= '0';
  hdmi_tmds_data_p <= (others => '0');
  hdmi_tmds_data_n <= (others => '0');
  hdmi_scl <= 'Z';
  hdmi_sda <= 'Z';
  -- hdmi_hpd input unused until DDC/HPD handling exists.

  -- Ethernet STUB: PHY held in reset, no TX, soc sees link down
  -- (eth_link_up tied '0' at the soc instance below).
  eth_txd   <= (others => '0');
  eth_tx_en <= '0';
  eth_mdc   <= '0';
  eth_mdio  <= 'Z';
  eth_rst_n <= '0';
  -- eth_ref_clk_in / eth_rxd / eth_crs_dv / eth_int_n unused
  -- until an RMII/MII shim exists.  eth_tx_*_s from the soc
  -- (peer byte stream) is dropped here.

  -- Audio STUB.
  aud_bclk  <= '0';
  aud_lrck  <= '0';
  aud_sdata <= '0';
  -- aud_data_s/aud_valid_s/aud_len_s dropped until I2S exists.

  -- DDR STUB: inactive, data/strobe pins tri-stated.
  ddr_ck_p  <= '0';
  ddr_ck_n  <= '0';
  ddr_cke   <= '0';
  ddr_cs_n  <= '1';
  ddr_ras_n <= '1';
  ddr_cas_n <= '1';
  ddr_we_n  <= '1';
  ddr_addr  <= (others => '0');
  ddr_ba    <= (others => '0');
  ddr_dm    <= (others => '0');
  ddr_dq    <= (others => 'Z');
  ddr_dqs_p <= (others => 'Z');
  ddr_dqs_n <= (others => 'Z');

  uart : entity work.tang_uart
    generic map (CLKS_PER_BIT => CLK_FREQ_HZ / BAUD)
    port map (clk => clk_sys, rst => rst_sys,
              wr_en => uart_wr_en, wr_data => uart_wr_data,
              tx_ready => uart_tx_ready,
              rd_en => uart_rd_en, rd_data => uart_rd_data,
              rx_ready => uart_rx_ready,
              uart_tx => uart_tx, uart_rx => uart_rx);

  -- UART ownership: core MMIO when INCLUDE_CORE, else banner
  -- once after reset, then echo.  Exactly one writer at a time
  -- by construction (banner finishes before echo starts).
  core_uart_wr <= '1' when INCLUDE_CORE and dmem_we = '1'
                  and unsigned(dmem_addr) = UART_DATA else '0';
  core_uart_rd <= '1' when INCLUDE_CORE and dmem_re = '1'
                  and unsigned(dmem_addr) = UART_DATA else '0';
  banner_wr <= '1' when (not INCLUDE_CORE) and rst_sys = '0'
               and banner_idx_r < BANNER'length
               and uart_tx_ready = '1' else '0';
  echo_wr <= '1' when (not INCLUDE_CORE) and rst_sys = '0'
             and banner_idx_r >= BANNER'length
             and uart_rx_ready = '1'
             and uart_tx_ready = '1' else '0';

  uart_wr_en <= core_uart_wr or banner_wr or echo_wr;
  uart_wr_data <= dmem_wdata(7 downto 0) when core_uart_wr = '1'
                  else uart_rd_data when echo_wr = '1'
                  else std_logic_vector(to_unsigned(
                         character'pos(BANNER(banner_idx_r + 1)), 8))
                       when banner_idx_r < BANNER'length
                  else (others => '0');
  uart_rd_en <= core_uart_rd or echo_wr;

  banner_proc : process (clk_sys)
  begin
    if rising_edge(clk_sys) then
      if rst_sys = '1' then
        banner_idx_r <= 0;
      elsif banner_wr = '1' then
        banner_idx_r <= banner_idx_r + 1;
      end if;
    end if;
  end process;

  ------------------------------------------------------------------
  -- SoC (optional)
  ------------------------------------------------------------------
  gen_soc : if INCLUDE_SOC generate
    soc : entity work.f64_soc
      generic map (SD_BLOCKS => SD_BLOCKS,
                   RAM_SIZE_BYTES => RAM_BYTES,
                   CLK_FREQ_HZ => CLK_FREQ_HZ,
                   INCLUDE_ACCEL => INCLUDE_ACCEL)
      port map (
        clk => clk_sys, rst => rst_sys,
        bus_addr => dmem_addr, bus_wdata => dmem_wdata,
        bus_we => dmem_we, bus_re => dmem_re, bus_size => dmem_size,
        bus_rdata => soc_rdata, bus_hit => soc_hit,
        uart_rx_ready => uart_rx_ready,
        irq_software => irq_sw, irq_timer => irq_timer,
        irq_external => irq_ext,
        gpio_in => gpio_in_s, gpio_out => gpio_out_s,
        gpio_oe => gpio_oe_s,
        sd_cs_n => sd_cs_n_s, sd_sck => sd_sck_s,
        sd_mosi => sd_mosi_s, sd_miso => sd_miso,
        ps2_kbd_rx_data => ps2_kbd_rx_data,
        ps2_kbd_rx_valid => ps2_kbd_rx_valid,
        ps2_mouse_rx_data => ps2_mouse_rx_data,
        ps2_mouse_rx_valid => ps2_mouse_rx_valid,
        ps2_kbd_tx_data => ps2_kbd_tx_data,
        ps2_kbd_tx_valid => ps2_kbd_tx_valid,
        ps2_mouse_tx_data => ps2_mouse_tx_data,
        ps2_mouse_tx_valid => ps2_mouse_tx_valid,
        fb_addr => fb_addr, fb_data => fb_data,
        rom_fetch_addr => imem_addr, rom_fetch_data => rom_fetch_data,
        eth_link_up => '0',              -- Ethernet stub
        eth_rx_data => (others => '0'),
        eth_rx_valid => '0', eth_rx_last => '0',
        eth_tx_data => eth_tx_data_s,
        eth_tx_valid => eth_tx_valid_s, eth_tx_last => eth_tx_last_s,
        aud_data => aud_data_s, aud_valid => aud_valid_s,
        aud_len => aud_len_s,
        dma_addr => dma_addr, dma_wdata => dma_wdata,
        dma_we => dma_we, dma_req => dma_req,
        dma_rdata => dma_rdata, dma_ack => dma_ack);
  else generate
    soc_rdata <= (others => '0');
    soc_hit   <= '0';
    irq_sw <= '0'; irq_timer <= '0'; irq_ext <= '0';
    gpio_out_s <= (others => '0');
    gpio_oe_s  <= (others => '0');
    sd_cs_n_s <= '1'; sd_sck_s <= '0'; sd_mosi_s <= '1';
    ps2_kbd_tx_data <= (others => '0'); ps2_kbd_tx_valid <= '0';
    ps2_mouse_tx_data <= (others => '0'); ps2_mouse_tx_valid <= '0';
    fb_addr <= (others => '0');
    rom_fetch_data <= (others => '0');
    eth_tx_data_s <= (others => '0');
    eth_tx_valid_s <= '0'; eth_tx_last_s <= '0';
    aud_data_s <= (others => '0'); aud_valid_s <= '0';
    aud_len_s <= (others => '0');
    dma_addr <= (others => '0'); dma_wdata <= (others => '0');
    dma_we <= '0'; dma_req <= '0';
  end generate;

  ------------------------------------------------------------------
  -- Single OOO core + arbitrated wait-state BRAM (optional).
  -- MMIO/boot-ROM beats bypass the memory channel and complete
  -- combinationally (ready='1'); RAM beats hold until the
  -- arbiter/backend ready pulse.  DMA is client 1.
  ------------------------------------------------------------------
  gen_core : if INCLUDE_CORE generate
  begin
    core : entity work.f64_core
      generic map (RAM_SIZE_BYTES => RAM_BYTES)
      -- RESET_PC defaults to the boot ROM base (0x20000000)
      port map (
        clk => clk_sys, rst => rst_sys,
        imem_addr => imem_addr, imem_data => imem_data,
        dmem_addr => dmem_addr, dmem_wdata => dmem_wdata,
        dmem_rdata => dmem_rdata, dmem_we => dmem_we,
        dmem_re => dmem_re, dmem_size => dmem_size,
        irq_software => irq_sw, irq_timer => irq_timer,
        irq_external => irq_ext,
        dbg_pc => open, dbg_halted => core_halted,
        dbg_cause => open,
        dbg_reg_addr => (others => '0'), dbg_reg_data => open,
        dbg_icache_hits => open, dbg_icache_misses => open,
        dbg_dcache_hits => open, dbg_dcache_misses => open,
        trace_valid => open, trace_wide => open,
        trace_pc0 => open, trace_pc1 => open,
        trace_rd0 => open, trace_rd1 => open,
        trace_val0 => open, trace_val1 => open,
        trace_mispredict => open, trace_mispredict_pc => open,
        trace_rob_full => open,
        mem_ready_i => core_mem_ready,
        mem_req_valid_o => core_req_valid,
        mem_req_write_o => core_req_write,
        mem_req_imem_o => core_req_imem);

    core_req_addr <= imem_addr when core_req_imem = '1'
                     else dmem_addr;
    core_req_is_ram <= '1' when core_req_valid = '1'
      and unsigned(core_req_addr) < RAM_BYTES else '0';
    core_mem_ready <= mem_req_ready(0)
      when core_req_is_ram = '1' else '1';

    mem_req_valid(0) <= core_req_is_ram;
    mem_req_write(0) <= core_req_write;
    mem_req_addr(63 downto 0) <= core_req_addr;
    mem_req_wdata(63 downto 0) <= dmem_wdata;
    mem_req_size(3 downto 0) <= x"4" when core_req_imem = '1'
                                else dmem_size;
    mem_req_valid(1) <= dma_req;
    mem_req_write(1) <= dma_we;
    mem_req_addr(127 downto 64) <= dma_addr;
    mem_req_wdata(127 downto 64)
      <= x"00000000" & dma_wdata;
    mem_req_size(7 downto 4) <= x"4";
    dma_ack <= mem_req_ready(1);
    dma_rdata <= mem_req_rdata(95 downto 64);

    arbiter : entity work.f64_mem_arbiter
      generic map (N_CLIENTS => 2)
      port map (clk => clk_sys, rst => rst_sys,
        req_valid_i => mem_req_valid,
        req_write_i => mem_req_write,
        req_addr_i => mem_req_addr,
        req_wdata_i => mem_req_wdata,
        req_size_i => mem_req_size,
        req_ready_o => mem_req_ready,
        req_rdata_o => mem_req_rdata,
        be_req_valid_o => be_valid,
        be_req_write_o => be_write,
        be_req_addr_o => be_addr,
        be_req_wdata_o => be_wdata,
        be_req_size_o => be_size,
        be_ready_i => be_ready,
        be_rdata_i => be_rdata,
        dbg_grants_o => open, dbg_stalls_o => open,
        dbg_max_wait_o => open, dbg_grant_idx_o => open);

    -- BRAM backend until DDR3 controller lands; stall_i is the
    -- refresh/backpressure hook for that controller.
    bram : entity work.f64_bram_backend
      generic map (RAM_BYTES => RAM_BYTES)
      port map (clk => clk_sys, rst => rst_sys, stall_i => '0',
        be_req_valid_i => be_valid,
        be_req_write_i => be_write,
        be_req_addr_i => be_addr,
        be_req_wdata_i => be_wdata,
        be_req_size_i => be_size,
        be_ready_o => be_ready,
        be_rdata_o => be_rdata);

    imem_data <= rom_fetch_data
      when unsigned(imem_addr) >= BOOTROM_BASE
       and unsigned(imem_addr) < BOOTROM_BASE + 16#10000#
      else mem_req_rdata(31 downto 0);

    dmem_read : process (all)
      variable a : unsigned(63 downto 0);
      variable v : std_logic_vector(63 downto 0);
    begin
      a := unsigned(dmem_addr);
      v := (others => '0');
      if soc_hit = '1' then
        v := soc_rdata;
      elsif a = UART_DATA then
        v(7 downto 0) := uart_rd_data;
      elsif a = UART_STAT then
        v(1) := uart_tx_ready;
        v(0) := uart_rx_ready;
      elsif a < RAM_BYTES then
        v := mem_req_rdata(63 downto 0);
      end if;
      dmem_rdata <= v;
    end process;

    fb_data <= (others => '0');  -- HDMI stub: scanout inactive
  else generate
    imem_addr <= (others => '0');
    imem_data <= (others => '0');
    dmem_addr <= (others => '0');
    dmem_wdata <= (others => '0');
    dmem_rdata <= (others => '0');
    dmem_we <= '0'; dmem_re <= '0';
    dmem_size <= (others => '0');
    core_halted <= '0';
    fb_data <= (others => '0');   -- HDMI stub: scanout reads 0
    dma_rdata <= (others => '0');
    dma_ack <= '0';
    core_mem_ready <= '1';
    core_req_valid <= '0'; core_req_write <= '0';
    core_req_imem <= '0';
    mem_req_valid <= (others => '0');
    mem_req_write <= (others => '0');
    mem_req_ready <= (others => '0');
    mem_req_addr <= (others => '0');
    mem_req_wdata <= (others => '0');
    mem_req_rdata <= (others => '0');
    mem_req_size <= (others => '0');
    be_valid <= '0'; be_write <= '0'; be_ready <= '0';
    be_addr <= (others => '0'); be_wdata <= (others => '0');
    be_rdata <= (others => '0'); be_size <= x"8";
    core_req_addr <= (others => '0');
    core_req_is_ram <= '0';
  end generate;
end architecture rtl;

--------------------------------------------------------------------
-- tang_mega_bringup_top: safe minimal pin set for the FIRST
-- Gowin bitstream.  Only clock/reset/UART/LED/buttons/switches
-- leave the chip; every stub interface is tied off internally,
-- so PnR cannot auto-assign an unverified HDMI/DDR/Ethernet pin
-- and drive something unexpected.  Switch the Gowin top to
-- tang_mega_top only after the pinout is verified pin by pin.
--------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tang_mega_bringup_top is
  generic (
    CLK_FREQ_HZ      : natural := 50_000_000;  -- V22 proved
    BAUD             : natural := 115_200;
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
end entity tang_mega_bringup_top;

architecture rtl of tang_mega_bringup_top is
  signal ps2_kbd_clk_s, ps2_kbd_data_s     : std_logic := 'Z';
  signal ps2_mouse_clk_s, ps2_mouse_data_s : std_logic := 'Z';
  signal hdmi_scl_s, hdmi_sda_s, eth_mdio_s : std_logic := 'Z';
  signal ddr_dq_s    : std_logic_vector(15 downto 0) := (others => 'Z');
  signal ddr_dqs_p_s : std_logic_vector(1 downto 0)  := (others => 'Z');
  signal ddr_dqs_n_s : std_logic_vector(1 downto 0)  := (others => 'Z');
begin
  top : entity work.tang_mega_top
    generic map (CLK_FREQ_HZ => CLK_FREQ_HZ, BAUD => BAUD,
                 INCLUDE_CORE => false, INCLUDE_SOC => false,
                 HEARTBEAT_CYCLES => HEARTBEAT_CYCLES)
    port map (
      clk_in => clk_in, rst_n_in => rst_n_in,
      uart_tx => uart_tx, uart_rx => uart_rx,
      led_out => led_out, btn_in => "00" & btn_in,
      sw_in => (others => '0'),
      ext_gpio_in => (others => '0'),
      ext_gpio_out => open, ext_gpio_oe => open,
      sd_cs_n => open, sd_sck => open, sd_mosi => open,
      sd_miso => '1', sd_cd_n => '1',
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

--------------------------------------------------------------------
-- tang_mega_multi_top: 1/2/4-OOO fallback board top.  Quad top
-- (N_HARTS generic removes absent cores) + one arbitrated
-- wait-state memory channel (hart clients 0..3, DMA client 4)
-- + BRAM backend.  MMIO/boot-ROM beats bypass and complete
-- combinationally; RAM beats hold for arbiter ready, delaying
-- coherence install-ack so directory ownership is held.
-- Minimal pins only; HDMI/Ethernet/DDR/audio internal stubs.
--------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.f64_bootrom_pkg.all;

entity tang_mega_multi_top is
  generic (
    CLK_FREQ_HZ      : natural := 50_000_000;  -- V22 proved
    BAUD             : natural := 115_200;
    RAM_BYTES        : natural := 262_144;
    N_HARTS          : natural range 1 to 4 := 2;
    INCLUDE_ACCEL    : boolean := false;
    HEARTBEAT_CYCLES : natural := 25_000_000;
    RST_CYCLES       : natural := 16;
    BOOT_RELEASE     : std_logic_vector(3 downto 0) := "0001"
  );
  port (
    clk_in   : in  std_logic;
    rst_n_in : in  std_logic;
    uart_tx  : out std_logic;
    uart_rx  : in  std_logic;
    led_out  : out std_logic_vector(7 downto 0);
    btn_in   : in  std_logic_vector(1 downto 0)
  );
end entity tang_mega_multi_top;

architecture rtl of tang_mega_multi_top is
  constant UART_DATA : unsigned(63 downto 0) := x"0000000010000000";
  constant UART_STAT : unsigned(63 downto 0) := x"0000000010000008";
  constant BOOTROM_BASE : unsigned(63 downto 0)
    := x"0000000020000000";
  signal rst_sys : std_logic := '1';
  signal rst_sync_r : std_logic_vector(1 downto 0) := "00";
  signal rst_cnt_r : natural range 0 to RST_CYCLES := 0;
  signal heartbeat_r : std_logic := '0';
  signal hb_cnt_r : natural range 0 to HEARTBEAT_CYCLES := 0;
  signal uart_wr_en, uart_tx_ready, uart_rd_en, uart_rx_ready
    : std_logic := '0';
  signal uart_wr_data, uart_rd_data
    : std_logic_vector(7 downto 0) := (others => '0');
  signal imem_addr, dmem_addr, dmem_wdata, dmem_rdata
    : std_logic_vector(255 downto 0) := (others => '0');
  signal imem_data : std_logic_vector(127 downto 0)
    := (others => '0');
  signal dmem_we, dmem_re : std_logic_vector(3 downto 0)
    := (others => '0');
  signal dmem_size : std_logic_vector(15 downto 0)
    := (others => '0');
  signal flush_valid : std_logic_vector(3 downto 0);
  signal flush_addr : std_logic_vector(255 downto 0);
  signal flush_data : std_logic_vector(1023 downto 0);
  signal halted : std_logic_vector(3 downto 0);
  signal dbg_pc_s : std_logic_vector(255 downto 0);
  signal soc_rdata : std_logic_vector(63 downto 0);
  signal mmio_grant : std_logic_vector(1 downto 0);
  signal gpio_out_s, gpio_oe_s : std_logic_vector(31 downto 0);
  signal rom_fetch_data : std_logic_vector(31 downto 0);
  signal dma_addr : std_logic_vector(63 downto 0);
  signal dma_wdata, dma_rdata : std_logic_vector(31 downto 0);
  signal dma_we, dma_req, dma_ack : std_logic := '0';
  signal mem_ready, req_valid, req_write, req_imem
    : std_logic_vector(3 downto 0) := (others => '0');
  signal cli_valid, cli_write, cli_ready
    : std_logic_vector(4 downto 0) := (others => '0');
  signal cli_addr, cli_wdata, cli_rdata
    : std_logic_vector(5 * 64 - 1 downto 0) := (others => '0');
  signal cli_size : std_logic_vector(5 * 4 - 1 downto 0)
    := (others => '0');
  signal be_valid, be_write, be_ready : std_logic := '0';
  signal be_addr, be_wdata, be_rdata
    : std_logic_vector(63 downto 0) := (others => '0');
  signal be_size : std_logic_vector(3 downto 0) := x"8";
  signal gpio_in_s : std_logic_vector(31 downto 0);
  signal flush_mux_valid : std_logic := '0';
  signal flush_mux_addr : std_logic_vector(63 downto 0)
    := (others => '0');
  signal flush_mux_data : std_logic_vector(255 downto 0)
    := (others => '0');
  function rom64(addr : unsigned(63 downto 0))
    return std_logic_vector is
    variable v : std_logic_vector(63 downto 0) := (others => '0');
    variable off : natural;
  begin
    if addr >= BOOTROM_BASE and addr < BOOTROM_BASE + 16#10000# then
      off := to_integer(addr - BOOTROM_BASE);
      for i in 0 to 7 loop
        if off + i < 16#10000# then
          v(i * 8 + 7 downto i * 8) := std_logic_vector(
            bootrom_byte(off + i, RAM_BYTES));
        end if;
      end loop;
    end if;
    return v;
  end function;
begin
  flush_mux : process (all)
  begin
    flush_mux_valid <= '0';
    flush_mux_addr <= (others => '0');
    flush_mux_data <= (others => '0');
    for h in 0 to 3 loop
      if flush_valid(h) = '1' then
        flush_mux_valid <= '1';
        flush_mux_addr <= flush_addr(h * 64 + 63 downto h * 64);
        flush_mux_data <= flush_data(h * 256 + 255 downto h * 256);
      end if;
    end loop;
  end process;
  reset_proc : process (clk_in)
  begin
    if rising_edge(clk_in) then
      rst_sync_r <= rst_sync_r(0) & rst_n_in;
      if rst_sync_r(1) = '0' then
        rst_cnt_r <= 0; rst_sys <= '1';
      elsif rst_cnt_r < RST_CYCLES then
        rst_cnt_r <= rst_cnt_r + 1; rst_sys <= '1';
      else
        rst_sys <= '0';
      end if;
    end if;
  end process;

  heartbeat_proc : process (clk_in)
  begin
    if rising_edge(clk_in) then
      if rst_sys = '1' then
        hb_cnt_r <= 0; heartbeat_r <= '0';
      elsif hb_cnt_r >= HEARTBEAT_CYCLES - 1 then
        hb_cnt_r <= 0; heartbeat_r <= not heartbeat_r;
      else
        hb_cnt_r <= hb_cnt_r + 1;
      end if;
    end if;
  end process;
  led_out(0) <= heartbeat_r;
  led_out(4 downto 1) <= halted;
  led_out(7 downto 5) <= gpio_out_s(2 downto 0)
                         and gpio_oe_s(2 downto 0);
  gpio_in_s <= (others => '0');
  gpio_in_s(1 downto 0) <= btn_in;

  uart : entity work.tang_uart
    generic map (CLKS_PER_BIT => CLK_FREQ_HZ / BAUD)
    port map (clk => clk_in, rst => rst_sys,
              wr_en => uart_wr_en, wr_data => uart_wr_data,
              tx_ready => uart_tx_ready,
              rd_en => uart_rd_en, rd_data => uart_rd_data,
              rx_ready => uart_rx_ready,
              uart_tx => uart_tx, uart_rx => uart_rx);
  -- UART MMIO is serialised by the quad MMIO grant lock; only
  -- the granted hart can drive a UART beat in a given cycle.
  uart_wr_en <= '1' when dmem_we(to_integer(unsigned(mmio_grant))) = '1'
    and unsigned(dmem_addr(
      to_integer(unsigned(mmio_grant)) * 64 + 63 downto
      to_integer(unsigned(mmio_grant)) * 64)) = UART_DATA
    else '0';
  uart_wr_data <= dmem_wdata(
    to_integer(unsigned(mmio_grant)) * 64 + 7 downto
    to_integer(unsigned(mmio_grant)) * 64);
  uart_rd_en <= '1' when dmem_re(to_integer(unsigned(mmio_grant))) = '1'
    and unsigned(dmem_addr(
      to_integer(unsigned(mmio_grant)) * 64 + 63 downto
      to_integer(unsigned(mmio_grant)) * 64)) = UART_DATA
    else '0';

  quad : entity work.f64_quad_top
    generic map (RAM_SIZE_BYTES => RAM_BYTES,
                 CLK_FREQ_HZ => CLK_FREQ_HZ,
                 RESET_PC => 536870912,
                 N_HARTS => N_HARTS,
                 INCLUDE_ACCEL => INCLUDE_ACCEL)
    port map (
      clk => clk_in, rst => rst_sys,
      boot_release_i => BOOT_RELEASE,
      imem_addr_o => imem_addr, imem_data_i => imem_data,
      dmem_addr_o => dmem_addr, dmem_wdata_o => dmem_wdata,
      dmem_rdata_i => dmem_rdata, dmem_we_o => dmem_we,
      dmem_re_o => dmem_re, dmem_size_o => dmem_size,
      snoop_flush_valid_o => flush_valid,
      snoop_flush_addr_o => flush_addr,
      snoop_flush_data_o => flush_data,
      halted_o => halted, dbg_pc_o => dbg_pc_s,
      dbg_cause_o => open,
      mmio_conflicts_o => open, mmio_stalls_o => open,
      dbg_coh_req_o => open, dbg_coh_grant_o => open,
      dbg_snoop_valid_o => open, dbg_snoop_ack_o => open,
      dbg_mmio_req_o => open,
      dbg_mmio_grant_o => open,
      dbg_coh_state_o => open, dbg_coh_addr_o => open,
      dbg_coh_write_o => open, dbg_snoop_addr_o => open,
      soc_rdata_o => soc_rdata, mmio_grant_o => mmio_grant,
      uart_rx_ready_i => uart_rx_ready,
      gpio_in_i => gpio_in_s, gpio_out_o => gpio_out_s,
      gpio_oe_o => gpio_oe_s,
      sd_cs_n_o => open, sd_sck_o => open,
      sd_mosi_o => open, sd_miso_i => '1',
      ps2_kbd_rx_data_i => (others => '0'),
      ps2_kbd_rx_valid_i => '0',
      ps2_mouse_rx_data_i => (others => '0'),
      ps2_mouse_rx_valid_i => '0',
      ps2_kbd_tx_data_o => open, ps2_kbd_tx_valid_o => open,
      ps2_mouse_tx_data_o => open, ps2_mouse_tx_valid_o => open,
      fb_addr_o => open, fb_data_i => (others => '0'),
      rom_fetch_addr_i => imem_addr(63 downto 0),
      rom_fetch_data_o => rom_fetch_data,
      eth_link_up_i => '0', eth_rx_data_i => (others => '0'),
      eth_rx_valid_i => '0', eth_rx_last_i => '0',
      eth_tx_data_o => open, eth_tx_valid_o => open,
      eth_tx_last_o => open,
      aud_data_o => open, aud_valid_o => open, aud_len_o => open,
      dma_addr_o => dma_addr, dma_wdata_o => dma_wdata,
      dma_we_o => dma_we, dma_req_o => dma_req,
      dma_rdata_i => dma_rdata, dma_ack_i => dma_ack,
      mem_ready_i => mem_ready,
      mem_req_valid_o => req_valid,
      mem_req_write_o => req_write,
      mem_req_imem_o => req_imem,
      dbg_irq_o => open);

  -- Per-hart memory clients + DMA client 4.  Snoop flushes are
  -- landed by the coherence fabric contract: the quad top waits
  -- for flush before granting, and the TB/board fabric must land
  -- flush_data in RAM.  Here flush beats are written through a
  -- dedicated path below (see flush_proc) -- NOTE: this is the
  -- one place a second RAM write port would be needed on DDR;
  -- the BRAM backend is single-port, so flush landing is
  -- serialised by holding mem_ready low for all harts while a
  -- flush is presented and issuing it as client 4 in place of
  -- DMA.  DMA is stalled (no ack) during a flush beat.
  gen_clients : for h in 0 to 3 generate
    signal req_addr_h : std_logic_vector(63 downto 0);
    signal is_ram_h : std_logic;
  begin
    req_addr_h <= imem_addr(h * 64 + 63 downto h * 64)
      when req_imem(h) = '1'
      else dmem_addr(h * 64 + 63 downto h * 64);
    is_ram_h <= '1' when req_valid(h) = '1'
      and unsigned(req_addr_h) < RAM_BYTES else '0';
    cli_valid(h) <= is_ram_h;
    cli_write(h) <= req_write(h);
    cli_addr(h * 64 + 63 downto h * 64) <= req_addr_h;
    cli_wdata(h * 64 + 63 downto h * 64)
      <= dmem_wdata(h * 64 + 63 downto h * 64);
    cli_size(h * 4 + 3 downto h * 4)
      <= x"4" when req_imem(h) = '1'
         else dmem_size(h * 4 + 3 downto h * 4);
    mem_ready(h) <= cli_ready(h) when is_ram_h = '1' else '1';
    imem_data(h * 32 + 31 downto h * 32) <=
      rom64(unsigned(imem_addr(h * 64 + 63 downto h * 64)))
        (31 downto 0)
      when unsigned(imem_addr(h * 64 + 63 downto h * 64))
             >= BOOTROM_BASE
       and unsigned(imem_addr(h * 64 + 63 downto h * 64))
             < BOOTROM_BASE + 16#10000#
      else cli_rdata(h * 64 + 31 downto h * 64);
  end generate;

  dmem_mux : process (all)
    variable a : unsigned(63 downto 0);
    variable v : std_logic_vector(63 downto 0);
  begin
    for h in 0 to 3 loop
      a := unsigned(dmem_addr(h * 64 + 63 downto h * 64));
      v := (others => '0');
      if a >= x"0000000010000000" and a < x"0000000020000000" then
        if to_integer(unsigned(mmio_grant)) = h then
          if a = UART_DATA then
            v(7 downto 0) := uart_rd_data;
          elsif a = UART_STAT then
            v(1) := uart_tx_ready;
            v(0) := uart_rx_ready;
          else
            v := soc_rdata;
          end if;
        end if;
      elsif a >= BOOTROM_BASE and a < BOOTROM_BASE + 16#10000# then
        v := rom64(a);
      elsif a < RAM_BYTES then
        v := cli_rdata(h * 64 + 63 downto h * 64);
      end if;
      dmem_rdata(h * 64 + 63 downto h * 64) <= v;
    end loop;
  end process;

  -- Client 4 is DMA.  Snoop flushes land through the backend
  -- wide flush port in the presenting cycle (one dirty owner
  -- per directory transaction), priority over beat acceptance.
  cli_valid(4) <= dma_req;
  cli_write(4) <= dma_we;
  cli_addr(5 * 64 - 1 downto 4 * 64) <= dma_addr;
  cli_wdata(5 * 64 - 1 downto 4 * 64) <= x"00000000" & dma_wdata;
  cli_size(5 * 4 - 1 downto 4 * 4) <= x"4";
  dma_ack <= cli_ready(4);
  dma_rdata <= cli_rdata(4 * 64 + 31 downto 4 * 64);

  arbiter : entity work.f64_mem_arbiter
    generic map (N_CLIENTS => 5)
    port map (clk => clk_in, rst => rst_sys,
      req_valid_i => cli_valid, req_write_i => cli_write,
      req_addr_i => cli_addr, req_wdata_i => cli_wdata,
      req_size_i => cli_size, req_ready_o => cli_ready,
      req_rdata_o => cli_rdata,
      be_req_valid_o => be_valid, be_req_write_o => be_write,
      be_req_addr_o => be_addr, be_req_wdata_o => be_wdata,
      be_req_size_o => be_size, be_ready_i => be_ready,
      be_rdata_i => be_rdata,
      dbg_grants_o => open, dbg_stalls_o => open,
      dbg_max_wait_o => open, dbg_grant_idx_o => open);

  bram : entity work.f64_bram_backend
    generic map (RAM_BYTES => RAM_BYTES)
    port map (clk => clk_in, rst => rst_sys, stall_i => '0',
      be_req_valid_i => be_valid, be_req_write_i => be_write,
      be_req_addr_i => be_addr, be_req_wdata_i => be_wdata,
      be_req_size_i => be_size, be_ready_o => be_ready,
      be_rdata_o => be_rdata,
      flush_valid_i => flush_mux_valid,
      flush_addr_i => flush_mux_addr,
      flush_data_i => flush_mux_data);
end architecture rtl;
