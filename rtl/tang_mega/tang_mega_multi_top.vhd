-- Split out of tang_mega_top.vhd 24 Dec 2026 (Gowin OOM slice,
-- docs/GOWIN-OOM.md): one wrapper per file so a Gowin project
-- only compiles the top it is building -- Gowin compiles every
-- added file, and the multi wrapper drags in the quad top.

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
