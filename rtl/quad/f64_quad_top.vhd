-- f64 quad-core simulation top (23 Dec 2026).
--
-- Four f64_core instances (HART_ID 0..3) sharing one f64_soc
-- (timer/IPI/PLIC/GPIO/SD/PS2/display/ethernet/audio plus the
-- shared inference accelerator and blitter behind their command
-- rings).  External RAM is multiport in simulation: every hart
-- has its own combinational imem/dmem read path and the TB/board
-- fabric lands writes.  This is a bring-up top, not a claim of
-- finished MESI coherence in the cores: store-commit and DMA
-- writes broadcast a snoop-invalidate to the other harts, dirty
-- snoop flushes are exported for the fabric to land in RAM, and
-- software still uses CACHE clean/invalidate + barriers around
-- shared-data handover until C2 wires the L2 directory into the
-- L1s (docs/COHERENCE-SLICE.md).  MMIO accesses are arbitrated
-- round-robin onto the single SoC bus; simultaneous MMIO from
-- more than one hart is counted on mmio_conflicts_o and the
-- losing access is dropped, so quad software must serialise
-- MMIO (mailbox/lock) in this slice -- the TB asserts the count
-- stays zero.  Secondary harts are held in reset until their
-- boot_release_i bit is set.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_quad_top is
  generic (
    RAM_SIZE_BYTES : natural := 262144;
    RESET_PC       : natural := 0
  );
  port (
    clk : in std_logic;
    rst : in std_logic;
    boot_release_i : in std_logic_vector(3 downto 0);
    -- per-hart memory ports, hart h at bits [64h+63:64h]
    imem_addr_o  : out std_logic_vector(255 downto 0);
    imem_data_i  : in  std_logic_vector(127 downto 0);
    dmem_addr_o  : out std_logic_vector(255 downto 0);
    dmem_wdata_o : out std_logic_vector(255 downto 0);
    dmem_rdata_i : in  std_logic_vector(255 downto 0);
    dmem_we_o    : out std_logic_vector(3 downto 0);
    dmem_re_o    : out std_logic_vector(3 downto 0);
    dmem_size_o  : out std_logic_vector(15 downto 0);
    -- snoop flushes from dirty lines invalidated by a peer/DMA
    snoop_flush_valid_o : out std_logic_vector(3 downto 0);
    snoop_flush_addr_o  : out std_logic_vector(255 downto 0);
    snoop_flush_data_o  : out std_logic_vector(1023 downto 0);
    halted_o     : out std_logic_vector(3 downto 0);
    dbg_cause_o  : out std_logic_vector(255 downto 0);
    dbg_pc_o     : out std_logic_vector(255 downto 0);
    mmio_conflicts_o : out std_logic_vector(31 downto 0);
    soc_rdata_o : out std_logic_vector(63 downto 0);
    mmio_grant_o : out std_logic_vector(1 downto 0);
    -- SoC peripheral pins (see rtl/f64_soc.vhd)
    uart_rx_ready_i : in std_logic;
    gpio_in_i  : in  std_logic_vector(31 downto 0);
    gpio_out_o : out std_logic_vector(31 downto 0);
    gpio_oe_o  : out std_logic_vector(31 downto 0);
    sd_cs_n_o  : out std_logic;
    sd_sck_o   : out std_logic;
    sd_mosi_o  : out std_logic;
    sd_miso_i  : in  std_logic;
    ps2_kbd_rx_data_i    : in  std_logic_vector(7 downto 0);
    ps2_kbd_rx_valid_i   : in  std_logic;
    ps2_mouse_rx_data_i  : in  std_logic_vector(7 downto 0);
    ps2_mouse_rx_valid_i : in  std_logic;
    ps2_kbd_tx_data_o    : out std_logic_vector(7 downto 0);
    ps2_kbd_tx_valid_o   : out std_logic;
    ps2_mouse_tx_data_o  : out std_logic_vector(7 downto 0);
    ps2_mouse_tx_valid_o : out std_logic;
    fb_addr_o : out std_logic_vector(63 downto 0);
    fb_data_i : in  std_logic_vector(7 downto 0);
    rom_fetch_addr_i : in  std_logic_vector(63 downto 0);
    rom_fetch_data_o : out std_logic_vector(31 downto 0);
    eth_link_up_i  : in  std_logic;
    eth_rx_data_i  : in  std_logic_vector(7 downto 0);
    eth_rx_valid_i : in  std_logic;
    eth_rx_last_i  : in  std_logic;
    eth_tx_data_o  : out std_logic_vector(7 downto 0);
    eth_tx_valid_o : out std_logic;
    eth_tx_last_o  : out std_logic;
    aud_data_o  : out std_logic_vector(31 downto 0);
    aud_valid_o : out std_logic;
    aud_len_o   : out std_logic_vector(2 downto 0);
    dma_addr_o  : out std_logic_vector(63 downto 0);
    dma_wdata_o : out std_logic_vector(31 downto 0);
    dma_we_o    : out std_logic;
    dma_req_o   : out std_logic;
    dma_rdata_i : in  std_logic_vector(31 downto 0);
    dma_ack_i   : in  std_logic
  );
end entity f64_quad_top;

architecture rtl of f64_quad_top is
  type slv64_arr4 is array (0 to 3) of std_logic_vector(63 downto 0);
  type slv32_arr4 is array (0 to 3) of std_logic_vector(31 downto 0);
  type slv256_arr4 is array (0 to 3) of std_logic_vector(255 downto 0);
  signal imem_addr  : slv64_arr4 := (others => (others => '0'));
  signal dmem_addr  : slv64_arr4 := (others => (others => '0'));
  signal dmem_wdata : slv64_arr4 := (others => (others => '0'));
  signal dmem_we    : std_logic_vector(3 downto 0) := (others => '0');
  signal dmem_re    : std_logic_vector(3 downto 0) := (others => '0');
  signal dmem_size  : slv32_arr4 := (others => (others => '0'));
  signal store_commit_valid : std_logic_vector(3 downto 0) := (others => '0');
  signal store_commit_addr  : slv64_arr4 := (others => (others => '0'));
  signal snoop_valid : std_logic_vector(3 downto 0) := (others => '0');
  signal snoop_addr  : slv64_arr4 := (others => (others => '0'));
  signal flush_valid : std_logic_vector(3 downto 0) := (others => '0');
  signal flush_addr  : slv64_arr4 := (others => (others => '0'));
  signal flush_data  : slv256_arr4 := (others => (others => '0'));
  signal irq_sw, irq_timer, irq_ext : std_logic_vector(3 downto 0) := (others => '0');
  signal soc_bus_addr, soc_bus_wdata, soc_bus_rdata
    : std_logic_vector(63 downto 0) := (others => '0');
  signal soc_bus_we, soc_bus_re, soc_bus_hit : std_logic := '0';
  signal soc_bus_size : std_logic_vector(3 downto 0)
    := (others => '0');
  signal mmio_req : std_logic_vector(3 downto 0) := (others => '0');
  signal mmio_grant : natural range 0 to 3 := 0;
  signal mmio_last  : natural range 0 to 3 := 3;
  signal conflicts_r : unsigned(31 downto 0) := (others => '0');
  signal dma_addr_s : std_logic_vector(63 downto 0) := (others => '0');
  signal dma_we_s, dma_req_s : std_logic := '0';

  function is_mmio(addr : std_logic_vector(63 downto 0))
    return boolean is
  begin
    return unsigned(addr) >= x"0000000010000000"
       and unsigned(addr) <  x"0000000020000000";
  end function;
begin
  dma_addr_o <= dma_addr_s;
  dma_we_o   <= dma_we_s;
  dma_req_o  <= dma_req_s;
  mmio_conflicts_o <= std_logic_vector(conflicts_r);
  soc_rdata_o <= soc_bus_rdata;
  mmio_grant_o <= std_logic_vector(to_unsigned(mmio_grant, 2));
  snoop_flush_valid_o <= flush_valid;

  gen_harts : for h in 0 to 3 generate
    signal rst_h : std_logic;
  begin
    rst_h <= rst or not boot_release_i(h);
    core : entity work.f64_core
      generic map (
        RAM_SIZE_BYTES => RAM_SIZE_BYTES,
        RESET_PC => RESET_PC,
        HART_ID => h)
      port map (
        clk => clk, rst => rst_h,
        imem_addr => imem_addr(h),
        imem_data => imem_data_i(32*h+31 downto 32*h),
        dmem_addr => dmem_addr(h),
        dmem_wdata => dmem_wdata(h),
        dmem_rdata => dmem_rdata_i(64*h+63 downto 64*h),
        dmem_we => dmem_we(h), dmem_re => dmem_re(h),
        dmem_size => dmem_size(h)(3 downto 0),
        irq_software => irq_sw(h),
        irq_timer => irq_timer(h),
        irq_external => irq_ext(h),
        dbg_pc => dbg_pc_o(64*h+63 downto 64*h),
        dbg_halted => halted_o(h),
        dbg_cause => dbg_cause_o(64*h+63 downto 64*h),
        dbg_reg_addr => "00000", dbg_reg_data => open,
        dbg_icache_hits => open, dbg_icache_misses => open,
        dbg_dcache_hits => open, dbg_dcache_misses => open,
        trace_valid => open, trace_wide => open,
        trace_pc0 => open, trace_pc1 => open,
        trace_rd0 => open, trace_rd1 => open,
        trace_val0 => open, trace_val1 => open,
        trace_mispredict => open, trace_mispredict_pc => open,
        trace_rob_full => open,
        store_commit_valid => store_commit_valid(h),
        store_commit_addr => store_commit_addr(h),
        snoop_valid => snoop_valid(h),
        snoop_addr => snoop_addr(h),
        snoop_flush_valid => flush_valid(h),
        snoop_flush_addr => flush_addr(h),
        snoop_flush_data => flush_data(h));
    imem_addr_o(64*h+63 downto 64*h)   <= imem_addr(h);
    dmem_addr_o(64*h+63 downto 64*h)   <= dmem_addr(h);
    dmem_wdata_o(64*h+63 downto 64*h)  <= dmem_wdata(h);
    dmem_we_o(h) <= dmem_we(h);
    dmem_re_o(h) <= dmem_re(h);
    dmem_size_o(4*h+3 downto 4*h) <= dmem_size(h)(3 downto 0);
    snoop_flush_addr_o(64*h+63 downto 64*h) <= flush_addr(h);
    snoop_flush_data_o(256*h+255 downto 256*h) <= flush_data(h);
    mmio_req(h) <= '1' when (dmem_we(h) = '1' or dmem_re(h) = '1')
                   and is_mmio(dmem_addr(h)) else '0';
  end generate;

  -- Round-robin MMIO grant (combinational from last grant) and
  -- conflict counting.  The granted hart's access reaches the
  -- SoC; its read data is returned by the fabric/TB mux, which
  -- must select soc rdata for the granted hart -- in this slice
  -- the TB does that mux, mirroring tb_f64.
  arb : process(all)
    variable g : natural range 0 to 3;
    variable n : natural range 0 to 4;
  begin
    g := mmio_last; n := 0;
    for d in 1 to 4 loop
      if mmio_req((mmio_last + d) mod 4) = '1' then
        g := (mmio_last + d) mod 4;
        n := n + 1;
      end if;
    end loop;
    mmio_grant <= g;
    soc_bus_addr  <= dmem_addr(g);
    soc_bus_wdata <= dmem_wdata(g);
    soc_bus_size  <= dmem_size(g)(3 downto 0);
    if mmio_req(g) = '1' then
      soc_bus_we <= dmem_we(g);
      soc_bus_re <= dmem_re(g);
    else
      soc_bus_we <= '0'; soc_bus_re <= '0';
    end if;
  end process;

  count_conflicts : process(clk)
    variable n : natural range 0 to 4;
  begin
    if rising_edge(clk) then
      if rst = '1' then
        conflicts_r <= (others => '0');
        mmio_last <= 3;
      else
        n := 0;
        for h in 0 to 3 loop
          if mmio_req(h) = '1' then n := n + 1; end if;
        end loop;
        if n > 1 then
          conflicts_r <= conflicts_r + (n - 1);
        end if;
        if mmio_req(mmio_grant) = '1' then
          mmio_last <= mmio_grant;
        end if;
      end if;
    end if;
  end process;

  -- Snoop broadcast: a peer store commit, a peer RAM writeback
  -- or a DMA write invalidates the line in every other hart.
  snoop_gen : process(all)
  begin
    snoop_valid <= (others => '0');
    snoop_addr <= (others => (others => '0'));
    for h in 0 to 3 loop
      for p in 0 to 3 loop
        if p /= h and store_commit_valid(p) = '1' then
          snoop_valid(h) <= '1';
          snoop_addr(h) <= store_commit_addr(p);
        elsif p /= h and dmem_we(p) = '1'
              and not is_mmio(dmem_addr(p)) then
          snoop_valid(h) <= '1';
          snoop_addr(h) <= dmem_addr(p);
        end if;
      end loop;
      if dma_req_s = '1' and dma_we_s = '1' and dma_ack_i = '1' then
        snoop_valid(h) <= '1';
        snoop_addr(h) <= dma_addr_s;
      end if;
    end loop;
  end process;

  soc : entity work.f64_soc
    generic map (RAM_SIZE_BYTES => RAM_SIZE_BYTES)
    port map (
      clk => clk, rst => rst,
      bus_addr => soc_bus_addr, bus_wdata => soc_bus_wdata,
      bus_we => soc_bus_we, bus_re => soc_bus_re,
      bus_size => soc_bus_size, bus_rdata => soc_bus_rdata,
      bus_hit => soc_bus_hit,
      uart_rx_ready => uart_rx_ready_i,
      irq_software => open, irq_timer => open,
      irq_external => open,
      irq_software_harts => irq_sw,
      irq_timer_harts => irq_timer,
      irq_external_harts => irq_ext,
      gpio_in => gpio_in_i, gpio_out => gpio_out_o,
      gpio_oe => gpio_oe_o,
      sd_cs_n => sd_cs_n_o, sd_sck => sd_sck_o,
      sd_mosi => sd_mosi_o, sd_miso => sd_miso_i,
      ps2_kbd_rx_data => ps2_kbd_rx_data_i,
      ps2_kbd_rx_valid => ps2_kbd_rx_valid_i,
      ps2_mouse_rx_data => ps2_mouse_rx_data_i,
      ps2_mouse_rx_valid => ps2_mouse_rx_valid_i,
      ps2_kbd_tx_data => ps2_kbd_tx_data_o,
      ps2_kbd_tx_valid => ps2_kbd_tx_valid_o,
      ps2_mouse_tx_data => ps2_mouse_tx_data_o,
      ps2_mouse_tx_valid => ps2_mouse_tx_valid_o,
      fb_addr => fb_addr_o, fb_data => fb_data_i,
      rom_fetch_addr => rom_fetch_addr_i,
      rom_fetch_data => rom_fetch_data_o,
      eth_link_up => eth_link_up_i,
      eth_rx_data => eth_rx_data_i,
      eth_rx_valid => eth_rx_valid_i,
      eth_rx_last => eth_rx_last_i,
      eth_tx_data => eth_tx_data_o,
      eth_tx_valid => eth_tx_valid_o,
      eth_tx_last => eth_tx_last_o,
      aud_data => aud_data_o, aud_valid => aud_valid_o,
      aud_len => aud_len_o,
      dma_addr => dma_addr_s, dma_wdata => dma_wdata_o,
      dma_we => dma_we_s, dma_req => dma_req_s,
      dma_rdata => dma_rdata_i, dma_ack => dma_ack_i);
end architecture rtl;
