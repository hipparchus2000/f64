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
-- C2: MESI directory fabric serialises BusRd/BusRdX/BusUpgr,
-- snoops share/invalidate with ack, waits for dirty flushes to
-- land in RAM before granting, DMA is a pseudo-hart through
-- the same directory, and MMIO requesters stall on a grant
-- lock instead of dropping accesses (mmio_conflicts_o counts
-- dropped accesses and must stay zero).  Software no longer
-- needs CACHE clean/fence for mailbox/lock/atomic handover.  Secondary harts are held in reset until their
-- boot_release_i bit is set.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_quad_top is
  generic (
    RAM_SIZE_BYTES : natural := 262144;
    CLK_FREQ_HZ : natural := 100_000_000;
    RESET_PC       : natural := 0;
    N_HARTS        : natural range 1 to 4 := 4; -- fallback shapes
    INCLUDE_ACCEL  : boolean := true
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
    mmio_stalls_o : out std_logic_vector(31 downto 0);
    dbg_coh_req_o : out std_logic_vector(3 downto 0);
    dbg_coh_grant_o : out std_logic_vector(3 downto 0);
    dbg_snoop_valid_o : out std_logic_vector(3 downto 0);
    dbg_snoop_ack_o : out std_logic_vector(3 downto 0);
    dbg_mmio_req_o : out std_logic_vector(3 downto 0);
    dbg_mmio_grant_o : out std_logic_vector(3 downto 0);
    dbg_coh_state_o : out std_logic_vector(7 downto 0);
    dbg_coh_addr_o : out std_logic_vector(255 downto 0);
    dbg_coh_write_o : out std_logic_vector(3 downto 0);
    dbg_snoop_addr_o : out std_logic_vector(255 downto 0);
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
    dma_ack_i   : in  std_logic;
    -- Pre-Gowin wait-state memory: per-hart ready (default all
    -- ready preserves combinational simulation RAM) and the
    -- external beat each hart is holding this cycle.  Delaying
    -- a fill delays coh_install_ack, so directory ownership is
    -- held until installation; snoops may cancel a fill beat.
    mem_ready_i : in std_logic_vector(3 downto 0) := "1111";
    mem_req_valid_o : out std_logic_vector(3 downto 0);
    mem_req_write_o : out std_logic_vector(3 downto 0);
    mem_req_imem_o  : out std_logic_vector(3 downto 0);
    dbg_irq_o : out std_logic_vector(11 downto 0);  -- sw/timer/ext
    -- Exact multi-hart trace diffing (tools/multihart_diff.py):
    -- per-hart registered commit trace, hart h slots at bits
    -- [2h+1:2h] (valid/wide), PC [128h+127:128h] (slot1 high),
    -- rd [16h+15:16h] (signed 8-bit per slot), value
    -- [256h+255:256h] (128-bit per slot); registered
    -- store-commit hint per hart; debug register read port
    -- (5-bit addr per hart, default 0 keeps other tops
    -- unchanged).  Pure pass-through of core debug ports:
    -- no architectural behaviour change.
    trace_valid_o : out std_logic_vector(7 downto 0);
    trace_wide_o  : out std_logic_vector(7 downto 0);
    trace_pc_o    : out std_logic_vector(511 downto 0);
    trace_rd_o    : out std_logic_vector(63 downto 0);
    trace_val_o   : out std_logic_vector(1023 downto 0);
    store_commit_valid_o : out std_logic_vector(3 downto 0);
    store_commit_addr_o  : out std_logic_vector(255 downto 0);
    dbg_coh_install_ack_o : out std_logic_vector(3 downto 0);
    dbg_coh_req_id_o : out std_logic_vector(3 downto 0);
    dbg_reg_addr_i : in std_logic_vector(19 downto 0)
      := (others => '0');
    dbg_reg_data_o : out std_logic_vector(255 downto 0)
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
  type slv128_arr4 is array (0 to 3) of std_logic_vector(127 downto 0);
  type slv8_arr4 is array (0 to 3) of std_logic_vector(7 downto 0);
  signal trace_valid_s, trace_wide_s
    : std_logic_vector(7 downto 0) := (others => '0');
  signal trace_pc0_s, trace_pc1_s : slv64_arr4
    := (others => (others => '0'));
  signal trace_rd0_s, trace_rd1_s : slv8_arr4
    := (others => (others => '0'));
  signal trace_val0_s, trace_val1_s : slv128_arr4
    := (others => (others => '0'));
  signal dbg_reg_data_s : slv64_arr4 := (others => (others => '0'));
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
  -- C2 coherence fabric
  signal coh_req, coh_req_write, coh_grant : std_logic_vector(3 downto 0)
    := (others => '0');
  signal coh_req_addr : slv64_arr4 := (others => (others => '0'));
  signal coh_req_id : std_logic_vector(3 downto 0) := (others=>'0');
  signal coh_install_ack : std_logic_vector(3 downto 0) := (others=>'0');
  signal coh_grant_state : std_logic_vector(1 downto 0) := "01";
  signal snoop_share : std_logic_vector(3 downto 0) := (others => '0');
  signal snoop_ack : std_logic_vector(3 downto 0) := (others => '0');
  signal mmio_core_req, mmio_core_grant : std_logic_vector(3 downto 0)
    := (others => '0');
  signal stalls_r : unsigned(31 downto 0) := (others => '0');
  signal mmio_lock_valid_r : std_logic := '0';
  signal mmio_lock_hart_r : natural range 0 to 3 := 0;
  signal dma_granted_r : std_logic := '0';
  signal dma_grant_write_r : std_logic := '0';
  signal dma_grant_line_r : std_logic_vector(63 downto 0)
    := (others => '0');
  signal soc_dma_ack : std_logic := '0';
  signal coh_state_r : std_logic_vector(7 downto 0) := (others=>'0');

  function is_mmio(addr : std_logic_vector(63 downto 0))
    return boolean is
  begin
    return unsigned(addr) >= x"0000000010000000"
       and unsigned(addr) <  x"0000000020000000";
  end function;
begin
  dma_addr_o <= dma_addr_s;
  dma_we_o   <= dma_we_s and dma_granted_r;
  dma_req_o  <= dma_req_s and dma_granted_r;
  soc_dma_ack <= dma_ack_i and dma_granted_r;
  mmio_stalls_o <= std_logic_vector(stalls_r);
  dbg_coh_req_o <= coh_req; dbg_coh_grant_o <= coh_grant;
  dbg_coh_install_ack_o <= coh_install_ack;
  dbg_coh_req_id_o <= coh_req_id;
  dbg_snoop_valid_o <= snoop_valid; dbg_snoop_ack_o <= snoop_ack;
  dbg_mmio_req_o <= mmio_core_req; dbg_mmio_grant_o <= mmio_core_grant;
  dbg_coh_state_o <= coh_state_r;
  dbg_coh_write_o <= coh_req_write;
  gen_dbg: for h in 0 to 3 generate
    dbg_coh_addr_o(64*h+63 downto 64*h) <= coh_req_addr(h);
    dbg_snoop_addr_o(64*h+63 downto 64*h) <= snoop_addr(h);
  end generate;
  mmio_conflicts_o <= std_logic_vector(conflicts_r);
  dbg_irq_o <= irq_ext & irq_timer & irq_sw;
  soc_rdata_o <= soc_bus_rdata;
  mmio_grant_o <= std_logic_vector(to_unsigned(mmio_grant, 2));
  snoop_flush_valid_o <= flush_valid;

  gen_harts : for h in 0 to 3 generate
    signal rst_h : std_logic;
  begin
    rst_h <= rst or not boot_release_i(h);
    gen_core : if h < N_HARTS generate
    core : entity work.f64_core
      generic map (
        RAM_SIZE_BYTES => RAM_SIZE_BYTES,
        RESET_PC => RESET_PC,
        HART_ID => h, COHERENT => true)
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
        dbg_reg_addr => dbg_reg_addr_i(5*h+4 downto 5*h),
        dbg_reg_data => dbg_reg_data_s(h),
        dbg_icache_hits => open, dbg_icache_misses => open,
        dbg_dcache_hits => open, dbg_dcache_misses => open,
        trace_valid => trace_valid_s(2*h+1 downto 2*h),
        trace_wide => trace_wide_s(2*h+1 downto 2*h),
        trace_pc0 => trace_pc0_s(h), trace_pc1 => trace_pc1_s(h),
        trace_rd0 => trace_rd0_s(h), trace_rd1 => trace_rd1_s(h),
        trace_val0 => trace_val0_s(h),
        trace_val1 => trace_val1_s(h),
        trace_mispredict => open, trace_mispredict_pc => open,
        trace_rob_full => open,
        store_commit_valid => store_commit_valid(h),
        store_commit_addr => store_commit_addr(h),
        snoop_valid => snoop_valid(h),
        snoop_addr => snoop_addr(h),
        snoop_share => snoop_share(h),
        snoop_ack => snoop_ack(h),
        coh_req_valid => coh_req(h),
        coh_req_write => coh_req_write(h),
        coh_req_addr => coh_req_addr(h),
        coh_req_id_o => coh_req_id(h),
        coh_install_ack_o => coh_install_ack(h),
        coh_grant_valid => coh_grant(h),
        coh_grant_state => coh_grant_state,
        mmio_req_o => mmio_core_req(h),
        mmio_grant_i => mmio_core_grant(h),
        mem_ready_i => mem_ready_i(h),
        mem_req_valid_o => mem_req_valid_o(h),
        mem_req_write_o => mem_req_write_o(h),
        mem_req_imem_o => mem_req_imem_o(h),
        snoop_flush_valid => flush_valid(h),
        snoop_flush_addr => flush_addr(h),
        snoop_flush_data => flush_data(h));
    else generate
      -- Absent hart: never requests, never a directory sharer,
      -- halted.  Synthesis removes the core entirely.
      imem_addr(h) <= (others => '0');
      dmem_addr(h) <= (others => '0');
      dmem_wdata(h) <= (others => '0');
      dmem_we(h) <= '0'; dmem_re(h) <= '0';
      dmem_size(h) <= (others => '0');
      dbg_pc_o(64*h+63 downto 64*h) <= (others => '0');
      halted_o(h) <= '1';
      dbg_cause_o(64*h+63 downto 64*h) <= (others => '0');
      store_commit_valid(h) <= '0';
      store_commit_addr(h) <= (others => '0');
      snoop_ack(h) <= '0';
      coh_req(h) <= '0'; coh_req_write(h) <= '0';
      coh_req_addr(h) <= (others => '0');
      coh_req_id(h) <= '0'; coh_install_ack(h) <= '0';
      mmio_core_req(h) <= '0';
      mem_req_valid_o(h) <= '0';
      mem_req_write_o(h) <= '0';
      mem_req_imem_o(h) <= '0';
      flush_valid(h) <= '0';
      flush_addr(h) <= (others => '0');
      flush_data(h) <= (others => '0');
      trace_valid_s(2*h+1 downto 2*h) <= "00";
      trace_wide_s(2*h+1 downto 2*h) <= "00";
      trace_pc0_s(h) <= (others => '0');
      trace_pc1_s(h) <= (others => '0');
      trace_rd0_s(h) <= (others => '0');
      trace_rd1_s(h) <= (others => '0');
      trace_val0_s(h) <= (others => '0');
      trace_val1_s(h) <= (others => '0');
      dbg_reg_data_s(h) <= (others => '0');
    end generate;
    trace_valid_o(2*h+1 downto 2*h)
      <= trace_valid_s(2*h+1 downto 2*h);
    trace_wide_o(2*h+1 downto 2*h)
      <= trace_wide_s(2*h+1 downto 2*h);
    trace_pc_o(128*h+63 downto 128*h) <= trace_pc0_s(h);
    trace_pc_o(128*h+127 downto 128*h+64) <= trace_pc1_s(h);
    trace_rd_o(16*h+7 downto 16*h) <= trace_rd0_s(h);
    trace_rd_o(16*h+15 downto 16*h+8) <= trace_rd1_s(h);
    trace_val_o(256*h+127 downto 256*h) <= trace_val0_s(h);
    trace_val_o(256*h+255 downto 256*h+128) <= trace_val1_s(h);
    store_commit_valid_o(h) <= store_commit_valid(h);
    store_commit_addr_o(64*h+63 downto 64*h)
      <= store_commit_addr(h);
    dbg_reg_data_o(64*h+63 downto 64*h) <= dbg_reg_data_s(h);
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

  -- MMIO grant lock: requesters stall in commit until granted;
  -- grant is held until the granted hart's SoC access cycle is
  -- observed, so simultaneous MMIO is serialised, never dropped.
  mmio_grant_gen : process(all)
    variable g : natural range 0 to 3;
    variable found : boolean;
  begin
    mmio_core_grant <= (others => '0');
    if mmio_lock_valid_r = '1' then
      mmio_core_grant(mmio_lock_hart_r) <= '1';
    else
      g := mmio_last; found := false;
      for d in 1 to 4 loop
        if not found
           and mmio_core_req((mmio_last + d) mod 4) = '1' then
          g := (mmio_last + d) mod 4; found := true;
        end if;
      end loop;
      if found then mmio_core_grant(g) <= '1'; end if;
    end if;
    -- SoC bus mux follows the actual access cycle (only the
    -- granted hart can produce one).
    g := 0; found := false;
    for h in 0 to 3 loop
      if not found and mmio_req(h) = '1' then
        g := h; found := true;
      end if;
    end loop;
    mmio_grant <= g;
    soc_bus_addr  <= dmem_addr(g);
    soc_bus_wdata <= dmem_wdata(g);
    soc_bus_size  <= dmem_size(g)(3 downto 0);
    if found then
      soc_bus_we <= dmem_we(g);
      soc_bus_re <= dmem_re(g);
    else
      soc_bus_we <= '0'; soc_bus_re <= '0';
    end if;
  end process;

  mmio_lock : process(clk)
    variable n : natural range 0 to 4;
  begin
    if rising_edge(clk) then
      if rst = '1' then
        conflicts_r <= (others => '0');
        stalls_r <= (others => '0');
        mmio_last <= 3;
        mmio_lock_valid_r <= '0';
      else
        n := 0;
        for h in 0 to 3 loop
          if mmio_req(h) = '1' then n := n + 1; end if;
          if mmio_core_req(h) = '1'
             and mmio_core_grant(h) = '0' then
            stalls_r <= stalls_r + 1;
          end if;
        end loop;
        if n > 1 then
          conflicts_r <= conflicts_r + (n - 1);  -- dropped: must stay 0
        end if;
        if mmio_lock_valid_r = '1' then
          if mmio_req(mmio_lock_hart_r) = '1' then
            mmio_lock_valid_r <= '0';
            mmio_last <= mmio_lock_hart_r;
          end if;
        else
          for h in 0 to 3 loop
            if mmio_core_grant(h) = '1'
               and mmio_core_req(h) = '1' then
              mmio_lock_valid_r <= '1';
              mmio_lock_hart_r <= h;
            end if;
          end loop;
        end if;
      end if;
    end if;
  end process;

  -- C2 MESI directory fabric.  One transaction serialised to
  -- completion: snoop share/invalidate targets, collect acks
  -- (dirty flushes land in external RAM on the ack cycle),
  -- wait a land cycle, then grant.  Directory is direct-mapped
  -- by line index; a tag conflict first invalidates/flushes
  -- the resident line.  Present bits may be stale after clean
  -- eviction/CACHE ops -- extra snoops ack with no copy, which
  -- is safe and keeps E grants conservative.
  coh_fabric : process(clk)
    type dir_entry_t is record
      valid   : boolean;
      tag     : std_logic_vector(63 downto 0);
      sharers : std_logic_vector(3 downto 0);
      owner_v : boolean;
      owner   : natural range 0 to 3;
    end record;
    type dir_t is array (0 to 8191) of dir_entry_t;
    variable dir_v : dir_t := (others =>
      (valid => false, tag => (others => '0'),
       sharers => (others => '0'), owner_v => false, owner => 0));
    variable state_v : natural range 0 to 4 := 0;  -- idle/snoop/land/drop/install
    variable evict_v : boolean := false;
    variable req_hart_v : natural range 0 to 4 := 0;  -- 4 = DMA
    variable req_write_v : boolean := false;
    variable req_addr_v : std_logic_vector(63 downto 0)
      := (others => '0');
    variable targets_v : std_logic_vector(3 downto 0)
      := (others => '0');
    variable acked_v : std_logic_vector(3 downto 0)
      := (others => '0');
    variable share_v : boolean := false;
    variable grant_state_v : std_logic_vector(1 downto 0) := "01";
    variable was_evict_v : boolean := false;
    variable req_id_v : std_logic := '0';
    variable last_v : natural range 0 to 4 := 4;
    variable idx_v : natural range 0 to 8191;
    variable ent_v : dir_entry_t;
    variable sel_v : integer range -1 to 4;
    variable cand_write : boolean;
    variable cand_addr : std_logic_vector(63 downto 0);
  begin
    if rising_edge(clk) then
      if rst = '1' then
        state_v := 0; evict_v := false; last_v := 4;
        dir_v := (others =>
          (valid => false, tag => (others => '0'),
           sharers => (others => '0'),
           owner_v => false, owner => 0));
        snoop_valid <= (others => '0');
        snoop_share <= (others => '0');
        coh_grant <= (others => '0');
        dma_granted_r <= '0';
      else
        coh_grant <= (others => '0');
        -- DMA grant held while request/line/mode unchanged.
        if dma_granted_r = '1'
           and (dma_req_s = '0'
                or (dma_addr_s(63 downto 5)
                    /= dma_grant_line_r(63 downto 5))
                or (dma_we_s = '1'
                    and dma_grant_write_r = '0')) then
          dma_granted_r <= '0';
        end if;
        case state_v is
          when 0 =>
            snoop_valid <= (others => '0');
            snoop_share <= (others => '0');
            sel_v := -1;
            for d in 1 to 5 loop
              if sel_v = -1 then
                if ((last_v + d) mod 5) = 4 then
                  if dma_req_s = '1'
                     and not (dma_granted_r = '1'
                              and dma_addr_s(63 downto 5)
                                  = dma_grant_line_r(63 downto 5)
                              and (dma_we_s = '0'
                                   or dma_grant_write_r = '1'))
                  then
                    sel_v := 4;
                  end if;
                elsif coh_req((last_v + d) mod 5) = '1' then
                  sel_v := (last_v + d) mod 5;
                end if;
              end if;
            end loop;
            if sel_v /= -1 then
              req_hart_v := sel_v;
              if sel_v = 4 then
                cand_write := dma_we_s = '1';
                cand_addr := dma_addr_s(63 downto 5) & "00000";
              else
                cand_write := coh_req_write(sel_v) = '1';
                cand_addr := coh_req_addr(sel_v)(63 downto 5)
                             & "00000";
              end if;
              req_write_v := cand_write;
              if sel_v /= 4 then req_id_v := coh_req_id(sel_v); end if;
              req_addr_v := cand_addr;
              idx_v := to_integer(unsigned(cand_addr(17 downto 5)));
              ent_v := dir_v(idx_v);
              if ent_v.valid and ent_v.tag /= cand_addr
                 and (ent_v.sharers /= "0000" or ent_v.owner_v) then
                evict_v := true;
                share_v := false;
                targets_v := ent_v.sharers;
                if ent_v.owner_v then
                  targets_v(ent_v.owner) := '1';
                end if;
                acked_v := (others => '0');
                for h in 0 to 3 loop
                  snoop_valid(h) <= targets_v(h);
                  snoop_share(h) <= '0';
                  snoop_addr(h) <= ent_v.tag;
                end loop;
                state_v := 1;
              else
                evict_v := false;
                if ent_v.valid and ent_v.tag = cand_addr then
                  targets_v := ent_v.sharers;
                  if ent_v.owner_v then
                    targets_v(ent_v.owner) := '1';
                  end if;
                else
                  targets_v := (others => '0');
                  ent_v := (valid => true, tag => cand_addr,
                            sharers => (others => '0'),
                            owner_v => false, owner => 0);
                  dir_v(idx_v) := ent_v;
                end if;
                if sel_v /= 4 then
                  targets_v(sel_v) := '0';
                end if;
                if cand_write then
                  share_v := false;
                  grant_state_v := "11";
                else
                  share_v := true;
                  if targets_v = "0000" and sel_v /= 4 then
                    grant_state_v := "10";  -- E
                  else
                    grant_state_v := "01";  -- S
                  end if;
                  -- BusRd only needs to snoop a dirty owner;
                  -- clean sharers may keep their copies.
                  if ent_v.owner_v
                     and (sel_v = 4 or ent_v.owner /= sel_v) then
                    targets_v := (others => '0');
                    targets_v(ent_v.owner) := '1';
                  else
                    targets_v := (others => '0');
                  end if;
                end if;
                acked_v := (others => '0');
                if targets_v = "0000" then
                  state_v := 2;
                else
                  for h in 0 to 3 loop
                    snoop_valid(h) <= targets_v(h);
                    if share_v then snoop_share(h) <= '1';
                    else snoop_share(h) <= '0'; end if;
                    snoop_addr(h) <= cand_addr;
                  end loop;
                  state_v := 1;
                end if;
              end if;
            end if;
          when 1 =>
            for h in 0 to 3 loop
              if snoop_ack(h) = '1' then
                acked_v(h) := '1';
              end if;
            end loop;
            if (targets_v and not acked_v) = "0000" then
              snoop_valid <= (others => '0');
              snoop_share <= (others => '0');
              state_v := 2;  -- flush landed on ack edge; grant now
            else
              for h in 0 to 3 loop
                snoop_valid(h) <= targets_v(h) and not acked_v(h);
              end loop;
            end if;
          when 3 =>  -- wait requester drops req after grant
            if coh_req(req_hart_v) = '0'
               or coh_req_id(req_hart_v) /= req_id_v then
              state_v := 4;
            end if;
          when 4 =>  -- ownership held until fill/store installs
            if coh_install_ack(req_hart_v) = '1' then
              state_v := 0;
            end if;
          when others =>  -- land/grant cycle
            idx_v := to_integer(unsigned(req_addr_v(17 downto 5)));
            ent_v := dir_v(idx_v);
            was_evict_v := evict_v;
            if evict_v then
              dir_v(idx_v) := (valid => false,
                               tag => (others => '0'),
                               sharers => (others => '0'),
                               owner_v => false, owner => 0);
              evict_v := false;
            else
              ent_v.valid := true;
              ent_v.tag := req_addr_v;
              if req_hart_v = 4 then
                if req_write_v then
                  ent_v.sharers := (others => '0');
                  ent_v.owner_v := false;
                else
                  ent_v.owner_v := false;
                end if;
                dma_granted_r <= '1';
                dma_grant_write_r <= '1' when req_write_v else '0';
                dma_grant_line_r <= req_addr_v;
              elsif req_write_v then
                ent_v.sharers := (others => '0');
                ent_v.sharers(req_hart_v) := '1';
                ent_v.owner_v := true;
                ent_v.owner := req_hart_v;
                coh_grant(req_hart_v) <= '1';
                coh_grant_state <= grant_state_v;
              else
                ent_v.sharers(req_hart_v) := '1';
                if grant_state_v = "10" then
                  ent_v.owner_v := true;
                  ent_v.owner := req_hart_v;
                elsif ent_v.owner_v
                      and ent_v.owner /= req_hart_v then
                  ent_v.owner_v := false;
                end if;
                coh_grant(req_hart_v) <= '1';
                coh_grant_state <= grant_state_v;
              end if;
              dir_v(idx_v) := ent_v;
              last_v := req_hart_v;
            end if;
            if was_evict_v or req_hart_v = 4 then
              state_v := 0;
            else
              state_v := 3;
            end if;
        end case;
        coh_state_r <= std_logic_vector(to_unsigned(state_v,4))
                       & std_logic_vector(to_unsigned(req_hart_v,4));
      end if;
    end if;
  end process;

  soc : entity work.f64_soc
    generic map (RAM_SIZE_BYTES => RAM_SIZE_BYTES,
                   CLK_FREQ_HZ => CLK_FREQ_HZ,
                   INCLUDE_ACCEL => INCLUDE_ACCEL)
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
      dma_rdata => dma_rdata_i, dma_ack => soc_dma_ack);
end architecture rtl;
