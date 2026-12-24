-- tb_quad_trace: quad RTL exact-trace capture for
-- tools/multihart_diff.py.  Same RAM/fabric model as
-- tb_quad_litmus (multiport combinational read, snoop flushes
-- and DMA writes land in RAM), plus:
--   * deterministic scheduler knob: hart h leaves reset
--     RELh cycles after reset deasserts (release-delay
--     interleavings, seeded by the Python harness);
--   * TRACE_FILE: one line per registered commit
--     "C cycle hart slot pc rd value128", per store-commit
--     "S cycle hart addr", per external RAM write landing
--     "W cycle hart addr size data64" (dmem_we beats:
--     writebacks/MMIO-window excluded by addr range check in
--     the harness) and per snoop flush landing
--     "F cycle hart addr data256".  Falling-edge sample:
--     trace/store-commit ports are registered.
--   * STATE_FILE: HALTED/CYCLES/MMIO_CONFLICTS, per-hart
--     PC/CAUSE, all 32 GPRs per hart via the debug reg port,
--     and RAM words "M addr value64" for [DUMP_LO, DUMP_HI).
-- Final RAM is architectural only for lines the program
-- CACHE-cleaned before halt (dirty lines otherwise stay in
-- the caches); the harness programs guarantee that.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_quad_trace is
  generic (PROG_FILE : string := "quad_prog.hex";
           TRACE_FILE : string := "quad_trace.txt";
           STATE_FILE : string := "quad_state.txt";
           MAX_CYCLES : natural := 300000;
           REL0 : natural := 0; REL1 : natural := 0;
           REL2 : natural := 0; REL3 : natural := 0;
           DUMP_LO : natural := 65536;
           DUMP_HI : natural := 98304);
end entity;

architecture sim of tb_quad_trace is
  constant RAM_BYTES : natural := 262144;
  type ram_t is array (0 to RAM_BYTES-1)
    of std_logic_vector(7 downto 0);
  type ram_pt is protected
    procedure write_byte(addr : natural;
                         data : std_logic_vector(7 downto 0));
    impure function read_byte(addr : natural)
      return std_logic_vector;
  end protected;
  type ram_pt is protected body
    variable mem : ram_t := (others => (others => '0'));
    procedure write_byte(addr : natural;
                         data : std_logic_vector(7 downto 0)) is
    begin
      mem(addr) := data;
    end procedure;
    impure function read_byte(addr : natural)
      return std_logic_vector is
    begin
      return mem(addr);
    end function;
  end protected body;
  shared variable ram : ram_pt;
  signal ram_version : natural := 0;
  signal clk, rst : std_logic := '0';
  signal boot_release : std_logic_vector(3 downto 0) := "0000";
  signal imem_addr, dmem_addr, dmem_wdata, dmem_rdata
    : std_logic_vector(255 downto 0) := (others => '0');
  signal imem_data : std_logic_vector(127 downto 0) := (others => '0');
  signal dmem_we, dmem_re : std_logic_vector(3 downto 0) := (others => '0');
  signal dmem_size : std_logic_vector(15 downto 0) := (others => '0');
  signal flush_valid : std_logic_vector(3 downto 0) := (others => '0');
  signal flush_addr : std_logic_vector(255 downto 0) := (others => '0');
  signal flush_data : std_logic_vector(1023 downto 0) := (others => '0');
  signal halted : std_logic_vector(3 downto 0) := (others => '0');
  signal dbg_pc, dbg_cause : std_logic_vector(255 downto 0) := (others => '0');
  signal mmio_conflicts : std_logic_vector(31 downto 0) := (others => '0');
  signal soc_rdata : std_logic_vector(63 downto 0) := (others => '0');
  signal mmio_grant : std_logic_vector(1 downto 0) := (others => '0');
  signal dbg_coh_req, dbg_coh_grant, dbg_snoop_valid, dbg_snoop_ack, dbg_mmio_req, dbg_mmio_grant : std_logic_vector(3 downto 0);
  signal dbg_coh_state : std_logic_vector(7 downto 0);
  signal dbg_coh_addr, dbg_snoop_addr : std_logic_vector(255 downto 0);
  signal dbg_coh_write : std_logic_vector(3 downto 0);
  signal gpio_out, gpio_oe : std_logic_vector(31 downto 0);
  signal sd_cs_n, sd_sck, sd_mosi : std_logic;
  signal ps2_kbd_tx_data, ps2_mouse_tx_data
    : std_logic_vector(7 downto 0);
  signal ps2_kbd_tx_valid, ps2_mouse_tx_valid : std_logic;
  signal fb_addr, rom_fetch_addr : std_logic_vector(63 downto 0);
  signal rom_fetch_data : std_logic_vector(31 downto 0);
  signal eth_tx_data : std_logic_vector(7 downto 0);
  signal eth_tx_valid, eth_tx_last : std_logic;
  signal aud_data : std_logic_vector(31 downto 0);
  signal aud_valid : std_logic;
  signal aud_len : std_logic_vector(2 downto 0);
  signal dma_addr : std_logic_vector(63 downto 0) := (others => '0');
  signal dma_wdata, dma_rdata : std_logic_vector(31 downto 0) := (others => '0');
  signal dma_we, dma_req, dma_ack : std_logic := '0';
  signal done : boolean := false;
  signal trace_valid, trace_wide : std_logic_vector(7 downto 0);
  signal trace_pc : std_logic_vector(511 downto 0);
  signal trace_rd : std_logic_vector(63 downto 0);
  signal trace_val : std_logic_vector(1023 downto 0);
  signal store_commit_valid : std_logic_vector(3 downto 0);
  signal store_commit_addr : std_logic_vector(255 downto 0);
  signal dbg_reg_addr : std_logic_vector(19 downto 0)
    := (others => '0');
  signal dbg_reg_data : std_logic_vector(255 downto 0);
  signal dbg_coh_install_ack, dbg_coh_req_id
    : std_logic_vector(3 downto 0);
  signal cycle_count : natural := 0;
begin
  dut : entity work.f64_quad_top
    generic map (RAM_SIZE_BYTES => RAM_BYTES, RESET_PC => 0)
    port map (
      clk => clk, rst => rst, boot_release_i => boot_release,
      imem_addr_o => imem_addr, imem_data_i => imem_data,
      dmem_addr_o => dmem_addr, dmem_wdata_o => dmem_wdata,
      dmem_rdata_i => dmem_rdata, dmem_we_o => dmem_we,
      dmem_re_o => dmem_re, dmem_size_o => dmem_size,
      snoop_flush_valid_o => flush_valid,
      snoop_flush_addr_o => flush_addr,
      snoop_flush_data_o => flush_data,
      halted_o => halted, dbg_pc_o => dbg_pc,
      dbg_cause_o => dbg_cause,
      mmio_conflicts_o => mmio_conflicts,
      mmio_stalls_o => open,
      dbg_coh_req_o => dbg_coh_req, dbg_coh_grant_o => dbg_coh_grant,
      dbg_snoop_valid_o => dbg_snoop_valid, dbg_snoop_ack_o => dbg_snoop_ack,
      dbg_mmio_req_o => dbg_mmio_req, dbg_mmio_grant_o => dbg_mmio_grant,
      dbg_coh_state_o => dbg_coh_state,
      dbg_coh_addr_o => dbg_coh_addr, dbg_coh_write_o => dbg_coh_write,
      dbg_snoop_addr_o => dbg_snoop_addr,
      soc_rdata_o => soc_rdata, mmio_grant_o => mmio_grant,
      uart_rx_ready_i => '0',
      gpio_in_i => (others => '0'),
      gpio_out_o => gpio_out, gpio_oe_o => gpio_oe,
      sd_cs_n_o => sd_cs_n, sd_sck_o => sd_sck,
      sd_mosi_o => sd_mosi, sd_miso_i => '1',
      ps2_kbd_rx_data_i => (others => '0'),
      ps2_kbd_rx_valid_i => '0',
      ps2_mouse_rx_data_i => (others => '0'),
      ps2_mouse_rx_valid_i => '0',
      ps2_kbd_tx_data_o => ps2_kbd_tx_data,
      ps2_kbd_tx_valid_o => ps2_kbd_tx_valid,
      ps2_mouse_tx_data_o => ps2_mouse_tx_data,
      ps2_mouse_tx_valid_o => ps2_mouse_tx_valid,
      fb_addr_o => fb_addr, fb_data_i => (others => '0'),
      rom_fetch_addr_i => rom_fetch_addr,
      rom_fetch_data_o => rom_fetch_data,
      eth_link_up_i => '0',
      eth_rx_data_i => (others => '0'),
      eth_rx_valid_i => '0', eth_rx_last_i => '0',
      eth_tx_data_o => eth_tx_data,
      eth_tx_valid_o => eth_tx_valid,
      eth_tx_last_o => eth_tx_last,
      aud_data_o => aud_data, aud_valid_o => aud_valid,
      aud_len_o => aud_len,
      dma_addr_o => dma_addr, dma_wdata_o => dma_wdata,
      dma_we_o => dma_we, dma_req_o => dma_req,
      dma_rdata_i => dma_rdata, dma_ack_i => dma_ack,
      trace_valid_o => trace_valid, trace_wide_o => trace_wide,
      trace_pc_o => trace_pc, trace_rd_o => trace_rd,
      trace_val_o => trace_val,
      store_commit_valid_o => store_commit_valid,
      store_commit_addr_o => store_commit_addr,
      dbg_coh_install_ack_o => dbg_coh_install_ack,
      dbg_coh_req_id_o => dbg_coh_req_id,
      dbg_reg_addr_i => dbg_reg_addr,
      dbg_reg_data_o => dbg_reg_data);
  rom_fetch_addr <= imem_addr(63 downto 0);

  reads : process(imem_addr, dmem_addr, mmio_grant, soc_rdata,
                  dma_addr, ram_version)
    variable a : unsigned(63 downto 0);
    variable v : std_logic_vector(63 downto 0);
  begin
    for h in 0 to 3 loop
      a := unsigned(imem_addr(h*64+63 downto h*64));
      if is_x(imem_addr(h*64+63 downto h*64)) then
        imem_data(h*32+31 downto h*32) <= (others => '0');
      elsif a <= RAM_BYTES - 4 then
        imem_data(h*32+31 downto h*32) <=
          ram.read_byte(to_integer(a)+3) & ram.read_byte(to_integer(a)+2)
          & ram.read_byte(to_integer(a)+1) & ram.read_byte(to_integer(a));
      else
        imem_data(h*32+31 downto h*32) <= (others => '0');
      end if;
      a := unsigned(dmem_addr(h*64+63 downto h*64));
      v := (others => '0');
      if is_x(dmem_addr(h*64+63 downto h*64)) then
        a := (others => '1');
      end if;
      if a >= x"0000000010000000"
         and a < x"0000000020000000" then
        if to_integer(unsigned(mmio_grant)) = h then
          v := soc_rdata;
        end if;
      elsif a < RAM_BYTES then
        for i in 0 to 7 loop
          if to_integer(a) + i < RAM_BYTES then
            v(i*8+7 downto i*8) := ram.read_byte(to_integer(a)+i);
          end if;
        end loop;
      end if;
      dmem_rdata(h*64+63 downto h*64) <= v;
    end loop;
    if is_x(dma_addr) then
      a := (others => '1');
    else
      a := unsigned(dma_addr) and x"FFFFFFFFFFFFFFFC";
    end if;
    dma_rdata <= (others => '0');
    if a <= RAM_BYTES - 4 then
      for i in 0 to 3 loop
        dma_rdata(i*8+7 downto i*8) <= ram.read_byte(to_integer(a)+i);
      end loop;
    end if;
  end process;

  writes : process(clk)
    variable a : unsigned(63 downto 0);
    variable sz : natural;
  begin
    if rising_edge(clk) then
      dma_ack <= dma_req;
      for h in 0 to 3 loop
        a := unsigned(dmem_addr(h*64+63 downto h*64));
        sz := to_integer(unsigned(
          dmem_size(h*4+3 downto h*4)));
        if dmem_we(h) = '1' and a < RAM_BYTES then
          for i in 0 to 7 loop
            if i < sz and to_integer(a)+i < RAM_BYTES then
              ram.write_byte(to_integer(a)+i,
                dmem_wdata(h*64+i*8+7 downto h*64+i*8));
            end if;
          end loop;
          ram_version <= ram_version + 1;
        end if;
        if flush_valid(h) = '1' then
          a := unsigned(flush_addr(h*64+63 downto h*64));
          if a <= RAM_BYTES - 32 then
            for i in 0 to 31 loop
              ram.write_byte(to_integer(a)+i,
                flush_data(h*256+i*8+7 downto h*256+i*8));
            end loop;
            ram_version <= ram_version + 1;
          end if;
        end if;
      end loop;
      if dma_req = '1' and dma_we = '1'
         and unsigned(dma_addr) <= RAM_BYTES - 4 then
        for i in 0 to 3 loop
          ram.write_byte(to_integer(unsigned(dma_addr))+i,
            dma_wdata(i*8+7 downto i*8));
        end loop;
        ram_version <= ram_version + 1;
      end if;
    end if;
  end process;

  -- Cycle counter + exact trace writer.  Registered trace /
  -- store-commit ports are sampled on the falling edge (stable,
  -- including the final halt cycle); external write beats are
  -- the values the writes process lands on the next rising
  -- edge, sampled here in the same cycle they are driven.
  cycle_p : process(clk)
  begin
    if rising_edge(clk) then
      if rst = '1' then
        cycle_count <= 0;
      else
        cycle_count <= cycle_count + 1;
      end if;
    end if;
  end process;

  trace_writer : process(clk)
    file tf : text open write_mode is TRACE_FILE;
    variable l : line;
  begin
    if falling_edge(clk) and rst = '0' then
      for h in 0 to 3 loop
        for slot in 0 to 1 loop
          if trace_valid(2*h+slot) = '1' then
            write(l, string'("C ")
              & integer'image(cycle_count) & " "
              & integer'image(h) & " "
              & integer'image(slot) & " "
              & to_hstring(trace_pc(
                  128*h+64*slot+63 downto 128*h+64*slot)) & " "
              & integer'image(to_integer(signed(trace_rd(
                  16*h+8*slot+7 downto 16*h+8*slot)))) & " "
              & to_hstring(trace_val(
                  256*h+128*slot+127 downto 256*h+128*slot)));
            writeline(tf, l);
          end if;
        end loop;
        if store_commit_valid(h) = '1' then
          write(l, string'("S ")
            & integer'image(cycle_count) & " "
            & integer'image(h) & " "
            & to_hstring(store_commit_addr(
                64*h+63 downto 64*h)));
          writeline(tf, l);
        end if;
        if dmem_we(h) = '1' then
          write(l, string'("W ")
            & integer'image(cycle_count) & " "
            & integer'image(h) & " "
            & to_hstring(dmem_addr(64*h+63 downto 64*h)) & " "
            & integer'image(to_integer(unsigned(
                dmem_size(4*h+3 downto 4*h)))) & " "
            & to_hstring(dmem_wdata(64*h+63 downto 64*h)));
          writeline(tf, l);
        end if;
        if flush_valid(h) = '1' then
          write(l, string'("F ")
            & integer'image(cycle_count) & " "
            & integer'image(h) & " "
            & to_hstring(flush_addr(64*h+63 downto 64*h)) & " "
            & to_hstring(flush_data(256*h+255 downto 256*h)));
          writeline(tf, l);
        end if;
      end loop;
      if dma_req = '1' and dma_we = '1' then
        write(l, string'("D ")
          & integer'image(cycle_count) & " "
          & to_hstring(dma_addr) & " "
          & to_hstring(dma_wdata));
        writeline(tf, l);
      end if;
    end if;
  end process;

  clk_gen : process
  begin
    while not done loop
      clk <= '0'; wait for 5 ns;
      clk <= '1'; wait for 5 ns;
    end loop;
    wait;
  end process;

  stim : process
    file pf : text open read_mode is PROG_FILE;
    file sf : text open write_mode is STATE_FILE;
    variable l : line;
    variable word : std_logic_vector(31 downto 0);
    variable idx : natural := 0;
    variable cycles : natural := 0;
    type rel_t is array (0 to 3) of natural;
    constant REL : rel_t := (REL0, REL1, REL2, REL3);
    impure function ram64(addr : natural)
      return std_logic_vector is
      variable v : std_logic_vector(63 downto 0);
    begin
      for i in 0 to 7 loop
        v(i*8+7 downto i*8) := ram.read_byte(addr+i);
      end loop;
      return v;
    end function;
  begin
    while not endfile(pf) loop
      readline(pf, l);
      if l'length > 0 then
        hread(l, word);
        for i in 0 to 3 loop
          ram.write_byte(idx*4+i, word(i*8+7 downto i*8));
        end loop;
        idx := idx + 1;
      end if;
    end loop;
    rst <= '1';
    boot_release <= "0000";
    wait for 100 ns;
    rst <= '0';
    -- Deterministic scheduler: release hart h at cycle RELh.
    while halted /= "1111" and cycles < MAX_CYCLES loop
      for h in 0 to 3 loop
        if cycles >= REL(h) then
          boot_release(h) <= '1';
        end if;
      end loop;
      wait until rising_edge(clk);
      cycles := cycles + 1;
    end loop;
    boot_release <= "1111";
    wait for 100 ns;
    write(l, string'("HALTED ") & to_string(halted));
    writeline(sf, l);
    write(l, string'("CYCLES ") & integer'image(cycles));
    writeline(sf, l);
    write(l, string'("COH_STATE ") & to_hstring(dbg_coh_state)
      & " REQ " & to_string(dbg_coh_req)
      & " GRANT " & to_string(dbg_coh_grant)
      & " SNOOP " & to_string(dbg_snoop_valid)
      & " ACK " & to_string(dbg_snoop_ack)
      & " INSTALL_ACK " & to_string(dbg_coh_install_ack)
      & " REQ_ID " & to_string(dbg_coh_req_id)
      & " MMIO_REQ " & to_string(dbg_mmio_req)
      & " MMIO_GRANT " & to_string(dbg_mmio_grant));
    writeline(sf, l);
    write(l, string'("MMIO_CONFLICTS ")
      & to_hstring(mmio_conflicts));
    writeline(sf, l);
    for h in 0 to 3 loop
      write(l, string'("PC ") & integer'image(h) & " "
        & to_hstring(dbg_pc(64*h+63 downto 64*h)));
      writeline(sf, l);
      write(l, string'("CAUSE ") & integer'image(h) & " "
        & to_hstring(dbg_cause(64*h+63 downto 64*h)));
      writeline(sf, l);
    end loop;
    for r in 0 to 31 loop
      for h in 0 to 3 loop
        dbg_reg_addr(5*h+4 downto 5*h)
          <= std_logic_vector(to_unsigned(r, 5));
      end loop;
      wait for 1 ns;
      for h in 0 to 3 loop
        write(l, string'("REG ") & integer'image(h) & " "
          & integer'image(r) & " "
          & to_hstring(dbg_reg_data(64*h+63 downto 64*h)));
        writeline(sf, l);
      end loop;
    end loop;
    idx := DUMP_LO;
    while idx + 8 <= DUMP_HI loop
      write(l, string'("M ")
        & to_hstring(std_logic_vector(to_unsigned(idx, 64)))
        & " " & to_hstring(ram64(idx)));
      writeline(sf, l);
      idx := idx + 8;
    end loop;
    if halted = "1111" and mmio_conflicts = x"00000000" then
      report "TB_QUAD_TRACE PASS cycles=" & integer'image(cycles);
    else
      report "TB_QUAD_TRACE FAIL halted=" & to_string(halted)
        & " cycles=" & integer'image(cycles)
        & " mmio_conflicts=" & to_hstring(mmio_conflicts)
        severity failure;
    end if;
    done <= true;
    wait;
  end process;
end architecture;
