-- tb_quad_top: four f64_core harts + one f64_soc (shared
-- inference + blitter) in simulation.  Program image is a hex
-- word file written by tools/run_quad_tb.py (same image all
-- harts; hartid CSR distinguishes them).  Checks RAM results,
-- all-halted, cause 3, zero MMIO conflicts.  RAM is byte
-- addressed, multiport combinational read (simulation only);
-- snoop flushes and DMA writes land here.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_quad_top is
  generic (PROG_FILE : string := "quad_prog.hex";
           MAX_CYCLES : natural := 300000;
           RELEASE_ALL : boolean := true;
           COH_TRACE : boolean := false;
           MEM_WAIT_CYCLES : natural := 0;
           LITTLE_MASK : natural := 0);
end entity;

architecture sim of tb_quad_top is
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
  signal mem_ready, mem_req_valid, mem_req_write, mem_req_imem
    : std_logic_vector(3 downto 0) := (others => '0');
  type wait_arr is array (0 to 3) of natural;
  signal mem_wait_r : wait_arr := (others => 0);
  signal dma_wait_r : natural := 0;
  signal done : boolean := false;
begin
  dut : entity work.f64_quad_top
    generic map (RAM_SIZE_BYTES => RAM_BYTES, RESET_PC => 0,
                   LITTLE_MASK => LITTLE_MASK)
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
      mem_ready_i => mem_ready,
      mem_req_valid_o => mem_req_valid,
      mem_req_write_o => mem_req_write,
      mem_req_imem_o => mem_req_imem);
  -- Wait-state model: RAM beats held MEM_WAIT_CYCLES, MMIO beats
  -- ready immediately (grant lock serialises them).  RAM writes
  -- and DMA writes land only in the ready/ack cycle.
  gen_ready : for h in 0 to 3 generate
    signal req_addr_h : std_logic_vector(63 downto 0);
  begin
    req_addr_h <= imem_addr(h*64+63 downto h*64)
      when mem_req_imem(h) = '1'
      else dmem_addr(h*64+63 downto h*64);
    mem_ready(h) <= '1' when mem_req_valid(h) = '0'
      or unsigned(req_addr_h) >= RAM_BYTES
      or mem_wait_r(h) >= MEM_WAIT_CYCLES else '0';
  end generate;
  wait_proc : process(clk)
  begin
    if rising_edge(clk) then
      for h in 0 to 3 loop
        if rst = '1' or mem_req_valid(h) = '0'
           or mem_ready(h) = '1' then
          mem_wait_r(h) <= 0;
        else
          mem_wait_r(h) <= mem_wait_r(h) + 1;
        end if;
      end loop;
    end if;
  end process;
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
      if rst = '1' or dma_req = '0' then
        dma_ack <= '0'; dma_wait_r <= 0;
      elsif dma_wait_r >= MEM_WAIT_CYCLES then
        dma_ack <= '1'; dma_wait_r <= 0;
      else
        dma_ack <= '0'; dma_wait_r <= dma_wait_r + 1;
      end if;
      for h in 0 to 3 loop
        a := unsigned(dmem_addr(h*64+63 downto h*64));
        sz := to_integer(unsigned(
          dmem_size(h*4+3 downto h*4)));
        if dmem_we(h) = '1' and mem_ready(h) = '1'
           and a < RAM_BYTES then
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
      if dma_ack = '1' and dma_req = '1' and dma_we = '1'
         and unsigned(dma_addr) <= RAM_BYTES - 4 then
        for i in 0 to 3 loop
          ram.write_byte(to_integer(unsigned(dma_addr))+i,
            dma_wdata(i*8+7 downto i*8));
        end loop;
        ram_version <= ram_version + 1;
      end if;
    end if;
  end process;

  coh_trace_p : process(clk)
  begin
    if rising_edge(clk) and COH_TRACE then
      for h in 0 to 3 loop
        if dbg_coh_grant(h) = '1' then
          report "COH grant hart=" & integer'image(h)
            & " write=" & to_string(dbg_coh_write(h))
            & " addr=" & to_hstring(dbg_coh_addr(64*h+63 downto 64*h));
        end if;
        if dbg_snoop_ack(h) = '1' then
          report "COH ack hart=" & integer'image(h)
            & " addr=" & to_hstring(dbg_snoop_addr(64*h+63 downto 64*h))
            & " flush=" & to_string(flush_valid(h))
            & " faddr=" & to_hstring(flush_addr(h*64+63 downto h*64))
            & " fdata=" & to_hstring(flush_data(h*256+63 downto h*256));
        end if;
      end loop;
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
    variable l : line;
    variable word : std_logic_vector(31 downto 0);
    variable idx : natural := 0;
    variable cycles : natural := 0;
    variable checks, fails : natural := 0;
    procedure check(cond : boolean; msg : string) is
    begin
      checks := checks + 1;
      if not cond then
        fails := fails + 1;
        report "FAIL " & msg severity error;
      end if;
    end procedure;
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
    wait for 100 ns;
    rst <= '0';
    boot_release <= "0001";
    wait for 200 ns;
    if RELEASE_ALL then boot_release <= "1111"; end if;
    while halted /= "1111" and cycles < MAX_CYCLES loop
      wait until rising_edge(clk);
      cycles := cycles + 1;
      if cycles mod 10000 = 0 then
        report "quad progress cycles=" & integer'image(cycles)
          & " halted=" & to_string(halted)
          & " pc0=" & to_hstring(dbg_pc(63 downto 0))
          & " pc1=" & to_hstring(dbg_pc(127 downto 64))
          & " pc2=" & to_hstring(dbg_pc(191 downto 128))
          & " pc3=" & to_hstring(dbg_pc(255 downto 192))
          & " coh_req=" & to_string(dbg_coh_req)
          & " grant=" & to_string(dbg_coh_grant)
          & " snoop=" & to_string(dbg_snoop_valid)
          & " ack=" & to_string(dbg_snoop_ack)
          & " mmio_req=" & to_string(dbg_mmio_req)
          & " mmio_grant=" & to_string(dbg_mmio_grant)
          & " coh_state=" & to_hstring(dbg_coh_state);
      end if;
    end loop;
    wait for 100 ns;
    check(halted = "1111",
          "all four harts halted, got " & to_string(halted)
          & " cycles=" & integer'image(cycles));
    for h in 0 to 3 loop
      check(dbg_cause(h*64+63 downto h*64)
            = x"0000000000000003", "hart cause 3");
      check(ram64(16#11000# + h*16#40#)
            = std_logic_vector(to_unsigned(16#A000# + h, 64)),
            "hart result slot");
      check(ram64(16#15000# + h*16#40#)
            = x"0000000000000001", "hart done slot");
    end loop;
    check(ram64(16#16100#) = x"0000000000000004",
          "AMO counter = 4 got " & to_hstring(ram64(16#16100#)));
    check(ram64(16#16108#) = x"0000000000000004", "turn = 4 got " & to_hstring(ram64(16#16108#)));
    check(ram64(16#16000#) = x"000000000000001D",
          "inference C[0,0]=29 got " & to_hstring(ram64(16#16000#)));
    check(ram64(16#16008#) = x"0000004D00000000",
          "inference C row1 packed 0,77");
    check(ram64(16#16010#) = x"0000000000000001",
          "inference completed = 1");
    check(ram64(16#16018#) = x"FFFFFFFF" & x"FF112233",
          "blitter fill pixel got " & to_hstring(ram64(16#16018#)));
    check(mmio_conflicts = x"00000000",
          "MMIO conflicts = 0, got " &
          integer'image(to_integer(unsigned(mmio_conflicts))));
    if fails = 0 then
      report "TB_QUAD_TOP PASS checks=" & integer'image(checks)
        & " cycles=" & integer'image(cycles);
    else
      report "TB_QUAD_TOP FAIL fails=" & integer'image(fails)
        severity failure;
    end if;
    done <= true;
    wait;
  end process;
end architecture;
