-- tb_little_core: single f64_little_core against combinational
-- RAM + a minimal MMIO stub (UART TX capture / status, generic
-- MMIO storage window).  Program hex loaded at 0, RESET_PC=0.
-- Dumps regs/pc/cause/halted/cycles/UART/cache stats to
-- OUTPUT_FILE and the commit trace (slot 0, OOO format) to
-- TRACE_FILE for golden-model comparison in
-- tools/run_little_tb.py.  MEM_WAIT_CYCLES holds each external
-- beat that many extra cycles (mem_ready protocol check);
-- RAM/MMIO writes land only in the ready cycle.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_little_core is
  generic (
    PROG_FILE : string := "prog.hex";
    OUTPUT_FILE : string := "output.txt";
    TRACE_FILE : string := "trace.txt";
    MAX_CYCLES : natural := 200000;
    MEM_WAIT_CYCLES : natural := 0;
    HART_ID : natural := 0);
end entity;

architecture sim of tb_little_core is
  constant RAM_BYTES : natural := 262144;
  type ram_pt is protected
    procedure write_byte(addr : natural;
                         data : std_logic_vector(7 downto 0));
    impure function read_byte(addr : natural)
      return std_logic_vector;
  end protected;
  type ram_pt is protected body
    type mem_t is array (0 to RAM_BYTES - 1)
      of std_logic_vector(7 downto 0);
    variable mem : mem_t := (others => (others => '0'));
    procedure write_byte(addr : natural;
                         data : std_logic_vector(7 downto 0)) is
    begin
      if addr < RAM_BYTES then mem(addr) := data; end if;
    end procedure;
    impure function read_byte(addr : natural)
      return std_logic_vector is
    begin
      if addr < RAM_BYTES then return mem(addr);
      else return x"00"; end if;
    end function;
  end protected body;
  shared variable ram : ram_pt;
  -- generic MMIO storage 0x10000000..0x1000FFFF (UART overlaid)
  type mmio_pt is protected
    procedure write_byte(addr : natural;
                         data : std_logic_vector(7 downto 0));
    impure function read_byte(addr : natural)
      return std_logic_vector;
  end protected;
  type mmio_pt is protected body
    type mem_t is array (0 to 65535) of std_logic_vector(7 downto 0);
    variable mem : mem_t := (others => (others => '0'));
    procedure write_byte(addr : natural;
                         data : std_logic_vector(7 downto 0)) is
    begin
      if addr < 65536 then mem(addr) := data; end if;
    end procedure;
    impure function read_byte(addr : natural)
      return std_logic_vector is
    begin
      if addr < 65536 then return mem(addr);
      else return x"00"; end if;
    end function;
  end protected body;
  shared variable mmio : mmio_pt;

  signal clk, rst : std_logic := '0';
  signal imem_addr, dmem_addr, dmem_wdata, dmem_rdata
    : std_logic_vector(63 downto 0) := (others => '0');
  signal imem_data : std_logic_vector(31 downto 0) := (others => '0');
  signal dmem_we, dmem_re : std_logic := '0';
  signal dmem_size : std_logic_vector(3 downto 0) := x"8";
  signal dbg_pc, dbg_cause, dbg_reg_data : std_logic_vector(63 downto 0);
  signal dbg_halted : std_logic;
  signal dbg_reg_addr : std_logic_vector(4 downto 0) := "00000";
  signal ic_h, ic_m, dc_h, dc_m : std_logic_vector(63 downto 0);
  signal trace_valid, trace_wide : std_logic_vector(1 downto 0);
  signal trace_pc0, trace_pc1 : std_logic_vector(63 downto 0);
  signal trace_rd0, trace_rd1 : std_logic_vector(7 downto 0);
  signal trace_val0, trace_val1 : std_logic_vector(127 downto 0);
  signal flush_valid, snoop_ack : std_logic;
  signal snoop_valid_s, snoop_share_s : std_logic := '0';
  signal snoop_addr_s : std_logic_vector(63 downto 0)
    := (others => '0');
  signal flush_addr : std_logic_vector(63 downto 0);
  signal flush_data : std_logic_vector(255 downto 0);
  signal mem_ready, mem_req_valid, mem_req_write, mem_req_imem
    : std_logic := '0';
  signal ram_version : natural := 0;
  signal uart_buf : string(1 to 4096) := (others => ' ');
  signal uart_len : natural := 0;
  signal done : boolean := false;

  function hexval(c : character) return natural is
  begin
    if c >= '0' and c <= '9' then
      return character'pos(c) - character'pos('0');
    elsif c >= 'a' and c <= 'f' then
      return character'pos(c) - character'pos('a') + 10;
    elsif c >= 'A' and c <= 'F' then
      return character'pos(c) - character'pos('A') + 10;
    else return 0; end if;
  end function;
begin
  dut : entity work.f64_little_core
    generic map (RAM_SIZE_BYTES => RAM_BYTES, RESET_PC => 0,
                 HART_ID => HART_ID, COHERENT => false)
    port map (
      clk => clk, rst => rst,
      imem_addr => imem_addr, imem_data => imem_data,
      dmem_addr => dmem_addr, dmem_wdata => dmem_wdata,
      dmem_rdata => dmem_rdata, dmem_we => dmem_we,
      dmem_re => dmem_re, dmem_size => dmem_size,
      irq_software => '0', irq_timer => '0', irq_external => '0',
      dbg_pc => dbg_pc, dbg_halted => dbg_halted,
      dbg_cause => dbg_cause, dbg_reg_addr => dbg_reg_addr,
      dbg_reg_data => dbg_reg_data,
      dbg_icache_hits => ic_h, dbg_icache_misses => ic_m,
      dbg_dcache_hits => dc_h, dbg_dcache_misses => dc_m,
      trace_valid => trace_valid, trace_wide => trace_wide,
      trace_pc0 => trace_pc0, trace_pc1 => trace_pc1,
      trace_rd0 => trace_rd0, trace_rd1 => trace_rd1,
      trace_val0 => trace_val0, trace_val1 => trace_val1,
      trace_mispredict => open, trace_mispredict_pc => open,
      trace_rob_full => open,
      store_commit_valid => open, store_commit_addr => open,
      snoop_valid => snoop_valid_s, snoop_addr => snoop_addr_s,
      snoop_share => snoop_share_s, snoop_ack => snoop_ack,
      snoop_flush_valid => flush_valid,
      snoop_flush_addr => flush_addr,
      snoop_flush_data => flush_data,
      coh_req_valid => open, coh_req_write => open,
      coh_req_addr => open, coh_req_id_o => open,
      coh_install_ack_o => open,
      coh_grant_valid => '0', coh_grant_state => "01",
      mmio_req_o => open, mmio_grant_i => '1',
      mem_ready_i => mem_ready,
      mem_req_valid_o => mem_req_valid,
      mem_req_write_o => mem_req_write,
      mem_req_imem_o => mem_req_imem);

  clock : process
  begin
    while not done loop
      clk <= '0'; wait for 5 ns;
      clk <= '1'; wait for 5 ns;
    end loop;
    wait;
  end process;

  -- wait-state model: RAM beats held, MMIO/bootrom ready at once
  ready_gen : process(clk)
    variable wait_cnt : natural := 0;
    variable req_addr : unsigned(63 downto 0);
  begin
    if rising_edge(clk) then
      if rst = '1' or mem_req_valid = '0' or mem_ready = '1' then
        wait_cnt := 0;
      else
        wait_cnt := wait_cnt + 1;
      end if;
      if mem_req_imem = '1' then
        req_addr := unsigned(imem_addr);
      else
        req_addr := unsigned(dmem_addr);
      end if;
      if mem_req_valid = '0' or req_addr >= RAM_BYTES
         or wait_cnt >= MEM_WAIT_CYCLES then
        mem_ready <= '1';
      else
        mem_ready <= '0';
      end if;
    end if;
  end process;

  reads : process(imem_addr, dmem_addr, ram_version)
    variable a : unsigned(63 downto 0);
    variable v : std_logic_vector(63 downto 0);
  begin
    a := unsigned(imem_addr);
    if is_x(imem_addr) or a > RAM_BYTES - 4 then
      imem_data <= (others => '0');
    else
      imem_data <= ram.read_byte(to_integer(a) + 3)
        & ram.read_byte(to_integer(a) + 2)
        & ram.read_byte(to_integer(a) + 1)
        & ram.read_byte(to_integer(a));
    end if;
    a := unsigned(dmem_addr);
    v := (others => '0');
    if is_x(dmem_addr) then
      null;
    elsif a = x"0000000010000008" then
      v := x"0000000000000002";  -- UART TX-ready, no RX
    elsif a = x"0000000010000000" then
      v := (others => '0');
    elsif a >= x"0000000010000000" and a < x"0000000010010000" then
      for i in 0 to 7 loop
        v(i * 8 + 7 downto i * 8) :=
          mmio.read_byte(to_integer(a - x"10000000") + i);
      end loop;
    elsif a < RAM_BYTES then
      for i in 0 to 7 loop
        if to_integer(a) + i < RAM_BYTES then
          v(i * 8 + 7 downto i * 8) :=
            ram.read_byte(to_integer(a) + i);
        end if;
      end loop;
    end if;
    dmem_rdata <= v;
  end process;

  writes : process(clk)
    variable a : unsigned(63 downto 0);
    variable sz : natural;
    variable init_done : boolean := false;
    file prog_f : text;
    variable l : line;
    variable word_v : unsigned(31 downto 0);
    variable idx : natural;
  begin
    if rising_edge(clk) then
      if not init_done then
        init_done := true;
        file_open(prog_f, PROG_FILE, read_mode);
        idx := 0;
        while not endfile(prog_f) loop
          readline(prog_f, l);
          if l'length >= 8 then
            word_v := (others => '0');
            for i in 1 to 8 loop
              word_v := shift_left(word_v, 4)
                        + to_unsigned(hexval(l(i)), 32);
            end loop;
            for j in 0 to 3 loop
              ram.write_byte(idx + j,
                std_logic_vector(word_v(j * 8 + 7 downto j * 8)));
            end loop;
            idx := idx + 4;
          end if;
        end loop;
        file_close(prog_f);
        ram_version <= ram_version + 1;
      end if;
      a := unsigned(dmem_addr);
      sz := to_integer(unsigned(dmem_size));
      if dmem_we = '1' and mem_ready = '1' then
        if a = x"0000000010000000" then
          if uart_len < 4096 then
            uart_buf(uart_len + 1) <=
              character'val(to_integer(unsigned(dmem_wdata(7 downto 0))));
            uart_len <= uart_len + 1;
          end if;
        elsif a >= x"0000000010000000"
              and a < x"0000000010010000" then
          for i in 0 to 7 loop
            if i < sz then
              mmio.write_byte(to_integer(a - x"10000000") + i,
                dmem_wdata(i * 8 + 7 downto i * 8));
            end if;
          end loop;
          ram_version <= ram_version + 1;
        elsif a < RAM_BYTES then
          for i in 0 to 7 loop
            if i < sz and to_integer(a) + i < RAM_BYTES then
              ram.write_byte(to_integer(a) + i,
                dmem_wdata(i * 8 + 7 downto i * 8));
            end if;
          end loop;
          ram_version <= ram_version + 1;
        end if;
      end if;
      if flush_valid = '1'
         and unsigned(flush_addr) <= RAM_BYTES - 32 then
        for i in 0 to 31 loop
          ram.write_byte(to_integer(unsigned(flush_addr)) + i,
            flush_data(i * 8 + 7 downto i * 8));
        end loop;
        ram_version <= ram_version + 1;
      end if;
    end if;
  end process;

  trace_wr : process
    file tf : text;
    variable l : line;
  begin
    file_open(tf, TRACE_FILE, write_mode);
    while not done loop
      wait until falling_edge(clk);
      if trace_valid(0) = '1' then
        write(l, string'("C "));
        hwrite(l, trace_pc0);
        write(l, string'(" "));
        write(l, to_integer(signed(trace_rd0)));
        write(l, string'(" "));
        hwrite(l, trace_val0(63 downto 0));
        writeline(tf, l);
      end if;
    end loop;
    file_close(tf);
    wait;
  end process;

  main : process
    file ofile : text;
    variable l : line;
    variable cycles : natural := 0;
  begin
    rst <= '1';
    wait until rising_edge(clk);
    wait until rising_edge(clk);
    rst <= '0';
    while dbg_halted = '0' and cycles < MAX_CYCLES loop
      wait until rising_edge(clk);
      cycles := cycles + 1;
    end loop;
    wait until rising_edge(clk);
    wait until rising_edge(clk);
    -- Flush the RAM-dump window through halted-core snoops:
    -- dirty lines land in TB RAM (and halted ack/flush is
    -- exercised) before the MEM dump below.
    for i in 0 to 7 loop
      snoop_addr_s <= std_logic_vector(
        to_unsigned(16#8000# + i * 32, 64));
      snoop_share_s <= '0';
      snoop_valid_s <= '1';
      wait until rising_edge(clk);
      wait until rising_edge(clk);
      snoop_valid_s <= '0';
      wait until rising_edge(clk);
      wait until rising_edge(clk);
    end loop;
    file_open(ofile, OUTPUT_FILE, write_mode);
    write(l, string'("HALTED "));
    if dbg_halted = '1' then write(l, 1); else write(l, 0); end if;
    writeline(ofile, l);
    write(l, string'("PC ")); hwrite(l, dbg_pc); writeline(ofile, l);
    write(l, string'("CAUSE ")); hwrite(l, dbg_cause);
    writeline(ofile, l);
    write(l, string'("CYCLES ")); write(l, cycles);
    writeline(ofile, l);
    write(l, string'("IC_HIT ")); hwrite(l, ic_h); writeline(ofile, l);
    write(l, string'("IC_MISS ")); hwrite(l, ic_m); writeline(ofile, l);
    write(l, string'("DC_HIT ")); hwrite(l, dc_h); writeline(ofile, l);
    write(l, string'("DC_MISS ")); hwrite(l, dc_m); writeline(ofile, l);
    write(l, string'("UART "));
    for i in 1 to uart_len loop
      hwrite(l, std_logic_vector(to_unsigned(
        character'pos(uart_buf(i)), 8)));
    end loop;
    writeline(ofile, l);
    for r in 0 to 31 loop
      dbg_reg_addr <= std_logic_vector(to_unsigned(r, 5));
      wait for 1 ns;
      write(l, string'("R")); write(l, r); write(l, string'(" "));
      hwrite(l, dbg_reg_data);
      writeline(ofile, l);
    end loop;
    -- RAM window dump for result-slot checks (0x8000..0x80FF)
    for i in 0 to 31 loop
      write(l, string'("MEM ")); write(l, i); write(l, string'(" "));
      for j in 7 downto 0 loop
        hwrite(l, ram.read_byte(16#8000# + i * 8 + j));
      end loop;
      writeline(ofile, l);
    end loop;
    file_close(ofile);
    if dbg_halted = '1' then
      report "TB_LITTLE_CORE PASS cycles=" & integer'image(cycles);
    else
      report "TB_LITTLE_CORE TIMEOUT" severity error;
    end if;
    done <= true;
    wait for 20 ns;
    std.env.stop;
    wait;
  end process;
end architecture sim;
