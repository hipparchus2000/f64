-- f64 testbench / minimal SoC.  Unified RAM 256 KiB at 0
-- (combinational read, synchronous write, byte enables by dmem_size),
-- UART MMIO: 0x10000000 TX write byte / RX read byte, 0x10000008
-- status (bit0 RX-ready, bit1 TX-ready, always ready).  Stage 6a
-- (DECISIONS #17) adds rtl/f64_soc.vhd: timer/GPIO/PLIC/boot-ROM
-- header on the same committed-MMIO bus, driving the core's
-- software/timer/external interrupt pins (EXT_IRQ_CYCLE remains as
-- an extra external test hook, ORed in).  RX byte is consumed when
-- the MMIO load commits (dmem_re asserted that cycle, exactly once).
--
-- Generics: PROG_FILE one 8-hex-digit word per line loaded at 0;
-- INPUT_FILE one 2-hex-digit byte per line (UART RX queue, may be empty);
-- OUTPUT_FILE written at halt/timeout; MAX_CYCLES post-reset cycle limit;
-- GPIO_IN external GPIO pin levels (buttons) for pins not driven.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_f64 is
  generic (
    PROG_FILE   : string  := "prog.hex";
    INPUT_FILE  : string  := "input.hex";
    OUTPUT_FILE : string  := "output.txt";
    MAX_CYCLES  : natural := 100000;
    EXT_IRQ_CYCLE : integer := -1; -- >=0: assert irq_external from this
                                   -- post-reset cycle on (test hook)
    GPIO_IN       : natural := 0   -- external GPIO input pin levels
  );
end entity tb_f64;

architecture sim of tb_f64 is

  constant RAM_SIZE : natural := 262144;
  constant UART_DATA : unsigned(63 downto 0) := x"0000000010000000";
  constant UART_STAT : unsigned(63 downto 0) := x"0000000010000008";
  constant MAX_IO    : natural := 8192;

  -- Byte storage as protected shared variables, not signals: 256 KiB of
  -- std_logic signals makes GHDL elaboration take ~10 s per run.
  -- ram_version_r toggles on every RAM write so the combinational read
  -- processes re-evaluate (they cannot be sensitive to a variable).
  type ram_pt is protected
    procedure write_byte(addr : natural; v : std_logic_vector(7 downto 0));
    impure function read_byte(addr : natural)
      return std_logic_vector;
  end protected ram_pt;
  type ram_pt is protected body
    type ram_t is array (0 to RAM_SIZE - 1) of std_logic_vector(7 downto 0);
    variable mem : ram_t := (others => (others => '0'));
    procedure write_byte(addr : natural; v : std_logic_vector(7 downto 0)) is
    begin
      if addr < RAM_SIZE then mem(addr) := v; end if;
    end procedure;
    impure function read_byte(addr : natural)
      return std_logic_vector is
    begin
      if addr < RAM_SIZE then return mem(addr);
      else return x"00"; end if;
    end function;
  end protected body ram_pt;

  type io_pt is protected
    procedure write_byte(addr : natural; v : std_logic_vector(7 downto 0));
    impure function read_byte(addr : natural)
      return std_logic_vector;
  end protected io_pt;
  type io_pt is protected body
    type io_t is array (0 to MAX_IO - 1) of std_logic_vector(7 downto 0);
    variable mem : io_t := (others => (others => '0'));
    procedure write_byte(addr : natural; v : std_logic_vector(7 downto 0)) is
    begin
      if addr < MAX_IO then mem(addr) := v; end if;
    end procedure;
    impure function read_byte(addr : natural)
      return std_logic_vector is
    begin
      if addr < MAX_IO then return mem(addr);
      else return x"00"; end if;
    end function;
  end protected body io_pt;

  shared variable ram_mem : ram_pt;
  shared variable rx_mem  : io_pt;
  shared variable tx_mem  : io_pt;
  signal rx_count_r: natural := 0;
  signal rx_idx_r  : natural := 0;
  signal tx_count_r: natural := 0;
  signal ram_version_r : natural := 0;  -- toggles on RAM write/init

  signal clk : std_logic := '0';
  signal rst : std_logic := '1';
  signal imem_addr, dmem_addr, dmem_wdata, dmem_rdata
    : std_logic_vector(63 downto 0) := (others => '0');
  signal imem_data : std_logic_vector(31 downto 0) := (others => '0');
  signal dmem_we, dmem_re : std_logic := '0';
  signal dmem_size : std_logic_vector(3 downto 0) := (others => '0');
  signal dbg_pc, dbg_cause, dbg_reg_data
    : std_logic_vector(63 downto 0) := (others => '0');
  signal dbg_halted : std_logic := '0';
  signal irq_external_r : std_logic := '0';
  signal soc_rdata : std_logic_vector(63 downto 0) := (others => '0');
  signal soc_hit, soc_irq_sw, soc_irq_timer, soc_irq_ext : std_logic := '0';
  signal uart_rx_ready : std_logic := '0';
  signal gpio_out_s, gpio_oe_s : std_logic_vector(31 downto 0)
    := (others => '0');
  signal dbg_reg_addr : std_logic_vector(4 downto 0) := (others => '0');
  signal dbg_ic_hits, dbg_ic_misses, dbg_dc_hits, dbg_dc_misses
    : std_logic_vector(63 downto 0) := (others => '0');

  function hexval(c : character) return integer is
  begin
    if c >= '0' and c <= '9' then
      return character'pos(c) - character'pos('0');
    elsif c >= 'a' and c <= 'f' then
      return character'pos(c) - character'pos('a') + 10;
    elsif c >= 'A' and c <= 'F' then
      return character'pos(c) - character'pos('A') + 10;
    else
      return 0;
    end if;
  end function;

  function hex64(v : std_logic_vector(63 downto 0)) return string is
    constant digits : string := "0123456789abcdef";
    variable s : string(1 to 16);
    variable n : integer;
  begin
    for i in 0 to 15 loop
      n := to_integer(unsigned(v(63 - i * 4 downto 60 - i * 4)));
      s(i + 1) := digits(n + 1);
    end loop;
    return s;
  end function;

  function hex8(v : std_logic_vector(7 downto 0)) return string is
    constant digits : string := "0123456789abcdef";
    variable s : string(1 to 2);
  begin
    s(1) := digits(to_integer(unsigned(v(7 downto 4))) + 1);
    s(2) := digits(to_integer(unsigned(v(3 downto 0))) + 1);
    return s;
  end function;

begin

  dut : entity work.f64_core
    port map (
      clk => clk, rst => rst,
      imem_addr => imem_addr, imem_data => imem_data,
      dmem_addr => dmem_addr, dmem_wdata => dmem_wdata,
      dmem_rdata => dmem_rdata, dmem_we => dmem_we, dmem_re => dmem_re,
      dmem_size => dmem_size,
      irq_software => soc_irq_sw, irq_timer => soc_irq_timer,
      irq_external => soc_irq_ext or irq_external_r,
      dbg_pc => dbg_pc, dbg_halted => dbg_halted, dbg_cause => dbg_cause,
      dbg_reg_addr => dbg_reg_addr, dbg_reg_data => dbg_reg_data,
      dbg_icache_hits => dbg_ic_hits, dbg_icache_misses => dbg_ic_misses,
      dbg_dcache_hits => dbg_dc_hits, dbg_dcache_misses => dbg_dc_misses
    );

  uart_rx_ready <= '1' when rx_idx_r < rx_count_r else '0';

  soc : entity work.f64_soc
    port map (
      clk => clk, rst => rst,
      bus_addr => dmem_addr, bus_wdata => dmem_wdata,
      bus_we => dmem_we, bus_re => dmem_re, bus_size => dmem_size,
      bus_rdata => soc_rdata, bus_hit => soc_hit,
      uart_rx_ready => uart_rx_ready,
      irq_software => soc_irq_sw, irq_timer => soc_irq_timer,
      irq_external => soc_irq_ext,
      gpio_in => std_logic_vector(to_unsigned(GPIO_IN, 32)),
      gpio_out => gpio_out_s, gpio_oe => gpio_oe_s
    );

  -- combinational instruction read
  imem_read : process(imem_addr, ram_version_r)
    variable a : unsigned(63 downto 0);
  begin
    a := unsigned(imem_addr);
    if a + 3 < RAM_SIZE then
      imem_data <= ram_mem.read_byte(to_integer(a(17 downto 0)) + 3)
                 & ram_mem.read_byte(to_integer(a(17 downto 0)) + 2)
                 & ram_mem.read_byte(to_integer(a(17 downto 0)) + 1)
                 & ram_mem.read_byte(to_integer(a(17 downto 0)));
    else
      imem_data <= (others => '0');
    end if;
  end process;

  -- combinational data read: 8 little-endian bytes from addr (zero padded
  -- past RAM end), UART registers intercepted.
  dmem_read : process(dmem_addr, rx_idx_r, rx_count_r, ram_version_r,
                      soc_hit, soc_rdata)
    variable a : unsigned(63 downto 0);
    variable v : std_logic_vector(63 downto 0);
    variable base : integer;
  begin
    a := unsigned(dmem_addr);
    v := (others => '0');
    if soc_hit = '1' then
      v := soc_rdata;
    elsif a = UART_DATA then
      if rx_idx_r < rx_count_r then
        v(7 downto 0) := rx_mem.read_byte(rx_idx_r);
      end if;
    elsif a = UART_STAT then
      v(1) := '1';                                   -- TX always ready
      if rx_idx_r < rx_count_r then v(0) := '1'; end if;
    elsif a < RAM_SIZE then
      base := to_integer(a(17 downto 0));
      for i in 0 to 7 loop
        if base + i < RAM_SIZE then
          v(i * 8 + 7 downto i * 8) := ram_mem.read_byte(base + i);
        end if;
      end loop;
    end if;
    dmem_rdata <= v;
  end process;

  -- synchronous write + UART side effects + one-time file load (first edge,
  -- while reset is held).
  mem_write : process(clk)
    variable init_done : boolean := false;
    file prog_f : text;
    file in_f   : text;
    variable l  : line;
    variable word_v : unsigned(31 downto 0);
    variable byte_v : unsigned(7 downto 0);
    variable idx : integer;
    variable a : unsigned(63 downto 0);
    variable sz : integer;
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
            if idx + 3 < RAM_SIZE then
              for j in 0 to 3 loop
                ram_mem.write_byte(idx + j, std_logic_vector(
                  word_v(j * 8 + 7 downto j * 8)));
              end loop;
            end if;
            idx := idx + 4;
          end if;
        end loop;
        file_close(prog_f);
        file_open(in_f, INPUT_FILE, read_mode);
        idx := 0;
        while not endfile(in_f) loop
          readline(in_f, l);
          if l'length >= 2 and idx < MAX_IO then
            byte_v := to_unsigned(hexval(l(1)) * 16 + hexval(l(2)), 8);
            rx_mem.write_byte(idx, std_logic_vector(byte_v));
            idx := idx + 1;
          end if;
        end loop;
        file_close(in_f);
        rx_count_r <= idx;
        ram_version_r <= ram_version_r + 1;
      else
        a := unsigned(dmem_addr);
        sz := to_integer(unsigned(dmem_size));
        if dmem_we = '1' then
          if a = UART_DATA then
            if tx_count_r < MAX_IO then
              tx_mem.write_byte(tx_count_r, dmem_wdata(7 downto 0));
              tx_count_r <= tx_count_r + 1;
            end if;
          elsif a = UART_STAT then
            null;                                    -- status is read-only
          elsif a < RAM_SIZE then
            for i in 0 to 7 loop
              if i < sz and to_integer(a(17 downto 0)) + i < RAM_SIZE then
                ram_mem.write_byte(to_integer(a(17 downto 0)) + i,
                  dmem_wdata(i * 8 + 7 downto i * 8));
              end if;
            end loop;
            ram_version_r <= ram_version_r + 1;
          end if;
        end if;
        if dmem_re = '1' and a = UART_DATA and rx_idx_r < rx_count_r then
          rx_idx_r <= rx_idx_r + 1;                  -- consume RX byte
        end if;
      end if;
    end if;
  end process;

  stimulus : process
    file out_f : text;
    variable l : line;
    variable uart_hex : string(1 to 2 * MAX_IO);
    variable cycles : natural := 0;
  begin
    rst <= '1';
    for i in 0 to 4 loop
      clk <= '0'; wait for 5 ns;
      clk <= '1'; wait for 5 ns;
    end loop;
    rst <= '0';
    while dbg_halted /= '1' and cycles < MAX_CYCLES loop
      if EXT_IRQ_CYCLE >= 0 and cycles >= EXT_IRQ_CYCLE then
        irq_external_r <= '1';
      end if;
      clk <= '0'; wait for 5 ns;
      clk <= '1'; wait for 5 ns;
      cycles := cycles + 1;
    end loop;
    clk <= '0';
    wait for 1 ns;

    file_open(out_f, OUTPUT_FILE, write_mode);
    for i in 0 to MAX_IO - 1 loop
      if i < tx_count_r then
        uart_hex(2 * i + 1 to 2 * i + 2) := hex8(tx_mem.read_byte(i));
      end if;
    end loop;
    if tx_count_r > 0 then
      write(l, string'("UART ") & uart_hex(1 to 2 * tx_count_r));
    else
      write(l, string'("UART "));
    end if;
    writeline(out_f, l);
    write(l, string'("PC ") & hex64(dbg_pc)); writeline(out_f, l);
    write(l, string'("CAUSE ") & hex64(dbg_cause)); writeline(out_f, l);
    if dbg_halted = '1' then
      write(l, string'("HALTED 1"));
    else
      write(l, string'("HALTED 0"));
    end if;
    writeline(out_f, l);
    write(l, string'("CYCLES ") & integer'image(cycles));
    writeline(out_f, l);
    write(l, string'("IC_HIT ") & hex64(dbg_ic_hits)); writeline(out_f, l);
    write(l, string'("IC_MISS ") & hex64(dbg_ic_misses)); writeline(out_f, l);
    write(l, string'("DC_HIT ") & hex64(dbg_dc_hits)); writeline(out_f, l);
    write(l, string'("DC_MISS ") & hex64(dbg_dc_misses)); writeline(out_f, l);
    write(l, string'("GPIO_OUT ") & hex64(x"00000000" & gpio_out_s));
    writeline(out_f, l);
    write(l, string'("GPIO_OE ") & hex64(x"00000000" & gpio_oe_s));
    writeline(out_f, l);
    for i in 0 to 31 loop
      dbg_reg_addr <= std_logic_vector(to_unsigned(i, 5));
      wait for 1 ns;
      write(l, string'("R") & integer'image(i) & string'(" ")
               & hex64(dbg_reg_data));
      writeline(out_f, l);
    end loop;
    file_close(out_f);
    report "tb_f64 done: halted=" & std_logic'image(dbg_halted)
           & " cycles=" & integer'image(cycles)
           & " uart_bytes=" & integer'image(tx_count_r);
    wait;
  end process;

end architecture sim;
