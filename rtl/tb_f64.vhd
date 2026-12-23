-- f64 testbench / minimal SoC.  Unified RAM at 0, size generic
-- RAM_SIZE_BYTES (default legacy 256 KiB; 268435456 = the 256 MiB
-- DDR config, DECISIONS #24; storage is sparse 4 KiB pages so the
-- large config costs only touched pages)
-- (combinational read, synchronous write, byte enables by dmem_size),
-- UART MMIO: 0x10000000 TX write byte / RX read byte, 0x10000008
-- status (bit0 RX-ready, bit1 TX-ready, always ready).  Stage 6a
-- (DECISIONS #17) adds rtl/f64_soc.vhd: timer/GPIO/PLIC/boot-ROM
-- header on the same committed-MMIO bus, driving the core's
-- software/timer/external interrupt pins (EXT_IRQ_CYCLE remains as
-- an extra external test hook, ORed in).  RX byte is consumed when
-- the MMIO load commits (dmem_re asserted that cycle, exactly once).
-- Stage 6b (DECISIONS #19) adds a behavioural SD card in SPI mode
-- on the SoC's sd_cs_n/sd_sck/sd_mosi/sd_miso pins: CMD0/8/55/41/
-- 58/16 init (ACMD41 ready on the second attempt, OCR CCS=1),
-- CMD17 single-block read, CMD24 single-block write with data
-- response + busy bytes, CRC7 checked on commands, CRC16 checked
-- on write data (and generated on read data), R1 address error
-- past capacity.  Initial contents are the golden model's pattern
-- (byte = 0xA5 + 31*LBA + 7*offset); written blocks overlay it.
--
-- Generics: PROG_FILE one 8-hex-digit word per line loaded at 0;
-- INPUT_FILE one 2-hex-digit byte per line (UART RX queue, may be empty);
-- OUTPUT_FILE written at halt/timeout; MAX_CYCLES post-reset cycle limit;
-- GPIO_IN external GPIO pin levels (buttons) for pins not driven;
-- SD_PRESENT 0 = empty slot (MISO stuck high), SD_BLOCKS card size
-- in 512-byte blocks (also passed to the SoC CAPACITY register).
-- Stage 6c (DECISIONS #20): PS2_KBD_FILE / PS2_MOUSE_FILE one
-- 2-hex-digit byte per line injected into the SoC PS/2 FIFOs one
-- byte per cycle after reset; host TX bytes reported as
-- PS2_KBD_TX / PS2_MOUSE_TX hex lines in the output file.
-- Stage 6f (DECISIONS #26): RESET_PC generic (0 = RAM-loaded
-- directed tests, 536870912 = boot ROM at 0x20000000) and SD_FILE
-- (one 2-hex-digit byte per line, initial SD card contents from
-- LBA 0, overlaying the pattern; empty = pattern card).  Fetch
-- from the ROM window is muxed from the SoC rom_fetch port.
-- Stage 6g (DECISIONS #27): ETH_RX_FILE packet peer -- one
-- 3-hex-digit line per wire byte (bit8 = last byte of frame),
-- injected 1 byte/cycle after reset; TX wire frames captured
-- and reported as ETH_TX hex + ETH_TX_LENS.  ETH_LINK_UP 0 =
-- link down.
-- Stage 6h (DECISIONS #28): audio PCM peer -- aud_* frame stream
-- captured byte-exact and reported as AUDIO_TX hex + frame count.
-- Stage 8a/8b (DECISIONS #35): accelerator DMA word port on the
-- SoC (dma_*): combinational 32-bit RAM read, ack = registered req,
-- writes land in mem_write (DMA wins a same-cycle core write to the
-- same bytes; software must not race DMA with core stores).
-- Synthesisable-core slice 1 (DECISIONS #33): the core no longer
-- writes f64_commit_trace.txt itself (that was the last simulation
-- construct in f64_core.vhd); this TB renders the registered trace
-- ports to that file, sampled on the falling edge, in the exact
-- old format and intra-cycle order (commits, mispredict, rob_full).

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
    GPIO_IN       : natural := 0;  -- external GPIO input pin levels
    SD_PRESENT    : natural := 1;  -- 0 = empty SD slot
    SD_BLOCKS     : natural := 1024; -- modelled card blocks (512 B)
    PS2_KBD_FILE   : string := "ps2_kbd.hex";
    PS2_MOUSE_FILE : string := "ps2_mouse.hex";
    RAM_SIZE_BYTES : natural := 262144;
    RESET_PC       : natural := 0;  -- 536870912 = boot ROM (#26)
    SD_FILE        : string := "sd.hex";
    ETH_RX_FILE    : string := "eth_rx.hex";
    ETH_LINK_UP    : natural := 1;
    MEM_WAIT_CYCLES : natural := 0  -- >0: hold each core beat
  );
end entity tb_f64;

architecture sim of tb_f64 is

  constant RAM_SIZE : natural := RAM_SIZE_BYTES;
  constant UART_DATA : unsigned(63 downto 0) := x"0000000010000000";
  constant UART_STAT : unsigned(63 downto 0) := x"0000000010000008";
  constant MAX_IO    : natural := 8192;

  -- Byte storage as protected shared variables, not signals: RAM as
  -- std_logic signals makes GHDL elaboration take ~10 s per run.
  -- Sparse 4 KiB pages allocated on write (#24): the 256 MiB config
  -- elaborates as a page-pointer table only.  ram_version_r toggles
  -- on every RAM write so the combinational read processes
  -- re-evaluate (they cannot be sensitive to a variable).
  type ram_pt is protected
    procedure write_byte(addr : natural; v : std_logic_vector(7 downto 0));
    impure function read_byte(addr : natural)
      return std_logic_vector;
  end protected ram_pt;
  type ram_pt is protected body
    type page_t is array (0 to 4095) of std_logic_vector(7 downto 0);
    type page_ptr is access page_t;
    type table_t is array (0 to (RAM_SIZE + 4095) / 4096 - 1)
      of page_ptr;
    variable pages : table_t := (others => null);
    procedure write_byte(addr : natural; v : std_logic_vector(7 downto 0)) is
    begin
      if addr < RAM_SIZE then
        if pages(addr / 4096) = null then
          pages(addr / 4096) := new page_t'(others => (others => '0'));
        end if;
        pages(addr / 4096)(addr mod 4096) := v;
      end if;
    end procedure;
    impure function read_byte(addr : natural)
      return std_logic_vector is
    begin
      if addr < RAM_SIZE and pages(addr / 4096) /= null then
        return pages(addr / 4096)(addr mod 4096);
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
  shared variable ps2_kbd_mem, ps2_mouse_mem : io_pt;
  shared variable ps2_kbd_tx_mem, ps2_mouse_tx_mem : io_pt;
  shared variable eth_rx_mem, eth_rx_last_mem, eth_tx_mem : io_pt;
  shared variable aud_tx_mem : io_pt;
  signal eth_rx_count_r, eth_rx_idx_r : natural := 0;
  signal eth_tx_count_r, eth_tx_frames_r : natural := 0;
  signal eth_rx_data_s, eth_tx_data_s
    : std_logic_vector(7 downto 0) := (others => '0');
  signal eth_rx_valid_s, eth_rx_last_s : std_logic := '0';
  signal eth_tx_valid_s, eth_tx_last_s : std_logic := '0';
  signal aud_tx_count_r, aud_tx_frames_r : natural := 0;
  signal aud_data_s : std_logic_vector(31 downto 0) := (others => '0');
  signal aud_valid_s : std_logic := '0';
  signal aud_len_s : std_logic_vector(2 downto 0) := (others => '0');
  signal dma_addr_s : std_logic_vector(63 downto 0) := (others => '0');
  signal dma_wdata_s, dma_rdata_s : std_logic_vector(31 downto 0)
    := (others => '0');
  signal dma_we_s, dma_req_s, dma_ack_s : std_logic := '0';
  signal ps2_kbd_count_r, ps2_mouse_count_r : natural := 0;
  signal ps2_kbd_idx_r, ps2_mouse_idx_r : natural := 0;
  signal ps2_kbd_tx_count_r, ps2_mouse_tx_count_r : natural := 0;
  signal ps2_kbd_rx_data_s, ps2_mouse_rx_data_s
    : std_logic_vector(7 downto 0) := (others => '0');
  signal ps2_kbd_rx_valid_s, ps2_mouse_rx_valid_s : std_logic := '0';
  signal ps2_kbd_tx_data_s, ps2_mouse_tx_data_s
    : std_logic_vector(7 downto 0) := (others => '0');
  signal ps2_kbd_tx_valid_s, ps2_mouse_tx_valid_s : std_logic := '0';
  signal rom_fetch_data_s : std_logic_vector(31 downto 0)
    := (others => '0');
  signal fb_addr_s : std_logic_vector(63 downto 0) := (others => '0');
  signal fb_data_s : std_logic_vector(7 downto 0) := (others => '0');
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
  signal mem_ready_s, mem_req_valid_s, mem_req_write_s,
         mem_req_imem_s : std_logic := '0';
  signal eff_we_s, eff_re_s : std_logic := '0';
  signal mem_wait_r : natural := 0;
  signal dma_wait_r : natural := 0;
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
  signal sd_cs_n_s, sd_sck_s, sd_mosi_s, sd_miso_s : std_logic := '1';
  signal sd_reads_r, sd_writes_r : natural := 0;
  signal dbg_reg_addr : std_logic_vector(4 downto 0) := (others => '0');
  signal dbg_ic_hits, dbg_ic_misses, dbg_dc_hits, dbg_dc_misses
    : std_logic_vector(63 downto 0) := (others => '0');
  signal trace_valid_s, trace_wide_s : std_logic_vector(1 downto 0)
    := "00";
  signal trace_pc0_s, trace_pc1_s, trace_mispredict_pc_s
    : std_logic_vector(63 downto 0) := (others => '0');
  signal trace_rd0_s, trace_rd1_s : std_logic_vector(7 downto 0)
    := (others => '0');
  signal trace_val0_s, trace_val1_s : std_logic_vector(127 downto 0)
    := (others => '0');
  signal trace_mispredict_s, trace_rob_full_s : std_logic := '0';

  -- Behavioural SD card storage: pattern-filled until a block is
  -- written, then the written bytes overlay it (DECISIONS #19).
  type sd_card_pt is protected
    procedure write_byte(lba : natural; idx : natural;
                         v : std_logic_vector(7 downto 0));
    procedure mark_written(lba : natural);
    impure function read_byte(lba : natural; idx : natural)
      return std_logic_vector;
  end protected sd_card_pt;
  type sd_card_pt is protected body
    type mem_t is array (0 to SD_BLOCKS * 512 - 1)
      of std_logic_vector(7 downto 0);
    type written_t is array (0 to SD_BLOCKS - 1) of boolean;
    variable mem : mem_t := (others => (others => '0'));
    variable written : written_t := (others => false);
    procedure write_byte(lba : natural; idx : natural;
                         v : std_logic_vector(7 downto 0)) is
    begin
      if lba < SD_BLOCKS and idx < 512 then
        mem(lba * 512 + idx) := v;
      end if;
    end procedure;
    procedure mark_written(lba : natural) is
    begin
      if lba < SD_BLOCKS then written(lba) := true; end if;
    end procedure;
    impure function read_byte(lba : natural; idx : natural)
      return std_logic_vector is
    begin
      if lba < SD_BLOCKS and written(lba) then
        return mem(lba * 512 + idx);
      else
        -- golden model sd_pattern_byte(lba, idx)
        return std_logic_vector(
          to_unsigned((16#A5# + lba * 31 + idx * 7) mod 256, 8));
      end if;
    end function;
  end protected body sd_card_pt;

  -- Card-to-controller byte queue (responses/data); empty = 0xFF.
  type sd_queue_pt is protected
    procedure push(v : unsigned(7 downto 0));
    procedure clear;
    impure function pop return unsigned;
  end protected sd_queue_pt;
  type sd_queue_pt is protected body
    type q_t is array (0 to 1023) of unsigned(7 downto 0);
    variable q : q_t := (others => (others => '1'));
    variable head_v, tail_v, count_v : natural := 0;
    procedure push(v : unsigned(7 downto 0)) is
    begin
      if count_v < 1024 then
        q(tail_v) := v;
        tail_v := (tail_v + 1) mod 1024;
        count_v := count_v + 1;
      end if;
    end procedure;
    procedure clear is
    begin
      head_v := 0; tail_v := 0; count_v := 0;
    end procedure;
    impure function pop return unsigned is
      variable v : unsigned(7 downto 0);
    begin
      if count_v = 0 then
        return x"FF";
      end if;
      v := q(head_v);
      head_v := (head_v + 1) mod 1024;
      count_v := count_v - 1;
      return v;
    end function;
  end protected body sd_queue_pt;

  shared variable sd_card_mem : sd_card_pt;
  shared variable sd_queue : sd_queue_pt;

  function sd_crc7(cmd : unsigned(7 downto 0); arg : unsigned(31 downto 0))
    return unsigned is
    variable data : unsigned(39 downto 0);
    variable crc  : unsigned(6 downto 0) := (others => '0');
    variable inv  : std_logic;
  begin
    data := (x"40" or cmd) & arg;
    for i in 39 downto 0 loop
      inv := data(i) xor crc(6);
      crc := crc(5 downto 0) & '0';
      if inv = '1' then
        crc := crc xor "0001001";
      end if;
    end loop;
    return crc;
  end function;

  function sd_crc16(crc : unsigned(15 downto 0);
                    byte_v : unsigned(7 downto 0))
    return unsigned is
    variable c : unsigned(15 downto 0) := crc;
  begin
    for i in 7 downto 0 loop
      if (c(15) xor byte_v(i)) = '1' then
        c := (c(14 downto 0) & '0') xor x"1021";
      else
        c := c(14 downto 0) & '0';
      end if;
    end loop;
    return c;
  end function;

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
    generic map (RAM_SIZE_BYTES => RAM_SIZE_BYTES,
                 RESET_PC => RESET_PC)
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
      dbg_dcache_hits => dbg_dc_hits, dbg_dcache_misses => dbg_dc_misses,
      trace_valid => trace_valid_s, trace_wide => trace_wide_s,
      trace_pc0 => trace_pc0_s, trace_pc1 => trace_pc1_s,
      trace_rd0 => trace_rd0_s, trace_rd1 => trace_rd1_s,
      trace_val0 => trace_val0_s, trace_val1 => trace_val1_s,
      trace_mispredict => trace_mispredict_s,
      trace_mispredict_pc => trace_mispredict_pc_s,
      trace_rob_full => trace_rob_full_s,
      mem_ready_i => mem_ready_s,
      mem_req_valid_o => mem_req_valid_s,
      mem_req_write_o => mem_req_write_s,
      mem_req_imem_o => mem_req_imem_s
    );

  -- Wait-state model: ready after MEM_WAIT_CYCLES held cycles.
  -- Side effects (SoC bus, RAM/UART write, RX consume) are gated
  -- to the ready cycle so a held beat acts exactly once.
  mem_ready_s <= '1' when mem_req_valid_s = '0'
                   or mem_wait_r >= MEM_WAIT_CYCLES else '0';
  eff_we_s <= dmem_we and mem_ready_s;
  eff_re_s <= dmem_re and mem_ready_s;
  mem_wait_proc : process(clk)
  begin
    if rising_edge(clk) then
      if rst = '1' or mem_req_valid_s = '0'
         or mem_ready_s = '1' then
        mem_wait_r <= 0;
      else
        mem_wait_r <= mem_wait_r + 1;
      end if;
    end if;
  end process;

  -- Commit-trace file writer (see header).  Falling-edge sample:
  -- trace ports are registered on the rising edge, so they are
  -- stable here, including the final halt cycle (no next rising
  -- edge follows it in the stimulus loop).
  trace_writer : process(clk)
    file trace_f : text open write_mode is "f64_commit_trace.txt";
    variable l : line;
    procedure emit(pc : std_logic_vector(63 downto 0);
                   rd : std_logic_vector(7 downto 0);
                   val : std_logic_vector(127 downto 0);
                   wide : std_logic) is
    begin
      if wide = '1' then
        write(l, string'("C ") & hex64(pc) & " "
                 & integer'image(to_integer(signed(rd))) & " "
                 & hex64(val(127 downto 64))
                 & hex64(val(63 downto 0)));
      else
        write(l, string'("C ") & hex64(pc) & " "
                 & integer'image(to_integer(signed(rd))) & " "
                 & hex64(val(63 downto 0)));
      end if;
      writeline(trace_f, l);
    end procedure;
  begin
    if falling_edge(clk) then
      if trace_valid_s(0) = '1' then
        emit(trace_pc0_s, trace_rd0_s, trace_val0_s, trace_wide_s(0));
      end if;
      if trace_valid_s(1) = '1' then
        emit(trace_pc1_s, trace_rd1_s, trace_val1_s, trace_wide_s(1));
      end if;
      if trace_mispredict_s = '1' then
        write(l, string'("# mispredict pc=")
                 & hex64(trace_mispredict_pc_s));
        writeline(trace_f, l);
      end if;
      if trace_rob_full_s = '1' then
        write(l, string'("# rob_full"));
        writeline(trace_f, l);
      end if;
    end if;
  end process;

  uart_rx_ready <= '1' when rx_idx_r < rx_count_r else '0';

  soc : entity work.f64_soc
    generic map (SD_BLOCKS => SD_BLOCKS,
                 RAM_SIZE_BYTES => RAM_SIZE_BYTES)
    port map (
      clk => clk, rst => rst,
      bus_addr => dmem_addr, bus_wdata => dmem_wdata,
      bus_we => eff_we_s, bus_re => eff_re_s, bus_size => dmem_size,
      bus_rdata => soc_rdata, bus_hit => soc_hit,
      uart_rx_ready => uart_rx_ready,
      irq_software => soc_irq_sw, irq_timer => soc_irq_timer,
      irq_external => soc_irq_ext,
      gpio_in => std_logic_vector(to_unsigned(GPIO_IN, 32)),
      gpio_out => gpio_out_s, gpio_oe => gpio_oe_s,
      sd_cs_n => sd_cs_n_s, sd_sck => sd_sck_s,
      sd_mosi => sd_mosi_s, sd_miso => sd_miso_s,
      ps2_kbd_rx_data => ps2_kbd_rx_data_s,
      ps2_kbd_rx_valid => ps2_kbd_rx_valid_s,
      ps2_mouse_rx_data => ps2_mouse_rx_data_s,
      ps2_mouse_rx_valid => ps2_mouse_rx_valid_s,
      ps2_kbd_tx_data => ps2_kbd_tx_data_s,
      ps2_kbd_tx_valid => ps2_kbd_tx_valid_s,
      ps2_mouse_tx_data => ps2_mouse_tx_data_s,
      ps2_mouse_tx_valid => ps2_mouse_tx_valid_s,
      fb_addr => fb_addr_s, fb_data => fb_data_s,
      rom_fetch_addr => imem_addr, rom_fetch_data => rom_fetch_data_s,
      eth_link_up => std_logic(to_unsigned(ETH_LINK_UP, 1)(0)),
      eth_rx_data => eth_rx_data_s, eth_rx_valid => eth_rx_valid_s,
      eth_rx_last => eth_rx_last_s,
      eth_tx_data => eth_tx_data_s, eth_tx_valid => eth_tx_valid_s,
      eth_tx_last => eth_tx_last_s,
      aud_data => aud_data_s, aud_valid => aud_valid_s,
      aud_len => aud_len_s,
      dma_addr => dma_addr_s, dma_wdata => dma_wdata_s,
      dma_we => dma_we_s, dma_req => dma_req_s,
      dma_rdata => dma_rdata_s, dma_ack => dma_ack_s
    );

  -- Accelerator DMA RAM port (#35): ack is req registered one
  -- cycle (the engine/ring handshake), read data combinational.
  dma_ack_reg : process(clk)
  begin
    if rising_edge(clk) then
      if rst = '1' or dma_req_s = '0' then
        dma_ack_s <= '0';
        dma_wait_r <= 0;
      elsif dma_wait_r >= MEM_WAIT_CYCLES then
        dma_ack_s <= '1';
        dma_wait_r <= 0;
      else
        dma_ack_s <= '0';
        dma_wait_r <= dma_wait_r + 1;
      end if;
    end if;
  end process;
  dma_read : process(dma_addr_s, ram_version_r)
    variable a : unsigned(63 downto 0);
  begin
    -- Aligned word containing the byte address: the inference
    -- engine selects the byte lane itself (byte_of), exactly as
    -- its standalone TB presents mem_rdata.
    a := unsigned(dma_addr_s) and x"FFFFFFFFFFFFFFFC";
    dma_rdata_s <= (others => '0');
    if a + 4 <= RAM_SIZE then
      for i in 0 to 3 loop
        dma_rdata_s(i * 8 + 7 downto i * 8)
          <= ram_mem.read_byte(to_integer(a(27 downto 0)) + i);
      end loop;
    end if;
  end process;

  -- Display scanout read port (DECISIONS #25): combinational byte
  -- read from physical RAM, behavioural multiport in simulation;
  -- on FPGA this is a DDR read channel arbitrated against the core
  -- (and software cache-cleans the framebuffer, scanout is not
  -- D-cache coherent).
  fb_read : process(fb_addr_s, ram_version_r)
    variable a : unsigned(63 downto 0);
  begin
    a := unsigned(fb_addr_s);
    if a < RAM_SIZE_BYTES then
      fb_data_s <= ram_mem.read_byte(to_integer(a(27 downto 0)));
    else
      fb_data_s <= (others => '0');
    end if;
  end process;

  -- Behavioural SD card, SPI mode 0 (DECISIONS #19): MOSI sampled
  -- on SCK rising, MISO advanced on SCK falling.  Byte protocol:
  -- 6-byte commands (CRC7 checked), R1 after one 0xFF delay byte,
  -- CMD8/CMD58 4 extra bytes, CMD17 data token + 512 + CRC16,
  -- CMD24 token + 512 + CRC16 in, data response + busy zeros out.
  -- CS high resynchronises (queue cleared, partial byte dropped).
  sd_card_model : process(sd_sck_s, sd_cs_n_s)
    type in_state_t is (EXPECT_CMD, EXPECT_TOKEN, EXPECT_DATA,
                        EXPECT_CRC);
    type byte_arr6 is array (0 to 5) of unsigned(7 downto 0);
    type byte_arr512 is array (0 to 511) of unsigned(7 downto 0);
    variable in_state : in_state_t := EXPECT_CMD;
    variable ready_v : boolean := false;
    variable app_cmd_v : boolean := false;
    variable acmd41_tries_v : natural := 0;
    variable in_shift : unsigned(7 downto 0) := (others => '1');
    variable in_bits : natural range 0 to 8 := 0;
    variable out_byte : unsigned(7 downto 0) := (others => '1');
    variable out_bit : natural range 0 to 8 := 0;
    variable cmd_bytes : byte_arr6 := (others => (others => '0'));
    variable cmd_idx : natural range 0 to 6 := 0;
    variable data_buf : byte_arr512 := (others => (others => '0'));
    variable data_idx : natural range 0 to 512 := 0;
    variable data_lba : natural := 0;
    variable crc_v : unsigned(15 downto 0) := (others => '0');
    variable crc_rx_v : unsigned(15 downto 0) := (others => '0');
    variable byte_v : unsigned(7 downto 0);
    variable cmd_v : unsigned(7 downto 0);
    variable arg_v : unsigned(31 downto 0);
    variable r1_v : unsigned(7 downto 0);
  begin
    if SD_PRESENT = 0 then
      sd_miso_s <= '1';                    -- empty slot
    elsif rising_edge(sd_cs_n_s) then
      sd_queue.clear;
      in_state := EXPECT_CMD;
      in_bits := 0;
      cmd_idx := 0;
      sd_miso_s <= '1';
    elsif falling_edge(sd_cs_n_s) then
      in_bits := 0;
      cmd_idx := 0;
      in_state := EXPECT_CMD;
      out_byte := sd_queue.pop;
      out_bit := 0;
      sd_miso_s <= out_byte(7);
    elsif sd_cs_n_s = '0' and rising_edge(sd_sck_s) then
      in_shift := in_shift(6 downto 0) & sd_mosi_s;
      in_bits := in_bits + 1;
      if in_bits = 8 then
        in_bits := 0;
        byte_v := in_shift;
        case in_state is
          when EXPECT_CMD =>
            cmd_bytes(cmd_idx) := byte_v;
            cmd_idx := cmd_idx + 1;
            if cmd_idx = 6 then
              cmd_idx := 0;
              cmd_v := cmd_bytes(0) and x"3F";
              arg_v := cmd_bytes(1) & cmd_bytes(2)
                       & cmd_bytes(3) & cmd_bytes(4);
              r1_v := (others => '0');
              if cmd_bytes(5) /= (sd_crc7(cmd_v, arg_v) & '1') then
                r1_v := r1_v or x"08";     -- CRC error
              end if;
              sd_queue.push(x"FF");        -- Ncr delay byte
              if cmd_v = 0 then           -- CMD0: go idle
                ready_v := false;
                app_cmd_v := false;
                acmd41_tries_v := 0;
                sd_queue.push(r1_v or x"01");
              elsif cmd_v = 8 then        -- CMD8: voltage/pattern
                sd_queue.push(r1_v or x"01");
                sd_queue.push(x"00");
                sd_queue.push(x"00");
                sd_queue.push(x"01");
                sd_queue.push(x"AA");
              elsif cmd_v = 55 then       -- CMD55: app command next
                app_cmd_v := true;
                if ready_v then
                  sd_queue.push(r1_v);
                else
                  sd_queue.push(r1_v or x"01");
                end if;
              elsif cmd_v = 41 and app_cmd_v then
                app_cmd_v := false;
                acmd41_tries_v := acmd41_tries_v + 1;
                if acmd41_tries_v >= 2 then
                  ready_v := true;
                  sd_queue.push(r1_v);
                else
                  sd_queue.push(r1_v or x"01");
                end if;
              elsif cmd_v = 58 then       -- CMD58: OCR, CCS=1
                if ready_v then
                  sd_queue.push(r1_v);
                  sd_queue.push(x"C0");
                  sd_queue.push(x"FF");
                  sd_queue.push(x"80");
                  sd_queue.push(x"00");
                else
                  sd_queue.push(r1_v or x"01");
                  sd_queue.push(x"00");
                  sd_queue.push(x"00");
                  sd_queue.push(x"00");
                  sd_queue.push(x"00");
                end if;
              elsif cmd_v = 16 then       -- CMD16: block length
                if not ready_v then
                  sd_queue.push(r1_v or x"01");
                elsif arg_v /= 512 then
                  sd_queue.push(r1_v or x"40");
                else
                  sd_queue.push(r1_v);
                end if;
              elsif cmd_v = 17 then       -- CMD17: read block
                if not ready_v then
                  sd_queue.push(r1_v or x"01");
                elsif arg_v >= SD_BLOCKS then
                  sd_queue.push(r1_v or x"20");  -- address error
                else
                  sd_queue.push(r1_v);
                  sd_queue.push(x"FF");
                  sd_queue.push(x"FE");
                  crc_v := (others => '0');
                  for i in 0 to 511 loop
                    byte_v := unsigned(sd_card_mem.read_byte(
                      to_integer(arg_v), i));
                    sd_queue.push(byte_v);
                    crc_v := sd_crc16(crc_v, byte_v);
                  end loop;
                  sd_queue.push(crc_v(15 downto 8));
                  sd_queue.push(crc_v(7 downto 0));
                  sd_reads_r <= sd_reads_r + 1;
                end if;
              elsif cmd_v = 24 then       -- CMD24: write block
                if not ready_v then
                  sd_queue.push(r1_v or x"01");
                elsif arg_v >= SD_BLOCKS then
                  sd_queue.push(r1_v or x"20");
                else
                  sd_queue.push(r1_v);
                  data_lba := to_integer(arg_v);
                  in_state := EXPECT_TOKEN;
                end if;
              else                         -- illegal command
                if ready_v then
                  sd_queue.push(r1_v or x"04");
                else
                  sd_queue.push(r1_v or x"05");
                end if;
                app_cmd_v := false;
              end if;
            end if;
          when EXPECT_TOKEN =>
            if byte_v = x"FE" then
              data_idx := 0;
              crc_v := (others => '0');
              in_state := EXPECT_DATA;
            end if;                        -- 0xFF gap bytes ignored
          when EXPECT_DATA =>
            data_buf(data_idx) := byte_v;
            crc_v := sd_crc16(crc_v, byte_v);
            data_idx := data_idx + 1;
            if data_idx = 512 then
              data_idx := 0;
              crc_rx_v := (others => '0');
              in_state := EXPECT_CRC;
            end if;
          when EXPECT_CRC =>
            crc_rx_v := crc_rx_v(7 downto 0) & byte_v;
            data_idx := data_idx + 1;
            if data_idx = 2 then
              data_idx := 0;
              in_state := EXPECT_CMD;
              sd_queue.push(x"FF");
              if crc_rx_v = crc_v then
                for i in 0 to 511 loop
                  sd_card_mem.write_byte(
                    data_lba, i, std_logic_vector(data_buf(i)));
                end loop;
                sd_card_mem.mark_written(data_lba);
                sd_queue.push(x"E5");      -- data accepted
                sd_queue.push(x"00");      -- busy while programming
                sd_queue.push(x"00");
                sd_queue.push(x"00");
                sd_queue.push(x"00");
                sd_writes_r <= sd_writes_r + 1;
              else
                sd_queue.push(x"EB");      -- CRC error, rejected
              end if;
            end if;
        end case;
      end if;
    elsif sd_cs_n_s = '0' and falling_edge(sd_sck_s) then
      out_bit := out_bit + 1;
      if out_bit = 8 then
        out_bit := 0;
        out_byte := sd_queue.pop;
      end if;
      sd_miso_s <= out_byte(7 - out_bit);
    end if;
  end process sd_card_model;

  -- combinational instruction read
  imem_read : process(imem_addr, ram_version_r, rom_fetch_data_s)
    variable a : unsigned(63 downto 0);
  begin
    a := unsigned(imem_addr);
    if a >= x"0000000020000000"
       and a < x"0000000020010000" then
      imem_data <= rom_fetch_data_s;      -- boot ROM (#26)
    elsif a + 4 <= RAM_SIZE then
      imem_data <= ram_mem.read_byte(to_integer(a(27 downto 0)) + 3)
                 & ram_mem.read_byte(to_integer(a(27 downto 0)) + 2)
                 & ram_mem.read_byte(to_integer(a(27 downto 0)) + 1)
                 & ram_mem.read_byte(to_integer(a(27 downto 0)));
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
      base := to_integer(a(27 downto 0));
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
        file_open(in_f, PS2_KBD_FILE, read_mode);
        idx := 0;
        while not endfile(in_f) loop
          readline(in_f, l);
          if l'length >= 2 and idx < MAX_IO then
            byte_v := to_unsigned(hexval(l(1)) * 16 + hexval(l(2)), 8);
            ps2_kbd_mem.write_byte(idx, std_logic_vector(byte_v));
            idx := idx + 1;
          end if;
        end loop;
        file_close(in_f);
        ps2_kbd_count_r <= idx;
        file_open(in_f, PS2_MOUSE_FILE, read_mode);
        idx := 0;
        while not endfile(in_f) loop
          readline(in_f, l);
          if l'length >= 2 and idx < MAX_IO then
            byte_v := to_unsigned(hexval(l(1)) * 16 + hexval(l(2)), 8);
            ps2_mouse_mem.write_byte(idx, std_logic_vector(byte_v));
            idx := idx + 1;
          end if;
        end loop;
        file_close(in_f);
        ps2_mouse_count_r <= idx;
        file_open(in_f, SD_FILE, read_mode);
        idx := 0;
        while not endfile(in_f) loop
          readline(in_f, l);
          if l'length >= 2 then
            byte_v := to_unsigned(hexval(l(1)) * 16 + hexval(l(2)), 8);
            sd_card_mem.write_byte(idx / 512, idx mod 512,
                                   std_logic_vector(byte_v));
            sd_card_mem.mark_written(idx / 512);
            idx := idx + 1;
          end if;
        end loop;
        file_close(in_f);
        file_open(in_f, ETH_RX_FILE, read_mode);
        idx := 0;
        while not endfile(in_f) loop
          readline(in_f, l);
          if l'length >= 3 and idx < MAX_IO then
            eth_rx_mem.write_byte(idx, std_logic_vector(to_unsigned(
              hexval(l(2)) * 16 + hexval(l(3)), 8)));
            if l(1) = '1' then
              eth_rx_last_mem.write_byte(idx, x"01");
            else
              eth_rx_last_mem.write_byte(idx, x"00");
            end if;
            idx := idx + 1;
          end if;
        end loop;
        file_close(in_f);
        eth_rx_count_r <= idx;
        ram_version_r <= ram_version_r + 1;
      else
        a := unsigned(dmem_addr);
        sz := to_integer(unsigned(dmem_size));
        if eff_we_s = '1' then
          if a = UART_DATA then
            if tx_count_r < MAX_IO then
              tx_mem.write_byte(tx_count_r, dmem_wdata(7 downto 0));
              tx_count_r <= tx_count_r + 1;
            end if;
          elsif a = UART_STAT then
            null;                                    -- status is read-only
          elsif a < RAM_SIZE then
            for i in 0 to 7 loop
              if i < sz and to_integer(a(27 downto 0)) + i < RAM_SIZE then
                ram_mem.write_byte(to_integer(a(27 downto 0)) + i,
                  dmem_wdata(i * 8 + 7 downto i * 8));
              end if;
            end loop;
            ram_version_r <= ram_version_r + 1;
          end if;
        end if;
        if dma_ack_s = '1' and dma_req_s = '1' and dma_we_s = '1'
           and unsigned(dma_addr_s) + 4 <= RAM_SIZE then
          for i in 0 to 3 loop
            ram_mem.write_byte(
              to_integer(unsigned(dma_addr_s(27 downto 0))) + i,
              dma_wdata_s(i * 8 + 7 downto i * 8));
          end loop;
          ram_version_r <= ram_version_r + 1;
        end if;
        if eff_re_s = '1' and a = UART_DATA and rx_idx_r < rx_count_r then
          rx_idx_r <= rx_idx_r + 1;                  -- consume RX byte
        end if;
        -- PS/2 injection: one byte per cycle per port after reset.
        if rst = '0' and ps2_kbd_idx_r < ps2_kbd_count_r then
          ps2_kbd_rx_data_s <= ps2_kbd_mem.read_byte(ps2_kbd_idx_r);
          ps2_kbd_rx_valid_s <= '1';
          ps2_kbd_idx_r <= ps2_kbd_idx_r + 1;
        else
          ps2_kbd_rx_valid_s <= '0';
        end if;
        if rst = '0' and ps2_mouse_idx_r < ps2_mouse_count_r then
          ps2_mouse_rx_data_s <= ps2_mouse_mem.read_byte(ps2_mouse_idx_r);
          ps2_mouse_rx_valid_s <= '1';
          ps2_mouse_idx_r <= ps2_mouse_idx_r + 1;
        else
          ps2_mouse_rx_valid_s <= '0';
        end if;
        if ps2_kbd_tx_valid_s = '1'
           and ps2_kbd_tx_count_r < MAX_IO then
          ps2_kbd_tx_mem.write_byte(ps2_kbd_tx_count_r,
                                    ps2_kbd_tx_data_s);
          ps2_kbd_tx_count_r <= ps2_kbd_tx_count_r + 1;
        end if;
        if ps2_mouse_tx_valid_s = '1'
           and ps2_mouse_tx_count_r < MAX_IO then
          ps2_mouse_tx_mem.write_byte(ps2_mouse_tx_count_r,
                                      ps2_mouse_tx_data_s);
          ps2_mouse_tx_count_r <= ps2_mouse_tx_count_r + 1;
        end if;
        -- Ethernet peer injection: one wire byte per cycle.
        if rst = '0' and eth_rx_idx_r < eth_rx_count_r then
          eth_rx_data_s <= eth_rx_mem.read_byte(eth_rx_idx_r);
          eth_rx_valid_s <= '1';
          eth_rx_last_s <= eth_rx_last_mem.read_byte(eth_rx_idx_r)(0);
          eth_rx_idx_r <= eth_rx_idx_r + 1;
        else
          eth_rx_valid_s <= '0';
          eth_rx_last_s <= '0';
        end if;
        if aud_valid_s = '1' then
          for i in 0 to 3 loop
            if i < to_integer(unsigned(aud_len_s))
               and aud_tx_count_r + i < MAX_IO then
              aud_tx_mem.write_byte(aud_tx_count_r + i,
                aud_data_s(i * 8 + 7 downto i * 8));
            end if;
          end loop;
          aud_tx_count_r <= aud_tx_count_r
            + to_integer(unsigned(aud_len_s));
          aud_tx_frames_r <= aud_tx_frames_r + 1;
        end if;
        if eth_tx_valid_s = '1' and eth_tx_count_r < MAX_IO then
          eth_tx_mem.write_byte(eth_tx_count_r, eth_tx_data_s);
          eth_tx_count_r <= eth_tx_count_r + 1;
          if eth_tx_last_s = '1' then
            eth_tx_frames_r <= eth_tx_frames_r + 1;
          end if;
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
    write(l, string'("SD_READS ") & integer'image(sd_reads_r));
    writeline(out_f, l);
    write(l, string'("SD_WRITES ") & integer'image(sd_writes_r));
    writeline(out_f, l);
    for i in 0 to MAX_IO - 1 loop
      if i < ps2_kbd_tx_count_r then
        uart_hex(2 * i + 1 to 2 * i + 2)
          := hex8(ps2_kbd_tx_mem.read_byte(i));
      end if;
    end loop;
    if ps2_kbd_tx_count_r > 0 then
      write(l, string'("PS2_KBD_TX ")
               & uart_hex(1 to 2 * ps2_kbd_tx_count_r));
    else
      write(l, string'("PS2_KBD_TX "));
    end if;
    writeline(out_f, l);
    for i in 0 to MAX_IO - 1 loop
      if i < ps2_mouse_tx_count_r then
        uart_hex(2 * i + 1 to 2 * i + 2)
          := hex8(ps2_mouse_tx_mem.read_byte(i));
      end if;
    end loop;
    if ps2_mouse_tx_count_r > 0 then
      write(l, string'("PS2_MOUSE_TX ")
               & uart_hex(1 to 2 * ps2_mouse_tx_count_r));
    else
      write(l, string'("PS2_MOUSE_TX "));
    end if;
    writeline(out_f, l);
    for i in 0 to MAX_IO - 1 loop
      if i < eth_tx_count_r then
        uart_hex(2 * i + 1 to 2 * i + 2)
          := hex8(eth_tx_mem.read_byte(i));
      end if;
    end loop;
    if eth_tx_count_r > 0 then
      write(l, string'("ETH_TX ") & uart_hex(1 to 2 * eth_tx_count_r));
    else
      write(l, string'("ETH_TX "));
    end if;
    writeline(out_f, l);
    write(l, string'("ETH_TX_FRAMES ")
             & integer'image(eth_tx_frames_r));
    writeline(out_f, l);
    for i in 0 to MAX_IO - 1 loop
      if i < aud_tx_count_r then
        uart_hex(2 * i + 1 to 2 * i + 2)
          := hex8(aud_tx_mem.read_byte(i));
      end if;
    end loop;
    if aud_tx_count_r > 0 then
      write(l, string'("AUDIO_TX ") & uart_hex(1 to 2 * aud_tx_count_r));
    else
      write(l, string'("AUDIO_TX "));
    end if;
    writeline(out_f, l);
    write(l, string'("AUDIO_TX_FRAMES ")
             & integer'image(aud_tx_frames_r));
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
