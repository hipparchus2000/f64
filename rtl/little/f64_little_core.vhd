-- f64 little core: small in-order hart for the 1 OOO + 3 little
-- shape (docs/QUAD-SHAPE.md).  Simulation slice, VHDL only.
--
-- Drop-in port/generic compatibility with f64_core (the OOO hart):
-- same generics, same imem/dmem ports, same C2 coherence
-- request/grant/install-ack + snoop share/invalidate/flush
-- handshake, same MMIO request/grant stall, same wait-state
-- mem_ready/mem_req beat protocol, same trace/debug ports.
-- rtl/quad/f64_quad_top.vhd selects it per hart via LITTLE_MASK.
--
-- Microarchitecture: one instruction at a time, no speculation,
-- no prediction, no rename/ROB/issue queues/LSQ.  A single FSM
-- walks fetch -> execute -> (translate / line access / MMIO /
-- divide) -> retire, so traps and interrupts are precise by
-- construction and TSO is program order.  One unified direct-
-- mapped 64-line x 32-byte MESI cache (2 KiB) serves fetch and
-- data: self-modifying code and FENCE.I need no I/D split
-- bookkeeping, and a snoop touches exactly one array.  Page
-- tables are walked on every access when paging is on (no TLB;
-- SFENCE.VMA is a NOP), PTE reads go through the coherent cache.
-- Divide/remainder iterate bit-by-bit (<=64 cycles); multiply is
-- combinational (DSP-shaped).  Cache arrays are variables in the
-- clocked process (registers + muxes if synthesised as-is):
-- LUT/Fmax are UNKNOWN, no board claim; BRAM inference for the
-- cache and a pipelined multiplier are board-stage work.
--
-- ISA scope (honest): the full integer ISA, S/U modes, traps/
-- interrupts, CSR file, PMP, Sv39-style paging, LR/SC/AMO
-- atomics, CACHE maintenance and the SoC MMIO decode are
-- implemented.  Scalar FP and 128-bit SIMD are NOT: opcodes
-- 0x30-0x3D trap illegal (cause 2, stval = instruction) so an
-- S-mode handler can migrate/emulate, and sarch advertises only
-- atomics + paging (0x14, VLEN 0) instead of the OOO 0x1017.
-- Software must pin FP/vector work to the OOO hart (or trap-
-- emulate) until/unless a little FP slice lands.  fcsr storage
-- exists and obeys the FS gate, but no FP instruction executes.
-- Crypto (0x50) traps illegal, as on the OOO core.
--
-- Coherence notes: a line transaction acquires the directory
-- grant BEFORE victim writeback/fill, so the fabric install
-- hold excludes peer snoops mid-fill.  An S->M upgrade whose
-- line is snooped away while the grant is queued cancels:
-- the grant is still dropped + install-acked (fabric release),
-- then the access retries as a miss.  Snoops are acked (with
-- dirty flush) even when halted, and deferred only while a
-- writeback/fill beat sequence for that index is in flight
-- (it progresses without the fabric, so no deadlock).
-- CACHE clean of an M line writes back and drops to E, matching
-- the OOO core; invalidate/flush drop the line.  Directory
-- present bits may go stale after clean eviction/invalidate:
-- extra snoops ack with no copy, as on the OOO core.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_little_core is
  generic (
    RAM_SIZE_BYTES : natural := 262144;
    RESET_PC : natural := 536870912;  -- 0x20000000 boot ROM
    HART_ID : natural := 0;
    COHERENT : boolean := false
  );
  port (
    clk : in std_logic;
    rst : in std_logic;
    imem_addr : out std_logic_vector(63 downto 0);
    imem_data : in  std_logic_vector(31 downto 0);
    dmem_addr  : out std_logic_vector(63 downto 0);
    dmem_wdata : out std_logic_vector(63 downto 0);
    dmem_rdata : in  std_logic_vector(63 downto 0);
    dmem_we    : out std_logic;
    dmem_re    : out std_logic;
    dmem_size  : out std_logic_vector(3 downto 0);
    irq_software : in std_logic;
    irq_timer    : in std_logic;
    irq_external : in std_logic;
    dbg_pc       : out std_logic_vector(63 downto 0);
    dbg_halted   : out std_logic;
    dbg_cause    : out std_logic_vector(63 downto 0);
    dbg_reg_addr : in  std_logic_vector(4 downto 0);
    dbg_reg_data : out std_logic_vector(63 downto 0);
    dbg_icache_hits   : out std_logic_vector(63 downto 0);
    dbg_icache_misses : out std_logic_vector(63 downto 0);
    dbg_dcache_hits   : out std_logic_vector(63 downto 0);
    dbg_dcache_misses : out std_logic_vector(63 downto 0);
    trace_valid        : out std_logic_vector(1 downto 0);
    trace_wide         : out std_logic_vector(1 downto 0);
    trace_pc0          : out std_logic_vector(63 downto 0);
    trace_pc1          : out std_logic_vector(63 downto 0);
    trace_rd0          : out std_logic_vector(7 downto 0);
    trace_rd1          : out std_logic_vector(7 downto 0);
    trace_val0         : out std_logic_vector(127 downto 0);
    trace_val1         : out std_logic_vector(127 downto 0);
    trace_mispredict   : out std_logic;
    trace_mispredict_pc : out std_logic_vector(63 downto 0);
    trace_rob_full     : out std_logic;
    store_commit_valid : out std_logic;
    store_commit_addr  : out std_logic_vector(63 downto 0);
    snoop_valid : in std_logic := '0';
    snoop_addr  : in std_logic_vector(63 downto 0) := (others => '0');
    snoop_share : in std_logic := '0';
    snoop_ack   : out std_logic;
    snoop_flush_valid : out std_logic;
    snoop_flush_addr  : out std_logic_vector(63 downto 0);
    snoop_flush_data  : out std_logic_vector(255 downto 0);
    coh_req_valid : out std_logic;
    coh_req_write : out std_logic;
    coh_req_addr  : out std_logic_vector(63 downto 0);
    coh_req_id_o  : out std_logic;
    coh_install_ack_o : out std_logic;
    coh_grant_valid : in std_logic := '0';
    coh_grant_state : in std_logic_vector(1 downto 0) := "01";
    mmio_req_o    : out std_logic;
    mmio_grant_i  : in std_logic := '1';
    mem_ready_i   : in std_logic := '1';
    mem_req_valid_o : out std_logic;
    mem_req_write_o : out std_logic;
    mem_req_imem_o  : out std_logic
  );
end entity f64_little_core;

architecture rtl of f64_little_core is
  subtype u64 is unsigned(63 downto 0);
  type regfile_t is array (0 to 31) of u64;
  type pmpaddr_t is array (0 to 7) of u64;

  constant RAM_SIZE   : natural := RAM_SIZE_BYTES;
  constant UART_DATA  : u64 := x"0000000010000000";
  constant UART_STAT  : u64 := x"0000000010000008";
  constant TIMER_BASE : u64 := x"0000000010001000";
  constant GPIO_BASE  : u64 := x"0000000010002000";
  constant PLIC_BASE  : u64 := x"0000000010003000";
  constant SD_BASE    : u64 := x"0000000010005000";
  constant PS2_BASE   : u64 := x"0000000010006000";
  constant DDR_BASE   : u64 := x"0000000010007000";
  constant DISP_BASE  : u64 := x"0000000010008000";
  constant ETH_BASE   : u64 := x"0000000010009000";
  constant AUDIO_BASE : u64 := x"000000001000B000";
  constant INF_BASE   : u64 := x"000000001000C000";
  constant BLIT_BASE  : u64 := x"000000001000D000";
  constant BOOTROM_BASE : u64 := x"0000000020000000";
  -- sarch: bit2 atomics + bit4 paging, VLEN 0 (no FP/SIMD here).
  constant SARCH_LITTLE : u64 := x"0000000000000014";

  function reg_slot(addr : u64; base : u64; lo : natural; hi : natural)
    return boolean is
    variable off : u64;
  begin
    if addr < base then return false; end if;
    off := addr - base;
    return off >= to_unsigned(lo, 64) and off <= to_unsigned(hi, 64)
       and off(2 downto 0) = "000";
  end function;

  -- MMIO decode mirrored from f64_core so traps/side effects match
  -- the OOO hart address for address.
  function mmio_load_ok(addr : u64) return boolean is
  begin
    return addr = UART_DATA or addr = UART_STAT
      or (addr >= BOOTROM_BASE and addr < BOOTROM_BASE + 16#10000#)
      or reg_slot(addr, DDR_BASE, 16#00#, 16#10#)
      or reg_slot(addr, DISP_BASE, 16#00#, 16#50#)
      or (reg_slot(addr, ETH_BASE, 16#00#, 16#80#)
          and addr /= ETH_BASE + 16#30#
          and addr /= ETH_BASE + 16#40#)
      or (addr >= ETH_BASE + 16#800# and addr < ETH_BASE + 16#1000#)
      or (addr >= ETH_BASE + 16#1000# and addr < ETH_BASE + 16#1800#)
      or (reg_slot(addr, AUDIO_BASE, 16#00#, 16#70#)
          and addr /= AUDIO_BASE + 16#30#)
      or (addr >= AUDIO_BASE + 16#800# and addr < AUDIO_BASE + 16#1000#)
      or reg_slot(addr, INF_BASE, 16#00#, 16#40#)
      or reg_slot(addr, BLIT_BASE, 16#00#, 16#48#)
      or reg_slot(addr, INF_BASE + 16#80#, 0, 16#30#)
      or reg_slot(addr, BLIT_BASE + 16#80#, 0, 16#30#)
      or reg_slot(addr, TIMER_BASE, 16#00#, 16#08#)
      or reg_slot(addr, TIMER_BASE, 16#10#, 16#28#)
      or reg_slot(addr, TIMER_BASE, 16#40#, 16#58#)
      or reg_slot(addr, GPIO_BASE, 16#00#, 16#20#)
      or reg_slot(addr, PLIC_BASE, 16#000#, 16#0F8#)
      or addr = PLIC_BASE + 16#100#
      or (reg_slot(addr, PLIC_BASE + 16#1000#, 0, 16#F0#)
          and (addr(5 downto 0) = "000000"
               or addr(5 downto 0) = "001000"
               or addr(5 downto 0) = "010000"))
      or reg_slot(addr, SD_BASE, 16#08#, 16#28#)
      or reg_slot(addr, PS2_BASE, 16#00#, 16#20#)
      or reg_slot(addr, PS2_BASE + 16#100#, 16#00#, 16#20#)
      or (addr >= SD_BASE + 16#200# and addr < SD_BASE + 16#400#);
  end function;

  function mmio_store_ok(addr : u64) return boolean is
  begin
    return addr = UART_DATA
      or addr = TIMER_BASE
      or reg_slot(addr, TIMER_BASE, 16#10#, 16#28#)
      or reg_slot(addr, TIMER_BASE, 16#40#, 16#58#)
      or addr = GPIO_BASE or addr = GPIO_BASE + 8
      or addr = GPIO_BASE + 16#18#
      or addr = GPIO_BASE + 16#28# or addr = GPIO_BASE + 16#30#
      or reg_slot(addr, PLIC_BASE, 16#008#, 16#0F8#)
      or (reg_slot(addr, PLIC_BASE + 16#1000#, 0, 16#F0#)
          and (addr(5 downto 0) = "000000"
               or addr(5 downto 0) = "001000"
               or addr(5 downto 0) = "010000"))
      or reg_slot(addr, DISP_BASE, 16#00#, 16#38#)
      or addr = ETH_BASE or addr = ETH_BASE + 8
      or addr = ETH_BASE + 16#10# or addr = ETH_BASE + 16#18#
      or addr = ETH_BASE + 16#20# or addr = ETH_BASE + 16#28#
      or addr = ETH_BASE + 16#30# or addr = ETH_BASE + 16#40#
      or (addr >= ETH_BASE + 16#800# and addr < ETH_BASE + 16#1000#)
      or addr = AUDIO_BASE or addr = AUDIO_BASE + 8
      or addr = AUDIO_BASE + 16#10# or addr = AUDIO_BASE + 16#18#
      or addr = AUDIO_BASE + 16#20# or addr = AUDIO_BASE + 16#28#
      or addr = AUDIO_BASE + 16#30# or addr = AUDIO_BASE + 16#40#
      or (addr >= AUDIO_BASE + 16#800# and addr < AUDIO_BASE + 16#1000#)
      or reg_slot(addr, INF_BASE, 16#00#, 16#40#)
      or reg_slot(addr, BLIT_BASE, 16#00#, 16#48#)
      or addr = INF_BASE + 16#88# or addr = INF_BASE + 16#90#
      or addr = INF_BASE + 16#A0#
      or addr = BLIT_BASE + 16#88# or addr = BLIT_BASE + 16#90#
      or addr = BLIT_BASE + 16#A0#
      or addr = SD_BASE or addr = SD_BASE + 16#08#
      or addr = SD_BASE + 16#10# or addr = SD_BASE + 16#18#
      or addr = SD_BASE + 16#28#
      or (addr >= SD_BASE + 16#200# and addr < SD_BASE + 16#400#)
      or addr = PS2_BASE or addr = PS2_BASE + 8
      or addr = PS2_BASE + 16#18# or addr = PS2_BASE + 16#20#
      or addr = PS2_BASE + 16#100# or addr = PS2_BASE + 16#108#
      or addr = PS2_BASE + 16#118# or addr = PS2_BASE + 16#120#;
  end function;

  function sext32(v : unsigned(31 downto 0)) return u64 is
  begin
    return unsigned(resize(signed(v), 64));
  end function;

  -- PMP, golden-model semantics: mode 2 is reserved = no match
  -- (the OOO RTL treats it as NA4; that divergence is pre-existing
  -- and the little core follows the golden model).
  -- perm: 0=read 1=write 2=execute.  First match decides; U always
  -- checked, S only when locked; no match faults U, passes S.
  function pmp_fault(cfg : u64; addrs : pmpaddr_t; mode_s : boolean;
                     addr : u64; perm : integer) return boolean is
    variable b : unsigned(7 downto 0);
    variable mode : integer;
    variable match : boolean;
    variable base, top : u64;
    variable t : integer;
    variable allow : boolean;
  begin
    for i in 0 to 7 loop
      b := resize(shift_right(cfg, i * 8), 8);
      mode := to_integer(b(4 downto 3));
      match := false;
      if mode = 1 then
        if i = 0 then base := (others => '0');
        else base := shift_left(addrs(i - 1), 2); end if;
        top := shift_left(addrs(i), 2);
        match := (addr >= base) and (addr < top);
      elsif mode = 3 then
        t := 0;
        for k in 0 to 61 loop
          exit when t >= 62 or addrs(i)(t) = '0';
          t := t + 1;
        end loop;
        match := shift_right(shift_right(addr, 2), t + 1)
                 = shift_right(addrs(i), t + 1);
      end if;
      if match then
        if mode_s and b(7) = '0' then
          return false;
        end if;
        case perm is
          when 0 => allow := b(0) = '1';
          when 1 => allow := b(1) = '1';
          when others => allow := b(2) = '1';
        end case;
        return not allow;
      end if;
    end loop;
    return not mode_s;
  end function;

  function pmp_fault_range(cfg : u64; addrs : pmpaddr_t;
                           mode_s : boolean; addr : u64;
                           size : natural; perm : integer)
    return boolean is
  begin
    for i in 0 to 7 loop
      if i < size and pmp_fault(cfg, addrs, mode_s,
                                addr + to_unsigned(i, 64), perm) then
        return true;
      end if;
    end loop;
    return false;
  end function;

  -- Leaf PTE permission, golden _pte_perm_ok.
  -- kind 0=fetch 1=load 2=store 3=cache.
  function pte_perm_ok(flags : unsigned(7 downto 0); kind : integer;
                       mode_s : boolean; sum : boolean; mxr : boolean)
    return boolean is
  begin
    if kind = 0 then
      if not (flags(3) = '1' or (mxr and flags(1) = '1')) then
        return false;
      end if;
      if flags(4) = '1' then
        if mode_s then return false; end if;
      elsif not mode_s then
        return false;
      end if;
    else
      if kind = 1 then
        if not (flags(1) = '1' or (mxr and flags(3) = '1')) then
          return false;
        end if;
      elsif kind = 2 then
        if flags(2) = '0' then return false; end if;
      else
        if not (flags(1) = '1' or flags(2) = '1'
                or (mxr and flags(3) = '1')) then
          return false;
        end if;
      end if;
      if flags(4) = '1' then
        if mode_s and not sum then return false; end if;
      elsif not mode_s then
        return false;
      end if;
    end if;
    if flags(6) = '0' then return false; end if;  -- A fault-to-OS
    if kind = 2 and flags(7) = '0' then return false; end if;  -- D
    return true;
  end function;

  -- Integer ALU_R excluding divide/remainder (iterative unit).
  function alu_r(funct : integer; a : u64; b : u64) return u64 is
    variable sa : signed(63 downto 0) := signed(a);
    variable sb : signed(63 downto 0) := signed(b);
    variable sh : integer := to_integer(b(5 downto 0));
    variable sh32 : integer := to_integer(b(4 downto 0));
    variable p_s : signed(255 downto 0);
    variable p_u : unsigned(255 downto 0);
    variable r : u64 := (others => '0');
    variable cnt : integer;
    variable a32 : unsigned(31 downto 0) := a(31 downto 0);
    variable b32 : unsigned(31 downto 0) := b(31 downto 0);
  begin
    case funct is
      when 0 => r := a + b;
      when 1 => r := a - b;
      when 2 => r := a and b;
      when 3 => r := a or b;
      when 4 => r := a xor b;
      when 5 => r := shift_left(a, sh);
      when 6 => r := shift_right(a, sh);
      when 7 => r := unsigned(shift_right(sa, sh));
      when 8 => if sa < sb then r := to_unsigned(1, 64); end if;
      when 9 => if a < b then r := to_unsigned(1, 64); end if;
      when 10 => r := resize(a * b, 64);
      when 11 =>
        p_s := resize(sa, 128) * resize(sb, 128);
        r := unsigned(p_s(127 downto 64));
      when 12 =>
        p_s := resize(sa, 128) * signed(resize(b, 128));
        r := unsigned(p_s(127 downto 64));
      when 13 =>
        p_u := resize(a, 128) * resize(b, 128);
        r := p_u(127 downto 64);
      when 18 => r := rotate_left(a, sh);
      when 19 => r := rotate_right(a, sh);
      when 20 =>
        cnt := 64;
        for i in 63 downto 0 loop
          if a(i) = '1' then cnt := 63 - i; exit; end if;
        end loop;
        r := to_unsigned(cnt, 64);
      when 21 =>
        cnt := 64;
        for i in 0 to 63 loop
          if a(i) = '1' then cnt := i; exit; end if;
        end loop;
        r := to_unsigned(cnt, 64);
      when 22 =>
        cnt := 0;
        for i in 0 to 63 loop
          if a(i) = '1' then cnt := cnt + 1; end if;
        end loop;
        r := to_unsigned(cnt, 64);
      when 23 => if sa < sb then r := a; else r := b; end if;
      when 24 => if sa > sb then r := a; else r := b; end if;
      when 25 => if a < b then r := a; else r := b; end if;
      when 26 => if a > b then r := a; else r := b; end if;
      when 27 =>
        for i in 0 to 7 loop
          r(63 - i * 8 downto 56 - i * 8) := a(i * 8 + 7 downto i * 8);
        end loop;
      when 28 => r := sext32(a32 + b32);
      when 29 => r := sext32(a32 - b32);
      when 30 => r := sext32(shift_left(a32, sh32));
      when 31 => r := sext32(shift_right(a32, sh32));
      when 32 => r := sext32(unsigned(shift_right(signed(a32), sh32)));
      when 33 => r := sext32(resize(a32 * b32, 32));
      when 38 => r := unsigned(resize(signed(a(7 downto 0)), 64));
      when 39 => r := unsigned(resize(signed(a(15 downto 0)), 64));
      when 40 => r := sext32(a32);
      when others => r := (others => '0');
    end case;
    return r;
  end function;

  function is_unary(funct : integer) return boolean is
  begin
    return funct = 20 or funct = 21 or funct = 22 or funct = 27
        or funct = 38 or funct = 39 or funct = 40;
  end function;

  function is_div(funct : integer) return boolean is
  begin
    return (funct >= 14 and funct <= 17)
        or (funct >= 34 and funct <= 37);
  end function;

  -- registered outputs
  signal imem_addr_r : std_logic_vector(63 downto 0) := (others => '0');
  signal dmem_addr_r, dmem_wdata_r : std_logic_vector(63 downto 0)
    := (others => '0');
  signal dmem_we_r, dmem_re_r : std_logic := '0';
  signal dmem_size_r : std_logic_vector(3 downto 0) := x"8";
  signal mem_req_valid_r, mem_req_write_r, mem_req_imem_r
    : std_logic := '0';
  signal dbg_pc_r : std_logic_vector(63 downto 0) := (others => '0');
  signal dbg_halted_r : std_logic := '0';
  signal dbg_cause_r : std_logic_vector(63 downto 0) := (others => '0');
  signal ic_hits_r, ic_misses_r, dc_hits_r, dc_misses_r : u64
    := (others => '0');
  signal regs_sig : regfile_t := (others => (others => '0'));
  signal trace_valid_r : std_logic_vector(1 downto 0) := "00";
  signal trace_pc0_r : u64 := (others => '0');
  signal trace_rd0_r : signed(7 downto 0) := (others => '0');
  signal trace_val0_r : u64 := (others => '0');
  signal store_commit_valid_r : std_logic := '0';
  signal store_commit_addr_r : u64 := (others => '0');
  signal snoop_flush_valid_r, snoop_ack_r : std_logic := '0';
  signal snoop_flush_addr_r : u64 := (others => '0');
  signal snoop_flush_data_r : std_logic_vector(255 downto 0)
    := (others => '0');
  signal coh_req_valid_r, coh_req_write_r, coh_req_id_r : std_logic
    := '0';
  signal coh_req_addr_r : u64 := (others => '0');
  signal coh_install_ack_r : std_logic := '0';
  signal mmio_req_r : std_logic := '0';
  type state_t is (
    ST_FETCH, ST_FETCH_PA, ST_FETCH_LINE, ST_ROM_BEAT, ST_EXEC,
    ST_WFI, ST_DIV,
    ST_TRANS, ST_WALK_REQ, ST_WALK_EVAL,
    ST_MEM_PA, ST_MEM_LINE, ST_MMIO_WAIT, ST_MMIO_BEAT,
    ST_AT_PA1, ST_AT_PA2, ST_AT_LINE,
    ST_CACHE_PA, ST_CACHE_APPLY,
    ST_LINE, ST_COH_WAIT, ST_WB, ST_FILL,
    ST_HALT);
  type line_arr_t is array (0 to 63) of std_logic_vector(255 downto 0);
  type tag_arr_t is array (0 to 63) of u64;
  type mesi_arr_t is array (0 to 63) of natural range 0 to 3;
  type valid_arr_t is array (0 to 63) of boolean;

  function line_base(pa : u64) return u64 is
  begin
    return pa(63 downto 5) & "00000";
  end function;
  function line_idx(pa : u64) return natural is
  begin
    return to_integer(pa(10 downto 5));
  end function;
begin
  imem_addr <= imem_addr_r;
  dmem_addr <= dmem_addr_r;
  dmem_wdata <= dmem_wdata_r;
  dmem_we <= dmem_we_r;
  dmem_re <= dmem_re_r;
  dmem_size <= dmem_size_r;
  mem_req_valid_o <= mem_req_valid_r;
  mem_req_write_o <= mem_req_write_r;
  mem_req_imem_o <= mem_req_imem_r;
  dbg_pc <= dbg_pc_r;
  dbg_halted <= dbg_halted_r;
  dbg_cause <= dbg_cause_r;
  dbg_reg_data <= std_logic_vector(
    regs_sig(to_integer(unsigned(dbg_reg_addr))));
  dbg_icache_hits <= std_logic_vector(ic_hits_r);
  dbg_icache_misses <= std_logic_vector(ic_misses_r);
  dbg_dcache_hits <= std_logic_vector(dc_hits_r);
  dbg_dcache_misses <= std_logic_vector(dc_misses_r);
  trace_valid <= trace_valid_r;
  trace_wide <= "00";
  trace_pc0 <= std_logic_vector(trace_pc0_r);
  trace_pc1 <= (others => '0');
  trace_rd0 <= std_logic_vector(trace_rd0_r);
  trace_rd1 <= x"FF";
  trace_val0 <= std_logic_vector(resize(trace_val0_r, 128));
  trace_val1 <= (others => '0');
  trace_mispredict <= '0';
  trace_mispredict_pc <= (others => '0');
  trace_rob_full <= '0';
  store_commit_valid <= store_commit_valid_r;
  store_commit_addr <= std_logic_vector(store_commit_addr_r);
  snoop_ack <= snoop_ack_r;
  snoop_flush_valid <= snoop_flush_valid_r;
  snoop_flush_addr <= std_logic_vector(snoop_flush_addr_r);
  snoop_flush_data <= snoop_flush_data_r;
  coh_req_valid <= coh_req_valid_r;
  coh_req_write <= coh_req_write_r;
  coh_req_addr <= std_logic_vector(coh_req_addr_r);
  coh_req_id_o <= coh_req_id_r;
  coh_install_ack_o <= coh_install_ack_r;
  mmio_req_o <= mmio_req_r;

  core : process(clk)
    variable state_v : state_t := ST_FETCH;
    variable regs_v : regfile_t := (others => (others => '0'));
    variable pc_v : u64 := to_unsigned(RESET_PC, 64);
    variable instr_v : std_logic_vector(31 downto 0) := (others => '0');
    variable mode_s_v : boolean := true;
    variable halted_v : boolean := false;
    variable cause_v : u64 := (others => '0');
    -- CSRs
    variable fcsr_v, sstatus_v, sie_v, stvec_v, sscratch_v : u64
      := (others => '0');
    variable sepc_v, scause_v, stval_v, ptbr_v : u64
      := (others => '0');
    variable sip_sw_v : boolean := false;
    variable stimecmp_v : u64 := (others => '1');
    variable pmpcfg_v : u64 := (others => '0');
    variable pmpaddr_v : pmpaddr_t := (others => (others => '0'));
    variable cycle_v, time_v, instret_v : u64 := (others => '0');
    variable ic_hits_v, ic_misses_v, dc_hits_v, dc_misses_v : u64
      := (others => '0');
    -- cache
    variable cache_data_v : line_arr_t := (others => (others => '0'));
    variable cache_tag_v : tag_arr_t := (others => (others => '0'));
    variable cache_mesi_v : mesi_arr_t := (others => 0);
    variable cache_valid_v : valid_arr_t := (others => false);
    variable res_valid_v : boolean := false;
    variable res_line_v : u64 := (others => '0');
    -- translation / walk
    variable trans_kind_v : integer range 0 to 3 := 0;
    variable trans_va_v, trans_pa_v : u64 := (others => '0');
    variable trans_ret_v : state_t := ST_FETCH;
    variable walk_level_v : integer range 0 to 2 := 2;
    variable walk_ppn_v : u64 := (others => '0');
    variable pte_pa_v : u64 := (others => '0');
    -- line engine
    variable line_pa_v : u64 := (others => '0');
    variable line_write_v, line_fetch_v : boolean := false;
    variable line_ret_v : state_t := ST_FETCH;
    variable coh_req_valid_v, coh_req_write_v : boolean := false;
    variable coh_req_addr_v : u64 := (others => '0');
    variable coh_req_id_v : boolean := false;
    variable coh_install_ack_v : boolean := false;
    variable coh_upgrade_v, coh_cancelled_v : boolean := false;
    variable coh_grant_state_v : natural range 0 to 3 := 1;
    variable beat_v : natural range 0 to 7 := 0;
    variable fill_line_v : std_logic_vector(255 downto 0)
      := (others => '0');
    variable wb_base_v : u64 := (others => '0');
    variable wb_line_v : std_logic_vector(255 downto 0)
      := (others => '0');
    variable wb_ret_v : state_t := ST_FILL;
    variable wb_idx_v : natural range 0 to 63 := 0;
    -- snoop
    variable snoop_pending_v : boolean := false;
    variable snoop_pending_addr_v : u64 := (others => '0');
    variable snoop_pending_share_v : boolean := false;
    -- fetch / memory / atomic / cache contexts
    variable fetch_pa_v : u64 := (others => '0');
    variable mem_va_v, mem_pa_v, mem_store_data_v, mmio_raw_v : u64
      := (others => '0');
    variable mem_size_v : natural range 1 to 8 := 8;
    variable mem_sign_v, mem_is_store_v, mem_is_mmio_v : boolean
      := false;
    variable at_va_v, at_pa_v, at_src_v : u64 := (others => '0');
    variable at_size_v : natural range 4 to 8 := 8;
    variable at_op_v : integer range 0 to 127 := 0;
    variable cache_va_v, cache_pa_v : u64 := (others => '0');
    variable cache_sel_v : integer range 0 to 2 := 0;
    -- divider
    variable div_funct_v : integer range 0 to 63 := 0;
    variable div_num_v, div_den_v, div_quot_v, div_rem_v : u64
      := (others => '0');
    variable div_cnt_v : natural range 0 to 64 := 0;
    variable div_neg_q_v, div_neg_r_v, div_w_v : boolean := false;
    variable div_special_v : boolean := false;
    variable div_result_v : u64 := (others => '0');
    -- per-cycle pulses
    variable trace_valid_v : boolean := false;
    variable trace_pc_v : u64 := (others => '0');
    variable trace_rd_v : integer range -1 to 31 := -1;
    variable trace_val_v : u64 := (others => '0');
    variable store_commit_v : boolean := false;
    variable store_commit_addr_v : u64 := (others => '0');
    variable snoop_ack_v, snoop_flush_v : boolean := false;
    variable snoop_flush_addr_v : u64 := (others => '0');
    variable snoop_flush_data_v : std_logic_vector(255 downto 0)
      := (others => '0');
    variable mmio_req_v : boolean := false;
    -- scratch
    variable op_v, rd_v, rs1_v, rs2_v, funct_v : integer := 0;
    variable a_v, b_v, imm_v, addr_v, raw_v, res_v : u64
      := (others => '0');
    variable idx_v : natural range 0 to 63 := 0;
    variable hit_v : boolean := false;
    variable line_v : std_logic_vector(255 downto 0)
      := (others => '0');
    variable pend_v : u64 := (others => '0');
    variable irq_num_v : integer := 0;
    variable csr_num_v : integer := 0;
    variable csr_old_v, csr_src_v, csr_new_v : u64 := (others => '0');
    variable csr_known_v, csr_ro_v, csr_sup_v, csr_writes_v : boolean
      := false;
    variable cfg_v : u64 := (others => '0');
    variable byte_v : unsigned(7 downto 0) := (others => '0');
    variable pte_v : u64 := (others => '0');
    variable flags_v : unsigned(7 downto 0) := (others => '0');
    variable shift_v : integer := 0;
    variable success_v : boolean := false;
    variable old_v, new_v : u64 := (others => '0');
    variable imm15_v : unsigned(14 downto 0) := (others => '0');

    impure function pending_vec return u64 is
      variable v : u64 := (others => '0');
    begin
      if irq_software = '1' or sip_sw_v then v(1) := '1'; end if;
      if irq_timer = '1' or time_v >= stimecmp_v then
        v(5) := '1';
      end if;
      if irq_external = '1' then v(9) := '1'; end if;
      return v;
    end function;

    procedure retire(write_rd : boolean; rd : integer; value : u64;
                     npc : u64) is
    begin
      if write_rd and rd /= 0 then
        regs_v(rd) := value;
      end if;
      trace_valid_v := true;
      trace_pc_v := pc_v;
      if write_rd then
        trace_rd_v := rd;
        if rd = 0 then trace_val_v := (others => '0');
        else trace_val_v := value; end if;
      else
        trace_rd_v := -1;
        trace_val_v := (others => '0');
      end if;
      instret_v := instret_v + 1;
      pc_v := npc;
      state_v := ST_FETCH;
    end procedure;

    procedure do_trap(cause : u64; tval : u64; vector_index : natural) is
    begin
      coh_install_ack_v := true;  -- release any fabric install hold
      coh_req_valid_v := false;
      res_valid_v := false;
      cause_v := cause;
      if stvec_v = 0 then
        halted_v := true;
        state_v := ST_HALT;
      else
        sepc_v := pc_v;
        scause_v := cause;
        stval_v := tval;
        if mode_s_v then sstatus_v(2) := '0';
        else sstatus_v(2) := '1'; end if;
        sstatus_v(1) := sstatus_v(0);
        sstatus_v(0) := '0';
        mode_s_v := true;
        pc_v := stvec_v and x"FFFFFFFFFFFFFFFC";
        if stvec_v(1 downto 0) = "01" then
          pc_v := pc_v + to_unsigned(4 * vector_index, 64);
        end if;
        state_v := ST_FETCH;
      end if;
    end procedure;

    procedure illegal is
    begin
      do_trap(to_unsigned(2, 64), resize(unsigned(instr_v), 64), 2);
    end procedure;

    procedure start_trans(kind : integer; va : u64; ret : state_t) is
    begin
      trans_kind_v := kind;
      trans_va_v := va;
      trans_ret_v := ret;
      state_v := ST_TRANS;
    end procedure;

    procedure start_line(pa : u64; write_intent : boolean;
                         fetch_src : boolean; ret : state_t) is
    begin
      line_pa_v := pa;
      line_write_v := write_intent;
      line_fetch_v := fetch_src;
      line_ret_v := ret;
      state_v := ST_LINE;
    end procedure;

    -- Process one snoop (share/invalidate) now: ack + dirty flush.
    procedure process_snoop(saddr : u64; share : boolean) is
      variable i : natural range 0 to 63;
    begin
      snoop_ack_v := true;
      i := line_idx(saddr);
      if coh_req_valid_v and coh_upgrade_v
         and line_base(coh_req_addr_v) = line_base(saddr)
         and not share then
        coh_cancelled_v := true;
      end if;
      if not share and res_valid_v
         and res_line_v = line_base(saddr) then
        res_valid_v := false;
      end if;
      if cache_valid_v(i) and cache_tag_v(i) = line_base(saddr) then
        if cache_mesi_v(i) = 3 then
          snoop_flush_v := true;
          snoop_flush_addr_v := line_base(saddr);
          snoop_flush_data_v := cache_data_v(i);
        end if;
        if share then
          if cache_mesi_v(i) = 3 or cache_mesi_v(i) = 2 then
            cache_mesi_v(i) := 1;
          end if;
        else
          cache_valid_v(i) := false;
          cache_mesi_v(i) := 0;
        end if;
      end if;
    end procedure;

    -- Extract size bytes at pa offset from a cache line.
    function line_extract(line : std_logic_vector(255 downto 0);
                          pa : u64; size : natural) return u64 is
      variable r : u64 := (others => '0');
      variable off : natural := to_integer(pa(4 downto 0));
    begin
      for i in 0 to 7 loop
        if i < size then
          r(i * 8 + 7 downto i * 8) := resize(
            shift_right(unsigned(line), (off + i) * 8), 8);
        end if;
      end loop;
      return r;
    end function;

    function line_insert(line : std_logic_vector(255 downto 0);
                         pa : u64; size : natural; value : u64)
      return std_logic_vector is
      variable r : std_logic_vector(255 downto 0) := line;
      variable off : natural := to_integer(pa(4 downto 0));
    begin
      for i in 0 to 7 loop
        if i < size then
          r((off + i) * 8 + 7 downto (off + i) * 8) :=
            std_logic_vector(value(i * 8 + 7 downto i * 8));
        end if;
      end loop;
      return r;
    end function;

    function extend_load(raw : u64; size : natural; sign : boolean)
      return u64 is
    begin
      if sign then
        case size is
          when 1 => return unsigned(resize(signed(raw(7 downto 0)), 64));
          when 2 => return unsigned(resize(signed(raw(15 downto 0)), 64));
          when 4 => return sext32(raw(31 downto 0));
          when others => return raw;
        end case;
      else
        case size is
          when 1 => return resize(raw(7 downto 0), 64);
          when 2 => return resize(raw(15 downto 0), 64);
          when 4 => return resize(raw(31 downto 0), 64);
          when others => return raw;
        end case;
      end if;
    end function;
  begin
    if rising_edge(clk) then
      if rst = '1' then
        state_v := ST_FETCH;
        regs_v := (others => (others => '0'));
        pc_v := to_unsigned(RESET_PC, 64);
        mode_s_v := true;
        halted_v := false;
        cause_v := (others => '0');
        fcsr_v := (others => '0'); sstatus_v := (others => '0');
        sie_v := (others => '0'); stvec_v := (others => '0');
        sscratch_v := (others => '0'); sepc_v := (others => '0');
        scause_v := (others => '0'); stval_v := (others => '0');
        ptbr_v := (others => '0'); sip_sw_v := false;
        stimecmp_v := (others => '1');
        pmpcfg_v := (others => '0');
        pmpaddr_v := (others => (others => '0'));
        cycle_v := (others => '0'); time_v := (others => '0');
        instret_v := (others => '0');
        ic_hits_v := (others => '0'); ic_misses_v := (others => '0');
        dc_hits_v := (others => '0'); dc_misses_v := (others => '0');
        cache_valid_v := (others => false);
        cache_mesi_v := (others => 0);
        res_valid_v := false;
        coh_req_valid_v := false;
        coh_install_ack_v := false;
        coh_cancelled_v := false;
        snoop_pending_v := false;
        trace_valid_v := false;
        store_commit_v := false;
        snoop_ack_v := false; snoop_flush_v := false;
        mmio_req_v := false;
        -- Ack a snoop aimed at a held-reset hart so peers cannot
        -- deadlock on it (it holds no lines).
        snoop_ack_r <= snoop_valid;
        snoop_flush_valid_r <= '0';
        coh_req_valid_r <= '0';
        coh_install_ack_r <= '0';
        mmio_req_r <= '0';
        store_commit_valid_r <= '0';
        trace_valid_r <= "00";
        dmem_we_r <= '0'; dmem_re_r <= '0';
        mem_req_valid_r <= '0'; mem_req_write_r <= '0';
        mem_req_imem_r <= '0';
        imem_addr_r <= std_logic_vector(pc_v);
        dmem_addr_r <= (others => '0');
        dmem_wdata_r <= (others => '0');
        dmem_size_r <= x"8";
        dbg_pc_r <= std_logic_vector(pc_v);
        dbg_halted_r <= '0';
        dbg_cause_r <= (others => '0');
        regs_sig <= regs_v;
        ic_hits_r <= (others => '0'); ic_misses_r <= (others => '0');
        dc_hits_r <= (others => '0'); dc_misses_r <= (others => '0');
      else
        trace_valid_v := false;
        store_commit_v := false;
        snoop_ack_v := false;
        snoop_flush_v := false;
        mmio_req_v := false;
        if sstatus_v(9) = '0' then  -- CFREEZE
          cycle_v := cycle_v + 1;
          time_v := time_v + 1;
        end if;

        --------------------------------------------------------
        -- Snoop first, every cycle incl. halted.  Defer only
        -- while a writeback/fill for that index is in flight.
        --------------------------------------------------------
        if snoop_valid = '1' then
          snoop_pending_v := true;
          snoop_pending_addr_v := unsigned(snoop_addr);
          snoop_pending_share_v := snoop_share = '1';
        end if;
        if snoop_pending_v then
          if (state_v = ST_WB
              and line_idx(snoop_pending_addr_v) = wb_idx_v)
             or (state_v = ST_FILL
                 and line_idx(snoop_pending_addr_v)
                     = line_idx(line_pa_v)) then
            null;  -- beats progress without fabric; ack after
          else
            process_snoop(snoop_pending_addr_v,
                          snoop_pending_share_v);
            snoop_pending_v := false;
          end if;
        end if;

        --------------------------------------------------------
        -- Main FSM
        --------------------------------------------------------
        case state_v is
          when ST_HALT =>
            null;  -- snoops above still acked/flushed

          when ST_FETCH =>
            pend_v := sie_v and pending_vec;
            irq_num_v := 0;
            if pend_v(9) = '1' then irq_num_v := 9;
            elsif pend_v(5) = '1' then irq_num_v := 5;
            elsif pend_v(1) = '1' then irq_num_v := 1;
            end if;
            if sstatus_v(0) = '1' and irq_num_v /= 0
               and stvec_v /= 0 then
              raw_v := (others => '0');
              raw_v(63) := '1';
              raw_v(3 downto 0) := to_unsigned(irq_num_v, 4);
              do_trap(raw_v, (others => '0'), irq_num_v);
            elsif pc_v(1 downto 0) /= "00" then
              do_trap(to_unsigned(0, 64), pc_v, 0);
            else
              start_trans(0, pc_v, ST_FETCH_PA);
            end if;

          when ST_FETCH_PA =>
            fetch_pa_v := trans_pa_v;
            if pmp_fault_range(pmpcfg_v, pmpaddr_v, mode_s_v,
                               fetch_pa_v, 4, 2) then
              do_trap(to_unsigned(1, 64), pc_v, 1);
            elsif fetch_pa_v >= BOOTROM_BASE
                  and fetch_pa_v + 4 <= BOOTROM_BASE + 16#10000# then
              state_v := ST_ROM_BEAT;
            elsif fetch_pa_v + 4 <= to_unsigned(RAM_SIZE, 64) then
              start_line(fetch_pa_v, false, true, ST_FETCH_LINE);
            else
              do_trap(to_unsigned(1, 64), pc_v, 1);
            end if;

          when ST_ROM_BEAT =>
            if mem_ready_i = '1' then
              instr_v := imem_data;
              state_v := ST_EXEC;
            end if;

          when ST_FETCH_LINE =>
            idx_v := line_idx(fetch_pa_v);
            if cache_valid_v(idx_v)
               and cache_tag_v(idx_v) = line_base(fetch_pa_v) then
              raw_v := line_extract(cache_data_v(idx_v), fetch_pa_v, 4);
              instr_v := std_logic_vector(raw_v(31 downto 0));
              state_v := ST_EXEC;
            else
              start_line(fetch_pa_v, false, true, ST_FETCH_LINE);
            end if;

          when ST_EXEC =>
            op_v := to_integer(unsigned(instr_v(31 downto 25)));
            rd_v := to_integer(unsigned(instr_v(24 downto 20)));
            rs1_v := to_integer(unsigned(instr_v(19 downto 15)));
            rs2_v := to_integer(unsigned(instr_v(14 downto 10)));
            funct_v := to_integer(unsigned(instr_v(9 downto 0)));
            a_v := regs_v(rs1_v);
            b_v := regs_v(rs2_v);
            imm_v := unsigned(resize(signed(instr_v(14 downto 0)), 64));
            if instr_v = x"00000000" then
              illegal;
            elsif op_v = 16#00# then  -- ALU_R
              if funct_v > 40
                 or (is_unary(funct_v) and rs2_v /= 0) then
                illegal;
              elsif is_div(funct_v) then
                div_funct_v := funct_v;
                div_w_v := funct_v >= 34;
                div_special_v := false;
                div_neg_q_v := false;
                div_neg_r_v := false;
                if div_w_v then
                  a_v := sext32(a_v(31 downto 0));
                  b_v := sext32(b_v(31 downto 0));
                end if;
                if funct_v = 14 or funct_v = 16
                   or funct_v = 34 or funct_v = 36 then
                  -- signed: magnitudes, sign fixup at the end
                  if signed(a_v) < 0 then
                    div_num_v := unsigned(-signed(a_v));
                    div_neg_q_v := true;
                    div_neg_r_v := true;
                  else
                    div_num_v := a_v;
                  end if;
                  if signed(b_v) < 0 then
                    div_den_v := unsigned(-signed(b_v));
                    div_neg_q_v := not div_neg_q_v;
                  else
                    div_den_v := b_v;
                  end if;
                else
                  div_num_v := a_v;
                  div_den_v := b_v;
                  if div_w_v then
                    div_num_v := resize(a_v(31 downto 0), 64);
                    div_den_v := resize(b_v(31 downto 0), 64);
                  end if;
                end if;
                if b_v = 0 then
                  div_special_v := true;
                  if funct_v = 16 or funct_v = 17
                     or funct_v = 36 or funct_v = 37 then
                    div_result_v := a_v;  -- remainder = dividend
                  else
                    div_result_v := (others => '1');
                  end if;
                  if div_w_v then
                    div_result_v := sext32(div_result_v(31 downto 0));
                  end if;
                elsif (funct_v = 14 or funct_v = 16)
                      and a_v = x"8000000000000000"
                      and b_v = x"FFFFFFFFFFFFFFFF" then
                  div_special_v := true;
                  if funct_v = 14 then
                    div_result_v := a_v;
                  else
                    div_result_v := (others => '0');
                  end if;
                elsif (funct_v = 34 or funct_v = 36)
                      and a_v(31 downto 0) = x"80000000"
                      and b_v(31 downto 0) = x"FFFFFFFF" then
                  div_special_v := true;
                  if funct_v = 34 then
                    div_result_v := sext32(a_v(31 downto 0));
                  else
                    div_result_v := (others => '0');
                  end if;
                end if;
                div_quot_v := (others => '0');
                div_rem_v := (others => '0');
                if div_w_v then div_cnt_v := 32;
                else div_cnt_v := 64; end if;
                state_v := ST_DIV;
              else
                retire(true, rd_v, alu_r(funct_v, a_v, b_v), pc_v + 4);
              end if;
            elsif op_v >= 16#01# and op_v <= 16#10# then
              case op_v is
                when 16#01# => res_v := a_v + imm_v;
                when 16#02# => res_v := a_v and imm_v;
                when 16#03# => res_v := a_v or imm_v;
                when 16#04# => res_v := a_v xor imm_v;
                when 16#05# =>
                  if signed(a_v) < signed(imm_v) then
                    res_v := to_unsigned(1, 64);
                  else res_v := (others => '0'); end if;
                when 16#06# =>
                  if a_v < imm_v then res_v := to_unsigned(1, 64);
                  else res_v := (others => '0'); end if;
                when 16#0A# =>  -- LUI
                  res_v := sext32(unsigned(instr_v(19 downto 0))
                                  & x"000");
                when 16#0B# =>  -- AUIPC
                  res_v := pc_v + sext32(unsigned(instr_v(19 downto 0))
                                         & x"000");
                when 16#0C# =>  -- LI20
                  res_v := unsigned(resize(
                    signed(instr_v(19 downto 0)), 64));
                when 16#0D# =>  -- ADDIW
                  res_v := sext32(a_v(31 downto 0) + imm_v(31 downto 0));
                when others => res_v := (others => '0');
              end case;
              if op_v = 16#07# or op_v = 16#08# or op_v = 16#09#
                 or op_v = 16#0E# or op_v = 16#0F# or op_v = 16#10# then
                if instr_v(14 downto 6) /= "000000000" then
                  illegal;
                else
                  case op_v is
                    when 16#07# =>
                      res_v := shift_left(a_v,
                        to_integer(unsigned(instr_v(5 downto 0))));
                    when 16#08# =>
                      res_v := shift_right(a_v,
                        to_integer(unsigned(instr_v(5 downto 0))));
                    when 16#09# =>
                      res_v := unsigned(shift_right(signed(a_v),
                        to_integer(unsigned(instr_v(5 downto 0)))));
                    when 16#0E# =>
                      res_v := sext32(shift_left(a_v(31 downto 0),
                        to_integer(unsigned(instr_v(4 downto 0)))));
                    when 16#0F# =>
                      res_v := sext32(shift_right(a_v(31 downto 0),
                        to_integer(unsigned(instr_v(4 downto 0)))));
                    when others =>
                      res_v := sext32(unsigned(shift_right(
                        signed(a_v(31 downto 0)),
                        to_integer(unsigned(instr_v(4 downto 0))))));
                  end case;
                  retire(true, rd_v, res_v, pc_v + 4);
                end if;
              else
                retire(true, rd_v, res_v, pc_v + 4);
              end if;
            elsif op_v = 16#11# then  -- ALU_R3
              b_v := regs_v(to_integer(unsigned(instr_v(9 downto 5))));
              case to_integer(unsigned(instr_v(4 downto 0))) is
                when 0 =>
                  res_v := a_v + regs_v(rs2_v)
                           + resize(b_v(0 downto 0), 64);
                  retire(true, rd_v, res_v, pc_v + 4);
                when 1 =>
                  res_v := a_v - regs_v(rs2_v)
                           - resize(b_v(0 downto 0), 64);
                  retire(true, rd_v, res_v, pc_v + 4);
                when 2 =>
                  res_v := resize(a_v * regs_v(rs2_v), 64) + b_v;
                  retire(true, rd_v, res_v, pc_v + 4);
                when others => illegal;
              end case;
            elsif op_v >= 16#18# and op_v <= 16#23# then
              if op_v = 16#1F# then  -- PREFETCH: never traps
                retire(false, 0, (others => '0'), pc_v + 4);
              else
                mem_va_v := a_v + imm_v;
                mem_is_store_v := op_v >= 16#20#;
                case op_v is
                  when 16#18# | 16#1C# | 16#20# => mem_size_v := 1;
                  when 16#19# | 16#1D# | 16#21# => mem_size_v := 2;
                  when 16#1A# | 16#1E# | 16#22# => mem_size_v := 4;
                  when others => mem_size_v := 8;
                end case;
                mem_sign_v := op_v = 16#18# or op_v = 16#19#
                              or op_v = 16#1A# or op_v = 16#1B#;
                mem_store_data_v := regs_v(rd_v);
                if (mem_size_v = 2 and mem_va_v(0) = '1')
                   or (mem_size_v = 4
                       and mem_va_v(1 downto 0) /= "00")
                   or (mem_size_v = 8
                       and mem_va_v(2 downto 0) /= "000") then
                  if mem_is_store_v then
                    do_trap(to_unsigned(6, 64), mem_va_v, 6);
                  else
                    do_trap(to_unsigned(4, 64), mem_va_v, 4);
                  end if;
                elsif mem_is_store_v then
                  start_trans(2, mem_va_v, ST_MEM_PA);
                else
                  start_trans(1, mem_va_v, ST_MEM_PA);
                end if;
              end if;
            elsif op_v >= 16#28# and op_v <= 16#2D# then  -- branch
              imm15_v := unsigned(instr_v(24 downto 20))
                         & unsigned(instr_v(9 downto 0));
              imm_v := unsigned(resize(signed(imm15_v), 64));
              success_v := false;
              case op_v is
                when 16#28# => success_v := a_v = b_v;
                when 16#29# => success_v := a_v /= b_v;
                when 16#2A# => success_v := signed(a_v) < signed(b_v);
                when 16#2B# => success_v := signed(a_v) >= signed(b_v);
                when 16#2C# => success_v := a_v < b_v;
                when others => success_v := a_v >= b_v;
              end case;
              if success_v then
                retire(false, 0, (others => '0'),
                       pc_v + unsigned(shift_left(signed(imm_v), 2)));
              else
                retire(false, 0, (others => '0'), pc_v + 4);
              end if;
            elsif op_v = 16#2E# then  -- JAL
              imm_v := unsigned(resize(
                signed(instr_v(19 downto 0)), 64));
              retire(true, rd_v, pc_v + 4,
                     pc_v + unsigned(shift_left(signed(imm_v), 2)));
            elsif op_v = 16#2F# then  -- JALR
              retire(true, rd_v, pc_v + 4, a_v + imm_v);
            elsif op_v = 16#40# then  -- SYSTEM
              if instr_v(24 downto 15) /= "0000000000" then
                illegal;
              else
                case to_integer(unsigned(instr_v(14 downto 0))) is
                  when 0 =>  -- ECALL
                    if mode_s_v then
                      do_trap(to_unsigned(9, 64), (others => '0'), 9);
                    else
                      do_trap(to_unsigned(8, 64), (others => '0'), 8);
                    end if;
                  when 1 =>  -- EBREAK
                    do_trap(to_unsigned(3, 64), (others => '0'), 3);
                  when 2 =>  -- WFI
                    if not mode_s_v then
                      illegal;
                    elsif (sie_v and pending_vec) = 0 then
                      state_v := ST_WFI;
                    else
                      retire(false, 0, (others => '0'), pc_v + 4);
                    end if;
                  when 3 =>  -- ERET
                    if not mode_s_v then
                      illegal;
                    else
                      res_valid_v := false;
                      mode_s_v := sstatus_v(2) = '0';
                      sstatus_v(0) := sstatus_v(1);
                      sstatus_v(1) := '1';
                      retire(false, 0, (others => '0'), sepc_v);
                    end if;
                  when 4 | 5 =>  -- FENCE / FENCE.I (unified cache)
                    retire(false, 0, (others => '0'), pc_v + 4);
                  when 6 =>  -- SFENCE.VMA (no TLB)
                    if not mode_s_v then
                      illegal;
                    else
                      retire(false, 0, (others => '0'), pc_v + 4);
                    end if;
                  when others => illegal;
                end case;
              end if;
            elsif op_v >= 16#41# and op_v <= 16#46# then  -- CSR
              csr_num_v := to_integer(unsigned(instr_v(14 downto 0)));
              csr_known_v := true; csr_ro_v := false;
              csr_sup_v := true;
              case csr_num_v is
                when 16#003# => csr_old_v := fcsr_v; csr_sup_v := false;
                when 16#100# => csr_old_v := sstatus_v;
                when 16#104# => csr_old_v := sie_v;
                when 16#105# => csr_old_v := stvec_v;
                when 16#140# => csr_old_v := sscratch_v;
                when 16#141# => csr_old_v := sepc_v;
                when 16#142# => csr_old_v := scause_v;
                when 16#143# => csr_old_v := stval_v;
                when 16#144# => csr_old_v := pending_vec;
                when 16#14D# => csr_old_v := stimecmp_v;
                when 16#180# => csr_old_v := ptbr_v;
                when 16#3A0# => csr_old_v := pmpcfg_v;
                when 16#3B0# to 16#3B7# =>
                  csr_old_v := pmpaddr_v(csr_num_v - 16#3B0#);
                when 16#C00# =>
                  csr_old_v := cycle_v; csr_ro_v := true;
                  csr_sup_v := false;
                when 16#C01# =>
                  csr_old_v := time_v; csr_ro_v := true;
                  csr_sup_v := false;
                when 16#C02# =>
                  csr_old_v := instret_v; csr_ro_v := true;
                  csr_sup_v := false;
                when 16#C03# | 16#C04# | 16#C05# | 16#C08#
                     | 16#C09# | 16#C0A# =>
                  csr_old_v := (others => '0'); csr_ro_v := true;
                  csr_sup_v := false;
                when 16#C06# =>
                  csr_old_v := ic_misses_v; csr_ro_v := true;
                  csr_sup_v := false;
                when 16#C07# =>
                  csr_old_v := dc_misses_v; csr_ro_v := true;
                  csr_sup_v := false;
                when 16#F14# =>
                  csr_old_v := to_unsigned(HART_ID, 64);
                  csr_ro_v := true; csr_sup_v := false;
                when 16#F15# =>
                  csr_old_v := SARCH_LITTLE; csr_ro_v := true;
                  csr_sup_v := false;
                when others => csr_known_v := false;
              end case;
              if op_v >= 16#44# then
                csr_src_v := resize(unsigned(instr_v(19 downto 15)), 64);
              else
                csr_src_v := a_v;
              end if;
              csr_writes_v := not ((op_v = 16#42# or op_v = 16#43#
                                    or op_v = 16#45# or op_v = 16#46#)
                                   and rs1_v = 0);
              if not csr_known_v then
                illegal;
              elsif csr_num_v = 16#003#
                    and sstatus_v(6 downto 5) = "00" then
                illegal;
              elsif csr_sup_v and not mode_s_v then
                illegal;
              elsif csr_writes_v and csr_ro_v then
                illegal;
              else
                if csr_writes_v then
                  case op_v is
                    when 16#41# | 16#44# => csr_new_v := csr_src_v;
                    when 16#42# | 16#45# =>
                      csr_new_v := csr_old_v or csr_src_v;
                    when others =>
                      csr_new_v := csr_old_v and not csr_src_v;
                  end case;
                  case csr_num_v is
                    when 16#003# =>
                      fcsr_v := resize(csr_new_v(8 downto 0), 64);
                      sstatus_v(6 downto 5) := "11";
                    when 16#100# =>
                      sstatus_v := resize(csr_new_v(9 downto 0), 64);
                    when 16#104# =>
                      sie_v := csr_new_v
                               and x"0000000000000222";
                    when 16#105# => stvec_v := csr_new_v;
                    when 16#140# => sscratch_v := csr_new_v;
                    when 16#141# =>
                      sepc_v := csr_new_v
                                and x"FFFFFFFFFFFFFFFC";
                    when 16#142# => scause_v := csr_new_v;
                    when 16#143# => stval_v := csr_new_v;
                    when 16#144# =>
                      sip_sw_v := csr_new_v(1) = '1';
                    when 16#14D# => stimecmp_v := csr_new_v;
                    when 16#180# =>
                      ptbr_v := csr_new_v
                                and x"8FFFFFFFFFFFFFFF";
                    when 16#3A0# =>
                      cfg_v := pmpcfg_v;
                      for i in 0 to 7 loop
                        if cfg_v(i * 8 + 7) = '0' then
                          byte_v := resize(
                            shift_right(csr_new_v, i * 8), 8)
                            and x"9F";
                          cfg_v(i * 8 + 7 downto i * 8) := byte_v;
                        end if;
                      end loop;
                      pmpcfg_v := cfg_v;
                    when 16#3B0# to 16#3B7# =>
                      if pmpcfg_v((csr_num_v - 16#3B0#) * 8 + 7)
                         = '0' then
                        pmpaddr_v(csr_num_v - 16#3B0#) := csr_new_v;
                      end if;
                    when others => null;
                  end case;
                end if;
                retire(true, rd_v, csr_old_v, pc_v + 4);
              end if;
            elsif op_v = 16#47# then  -- CACHE
              if to_integer(unsigned(instr_v(14 downto 0))) > 2 then
                retire(false, 0, (others => '0'), pc_v + 4);
              else
                cache_sel_v :=
                  to_integer(unsigned(instr_v(14 downto 0)));
                cache_va_v := a_v;
                start_trans(3, cache_va_v, ST_CACHE_PA);
              end if;
            elsif op_v >= 16#48# and op_v <= 16#4A# then  -- atomics
              at_va_v := a_v;
              at_src_v := b_v;
              at_op_v := op_v;
              if instr_v(9 downto 7) = "010" then at_size_v := 4;
              elsif instr_v(9 downto 7) = "011" then at_size_v := 8;
              else at_size_v := 8; end if;
              if (instr_v(9 downto 7) /= "010"
                  and instr_v(9 downto 7) /= "011")
                 or (op_v = 16#48#
                     and (instr_v(4 downto 0) /= "00000"
                          or rs2_v /= 0))
                 or (op_v = 16#49#
                     and instr_v(4 downto 0) /= "00000")
                 or (op_v = 16#4A#
                     and to_integer(unsigned(instr_v(4 downto 0)))
                         > 8) then
                illegal;
              elsif (at_size_v = 4 and at_va_v(1 downto 0) /= "00")
                    or (at_size_v = 8
                        and at_va_v(2 downto 0) /= "000") then
                if op_v = 16#48# then
                  do_trap(to_unsigned(4, 64), at_va_v, 4);
                else
                  do_trap(to_unsigned(6, 64), at_va_v, 6);
                end if;
              elsif op_v = 16#49# then  -- SC: store translation
                start_trans(2, at_va_v, ST_AT_PA2);
              else  -- LR/AMO: load translation first
                start_trans(1, at_va_v, ST_AT_PA1);
              end if;
            else
              -- FP (0x30-0x36), SIMD (0x38-0x3D), crypto (0x50)
              -- and every reserved opcode: illegal on little.
              illegal;
            end if;

          when ST_WFI =>
            if (sie_v and pending_vec) /= 0 then
              retire(false, 0, (others => '0'), pc_v + 4);
            end if;

          when ST_DIV =>
            if div_special_v then
              retire(true, rd_v, div_result_v, pc_v + 4);
            elsif div_cnt_v = 0 then
              if div_funct_v = 16 or div_funct_v = 17
                 or div_funct_v = 36 or div_funct_v = 37 then
                res_v := div_rem_v;
                if div_neg_r_v then
                  res_v := unsigned(-signed(res_v));
                end if;
              else
                res_v := div_quot_v;
                if div_neg_q_v then
                  res_v := unsigned(-signed(res_v));
                end if;
              end if;
              if div_w_v then
                res_v := sext32(res_v(31 downto 0));
              end if;
              retire(true, rd_v, res_v, pc_v + 4);
            else
              div_cnt_v := div_cnt_v - 1;
              -- restoring step on bit div_cnt_v of numerator
              div_rem_v := shift_left(div_rem_v, 1);
              if div_num_v(div_cnt_v) = '1' then
                div_rem_v(0) := '1';
              end if;
              if div_rem_v >= div_den_v then
                div_rem_v := div_rem_v - div_den_v;
                div_quot_v(div_cnt_v) := '1';
              end if;
            end if;

          when ST_TRANS =>
            if ptbr_v(63) = '0' then
              trans_pa_v := trans_va_v;
              state_v := trans_ret_v;
            elsif (trans_va_v(38) = '0'
                   and trans_va_v(63 downto 39) /= 0)
                  or (trans_va_v(38) = '1'
                      and trans_va_v(63 downto 39)
                          /= (63 downto 39 => '1')) then
              case trans_kind_v is
                when 0 => do_trap(to_unsigned(12, 64), trans_va_v, 12);
                when 1 => do_trap(to_unsigned(13, 64), trans_va_v, 13);
                when others =>
                  do_trap(to_unsigned(15, 64), trans_va_v, 15);
              end case;
            else
              walk_level_v := 2;
              walk_ppn_v := resize(ptbr_v(43 downto 0), 64);
              state_v := ST_WALK_REQ;
            end if;

          when ST_WALK_REQ =>
            if walk_ppn_v(63 downto 28) /= 0 then
              case trans_kind_v is
                when 0 => do_trap(to_unsigned(12, 64), trans_va_v, 12);
                when 1 => do_trap(to_unsigned(13, 64), trans_va_v, 13);
                when others =>
                  do_trap(to_unsigned(15, 64), trans_va_v, 15);
              end case;
            else
              pte_pa_v := shift_left(walk_ppn_v, 12)
                + to_unsigned(to_integer(
                    trans_va_v(12 + 9 * walk_level_v + 8
                               downto 12 + 9 * walk_level_v)) * 8, 64);
              if pte_pa_v + 8 > to_unsigned(RAM_SIZE, 64)
                 or pmp_fault(pmpcfg_v, pmpaddr_v, true,
                              pte_pa_v, 0) then
                case trans_kind_v is
                  when 0 => do_trap(to_unsigned(12, 64), trans_va_v, 12);
                  when 1 => do_trap(to_unsigned(13, 64), trans_va_v, 13);
                  when others =>
                    do_trap(to_unsigned(15, 64), trans_va_v, 15);
                end case;
              else
                start_line(pte_pa_v, false, false, ST_WALK_EVAL);
              end if;
            end if;

          when ST_WALK_EVAL =>
            idx_v := line_idx(pte_pa_v);
            if not (cache_valid_v(idx_v)
                    and cache_tag_v(idx_v) = line_base(pte_pa_v)) then
              start_line(pte_pa_v, false, false, ST_WALK_EVAL);
            else
              pte_v := line_extract(cache_data_v(idx_v), pte_pa_v, 8);
              flags_v := pte_v(7 downto 0);
              walk_ppn_v := resize(pte_v(53 downto 10), 64);
              if flags_v(0) = '0' or pte_v(9 downto 8) /= "00"
                 or (flags_v(2) = '1' and flags_v(1) = '0') then
                case trans_kind_v is
                  when 0 => do_trap(to_unsigned(12, 64), trans_va_v, 12);
                  when 1 => do_trap(to_unsigned(13, 64), trans_va_v, 13);
                  when others =>
                    do_trap(to_unsigned(15, 64), trans_va_v, 15);
                end case;
              elsif flags_v(3 downto 1) = "000" then
                if walk_level_v = 0 then
                  case trans_kind_v is
                    when 0 =>
                      do_trap(to_unsigned(12, 64), trans_va_v, 12);
                    when 1 =>
                      do_trap(to_unsigned(13, 64), trans_va_v, 13);
                    when others =>
                      do_trap(to_unsigned(15, 64), trans_va_v, 15);
                  end case;
                else
                  walk_level_v := walk_level_v - 1;
                  state_v := ST_WALK_REQ;
                end if;
              else
                shift_v := 12 + 9 * walk_level_v;
                if (walk_level_v = 2
                    and walk_ppn_v(17 downto 0) /= 0)
                   or (walk_level_v = 1
                       and walk_ppn_v(8 downto 0) /= 0)
                   or walk_ppn_v(63 downto 28) /= 0
                   or not pte_perm_ok(flags_v, trans_kind_v, mode_s_v,
                                      sstatus_v(3) = '1',
                                      sstatus_v(4) = '1') then
                  case trans_kind_v is
                    when 0 =>
                      do_trap(to_unsigned(12, 64), trans_va_v, 12);
                    when 1 =>
                      do_trap(to_unsigned(13, 64), trans_va_v, 13);
                    when others =>
                      do_trap(to_unsigned(15, 64), trans_va_v, 15);
                  end case;
                else
                  trans_pa_v := shift_left(walk_ppn_v, 12);
                  for i in 0 to 29 loop
                    if i < shift_v then
                      trans_pa_v(i) := trans_va_v(i);
                    end if;
                  end loop;
                  state_v := trans_ret_v;
                end if;
              end if;
            end if;

          when ST_MEM_PA =>
            mem_pa_v := trans_pa_v;
            if mem_is_store_v then
              if pmp_fault_range(pmpcfg_v, pmpaddr_v, mode_s_v,
                                 mem_pa_v, mem_size_v, 1) then
                do_trap(to_unsigned(7, 64), mem_va_v, 7);
              elsif mmio_store_ok(mem_pa_v) then
                mem_is_mmio_v := true;
                state_v := ST_MMIO_WAIT;
              elsif mem_pa_v + mem_size_v
                    <= to_unsigned(RAM_SIZE, 64) then
                mem_is_mmio_v := false;
                start_line(mem_pa_v, true, false, ST_MEM_LINE);
              else
                do_trap(to_unsigned(7, 64), mem_va_v, 7);
              end if;
            else
              if pmp_fault_range(pmpcfg_v, pmpaddr_v, mode_s_v,
                                 mem_pa_v, mem_size_v, 0) then
                do_trap(to_unsigned(5, 64), mem_va_v, 5);
              elsif mmio_load_ok(mem_pa_v) then
                mem_is_mmio_v := true;
                state_v := ST_MMIO_WAIT;
              elsif mem_pa_v + mem_size_v
                    <= to_unsigned(RAM_SIZE, 64) then
                mem_is_mmio_v := false;
                start_line(mem_pa_v, false, false, ST_MEM_LINE);
              else
                do_trap(to_unsigned(5, 64), mem_va_v, 5);
              end if;
            end if;

          when ST_MMIO_WAIT =>
            mmio_req_v := true;
            if mmio_grant_i = '1' or not COHERENT then
              state_v := ST_MMIO_BEAT;
            end if;

          when ST_MMIO_BEAT =>
            mmio_req_v := true;
            if mem_ready_i = '1' then
              mmio_req_v := false;
              mmio_raw_v := unsigned(dmem_rdata);
              state_v := ST_MEM_LINE;
            end if;

          when ST_MEM_LINE =>
            if mem_is_mmio_v then
              if mem_is_store_v then
                retire(false, 0, (others => '0'), pc_v + 4);
              else
                retire(true, rd_v,
                       extend_load(mmio_raw_v, mem_size_v, mem_sign_v),
                       pc_v + 4);
              end if;
            else
              idx_v := line_idx(mem_pa_v);
              hit_v := cache_valid_v(idx_v)
                       and cache_tag_v(idx_v) = line_base(mem_pa_v)
                       and (not mem_is_store_v
                            or cache_mesi_v(idx_v) = 2
                            or cache_mesi_v(idx_v) = 3);
              if not hit_v then
                start_line(mem_pa_v, mem_is_store_v, false,
                           ST_MEM_LINE);
              elsif mem_is_store_v then
                cache_data_v(idx_v) := line_insert(
                  cache_data_v(idx_v), mem_pa_v, mem_size_v,
                  mem_store_data_v);
                cache_mesi_v(idx_v) := 3;
                if res_valid_v
                   and res_line_v = line_base(mem_pa_v) then
                  res_valid_v := false;
                end if;
                store_commit_v := true;
                store_commit_addr_v := mem_pa_v;
                retire(false, 0, (others => '0'), pc_v + 4);
              else
                raw_v := line_extract(cache_data_v(idx_v), mem_pa_v,
                                      mem_size_v);
                retire(true, rd_v,
                       extend_load(raw_v, mem_size_v, mem_sign_v),
                       pc_v + 4);
              end if;
            end if;

          when ST_AT_PA1 =>
            at_pa_v := trans_pa_v;
            if pmp_fault_range(pmpcfg_v, pmpaddr_v, mode_s_v,
                               at_pa_v, at_size_v, 0) then
              do_trap(to_unsigned(5, 64), at_va_v, 5);
            elsif at_op_v = 16#4A# then  -- AMO: store check next
              start_trans(2, at_va_v, ST_AT_PA2);
            elsif at_pa_v + at_size_v > to_unsigned(RAM_SIZE, 64)
                  or mmio_load_ok(at_pa_v)
                  or mmio_store_ok(at_pa_v) then
              do_trap(to_unsigned(5, 64), at_va_v, 5);
            else
              start_line(at_pa_v, false, false, ST_AT_LINE);
            end if;

          when ST_AT_PA2 =>
            at_pa_v := trans_pa_v;
            if pmp_fault_range(pmpcfg_v, pmpaddr_v, mode_s_v,
                               at_pa_v, at_size_v, 1) then
              do_trap(to_unsigned(7, 64), at_va_v, 7);
            elsif at_pa_v + at_size_v > to_unsigned(RAM_SIZE, 64)
                  or mmio_load_ok(at_pa_v)
                  or mmio_store_ok(at_pa_v) then
              do_trap(to_unsigned(7, 64), at_va_v, 7);
            elsif at_op_v = 16#49#
                  and not (res_valid_v
                           and res_line_v = line_base(at_pa_v)) then
              res_valid_v := false;  -- failed SC consumes, no store
              retire(true, rd_v, to_unsigned(1, 64), pc_v + 4);
            else
              start_line(at_pa_v, true, false, ST_AT_LINE);
            end if;

          when ST_AT_LINE =>
            idx_v := line_idx(at_pa_v);
            hit_v := cache_valid_v(idx_v)
                     and cache_tag_v(idx_v) = line_base(at_pa_v)
                     and (at_op_v = 16#48#
                          or cache_mesi_v(idx_v) = 2
                          or cache_mesi_v(idx_v) = 3);
            if not hit_v then
              start_line(at_pa_v, at_op_v /= 16#48#, false,
                         ST_AT_LINE);
            else
              old_v := line_extract(cache_data_v(idx_v), at_pa_v,
                                    at_size_v);
              if at_size_v = 4 then
                old_v := resize(old_v(31 downto 0), 64);
                new_v := resize(at_src_v(31 downto 0), 64);
              else
                new_v := at_src_v;
              end if;
              if at_op_v = 16#48# then  -- LR
                res_valid_v := true;
                res_line_v := line_base(at_pa_v);
                if at_size_v = 4 then
                  retire(true, rd_v, sext32(old_v(31 downto 0)),
                         pc_v + 4);
                else
                  retire(true, rd_v, old_v, pc_v + 4);
                end if;
              elsif at_op_v = 16#49# then  -- SC
                success_v := res_valid_v
                             and res_line_v = line_base(at_pa_v);
                res_valid_v := false;
                if success_v then
                  cache_data_v(idx_v) := line_insert(
                    cache_data_v(idx_v), at_pa_v, at_size_v, new_v);
                  cache_mesi_v(idx_v) := 3;
                  store_commit_v := true;
                  store_commit_addr_v := at_pa_v;
                  retire(true, rd_v, (others => '0'), pc_v + 4);
                else
                  retire(true, rd_v, to_unsigned(1, 64), pc_v + 4);
                end if;
              else  -- AMO
                case to_integer(unsigned(instr_v(4 downto 0))) is
                  when 0 => new_v := old_v + new_v;
                  when 1 => null;  -- SWAP
                  when 2 => new_v := old_v xor new_v;
                  when 3 => new_v := old_v and new_v;
                  when 4 => new_v := old_v or new_v;
                  when 5 =>
                    if (at_size_v = 4
                        and signed(old_v(31 downto 0))
                            < signed(new_v(31 downto 0)))
                       or (at_size_v = 8
                           and signed(old_v) < signed(new_v)) then
                      new_v := old_v;
                    end if;
                  when 6 =>
                    if (at_size_v = 4
                        and signed(old_v(31 downto 0))
                            > signed(new_v(31 downto 0)))
                       or (at_size_v = 8
                           and signed(old_v) > signed(new_v)) then
                      new_v := old_v;
                    end if;
                  when 7 =>
                    if old_v < new_v then new_v := old_v; end if;
                  when others =>
                    if old_v > new_v then new_v := old_v; end if;
                end case;
                cache_data_v(idx_v) := line_insert(
                  cache_data_v(idx_v), at_pa_v, at_size_v, new_v);
                cache_mesi_v(idx_v) := 3;
                if res_valid_v
                   and res_line_v = line_base(at_pa_v) then
                  res_valid_v := false;
                end if;
                store_commit_v := true;
                store_commit_addr_v := at_pa_v;
                if at_size_v = 4 then
                  retire(true, rd_v, sext32(old_v(31 downto 0)),
                         pc_v + 4);
                else
                  retire(true, rd_v, old_v, pc_v + 4);
                end if;
              end if;
            end if;

          when ST_CACHE_PA =>
            cache_pa_v := trans_pa_v;
            if pmp_fault(pmpcfg_v, pmpaddr_v, mode_s_v,
                         cache_pa_v, 1) then
              do_trap(to_unsigned(7, 64), cache_va_v, 7);
            elsif cache_pa_v >= to_unsigned(RAM_SIZE, 64) then
              retire(false, 0, (others => '0'), pc_v + 4);
            else
              if cache_sel_v /= 0 and res_valid_v
                 and res_line_v = line_base(cache_pa_v) then
                res_valid_v := false;
              end if;
              idx_v := line_idx(cache_pa_v);
              if cache_valid_v(idx_v)
                 and cache_tag_v(idx_v) = line_base(cache_pa_v)
                 and cache_mesi_v(idx_v) = 3
                 and cache_sel_v /= 1 then
                wb_base_v := line_base(cache_pa_v);
                wb_line_v := cache_data_v(idx_v);
                wb_idx_v := idx_v;
                wb_ret_v := ST_CACHE_APPLY;
                beat_v := 0;
                state_v := ST_WB;
              else
                state_v := ST_CACHE_APPLY;
              end if;
            end if;

          when ST_CACHE_APPLY =>
            idx_v := line_idx(cache_pa_v);
            if cache_valid_v(idx_v)
               and cache_tag_v(idx_v) = line_base(cache_pa_v) then
              if cache_sel_v = 0 then
                if cache_mesi_v(idx_v) = 3 then
                  cache_mesi_v(idx_v) := 2;  -- clean: M -> E
                end if;
              else
                cache_valid_v(idx_v) := false;
                cache_mesi_v(idx_v) := 0;
              end if;
            end if;
            retire(false, 0, (others => '0'), pc_v + 4);

          ------------------------------------------------------
          -- Line engine: hit / upgrade / miss(coh -> wb -> fill)
          ------------------------------------------------------
          when ST_LINE =>
            idx_v := line_idx(line_pa_v);
            hit_v := cache_valid_v(idx_v)
                     and cache_tag_v(idx_v) = line_base(line_pa_v);
            if hit_v and (not line_write_v
                          or cache_mesi_v(idx_v) = 2
                          or cache_mesi_v(idx_v) = 3) then
              if line_fetch_v then ic_hits_v := ic_hits_v + 1;
              else dc_hits_v := dc_hits_v + 1; end if;
              state_v := line_ret_v;
            elsif hit_v and line_write_v and not COHERENT then
              cache_mesi_v(idx_v) := 3;
              state_v := line_ret_v;
            else
              if not hit_v then
                if line_fetch_v then ic_misses_v := ic_misses_v + 1;
                else dc_misses_v := dc_misses_v + 1; end if;
              end if;
              coh_upgrade_v := hit_v and line_write_v;
              if COHERENT then
                coh_req_valid_v := true;
                coh_req_write_v := line_write_v;
                coh_req_addr_v := line_base(line_pa_v);
                coh_req_id_v := not coh_req_id_v;
                -- install ack stays sticky until the next grant
                -- (fabric may not have sampled it yet if this
                -- request is an immediate retry)
                coh_cancelled_v := false;
                state_v := ST_COH_WAIT;
              else
                if line_write_v then coh_grant_state_v := 3;
                else coh_grant_state_v := 2; end if;
                if cache_valid_v(idx_v)
                   and cache_mesi_v(idx_v) = 3 then
                  wb_base_v := cache_tag_v(idx_v);
                  wb_line_v := cache_data_v(idx_v);
                  wb_idx_v := idx_v;
                  wb_ret_v := ST_FILL;
                  beat_v := 0;
                  state_v := ST_WB;
                else
                  beat_v := 0;
                  fill_line_v := (others => '0');
                  state_v := ST_FILL;
                end if;
              end if;
            end if;

          when ST_COH_WAIT =>
            if coh_grant_valid = '1' then
              coh_install_ack_v := false;
              coh_grant_state_v :=
                to_integer(unsigned(coh_grant_state));
              coh_req_valid_v := false;
              idx_v := line_idx(line_pa_v);
              if coh_cancelled_v then
                coh_cancelled_v := false;
                coh_install_ack_v := true;  -- release fabric
                state_v := ST_LINE;  -- retry as miss
              elsif coh_upgrade_v then
                cache_mesi_v(idx_v) := 3;
                coh_install_ack_v := true;
                state_v := line_ret_v;
              elsif cache_valid_v(idx_v)
                    and cache_mesi_v(idx_v) = 3
                    and cache_tag_v(idx_v) /= line_base(line_pa_v) then
                wb_base_v := cache_tag_v(idx_v);
                wb_line_v := cache_data_v(idx_v);
                wb_idx_v := idx_v;
                wb_ret_v := ST_FILL;
                beat_v := 0;
                state_v := ST_WB;
              else
                beat_v := 0;
                fill_line_v := (others => '0');
                state_v := ST_FILL;
              end if;
            end if;

          when ST_WB =>
            if mem_ready_i = '1' then
              if beat_v = 3 then
                beat_v := 0;
                fill_line_v := (others => '0');
                state_v := wb_ret_v;
              else
                beat_v := beat_v + 1;
              end if;
            end if;

          when ST_FILL =>
            if mem_ready_i = '1' then
              line_v := fill_line_v;
              if line_fetch_v then
                for i in 0 to 3 loop
                  line_v(beat_v * 32 + i * 8 + 7
                         downto beat_v * 32 + i * 8) :=
                    imem_data(i * 8 + 7 downto i * 8);
                end loop;
                fill_line_v := line_v;
                if beat_v = 7 then
                  idx_v := line_idx(line_pa_v);
                  cache_data_v(idx_v) := line_v;
                  cache_tag_v(idx_v) := line_base(line_pa_v);
                  cache_valid_v(idx_v) := true;
                  cache_mesi_v(idx_v) := coh_grant_state_v;
                  coh_install_ack_v := true;
                  beat_v := 0;
                  state_v := line_ret_v;
                else
                  beat_v := beat_v + 1;
                end if;
              else
                for i in 0 to 7 loop
                  line_v(beat_v * 64 + i * 8 + 7
                         downto beat_v * 64 + i * 8) :=
                    dmem_rdata(i * 8 + 7 downto i * 8);
                end loop;
                fill_line_v := line_v;
                if beat_v = 3 then
                  idx_v := line_idx(line_pa_v);
                  cache_data_v(idx_v) := line_v;
                  cache_tag_v(idx_v) := line_base(line_pa_v);
                  cache_valid_v(idx_v) := true;
                  cache_mesi_v(idx_v) := coh_grant_state_v;
                  coh_install_ack_v := true;
                  beat_v := 0;
                  state_v := line_ret_v;
                else
                  beat_v := beat_v + 1;
                end if;
              end if;
            end if;
        end case;

        --------------------------------------------------------
        -- Registered output decode from next state
        --------------------------------------------------------
        imem_addr_r <= std_logic_vector(pc_v);
        dmem_addr_r <= (others => '0');
        dmem_wdata_r <= (others => '0');
        dmem_we_r <= '0';
        dmem_re_r <= '0';
        dmem_size_r <= x"8";
        mem_req_valid_r <= '0';
        mem_req_write_r <= '0';
        mem_req_imem_r <= '0';
        case state_v is
          when ST_ROM_BEAT =>
            imem_addr_r <= std_logic_vector(fetch_pa_v);
            mem_req_valid_r <= '1';
            mem_req_imem_r <= '1';
          when ST_FILL =>
            mem_req_valid_r <= '1';
            if line_fetch_v then
              mem_req_imem_r <= '1';
              imem_addr_r <= std_logic_vector(
                line_base(line_pa_v) + to_unsigned(beat_v * 4, 64));
            else
              dmem_addr_r <= std_logic_vector(
                line_base(line_pa_v) + to_unsigned(beat_v * 8, 64));
            end if;
          when ST_WB =>
            mem_req_valid_r <= '1';
            mem_req_write_r <= '1';
            dmem_addr_r <= std_logic_vector(
              wb_base_v + to_unsigned(beat_v * 8, 64));
            dmem_wdata_r <= std_logic_vector(resize(
              shift_right(unsigned(wb_line_v), beat_v * 64), 64));
            dmem_we_r <= '1';
          when ST_MMIO_BEAT =>
            mem_req_valid_r <= '1';
            if mem_is_store_v then mem_req_write_r <= '1'; end if;
            dmem_addr_r <= std_logic_vector(mem_pa_v);
            dmem_wdata_r <= std_logic_vector(mem_store_data_v);
            dmem_size_r <= std_logic_vector(
              to_unsigned(mem_size_v, 4));
            if mem_is_store_v then dmem_we_r <= '1';
            else dmem_re_r <= '1'; end if;
          when others =>
            null;
        end case;
        if trace_valid_v then
          trace_valid_r <= "01";
        else
          trace_valid_r <= "00";
        end if;
        trace_pc0_r <= trace_pc_v;
        trace_rd0_r <= to_signed(trace_rd_v, 8);
        trace_val0_r <= trace_val_v;
        if store_commit_v then store_commit_valid_r <= '1';
        else store_commit_valid_r <= '0'; end if;
        store_commit_addr_r <= store_commit_addr_v;
        if snoop_ack_v then snoop_ack_r <= '1';
        else snoop_ack_r <= '0'; end if;
        if snoop_flush_v then snoop_flush_valid_r <= '1';
        else snoop_flush_valid_r <= '0'; end if;
        snoop_flush_addr_r <= snoop_flush_addr_v;
        snoop_flush_data_r <= snoop_flush_data_v;
        if coh_req_valid_v then coh_req_valid_r <= '1';
        else coh_req_valid_r <= '0'; end if;
        if coh_req_write_v then coh_req_write_r <= '1';
        else coh_req_write_r <= '0'; end if;
        coh_req_addr_r <= coh_req_addr_v;
        if coh_req_id_v then coh_req_id_r <= '1';
        else coh_req_id_r <= '0'; end if;
        if coh_install_ack_v then coh_install_ack_r <= '1';
        else coh_install_ack_r <= '0'; end if;
        if mmio_req_v then mmio_req_r <= '1';
        else mmio_req_r <= '0'; end if;
        dbg_pc_r <= std_logic_vector(pc_v);
        if halted_v then dbg_halted_r <= '1';
        else dbg_halted_r <= '0'; end if;
        dbg_cause_r <= std_logic_vector(cause_v);
        regs_sig <= regs_v;
        ic_hits_r <= ic_hits_v;
        ic_misses_r <= ic_misses_v;
        dc_hits_r <= dc_hits_v;
        dc_misses_r <= dc_misses_v;
      end if;
    end if;
  end process core;
end architecture rtl;
