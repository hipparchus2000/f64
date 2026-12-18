-- f64 Stage 2 core: 5-stage in-order 2-wide superscalar pipeline
-- (IF/ID/EX/MEM/WB), integer ISA, split I/D caches.
--
-- Superscalar issue (Stage 2, 18 Dec 2026): fetch delivers up to two
-- instructions per cycle into a 4-entry fetch queue; ID issues up to
-- two per cycle in program order.  Slot 0 is the full Stage 1.5
-- datapath (any instruction); slot 1 is a simple-ALU lane (ALU_R,
-- immediate ALU/shifts, LUI/AUIPC/LI20, ADDIW, ALU_R3) with its own
-- EX/MEM/WB registers and forwarding both ways.  Pairing is
-- conservative: no RAW/WAW between the pair (field-level check), and
-- control-flow, SYSTEM, CSR, CACHE and fetch-fault instructions
-- always issue alone in slot 0, so at most one memory operation and
-- no serialising operation ever shares a cycle.  A trapping,
-- halting or interrupted slot 0 flushes its slot-1 partner with it
-- (sepc = slot-0 PC): traps/interrupts stay precise, and slot 1 can
-- never retire ahead of an older fault.  Unpaired instructions wait
-- in the fetch queue and issue next cycle as slot 0.
--
-- Caches: 8 KiB I-cache and 8 KiB D-cache, each 128 sets x 2 ways x 32-byte
-- lines, LRU replacement.  D-cache is write-back, write-allocate, with
-- dirty eviction writeback.  MMIO (UART) is never cached.  A miss (or a
-- CACHE clean/flush writeback) freezes the whole pipeline -- MEM/WB side
-- effects are gated so nothing retires or stores twice -- while a small
-- FSM fills/writes back over the existing combinational-read backing
-- ports (I fill: 8 word beats; D fill/writeback: 4 doubleword beats).
-- I/D coherence is NOT automatic (F64-ISA.md section 10): after writing
-- code, software issues CACHE clean over the range, then FENCE.I.
-- CACHE clean/invalidate/flush (by rs1 address) executes in MEM, in
-- program order against older stores; FENCE.I invalidates the whole
-- I-cache and serialises.  PMP/misalignment/bus checks still run on
-- every fetch and every load/store in EX, cached or not, so a cached
-- line never bypasses protection.
--
-- Honest scope (see rtl/README.md): multiply/divide are combinational
-- in EX (simulation/FPGA-
-- unfriendly, to be pipelined/iterated later), FP/SIMD/atomics/crypto trap
-- illegal, paging (ptbr) is storage only.  Precise traps/interrupts are
-- taken at the EX boundary: older instructions in MEM/WB always complete,
-- the trapping/interrupted instruction and all younger ones are flushed
-- with no architectural side effects (stores and MMIO only happen in MEM,
-- register writes only in WB, CSR writes only when an instruction leaves
-- EX normally).  CSR writes, ERET and FENCE.I serialise: younger fetched
-- instructions are flushed and refetched, so PMP/mode/CSR changes are seen
-- by every following fetch.
--
-- Stage-1 SoC memory map decoded in-core for access faults (the memory
-- ports carry no fault signal): RAM [0, 256 KiB), UART data 0x10000000,
-- UART status 0x10000008.  Everything else faults (fetch 1/load 5/store 7).
-- PMP checks apply before the bus decode.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_core is
  port (
    clk : in std_logic;
    rst : in std_logic;                      -- synchronous, active high
    -- instruction memory (combinational read)
    imem_addr : out std_logic_vector(63 downto 0);
    imem_data : in  std_logic_vector(31 downto 0);
    -- data memory (combinational read, synchronous write in the SoC/TB)
    dmem_addr  : out std_logic_vector(63 downto 0);
    dmem_wdata : out std_logic_vector(63 downto 0);
    dmem_rdata : in  std_logic_vector(63 downto 0);
    dmem_we    : out std_logic;
    dmem_re    : out std_logic;
    dmem_size  : out std_logic_vector(3 downto 0);  -- 1, 2, 4 or 8 bytes
    -- interrupts
    irq_software : in std_logic;
    irq_timer    : in std_logic;
    irq_external : in std_logic;
    -- debug
    dbg_pc       : out std_logic_vector(63 downto 0);
    dbg_halted   : out std_logic;
    dbg_cause    : out std_logic_vector(63 downto 0);
    dbg_reg_addr : in  std_logic_vector(4 downto 0);
    dbg_reg_data : out std_logic_vector(63 downto 0);
    -- cache statistics (simulation/debug only, not architectural):
    -- a miss is counted when a fill starts, a hit when an access that
    -- needed no fill is accepted (fetch latched / MEM access completes)
    dbg_icache_hits   : out std_logic_vector(63 downto 0);
    dbg_icache_misses : out std_logic_vector(63 downto 0);
    dbg_dcache_hits   : out std_logic_vector(63 downto 0);
    dbg_dcache_misses : out std_logic_vector(63 downto 0)
  );
end entity f64_core;

architecture rtl of f64_core is

  subtype u64 is unsigned(63 downto 0);
  type regfile_t is array (0 to 31) of u64;
  type pmpaddr_t is array (0 to 7) of u64;

  constant RAM_SIZE   : natural := 262144;             -- 256 KiB
  constant UART_DATA  : u64 := x"0000000010000000";
  constant UART_STAT  : u64 := x"0000000010000008";

  -- architectural state
  signal regs_r     : regfile_t := (others => (others => '0'));
  signal mode_s_r   : std_logic := '1';                -- '1' = S, '0' = U
  signal fcsr_r     : u64 := (others => '0');
  signal sstatus_r  : u64 := (others => '0');
  signal sie_r      : u64 := (others => '0');
  signal stvec_r    : u64 := (others => '0');
  signal sscratch_r : u64 := (others => '0');
  signal sepc_r     : u64 := (others => '0');
  signal scause_r   : u64 := (others => '0');
  signal stval_r    : u64 := (others => '0');
  signal sip_sw_r   : std_logic := '0';
  signal stimecmp_r : u64 := (others => '1');
  signal ptbr_r     : u64 := (others => '0');
  signal pmpcfg_r   : u64 := (others => '0');
  signal pmpaddr_r  : pmpaddr_t := (others => (others => '0'));
  signal cycle_r    : u64 := (others => '0');
  signal time_r     : u64 := (others => '0');
  signal instret_r  : u64 := (others => '0');
  signal halted_r   : std_logic := '0';
  signal halt_pend_r: std_logic := '0';
  signal halt_pc_r  : u64 := (others => '0');
  signal cause_r    : u64 := (others => '0');

  -- pipeline registers
  signal pc_fetch_r : u64 := (others => '0');

  -- fetch queue (ID input): 4 entries, head issues first
  type fq_pc_t    is array (0 to 3) of u64;
  subtype word32_t is std_logic_vector(31 downto 0);
  type fq_instr_t is array (0 to 3) of word32_t;
  type fq_cause_t is array (0 to 3) of u64;
  signal fq_count_r  : natural range 0 to 4 := 0;
  signal fq_pc_r     : fq_pc_t    := (others => (others => '0'));
  signal fq_instr_r  : fq_instr_t := (others => (others => '0'));
  signal fq_ffault_r : std_logic_vector(3 downto 0) := (others => '0');
  signal fq_fcause_r : fq_cause_t := (others => (others => '0'));

  signal idex_valid_r : std_logic := '0';
  signal idex_pc_r    : u64 := (others => '0');
  signal idex_instr_r : std_logic_vector(31 downto 0) := (others => '0');
  signal idex_ffault_r: std_logic := '0';
  signal idex_fcause_r: u64 := (others => '0');
  signal idex_rs1v_r  : u64 := (others => '0');
  signal idex_rs2v_r  : u64 := (others => '0');
  signal idex_storev_r: u64 := (others => '0');   -- reg in rd slot [24:20]
  signal idex_rs3v_r  : u64 := (others => '0');

  -- slot 1 (simple-ALU lane)
  signal idex1_valid_r : std_logic := '0';
  signal idex1_pc_r    : u64 := (others => '0');
  signal idex1_instr_r : std_logic_vector(31 downto 0) := (others => '0');
  signal idex1_rs1v_r  : u64 := (others => '0');
  signal idex1_rs2v_r  : u64 := (others => '0');
  signal idex1_rs3v_r  : u64 := (others => '0');
  signal exmem1_valid_r : std_logic := '0';
  signal exmem1_rd_r    : std_logic_vector(4 downto 0) := (others => '0');
  signal exmem1_result_r: u64 := (others => '0');
  signal memwb1_valid_r : std_logic := '0';
  signal memwb1_rd_r    : std_logic_vector(4 downto 0) := (others => '0');
  signal memwb1_result_r: u64 := (others => '0');

  signal exmem_valid_r : std_logic := '0';
  signal exmem_rd_r    : std_logic_vector(4 downto 0) := (others => '0');
  signal exmem_result_r: u64 := (others => '0');
  signal exmem_isload_r: std_logic := '0';
  signal exmem_isstore_r: std_logic := '0';
  signal exmem_addr_r  : u64 := (others => '0');
  signal exmem_wdata_r : u64 := (others => '0');
  signal exmem_size_r  : natural range 1 to 8 := 8;
  signal exmem_sign_r  : std_logic := '0';

  signal memwb_valid_r : std_logic := '0';
  signal memwb_rd_r    : std_logic_vector(4 downto 0) := (others => '0');
  signal memwb_result_r: u64 := (others => '0');
  signal exmem_cache_op_r : natural range 0 to 3 := 0;  -- CACHE op in MEM

  -- caches: 128 sets x 2 ways x 32 B lines (8 KiB each), tag = addr[63:12]
  subtype tag_t is unsigned(51 downto 0);
  subtype line_t is std_logic_vector(255 downto 0);
  type tag_array_t  is array (0 to 127, 0 to 1) of tag_t;
  type line_array_t is array (0 to 127, 0 to 1) of line_t;
  type bit_array_t  is array (0 to 127, 0 to 1) of std_logic;
  type lru_array_t  is array (0 to 127) of std_logic;  -- way to evict next

  signal ic_tag_r   : tag_array_t  := (others => (others => (others => '0')));
  signal ic_data_r  : line_array_t := (others => (others => (others => '0')));
  signal ic_valid_r : bit_array_t  := (others => (others => '0'));
  signal ic_lru_r   : lru_array_t  := (others => '0');
  signal dc_tag_r   : tag_array_t  := (others => (others => (others => '0')));
  signal dc_data_r  : line_array_t := (others => (others => (others => '0')));
  signal dc_valid_r : bit_array_t  := (others => (others => '0'));
  signal dc_dirty_r : bit_array_t  := (others => (others => '0'));
  signal dc_lru_r   : lru_array_t  := (others => '0');

  signal ic_hits_r, ic_misses_r : u64 := (others => '0');
  signal dc_hits_r, dc_misses_r : u64 := (others => '0');
  signal i_missed_r : std_logic := '0';  -- current fetch needed a fill
  signal d_missed_r : std_logic := '0';  -- current MEM access needed a fill

  -- miss / writeback FSM
  type cache_state_t is (C_IDLE, C_IFILL, C_DWB, C_DFILL, C_CWB);
  signal cstate_r   : cache_state_t := C_IDLE;
  signal beat_r     : natural range 0 to 7 := 0;
  signal fsm_set_r  : natural range 0 to 127 := 0;
  signal fsm_way_r  : natural range 0 to 1 := 0;
  signal fsm_tag_r  : tag_t := (others => '0');
  signal fsm_addr_r : u64 := (others => '0');   -- fill line base
  signal fill_line_r: line_t := (others => '0');
  signal wb_addr_r  : u64 := (others => '0');   -- writeback line base
  signal wb_line_r  : line_t := (others => '0');
  signal cwb_op_r   : natural range 0 to 3 := 0;  -- CACHE op awaiting WB

  -- helpers ---------------------------------------------------------------

  function sext32(v : unsigned(31 downto 0)) return u64 is
  begin
    return unsigned(resize(signed(v), 64));
  end function;

  -- PMP check. perm: 0=read 1=write 2=execute. Returns true on fault.
  -- First matching region decides; U always checked, S only if locked;
  -- no match: U faults, S passes. Modes 0 OFF, 1 TOR, 2 NA4, 3 NAPOT.
  function pmp_fault(cfg : u64; addrs : pmpaddr_t; mode_s : std_logic;
                     addr : u64; perm : integer) return boolean is
    variable b     : unsigned(7 downto 0);
    variable mode  : integer;
    variable match : boolean;
    variable base  : u64;
    variable top   : u64;
    variable t     : integer;
    variable allow : boolean;
  begin
    for i in 0 to 7 loop
      b    := resize(shift_right(cfg, i * 8), 8);
      mode := to_integer(b(4 downto 3));
      match := false;
      if mode = 1 then                                -- TOR
        if i = 0 then base := (others => '0');
        else base := shift_left(addrs(i - 1), 2); end if;
        top := shift_left(addrs(i), 2);
        match := (addr >= base) and (addr < top);
      elsif mode = 2 then                             -- NA4
        match := shift_right(addr, 2) = addrs(i);
      elsif mode = 3 then                             -- NAPOT
        t := 0;
        while t < 62 and addrs(i)(t) = '1' loop
          t := t + 1;
        end loop;
        match := shift_right(shift_right(addr, 2), t + 1)
                 = shift_right(addrs(i), t + 1);
      end if;
      if match then
        if mode_s = '1' and b(7) = '0' then
          return false;                               -- S, unlocked: pass
        end if;
        case perm is
          when 0      => allow := b(0) = '1';
          when 1      => allow := b(1) = '1';
          when others => allow := b(2) = '1';
        end case;
        return not allow;
      end if;
    end loop;
    return mode_s = '0';                              -- no match
  end function;

  -- Integer ALU_R (funct 0..40). Caller checks funct range / unary rs2=0.
  function alu_r(funct : integer; a : u64; b : u64) return u64 is
    variable sa   : signed(63 downto 0) := signed(a);
    variable sb   : signed(63 downto 0) := signed(b);
    variable sh   : integer := to_integer(b(5 downto 0));
    variable sh32 : integer := to_integer(b(4 downto 0));
    variable p_s  : signed(255 downto 0);
    variable p_u  : unsigned(255 downto 0);
    variable r    : u64 := (others => '0');
    variable cnt  : integer;
    variable a32  : unsigned(31 downto 0) := a(31 downto 0);
    variable b32  : unsigned(31 downto 0) := b(31 downto 0);
    variable sa32 : signed(31 downto 0) := signed(a(31 downto 0));
    variable sb32 : signed(31 downto 0) := signed(b(31 downto 0));
  begin
    case funct is
      when 0 => r := a + b;                                            -- ADD
      when 1 => r := a - b;                                            -- SUB
      when 2 => r := a and b;                                          -- AND
      when 3 => r := a or b;                                           -- OR
      when 4 => r := a xor b;                                          -- XOR
      when 5 => r := shift_left(a, sh);                                -- SLL
      when 6 => r := shift_right(a, sh);                               -- SRL
      when 7 => r := unsigned(shift_right(sa, sh));                    -- SRA
      when 8 => if sa < sb then r := to_unsigned(1, 64); end if;       -- SLT
      when 9 => if a < b then r := to_unsigned(1, 64); end if;         -- SLTU
      when 10 => r := resize(a * b, 64);                               -- MUL
      when 11 =>                                                       -- MULH
        p_s := resize(sa, 128) * resize(sb, 128);
        r := unsigned(p_s(127 downto 64));
      when 12 =>                                                       -- MULHSU
        p_s := resize(sa, 128) * signed(resize(b, 128));
        r := unsigned(p_s(127 downto 64));
      when 13 =>                                                       -- MULHU
        p_u := resize(a, 128) * resize(b, 128);
        r := p_u(127 downto 64);
      when 14 =>                                                       -- DIV
        if b = 0 then r := (others => '1');
        elsif a = x"8000000000000000" and b = x"FFFFFFFFFFFFFFFF" then r := a;
        else r := unsigned(sa / sb); end if;
      when 15 =>                                                       -- DIVU
        if b = 0 then r := (others => '1'); else r := a / b; end if;
      when 16 =>                                                       -- REM
        if b = 0 then r := a;
        elsif a = x"8000000000000000" and b = x"FFFFFFFFFFFFFFFF" then
          r := (others => '0');
        else r := unsigned(sa rem sb); end if;
      when 17 =>                                                       -- REMU
        if b = 0 then r := a; else r := a rem b; end if;
      when 18 => r := rotate_left(a, sh);                              -- ROL
      when 19 => r := rotate_right(a, sh);                             -- ROR
      when 20 =>                                                       -- CLZ
        cnt := 64;
        for i in 63 downto 0 loop
          if a(i) = '1' then cnt := 63 - i; exit; end if;
        end loop;
        r := to_unsigned(cnt, 64);
      when 21 =>                                                       -- CTZ
        cnt := 64;
        for i in 0 to 63 loop
          if a(i) = '1' then cnt := i; exit; end if;
        end loop;
        r := to_unsigned(cnt, 64);
      when 22 =>                                                       -- POPCNT
        cnt := 0;
        for i in 0 to 63 loop
          if a(i) = '1' then cnt := cnt + 1; end if;
        end loop;
        r := to_unsigned(cnt, 64);
      when 23 => if sa < sb then r := a; else r := b; end if;          -- MIN
      when 24 => if sa > sb then r := a; else r := b; end if;          -- MAX
      when 25 => if a < b then r := a; else r := b; end if;            -- MINU
      when 26 => if a > b then r := a; else r := b; end if;            -- MAXU
      when 27 =>                                                       -- REV8
        for i in 0 to 7 loop
          r(63 - i * 8 downto 56 - i * 8) := a(i * 8 + 7 downto i * 8);
        end loop;
      when 28 => r := sext32(a32 + b32);                               -- ADDW
      when 29 => r := sext32(a32 - b32);                               -- SUBW
      when 30 => r := sext32(shift_left(a32, sh32));                   -- SLLW
      when 31 => r := sext32(shift_right(a32, sh32));                  -- SRLW
      when 32 => r := sext32(unsigned(shift_right(sa32, sh32)));       -- SRAW
      when 33 => r := sext32(resize(a32 * b32, 32));                   -- MULW
      when 34 =>                                                       -- DIVW
        if b32 = 0 then r := (others => '1');
        elsif a32 = x"80000000" and b32 = x"FFFFFFFF" then r := sext32(a32);
        else r := sext32(unsigned(sa32 / sb32)); end if;
      when 35 =>                                                       -- DIVUW
        if b32 = 0 then r := (others => '1');
        else r := sext32(a32 / b32); end if;
      when 36 =>                                                       -- REMW
        if b32 = 0 then r := sext32(a32);
        elsif a32 = x"80000000" and b32 = x"FFFFFFFF" then
          r := (others => '0');
        else r := sext32(unsigned(sa32 rem sb32)); end if;
      when 37 =>                                                       -- REMUW
        if b32 = 0 then r := sext32(a32);
        else r := sext32(a32 rem b32); end if;
      when 38 => r := unsigned(resize(signed(a(7 downto 0)), 64));     -- SEXT_B
      when 39 => r := unsigned(resize(signed(a(15 downto 0)), 64));    -- SEXT_H
      when 40 => r := sext32(a32);                                     -- SEXT_W
      when others => r := (others => '0');
    end case;
    return r;
  end function;

  function is_unary(funct : integer) return boolean is
  begin
    return funct = 20 or funct = 21 or funct = 22 or funct = 27
        or funct = 38 or funct = 39 or funct = 40;
  end function;

  -- combinational signals
  signal fetch_ffault : std_logic;
  signal fetch_fcause : u64;
  signal fetch_instr1 : std_logic_vector(31 downto 0);  -- pc_fetch+4 word
  signal fetch1_ffault : std_logic;
  signal fetch1_fcause : u64;
  signal fetch_two_ok : std_logic;   -- pc+4 same I-cache line, no fault

  signal id_rs1v, id_rs2v, id_storev, id_rs3v : u64;
  signal id1_rs1v, id1_rs2v, id1_rs3v : u64;
  signal pair_ok : std_logic;

  signal opa, opb, op_store, op_rs3 : u64;          -- forwarded EX operands
  signal opa1, opb1, op_rs3_1 : u64;                -- slot-1 EX operands
  signal ex1_result : u64;

  signal ex_trap     : std_logic;
  signal ex_cause    : u64;
  signal ex_tval     : u64;
  signal ex_halt     : std_logic;
  signal ex_redirect : std_logic;
  signal ex_target   : u64;
  signal ex_result   : u64;
  signal ex_rd       : std_logic_vector(4 downto 0);
  signal ex_write_rd : std_logic;
  signal ex_isload   : std_logic;
  signal ex_isstore  : std_logic;
  signal ex_addr     : u64;
  signal ex_wdata    : u64;
  signal ex_size     : natural range 1 to 8;
  signal ex_sign     : std_logic;
  signal ex_csr_write: std_logic;
  signal ex_csr_num  : integer range 0 to 32767;
  signal ex_csr_new  : u64;
  signal ex_eret     : std_logic;
  signal ex_wfi      : std_logic;
  signal ex_wfi_stall: std_logic;
  signal ex_cache_op : natural range 0 to 3;  -- 0 none 1 clean 2 inv 3 flush
  signal ex_fence_i  : std_logic;

  -- cache lookup / miss control (combinational)
  signal ic_set    : natural range 0 to 127;
  signal ic_hit    : std_logic;
  signal ic_way    : natural range 0 to 1;
  signal ic_victim : natural range 0 to 1;
  signal fetch_instr : std_logic_vector(31 downto 0);
  signal i_miss_req  : std_logic;
  signal dc_set    : natural range 0 to 127;
  signal dc_hit    : std_logic;
  signal dc_way    : natural range 0 to 1;
  signal dc_victim : natural range 0 to 1;
  signal dc_ram    : std_logic;   -- MEM load/store to RAM (cacheable)
  signal d_miss_req  : std_logic;
  signal cache_wb_req: std_logic; -- CACHE clean/flush of a dirty line
  signal cache_stall : std_logic;

  signal load_use_stall : std_logic;

  signal pending_vec : u64;
  signal irq_take    : std_logic;
  signal irq_num     : integer range 0 to 15;

  signal mem_result : u64;

begin

  ------------------------------------------------------------------ fetch
  -- Backing port serves I-cache fills while the FSM runs, else presents
  -- the fetch PC (data is only consumed by the fill FSM; fetches proper
  -- read the I-cache).
  imem_addr <= std_logic_vector(fsm_addr_r + to_unsigned(beat_r * 4, 64))
               when cstate_r = C_IFILL
               else std_logic_vector(pc_fetch_r);

  ic_lookup : process(all)
    variable set_v : natural range 0 to 127;
    variable line_v : line_t;
    variable off_v : natural range 0 to 7;
  begin
    set_v := to_integer(pc_fetch_r(11 downto 5));
    ic_set <= set_v;
    if ic_valid_r(set_v, 0) = '1'
       and ic_tag_r(set_v, 0) = pc_fetch_r(63 downto 12) then
      ic_hit <= '1'; ic_way <= 0;
    elsif ic_valid_r(set_v, 1) = '1'
          and ic_tag_r(set_v, 1) = pc_fetch_r(63 downto 12) then
      ic_hit <= '1'; ic_way <= 1;
    else
      ic_hit <= '0'; ic_way <= 0;
    end if;
    if ic_valid_r(set_v, 0) = '0' then
      ic_victim <= 0;
    elsif ic_valid_r(set_v, 1) = '0' then
      ic_victim <= 1;
    elsif ic_lru_r(set_v) = '0' then
      ic_victim <= 0;
    else
      ic_victim <= 1;
    end if;
    line_v := ic_data_r(set_v, 0);
    if ic_valid_r(set_v, 1) = '1'
       and ic_tag_r(set_v, 1) = pc_fetch_r(63 downto 12) then
      line_v := ic_data_r(set_v, 1);
    end if;
    off_v := to_integer(pc_fetch_r(4 downto 2));
    for i in 0 to 3 loop
      fetch_instr(i * 8 + 7 downto i * 8)
        <= line_v(off_v * 32 + i * 8 + 7 downto off_v * 32 + i * 8);
      if off_v < 7 then
        fetch_instr1(i * 8 + 7 downto i * 8)
          <= line_v((off_v + 1) * 32 + i * 8 + 7
                    downto (off_v + 1) * 32 + i * 8);
      else
        fetch_instr1(i * 8 + 7 downto i * 8) <= (others => '0');
      end if;
    end loop;
  end process;

  fetch_check : process(all)
  begin
    if pc_fetch_r(1 downto 0) /= "00" then
      fetch_ffault <= '1'; fetch_fcause <= to_unsigned(0, 64);
    elsif pmp_fault(pmpcfg_r, pmpaddr_r, mode_s_r, pc_fetch_r, 2)
          or pmp_fault(pmpcfg_r, pmpaddr_r, mode_s_r, pc_fetch_r + 3, 2) then
      fetch_ffault <= '1'; fetch_fcause <= to_unsigned(1, 64);
    elsif pc_fetch_r >= to_unsigned(RAM_SIZE, 64) then
      fetch_ffault <= '1'; fetch_fcause <= to_unsigned(1, 64);
    else
      fetch_ffault <= '0'; fetch_fcause <= (others => '0');
    end if;
  end process;

  -- Second fetch word (pc+4): only paired into the queue when it is
  -- in the same I-cache line and itself fault-free; otherwise it is
  -- fetched next cycle as slot 0 and faults there if it must.
  fetch1_check : process(all)
    variable pc1 : u64;
  begin
    pc1 := pc_fetch_r + 4;
    if pc1(1 downto 0) /= "00" then
      fetch1_ffault <= '1'; fetch1_fcause <= to_unsigned(0, 64);
    elsif pmp_fault(pmpcfg_r, pmpaddr_r, mode_s_r, pc1, 2)
          or pmp_fault(pmpcfg_r, pmpaddr_r, mode_s_r, pc1 + 3, 2) then
      fetch1_ffault <= '1'; fetch1_fcause <= to_unsigned(1, 64);
    elsif pc1 >= to_unsigned(RAM_SIZE, 64) then
      fetch1_ffault <= '1'; fetch1_fcause <= to_unsigned(1, 64);
    else
      fetch1_ffault <= '0'; fetch1_fcause <= (others => '0');
    end if;
    if pc_fetch_r(4 downto 2) /= "111" and fetch_ffault = '0'
       and fetch1_ffault = '0' then
      fetch_two_ok <= '1';
    else
      fetch_two_ok <= '0';
    end if;
  end process;

  -- Miss requests.  A fetch miss is suppressed when the EX instruction
  -- is about to redirect/trap/halt (the fetch is wrong-path and will be
  -- flushed) and while draining after a halt.  D-side requests come
  -- from the MEM instruction, which always completes, so they are
  -- never suppressed.  Priority at FSM start: D miss, CACHE writeback,
  -- I miss (oldest first).
  miss_req : process(all)
  begin
    if fetch_ffault = '0' and ic_hit = '0' and halted_r = '0'
       and halt_pend_r = '0' and fq_count_r < 2
       and not (idex_valid_r = '1' and (ex_trap = '1' or ex_halt = '1'
                                        or irq_take = '1'
                                        or ex_redirect = '1')) then
      i_miss_req <= '1';
    else
      i_miss_req <= '0';
    end if;
    if dc_ram = '1' and dc_hit = '0' and halted_r = '0' then
      d_miss_req <= '1';
    else
      d_miss_req <= '0';
    end if;
    if exmem_valid_r = '1' and (exmem_cache_op_r = 1
                                or exmem_cache_op_r = 3)
       and exmem_addr_r < to_unsigned(RAM_SIZE, 64)
       and dc_hit = '1' and dc_dirty_r(dc_set, dc_way) = '1'
       and halted_r = '0' then
      cache_wb_req <= '1';
    else
      cache_wb_req <= '0';
    end if;
    if cstate_r /= C_IDLE or d_miss_req = '1' or cache_wb_req = '1'
       or i_miss_req = '1' then
      cache_stall <= '1';
    else
      cache_stall <= '0';
    end if;
  end process;

  ------------------------------------------------------- ID register read
  -- WB bypass so a value retiring this cycle is read correctly in ID;
  -- EX forwarding covers the two younger producers.
  id_read : process(all)
    impure function rd_reg(addr : std_logic_vector(4 downto 0)) return u64 is
    begin
      if addr = "00000" then
        return (others => '0');
      elsif memwb_valid_r = '1' and memwb_rd_r = addr then
        return memwb_result_r;
      elsif memwb1_valid_r = '1' and memwb1_rd_r = addr then
        return memwb1_result_r;
      else
        return regs_r(to_integer(unsigned(addr)));
      end if;
    end function;
  begin
    id_rs1v   <= rd_reg(fq_instr_r(0)(19 downto 15));
    id_rs2v   <= rd_reg(fq_instr_r(0)(14 downto 10));
    id_storev <= rd_reg(fq_instr_r(0)(24 downto 20));
    id_rs3v   <= rd_reg(fq_instr_r(0)(9 downto 5));
    id1_rs1v  <= rd_reg(fq_instr_r(1)(19 downto 15));
    id1_rs2v  <= rd_reg(fq_instr_r(1)(14 downto 10));
    id1_rs3v  <= rd_reg(fq_instr_r(1)(9 downto 5));
  end process;

  -- Pairing: slot 1 must be a valid simple-ALU op, slot 0 must not be
  -- control/SYSTEM/CSR/CACHE/fetch-fault, and no RAW/WAW field match.
  pair_check : process(all)
    variable i0, i1 : std_logic_vector(31 downto 0);
    variable op0, op1, funct1 : integer;
    variable simple1, alone0 : boolean;
  begin
    i0 := fq_instr_r(0); i1 := fq_instr_r(1);
    op0 := to_integer(unsigned(i0(31 downto 25)));
    op1 := to_integer(unsigned(i1(31 downto 25)));
    funct1 := to_integer(unsigned(i1(9 downto 0)));
    simple1 := false;
    if i1 /= x"00000000" then
      if op1 = 16#00# and funct1 <= 40
         and not (is_unary(funct1) and i1(14 downto 10) /= "00000") then
        simple1 := true;
      elsif (op1 >= 16#01# and op1 <= 16#06#) or op1 = 16#0D#
            or op1 = 16#0A# or op1 = 16#0B# or op1 = 16#0C# then
        simple1 := true;
      elsif ((op1 >= 16#07# and op1 <= 16#09#)
             or (op1 >= 16#0E# and op1 <= 16#10#))
            and i1(14 downto 6) = "000000000" then
        simple1 := true;
      elsif op1 = 16#11#
            and to_integer(unsigned(i1(4 downto 0))) <= 2 then
        simple1 := true;
      end if;
    end if;
    alone0 := (op0 >= 16#28# and op0 <= 16#2F#)      -- branch/JAL/JALR
              or op0 = 16#40#                        -- SYSTEM
              or (op0 >= 16#41# and op0 <= 16#47#);  -- CSR / CACHE
    if fq_count_r >= 2 and fq_ffault_r(0) = '0' and fq_ffault_r(1) = '0'
       and simple1 and not alone0
       and not (i0(24 downto 20) /= "00000"
                and (i1(19 downto 15) = i0(24 downto 20)
                     or i1(14 downto 10) = i0(24 downto 20)
                     or i1(9 downto 5) = i0(24 downto 20)
                     or i1(24 downto 20) = i0(24 downto 20))) then
      pair_ok <= '1';
    else
      pair_ok <= '0';
    end if;
  end process;

  ------------------------------------------------------------ EX forwarding
  -- EX/MEM (not loads: load-use stall guarantees no dependent is in EX
  -- while its producer load is in MEM) has priority over MEM/WB.
  fwd : process(all)
    impure function fwd_mux(base : u64; addr : std_logic_vector(4 downto 0))
      return u64 is
      variable v : u64 := base;
    begin
      if addr /= "00000" then
        if memwb_valid_r = '1' and memwb_rd_r = addr then
          v := memwb_result_r;
        end if;
        if memwb1_valid_r = '1' and memwb1_rd_r = addr then
          v := memwb1_result_r;
        end if;
        if exmem_valid_r = '1' and exmem_isload_r = '0'
           and exmem_rd_r = addr then
          v := exmem_result_r;
        end if;
        if exmem1_valid_r = '1' and exmem1_rd_r = addr then
          v := exmem1_result_r;
        end if;
      else
        v := (others => '0');
      end if;
      return v;
    end function;
  begin
    opa      <= fwd_mux(idex_rs1v_r,   idex_instr_r(19 downto 15));
    opb      <= fwd_mux(idex_rs2v_r,   idex_instr_r(14 downto 10));
    op_store <= fwd_mux(idex_storev_r, idex_instr_r(24 downto 20));
    op_rs3   <= fwd_mux(idex_rs3v_r,   idex_instr_r(9 downto 5));
    opa1     <= fwd_mux(idex1_rs1v_r,  idex1_instr_r(19 downto 15));
    opb1     <= fwd_mux(idex1_rs2v_r,  idex1_instr_r(14 downto 10));
    op_rs3_1 <= fwd_mux(idex1_rs3v_r,  idex1_instr_r(9 downto 5));
  end process;

  -- Slot-1 EX: simple ALU only (pair_check guarantees the encoding).
  ex1_decode : process(all)
    variable instr  : std_logic_vector(31 downto 0);
    variable op     : integer;
    variable funct  : integer;
    variable imm15  : integer;
    variable imm15u : u64;
    variable imm20  : unsigned(19 downto 0);
  begin
    instr  := idex1_instr_r;
    op     := to_integer(unsigned(instr(31 downto 25)));
    funct  := to_integer(unsigned(instr(9 downto 0)));
    imm15  := to_integer(signed(instr(14 downto 0)));
    imm15u := unsigned(resize(signed(instr(14 downto 0)), 64));
    imm20  := unsigned(instr(19 downto 0));
    ex1_result <= (others => '0');
    if idex1_valid_r = '1' then
      if op = 16#00# then
        ex1_result <= alu_r(funct, opa1, opb1);
      elsif op >= 16#01# and op <= 16#06# then
        case op is
          when 16#01# => ex1_result <= opa1 + imm15u;
          when 16#02# => ex1_result <= opa1 and imm15u;
          when 16#03# => ex1_result <= opa1 or imm15u;
          when 16#04# => ex1_result <= opa1 xor imm15u;
          when 16#05# =>
            if signed(opa1) < imm15 then
              ex1_result <= to_unsigned(1, 64);
            end if;
          when others =>
            if opa1 < imm15u then ex1_result <= to_unsigned(1, 64); end if;
        end case;
      elsif op = 16#0D# then
        ex1_result <= sext32(opa1(31 downto 0)
                             + unsigned(to_signed(imm15, 32)));
      elsif (op >= 16#07# and op <= 16#09#)
            or (op >= 16#0E# and op <= 16#10#) then
        case op is
          when 16#07# => ex1_result <= shift_left(opa1, to_integer(unsigned(instr(5 downto 0))));
          when 16#08# => ex1_result <= shift_right(opa1, to_integer(unsigned(instr(5 downto 0))));
          when 16#09# => ex1_result <= unsigned(shift_right(signed(opa1), to_integer(unsigned(instr(5 downto 0)))));
          when 16#0E# => ex1_result <= sext32(shift_left(opa1(31 downto 0), to_integer(unsigned(instr(4 downto 0)))));
          when 16#0F# => ex1_result <= sext32(shift_right(opa1(31 downto 0), to_integer(unsigned(instr(4 downto 0)))));
          when others => ex1_result <= sext32(unsigned(shift_right(signed(opa1(31 downto 0)), to_integer(unsigned(instr(4 downto 0))))));
        end case;
      elsif op = 16#0A# then
        ex1_result <= sext32(imm20 & x"000");
      elsif op = 16#0B# then
        ex1_result <= idex1_pc_r + sext32(imm20 & x"000");
      elsif op = 16#0C# then
        ex1_result <= unsigned(resize(signed(imm20), 64));
      elsif op = 16#11# then
        case to_integer(unsigned(instr(4 downto 0))) is
          when 0 =>
            if op_rs3_1(0) = '1' then ex1_result <= opa1 + opb1 + 1;
            else ex1_result <= opa1 + opb1; end if;
          when 1 =>
            if op_rs3_1(0) = '1' then ex1_result <= opa1 - opb1 - 1;
            else ex1_result <= opa1 - opb1; end if;
          when others => ex1_result <= resize(opa1 * opb1, 64) + op_rs3_1;
        end case;
      end if;
    end if;
  end process;

  ------------------------------------------------------------- interrupts
  pending : process(all)
    variable v : u64 := (others => '0');
  begin
    v := (others => '0');
    v(1) := irq_software or sip_sw_r;
    if irq_timer = '1' or time_r >= stimecmp_r then v(5) := '1'; end if;
    v(9) := irq_external;
    pending_vec <= v;
  end process;

  irq_sel : process(all)
    variable act : u64;
  begin
    act := sie_r and pending_vec;
    irq_num <= 0;
    if act(9) = '1' then irq_num <= 9;
    elsif act(5) = '1' then irq_num <= 5;
    elsif act(1) = '1' then irq_num <= 1;
    end if;
    -- Taken at the EX boundary, pre-empting the EX instruction (sepc = its
    -- PC, it re-executes after ERET).  Traps/halt in EX win; WFI wakes and
    -- retires first, the next instruction is interrupted.
    if idex_valid_r = '1' and ex_trap = '0' and ex_halt = '0'
       and ex_wfi = '0' and sstatus_r(0) = '1' and act /= 0 then
      irq_take <= '1';
    else
      irq_take <= '0';
    end if;
  end process;

  load_use : process(all)
    variable rd : std_logic_vector(4 downto 0);
  begin
    rd := idex_instr_r(24 downto 20);
    -- Conservative source check (rs1/rs2/rd-slot/rs3 fields): false stalls
    -- on immediate bits are harmless, one bubble at most.
    if idex_valid_r = '1' and ex_isload = '1' and ex_trap = '0'
       and fq_count_r >= 1 and rd /= "00000"
       and (fq_instr_r(0)(19 downto 15) = rd
            or fq_instr_r(0)(14 downto 10) = rd
            or fq_instr_r(0)(24 downto 20) = rd
            or fq_instr_r(0)(9 downto 5) = rd
            or (pair_ok = '1'
                and (fq_instr_r(1)(19 downto 15) = rd
                     or fq_instr_r(1)(14 downto 10) = rd
                     or fq_instr_r(1)(24 downto 20) = rd
                     or fq_instr_r(1)(9 downto 5) = rd))) then
      load_use_stall <= '1';
    else
      load_use_stall <= '0';
    end if;
  end process;

  --------------------------------------------------------------------- EX
  ex_decode : process(all)
    variable instr   : std_logic_vector(31 downto 0);
    variable op      : integer;
    variable funct   : integer;
    variable imm15   : integer;
    variable imm15u  : u64;
    variable imm20   : unsigned(19 downto 0);
    variable b_imm   : integer;
    variable addr    : u64;
    variable size    : integer;
    variable csr_num : integer;
    variable csr_old : u64;
    variable csr_known, csr_ro, csr_sup : boolean;
    variable csr_src : u64;
    variable csr_writes : boolean;
    variable taken   : boolean;
    variable bus_ok  : boolean;

    procedure illegal is
    begin
      ex_trap <= '1';
      ex_cause <= to_unsigned(2, 64);
      ex_tval <= resize(unsigned(instr), 64);
    end procedure;
  begin
    instr  := idex_instr_r;
    op     := to_integer(unsigned(instr(31 downto 25)));
    funct  := to_integer(unsigned(instr(9 downto 0)));
    imm15  := to_integer(signed(instr(14 downto 0)));
    imm15u := unsigned(resize(signed(instr(14 downto 0)), 64));
    imm20  := unsigned(instr(19 downto 0));
    b_imm  := to_integer(signed(std_logic_vector'(instr(24 downto 20) & instr(9 downto 0))));

    ex_trap <= '0'; ex_cause <= (others => '0'); ex_tval <= (others => '0');
    ex_halt <= '0'; ex_redirect <= '0'; ex_target <= (others => '0');
    ex_result <= (others => '0'); ex_rd <= instr(24 downto 20);
    ex_write_rd <= '0'; ex_isload <= '0'; ex_isstore <= '0';
    ex_addr <= (others => '0'); ex_wdata <= op_store;
    ex_size <= 8; ex_sign <= '0';
    ex_csr_write <= '0'; ex_csr_num <= 0; ex_csr_new <= (others => '0');
    ex_eret <= '0'; ex_wfi <= '0'; ex_wfi_stall <= '0';
    ex_cache_op <= 0; ex_fence_i <= '0';

    if idex_valid_r = '1' then
      if idex_ffault_r = '1' then
        ex_trap <= '1'; ex_cause <= idex_fcause_r; ex_tval <= idex_pc_r;
      elsif instr = x"00000000" then
        illegal;
      elsif op = 16#00# then                                   -- ALU_R
        if funct > 40 then
          illegal;
        elsif is_unary(funct) and instr(14 downto 10) /= "00000" then
          illegal;
        else
          ex_result <= alu_r(funct, opa, opb);
          ex_write_rd <= '1';
        end if;
      elsif op >= 16#01# and op <= 16#06# then                 -- imm ALU
        ex_write_rd <= '1';
        case op is
          when 16#01# => ex_result <= opa + imm15u;            -- ADDI
          when 16#02# => ex_result <= opa and imm15u;          -- ANDI
          when 16#03# => ex_result <= opa or imm15u;           -- ORI
          when 16#04# => ex_result <= opa xor imm15u;          -- XORI
          when 16#05# =>                                       -- SLTI
            if signed(opa) < imm15 then ex_result <= to_unsigned(1, 64);
            else ex_result <= (others => '0'); end if;
          when others =>                                       -- SLTIU
            if opa < imm15u then ex_result <= to_unsigned(1, 64);
            else ex_result <= (others => '0'); end if;
        end case;
      elsif op = 16#0D# then                                   -- ADDIW
        ex_write_rd <= '1';
        ex_result <= sext32(opa(31 downto 0)
                            + unsigned(to_signed(imm15, 32)));
      elsif (op >= 16#07# and op <= 16#09#)
            or (op >= 16#0E# and op <= 16#10#) then            -- shift-imm
        if instr(14 downto 6) /= "000000000" then
          illegal;
        else
          ex_write_rd <= '1';
          case op is
            when 16#07# => ex_result <= shift_left(opa, to_integer(unsigned(instr(5 downto 0))));
            when 16#08# => ex_result <= shift_right(opa, to_integer(unsigned(instr(5 downto 0))));
            when 16#09# => ex_result <= unsigned(shift_right(signed(opa), to_integer(unsigned(instr(5 downto 0)))));
            when 16#0E# => ex_result <= sext32(shift_left(opa(31 downto 0), to_integer(unsigned(instr(4 downto 0)))));
            when 16#0F# => ex_result <= sext32(shift_right(opa(31 downto 0), to_integer(unsigned(instr(4 downto 0)))));
            when others => ex_result <= sext32(unsigned(shift_right(signed(opa(31 downto 0)), to_integer(unsigned(instr(4 downto 0))))));
          end case;
        end if;
      elsif op = 16#0A# then                                   -- LUI
        ex_write_rd <= '1';
        ex_result <= sext32(imm20 & x"000");
      elsif op = 16#0B# then                                   -- AUIPC
        ex_write_rd <= '1';
        ex_result <= idex_pc_r + sext32(imm20 & x"000");
      elsif op = 16#0C# then                                   -- LI20
        ex_write_rd <= '1';
        ex_result <= unsigned(resize(signed(imm20), 64));
      elsif op = 16#11# then                                   -- ALU_R3
        ex_write_rd <= '1';
        case to_integer(unsigned(instr(4 downto 0))) is
          when 0 =>                                            -- ADDC
            if op_rs3(0) = '1' then ex_result <= opa + opb + 1;
            else ex_result <= opa + opb; end if;
          when 1 =>                                            -- SUBB
            if op_rs3(0) = '1' then ex_result <= opa - opb - 1;
            else ex_result <= opa - opb; end if;
          when 2 => ex_result <= resize(opa * opb, 64) + op_rs3;  -- MADD
          when others => illegal; ex_write_rd <= '0';
        end case;
      elsif op >= 16#18# and op <= 16#1E# then                 -- loads
        case op is
          when 16#18# | 16#1C# => size := 1;
          when 16#19# | 16#1D# => size := 2;
          when 16#1A# | 16#1E# => size := 4;
          when others          => size := 8;
        end case;
        addr := opa + imm15u;
        ex_addr <= addr; ex_size <= size;
        if op = 16#18# or op = 16#19# or op = 16#1A# or op = 16#1B# then
          ex_sign <= '1';
        end if;
        bus_ok := (addr + to_unsigned(size, 64)
                     <= to_unsigned(RAM_SIZE, 64))
                  or addr = UART_DATA or addr = UART_STAT;
        if (size = 2 and addr(0) = '1')
           or (size = 4 and addr(1 downto 0) /= "00")
           or (size = 8 and addr(2 downto 0) /= "000") then
          ex_trap <= '1'; ex_cause <= to_unsigned(4, 64); ex_tval <= addr;
        elsif pmp_fault(pmpcfg_r, pmpaddr_r, mode_s_r, addr, 0)
              or pmp_fault(pmpcfg_r, pmpaddr_r, mode_s_r,
                           addr + to_unsigned(size - 1, 64), 0) then
          ex_trap <= '1'; ex_cause <= to_unsigned(5, 64); ex_tval <= addr;
        elsif not bus_ok then
          ex_trap <= '1'; ex_cause <= to_unsigned(5, 64); ex_tval <= addr;
        else
          ex_isload <= '1'; ex_write_rd <= '1';
        end if;
      elsif op = 16#1F# then                                   -- PREFETCH
        null;                                                  -- hint, no trap
      elsif op >= 16#20# and op <= 16#23# then                 -- stores
        case op is
          when 16#20# => size := 1;
          when 16#21# => size := 2;
          when 16#22# => size := 4;
          when others => size := 8;
        end case;
        addr := opa + imm15u;
        ex_addr <= addr; ex_size <= size;
        bus_ok := (addr + to_unsigned(size, 64)
                     <= to_unsigned(RAM_SIZE, 64))
                  or addr = UART_DATA or addr = UART_STAT;
        if (size = 2 and addr(0) = '1')
           or (size = 4 and addr(1 downto 0) /= "00")
           or (size = 8 and addr(2 downto 0) /= "000") then
          ex_trap <= '1'; ex_cause <= to_unsigned(6, 64); ex_tval <= addr;
        elsif pmp_fault(pmpcfg_r, pmpaddr_r, mode_s_r, addr, 1)
              or pmp_fault(pmpcfg_r, pmpaddr_r, mode_s_r,
                           addr + to_unsigned(size - 1, 64), 1) then
          ex_trap <= '1'; ex_cause <= to_unsigned(7, 64); ex_tval <= addr;
        elsif not bus_ok then
          ex_trap <= '1'; ex_cause <= to_unsigned(7, 64); ex_tval <= addr;
        else
          ex_isstore <= '1';
        end if;
      elsif op >= 16#28# and op <= 16#2D# then                 -- branches
        case op is
          when 16#28# => taken := opa = opb;
          when 16#29# => taken := opa /= opb;
          when 16#2A# => taken := signed(opa) < signed(opb);
          when 16#2B# => taken := signed(opa) >= signed(opb);
          when 16#2C# => taken := opa < opb;
          when others => taken := opa >= opb;
        end case;
        if taken then
          ex_redirect <= '1';
          ex_target <= idex_pc_r
            + unsigned(shift_left(to_signed(b_imm, 64), 2));
        end if;
      elsif op = 16#2E# then                                   -- JAL
        ex_write_rd <= '1';
        ex_result <= idex_pc_r + 4;
        ex_redirect <= '1';
        ex_target <= idex_pc_r
          + unsigned(shift_left(resize(signed(imm20), 64), 2));
      elsif op = 16#2F# then                                   -- JALR
        ex_write_rd <= '1';
        ex_result <= idex_pc_r + 4;
        ex_redirect <= '1';
        ex_target <= opa + imm15u;                             -- no bit clear
      elsif op = 16#40# then                                   -- SYSTEM
        if instr(24 downto 15) /= "0000000000" then
          illegal;
        else
          case to_integer(unsigned(instr(14 downto 0))) is
            when 0 =>                                          -- ECALL
              ex_trap <= '1'; ex_tval <= (others => '0');
              if mode_s_r = '1' then ex_cause <= to_unsigned(9, 64);
              else ex_cause <= to_unsigned(8, 64); end if;
            when 1 =>                                          -- EBREAK
              if stvec_r = 0 then
                ex_halt <= '1'; ex_cause <= to_unsigned(3, 64);
              else
                ex_trap <= '1'; ex_cause <= to_unsigned(3, 64);
                ex_tval <= (others => '0');
              end if;
            when 2 =>                                          -- WFI
              if mode_s_r = '0' then
                illegal;
              else
                ex_wfi <= '1';
                if (sie_r and pending_vec) = 0 then
                  ex_wfi_stall <= '1';
                end if;
              end if;
            when 3 =>                                          -- ERET
              if mode_s_r = '0' then
                illegal;
              else
                ex_eret <= '1';
                ex_redirect <= '1';
                ex_target <= sepc_r;
              end if;
            when 4 => null;                                    -- FENCE
            when 5 =>                                          -- FENCE.I
              ex_fence_i <= '1';        -- invalidate I-cache (below)
              ex_redirect <= '1';                              -- serialise
              ex_target <= idex_pc_r + 4;
            when 6 =>                                          -- SFENCE.VMA
              ex_redirect <= '1';        -- no TLB yet; serialise only
              ex_target <= idex_pc_r + 4;
            when others => illegal;
          end case;
        end if;
      elsif op >= 16#41# and op <= 16#46# then                 -- CSR ops
        csr_num := to_integer(unsigned(instr(14 downto 0)));
        csr_old := (others => '0');
        csr_known := true; csr_ro := false; csr_sup := true;
        case csr_num is
          when 16#003# => csr_old := fcsr_r; csr_sup := false;
          when 16#100# => csr_old := sstatus_r;
          when 16#104# => csr_old := sie_r;
          when 16#105# => csr_old := stvec_r;
          when 16#140# => csr_old := sscratch_r;
          when 16#141# => csr_old := sepc_r;
          when 16#142# => csr_old := scause_r;
          when 16#143# => csr_old := stval_r;
          when 16#144# => csr_old := pending_vec;
          when 16#14D# => csr_old := stimecmp_r;
          when 16#180# => csr_old := ptbr_r;
          when 16#3A0# => csr_old := pmpcfg_r;
          when 16#3B0# to 16#3B7# =>
            csr_old := pmpaddr_r(csr_num - 16#3B0#);
          when 16#C00# => csr_old := cycle_r; csr_ro := true; csr_sup := false;
          when 16#C01# => csr_old := time_r; csr_ro := true; csr_sup := false;
          when 16#C02# => csr_old := instret_r; csr_ro := true; csr_sup := false;
          when 16#F14# => csr_old := (others => '0'); csr_ro := true; csr_sup := false;
          when 16#F15# => csr_old := (others => '0'); csr_ro := true; csr_sup := false;
          when others => csr_known := false;
        end case;
        if op >= 16#44# then
          csr_src := resize(unsigned(instr(19 downto 15)), 64);
        else
          csr_src := opa;
        end if;
        csr_writes := not ((op = 16#42# or op = 16#43#
                            or op = 16#45# or op = 16#46#)
                           and instr(19 downto 15) = "00000");
        if not csr_known then
          illegal;
        elsif csr_sup and mode_s_r = '0' then
          illegal;
        elsif csr_writes and csr_ro then
          illegal;
        else
          ex_write_rd <= '1';
          ex_result <= csr_old;
          if csr_writes then
            ex_csr_write <= '1';
            ex_csr_num <= csr_num;
            case op is
              when 16#41# | 16#44# => ex_csr_new <= csr_src;
              when 16#42# | 16#45# => ex_csr_new <= csr_old or csr_src;
              when others          => ex_csr_new <= csr_old and not csr_src;
            end case;
            ex_redirect <= '1';                                -- serialise
            ex_target <= idex_pc_r + 4;
          end if;
        end if;
      elsif op = 16#47# then                                   -- CACHE
        -- imm15: 0 clean / 1 invalidate / 2 clean+invalidate, by rs1
        -- address (F64-ISA.md section 11).  The operation itself runs
        -- in MEM (in order against older stores); younger fetches are
        -- flushed and refetched.  Other selectors and non-RAM addresses
        -- are NOPs, matching the golden model.  PMP-checked like a
        -- store (DECISIONS #12, Jeff 18 Dec 2026): U mode may only
        -- maintain lines inside its PMP regions; violation traps
        -- precisely with cause 7 (store access fault), tval = address.
        if imm15 >= 0 and imm15 <= 2 then
          if pmp_fault(pmpcfg_r, pmpaddr_r, mode_s_r, opa, 1) then
            ex_trap <= '1'; ex_cause <= to_unsigned(7, 64);
            ex_tval <= opa;
          else
            ex_cache_op <= imm15 + 1;
            ex_addr <= opa;
            ex_redirect <= '1';
            ex_target <= idex_pc_r + 4;
          end if;
        end if;
      else
        -- FP/SIMD/atomics/crypto/reserved: illegal in Stage 1.
        illegal;
      end if;
    end if;
  end process;

  -------------------------------------------------------------------- MEM
  -- D-cache lookup for the MEM instruction (load/store, or CACHE op:
  -- the set/tag compare is shared, dc_ram marks cacheable accesses).
  dc_lookup : process(all)
    variable set_v : natural range 0 to 127;
  begin
    set_v := to_integer(exmem_addr_r(11 downto 5));
    dc_set <= set_v;
    if dc_valid_r(set_v, 0) = '1'
       and dc_tag_r(set_v, 0) = exmem_addr_r(63 downto 12) then
      dc_hit <= '1'; dc_way <= 0;
    elsif dc_valid_r(set_v, 1) = '1'
          and dc_tag_r(set_v, 1) = exmem_addr_r(63 downto 12) then
      dc_hit <= '1'; dc_way <= 1;
    else
      dc_hit <= '0'; dc_way <= 0;
    end if;
    if dc_valid_r(set_v, 0) = '0' then
      dc_victim <= 0;
    elsif dc_valid_r(set_v, 1) = '0' then
      dc_victim <= 1;
    elsif dc_lru_r(set_v) = '0' then
      dc_victim <= 0;
    else
      dc_victim <= 1;
    end if;
    if exmem_valid_r = '1' and (exmem_isload_r = '1'
                                or exmem_isstore_r = '1')
       and exmem_addr_r < to_unsigned(RAM_SIZE, 64) then
      dc_ram <= '1';
    else
      dc_ram <= '0';
    end if;
  end process;

  -- Backing data port: FSM writeback/fill beats while they run, else
  -- the MEM access -- but only MMIO reaches the port now.  RAM loads
  -- and stores are served by the D-cache (write-back: a store hit
  -- touches no backing memory).  MMIO side effects are gated with
  -- not cache_stall so a held MEM instruction fires exactly once, in
  -- the cycle it completes.
  dmem_port : process(all)
    variable chunk : std_logic_vector(63 downto 0);
  begin
    chunk := (others => '0');
    if beat_r <= 3 then               -- beat_r runs to 7 during I-fill
      for i in 0 to 7 loop
        chunk(i * 8 + 7 downto i * 8)
          := wb_line_r(beat_r * 64 + i * 8 + 7 downto beat_r * 64 + i * 8);
      end loop;
    end if;
    if cstate_r = C_DWB or cstate_r = C_CWB then
      dmem_addr  <= std_logic_vector(wb_addr_r
                                     + to_unsigned(beat_r * 8, 64));
      dmem_wdata <= chunk;
      dmem_we <= '1'; dmem_re <= '0'; dmem_size <= x"8";
    elsif cstate_r = C_DFILL then
      dmem_addr  <= std_logic_vector(fsm_addr_r
                                     + to_unsigned(beat_r * 8, 64));
      dmem_wdata <= (others => '0');
      dmem_we <= '0'; dmem_re <= '0'; dmem_size <= x"8";
    else
      dmem_addr  <= std_logic_vector(exmem_addr_r);
      dmem_wdata <= std_logic_vector(exmem_wdata_r);
      dmem_size  <= std_logic_vector(to_unsigned(exmem_size_r, 4));
      if exmem_valid_r = '1' and cache_stall = '0'
         and exmem_addr_r >= to_unsigned(RAM_SIZE, 64) then
        dmem_we <= exmem_isstore_r;
        dmem_re <= exmem_isload_r;
      else
        dmem_we <= '0'; dmem_re <= '0';
      end if;
    end if;
  end process;

  mem_extract : process(all)
    variable raw : u64;
    variable line_v : line_t;
    variable chunk : u64;
  begin
    if dc_ram = '1' and exmem_isload_r = '1' and dc_hit = '1' then
      -- bytes from the cached line, shifted so the addressed byte is low
      line_v := dc_data_r(dc_set, dc_way);
      chunk := (others => '0');
      for i in 0 to 7 loop
        chunk(i * 8 + 7 downto i * 8) := unsigned(line_v(
          to_integer(exmem_addr_r(4 downto 3)) * 64 + i * 8 + 7
          downto to_integer(exmem_addr_r(4 downto 3)) * 64 + i * 8));
      end loop;
      raw := shift_right(chunk,
                         to_integer(exmem_addr_r(2 downto 0)) * 8);
    else
      raw := unsigned(dmem_rdata);      -- MMIO (or don't-care on a miss)
    end if;
    if exmem_isload_r = '1' then
      case exmem_size_r is
        when 1 =>
          if exmem_sign_r = '1' then
            mem_result <= unsigned(resize(signed(raw(7 downto 0)), 64));
          else mem_result <= resize(raw(7 downto 0), 64); end if;
        when 2 =>
          if exmem_sign_r = '1' then
            mem_result <= unsigned(resize(signed(raw(15 downto 0)), 64));
          else mem_result <= resize(raw(15 downto 0), 64); end if;
        when 4 =>
          if exmem_sign_r = '1' then
            mem_result <= sext32(raw(31 downto 0));
          else mem_result <= resize(raw(31 downto 0), 64); end if;
        when others =>
          mem_result <= raw;
      end case;
    else
      mem_result <= exmem_result_r;
    end if;
  end process;

  dbg_pc <= std_logic_vector(halt_pc_r) when halt_pend_r = '1' or halted_r = '1'
            else std_logic_vector(pc_fetch_r);
  dbg_halted <= halted_r;
  dbg_cause <= std_logic_vector(cause_r);
  dbg_icache_hits   <= std_logic_vector(ic_hits_r);
  dbg_icache_misses <= std_logic_vector(ic_misses_r);
  dbg_dcache_hits   <= std_logic_vector(dc_hits_r);
  dbg_dcache_misses <= std_logic_vector(dc_misses_r);
  dbg_reg_data <= (others => '0') when dbg_reg_addr = "00000"
                  else std_logic_vector(
                         regs_r(to_integer(unsigned(dbg_reg_addr))));

  ------------------------------------------------------------- clocked core
  clocked : process(clk)
    variable trap_target : u64;
    variable cause_val   : u64;
    variable cfg_v       : u64;
    variable byte_v      : unsigned(7 downto 0);
    variable line_v      : line_t;
    variable fq_n        : natural range 0 to 4;
    variable fq_pc_v     : fq_pc_t;
    variable fq_instr_v  : fq_instr_t;
    variable fq_ff_v     : std_logic_vector(3 downto 0);
    variable fq_fc_v     : fq_cause_t;
    variable pop_n       : natural range 0 to 2;
    variable push_n      : natural range 0 to 2;
  begin
    if rising_edge(clk) then
      if rst = '1' then
        regs_r <= (others => (others => '0'));
        mode_s_r <= '1';
        fcsr_r <= (others => '0'); sstatus_r <= (others => '0');
        sie_r <= (others => '0'); stvec_r <= (others => '0');
        sscratch_r <= (others => '0'); sepc_r <= (others => '0');
        scause_r <= (others => '0'); stval_r <= (others => '0');
        sip_sw_r <= '0'; stimecmp_r <= (others => '1');
        ptbr_r <= (others => '0'); pmpcfg_r <= (others => '0');
        pmpaddr_r <= (others => (others => '0'));
        cycle_r <= (others => '0'); time_r <= (others => '0');
        instret_r <= (others => '0');
        halted_r <= '0'; halt_pend_r <= '0';
        halt_pc_r <= (others => '0'); cause_r <= (others => '0');
        pc_fetch_r <= (others => '0');
        fq_count_r <= 0; idex_valid_r <= '0'; idex1_valid_r <= '0';
        exmem_valid_r <= '0'; memwb_valid_r <= '0';
        exmem1_valid_r <= '0'; memwb1_valid_r <= '0';
        exmem_rd_r <= (others => '0'); memwb_rd_r <= (others => '0');
        exmem_isload_r <= '0'; exmem_isstore_r <= '0';
        exmem_cache_op_r <= 0;
        ic_valid_r <= (others => (others => '0'));
        dc_valid_r <= (others => (others => '0'));
        dc_dirty_r <= (others => (others => '0'));
        ic_hits_r <= (others => '0'); ic_misses_r <= (others => '0');
        dc_hits_r <= (others => '0'); dc_misses_r <= (others => '0');
        i_missed_r <= '0'; d_missed_r <= '0';
        cstate_r <= C_IDLE; beat_r <= 0;
      elsif halted_r = '1' then
        null;                                                  -- frozen
      else
        -- counters
        if sstatus_r(9) = '0' then                             -- CFREEZE
          cycle_r <= cycle_r + 1;
          time_r <= time_r + 1;
        end if;

        if cache_stall = '1' then
          -- Pipeline frozen: no retire, no MEM side effect (ports gated
          -- above), EX instruction held -- traps/interrupts are simply
          -- taken later, still precisely.  Only the cache FSM moves.
          if cstate_r = C_IDLE then
            beat_r <= 0;
            if d_miss_req = '1' then
              dc_misses_r <= dc_misses_r + 1;
              d_missed_r <= '1';
              fsm_set_r <= dc_set;
              fsm_way_r <= dc_victim;
              fsm_tag_r <= exmem_addr_r(63 downto 12);
              fsm_addr_r <= shift_left(shift_right(exmem_addr_r, 5), 5);
              if dc_valid_r(dc_set, dc_victim) = '1'
                 and dc_dirty_r(dc_set, dc_victim) = '1' then
                wb_addr_r <= dc_tag_r(dc_set, dc_victim)
                             & to_unsigned(dc_set, 7) & "00000";
                wb_line_r <= dc_data_r(dc_set, dc_victim);
                cstate_r <= C_DWB;            -- dirty victim first
              else
                cstate_r <= C_DFILL;
              end if;
            elsif cache_wb_req = '1' then
              fsm_set_r <= dc_set;
              fsm_way_r <= dc_way;
              cwb_op_r <= exmem_cache_op_r;
              wb_addr_r <= shift_left(shift_right(exmem_addr_r, 5), 5);
              wb_line_r <= dc_data_r(dc_set, dc_way);
              cstate_r <= C_CWB;
            else                              -- i_miss_req
              ic_misses_r <= ic_misses_r + 1;
              i_missed_r <= '1';
              fsm_set_r <= ic_set;
              fsm_way_r <= ic_victim;
              fsm_tag_r <= pc_fetch_r(63 downto 12);
              fsm_addr_r <= shift_left(shift_right(pc_fetch_r, 5), 5);
              cstate_r <= C_IFILL;
            end if;
          elsif cstate_r = C_IFILL then
            line_v := fill_line_r;
            for i in 0 to 3 loop
              line_v(beat_r * 32 + i * 8 + 7 downto beat_r * 32 + i * 8)
                := imem_data(i * 8 + 7 downto i * 8);
            end loop;
            fill_line_r <= line_v;
            if beat_r = 7 then
              ic_data_r(fsm_set_r, fsm_way_r) <= line_v;
              ic_tag_r(fsm_set_r, fsm_way_r) <= fsm_tag_r;
              ic_valid_r(fsm_set_r, fsm_way_r) <= '1';
              if fsm_way_r = 0 then ic_lru_r(fsm_set_r) <= '1';
              else ic_lru_r(fsm_set_r) <= '0'; end if;
              cstate_r <= C_IDLE; beat_r <= 0;
            else
              beat_r <= beat_r + 1;
            end if;
          elsif cstate_r = C_DFILL then
            line_v := fill_line_r;
            for i in 0 to 7 loop
              line_v(beat_r * 64 + i * 8 + 7 downto beat_r * 64 + i * 8)
                := dmem_rdata(i * 8 + 7 downto i * 8);
            end loop;
            fill_line_r <= line_v;
            if beat_r = 3 then
              dc_data_r(fsm_set_r, fsm_way_r) <= line_v;
              dc_tag_r(fsm_set_r, fsm_way_r) <= fsm_tag_r;
              dc_valid_r(fsm_set_r, fsm_way_r) <= '1';
              dc_dirty_r(fsm_set_r, fsm_way_r) <= '0';
              if fsm_way_r = 0 then dc_lru_r(fsm_set_r) <= '1';
              else dc_lru_r(fsm_set_r) <= '0'; end if;
              cstate_r <= C_IDLE; beat_r <= 0;
            else
              beat_r <= beat_r + 1;
            end if;
          elsif cstate_r = C_DWB then
            if beat_r = 3 then
              cstate_r <= C_DFILL; beat_r <= 0;
            else
              beat_r <= beat_r + 1;
            end if;
          else                                -- C_CWB
            if beat_r = 3 then
              dc_dirty_r(fsm_set_r, fsm_way_r) <= '0';
              if cwb_op_r = 3 then            -- flush: clean+invalidate
                dc_valid_r(fsm_set_r, fsm_way_r) <= '0';
              end if;
              cstate_r <= C_IDLE; beat_r <= 0;
            else
              beat_r <= beat_r + 1;
            end if;
          end if;

        else
        -- WB: retire (both slots; pair WAW was prevented at issue)
        if memwb_valid_r = '1' and memwb1_valid_r = '1' then
          instret_r <= instret_r + 2;
        elsif memwb_valid_r = '1' or memwb1_valid_r = '1' then
          instret_r <= instret_r + 1;
        end if;
        if memwb_valid_r = '1' and memwb_rd_r /= "00000" then
          regs_r(to_integer(unsigned(memwb_rd_r))) <= memwb_result_r;
        end if;
        if memwb1_valid_r = '1' and memwb1_rd_r /= "00000" then
          regs_r(to_integer(unsigned(memwb1_rd_r))) <= memwb1_result_r;
        end if;

        -- MEM -> WB (always advances; MEM instructions cannot trap,
        -- all faults were detected in EX)
        memwb_valid_r <= exmem_valid_r;
        memwb_rd_r <= exmem_rd_r;
        memwb_result_r <= mem_result;
        memwb1_valid_r <= exmem1_valid_r;
        memwb1_rd_r <= exmem1_rd_r;
        memwb1_result_r <= exmem1_result_r;

        -- MEM instruction completes this cycle (every non-stall cycle,
        -- including drain/WFI/load-use/trap cycles): apply its D-cache
        -- effects exactly once.
        if dc_ram = '1' then
          if d_missed_r = '0' then
            dc_hits_r <= dc_hits_r + 1;
          end if;
          d_missed_r <= '0';
          if dc_way = 0 then dc_lru_r(dc_set) <= '1';
          else dc_lru_r(dc_set) <= '0'; end if;
          if exmem_isstore_r = '1' then       -- write-back store hit
            line_v := dc_data_r(dc_set, dc_way);
            for i in 0 to 7 loop
              if i < exmem_size_r then
                line_v((to_integer(exmem_addr_r(4 downto 0)) + i) * 8 + 7
                       downto
                       (to_integer(exmem_addr_r(4 downto 0)) + i) * 8)
                  := std_logic_vector(
                       exmem_wdata_r(i * 8 + 7 downto i * 8));
              end if;
            end loop;
            dc_data_r(dc_set, dc_way) <= line_v;
            dc_dirty_r(dc_set, dc_way) <= '1';
          end if;
        end if;
        if exmem_valid_r = '1' and exmem_cache_op_r /= 0
           and exmem_addr_r < to_unsigned(RAM_SIZE, 64)
           and dc_hit = '1' then
          -- clean of a dirty line already went through C_CWB (this is
          -- the replay, now clean); invalidate drops dirty data by
          -- design (DMA semantics, F64-ISA.md section 10).
          if exmem_cache_op_r = 2 or exmem_cache_op_r = 3 then
            dc_valid_r(dc_set, dc_way) <= '0';
            dc_dirty_r(dc_set, dc_way) <= '0';
          end if;
        end if;

        if halt_pend_r = '1' then
          -- draining older instructions after EBREAK halt
          exmem_valid_r <= '0'; exmem_isload_r <= '0'; exmem_isstore_r <= '0';
          exmem_cache_op_r <= 0; i_missed_r <= '0';
          exmem1_valid_r <= '0';
          idex_valid_r <= '0'; idex1_valid_r <= '0'; fq_count_r <= 0;
          if exmem_valid_r = '0' and memwb_valid_r = '0' then
            halted_r <= '1';
          end if;

        elsif ex_wfi_stall = '1' and idex_valid_r = '1' then
          -- WFI waits in EX; IF/ID frozen, MEM/WB drain
          exmem_valid_r <= '0'; exmem_isload_r <= '0'; exmem_isstore_r <= '0';
          exmem_cache_op_r <= 0;
          exmem_rd_r <= (others => '0');
          exmem1_valid_r <= '0'; idex1_valid_r <= '0';

        elsif load_use_stall = '1' then
          -- dependent held in ID, bubble into EX, load advances to MEM
          exmem_valid_r <= '1';
          exmem_rd_r <= idex_instr_r(24 downto 20);
          exmem_result_r <= ex_result;
          exmem_isload_r <= '1'; exmem_isstore_r <= '0';
          exmem_cache_op_r <= 0;
          exmem_addr_r <= ex_addr; exmem_wdata_r <= ex_wdata;
          exmem_size_r <= ex_size; exmem_sign_r <= ex_sign;
          exmem1_valid_r <= idex1_valid_r;
          exmem1_rd_r <= idex1_instr_r(24 downto 20);
          exmem1_result_r <= ex1_result;
          idex_valid_r <= '0'; idex1_valid_r <= '0';
          -- pc_fetch_r and fetch queue frozen

        elsif idex_valid_r = '1'
              and (ex_trap = '1' or irq_take = '1' or ex_halt = '1') then
          -- precise trap / interrupt / halt at EX boundary
          exmem_valid_r <= '0'; exmem_isload_r <= '0'; exmem_isstore_r <= '0';
          exmem_cache_op_r <= 0; i_missed_r <= '0';
          exmem_rd_r <= (others => '0');
          exmem1_valid_r <= '0';
          idex_valid_r <= '0'; idex1_valid_r <= '0'; fq_count_r <= 0;
          if ex_halt = '1' then
            halt_pend_r <= '1';
            halt_pc_r <= idex_pc_r;
            cause_r <= to_unsigned(3, 64);
          else
            if irq_take = '1' then
              cause_val := (others => '0');
              cause_val(63) := '1';
              cause_val(3 downto 0) := to_unsigned(irq_num, 4);
              stval_r <= (others => '0');
              if stvec_r(1 downto 0) = "01" then
                trap_target := (stvec_r and x"FFFFFFFFFFFFFFFC")
                               + to_unsigned(4 * irq_num, 64);
              else
                trap_target := stvec_r and x"FFFFFFFFFFFFFFFC";
              end if;
            else
              cause_val := ex_cause;
              stval_r <= ex_tval;
              if stvec_r(1 downto 0) = "01" then
                trap_target := (stvec_r and x"FFFFFFFFFFFFFFFC")
                  + shift_left(resize(ex_cause(15 downto 0), 64), 2);
              else
                trap_target := stvec_r and x"FFFFFFFFFFFFFFFC";
              end if;
            end if;
            sepc_r <= idex_pc_r;
            scause_r <= cause_val;
            cause_r <= cause_val;
            sstatus_r(2) <= mode_s_r;                          -- SPP
            sstatus_r(1) <= sstatus_r(0);                      -- SPIE <- SIE
            sstatus_r(0) <= '0';                               -- SIE <- 0
            mode_s_r <= '1';
            pc_fetch_r <= trap_target;
          end if;

        else
          -- EX -> MEM (normal completion, incl. taken branches/ERET/CSR)
          if idex_valid_r = '1' then
            exmem_valid_r <= '1';
            if ex_write_rd = '1' then exmem_rd_r <= ex_rd;
            else exmem_rd_r <= (others => '0'); end if;
            exmem_result_r <= ex_result;
            exmem_isload_r <= ex_isload;
            exmem_isstore_r <= ex_isstore;
            exmem_cache_op_r <= ex_cache_op;
            exmem_addr_r <= ex_addr; exmem_wdata_r <= ex_wdata;
            exmem_size_r <= ex_size; exmem_sign_r <= ex_sign;
            exmem1_valid_r <= idex1_valid_r;
            exmem1_rd_r <= idex1_instr_r(24 downto 20);
            exmem1_result_r <= ex1_result;

            if ex_csr_write = '1' then
              case ex_csr_num is
                when 16#003# => fcsr_r <= resize(ex_csr_new(8 downto 0), 64);
                when 16#100# => sstatus_r <= resize(ex_csr_new(9 downto 0), 64);
                when 16#104# =>
                  sie_r <= ex_csr_new and x"0000000000000222";
                when 16#105# => stvec_r <= ex_csr_new;
                when 16#140# => sscratch_r <= ex_csr_new;
                when 16#141# => sepc_r <= ex_csr_new;
                when 16#142# => scause_r <= ex_csr_new;
                when 16#143# => stval_r <= ex_csr_new;
                when 16#144# => sip_sw_r <= ex_csr_new(1);
                when 16#14D# => stimecmp_r <= ex_csr_new;
                when 16#180# => ptbr_r <= ex_csr_new;
                when 16#3A0# =>
                  cfg_v := pmpcfg_r;
                  for i in 0 to 7 loop
                    if cfg_v(i * 8 + 7) = '0' then      -- not locked
                      byte_v := resize(shift_right(ex_csr_new, i * 8), 8)
                                and x"9F";  -- R,W,X,mode[4:3],lock
                      cfg_v(i * 8 + 7 downto i * 8) := byte_v;
                    end if;
                  end loop;
                  pmpcfg_r <= cfg_v;
                when 16#3B0# to 16#3B7# =>
                  if pmpcfg_r((ex_csr_num - 16#3B0#) * 8 + 7) = '0' then
                    pmpaddr_r(ex_csr_num - 16#3B0#) <= ex_csr_new;
                  end if;
                when others => null;
              end case;
            end if;

            if ex_eret = '1' then
              mode_s_r <= sstatus_r(2);                        -- SPP
              sstatus_r(0) <= sstatus_r(1);                    -- SIE <- SPIE
              sstatus_r(1) <= '1';                             -- SPIE <- 1
            end if;
            if ex_fence_i = '1' then
              for si in 0 to 127 loop         -- FENCE.I: drop all I lines
                ic_valid_r(si, 0) <= '0';
                ic_valid_r(si, 1) <= '0';
              end loop;
            end if;
          else
            exmem_valid_r <= '0'; exmem_isload_r <= '0';
            exmem_isstore_r <= '0'; exmem_rd_r <= (others => '0');
            exmem_cache_op_r <= 0; exmem1_valid_r <= '0';
          end if;

          if idex_valid_r = '1' and ex_redirect = '1' then
            -- branch/jump/ERET/serialise: flush younger, refetch target
            pc_fetch_r <= ex_target;
            fq_count_r <= 0;
            idex_valid_r <= '0'; idex1_valid_r <= '0';
            i_missed_r <= '0';
          else
            -- Issue queue head(s) to EX; fetch up to two more.
            fq_n := fq_count_r;
            fq_pc_v := fq_pc_r; fq_instr_v := fq_instr_r;
            fq_ff_v := fq_ffault_r; fq_fc_v := fq_fcause_r;
            pop_n := 0;
            if fq_n >= 1 then
              idex_valid_r <= '1';
              idex_pc_r <= fq_pc_v(0);
              idex_instr_r <= fq_instr_v(0);
              idex_ffault_r <= fq_ff_v(0);
              idex_fcause_r <= fq_fc_v(0);
              idex_rs1v_r <= id_rs1v;
              idex_rs2v_r <= id_rs2v;
              idex_storev_r <= id_storev;
              idex_rs3v_r <= id_rs3v;
              if pair_ok = '1' then
                pop_n := 2;
                idex1_valid_r <= '1';
                idex1_pc_r <= fq_pc_v(1);
                idex1_instr_r <= fq_instr_v(1);
                idex1_rs1v_r <= id1_rs1v;
                idex1_rs2v_r <= id1_rs2v;
                idex1_rs3v_r <= id1_rs3v;
              else
                pop_n := 1;
                idex1_valid_r <= '0';
              end if;
            else
              idex_valid_r <= '0'; idex1_valid_r <= '0';
            end if;
            for i in 0 to 3 loop
              if i + pop_n <= 3 then
                fq_pc_v(i) := fq_pc_v(i + pop_n);
                fq_instr_v(i) := fq_instr_v(i + pop_n);
                fq_ff_v(i) := fq_ff_v(i + pop_n);
                fq_fc_v(i) := fq_fc_v(i + pop_n);
              end if;
            end loop;
            fq_n := fq_n - pop_n;
            -- Fetch push: fault words enter alone; a hit pushes two
            -- when the second word is in-line and fault-free.
            push_n := 0;
            if halt_pend_r = '0' and fq_n < 2 then
              if fetch_ffault = '1' then
                push_n := 1;
                fq_pc_v(fq_n) := pc_fetch_r;
                fq_instr_v(fq_n) := fetch_instr;
                fq_ff_v(fq_n) := '1';
                fq_fc_v(fq_n) := fetch_fcause;
              elsif ic_hit = '1' then
                push_n := 1;
                fq_pc_v(fq_n) := pc_fetch_r;
                fq_instr_v(fq_n) := fetch_instr;
                fq_ff_v(fq_n) := '0';
                fq_fc_v(fq_n) := (others => '0');
                if fetch_two_ok = '1' and fq_n = 0 then
                  push_n := 2;
                  fq_pc_v(fq_n + 1) := pc_fetch_r + 4;
                  fq_instr_v(fq_n + 1) := fetch_instr1;
                  fq_ff_v(fq_n + 1) := '0';
                  fq_fc_v(fq_n + 1) := (others => '0');
                end if;
              end if;
            end if;
            if push_n > 0 then
              pc_fetch_r <= pc_fetch_r + to_unsigned(push_n * 4, 64);
              if fetch_ffault = '0' then
                if i_missed_r = '0' then
                  ic_hits_r <= ic_hits_r + to_unsigned(push_n, 64);
                end if;
                if ic_way = 0 then ic_lru_r(ic_set) <= '1';
                else ic_lru_r(ic_set) <= '0'; end if;
              end if;
              i_missed_r <= '0';
            end if;
            fq_count_r <= fq_n + push_n;
            fq_pc_r <= fq_pc_v; fq_instr_r <= fq_instr_v;
            fq_ffault_r <= fq_ff_v; fq_fcause_r <= fq_fc_v;
          end if;
        end if;
        end if;                               -- cache_stall
      end if;
    end if;
  end process;

end architecture rtl;
