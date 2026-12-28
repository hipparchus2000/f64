-- F64 in-order slim core (stream b, 28 Dec 2026): 5-stage F/D/X/M/W,
-- 1-wide, same integer ISA subset as fit11 bring-up config
-- (no FP/vector/paging/PMP/atomics: those opcodes trap illegal),
-- serial mul/div, no caches (fetch/load from shared memory,
-- combinational read, mem_ready_i wait-state handshake).
-- Same external memory/debug contract shape as f64_core so the
-- quad arbiter / SoC tops can instantiate either.
-- Precise traps: trap flag rides to W; younger flushed in X.
-- CSR subset: sstatus/sie/stvec/sscratch/sepc/scause/stval/sip/
-- stimecmp, cycle/time/instret, mhartid, sarch (FP bits clear),
-- ptbr/pmp read 0. SYSTEM: ECALL/EBREAK(halt if stvec=0)/WFI(nop)/
-- ERET/FENCE/FENCE.I/SFENCE.VMA(nop). CACHE op = nop (no caches).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_core_inorder is
  generic (
    RAM_SIZE_BYTES : natural := 262144;
    RESET_PC : natural := 536870912;
    HART_ID : natural := 0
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
    trace_valid : out std_logic;
    trace_pc    : out std_logic_vector(63 downto 0);
    trace_rd    : out std_logic_vector(7 downto 0);
    trace_val   : out std_logic_vector(63 downto 0);
    mem_ready_i : in std_logic := '1'
  );
end entity;

architecture rtl of f64_core_inorder is
  subtype u64 is unsigned(63 downto 0);
  type regfile_t is array (0 to 31) of u64;
  signal regs : regfile_t := (others => (others => '0'));

  -- pipeline registers: D, X, M, W (F is pc_r + combinational imem)
  signal pc_r : u64 := to_unsigned(RESET_PC, 64);
  signal halted_r : std_logic := '0';
  signal halt_pending_r : std_logic := '0';
  signal cause_r : u64 := (others => '0');

  type stage_t is record
    valid : std_logic;
    pc : u64;
    instr : std_logic_vector(31 downto 0);
    rd : natural range 0 to 31;
    rs1 : natural range 0 to 31;
    rs2 : natural range 0 to 31;
    rs3 : natural range 0 to 31;
    val1 : u64; val2 : u64; val3 : u64;
    result : u64;
    write_rd : std_logic;
    is_load : std_logic;
    is_store : std_logic;
    mem_size : natural range 0 to 8;
    load_sign : std_logic;
    trap : std_logic;
    cause : u64;
    tval : u64;
  end record;
  constant STAGE_EMPTY : stage_t := (
    valid => '0', pc => (others => '0'), instr => (others => '0'),
    rd => 0, rs1 => 0, rs2 => 0, rs3 => 0,
    val1 => (others => '0'), val2 => (others => '0'),
    val3 => (others => '0'), result => (others => '0'),
    write_rd => '0', is_load => '0', is_store => '0',
    mem_size => 0, load_sign => '0', trap => '0',
    cause => (others => '0'), tval => (others => '0'));
  signal d_r, x_r, m_r, w_r : stage_t := STAGE_EMPTY;

  -- CSR / privilege state
  signal mode_s : std_logic := '1';
  signal sstatus_r, sie_r, stvec_r, sscratch_r : u64 := (others => '0');
  signal sepc_r, scause_r, stval_r, stimecmp_r : u64 := (others => '0');
  signal cycle_r, instret_r : u64 := (others => '0');

  -- serial mul/div unit (in X, stalls pipeline)
  signal slow_busy : std_logic := '0';
  signal slow_cnt : natural range 0 to 64 := 0;
  signal slow_funct : natural range 0 to 63 := 0;
  signal slow_a, slow_b, slow_acc, slow_rem : u64 := (others => '0');
  signal slow_neg_q, slow_neg_r : std_logic := '0';
  signal slow_acc128 : unsigned(127 downto 0) := (others => '0');
  signal slow_divzero : std_logic := '0';
  signal slow_orig_a : u64 := (others => '0');

  function op_of(i : std_logic_vector(31 downto 0)) return integer is
  begin return to_integer(unsigned(i(31 downto 25))); end function;
  function sext32(v : unsigned(31 downto 0)) return u64 is
  begin return unsigned(resize(signed(v), 64)); end function;
  function is_unary(f : integer) return boolean is
  begin return f=20 or f=21 or f=22 or f=27 or f=38 or f=39 or f=40;
  end function;
  function mem_size_of(op : integer) return natural is
  begin
    case op is
      when 16#18#|16#1C#|16#20# => return 1;
      when 16#19#|16#1D#|16#21# => return 2;
      when 16#1A#|16#1E#|16#22# => return 4;
      when others => return 8;
    end case;
  end function;

  function alu_simple(funct : integer; a : u64; b : u64) return u64 is
    variable sa : signed(63 downto 0) := signed(a);
    variable sb : signed(63 downto 0) := signed(b);
    variable sh : integer := to_integer(b(5 downto 0));
    variable sh32 : integer := to_integer(b(4 downto 0));
    variable r : u64 := (others => '0');
    variable cnt : integer;
    variable a32 : unsigned(31 downto 0) := a(31 downto 0);
    variable sa32 : signed(31 downto 0) := signed(a(31 downto 0));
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
      when 8 => if sa < sb then r := to_unsigned(1,64); end if;
      when 9 => if a < b then r := to_unsigned(1,64); end if;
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
          r(63-i*8 downto 56-i*8) := a(i*8+7 downto i*8);
        end loop;
      when 28 => r := sext32(a32 + b(31 downto 0));
      when 29 => r := sext32(a32 - b(31 downto 0));
      when 30 => r := sext32(shift_left(a32, sh32));
      when 31 => r := sext32(shift_right(a32, sh32));
      when 32 => r := sext32(unsigned(shift_right(sa32, sh32)));
      when 38 => r := unsigned(resize(signed(a(7 downto 0)), 64));
      when 39 => r := unsigned(resize(signed(a(15 downto 0)), 64));
      when 40 => r := sext32(a32);
      when others => r := (others => '0');
    end case;
    return r;
  end function;

  -- X-stage combinational execute
  signal x_fwd1, x_fwd2, x_fwd3 : u64;
  signal x_result : u64;
  signal x_trap : std_logic;
  signal x_cause, x_tval : u64;
  signal x_redirect : std_logic;
  signal x_target : u64;
  signal x_slow : std_logic;      -- needs serial unit
  signal x_serial : std_logic;    -- SYSTEM/CSR: flush behind
  signal stall : std_logic;       -- hold F/D/X
  signal m_stall : std_logic;     -- memory wait: hold all
begin
  imem_addr <= std_logic_vector(pc_r);
  dbg_pc <= std_logic_vector(w_r.pc);
  dbg_halted <= halted_r;
  dbg_cause <= std_logic_vector(cause_r);
  dbg_reg_data <= std_logic_vector(regs(to_integer(unsigned(dbg_reg_addr))))
    when dbg_reg_addr /= "00000" else (others => '0');

  -- M stage memory drive
  dmem_addr <= std_logic_vector(m_r.result);
  dmem_wdata <= std_logic_vector(m_r.val2);
  dmem_we <= m_r.valid and m_r.is_store and not m_r.trap and not halted_r;
  dmem_re <= m_r.valid and m_r.is_load and not m_r.trap and not halted_r;
  dmem_size <= std_logic_vector(to_unsigned(m_r.mem_size, 4));
  m_stall <= (m_r.valid and (m_r.is_load or m_r.is_store)
              and not m_r.trap and not mem_ready_i);

  -- forwarding into X from M then W (M youngest)
  fwd : process(all)
    impure function fwdv(rs : natural; v : u64) return u64 is
    begin
      if rs = 0 then return (others => '0');
      elsif m_r.valid='1' and m_r.write_rd='1' and m_r.rd = rs
            and m_r.is_load='0' and m_r.trap='0' then
        return m_r.result;
      elsif w_r.valid='1' and w_r.write_rd='1' and w_r.rd = rs
            and w_r.trap='0' then
        return w_r.result;
      else return v; end if;
    end function;
  begin
    x_fwd1 <= fwdv(x_r.rs1, x_r.val1);
    x_fwd2 <= fwdv(x_r.rs2, x_r.val2);
    x_fwd3 <= fwdv(x_r.rs3, x_r.val3);
  end process;

  -- load-use / serial / slow stalls: hold F/D, bubble into X is
  -- handled by keeping x_r and not advancing d_r.
  stall <= '1' when halted_r='1' or m_stall='1' or slow_busy='1'
    or (x_r.valid='1' and x_slow='1' and x_r.trap='0')
    or (d_r.valid='1' and x_r.valid='1' and x_r.is_load='1'
        and x_r.write_rd='1' and x_r.rd /= 0
        and (d_r.rs1 = x_r.rd or d_r.rs2 = x_r.rd or d_r.rs3 = x_r.rd))
    else '0';

  exec : process(all)
    variable instr : std_logic_vector(31 downto 0);
    variable op : integer;
    variable funct : integer;
    variable imm15 : integer;
    variable imm15u : u64;
    variable imm20 : unsigned(19 downto 0);
    variable b_imm : integer;
    variable opa : u64;
    variable opb : u64;
    variable addr : u64;
    variable size : natural;
    variable taken : boolean;
    variable csr_num : integer;
    variable csr_old : u64;
    variable csr_known, csr_ro, csr_sup : boolean;
  begin
    instr := x_r.instr;
    op := op_of(instr);
    funct := to_integer(unsigned(instr(9 downto 0)));
    imm15 := to_integer(signed(instr(14 downto 0)));
    imm15u := unsigned(resize(signed(instr(14 downto 0)), 64));
    imm20 := unsigned(instr(19 downto 0));
    b_imm := to_integer(signed(
      std_logic_vector'(instr(24 downto 20) & instr(9 downto 0))));
    opa := x_fwd1;
    opb := x_fwd2;
    csr_num := to_integer(unsigned(instr(14 downto 0)));
    x_result <= (others => '0');
    x_trap <= x_r.trap; x_cause <= x_r.cause; x_tval <= x_r.tval;
    x_redirect <= '0'; x_target <= (others => '0');
    x_slow <= '0'; x_serial <= '0';
    if x_r.valid = '1' and x_r.trap = '0' then
      if instr = x"00000000" then
        x_trap <= '1'; x_cause <= to_unsigned(2,64);
        x_tval <= resize(unsigned(instr),64);
      elsif op = 16#00# then
        if funct > 40 or (is_unary(funct)
           and instr(14 downto 10) /= "00000") then
          x_trap <= '1'; x_cause <= to_unsigned(2,64);
          x_tval <= resize(unsigned(instr),64);
        elsif (funct >= 10 and funct <= 17)
           or (funct >= 33 and funct <= 37) then
          x_slow <= '1';
        else
          x_result <= alu_simple(funct, opa, opb);
        end if;
      elsif op >= 16#01# and op <= 16#06# then
        case op is
          when 16#01# => x_result <= opa + imm15u;
          when 16#02# => x_result <= opa and imm15u;
          when 16#03# => x_result <= opa or imm15u;
          when 16#04# => x_result <= opa xor imm15u;
          when 16#05# =>
            if signed(opa) < imm15 then x_result <= to_unsigned(1,64);
            else x_result <= (others=>'0'); end if;
          when others =>
            if opa < imm15u then x_result <= to_unsigned(1,64);
            else x_result <= (others=>'0'); end if;
        end case;
      elsif op = 16#0D# then
        x_result <= sext32(opa(31 downto 0)
                           + unsigned(to_signed(imm15,32)));
      elsif (op >= 16#07# and op <= 16#09#)
         or (op >= 16#0E# and op <= 16#10#) then
        if instr(14 downto 6) /= "000000000" then
          x_trap <= '1'; x_cause <= to_unsigned(2,64);
          x_tval <= resize(unsigned(instr),64);
        else
          case op is
            when 16#07# => x_result <= shift_left(opa,
              to_integer(unsigned(instr(5 downto 0))));
            when 16#08# => x_result <= shift_right(opa,
              to_integer(unsigned(instr(5 downto 0))));
            when 16#09# => x_result <= unsigned(shift_right(signed(opa),
              to_integer(unsigned(instr(5 downto 0)))));
            when 16#0E# => x_result <= sext32(shift_left(opa(31 downto 0),
              to_integer(unsigned(instr(4 downto 0)))));
            when 16#0F# => x_result <= sext32(shift_right(opa(31 downto 0),
              to_integer(unsigned(instr(4 downto 0)))));
            when others => x_result <= sext32(unsigned(shift_right(
              signed(opa(31 downto 0)),
              to_integer(unsigned(instr(4 downto 0))))));
          end case;
        end if;
      elsif op = 16#0A# then x_result <= sext32(imm20 & x"000");
      elsif op = 16#0B# then x_result <= x_r.pc + sext32(imm20 & x"000");
      elsif op = 16#0C# then
        x_result <= unsigned(resize(signed(imm20),64));
      elsif op = 16#11# then
        case to_integer(unsigned(instr(4 downto 0))) is
          when 0 =>
            if x_fwd3(0)='1' then x_result <= opa + opb + 1;
            else x_result <= opa + opb; end if;
          when 1 =>
            if x_fwd3(0)='1' then x_result <= opa - opb - 1;
            else x_result <= opa - opb; end if;
          when 2 => x_slow <= '1';  -- mul-add via serial unit
          when others =>
            x_trap <= '1'; x_cause <= to_unsigned(2,64);
            x_tval <= resize(unsigned(instr),64);
        end case;
      elsif op >= 16#18# and op <= 16#1E# then  -- loads
        size := mem_size_of(op);
        addr := opa + imm15u;
        x_result <= addr;
        if (size=2 and addr(0)='1') or (size=4 and addr(1 downto 0)/="00")
           or (size=8 and addr(2 downto 0)/="000") then
          x_trap <= '1'; x_cause <= to_unsigned(4,64); x_tval <= addr;
        elsif addr + to_unsigned(size,64) > to_unsigned(RAM_SIZE_BYTES,64)
           and addr(31 downto 28) /= x"1" then  -- MMIO window 0x1xxxxxxx
          x_trap <= '1'; x_cause <= to_unsigned(5,64); x_tval <= addr;
        end if;
      elsif op = 16#1F# then null;  -- PREFETCH nop
      elsif op >= 16#20# and op <= 16#23# then  -- stores (data in rd field)
        size := mem_size_of(op);
        addr := opa + imm15u;
        x_result <= addr;
        if (size=2 and addr(0)='1') or (size=4 and addr(1 downto 0)/="00")
           or (size=8 and addr(2 downto 0)/="000") then
          x_trap <= '1'; x_cause <= to_unsigned(6,64); x_tval <= addr;
        elsif addr + to_unsigned(size,64) > to_unsigned(RAM_SIZE_BYTES,64)
           and addr(31 downto 28) /= x"1" then
          x_trap <= '1'; x_cause <= to_unsigned(7,64); x_tval <= addr;
        end if;
      elsif op >= 16#28# and op <= 16#2D# then  -- branches
        case op is
          when 16#28# => taken := opa = opb;
          when 16#29# => taken := opa /= opb;
          when 16#2A# => taken := signed(opa) < signed(opb);
          when 16#2B# => taken := signed(opa) >= signed(opb);
          when 16#2C# => taken := opa < opb;
          when others => taken := opa >= opb;
        end case;
        if taken then
          x_redirect <= '1';
          x_target <= x_r.pc + unsigned(shift_left(to_signed(b_imm,64),2));
        end if;
      elsif op = 16#2E# then  -- JAL
        x_result <= x_r.pc + 4;
        x_redirect <= '1';
        x_target <= x_r.pc + unsigned(shift_left(resize(signed(imm20),64),2));
      elsif op = 16#2F# then  -- JALR
        x_result <= x_r.pc + 4;
        x_redirect <= '1';
        x_target <= opa + imm15u;
      elsif op = 16#40# then  -- SYSTEM
        x_serial <= '1';
        if instr(24 downto 15) /= "0000000000" then
          x_trap <= '1'; x_cause <= to_unsigned(2,64);
          x_tval <= resize(unsigned(instr),64);
        else
          case csr_num is
            when 0 =>  -- ECALL
              x_trap <= '1'; x_tval <= (others=>'0');
              if mode_s='1' then x_cause <= to_unsigned(9,64);
              else x_cause <= to_unsigned(8,64); end if;
            when 1 =>  -- EBREAK
              x_trap <= '1'; x_cause <= to_unsigned(3,64);
              x_tval <= (others=>'0');
            when 2 => null;  -- WFI nop (irq checked at fetch boundary)
            when 3 =>  -- ERET
              if mode_s='0' then
                x_trap <= '1'; x_cause <= to_unsigned(2,64);
                x_tval <= resize(unsigned(instr),64);
              else
                x_redirect <= '1'; x_target <= sepc_r;
              end if;
            when 4|5|6 => null;  -- FENCE/FENCE.I/SFENCE.VMA nop
            when others =>
              x_trap <= '1'; x_cause <= to_unsigned(2,64);
              x_tval <= resize(unsigned(instr),64);
          end case;
        end if;
      elsif op >= 16#41# and op <= 16#46# then  -- CSR
        x_serial <= '1';
        csr_old := (others=>'0'); csr_known := true;
        csr_ro := false; csr_sup := true;
        case csr_num is
          when 16#003# => csr_sup := false;  -- fcsr reads 0
          when 16#100# => csr_old := sstatus_r;
          when 16#104# => csr_old := sie_r;
          when 16#105# => csr_old := stvec_r;
          when 16#140# => csr_old := sscratch_r;
          when 16#141# => csr_old := sepc_r;
          when 16#142# => csr_old := scause_r;
          when 16#143# => csr_old := stval_r;
          when 16#144# =>
            csr_old(1) := irq_software; csr_old(5) := irq_timer;
            csr_old(9) := irq_external;
          when 16#14D# => csr_old := stimecmp_r;
          when 16#180# => csr_old := (others=>'0');  -- ptbr: no paging
          when 16#3A0# to 16#3B7# => csr_old := (others=>'0'); -- PMP none
          when 16#C00# => csr_old := cycle_r; csr_ro := true; csr_sup := false;
          when 16#C01# => csr_old := cycle_r; csr_ro := true; csr_sup := false;
          when 16#C02# => csr_old := instret_r; csr_ro := true; csr_sup := false;
          when 16#C03# to 16#C0A# => csr_ro := true; csr_sup := false;
          when 16#F14# => csr_old := to_unsigned(HART_ID,64);
                          csr_ro := true; csr_sup := false;
          when 16#F15# => csr_old := to_unsigned(16#0017#,64);
                          csr_ro := true; csr_sup := false;
          when others => csr_known := false;
        end case;
        x_result <= csr_old;
        if not csr_known or (csr_sup and mode_s='0')
           or (csr_ro and not ((op=16#42# or op=16#43# or op=16#45#
                 or op=16#46#) and instr(19 downto 15)="00000")) then
          x_trap <= '1'; x_cause <= to_unsigned(2,64);
          x_tval <= resize(unsigned(instr),64);
        end if;
      elsif op = 16#47# then null;  -- CACHE nop (no caches)
      else  -- FP/vector/atomics/reserved: illegal in slim config
        x_trap <= '1'; x_cause <= to_unsigned(2,64);
        x_tval <= resize(unsigned(instr),64);
      end if;
    end if;
  end process;

  main : process(clk)
    variable d_next, x_next, m_next, w_next : stage_t;
    variable instr : std_logic_vector(31 downto 0);
    variable op : integer;
    variable load_val : u64;
    variable raw : u64;
    variable csr_src, csr_new : u64;
    variable irq_pending : std_logic;
    variable irq_cause : u64;
    -- slow unit working vars
    variable acc, remv, av, bv : u64;
    variable acc128v : unsigned(127 downto 0);
  begin
    if rising_edge(clk) then
      trace_valid <= '0';
      if rst = '1' then
        pc_r <= to_unsigned(RESET_PC,64);
        d_r <= STAGE_EMPTY; x_r <= STAGE_EMPTY;
        m_r <= STAGE_EMPTY; w_r <= STAGE_EMPTY;
        halted_r <= '0'; halt_pending_r <= '0'; cause_r <= (others=>'0');
        mode_s <= '1'; slow_busy <= '0';
        sstatus_r <= (others=>'0'); sie_r <= (others=>'0');
        stvec_r <= (others=>'0'); sepc_r <= (others=>'0');
        scause_r <= (others=>'0'); stval_r <= (others=>'0');
        cycle_r <= (others=>'0'); instret_r <= (others=>'0');
        regs <= (others => (others=>'0'));
      elsif halted_r = '0' then
        cycle_r <= cycle_r + 1;

        -- W: commit
        if w_r.valid='1' then
          instret_r <= instret_r + 1;
          trace_valid <= '1';
          trace_pc <= std_logic_vector(w_r.pc);
          if w_r.write_rd='1' and w_r.trap='0' then
            trace_rd <= std_logic_vector(to_unsigned(w_r.rd,8));
            trace_val <= std_logic_vector(w_r.result);
            if w_r.rd /= 0 then regs(w_r.rd) <= w_r.result; end if;
          else
            trace_rd <= x"FF"; trace_val <= (others=>'0');
          end if;
        end if;

        if m_stall = '0' then
          -- M -> W (load data capture + extend)
          w_next := m_r;
          if m_r.valid='1' and m_r.is_load='1' and m_r.trap='0' then
            raw := unsigned(dmem_rdata);
            case m_r.mem_size is
              when 1 =>
                if m_r.load_sign='1' then
                  load_val := unsigned(resize(signed(raw(7 downto 0)),64));
                else load_val := resize(raw(7 downto 0),64); end if;
              when 2 =>
                if m_r.load_sign='1' then
                  load_val := unsigned(resize(signed(raw(15 downto 0)),64));
                else load_val := resize(raw(15 downto 0),64); end if;
              when 4 =>
                if m_r.load_sign='1' then
                  load_val := sext32(raw(31 downto 0));
                else load_val := resize(raw(31 downto 0),64); end if;
              when others => load_val := raw;
            end case;
            w_next.result := load_val;
          end if;
          w_r <= w_next;

          -- X -> M, unless slow unit running/starting
          if halt_pending_r='1' then
            m_r <= STAGE_EMPTY; x_r <= STAGE_EMPTY; d_r <= STAGE_EMPTY;
            if m_r.valid='0' then halted_r <= '1'; end if;
          elsif slow_busy='1' then
            -- iterate serial mul/div
            acc := slow_acc; remv := slow_rem; av := slow_a; bv := slow_b;
            if (slow_funct >= 14 and slow_funct <= 17)
               or (slow_funct >= 34 and slow_funct <= 37) then
              -- restoring division, one bit/cycle
              remv := shift_left(remv,1);
              remv(0) := av(63);
              av := shift_left(av,1);
              if remv >= bv then
                remv := remv - bv; av(0) := '1';
              end if;
              slow_rem <= remv; slow_a <= av;
            else
              -- shift-add multiply into 128-bit accumulator
              acc128v := slow_acc128;
              if bv(0)='1' then
                acc128v := acc128v
                  + shift_left(resize(av,128), slow_cnt);
              end if;
              slow_acc128 <= acc128v;
              bv := shift_right(bv,1);
              slow_b <= bv;
              acc := acc128v(127 downto 64);
              remv := acc128v(63 downto 0);
            end if;
            if slow_cnt = 63 then
              slow_busy <= '0';
              m_next := x_r;
              m_next.trap := '0';
              case slow_funct is
                when 10 => m_next.result := remv;               -- MUL
                when 11|12 =>                                   -- MULH/MULHSU
                  if slow_neg_q='1' then
                    if remv = 0 then m_next.result := (0 - acc);
                    else m_next.result := (0 - acc) - 1; end if;
                  else m_next.result := acc; end if;
                when 13 => m_next.result := acc;                -- MULHU
                when 33 => m_next.result := sext32(remv(31 downto 0));
                when 2 => m_next.result := remv + x_fwd3;       -- R3 mul-add
                when 14|34 =>                                   -- DIV/DIVW
                  if slow_neg_q='1' then m_next.result := (0 - av);
                  else m_next.result := av; end if;
                  if slow_funct=34 then
                    m_next.result := sext32(m_next.result(31 downto 0));
                  end if;
                when others =>                                  -- REM/REMW
                  if slow_neg_r='1' then m_next.result := (0 - remv);
                  else m_next.result := remv; end if;
                  if slow_funct=37 then
                    m_next.result := sext32(m_next.result(31 downto 0));
                  end if;
              end case;
              if slow_divzero='1' then
                if slow_funct=14 or slow_funct=15 or slow_funct=34
                   or slow_funct=35 then
                  m_next.result := (others=>'1');  -- DIV/DIVU by 0 = -1
                elsif slow_funct=36 or slow_funct=37 then
                  m_next.result := sext32(slow_orig_a(31 downto 0));
                else
                  m_next.result := slow_orig_a;    -- REM by 0 = dividend
                end if;
              end if;
              m_r <= m_next;
              x_r <= STAGE_EMPTY;
            else
              slow_cnt <= slow_cnt + 1;
              m_r <= STAGE_EMPTY;
            end if;
          elsif x_r.valid='1' and x_slow='1' and x_r.trap='0' then
            -- start serial unit; x_r held, bubble to M
            m_r <= STAGE_EMPTY;
            slow_busy <= '1'; slow_cnt <= 0;
            slow_acc <= (others=>'0'); slow_rem <= (others=>'0');
            slow_acc128 <= (others=>'0');
            slow_orig_a <= x_fwd1;
            if x_fwd2 = 0 then slow_divzero <= '1';
            else slow_divzero <= '0'; end if;
            slow_neg_q <= '0'; slow_neg_r <= '0';
            if op_of(x_r.instr) = 16#11# then
              slow_funct <= 2;
              slow_a <= x_fwd1; slow_b <= x_fwd2;
            else
              slow_funct <= to_integer(unsigned(x_r.instr(9 downto 0)));
              case to_integer(unsigned(x_r.instr(9 downto 0))) is
                when 11 =>  -- MULH signed x signed: sign-correct after
                  slow_a <= x_fwd1; slow_b <= x_fwd2;
                  -- correction folded: use unsigned product, adjust
                  -- in result mux is complex; instead negate inputs
                  if x_fwd1(63)='1' and x_fwd2(63)='1' then
                    slow_a <= (0 - x_fwd1); slow_b <= (0 - x_fwd2);
                  elsif x_fwd1(63)='1' then
                    slow_a <= (0 - x_fwd1);
                    slow_neg_q <= '1';  -- negate 128-bit result: flag
                  elsif x_fwd2(63)='1' then
                    slow_b <= (0 - x_fwd2);
                    slow_neg_q <= '1';
                  end if;
                when 12 =>  -- MULHSU
                  slow_b <= x_fwd2;
                  if x_fwd1(63)='1' then
                    slow_a <= (0 - x_fwd1); slow_neg_q <= '1';
                  else slow_a <= x_fwd1; end if;
                when 14|16 =>  -- DIV/REM signed
                  if x_fwd1(63)='1' then
                    slow_a <= (0 - x_fwd1); slow_neg_r <= '1';
                  else slow_a <= x_fwd1; end if;
                  if x_fwd2(63)='1' then
                    slow_b <= (0 - x_fwd2);
                  else slow_b <= x_fwd2; end if;
                  if (x_fwd1(63) xor x_fwd2(63))='1' then
                    slow_neg_q <= '1';
                  end if;
                when 34|36 =>  -- DIVW/REMW: 32-bit operands sign-extended
                  if x_fwd1(31)='1' then
                    slow_a <= unsigned(resize(
                      signed(0 - x_fwd1(31 downto 0)),64));
                    slow_neg_r <= '1';
                  else slow_a <= resize(x_fwd1(31 downto 0),64); end if;
                  if x_fwd2(31)='1' then
                    slow_b <= unsigned(resize(
                      signed(0 - x_fwd2(31 downto 0)),64));
                  else slow_b <= resize(x_fwd2(31 downto 0),64); end if;
                  if (x_fwd1(31) xor x_fwd2(31))='1' then
                    slow_neg_q <= '1';
                  end if;
                when 33 =>  -- MULW
                  slow_a <= resize(x_fwd1(31 downto 0),64);
                  slow_b <= resize(x_fwd2(31 downto 0),64);
                when others =>
                  slow_a <= x_fwd1; slow_b <= x_fwd2;
              end case;
            end if;
          else
            m_next := x_r;
            m_next.result := x_result;
            m_next.val2 := x_fwd2;
            -- store data comes from rd field: captured as val2 in D
            if x_r.is_store='1' then m_next.val2 := x_fwd3; end if;
            m_next.trap := x_trap; m_next.cause := x_cause;
            m_next.tval := x_tval;
            if x_trap='1' then m_next.write_rd := '0'; end if;
            m_r <= m_next;

            -- trap / redirect handling at X: flush D, redirect F
            if x_r.valid='1' and x_trap='1' then
              if stvec_r = 0 then
                -- halt after M/W drain (precise): stop fetch now
                halt_pending_r <= '1'; cause_r <= x_cause;
                d_r <= STAGE_EMPTY; x_r <= STAGE_EMPTY;
              else
                sepc_r <= x_r.pc; scause_r <= x_cause;
                stval_r <= x_tval;
                sstatus_r(1) <= sstatus_r(0);  -- SPIE <- SIE
                sstatus_r(0) <= '0';
                sstatus_r(2) <= not mode_s;    -- SPP: 1=U
                mode_s <= '1';
                pc_r <= stvec_r;
                d_r <= STAGE_EMPTY; x_r <= STAGE_EMPTY;
              end if;
            elsif x_r.valid='1' and x_redirect='1' then
              -- ERET side effects
              if op_of(x_r.instr) = 16#40# then
                mode_s <= not sstatus_r(2);
                sstatus_r(0) <= sstatus_r(1);
                sstatus_r(1) <= '1';
              end if;
              pc_r <= x_target;
              d_r <= STAGE_EMPTY; x_r <= STAGE_EMPTY;
            elsif stall='1' then
              -- load-use: bubble into X, hold D and F
              x_r <= STAGE_EMPTY;
            else
              -- CSR write side effect (serial: D held behind, see below)
              if x_r.valid='1' and op_of(x_r.instr) >= 16#41#
                 and op_of(x_r.instr) <= 16#46# then
                if op_of(x_r.instr) >= 16#44# then
                  csr_src := resize(unsigned(x_r.instr(19 downto 15)),64);
                else
                  csr_src := x_fwd1;
                end if;
                if not ((op_of(x_r.instr)=16#42# or op_of(x_r.instr)=16#43#
                      or op_of(x_r.instr)=16#45# or op_of(x_r.instr)=16#46#)
                     and x_r.instr(19 downto 15)="00000") then
                  case op_of(x_r.instr) is
                    when 16#41#|16#44# => csr_new := csr_src;
                    when 16#42#|16#45# => csr_new := x_result or csr_src;
                    when others => csr_new := x_result and not csr_src;
                  end case;
                  case to_integer(unsigned(x_r.instr(14 downto 0))) is
                    when 16#100# => sstatus_r <= csr_new;
                    when 16#104# => sie_r <= csr_new;
                    when 16#105# => stvec_r <= csr_new;
                    when 16#140# => sscratch_r <= csr_new;
                    when 16#141# => sepc_r <= csr_new;
                    when 16#142# => scause_r <= csr_new;
                    when 16#143# => stval_r <= csr_new;
                    when 16#14D# => stimecmp_r <= csr_new;
                    when others => null;
                  end case;
                end if;
              end if;

              -- D -> X
              x_next := d_r;
              x_r <= x_next;

              -- F -> D, with interrupt injection at boundary
              irq_pending := '0'; irq_cause := (others=>'0');
              if sstatus_r(0)='1' or mode_s='0' then
                if irq_external='1' and sie_r(9)='1' then
                  irq_pending := '1';
                  irq_cause := x"8000000000000009";
                elsif irq_timer='1' and sie_r(5)='1' then
                  irq_pending := '1';
                  irq_cause := x"8000000000000005";
                elsif irq_software='1' and sie_r(1)='1' then
                  irq_pending := '1';
                  irq_cause := x"8000000000000001";
                end if;
              end if;
              -- serial op in D: hold fetch behind it (flush semantics
              -- by simply not fetching younger until it leaves X)
              if d_r.valid='1' and (op_of(d_r.instr) >= 16#40#
                 and op_of(d_r.instr) <= 16#47#) then
                d_r <= STAGE_EMPTY;
                -- pc_r holds: refetch younger after serial completes
                -- (pc_r already points past d_r; step back)
                pc_r <= d_r.pc + 4;
              elsif irq_pending='1' and stvec_r /= 0 then
                sepc_r <= pc_r; scause_r <= irq_cause;
                stval_r <= (others=>'0');
                sstatus_r(1) <= sstatus_r(0);
                sstatus_r(0) <= '0';
                sstatus_r(2) <= not mode_s;
                mode_s <= '1';
                pc_r <= stvec_r;
                d_r <= STAGE_EMPTY;
              else
                instr := imem_data;
                op := op_of(instr);
                d_next := STAGE_EMPTY;
                d_next.valid := '1';
                d_next.pc := pc_r;
                d_next.instr := instr;
                d_next.rd := to_integer(unsigned(instr(24 downto 20)));
                d_next.rs1 := to_integer(unsigned(instr(19 downto 15)));
                d_next.rs2 := to_integer(unsigned(instr(14 downto 10)));
                d_next.rs3 := to_integer(unsigned(instr(9 downto 5)));
                -- store data register is rd field: route via rs3/val3
                if op >= 16#20# and op <= 16#23# then
                  d_next.rs3 := d_next.rd;
                end if;
                if d_next.rs1 = 0 then d_next.val1 := (others=>'0');
                else d_next.val1 := regs(d_next.rs1); end if;
                if d_next.rs2 = 0 then d_next.val2 := (others=>'0');
                else d_next.val2 := regs(d_next.rs2); end if;
                if d_next.rs3 = 0 then d_next.val3 := (others=>'0');
                else d_next.val3 := regs(d_next.rs3); end if;
                -- capture bypass W, then M, then X (youngest wins);
                -- producer may commit before consumer reaches X.
                -- Load/slow in X excluded: stall + forward covers.
                if w_r.valid='1' and w_r.write_rd='1' and w_r.trap='0'
                   and w_r.rd /= 0 then
                  if d_next.rs1 = w_r.rd then d_next.val1 := w_r.result; end if;
                  if d_next.rs2 = w_r.rd then d_next.val2 := w_r.result; end if;
                  if d_next.rs3 = w_r.rd then d_next.val3 := w_r.result; end if;
                end if;
                if m_r.valid='1' and m_r.write_rd='1' and m_r.trap='0'
                   and m_r.is_load='0' and m_r.rd /= 0 then
                  if d_next.rs1 = m_r.rd then d_next.val1 := m_r.result; end if;
                  if d_next.rs2 = m_r.rd then d_next.val2 := m_r.result; end if;
                  if d_next.rs3 = m_r.rd then d_next.val3 := m_r.result; end if;
                end if;
                if x_r.valid='1' and x_r.write_rd='1' and x_trap='0'
                   and x_r.is_load='0' and x_slow='0' and x_r.rd /= 0 then
                  if d_next.rs1 = x_r.rd then d_next.val1 := x_result; end if;
                  if d_next.rs2 = x_r.rd then d_next.val2 := x_result; end if;
                  if d_next.rs3 = x_r.rd then d_next.val3 := x_result; end if;
                end if;
                d_next.is_load := '1' when (op >= 16#18# and op <= 16#1E#)
                                  else '0';
                d_next.is_store := '1' when (op >= 16#20# and op <= 16#23#)
                                   else '0';
                d_next.mem_size := mem_size_of(op);
                d_next.load_sign := '1' when (op=16#18# or op=16#19#
                                    or op=16#1A# or op=16#1B#) else '0';
                d_next.write_rd := '1' when
                  (op <= 16#11#) or (op >= 16#18# and op <= 16#1E#)
                  or op=16#2E# or op=16#2F#
                  or (op >= 16#41# and op <= 16#46#) else '0';
                if pc_r(1 downto 0) /= "00" then
                  d_next.trap := '1';
                  d_next.cause := to_unsigned(0,64);
                  d_next.tval := pc_r;
                  d_next.write_rd := '0';
                end if;
                d_r <= d_next;
                pc_r <= pc_r + 4;
              end if;
            end if;
          end if;
        end if;
      end if;
    end if;
  end process;
end architecture;
