-- f64 Stage 3 core: single-core out-of-order speculative processor
-- (rename, ROB, issue queues, LSQ, branch prediction, precise
-- in-order commit), integer ISA, split I/D caches.  Simulation-grade
-- RTL in the same spirit as Stages 1-2: one clocked process holds the
-- microarchitectural state in variables and steps the machine phase
-- by phase each cycle (commit -> issue/execute -> dispatch -> fetch,
-- with wakeup broadcast at execute).  Synthesisable-core refactor
-- slice 1 (19 Dec 2026, DECISIONS #33): the simulation-only commit
-- trace file write is gone -- commits/markers leave on registered
-- trace ports and the testbench writes the trace file, byte-identical
-- format, so the golden trace-diff gate is unchanged.  No textio or
-- other simulation constructs remain in this file.  Still honest:
-- multiply/divide/FP are combinational in execute and the structures
-- are variable arrays (registers + muxes, not inferred BRAM), so
-- resource/Fmax -- measured in rtl/SYNTHESIS.md -- is not
-- yet board-ready; timing closure has not been attempted.
-- Dynamic slice reads are written as shift+resize throughout:
-- GHDL 4.1 --synth crashes (CONSTRAINT_ERROR) on
-- v((off+i)*8+7 downto (off+i)*8) reads; the three dynamic
-- slice writes got the same shift/mask treatment 24 Dec 2026
-- (Gowin OOM slice, docs/GOWIN-OOM.md).
--
-- Microarchitecture (see rtl/README.md for the full description):
--   * Fetch 2/cycle into an 8-entry fetch queue, predicted by a
--     64-entry BTB + 512-entry gshare (9-bit global history).
--     JAL targets are computed at fetch; JALR uses the BTB.
--   * Rename is ROB-as-rename: a 32-entry RAT maps each architectural
--     register to the ROB tag of its youngest uncommitted writer (or
--     to the architectural register file).  Values live in ROB
--     entries; the architectural file is written only at commit.
--     WAW/WAR false dependences are eliminated; RAW waits on the tag.
--   * 96-entry ROB, in-order commit up to 2/cycle, precise traps and
--     interrupts at the commit head, exact instret.
--   * Performance counters (DECISIONS #38): read-only U-readable
--     CSRs 0xC03-0xC0A beside cycle/time/instret -- dispatch stall
--     cycles by first blocking structure (ROB/IQ/LSQ full), I/D
--     cache miss events, mispredict events, fetch-bubble cycles
--     (fetch produced nothing while the queue had room and fetch
--     was not stopped: miss/walk), slow-unit busy cycles.  64-bit,
--     wrap silently, reset to zero, not frozen by CFREEZE (only
--     cycle/time freeze, #9).  Microarchitectural: the golden
--     model reads them as zero and no trace-diff program may
--     observe them.
--   * 32-entry unified issue queue, wakeup on result broadcast (tag
--     match), oldest-ready select, 2-wide issue: lane A is the full
--     datapath (ALU/load/store/branch/jump), lane B a simple-ALU lane.
--     No Stage-2 pairing restrictions remain.
--   * 32-entry LSQ (separate from the ROB).  Loads execute out of
--     order once every older store's address is known, merging
--     store-to-load forwarded bytes over the D-cache data; stores
--     write the cache/memory only at commit.  MMIO loads/stores are
--     serialised at commit (no speculative UART side effects).
--     CACHE/FENCE.I/CSR/SYSTEM and LR/SC/AMO atomics are
--     serialising: dispatch and fetch stop behind them and they
--     execute at the commit head (DECISIONS #21; for atomics that
--     is a full barrier, stronger than aq/rl/seq-cst, and makes
--     reservation state purely architectural).
--   * Caches unchanged from Stage 1.5: split 8 KiB I/D, 128 sets x
--     2 ways x 32-byte lines, LRU, D write-back/write-allocate.
--     Miss handling is still blocking for the memory port (no
--     miss-under-miss), but ALU/branch issue, dispatch and commit of
--     non-memory instructions continue during a fill.
--
-- Commit trace ports: up to 2 commits/cycle on trace_valid(0/1)
-- slots (pc, signed rd -- -1 = no write, 32+vd / 64+kd as before,
-- 128-bit value, trace_wide = FP/vector 128-bit form), plus
-- trace_mispredict / trace_rob_full marker pulses, all registered.
-- The testbench renders them to f64_commit_trace.txt in the exact
-- old format ("C <pc> <rd> <value>", "# rob_full", "# mispredict
-- pc=..."); the harness diffs that against the golden model.
--
-- Stage 4a added scalar IEEE FP; Stage 4b (18 Dec 2026) adds
-- 128-bit SIMD (VLD/VST masked, lane arithmetic, VDOT.S8/U8S8,
-- VSHUFFLE, VFMA, mask registers k0-k7; DECISIONS #15): the ROB /
-- IQ / LSQ datapath widens to 128 bits, a third RAT renames the
-- mask file, and vector ops issue on the full lane like FP.
-- Stage 5 (18 Dec 2026) adds Sv39-style paging: ptbr mode/ASID/root,
-- 39-bit canonical VA, 3-level page tables (4 KiB/2 MiB/1 GiB),
-- split 16-entry I/D TLBs with a hardware walker reading PTEs
-- through the D-cache, SFENCE.VMA flush-all, U/SUM/MXR rules, A/D
-- fault-to-OS, PMP on the physical address (DECISIONS #16).
-- Atomics (19 Dec 2026, DECISIONS #21): LR/SC/AMO .W/.D with
-- aq/rl bits, 32-byte reservation granule, RAM-only (MMIO
-- access-faults), serialised at commit as above.
-- Honest scope: crypto traps illegal (later stage).
-- SoC map decoded in-core (DECISIONS #10/#17/#19/#24): RAM
-- [0, RAM_SIZE_BYTES) at 0 (architectural default 256 MiB DDR,
-- #24; the generic defaults to the legacy 256 KiB simulation
-- config so directed fault tests keep their addresses, and the
-- harness/BSP elaborations pass 268435456), UART 0x10000000,
-- timer 0x10001000, GPIO 0x10002000, PLIC 0x10003000, SD-over-SPI
-- 0x10005000 (512-byte buffer window at +0x200), PS/2 0x10006000,
-- DDR stub 0x10007000 (RO status/size/base), boot ROM 0x20000000
-- (moved #24; Stage 6f #26: real image, reset vector at its base,
-- loads read it, stores fault, fetch allowed); else
-- faults.  The peripherals themselves live in rtl/f64_soc.vhd
-- (UART queue in the testbench); the core only decodes which
-- addresses are loadable/storable MMIO so traps are precise and
-- side effects serialise at commit, as for the UART.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_core is
  generic (
    RAM_SIZE_BYTES : natural := 262144;  -- see header (#24)
    RESET_PC : natural := 536870912;  -- 0x20000000 boot ROM (#26);
                                -- TB passes 0 for RAM-loaded tests
    HART_ID : natural := 0;     -- quad top passes 0..3; hartid CSR
    COHERENT : boolean := false; -- C2 MESI fabric handshake (quad)
    -- OOO window sizes. Defaults are the architectural/simulation
    -- configuration; smaller values are a labelled FPGA fit trial
    -- (same ISA, less in-flight work, trace timing/counts move).
    ROB_ENTRIES : natural := 96;
    IQ_ENTRIES  : natural := 32;
    LSQ_ENTRIES : natural := 32;
    -- Predictor/TLB/fetch-queue sizes, same fit-trial contract
    -- (fit3, 24 Dec 2026): defaults are the simulation/golden
    -- configuration; smaller values keep the ISA and exact
    -- architectural semantics, with more predictor/TLB misses
    -- (and stale-TLB behaviour differing from the golden model
    -- only where >TLB_ENTRIES translations are live).  BTB must
    -- be a power of two (direct-mapped index/tag split).
    BTB_ENTRIES : natural := 64;
    TLB_ENTRIES : natural := 16;
    FQ_ENTRIES  : natural := 8;
    PHT_ENTRIES : natural := 512; -- gshare table, power of two
    -- Fit4 labelled reduced Tang configuration generics.  Defaults
    -- preserve the full simulation ISA/configuration exactly.
    CACHE_SETS  : natural := 128; -- per I/D cache, power of two
    -- Fit11: 1 = direct-mapped I/D caches (same ISA; more
    -- conflict misses, victim always way 0).  Default 2 = golden.
    CACHE_WAYS  : natural := 2;
    INCLUDE_FP_VEC : boolean := true; -- false: FP/vector illegal
    TRACE_ENABLE   : boolean := true; -- false: trace ports zero
    PERF_COUNTERS  : boolean := true; -- false: perf CSRs zero
    LANE_B_MUL     : boolean := true; -- false: mul lane A only
    FETCH_PER_CYCLE : natural := 2;   -- fit6: 1 = single fetch
    VALUE_WIDTH : natural := 128;     -- fit7: 64 integer-only
    -- Fit9 labelled bring-up gates (27 Dec 2026).  Defaults are
    -- the full simulation/golden configuration exactly.  False
    -- removes the block from synthesis (constant-folded):
    -- paging = identity translation, walker/TLB dead, satp
    -- writes have no translation effect; PMP = no PMP faults;
    -- atomics = LR/SC/AMO illegal; predictor = no BTB/gshare
    -- (branches/JALR resolve at execute, JAL still computed).
    INCLUDE_PAGING    : boolean := true;
    INCLUDE_PMP       : boolean := true;
    INCLUDE_ATOMICS   : boolean := true;
    INCLUDE_PREDICTOR : boolean := true;
    -- Fit9 serialisation: 1 removes the second inlined copy of
    -- the commit/dispatch phase bodies and lane-B execute.
    -- Same ISA/semantics, lower IPC.  Defaults 2 = golden.
    ISSUE_PER_CYCLE    : natural := 2;
    DISPATCH_PER_CYCLE : natural := 2;
    COMMIT_PER_CYCLE   : natural := 2;
    -- Fit10: true routes integer multiply to the iterative
    -- slow unit (64-cycle shift-add) and removes the
    -- combinational 64x64 multiplier from execute. Same ISA
    -- and results; mul latency grows. Default false = golden.
    SERIAL_MUL         : boolean := false;
    -- Fit10 HDMI: true makes 0x10020000..+76800 a store-only
    -- MMIO window (320x240 RGB332 framebuffer in tang top).
    -- Default false = golden decode exactly.
    INCLUDE_HDMI_FB    : boolean := false
  );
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
    -- needed no fill completes (fetch pushed / load executed / store
    -- committed); speculative accesses count, as in Stage 2.
    dbg_icache_hits   : out std_logic_vector(63 downto 0);
    dbg_icache_misses : out std_logic_vector(63 downto 0);
    dbg_dcache_hits   : out std_logic_vector(63 downto 0);
    dbg_dcache_misses : out std_logic_vector(63 downto 0);
    -- commit trace (registered; see header).  rd is signed 8-bit:
    -- -1 no write, 0..31 GPR, 32+vd FP/vector, 64+kd mask.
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
    -- quad/coherence bring-up (docs/QUAD-READINESS.md): registered
    -- store-commit hint for snoop broadcast; snoop invalidate in
    -- (defaults keep single-core instantiations unchanged);
    -- dirty-line flush out for the fabric to land in RAM.
    store_commit_valid : out std_logic;
    store_commit_addr  : out std_logic_vector(63 downto 0);
    snoop_valid : in std_logic := '0';
    snoop_addr  : in std_logic_vector(63 downto 0) := (others => '0');
    snoop_share : in std_logic := '0';  -- 1=share/downgrade, 0=invalidate
    snoop_ack   : out std_logic;
    snoop_flush_valid : out std_logic;
    snoop_flush_addr  : out std_logic_vector(63 downto 0);
    snoop_flush_data  : out std_logic_vector(255 downto 0);
    -- C2 coherence request/grant + MMIO stall handshake.
    coh_req_valid : out std_logic;
    coh_req_write : out std_logic;  -- ownership (RdX/Upgr) vs shared (Rd)
    coh_req_addr  : out std_logic_vector(63 downto 0);
    coh_req_id_o  : out std_logic;
    coh_install_ack_o : out std_logic;
    coh_grant_valid : in std_logic := '0';
    coh_grant_state : in std_logic_vector(1 downto 0) := "01";
    mmio_req_o    : out std_logic;
    mmio_grant_i  : in std_logic := '1';
    -- Pre-Gowin wait-state memory handshake.  Default ready='1'
    -- preserves every existing combinational-memory top.  When
    -- ready='0', the current I/D fill, writeback or serial MMIO
    -- beat is held (address/data stable) and does not advance or
    -- commit; cache hits and non-memory work continue.  The
    -- req_* outputs identify the external beat driven this cycle
    -- (DFILL reads have dmem_re='0' in the legacy protocol).
    mem_ready_i   : in std_logic := '1';
    mem_req_valid_o : out std_logic;
    mem_req_write_o : out std_logic;
    mem_req_imem_o  : out std_logic
  );
end entity f64_core;

architecture rtl of f64_core is

  subtype u64 is unsigned(63 downto 0);
  subtype u128 is unsigned(127 downto 0);
  subtype uval is unsigned(VALUE_WIDTH - 1 downto 0);
  type regfile_t is array (0 to 31) of u64;
  type vregfile_t is array (0 to 31) of u128;
  type pmpaddr_t is array (0 to 7) of u64;

  subtype u32 is unsigned(31 downto 0);
  constant RAM_SIZE   : natural := RAM_SIZE_BYTES;
  constant UART_DATA  : u32 := x"10000000";
  constant UART_STAT  : u32 := x"10000008";
  -- Stage 6a/6b SoC bases (DECISIONS #17/#19; model soc_register).
  constant TIMER_BASE : u32 := x"10001000";
  constant GPIO_BASE  : u32 := x"10002000";
  constant PLIC_BASE  : u32 := x"10003000";
  constant SD_BASE    : u32 := x"10005000";
  constant PS2_BASE   : u32 := x"10006000";
  constant DDR_BASE   : u32 := x"10007000";
  constant DISP_BASE  : u32 := x"10008000";
  constant ETH_BASE   : u32 := x"10009000";
  constant AUDIO_BASE : u32 := x"1000B000";
  constant INF_BASE   : u32 := x"1000C000";  -- inference (#35)
  constant BLIT_BASE  : u32 := x"1000D000";  -- blitter (#35)
  constant HDMI_FB_BASE : u32 := x"10020000"; -- fit10 FB window
  constant BOOTROM_BASE : u64 := x"0000000020000000";

  -- True when addr is an 8-byte-slot register at base+off for some
  -- off in [lo, hi] stepping by 8 (exact register base only).
  function reg_slot(addr : u32; base : u32; lo : natural; hi : natural)
    return boolean is
    variable off : u32;
  begin
    if addr < base then return false; end if;
    off := addr - base;
    return off >= to_unsigned(lo, 32) and off <= to_unsigned(hi, 32)
       and off(2 downto 0) = "000";
  end function;

  -- Loadable MMIO registers (read-only included, write-only excluded).
  function mmio_load_ok(addr : u64) return boolean is
    variable a : u32 := addr(31 downto 0);
  begin
    if addr(63 downto 32) /= 0 then return false; end if;
    return a = UART_DATA or a = UART_STAT
      or (a >= x"20000000"                              -- ROM (#26)
          and a < x"20010000")
      or reg_slot(a, DDR_BASE, 16#00#, 16#10#)          -- DDR RO
      or reg_slot(a, DISP_BASE, 16#00#, 16#50#)         -- display (#25)
      or (reg_slot(a, ETH_BASE, 16#00#, 16#80#)         -- eth regs (#27)
          and a /= ETH_BASE + 16#30#                    -- TX_GO WO
          and a /= ETH_BASE + 16#40#)                   -- RX_ACK WO
      or (a >= ETH_BASE + 16#800#                       -- eth TX buf
          and a < ETH_BASE + 16#1000#)
      or (a >= ETH_BASE + 16#1000#                      -- eth RX buf RO
          and a < ETH_BASE + 16#1800#)
      or (reg_slot(a, AUDIO_BASE, 16#00#, 16#70#)       -- audio (#28)
          and a /= AUDIO_BASE + 16#30#)                 -- COMMIT WO
      or (a >= AUDIO_BASE + 16#800#                     -- audio buf
          and a < AUDIO_BASE + 16#1000#)
      or reg_slot(a, INF_BASE, 16#00#, 16#40#)          -- inf dev (#35)
      or reg_slot(a, BLIT_BASE, 16#00#, 16#48#)         -- blit dev
      or reg_slot(a, INF_BASE + 16#80#, 0, 16#30#)      -- accel tail
      or reg_slot(a, BLIT_BASE + 16#80#, 0, 16#30#)
      or reg_slot(a, TIMER_BASE, 16#00#, 16#08#)        -- mtime/freq
      or reg_slot(a, TIMER_BASE, 16#10#, 16#28#)        -- msip[0..3]
      or reg_slot(a, TIMER_BASE, 16#40#, 16#58#)        -- mtimecmp
      or reg_slot(a, GPIO_BASE, 16#00#, 16#20#)         -- out..status
      or reg_slot(a, PLIC_BASE, 16#000#, 16#0F8#)       -- priorities
      or a = PLIC_BASE + 16#100#                        -- pending
      or (reg_slot(a, PLIC_BASE + 16#1000#, 0, 16#F0#)  -- contexts
          and (a(5 downto 0) = "000000"                 -- enable
               or a(5 downto 0) = "001000"              -- threshold
               or a(5 downto 0) = "010000"))            -- claim
      or reg_slot(a, SD_BASE, 16#08#, 16#28#)           -- SD regs
      or reg_slot(a, PS2_BASE, 16#00#, 16#20#)          -- PS/2 kbd
      or reg_slot(a, PS2_BASE + 16#100#, 16#00#, 16#20#) -- PS/2 mouse
      or (a >= SD_BASE + 16#200#                        -- SD buffer
          and a < SD_BASE + 16#400#);
  end function;

  -- Storable MMIO registers (write-only included, read-only excluded:
  -- a store to UART status / GPIO IN / PLIC pending / boot ROM faults,
  -- matching the golden model).
  function mmio_store_ok(addr : u64) return boolean is
    variable a : u32 := addr(31 downto 0);
  begin
    if addr(63 downto 32) /= 0 then return false; end if;
    return (INCLUDE_HDMI_FB
            and a >= HDMI_FB_BASE
            and a < HDMI_FB_BASE + 76800)
      or a = UART_DATA
      or a = TIMER_BASE                                 -- mtime
      or reg_slot(a, TIMER_BASE, 16#10#, 16#28#)
      or reg_slot(a, TIMER_BASE, 16#40#, 16#58#)
      or a = GPIO_BASE or a = GPIO_BASE + 8          -- out/oe
      or a = GPIO_BASE + 16#18#                         -- irq_mask
      or a = GPIO_BASE + 16#28# or a = GPIO_BASE + 16#30#
      or (reg_slot(a, PLIC_BASE, 16#008#, 16#0F8#))     -- priority[1..]
      or (reg_slot(a, PLIC_BASE + 16#1000#, 0, 16#F0#)
          and (a(5 downto 0) = "000000"
               or a(5 downto 0) = "001000"
               or a(5 downto 0) = "010000"))            -- complete
      or reg_slot(a, DISP_BASE, 16#00#, 16#38#)         -- disp RW/W1C
      or a = ETH_BASE or a = ETH_BASE + 8            -- eth ctrl/status
      or a = ETH_BASE + 16#10# or a = ETH_BASE + 16#18#
      or a = ETH_BASE + 16#20# or a = ETH_BASE + 16#28#
      or a = ETH_BASE + 16#30# or a = ETH_BASE + 16#40#
      or (a >= ETH_BASE + 16#800#                       -- eth TX buf
          and a < ETH_BASE + 16#1000#)
      or a = AUDIO_BASE or a = AUDIO_BASE + 8        -- audio (#28)
      or a = AUDIO_BASE + 16#10# or a = AUDIO_BASE + 16#18#
      or a = AUDIO_BASE + 16#20# or a = AUDIO_BASE + 16#28#
      or a = AUDIO_BASE + 16#30# or a = AUDIO_BASE + 16#40#
      or (a >= AUDIO_BASE + 16#800#                     -- audio buf
          and a < AUDIO_BASE + 16#1000#)
      or reg_slot(a, INF_BASE, 16#00#, 16#40#)          -- inf dev (#35)
      or reg_slot(a, BLIT_BASE, 16#00#, 16#48#)         -- blit dev
      or a = INF_BASE + 16#88# or a = INF_BASE + 16#90#
      or a = INF_BASE + 16#A0#                          -- ring tail
      or a = BLIT_BASE + 16#88# or a = BLIT_BASE + 16#90#
      or a = BLIT_BASE + 16#A0#
      or a = SD_BASE                                    -- SD control
      or a = SD_BASE + 16#08#                           -- SD status W1C
      or a = SD_BASE + 16#10#                           -- SD lba
      or a = SD_BASE + 16#18#                           -- SD irq_enable
      or a = SD_BASE + 16#28#                           -- SD clk_div
      or (a >= SD_BASE + 16#200#                        -- SD buffer
          and a < SD_BASE + 16#400#)
      or a = PS2_BASE or a = PS2_BASE + 8            -- PS/2 kbd
      or a = PS2_BASE + 16#18# or a = PS2_BASE + 16#20#
      or a = PS2_BASE + 16#100# or a = PS2_BASE + 16#108#
      or a = PS2_BASE + 16#118# or a = PS2_BASE + 16#120#;
  end function;

  constant ROB_N : natural := ROB_ENTRIES;
  constant IQ_N  : natural := IQ_ENTRIES;
  constant LSQ_N : natural := LSQ_ENTRIES;
  constant FQ_N  : natural := FQ_ENTRIES;
  constant BTB_N : natural := BTB_ENTRIES;
  -- log2(BTB_N) for the direct-mapped index/tag split; BTB_N is
  -- a power of two (asserted in the architecture body).
  function clog2(n : natural) return natural is
    variable r : natural := 0;
    variable v : natural := 1;
  begin
    while v < n loop
      v := v * 2;
      r := r + 1;
    end loop;
    return r;
  end function;
  constant BTB_IDX_W : natural := clog2(BTB_N);
  constant PHT_N : natural := PHT_ENTRIES;
  constant PHT_IDX_W : natural := clog2(PHT_N);
  constant CACHE_SET_N : natural := CACHE_SETS;
  constant CACHE_IDX_W : natural := clog2(CACHE_SET_N);
  -- Fit10: sequence-tag width. In-flight seq span is bounded by
  -- ROB_N (tags assigned at dispatch), so small windows need
  -- far fewer than 12 bits; half-range must exceed the span.
  -- Golden ROB96 keeps 12 bits exactly.
  function seq_width(n_rob : natural) return natural is
  begin
    if n_rob <= 8 then return 6;
    elsif n_rob <= 32 then return 8;
    else return 12; end if;
  end function;
  constant SEQ_W   : natural := seq_width(ROB_N);
  constant SEQ_MAX : natural := 2 ** SEQ_W - 1;
  -- Tag is addr[29 : 5+CACHE_IDX_W] (18 bits at 128 sets).
  subtype cache_tag_t is unsigned(24 - CACHE_IDX_W downto 0);
  function cache_tag(addr : u64) return cache_tag_t is
  begin
    return addr(29 downto 5 + CACHE_IDX_W);
  end function;
  function cache_set(addr : u64) return natural is
  begin
    return to_integer(addr(4 + CACHE_IDX_W downto 5));
  end function;

  -- Gowin OOM slice (24 Dec 2026): synthesis-friendly forms for
  -- constructs Gowin Education 1.9.11.03 warned on / may expand
  -- pathologically.  Semantics identical; see docs/GOWIN-OOM.md.
  -- rob_wrap replaces "(x) mod ROB_N" (ROB_N need not be a power
  -- of two, so mod is a divider, replicated at every unrolled
  -- loop site). Every call site has x < 2*ROB_N (head/tail plus
  -- a loop index, a count, or +1), so one conditional subtract
  -- is exact for every supported ROB_ENTRIES value.
  function rob_wrap(x : natural) return natural is
  begin
    if x >= ROB_N then return x - ROB_N; else return x; end if;
  end function;

  -- x mod m where m is a power of two (lanes 2..16, ebits
  -- 8..64) and x < 128: a mask, not a variable divider.
  function mod_pow2(x : natural; m : natural) return natural is
  begin
    return to_integer(to_unsigned(x, 7) and to_unsigned(m - 1, 7));
  end function;

  -- Merge up to 16 data bytes into a 256-bit cache line at byte
  -- offset off, honouring size and per-byte mask.  Shift/mask
  -- form of the old variable part-select writes
  --   line((off+i)*8+7 downto (off+i)*8) := data(i*8+7 downto i*8)
  -- which Gowin warned on (lines 4007/4058/5539 pre-slice) --
  -- the same treatment dynamic slice *reads* got in DECISIONS
  -- #33 for GHDL.  Bytes that would fall past the line end are
  -- dropped by the shift; the old form was out-of-range there
  -- (alignment rules already keep accesses inside the line).
  function merge_line(line : std_logic_vector(255 downto 0);
                      off  : natural;
                      data : u128;
                      size : natural;
                      mask : unsigned(15 downto 0))
    return std_logic_vector is
    variable m  : unsigned(255 downto 0) := (others => '0');
    variable sm : unsigned(255 downto 0);
  begin
    for i in 0 to 15 loop
      if i < size and mask(i) = '1' then
        m(i * 8 + 7 downto i * 8) := x"FF";
      end if;
    end loop;
    sm := shift_left(m, off * 8);
    return std_logic_vector(
      (unsigned(line) and not sm)
      or (shift_left(resize(data, 256), off * 8) and sm));
  end function;

  -- registered outputs (driven by the clocked process)
  signal imem_addr_r  : std_logic_vector(63 downto 0) := (others => '0');
  signal dmem_addr_r  : std_logic_vector(63 downto 0) := (others => '0');
  signal dmem_wdata_r : std_logic_vector(63 downto 0) := (others => '0');
  signal dmem_we_r    : std_logic := '0';
  signal dmem_re_r    : std_logic := '0';
  signal dmem_size_r  : std_logic_vector(3 downto 0) := x"8";
  signal mem_req_valid_r, mem_req_write_r, mem_req_imem_r
    : std_logic := '0';
  signal dbg_pc_r     : std_logic_vector(63 downto 0) := (others => '0');
  signal dbg_halted_r : std_logic := '0';
  signal dbg_cause_r  : std_logic_vector(63 downto 0) := (others => '0');
  signal ic_hits_r, ic_misses_r : u64 := (others => '0');
  signal dc_hits_r, dc_misses_r : u64 := (others => '0');
  signal regs_sig : regfile_t := (others => (others => '0'));

  signal trace_valid_r : std_logic_vector(1 downto 0) := "00";
  signal trace_wide_r  : std_logic_vector(1 downto 0) := "00";
  signal trace_pc0_r, trace_pc1_r : u64 := (others => '0');
  signal trace_rd0_r, trace_rd1_r : signed(7 downto 0) := (others => '0');
  signal trace_val0_r, trace_val1_r : u128 := (others => '0');
  signal trace_mispredict_r : std_logic := '0';
  signal trace_mispredict_pc_r : u64 := (others => '0');
  signal trace_rob_full_r : std_logic := '0';
  signal store_commit_valid_r : std_logic := '0';
  signal store_commit_addr_r : u64 := (others => '0');
  signal snoop_flush_valid_r : std_logic := '0';
  signal snoop_ack_r : std_logic := '0';
  signal coh_req_valid_r : std_logic := '0';
  signal coh_req_write_r : std_logic := '0';
  signal coh_req_addr_r : u64 := (others => '0');
  signal coh_req_id_r : std_logic := '0';
  signal coh_install_ack_r : std_logic := '0';
  signal mmio_req_r : std_logic := '0';
  signal snoop_flush_addr_r : u64 := (others => '0');
  signal snoop_flush_data_r : std_logic_vector(255 downto 0)
    := (others => '0');

  -- D-cache data RAM (DECISIONS #36): one synchronous read port
  -- and one write port, arbitrated in the core process.  Index
  -- is set*CACHE_WAYS+way (CACHE_SETS x CACHE_WAYS x 32 B).
  -- Keeping the array
  -- as a signal read only at the top of a cycle from the
  -- previous cycle's registered request address is what lets
  -- synthesis infer RAM instead of 64 Kibit of registers with
  -- a read mux per client.
  subtype dc_line_t is std_logic_vector(255 downto 0);
  type dc_ram_t is array (0 to CACHE_SET_N * CACHE_WAYS - 1)
    of dc_line_t;
  signal dc_ram : dc_ram_t := (others => (others => '0'));
  -- Fit6: I-cache data as signal RAM (was process variable,
  -- async read twice/cycle in fetch loop). One write site
  -- (fill complete), read in fetch; same-cycle fill->fetch
  -- visibility preserved by explicit bypass in the process.
  type ic_ram_t is array (0 to CACHE_SET_N * CACHE_WAYS - 1)
    of dc_line_t;
  signal ic_ram : ic_ram_t := (others => (others => '0'));

  -- Fit8 decomposition: slow unit split out of the core
  -- mega-process into its own clocked process (slow_unit below)
  -- behind a registered start/done handshake.  Core registers a
  -- start request (held until slow_start_ack_r), slow owns
  -- slow_* state and registers done (held until core acks).
  -- Epoch bit tags each op so a flushed op's late done/cancel
  -- can never be mistaken for the next op.  Architectural
  -- trace unchanged; slow latency grows by the handshake
  -- cycles (start accept + done consume), cycle counts move.
  signal slow_start_valid_r : std_logic := '0';
  signal slow_start_ack_r   : std_logic := '0';
  signal slow_start_kind_r  : natural range 0 to 3 := 0;
  -- 0 intdiv, 1 scalar FP, 2 vector
  signal slow_start_rob_r   : natural range 0 to ROB_N - 1 := 0;
  signal slow_start_seq_r   : natural range 0 to SEQ_MAX := 0;
  signal slow_start_epoch_r : std_logic := '0';
  signal slow_start_instr_r : std_logic_vector(31 downto 0)
    := (others => '0');
  signal slow_start_funct_r : natural range 0 to 63 := 0;
  signal slow_start_a_r, slow_start_b_r, slow_start_c_r : u128
    := (others => '0');
  signal slow_start_kmask_r : unsigned(15 downto 0)
    := (others => '0');
  signal slow_start_fcsr_r  : u64 := (others => '0');
  signal slow_cancel_valid_r : std_logic := '0';
  signal slow_cancel_epoch_r : std_logic := '0';
  signal slow_done_valid_r  : std_logic := '0';
  signal slow_done_ack_r    : std_logic := '0';
  signal slow_done_rob_r    : natural range 0 to ROB_N - 1 := 0;
  signal slow_done_seq_r    : natural range 0 to SEQ_MAX := 0;
  signal slow_done_epoch_r  : std_logic := '0';
  signal slow_done_result_r : u128 := (others => '0');
  signal slow_done_flags_r  : unsigned(4 downto 0)
    := (others => '0');
  signal slow_done_set_flags_r : std_logic := '0';

  -- decode classification helpers (opcode = instr[31:25])
  function op_of(instr : std_logic_vector(31 downto 0)) return integer is
  begin
    return to_integer(unsigned(instr(31 downto 25)));
  end function;

  -- Integer loads plus FLW/FLD (Stage 4a) and VLD (Stage 4b):
  -- FP/vector loads/stores share the LSQ, forwarding and cache
  -- paths (vector MMIO faults instead of serialising).
  function is_load_op(op : integer) return boolean is
  begin
    return (op >= 16#18# and op <= 16#1E#)
        or op = 16#30# or op = 16#31# or op = 16#38#;
  end function;

  function is_store_op(op : integer) return boolean is
  begin
    return (op >= 16#20# and op <= 16#23#)
        or op = 16#32# or op = 16#33# or op = 16#39#;
  end function;

  function is_branch_op(op : integer) return boolean is
  begin return op >= 16#28# and op <= 16#2D#; end function;

  -- SYSTEM / CSR / CACHE / LR / SC / AMO: serialising, execute
  -- at commit head.
  function is_serial_op(op : integer) return boolean is
  begin return op >= 16#40# and op <= 16#4A#; end function;

  -- Atomic encoding validity (DECISIONS #21): funct[9:7] size
  -- 2=.W, 3=.D (else illegal), funct[6] aq, [5] rl, [4:0]
  -- operation (LR/SC must be 0, LR rs2 field must be 0, AMO
  -- operation 0..8).  aq/rl any combination is legal.
  function atomic_valid(instr : std_logic_vector(31 downto 0))
    return boolean is
    variable op : integer := op_of(instr);
  begin
    if not INCLUDE_ATOMICS then
      return false;           -- fit9: LR/SC/AMO illegal
    end if;
    if instr(9 downto 7) /= "010" and instr(9 downto 7) /= "011" then
      return false;
    elsif op = 16#48# then
      return instr(4 downto 0) = "00000"
         and instr(14 downto 10) = "00000";
    elsif op = 16#49# then
      return instr(4 downto 0) = "00000";
    elsif op = 16#4A# then
      return to_integer(unsigned(instr(4 downto 0))) <= 8;
    else
      return false;
    end if;
  end function;

  function mem_size_of(op : integer) return natural is
  begin
    case op is
      when 16#18# | 16#1C# | 16#20# => return 1;
      when 16#19# | 16#1D# | 16#21# => return 2;
      when 16#1A# | 16#1E# | 16#22# | 16#30# | 16#32# => return 4;
      when 16#38# | 16#39# => return 16;
      when others => return 8;
    end case;
  end function;

  function load_sign_of(op : integer) return boolean is
  begin
    return op = 16#18# or op = 16#19# or op = 16#1A# or op = 16#1B#;
  end function;

  function sext32(v : unsigned(31 downto 0)) return u64 is
  begin
    return unsigned(resize(signed(v), 64));
  end function;

  -- PMP check. perm: 0=read 1=write 2=execute. Returns true on fault.
  -- First matching region decides; U always checked, S only if locked;
  -- no match: U faults, S passes. Modes 0 OFF, 1 TOR, 2 NA4, 3 NAPOT.
  -- Slice 4: regions are decoded once per CSR write into match
  -- intervals [base,last] (empty = base>last); each check is then
  -- 8 interval compares, no per-check region decode/barrel shifts.
  -- Decode preserves the old match sets exactly, wrap cases included.
  type pmp_region_t is record
    base : u64;
    last : u64;
    cfg  : unsigned(7 downto 0);
  end record;
  type pmp_regs_t is array (0 to 7) of pmp_region_t;
  constant PMP_REGION_EMPTY : pmp_region_t :=
    (base => to_unsigned(1, 64), last => (others => '0'),
     cfg => (others => '0'));
  constant PMP_REGS_EMPTY : pmp_regs_t := (others => PMP_REGION_EMPTY);

  function pmp_decode(cfg : u64; addrs : pmpaddr_t) return pmp_regs_t is
    variable regs : pmp_regs_t := PMP_REGS_EMPTY;
    variable b    : unsigned(7 downto 0);
    variable mode : integer;
    variable base : u64;
    variable top  : u64;
    variable t    : integer;
  begin
    if not INCLUDE_PMP then
      return PMP_REGS_EMPTY;  -- fit9: PMP gated out
    end if;
    for i in 0 to 7 loop
      b    := resize(shift_right(cfg, i * 8), 8);
      mode := to_integer(b(4 downto 3));
      regs(i).cfg := b;
      if mode = 1 then                                -- TOR
        if i = 0 then base := (others => '0');
        else base := shift_left(addrs(i - 1), 2); end if;
        top := shift_left(addrs(i), 2);
        if top > base then
          regs(i).base := base;
          regs(i).last := top - 1;
        end if;
      elsif mode = 2 then                             -- NA4
        if addrs(i)(63 downto 62) = "00" then
          regs(i).base := addrs(i)(61 downto 0) & "00";
          regs(i).last := regs(i).base + 3;
        end if;
      elsif mode = 3 then                             -- NAPOT
        t := 0;
        for k in 0 to 61 loop
          exit when t >= 62 or addrs(i)(t) = '0';
          t := t + 1;
        end loop;
        if t >= 62 then
          if addrs(i)(63) = '0' then
            regs(i).base := (others => '0');
            regs(i).last := (others => '1');
          end if;
        elsif t = 61 then
          if addrs(i)(63 downto 62) = "00" then
            regs(i).base := (others => '0');
            regs(i).last := (others => '1');
          end if;
        elsif addrs(i)(63 downto 62) = "00" then
          regs(i).base := shift_left(shift_right(addrs(i), t + 1), t + 3);
          regs(i).last := regs(i).base
            + shift_left(to_unsigned(1, 64), t + 3) - 1;
        end if;
      end if;
    end loop;
    return regs;
  end function;

  function pmp_fault(regs : pmp_regs_t; mode_s : std_logic;
                     addr : u64; perm : integer) return boolean is
    variable allow : boolean;
  begin
    if not INCLUDE_PMP then
      return false;           -- fit9: PMP gated out
    end if;
    for i in 0 to 7 loop
      if addr >= regs(i).base and addr <= regs(i).last then
        if mode_s = '1' and regs(i).cfg(7) = '0' then
          return false;                               -- S, unlocked: pass
        end if;
        case perm is
          when 0      => allow := regs(i).cfg(0) = '1';
          when 1      => allow := regs(i).cfg(1) = '1';
          when others => allow := regs(i).cfg(2) = '1';
        end case;
        return not allow;
      end if;
    end loop;
    return mode_s = '0';                              -- no match
  end function;

  -- Page-table permission check (Stage 5, DECISIONS #16), mirroring
  -- golden/f64_model.py:_pte_perm_ok.  flags = PTE[7:0]
  -- (D A G U X W R V); kind 0=fetch 1=load 2=store 3=cache.
  function pte_perm_ok(flags : unsigned(7 downto 0); kind : integer;
                       mode_s : boolean; sum : boolean; mxr : boolean)
    return boolean is
  begin
    if kind = 0 then                                   -- fetch
      if not (flags(3) = '1' or (mxr and flags(1) = '1')) then
        return false;
      end if;
      if flags(4) = '1' then
        if mode_s then return false; end if;           -- U page: U only
      elsif not mode_s then
        return false;                                  -- S page: S only
      end if;
    else
      if kind = 1 then                                 -- load
        if not (flags(1) = '1' or (mxr and flags(3) = '1')) then
          return false;
        end if;
      elsif kind = 2 then                              -- store
        if flags(2) = '0' then return false; end if;
      else                                             -- CACHE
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
    if flags(6) = '0' then return false; end if;       -- A: fault-to-OS
    if kind = 2 and flags(7) = '0' then return false; end if;  -- D
    return true;
  end function;


  -- Simple ALU_R subset (no multiply/divide): the non-mul/div
  -- part of alu_r.  Mul/div functs return zero here; alu_r
  -- handles multiply on both lanes (DECISIONS #41) and divide
  -- functs return zero there too (slow unit, DECISIONS #36).
  function alu_simple(funct : integer; a : u64; b : u64) return u64 is
    variable sa   : signed(63 downto 0) := signed(a);
    variable sb   : signed(63 downto 0) := signed(b);
    variable sh   : integer := to_integer(b(5 downto 0));
    variable sh32 : integer := to_integer(b(4 downto 0));
    variable r    : u64 := (others => '0');
    variable cnt  : integer;
    variable a32  : unsigned(31 downto 0) := a(31 downto 0);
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
      when 8 => if sa < sb then r := to_unsigned(1, 64); end if;
      when 9 => if a < b then r := to_unsigned(1, 64); end if;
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

  -- Integer ALU_R (funct 0..40). Caller checks funct range / unary rs2=0.
  -- Non-mul/div functs delegate to alu_simple; mul highs derive from
  -- one unsigned 64x64 product with sign correction (slice 4):
  -- signed(a)=a-sa*2^64, so high(signed prod) =
  -- high(a*b) - sa*b - sb*a (mod 2^64); MULHSU drops the sb term.
  function alu_r(funct : integer; a : u64; b : u64) return u64 is
    variable p_u : unsigned(127 downto 0);
    variable r   : u64 := (others => '0');
  begin
    if SERIAL_MUL
       or not ((funct >= 10 and funct <= 17)
            or (funct >= 33 and funct <= 37)) then
      return alu_simple(funct, a, b);
    end if;
    p_u := a * b;
    case funct is
      when 10 => r := p_u(63 downto 0);              -- MUL
      when 11 =>                                     -- MULH
        r := p_u(127 downto 64);
        if a(63) = '1' then r := r - b; end if;
        if b(63) = '1' then r := r - a; end if;
      when 12 =>                                     -- MULHSU
        r := p_u(127 downto 64);
        if a(63) = '1' then r := r - b; end if;
      when 13 => r := p_u(127 downto 64);            -- MULHU
      when 33 => r := sext32(p_u(31 downto 0));      -- MULW
      when others => r := (others => '0');           -- div/rem: slow
    end case;
    return r;
  end function;

  function is_unary(funct : integer) return boolean is
  begin
    return funct = 20 or funct = 21 or funct = 22 or funct = 27
        or funct = 38 or funct = 39 or funct = 40;
  end function;



  --------------------------------------------------------------------
  -- Scalar FP engine (Stage 4a): IEEE 754 binary32/binary64.
  -- Exact integer arithmetic mirroring golden/f64_model.py: a finite
  -- value is sign x mant x 2**exp; division/sqrt carry a sticky bit
  -- (true magnitude is mant x 2**exp plus something in (0, 2**exp)).
  -- fp_round is the single rounding point (five rounding modes,
  -- subnormals, overflow/underflow, FTZ output flush).  This is a
  -- behavioural exact model in the same simulation-grade spirit as
  -- the combinational multiply/divide: correct in GHDL, not a
  -- synthesisable timing path.  A pipelined, sticky-narrowed FP
  -- datapath is FPGA-stage work; the architectural contract frozen
  -- here is the semantics, not this structure.
  -- Flags [4:0] = NV DZ OF UF NX (fcsr order).
  --------------------------------------------------------------------
  type fp_res_t is record
    bits  : u64;                       -- low-64 image (f32 NaN-boxed)
    flags : unsigned(4 downto 0);
  end record;

  type fp_val_t is record
    sign      : std_logic;
    kind      : integer range 0 to 3;  -- 0 zero, 1 finite, 2 inf, 3 NaN
    quiet     : boolean;
    mant      : u64;
    exp       : integer;
    subnormal : boolean;
    raw       : u64;                   -- boxed low-64 image
  end record;

  function fp_box(fmt : integer; bits : u64) return u64 is
  begin
    if fmt = 0 then
      return x"FFFFFFFF" & bits(31 downto 0);
    else
      return bits;
    end if;
  end function;

  function fp_zero_bits(fmt : integer; sign : std_logic) return u64 is
    variable b : u64 := (others => '0');
  begin
    if fmt = 0 then b(31) := sign; else b(63) := sign; end if;
    return fp_box(fmt, b);
  end function;

  function fp_inf_bits(fmt : integer; sign : std_logic) return u64 is
    variable b : u64 := (others => '0');
  begin
    if fmt = 0 then
      b(31) := sign; b(30 downto 23) := (others => '1');
    else
      b(63) := sign; b(62 downto 52) := (others => '1');
    end if;
    return fp_box(fmt, b);
  end function;

  function fp_nan_bits(fmt : integer) return u64 is
  begin
    if fmt = 0 then
      return fp_box(fmt, x"000000007FC00000");
    else
      return x"7FF8000000000000";
    end if;
  end function;

  function fp_parse(fmt : integer; reg64 : u64) return fp_val_t is
    variable v      : fp_val_t;
    variable p      : integer;
    variable emin   : integer;
    variable bias   : integer;
    variable efield : integer;
    variable frac   : u64;
  begin
    v.sign := '0'; v.kind := 3; v.quiet := true;
    v.mant := (others => '0'); v.exp := 0;
    v.subnormal := false; v.raw := fp_nan_bits(fmt);
    if fmt = 0 then
      p := 24; emin := -126; bias := 127;
      if reg64(63 downto 32) /= x"FFFFFFFF" then
        return v;                      -- not NaN-boxed: canonical qNaN
      end if;
      v.sign := reg64(31);
      efield := to_integer(reg64(30 downto 23));
      frac := resize(reg64(22 downto 0), 64);
      v.raw := reg64;
    else
      p := 53; emin := -1022; bias := 1023;
      v.sign := reg64(63);
      efield := to_integer(reg64(62 downto 52));
      frac := resize(reg64(51 downto 0), 64);
      v.raw := reg64;
    end if;
    if efield = 2 * bias + 1 then      -- all-ones exponent
      if frac = 0 then
        v.kind := 2;                   -- inf
        v.quiet := false;
      else
        v.kind := 3;                   -- NaN
        v.quiet := frac(p - 2) = '1';
      end if;
    elsif efield = 0 then
      if frac = 0 then
        v.kind := 0;                   -- zero
      else
        v.kind := 1;                   -- subnormal
        v.subnormal := true;
        v.mant := frac;
        v.exp := emin - (p - 1);
      end if;
    else
      v.kind := 1;                     -- normal
      v.mant := frac;
      v.mant(p - 1) := '1';
      v.exp := (efield - bias) - (p - 1);
    end if;
    return v;
  end function;

  function fp_flush(v : fp_val_t; ftz : boolean) return fp_val_t is
    variable r : fp_val_t := v;
  begin
    if ftz and v.subnormal then
      r.kind := 0;
      r.mant := (others => '0');
      r.subnormal := false;
    end if;
    return r;
  end function;

  -- Round sign x (mant x 2**exp + sticky-epsilon) to fmt.
  -- rm: 0 RNE, 1 RTZ, 2 RDN, 3 RUP, 4 RMM (resolved, never dynamic).
  function fp_round(fmt : integer; sign : std_logic;
                    mant : unsigned; exp : integer;
                    sticky : boolean; rm : integer; ftz : boolean)
    return fp_res_t is
    variable p, emin, emax, bias, nbits : integer;
    variable m        : unsigned(mant'length - 1 downto 0) := mant;
    variable e        : integer := exp;
    variable k        : integer := 0;
    variable e_unb    : integer;
    variable lsb_exp  : integer;
    variable shift    : integer;
    variable sig      : u64 := (others => '0');
    variable guard    : boolean := false;
    variable sticky_b : boolean := false;
    variable inexact  : boolean := false;
    variable inc      : boolean := false;
    variable flags    : unsigned(4 downto 0) := (others => '0');
    variable bits     : u64 := (others => '0');
    variable to_inf   : boolean;
  begin
    if fmt = 0 then
      p := 24; emin := -126; emax := 127; bias := 127; nbits := 32;
    else
      p := 53; emin := -1022; emax := 1023; bias := 1023; nbits := 64;
    end if;
    if m = 0 then
      if not sticky then
        return (bits => fp_zero_bits(fmt, sign), flags => flags);
      end if;
      m(0) := '1';                     -- magnitude in (0, 2**exp)
      e := exp - 1;
    end if;
    for i in mant'length - 1 downto 0 loop
      if m(i) = '1' then k := i; exit; end if;
    end loop;
    e_unb := e + k;
    if e_unb - (p - 1) > emin - (p - 1) then
      lsb_exp := e_unb - (p - 1);
    else
      lsb_exp := emin - (p - 1);
    end if;
    shift := lsb_exp - e;
    if shift > 0 then
      sig := resize(shift_right(m, shift), 64);
      if shift - 1 < mant'length then
        guard := m(shift - 1) = '1';
      end if;
      sticky_b := sticky;
      for i in 0 to mant'length - 1 loop
        if i < shift - 1 and m(i) = '1' then
          sticky_b := true;
        end if;
      end loop;
      inexact := guard or sticky_b;
    else
      sig := resize(shift_left(m, -shift), 64);
      sticky_b := sticky;
      inexact := sticky;
    end if;
    case rm is
      when 0 => inc := guard and (sticky_b or sig(0) = '1');   -- RNE
      when 4 => inc := guard;                                  -- RMM
      when 1 => inc := false;                                  -- RTZ
      when 3 => inc := sign = '0' and inexact;                 -- RUP
      when others => inc := sign = '1' and inexact;            -- RDN
    end case;
    if inc then sig := sig + 1; end if;
    if inexact then flags(0) := '1'; end if;                   -- NX
    if e_unb >= emin then
      if sig(p) = '1' then             -- rounding carried out
        sig := shift_right(sig, 1);
        e_unb := e_unb + 1;
      end if;
      if e_unb > emax then             -- overflow
        to_inf := rm = 0 or rm = 4
                  or (rm = 3 and sign = '0')
                  or (rm = 2 and sign = '1');
        if to_inf then
          return (bits => fp_inf_bits(fmt, sign),
                  flags => "00101");   -- OF|NX
        else                           -- largest finite
          bits := shift_left(to_unsigned(2 * bias, 64), p - 1)
                  or (shift_left(to_unsigned(1, 64), p - 1) - 1);
          bits(nbits - 1) := sign;
          return (bits => fp_box(fmt, bits), flags => "00101");
        end if;
      end if;
      bits := shift_left(to_unsigned(e_unb + bias, 64), p - 1)
              or (sig and (shift_left(to_unsigned(1, 64), p - 1) - 1));
      bits(nbits - 1) := sign;
      return (bits => fp_box(fmt, bits), flags => flags);
    end if;
    -- Subnormal or zero result (sig counts subnormal quanta).
    if sig >= shift_left(to_unsigned(1, 64), p - 1) then
      bits := shift_left(to_unsigned(1, 64), p - 1);  -- min normal
      bits(nbits - 1) := sign;
      return (bits => fp_box(fmt, bits), flags => flags);
    end if;
    if inexact then flags(1) := '1'; end if;                   -- UF
    if sig /= 0 and ftz then
      return (bits => fp_zero_bits(fmt, sign), flags => "00011");
    end if;
    bits := sig;
    bits(nbits - 1) := sign;
    return (bits => fp_box(fmt, bits), flags => flags);
  end function;

  function fp_addsub(fmt : integer; a : fp_val_t; b : fp_val_t;
                     rm : integer; ftz : boolean) return fp_res_t is
    variable exp   : integer;
    -- Sticky-narrowed alignment (DECISIONS #33): align to the
    -- larger exponent with 160 bits below it, truncating the
    -- smaller operand and remembering the lost fraction as
    -- sticky.  Exact for rounding: truncation only happens when
    -- exponents differ by >160, so no cancellation can bring the
    -- lost bits near the guard position; the sign-aware sticky
    -- adjustment below makes fp_round see the exact magnitude
    -- interval.  (Was exact 4096-bit alignment -- synthesis OOM.)
    variable ma    : unsigned(319 downto 0);
    variable mb    : unsigned(319 downto 0);
    variable total : signed(320 downto 0);
    variable mag   : unsigned(319 downto 0);
    variable sign  : std_logic;
    variable sticky : boolean := false;
    variable eps_sign : std_logic := '0';
  begin
    if a.kind = 3 or b.kind = 3 then
      if (a.kind = 3 and not a.quiet) or (b.kind = 3 and not b.quiet) then
        return (bits => fp_nan_bits(fmt), flags => "10000");   -- NV
      else
        return (bits => fp_nan_bits(fmt), flags => "00000");
      end if;
    end if;
    if a.kind = 2 or b.kind = 2 then
      if a.kind = 2 and b.kind = 2 and a.sign /= b.sign then
        return (bits => fp_nan_bits(fmt), flags => "10000");
      elsif a.kind = 2 then
        return (bits => fp_inf_bits(fmt, a.sign), flags => "00000");
      else
        return (bits => fp_inf_bits(fmt, b.sign), flags => "00000");
      end if;
    end if;
    if a.kind = 0 and b.kind = 0 then
      sign := a.sign and b.sign;
      if rm = 2 and a.sign /= b.sign then sign := '1'; end if;
      return (bits => fp_zero_bits(fmt, sign), flags => "00000");
    end if;
    if a.kind = 0 then
      return fp_round(fmt, b.sign, b.mant, b.exp, false, rm, ftz);
    end if;
    if b.kind = 0 then
      return fp_round(fmt, a.sign, a.mant, a.exp, false, rm, ftz);
    end if;
    if a.exp > b.exp then exp := a.exp - 160;
    else exp := b.exp - 160; end if;
    if a.exp >= exp then
      ma := shift_left(resize(a.mant, 320), a.exp - exp);
    else
      ma := shift_right(resize(a.mant, 320), exp - a.exp);
      sticky := a.mant /= 0 and (exp - a.exp >= 64 or
        (a.mant and (shift_left(to_unsigned(1, 64), exp - a.exp) - 1))
          /= 0);
      eps_sign := a.sign;
    end if;
    if b.exp >= exp then
      mb := shift_left(resize(b.mant, 320), b.exp - exp);
    else
      mb := shift_right(resize(b.mant, 320), exp - b.exp);
      sticky := b.mant /= 0 and (exp - b.exp >= 64 or
        (b.mant and (shift_left(to_unsigned(1, 64), exp - b.exp) - 1))
          /= 0);
      eps_sign := b.sign;
    end if;
    if a.sign = '1' then
      total := -signed(resize(ma, 321));
    else
      total := signed(resize(ma, 321));
    end if;
    if b.sign = '1' then
      total := total - signed(resize(mb, 321));
    else
      total := total + signed(resize(mb, 321));
    end if;
    if total = 0 and not sticky then   -- exact cancellation
      if rm = 2 then sign := '1'; else sign := '0'; end if;
      return (bits => fp_zero_bits(fmt, sign), flags => "00000");
    end if;
    if total < 0 then
      sign := '1';
      mag := unsigned(resize(-total, 320));
    elsif total > 0 then
      sign := '0';
      mag := unsigned(resize(total, 320));
    else
      sign := eps_sign;                -- magnitude is pure epsilon
      mag := (others => '0');
    end if;
    if sticky and total /= 0 and eps_sign /= sign then
      mag := mag - 1;                  -- |exact| = mag-1 + (1-eps)
    end if;
    return fp_round(fmt, sign, mag, exp, sticky, rm, ftz);
  end function;

  function fp_mul(fmt : integer; a : fp_val_t; b : fp_val_t;
                  rm : integer; ftz : boolean) return fp_res_t is
    variable sign : std_logic := a.sign xor b.sign;
  begin
    if a.kind = 3 or b.kind = 3 then
      if (a.kind = 3 and not a.quiet) or (b.kind = 3 and not b.quiet)
         or (a.kind = 2 and b.kind = 0)
         or (b.kind = 2 and a.kind = 0) then
        return (bits => fp_nan_bits(fmt), flags => "10000");
      else
        return (bits => fp_nan_bits(fmt), flags => "00000");
      end if;
    end if;
    if a.kind = 2 or b.kind = 2 then
      if a.kind = 0 or b.kind = 0 then
        return (bits => fp_nan_bits(fmt), flags => "10000");
      end if;
      return (bits => fp_inf_bits(fmt, sign), flags => "00000");
    end if;
    if a.kind = 0 or b.kind = 0 then
      return (bits => fp_zero_bits(fmt, sign), flags => "00000");
    end if;
    return fp_round(fmt, sign, a.mant * b.mant,
                    a.exp + b.exp, false, rm, ftz);
  end function;

  function fp_fma(fmt : integer; a : fp_val_t; b : fp_val_t;
                  c : fp_val_t; variant : integer;
                  rm : integer; ftz : boolean) return fp_res_t is
    variable prod_sign : std_logic;
    variable c_sign    : std_logic;
    variable any_snan  : boolean;
    variable prod_inv  : boolean;
    variable prod_inf  : boolean;
    variable prod_mant : unsigned(127 downto 0);
    variable prod_exp  : integer;
    variable exp       : integer;
    variable mp        : unsigned(319 downto 0);
    variable mc        : unsigned(319 downto 0);
    variable total     : signed(320 downto 0);
    variable mag       : unsigned(319 downto 0);
    variable sign      : std_logic;
    variable sticky    : boolean := false;
    variable eps_sign  : std_logic := '0';
  begin
    prod_sign := a.sign xor b.sign;
    if variant >= 2 then prod_sign := not prod_sign; end if;
    c_sign := c.sign;
    if variant mod 2 = 1 then c_sign := not c_sign; end if;
    any_snan := (a.kind = 3 and not a.quiet)
                or (b.kind = 3 and not b.quiet)
                or (c.kind = 3 and not c.quiet);
    prod_inv := (a.kind = 2 and b.kind = 0)
                or (b.kind = 2 and a.kind = 0);
    if a.kind = 3 or b.kind = 3 or c.kind = 3 or prod_inv then
      if any_snan or prod_inv then
        return (bits => fp_nan_bits(fmt), flags => "10000");
      else
        return (bits => fp_nan_bits(fmt), flags => "00000");
      end if;
    end if;
    prod_inf := a.kind = 2 or b.kind = 2;
    if prod_inf or c.kind = 2 then
      if prod_inf and c.kind = 2 and prod_sign /= c_sign then
        return (bits => fp_nan_bits(fmt), flags => "10000");
      elsif prod_inf then
        return (bits => fp_inf_bits(fmt, prod_sign), flags => "00000");
      else
        return (bits => fp_inf_bits(fmt, c_sign), flags => "00000");
      end if;
    end if;
    prod_mant := a.mant * b.mant;
    prod_exp  := a.exp + b.exp;
    if prod_mant = 0 and c.kind = 0 then
      sign := prod_sign and c_sign;
      if rm = 2 and prod_sign /= c_sign then sign := '1'; end if;
      return (bits => fp_zero_bits(fmt, sign), flags => "00000");
    end if;
    if prod_mant = 0 then
      return fp_round(fmt, c_sign, c.mant, c.exp, false, rm, ftz);
    end if;
    if c.kind = 0 then
      return fp_round(fmt, prod_sign, prod_mant, prod_exp,
                      false, rm, ftz);
    end if;
    -- Sticky-narrowed alignment, as fp_addsub (DECISIONS #33).
    if prod_exp > c.exp then exp := prod_exp - 160;
    else exp := c.exp - 160; end if;
    if prod_exp >= exp then
      mp := shift_left(resize(prod_mant, 320), prod_exp - exp);
    else
      mp := shift_right(resize(prod_mant, 320), exp - prod_exp);
      sticky := prod_mant /= 0 and (exp - prod_exp >= 128 or
        (prod_mant and
          (shift_left(to_unsigned(1, 128), exp - prod_exp) - 1)) /= 0);
      eps_sign := prod_sign;
    end if;
    if c.exp >= exp then
      mc := shift_left(resize(c.mant, 320), c.exp - exp);
    else
      mc := shift_right(resize(c.mant, 320), exp - c.exp);
      sticky := c.mant /= 0 and (exp - c.exp >= 64 or
        (c.mant and (shift_left(to_unsigned(1, 64), exp - c.exp) - 1))
          /= 0);
      eps_sign := c_sign;
    end if;
    if prod_sign = '1' then
      total := -signed(resize(mp, 321));
    else
      total := signed(resize(mp, 321));
    end if;
    if c_sign = '1' then
      total := total - signed(resize(mc, 321));
    else
      total := total + signed(resize(mc, 321));
    end if;
    if total = 0 and not sticky then
      if rm = 2 then sign := '1'; else sign := '0'; end if;
      return (bits => fp_zero_bits(fmt, sign), flags => "00000");
    end if;
    if total < 0 then
      sign := '1';
      mag := unsigned(resize(-total, 320));
    elsif total > 0 then
      sign := '0';
      mag := unsigned(resize(total, 320));
    else
      sign := eps_sign;
      mag := (others => '0');
    end if;
    if sticky and total /= 0 and eps_sign /= sign then
      mag := mag - 1;
    end if;
    return fp_round(fmt, sign, mag, exp, sticky, rm, ftz);
  end function;

  -- -1/0/1, or 2 if unordered (either NaN).  -0 = +0.
  function fp_compare(a : fp_val_t; b : fp_val_t) return integer is
    variable ka, kb : integer;
    variable ea, eb : integer;
    variable ma, mb : u64;
    variable less   : boolean;
  begin
    if a.kind = 3 or b.kind = 3 then return 2; end if;
    if a.kind = 0 and b.kind = 0 then return 0; end if;
    if a.sign /= b.sign then
      if a.sign = '1' then return -1; else return 1; end if;
    end if;
    ka := a.kind; kb := b.kind;        -- inf(2) > finite(1) > zero(0)
    if ka /= kb then
      less := ka < kb;
    elsif ka = 0 then
      return 0;
    else
      ea := a.exp; eb := b.exp;
      ma := a.mant; mb := b.mant;
      for i in 63 downto 0 loop
        if ma(63) = '0' and ma /= 0 then
          ma := shift_left(ma, 1); ea := ea - 1;
        end if;
        if mb(63) = '0' and mb /= 0 then
          mb := shift_left(mb, 1); eb := eb - 1;
        end if;
      end loop;
      if ea /= eb then
        less := ea < eb;
      elsif ma = mb then
        return 0;
      else
        less := ma < mb;
      end if;
    end if;
    if a.sign = '1' then less := not less; end if;
    if less then return -1; else return 1; end if;
  end function;

  function fp_minmax(fmt : integer; a : fp_val_t; b : fp_val_t;
                     want_max : boolean) return fp_res_t is
    variable flags : unsigned(4 downto 0) := (others => '0');
    variable cmp   : integer;
  begin
    if (a.kind = 3 and not a.quiet) or (b.kind = 3 and not b.quiet) then
      flags := "10000";                -- NV
    end if;
    if a.kind = 3 and b.kind = 3 then
      return (bits => fp_nan_bits(fmt), flags => flags);
    end if;
    if a.kind = 3 then
      return (bits => b.raw, flags => flags);
    end if;
    if b.kind = 3 then
      return (bits => a.raw, flags => flags);
    end if;
    cmp := fp_compare(a, b);
    if cmp = 0 then
      if a.kind = 0 and a.sign /= b.sign then
        if want_max then
          return (bits => fp_zero_bits(fmt, '0'), flags => flags);
        else
          return (bits => fp_zero_bits(fmt, '1'), flags => flags);
        end if;
      end if;
      return (bits => a.raw, flags => flags);
    end if;
    if (cmp > 0) = want_max then
      return (bits => a.raw, flags => flags);
    else
      return (bits => b.raw, flags => flags);
    end if;
  end function;

  -- Saturating FP -> int.  Width-32 results sign-extend to 64
  -- (both W and WU, RISC-V style).  NaN converts to the maximum.
  function fp_to_int(fmt : integer; a0 : fp_val_t; width : integer;
                     is_signed : boolean; rm : integer; ftz : boolean)
    return fp_res_t is
    variable a       : fp_val_t := fp_flush(a0, ftz);
    variable hi      : u64;
    variable lo      : u64;
    variable mag     : unsigned(255 downto 0) := (others => '0');
    variable guard   : boolean := false;
    variable sticky_b : boolean := false;
    variable inexact : boolean := false;
    variable inc     : boolean := false;
    variable shift   : integer;
    variable limit   : unsigned(255 downto 0);
    variable value   : signed(255 downto 0);
  begin
    if width = 32 then
      if is_signed then
        hi := x"000000007FFFFFFF"; lo := x"FFFFFFFF80000000";
      else
        hi := (others => '1');         -- WU max, sign-extended
        lo := (others => '0');
      end if;
    else
      if is_signed then
        hi := x"7FFFFFFFFFFFFFFF"; lo := x"8000000000000000";
      else
        hi := (others => '1'); lo := (others => '0');
      end if;
    end if;
    if a.kind = 3 then
      return (bits => hi, flags => "10000");
    end if;
    if a.kind = 2 then
      if a.sign = '0' then
        return (bits => hi, flags => "10000");
      else
        return (bits => lo, flags => "10000");
      end if;
    end if;
    if a.kind = 0 then
      return (bits => (others => '0'), flags => "00000");
    end if;
    if a.exp > 128 then                -- magnitude far beyond range
      if a.sign = '0' then
        return (bits => hi, flags => "10000");
      else
        return (bits => lo, flags => "10000");
      end if;
    end if;
    if a.exp >= 0 then
      mag := shift_left(resize(a.mant, 256), a.exp);
    else
      shift := -a.exp;
      mag := shift_right(resize(a.mant, 256), shift);
      if shift - 1 < 64 then
        guard := a.mant(shift - 1) = '1';
      end if;
      for i in 0 to 63 loop
        if i < shift - 1 and a.mant(i) = '1' then
          sticky_b := true;
        end if;
      end loop;
      inexact := guard or sticky_b;
    end if;
    case rm is
      when 0 => inc := guard and (sticky_b or mag(0) = '1');
      when 4 => inc := guard;
      when 1 => inc := false;
      when 3 => inc := a.sign = '0' and inexact;
      when others => inc := a.sign = '1' and inexact;
    end case;
    if inc then mag := mag + 1; end if;
    -- Range check on magnitude.
    if a.sign = '0' then
      if is_signed then
        limit := shift_left(to_unsigned(1, 256), width - 1) - 1;
      else
        limit := shift_left(to_unsigned(1, 256), width) - 1;
      end if;
      if mag > limit then
        return (bits => hi, flags => "10000");
      end if;
    else
      if is_signed then
        limit := shift_left(to_unsigned(1, 256), width - 1);
        if mag > limit then
          return (bits => lo, flags => "10000");
        end if;
      elsif mag /= 0 then
        return (bits => lo, flags => "10000");
      end if;
    end if;
    if a.sign = '1' then
      value := -signed(mag);
    else
      value := signed(mag);
    end if;
    if width = 32 then
      -- Sign-extend the 32-bit result (W and WU alike).
      if inexact then
        return (bits => sext32(unsigned(resize(value, 32))),
                flags => "00001");
      else
        return (bits => sext32(unsigned(resize(value, 32))),
                flags => "00000");
      end if;
    elsif inexact then
      return (bits => unsigned(resize(value, 64)), flags => "00001");
    else
      return (bits => unsigned(resize(value, 64)), flags => "00000");
    end if;
  end function;

  function fp_convert(dst_fmt : integer; src_fmt : integer;
                      a0 : fp_val_t; rm : integer; ftz : boolean)
    return fp_res_t is
    variable a : fp_val_t := fp_flush(a0, ftz);
  begin
    if a.kind = 3 then
      if a.quiet then
        return (bits => fp_nan_bits(dst_fmt), flags => "00000");
      else
        return (bits => fp_nan_bits(dst_fmt), flags => "10000");
      end if;
    end if;
    if a.kind = 2 then
      return (bits => fp_inf_bits(dst_fmt, a.sign), flags => "00000");
    end if;
    if a.kind = 0 then
      return (bits => fp_zero_bits(dst_fmt, a.sign), flags => "00000");
    end if;
    return fp_round(dst_fmt, a.sign, a.mant, a.exp, false, rm, ftz);
  end function;

  function fp_class(a : fp_val_t) return u64 is
    variable bit_idx : integer;
  begin
    if a.kind = 3 then
      if a.quiet then bit_idx := 9; else bit_idx := 8; end if;
    elsif a.kind = 2 then
      if a.sign = '1' then bit_idx := 0; else bit_idx := 7; end if;
    elsif a.kind = 0 then
      if a.sign = '1' then bit_idx := 3; else bit_idx := 4; end if;
    elsif a.subnormal then
      if a.sign = '1' then bit_idx := 2; else bit_idx := 5; end if;
    else
      if a.sign = '1' then bit_idx := 1; else bit_idx := 6; end if;
    end if;
    return shift_left(to_unsigned(1, 64), bit_idx);
  end function;

  function is_fp_op(op : integer) return boolean is
  begin return op >= 16#30# and op <= 16#36#; end function;

  -- SIMD decode helpers (Stage 4b, DECISIONS #15).  V format:
  -- funct[9:7] width (0=i8..3=i64, 4=f32, 5=f64), funct[6:3]
  -- operation, funct[2:0] governing mask register.
  function is_vec_op(op : integer) return boolean is
  begin return op >= 16#38# and op <= 16#3D#; end function;

  function vec_width(instr : std_logic_vector(31 downto 0))
    return integer is
  begin return to_integer(unsigned(instr(9 downto 7))); end function;

  function vec_op(instr : std_logic_vector(31 downto 0))
    return integer is
  begin return to_integer(unsigned(instr(6 downto 3))); end function;

  -- FP-width vector arithmetic touches fcsr, so it needs FS as well
  -- as VS and marks both Dirty (DECISIONS #15).
  function vec_is_fp_arith(instr : std_logic_vector(31 downto 0))
    return boolean is
    variable o : integer := vec_op(instr);
  begin
    return op_of(instr) = 16#3A# and vec_width(instr) >= 4
       and (o <= 4 or o = 11 or o = 12 or o = 15);
  end function;

  -- Encoding validity, mirroring the golden model exactly.
  function vec_valid(instr : std_logic_vector(31 downto 0))
    return boolean is
    variable op : integer := op_of(instr);
    variable w  : integer := vec_width(instr);
    variable o  : integer := vec_op(instr);
  begin
    if op = 16#38# or op = 16#39# then
      return true;                                   -- VLD/VST
    elsif w > 5 then
      return false;
    elsif op = 16#3A# then                           -- V_R
      if o = 13 and w /= 0 then return false; end if;   -- VSHUFFLE
      if o = 14 and w /= 2 then return false; end if;   -- VDOT
      if o = 15 and w < 4 then return false; end if;    -- VFMA
      if (o = 8 or o = 9 or o = 10) and w >= 4 then
        return false;                                   -- shifts
      end if;
      if (o = 11 or o = 12) and instr(24 downto 23) /= "00" then
        return false;                                   -- VCMP kd
      end if;
      return true;
    elsif op = 16#3B# then                           -- V_R2
      if o > 8 then return false; end if;
      if (o = 0 or o = 1) and w >= 4 then return false; end if;
      if o = 2 and w > 1 then return false; end if;     -- VMUL_WIDE
      if o = 3 and w /= 0 then return false; end if;     -- VQMOVN
      if o = 4 and w /= 2 then return false; end if;     -- VDOT_U8S8
      if (o = 5 or o = 6 or o = 8)
         and instr(14 downto 10) /= "00000" then
        return false;                    -- unary: vs2 must be 0
      end if;
      return true;
    elsif op = 16#3C# then                           -- V_BCAST
      if o > 2 then return false; end if;
      if o < 2 and instr(14 downto 10) /= "00000" then
        return false;
      end if;
      if o = 2 and instr(14) = '1' then return false; end if;
      return true;
    elsif op = 16#3D# then                           -- V_I
      if o = 0 then                                  -- VSPLAT
        return instr(19 downto 15) = "00000" and w <= 3;
      elsif o >= 1 and o <= 3 then                   -- shift-imm
        return w <= 3;
      elsif o >= 8 and o <= 13 then                  -- mask ops
        if w /= 0 or instr(2 downto 0) /= "000" then
          return false;
        end if;
        if o = 13 then                               -- KMOV.X.K
          return instr(19 downto 18) = "00";
        end if;
        if instr(24 downto 23) /= "00" then return false; end if;
        if o = 11 then                               -- KNOT
          return instr(19 downto 18) = "00"
             and instr(14 downto 10) = "00000";
        elsif o = 12 then                            -- KMOV.K.X
          return true;
        else                                         -- KAND/KOR/KXOR
          return instr(19 downto 18) = "00"
             and instr(14 downto 13) = "00";
        end if;
      else
        return false;
      end if;
    else
      return false;
    end if;
  end function;

  -- Vector lane helpers for the execute unit.
  function lane_u(val : u128; i : integer; ebits : integer)
    return u64 is
    variable v : u64 := resize(shift_right(val, i * ebits), 64);
  begin
    if ebits < 64 then
      v := v and (shift_left(to_unsigned(1, 64), ebits) - 1);
    end if;
    return v;
  end function;

  function lane_s(val : u128; i : integer; ebits : integer)
    return signed is
    variable u : u64 := lane_u(val, i, ebits);
    variable s : signed(127 downto 0) := signed(resize(u, 128));
  begin
    if u(ebits - 1) = '1' then
      s := s - shift_left(to_signed(1, 128), ebits);
    end if;
    return s;
  end function;

  function with_lane(val : u128; i : integer; ebits : integer;
                     laneval : u64) return u128 is
    variable m : u128 := shift_left(to_unsigned(1, 128), ebits) - 1;
    variable r : u128 := val;
  begin
    r := r and not shift_left(m, i * ebits);
    r := r or shift_left(resize(laneval, 128) and m, i * ebits);
    return r;
  end function;

  type vec_res_t is record
    result : u128;
    flags  : unsigned(4 downto 0);
  end record;

  -- Vector execute, one lane per call (DECISIONS #36): the slow
  -- unit steps i = 0..15 over 16 cycles, accumulating res/flags,
  -- so synthesis sees ONE lane datapath instead of 16 replicated
  -- lanes (the old combinational vec_exec loop).  a/b are source
  -- slots 1/2 (128-bit), old is the destination's previous value
  -- (undisturbed/accumulate lanes), kmask the governing mask.
  -- Caller has checked VS/FS gating and vec_valid, and seeds
  -- res_in (old, or zero for VCMP/mask ops).  Scalar FP
  -- add/sub/mul/min/max/FMA also route through here as a
  -- synthetic one-lane vector op, sharing the FP datapath.
  function vec_step(instr : std_logic_vector(31 downto 0);
                    a : u128; b : u128; old : u128;
                    kmask : unsigned(15 downto 0);
                    fcsr : u64; i : integer;
                    res_in : u128;
                    flags_in : unsigned(4 downto 0))
    return vec_res_t is
    variable op     : integer := op_of(instr);
    variable w      : integer := vec_width(instr);
    variable o      : integer := vec_op(instr);
    variable ebits  : integer;
    variable lanes  : integer;
    variable fmt    : integer;
    variable rm     : integer := to_integer(fcsr(7 downto 5));
    variable ftz    : boolean := fcsr(8) = '1';
    variable r      : vec_res_t;
    variable res    : u128 := res_in;
    variable x, y   : u64;
    variable sx, sy : signed(127 downto 0);
    variable sv     : signed(127 downto 0);
    variable fa, fb, fc : fp_val_t;
    variable fres   : fp_res_t;
    variable cmp    : integer;
    variable acc    : signed(63 downto 0);
    variable isum   : integer;
    variable sh     : integer;
    variable elem   : u64;
  begin
    r.result := res_in;
    r.flags := flags_in;
    case w is
      when 0 => ebits := 8;  lanes := 16;
      when 1 => ebits := 16; lanes := 8;
      when 2 | 4 => ebits := 32; lanes := 4;
      when others => ebits := 64; lanes := 2;
    end case;
    fmt := w - 4;

    if op = 16#3A# and (o = 11 or o = 12) then       -- VCMP -> kd
        if i < lanes and kmask(i) = '1' then
          if w >= 4 then
            fa := fp_parse(fmt, fp_box(fmt, lane_u(a, i, ebits)));
            fb := fp_parse(fmt, fp_box(fmt, lane_u(b, i, ebits)));
            cmp := fp_compare(fa, fb);
            if cmp = 2 then
              if o = 12 or (fa.kind = 3 and not fa.quiet)
                 or (fb.kind = 3 and not fb.quiet) then
                r.flags := r.flags or "10000";       -- NV
              end if;
            elsif (o = 11 and cmp = 0) or (o = 12 and cmp < 0) then
              res(i) := '1';
            end if;
          elsif o = 11 then
            if lane_u(a, i, ebits) = lane_u(b, i, ebits) then
              res(i) := '1';
            end if;
          else
            if lane_s(a, i, ebits) < lane_s(b, i, ebits) then
              res(i) := '1';
            end if;
          end if;
        end if;
      r.result := res;
      return r;
    end if;

    if op = 16#3A# and o = 13 then                   -- VSHUFFLE
        if kmask(i) = '1' then
          res := with_lane(res, i, 8,
                    lane_u(a, to_integer(lane_u(b, i, 8)(3 downto 0)),
                           8));
        end if;
      r.result := res;
      return r;
    end if;

    if (op = 16#3A# and o = 14) or (op = 16#3B# and o = 4) then
        if i <= 3 and kmask(i) = '1' then            -- VDOT family
          acc := resize(lane_s(old, i, 32), 64);
          isum := 0;
          for j in 0 to 3 loop
            if op = 16#3A# then
              isum := isum
                + to_integer(signed(lane_u(a, 4 * i + j, 8)
                                    (7 downto 0)))
                * to_integer(signed(lane_u(b, 4 * i + j, 8)
                                    (7 downto 0)));
            else
              isum := isum
                + to_integer(lane_u(a, 4 * i + j, 8)(7 downto 0))
                * to_integer(signed(lane_u(b, 4 * i + j, 8)
                                    (7 downto 0)));
            end if;
          end loop;
          acc := acc + to_signed(isum, 64);
          res := with_lane(res, i, 32, unsigned(acc));
        end if;
      r.result := res;
      return r;
    end if;

    if op = 16#3B# and o = 2 then                    -- VMUL_WIDE
        if i < lanes / 2 and kmask(i) = '1' then
          sv := resize(lane_s(a, i, ebits) * lane_s(b, i, ebits),
                       128);
          res := with_lane(res, i, ebits * 2,
                           unsigned(sv(63 downto 0)));
        end if;
      r.result := res;
      return r;
    end if;

    if op = 16#3B# and o = 3 then                    -- VQMOVN
        if i <= 3 and kmask(i) = '1' then
          sv := lane_s(a, i, 32);
          sh := to_integer(lane_u(b, i, 32)(4 downto 0));
          if sh > 0 then
            sv := shift_right(sv + shift_left(to_signed(1, 128),
                                              sh - 1), sh);
          end if;
          if sv > 127 then sv := to_signed(127, 128); end if;
          if sv < -128 then sv := to_signed(-128, 128); end if;
          res := with_lane(res, i, 8, unsigned(sv(63 downto 0)));
        end if;
      r.result := res;
      return r;
    end if;

    if op = 16#3C# then                              -- V_BCAST
      if o = 0 or o = 1 then
        elem := lane_u(a, 0, ebits);
      else
        elem := lane_u(a,
                  mod_pow2(to_integer(unsigned(instr(13 downto 10))), lanes),
                  ebits);
      end if;
        if i < lanes and kmask(i) = '1' then
          res := with_lane(res, i, ebits, elem);
        end if;
      r.result := res;
      return r;
    end if;

    if op = 16#3D# then                              -- V_I
      if o >= 8 then                                 -- mask ops
        if i = 0 then
        res := (others => '0');
        case o is
          when 8 => res(15 downto 0) :=
                      a(15 downto 0) and b(15 downto 0);
          when 9 => res(15 downto 0) :=
                      a(15 downto 0) or b(15 downto 0);
          when 10 => res(15 downto 0) :=
                       a(15 downto 0) xor b(15 downto 0);
          when 11 => res(15 downto 0) := not a(15 downto 0);
          when 12 => res(15 downto 0) := a(15 downto 0);
          when others => res(15 downto 0) := a(15 downto 0);
        end case;
        end if;
        r.result := res;
        return r;
      elsif o = 0 then                               -- VSPLAT
        elem := unsigned(resize(
                  signed(instr(14 downto 10)), 64));
          if i < lanes and kmask(i) = '1' then
            res := with_lane(res, i, ebits, elem);
          end if;
        r.result := res;
        return r;
      else                                           -- shift-imm
        sh := mod_pow2(to_integer(unsigned(instr(14 downto 10))),
                       ebits);
          if i < lanes and kmask(i) = '1' then
            x := lane_u(a, i, ebits);
            if o = 1 then
              elem := shift_left(x, sh);
            elsif o = 2 then
              elem := shift_right(x, sh);
            else
              sv := shift_right(lane_s(a, i, ebits), sh);
              elem := unsigned(sv(63 downto 0));
            end if;
            res := with_lane(res, i, ebits, elem);
          end if;
        r.result := res;
        return r;
      end if;
    end if;

    -- General lane ops: V_R arithmetic/logic/shift/VFMA and
    -- V_R2 saturating/abs/not/interleave/deinterleave.
      if i < lanes and kmask(i) = '1' then
        x := lane_u(a, i, ebits);
        y := lane_u(b, i, ebits);
        sx := lane_s(a, i, ebits);
        sy := lane_s(b, i, ebits);
        elem := x;
        if op = 16#3A# then
          case o is
            when 0 | 1 | 2 | 3 | 4 =>
              if w >= 4 then
                fa := fp_parse(fmt, fp_box(fmt, x));
                fb := fp_parse(fmt, fp_box(fmt, y));
                if o <= 2 then
                  fa := fp_flush(fa, ftz);
                  fb := fp_flush(fb, ftz);
                end if;
                case o is
                  when 0 => fres := fp_addsub(fmt, fa, fb, rm, ftz);
                  when 1 =>
                    fb.sign := not fb.sign;
                    fres := fp_addsub(fmt, fa, fb, rm, ftz);
                  when 2 => fres := fp_mul(fmt, fa, fb, rm, ftz);
                  when 3 => fres := fp_minmax(fmt, fa, fb, false);
                  when others =>
                    fres := fp_minmax(fmt, fa, fb, true);
                end case;
                r.flags := r.flags or fres.flags;
                elem := fres.bits;
              elsif o = 0 then
                sv := sx + sy; elem := unsigned(sv(63 downto 0));
              elsif o = 1 then
                sv := sx - sy; elem := unsigned(sv(63 downto 0));
              elsif o = 2 then
                sv := resize(sx * sy, 128); elem := unsigned(sv(63 downto 0));
              elsif o = 3 then
                if sx < sy then elem := x; else elem := y; end if;
              else
                if sx > sy then elem := x; else elem := y; end if;
              end if;
            when 5 => elem := x and y;
            when 6 => elem := x or y;
            when 7 => elem := x xor y;
            when 8 =>
              elem := shift_left(x,
                        mod_pow2(to_integer(y(5 downto 0)), ebits));
            when 9 =>
              elem := shift_right(x,
                        mod_pow2(to_integer(y(5 downto 0)), ebits));
            when 10 =>
              sv := shift_right(sx,
                      mod_pow2(to_integer(y(5 downto 0)), ebits));
              elem := unsigned(sv(63 downto 0));
            when 15 =>                               -- VFMA
              fa := fp_flush(fp_parse(fmt, fp_box(fmt, x)), ftz);
              fb := fp_flush(fp_parse(fmt, fp_box(fmt, y)), ftz);
              fc := fp_flush(fp_parse(fmt,
                        fp_box(fmt, lane_u(old, i, ebits))), ftz);
              fres := fp_fma(fmt, fa, fb, fc, 0, rm, ftz);
              r.flags := r.flags or fres.flags;
              elem := fres.bits;
            when others => elem := x;
          end case;
        else                                         -- V_R2
          case o is
            when 0 | 1 =>                            -- saturating
              if o = 0 then sv := sx + sy; else sv := sx - sy; end if;
              if sv > shift_left(to_signed(1, 128), ebits - 1) - 1
              then
                sv := shift_left(to_signed(1, 128), ebits - 1) - 1;
              end if;
              if sv < -shift_left(to_signed(1, 128), ebits - 1) then
                sv := -shift_left(to_signed(1, 128), ebits - 1);
              end if;
              elem := unsigned(sv(63 downto 0));
            when 5 =>                                -- VABS
              if w >= 4 then
                elem := x and shift_right(
                          shift_left(to_unsigned(1, 64), ebits) - 1,
                          1);
                if ebits = 64 then
                  elem := x and x"7FFFFFFFFFFFFFFF";
                end if;
              elsif sx = -shift_left(to_signed(1, 128), ebits - 1)
              then
                elem := x;                           -- INT_MIN wraps
              elsif sx < 0 then
                sv := -sx; elem := unsigned(sv(63 downto 0));
              else
                elem := x;
              end if;
            when 6 => elem := not x;                 -- VNOT
            when 7 =>                                -- VINTERLEAVE
              if i mod 2 = 0 then
                elem := lane_u(a, i / 2, ebits);
              else
                elem := lane_u(b, i / 2, ebits);
              end if;
            when 8 =>                                -- VDEINTERLEAVE
              if i < lanes / 2 then
                elem := lane_u(a, 2 * i, ebits);
              else
                elem := lane_u(a, 2 * (i - lanes / 2) + 1, ebits);
              end if;
            when others => elem := x;
          end case;
        end if;
        res := with_lane(res, i, ebits, elem);
      end if;
    r.result := res;
    return r;
  end function;


  -- Scalar FP encoding/gate validity (ops 0x34-0x36), mirroring
  -- the golden model's trap order: FS gate, encoding, rounding
  -- mode.  Execute traps illegal immediately; valid ops go to
  -- the slow unit (DECISIONS #36).
  function fp_scalar_valid(instr : std_logic_vector(31 downto 0);
                           fcsr : u64; fs : unsigned(1 downto 0))
    return boolean is
    variable op : integer := op_of(instr);
    variable funct : integer := to_integer(unsigned(instr(9 downto 0)));
    variable fmt_v, rm_v : integer;
  begin
    if fs = "00" then
      return false;
    elsif op = 16#34# then
      fmt_v := to_integer(unsigned(instr(9 downto 7)));
      rm_v := to_integer(unsigned(instr(6 downto 4)));
      if rm_v = 7 then rm_v := to_integer(fcsr(7 downto 5)); end if;
      return fmt_v <= 1 and (funct mod 16) <= 12
        and not ((funct mod 16) = 4
                 and instr(14 downto 10) /= "00000")
        and rm_v <= 4;
    elsif op = 16#35# then
      rm_v := to_integer(fcsr(7 downto 5));
      return instr(1 downto 0) = "00" and rm_v <= 4;
    else
      rm_v := to_integer(unsigned(instr(9 downto 7)));
      if rm_v = 7 then rm_v := to_integer(fcsr(7 downto 5)); end if;
      return instr(14 downto 10) = "00000"
        and (funct mod 128) <= 23 and rm_v <= 4;
    end if;
  end function;

  -- Scalar FP compare/sign-inject/convert/move/class (the parts
  -- that do not share the vector lane datapath).  Caller checked
  -- fp_scalar_valid; add/sub/mul/min/max/FMA route through
  -- vec_step and div/sqrt iterate in the slow unit.
  function fp_scalar_misc(instr : std_logic_vector(31 downto 0);
                          opa : u64; opb : u64; fcsr : u64)
    return fp_res_t is
    variable op : integer := op_of(instr);
    variable funct : integer := to_integer(unsigned(instr(9 downto 0)));
    variable fmt_v, rm_v, cmp_v : integer;
    variable fa_v, fb_v : fp_val_t;
    variable fres_v : fp_res_t;
  begin
    fres_v.flags := (others => '0');
    fres_v.bits := (others => '0');
    if op = 16#34# then                               -- FP_R cmp/sgnj
      fmt_v := to_integer(unsigned(instr(9 downto 7)));
      fa_v := fp_parse(fmt_v, opa);
      fb_v := fp_parse(fmt_v, opb);
      if (funct mod 16) >= 7 and (funct mod 16) <= 9 then
        cmp_v := fp_compare(fa_v, fb_v);
        if cmp_v = 2 then
          if (funct mod 16) /= 7
             or (fa_v.kind = 3 and not fa_v.quiet)
             or (fb_v.kind = 3 and not fb_v.quiet) then
            fres_v.flags := "10000";                   -- NV
          end if;
        elsif ((funct mod 16) = 7 and cmp_v = 0)
              or ((funct mod 16) = 8 and cmp_v < 0)
              or ((funct mod 16) = 9 and cmp_v <= 0) then
          fres_v.bits := to_unsigned(1, 64);
        end if;
      else                                             -- FSGNJ*
        if fmt_v = 0 then
          fres_v.bits := fp_box(0, opa);
          if (funct mod 16) = 10 then
            fres_v.bits(31) := opb(31);
          elsif (funct mod 16) = 11 then
            fres_v.bits(31) := not opb(31);
          else
            fres_v.bits(31) := opa(31) xor opb(31);
          end if;
        else
          fres_v.bits := opa;
          if (funct mod 16) = 10 then
            fres_v.bits(63) := opb(63);
          elsif (funct mod 16) = 11 then
            fres_v.bits(63) := not opb(63);
          else
            fres_v.bits(63) := opa(63) xor opb(63);
          end if;
        end if;
      end if;
      return fres_v;
    end if;
    -- FP_MV convert/move/class
    rm_v := to_integer(unsigned(instr(9 downto 7)));
    if rm_v = 7 then rm_v := to_integer(fcsr(7 downto 5)); end if;
    case funct mod 128 is
      when 0 =>
        fres_v := fp_convert(0, 1, fp_parse(1, opa), rm_v,
                             fcsr(8) = '1');
      when 1 =>
        fres_v := fp_convert(1, 0, fp_parse(0, opa), rm_v,
                             fcsr(8) = '1');
      when 2 | 3 | 4 | 5 =>
        fres_v := fp_to_int(0, fp_parse(0, opa),
                            32 + 32 * ((funct mod 128 - 2) / 2),
                            (funct mod 128) mod 2 = 0, rm_v,
                            fcsr(8) = '1');
      when 6 | 7 | 8 | 9 =>
        fres_v := fp_to_int(1, fp_parse(1, opa),
                            32 + 32 * ((funct mod 128 - 6) / 2),
                            (funct mod 128) mod 2 = 0, rm_v,
                            fcsr(8) = '1');
      when 10 | 11 | 12 | 13 | 14 | 15 | 16 | 17 =>
        if (funct mod 128) <= 13 then fmt_v := 0; else fmt_v := 1; end if;
        case (funct mod 128) mod 4 is
          when 2 =>
            if opa(31) = '1' then
              fres_v := fp_round(fmt_v, '1',
                                 resize(0 - opa(31 downto 0), 64),
                                 0, false, rm_v, fcsr(8) = '1');
            else
              fres_v := fp_round(fmt_v, '0',
                                 resize(opa(31 downto 0), 64),
                                 0, false, rm_v, fcsr(8) = '1');
            end if;
          when 3 =>
            fres_v := fp_round(fmt_v, '0',
                               resize(opa(31 downto 0), 64),
                               0, false, rm_v, fcsr(8) = '1');
          when 0 =>
            if opa(63) = '1' then
              fres_v := fp_round(fmt_v, '1', 0 - opa,
                                 0, false, rm_v, fcsr(8) = '1');
            else
              fres_v := fp_round(fmt_v, '0', opa,
                                 0, false, rm_v, fcsr(8) = '1');
            end if;
          when others =>
            fres_v := fp_round(fmt_v, '0', opa,
                               0, false, rm_v, fcsr(8) = '1');
        end case;
      when 18 => fres_v.bits := sext32(opa(31 downto 0));
      when 19 => fres_v.bits := fp_box(0, opa);
      when 20 => fres_v.bits := opa;
      when 21 => fres_v.bits := opa;
      when 22 => fres_v.bits := fp_class(fp_parse(0, opa));
      when others => fres_v.bits := fp_class(fp_parse(1, opa));
    end case;
    return fres_v;
  end function;

  -- Ops that occupy the shared multi-cycle slow unit
  -- (DECISIONS #36): integer div/rem, scalar FP, vector arith.
  -- Issue select holds these while the unit is busy; illegal
  -- encodings among them simply trap a few cycles later.
  -- 12-bit serial-number comparison for ROB/IQ/LSQ sequence
  -- tags (window is 96 entries, far below the 2048 half-range):
  -- true iff a is older than b (DECISIONS #36).
  function seq_lt(a : natural range 0 to SEQ_MAX;
                  b : natural range 0 to SEQ_MAX) return boolean is
    variable d : unsigned(SEQ_W - 1 downto 0) :=
      to_unsigned(b, SEQ_W) - to_unsigned(a, SEQ_W);
  begin
    return d /= 0 and d(SEQ_W - 1) = '0';
  end function;

  function is_slow_op(instr : std_logic_vector(31 downto 0))
    return boolean is
    variable op : integer := op_of(instr);
    variable funct : integer := to_integer(unsigned(instr(9 downto 0)));
  begin
    if op = 16#00# then
      return (funct >= 14 and funct <= 17)
          or (funct >= 34 and funct <= 37)
          or (SERIAL_MUL
              and ((funct >= 10 and funct <= 13)
                   or funct = 33));
    end if;
    -- Area cut 29 Dec 2026: ALU_R3 multiply-add (op 0x11,
    -- sub-op 2) was the last combinational 64x64 multiplier in
    -- execute despite SERIAL_MUL (5 DSP in synthesis).  Route
    -- it to the serial slow multiplier; result identical,
    -- latency grows like MUL.
    if SERIAL_MUL and op = 16#11#
       and to_integer(unsigned(instr(4 downto 0))) = 2 then
      return true;
    end if;
    return (op >= 16#34# and op <= 16#36#)
        or (op >= 16#3A# and op <= 16#3D#);
  end function;

  -- Tentative destination decode for rename: 0 = none, 1 = GPR,
  -- 2 = FP/vector (v) register, 3 = mask (k) register.  An instruction that later traps may still
  -- have been renamed; its younger dependents are flushed at the
  -- trap commit, so this is safe.  Invalid FP encodings decode to
  -- no destination (they trap at execute; nothing younger commits).
  function dest_kind(instr : std_logic_vector(31 downto 0))
    return integer is
    variable op    : integer := op_of(instr);
    variable funct : integer := to_integer(unsigned(instr(9 downto 0)));
    variable mvop  : integer;
  begin
    if not INCLUDE_FP_VEC and op >= 16#30# and op <= 16#3D# then
      return 0;  -- fit4 reduced ISA: FP/vector illegal at execute
    elsif instr = x"00000000" then
      return 0;
    elsif op = 16#00# then
      if funct <= 40
         and not (is_unary(funct) and instr(14 downto 10) /= "00000") then
        return 1;
      else
        return 0;
      end if;
    elsif (op >= 16#01# and op <= 16#06#) or op = 16#0D#
          or op = 16#0A# or op = 16#0B# or op = 16#0C# then
      return 1;
    elsif (op >= 16#07# and op <= 16#09#)
          or (op >= 16#0E# and op <= 16#10#) then
      if instr(14 downto 6) = "000000000" then
        return 1;
      else
        return 0;
      end if;
    elsif op = 16#11# then
      if to_integer(unsigned(instr(4 downto 0))) <= 2 then
        return 1;
      else
        return 0;
      end if;
    elsif op = 16#30# or op = 16#31# then
      return 2;                                      -- FLW/FLD
    elsif (is_load_op(op) and op /= 16#38#)
          or op = 16#2E# or op = 16#2F# then
      return 1;
    elsif op = 16#34# then                           -- FP_R
      if to_integer(unsigned(instr(9 downto 7))) > 1
         or (funct mod 16) > 12
         or ((funct mod 16) = 4
             and instr(14 downto 10) /= "00000") then
        return 0;
      elsif (funct mod 16) >= 7 and (funct mod 16) <= 9 then
        return 1;                                    -- FEQ/FLT/FLE
      else
        return 2;
      end if;
    elsif op = 16#35# then                           -- FP_R3 (FMA)
      if instr(1 downto 0) = "00" then
        return 2;
      else
        return 0;
      end if;
    elsif op = 16#36# then                           -- FP_MV
      mvop := funct mod 128;
      if instr(14 downto 10) /= "00000" or mvop > 23 then
        return 0;
      elsif (mvop >= 2 and mvop <= 9) or mvop = 18 or mvop = 20
            or mvop = 22 or mvop = 23 then
        return 1;            -- FCVT to int, FMV.X.*, FCLASS
      else
        return 2;
      end if;
    elsif is_vec_op(op) then
      if not vec_valid(instr) then
        return 0;
      elsif op = 16#38# then
        return 2;                                    -- VLD
      elsif op = 16#39# then
        return 0;                                    -- VST
      elsif op = 16#3A# and (vec_op(instr) = 11
                             or vec_op(instr) = 12) then
        return 3;                                    -- VCMP -> kd
      elsif op = 16#3D# and vec_op(instr) >= 8 then
        if vec_op(instr) = 13 then
          return 1;                                  -- KMOV.X.K
        else
          return 3;                                  -- mask logic
        end if;
      else
        return 2;
      end if;
    elsif op >= 16#48# and op <= 16#4A# then
      if atomic_valid(instr) then
        return 1;                                    -- LR/SC/AMO
      else
        return 0;
      end if;
    elsif op >= 16#41# and op <= 16#46# then
      return 1;                                      -- CSR ops
    else
      return 0;
    end if;
  end function;

  function writes_rd(instr : std_logic_vector(31 downto 0))
    return boolean is
  begin
    return dest_kind(instr) = 1;
  end function;

  -- Simple-ALU lane (issue lane B) eligibility: same set as the
  -- Stage 2 slot-1 lane, plus integer multiply (DECISIONS #41:
  -- lane B has its own multiplier; div/rem stay on lane A's
  -- slow unit).  FP always issues on lane A.
  function is_simple_alu(instr : std_logic_vector(31 downto 0))
    return boolean is
    variable op : integer := op_of(instr);
  begin
    if not writes_rd(instr) then
      return false;
    end if;
    if op = 16#00# then
      -- div/rem functs go to lane A's slow unit (DECISIONS #36);
      -- multiply functs 10-13/33 issue on either lane (#41)
      if (SERIAL_MUL or not LANE_B_MUL)
         and ((to_integer(unsigned(instr(9 downto 0))) >= 10
               and to_integer(unsigned(instr(9 downto 0))) <= 13)
              or to_integer(unsigned(instr(9 downto 0))) = 33) then
        return false;  -- fit4: one multiplier, lane A only
      end if;
      return not ((to_integer(unsigned(instr(9 downto 0))) >= 14
                   and to_integer(unsigned(instr(9 downto 0))) <= 17)
                  or (to_integer(unsigned(instr(9 downto 0))) >= 34
                      and to_integer(unsigned(instr(9 downto 0))) <= 37));
    end if;
    return op >= 16#01# and op <= 16#10#;
  end function;

  -- Source register kind for source slot 1/2/3/4: 0 = none,
  -- 1 = GPR, 2 = FP/vector register, 3 = mask register.  Slot 2
  -- is rs2, or the rd slot for store data (integer stores read a
  -- GPR there, FSW/FSD/VST a v register).  For vector ops slot 3
  -- is the destination's old value (undisturbed/accumulate lanes,
  -- captured only when masked or accumulating, so unmasked
  -- overwrites keep no false dependence) and slot 4 is the
  -- governing mask register.
  function src_kind(instr : std_logic_vector(31 downto 0);
                    slot : integer) return integer is
    variable op    : integer := op_of(instr);
    variable funct : integer := to_integer(unsigned(instr(9 downto 0)));
    variable mvop  : integer;
  begin
    if not INCLUDE_FP_VEC and op >= 16#30# and op <= 16#3D# then
      return 0;
    elsif instr = x"00000000" then
      return 0;
    elsif op = 16#00# then
      if slot = 1 then
        return 1;
      elsif slot = 2 and not is_unary(funct) then
        return 1;
      else
        return 0;
      end if;
    elsif op = 16#11# then
      -- ALU_R3: 3 GPRs; slot 4 is not a source (area cut:
      -- was a false dependence + wasted regfile read port).
      if slot <= 3 then return 1; else return 0; end if;
    elsif op = 16#34# then                           -- FP_R
      if slot = 1 then
        return 2;
      elsif slot = 2 and (funct mod 16) /= 4 then
        return 2;                                    -- FSQRT unary
      else
        return 0;
      end if;
    elsif op = 16#35# then
      if slot <= 3 then return 2; else return 0; end if;  -- FMA
    elsif op = 16#36# then                           -- FP_MV
      if slot /= 1 then
        return 0;
      end if;
      mvop := funct mod 128;
      if (mvop >= 10 and mvop <= 17) or mvop = 19 or mvop = 21 then
        return 1;            -- FCVT from int, FMV.W.X/FMV.D.X
      elsif mvop <= 23 then
        return 2;
      else
        return 0;
      end if;
    elsif op = 16#32# or op = 16#33# then            -- FSW/FSD
      if slot = 1 then
        return 1;                                    -- base GPR
      elsif slot = 2 then
        return 2;                                    -- FP store data
      else
        return 0;
      end if;
    elsif (op >= 16#01# and op <= 16#0D#)
          or (op >= 16#0E# and op <= 16#10#)
          or (is_load_op(op) and op /= 16#38#) or op = 16#2F# then
      -- imm ALU / shifts / ADDIW / loads (incl FLW/FLD) / JALR.
      -- LUI/AUIPC/LI20 do not read rs1 architecturally.
      if slot = 1 and op /= 16#0A# and op /= 16#0B#
         and op /= 16#0C# then
        return 1;
      else
        return 0;
      end if;
    elsif op = 16#38# then                           -- VLD
      if slot = 1 then return 1;
      elsif slot = 3 and instr(2 downto 0) /= "000" then
        return 2;                                    -- old vd
      elsif slot = 4 then return 3;
      else return 0; end if;
    elsif op = 16#39# then                           -- VST
      if slot = 1 then return 1;
      elsif slot = 2 then return 2;
      elsif slot = 4 then return 3;
      else return 0; end if;
    elsif op = 16#3A# then                           -- V_R
      if slot = 1 or slot = 2 then return 2;
      elsif slot = 3 and vec_op(instr) /= 11
            and vec_op(instr) /= 12
            and (instr(2 downto 0) /= "000"
                 or vec_op(instr) = 14 or vec_op(instr) = 15) then
        return 2;                                    -- old vd
      elsif slot = 4 then return 3;
      else return 0; end if;
    elsif op = 16#3B# then                           -- V_R2
      if slot = 1 then return 2;
      elsif slot = 2 and vec_op(instr) /= 5
            and vec_op(instr) /= 6 and vec_op(instr) /= 8 then
        return 2;
      elsif slot = 3 and (instr(2 downto 0) /= "000"
                          or vec_op(instr) = 3
                          or vec_op(instr) = 4) then
        return 2;                                    -- old vd
      elsif slot = 4 then return 3;
      else return 0; end if;
    elsif op = 16#3C# then                           -- V_BCAST
      if slot = 1 then
        if vec_op(instr) = 0 then return 1; else return 2; end if;
      elsif slot = 3 and instr(2 downto 0) /= "000" then
        return 2;
      elsif slot = 4 then return 3;
      else return 0; end if;
    elsif op = 16#3D# then                           -- V_I
      if vec_op(instr) >= 8 then                     -- mask ops
        if vec_op(instr) = 12 then                   -- KMOV.K.X
          if slot = 1 then return 1; else return 0; end if;
        elsif vec_op(instr) = 11 or vec_op(instr) = 13 then
          if slot = 1 then return 3; else return 0; end if;
        else                                         -- KAND/KOR/KXOR
          if slot <= 2 then return 3; else return 0; end if;
        end if;
      elsif vec_op(instr) = 0 then                   -- VSPLAT
        if slot = 3 and instr(2 downto 0) /= "000" then
          return 2;
        elsif slot = 4 then return 3;
        else return 0; end if;
      else                                           -- shift-imm
        if slot = 1 then return 2;
        elsif slot = 3 and instr(2 downto 0) /= "000" then
          return 2;
        elsif slot = 4 then return 3;
        else return 0; end if;
      end if;
    elsif is_store_op(op) or is_branch_op(op) then
      if slot <= 2 then
        return 1;
      else
        return 0;
      end if;
    else
      return 0;   -- JAL, PREFETCH, serialising, illegal
    end if;
  end function;

begin

  assert BTB_N = 8 or BTB_N = 16 or BTB_N = 32 or BTB_N = 64
    report "f64_core: BTB_ENTRIES must be 8, 16, 32 or 64"
    severity failure;
  assert PHT_N = 64 or PHT_N = 128 or PHT_N = 256 or PHT_N = 512
    report "f64_core: PHT_ENTRIES must be 64, 128, 256 or 512"
    severity failure;
  assert CACHE_SET_N = 2 or CACHE_SET_N = 4 or CACHE_SET_N = 8 or CACHE_SET_N = 16 or CACHE_SET_N = 32
      or CACHE_SET_N = 64 or CACHE_SET_N = 128
    report "f64_core: CACHE_SETS must be 2, 4, 8, 16, 32, 64 or 128"
    severity failure;
  assert CACHE_WAYS = 1 or CACHE_WAYS = 2
    report "f64_core: CACHE_WAYS must be 1 or 2" severity failure;
  assert ISSUE_PER_CYCLE = 1 or ISSUE_PER_CYCLE = 2
    report "f64_core: ISSUE_PER_CYCLE must be 1 or 2" severity failure;
  assert DISPATCH_PER_CYCLE = 1 or DISPATCH_PER_CYCLE = 2
    report "f64_core: DISPATCH_PER_CYCLE must be 1 or 2" severity failure;
  assert COMMIT_PER_CYCLE = 1 or COMMIT_PER_CYCLE = 2
    report "f64_core: COMMIT_PER_CYCLE must be 1 or 2" severity failure;
  assert TLB_ENTRIES >= 1 and FQ_ENTRIES >= 2
    report "f64_core: TLB_ENTRIES >= 1, FQ_ENTRIES >= 2 required"
    severity failure;

  imem_addr  <= imem_addr_r;
  snoop_ack <= snoop_ack_r;
  coh_req_valid <= coh_req_valid_r;
  coh_req_write <= coh_req_write_r;
  coh_req_addr <= std_logic_vector(coh_req_addr_r);
  coh_req_id_o <= coh_req_id_r;
  coh_install_ack_o <= coh_install_ack_r;
  store_commit_valid <= store_commit_valid_r;
  store_commit_addr <= std_logic_vector(store_commit_addr_r);
  snoop_flush_valid <= snoop_flush_valid_r;
  snoop_flush_addr <= std_logic_vector(snoop_flush_addr_r);
  snoop_flush_data <= snoop_flush_data_r;
  mmio_req_o <= mmio_req_r;
  dmem_addr  <= dmem_addr_r;
  dmem_wdata <= dmem_wdata_r;
  dmem_we    <= dmem_we_r;
  dmem_re    <= dmem_re_r;
  dmem_size  <= dmem_size_r;
  mem_req_valid_o <= mem_req_valid_r;
  mem_req_write_o <= mem_req_write_r;
  mem_req_imem_o  <= mem_req_imem_r;
  dbg_pc     <= dbg_pc_r;
  dbg_halted <= dbg_halted_r;
  dbg_cause  <= dbg_cause_r;
  dbg_icache_hits   <= std_logic_vector(ic_hits_r);
  dbg_icache_misses <= std_logic_vector(ic_misses_r);
  dbg_dcache_hits   <= std_logic_vector(dc_hits_r);
  dbg_dcache_misses <= std_logic_vector(dc_misses_r);
  trace_valid <= trace_valid_r;
  trace_wide  <= trace_wide_r;
  trace_pc0   <= std_logic_vector(trace_pc0_r);
  trace_pc1   <= std_logic_vector(trace_pc1_r);
  trace_rd0   <= std_logic_vector(trace_rd0_r);
  trace_rd1   <= std_logic_vector(trace_rd1_r);
  trace_val0  <= std_logic_vector(trace_val0_r);
  trace_val1  <= std_logic_vector(trace_val1_r);
  trace_mispredict    <= trace_mispredict_r;
  trace_mispredict_pc <= std_logic_vector(trace_mispredict_pc_r);
  trace_rob_full      <= trace_rob_full_r;
  dbg_reg_data <= (others => '0') when dbg_reg_addr = "00000"
                  else std_logic_vector(
                         regs_sig(to_integer(unsigned(dbg_reg_addr))));

  ----------------------------------------------------------------------
  -- The whole machine.  State lives in process variables; each rising
  -- edge steps one cycle through the phases described in the header.
  -- Memory-port outputs are registered: an address driven at the end
  -- of cycle N is answered combinationally by the SoC during cycle
  -- N+1 and captured at the edge that ends N+1 (cache fill beats and
  -- the serialised MMIO access at commit both work this way).
  ----------------------------------------------------------------------
  core : process(clk)
    -- ROB entry.  done = ready to commit (result/trap known);
    -- result_ready = result value available for rename capture /
    -- wakeup (an MMIO load is done before its result exists).
    type rob_entry_t is record
      valid        : boolean;
      seq          : natural range 0 to SEQ_MAX;
      pc           : u64;
      instr        : std_logic_vector(31 downto 0);
      ffault       : boolean;
      rd           : natural range 0 to 31;
      write_rd     : boolean;   -- GPR destination
      write_fp     : boolean;   -- FP/vector (v) destination, rd = vd
      write_mask   : boolean;   -- mask (k) destination, rd = kd
      is_fp        : boolean;   -- FP instr (flags/FS at commit)
      is_vec       : boolean;   -- vector instr (VS Dirty at commit)
      fp_flags     : unsigned(4 downto 0);
      done         : boolean;
      result_ready : boolean;
      result       : uval;      -- GPR/FP low 64, vector full 128
      trap         : boolean;
      cause        : u64;
      tval         : u64;
      serial       : boolean;
      is_load      : boolean;
      is_store     : boolean;
      lsq          : integer range -1 to LSQ_N - 1;
      src_val      : u64;        -- serialising operand (CSR/CACHE/atomic rs1)
      src2_val     : u64;        -- atomic rs2 operand (SC/AMO)
      mmio         : boolean;    -- load/store to UART, acts at commit
      addr         : u64;
      size         : natural range 1 to 16;
      sign         : boolean;
      mem_missed   : boolean;    -- a fill was already counted for it
      pred_next    : u64;
      pred_ghr     : natural range 0 to PHT_N - 1;
      is_cond      : boolean;
    end record;
    type rob_t is array (0 to ROB_N - 1) of rob_entry_t;
    constant ROB_EMPTY : rob_entry_t :=
      (valid => false, seq => 0, pc => (others => '0'),
       instr => (others => '0'), ffault => false, rd => 0,
       write_rd => false, write_fp => false, write_mask => false,
       is_fp => false, is_vec => false,
       fp_flags => (others => '0'),
       done => false, result_ready => false,
       result => (others => '0'), trap => false,
       cause => (others => '0'), tval => (others => '0'),
       serial => false, is_load => false, is_store => false, lsq => -1,
       src_val => (others => '0'), src2_val => (others => '0'),
       mmio => false,
       addr => (others => '0'), size => 8, sign => false,
       mem_missed => false, pred_next => (others => '0'),
       pred_ghr => 0, is_cond => false);

    type iq_entry_t is record
      valid   : boolean;
      rob_idx : natural range 0 to ROB_N - 1;
      seq     : natural range 0 to SEQ_MAX;
      rdy1    : boolean; val1 : uval; tag1 : integer range -1 to ROB_N - 1;
      rdy2    : boolean; val2 : uval; tag2 : integer range -1 to ROB_N - 1;
      rdy3    : boolean; val3 : uval; tag3 : integer range -1 to ROB_N - 1;
      rdy4    : boolean; val4 : unsigned(15 downto 0);
      tag4 : integer range -1 to ROB_N - 1;
    end record;
    type iq_t is array (0 to IQ_N - 1) of iq_entry_t;
    constant IQ_EMPTY : iq_entry_t :=
      (valid => false, rob_idx => 0, seq => 0,
       rdy1 => true, val1 => (others => '0'), tag1 => -1,
       rdy2 => true, val2 => (others => '0'), tag2 => -1,
       rdy3 => true, val3 => (others => '0'), tag3 => -1,
       rdy4 => true, val4 => (others => '0'), tag4 => -1);

    type lsq_entry_t is record
      valid      : boolean;
      seq        : natural range 0 to SEQ_MAX;
      rob_idx    : natural range 0 to ROB_N - 1;
      is_store   : boolean;
      addr_known : boolean;
      addr       : u64;
      data       : uval;         -- store data (known with the address)
      size       : natural range 1 to 16;
      mask       : unsigned(15 downto 0);  -- active bytes (VST)
    end record;
    type lsq_t is array (0 to LSQ_N - 1) of lsq_entry_t;
    constant LSQ_EMPTY : lsq_entry_t :=
      (valid => false, seq => 0, rob_idx => 0, is_store => false,
       addr_known => false, addr => (others => '0'),
       data => (others => '0'), size => 8,
       mask => (others => '1'));

    type fq_entry_t is record
      pc        : u64;
      instr     : std_logic_vector(31 downto 0);
      ffault    : boolean;
      fcause    : u64;
      pred_next : u64;
      pred_ghr  : natural range 0 to PHT_N - 1;
      is_cond   : boolean;
    end record;
    type fq_t is array (0 to FQ_N - 1) of fq_entry_t;

    -- caches: CACHE_SETS x CACHE_WAYS ways x 32 B (128x2
    -- default; fit11 single top 2x1 direct-mapped).  Cached
    -- addresses are RAM (RAM_SIZE <= 256 MiB) or boot ROM
    -- (0x20000000+64KiB), so the tag is addr[29:5+idx] (#36).
    subtype tag_t is cache_tag_t;
    subtype line_t is std_logic_vector(255 downto 0);
    type tag_array_t  is array (0 to CACHE_SET_N - 1,
                                 0 to CACHE_WAYS - 1)
      of tag_t;
    type line_array_t is array (0 to CACHE_SET_N - 1,
                                 0 to CACHE_WAYS - 1)
      of line_t;
    type bit_array_t  is array (0 to CACHE_SET_N - 1,
                                 0 to CACHE_WAYS - 1)
      of boolean;
    type mesi_array_t is array (0 to CACHE_SET_N - 1,
                                 0 to CACHE_WAYS - 1)
      of unsigned(1 downto 0);  -- 0=I 1=S 2=E 3=M (C2)
    type lru_array_t  is array (0 to CACHE_SET_N - 1)
      of std_logic;

    type btb_entry_t is record
      valid  : boolean;
      -- pc[29:BTB_IDX_W+2]; 22 bits at the default 64 entries,
      -- 23 at the fit3 32 (tag grows as the index shrinks).
      tag    : unsigned(27 - BTB_IDX_W downto 0);
      target : u64;
    end record;
    type btb_t is array (0 to BTB_N - 1) of btb_entry_t;
    type pht_t is array (0 to PHT_N - 1) of unsigned(1 downto 0);

    type cache_state_t is (C_IDLE, C_IFILL, C_DWB, C_DFILL, C_CWB);

    -- Stage 5 TLBs: split I/D, 16 entries each, fully associative,
    -- round-robin replacement (mirrored in the golden model so
    -- stale-translation behaviour matches until SFENCE.VMA).
    constant TLB_N : natural := TLB_ENTRIES;
    type tlb_entry_t is record
      valid : boolean;
      vpn   : unsigned(26 downto 0);   -- VA[38:12]
      level : natural range 0 to 2;    -- 0=4 KiB 1=2 MiB 2=1 GiB
      asid  : unsigned(15 downto 0);
      ppn   : unsigned(27 downto 0);   -- PA[39:12]
      flags : unsigned(7 downto 0);    -- PTE[7:0]
    end record;
    type tlb_t is array (0 to TLB_N - 1) of tlb_entry_t;
    constant TLB_EMPTY : tlb_entry_t :=
      (valid => false, vpn => (others => '0'), level => 0,
       asid => (others => '0'), ppn => (others => '0'),
       flags => (others => '0'));

    -- architectural state
    variable regs_v     : regfile_t := (others => (others => '0'));
    variable vregs_v    : vregfile_t := (others => (others => '0'));
    type kregfile_t is array (0 to 7) of unsigned(15 downto 0);
    variable kregs_v    : kregfile_t :=
      (0 => (others => '1'), others => (others => '0'));
    variable mode_s_v   : boolean := true;
    variable fcsr_v     : u64 := (others => '0');
    variable sstatus_v  : u64 := (others => '0');
    variable sie_v      : u64 := (others => '0');
    variable stvec_v    : u64 := (others => '0');
    variable sscratch_v : u64 := (others => '0');
    variable sepc_v     : u64 := (others => '0');
    variable scause_v   : u64 := (others => '0');
    variable stval_v    : u64 := (others => '0');
    variable sip_sw_v   : boolean := false;
    variable stimecmp_v : u64 := (others => '1');
    variable ptbr_v     : u64 := (others => '0');
    variable pmpcfg_v   : u64 := (others => '0');
    variable pmpaddr_v  : pmpaddr_t := (others => (others => '0'));
    variable pmp_reg_v  : pmp_regs_t := PMP_REGS_EMPTY;
    variable cycle_v    : u64 := (others => '0');
    variable time_v     : u64 := (others => '0');
    variable instret_v  : u64 := (others => '0');
    -- LR reservation (DECISIONS #21): valid + physical line base
    -- (32-byte granule).  Architectural, updated only at commit.
    variable res_valid_v : boolean := false;
    variable res_line_v  : u64 := (others => '0');
    variable halted_v   : boolean := false;
    variable halt_pc_v  : u64 := (others => '0');
    variable cause_v    : u64 := (others => '0');

    -- microarchitectural state
    variable pc_fetch_v    : u64 := (others => '0');
    variable fq_v          : fq_t;
    variable fq_count_v    : natural range 0 to FQ_N := 0;
    variable fetch_stop_v  : boolean := false;  -- serial/fault fetched
    variable i_missed_v    : boolean := false;
    -- ROB structure-of-arrays (decomposition slice 1):
    -- one array per field instead of an array of records, so
    -- synthesis sees narrow RAM/register arrays per field
    -- rather than wide record crossbars.  Semantics identical;
    -- pack/unpack only where a whole entry is copied locally.
    type rob_valid_t is array (0 to ROB_N - 1) of boolean;
    variable rob_valid_v : rob_valid_t := (others => false);
    type rob_seq_t is array (0 to ROB_N - 1) of natural range 0 to SEQ_MAX;
    variable rob_seq_v : rob_seq_t := (others => 0);
    type rob_pc_t is array (0 to ROB_N - 1) of u64;
    variable rob_pc_v : rob_pc_t := (others => (others => '0'));
    type rob_instr_t is array (0 to ROB_N - 1) of std_logic_vector(31 downto 0);
    variable rob_instr_v : rob_instr_t := (others => (others => '0'));
    type rob_ffault_t is array (0 to ROB_N - 1) of boolean;
    variable rob_ffault_v : rob_ffault_t := (others => false);
    type rob_rd_t is array (0 to ROB_N - 1) of natural range 0 to 31;
    variable rob_rd_v : rob_rd_t := (others => 0);
    type rob_write_rd_t is array (0 to ROB_N - 1) of boolean;
    variable rob_write_rd_v : rob_write_rd_t := (others => false);
    type rob_write_fp_t is array (0 to ROB_N - 1) of boolean;
    variable rob_write_fp_v : rob_write_fp_t := (others => false);
    type rob_write_mask_t is array (0 to ROB_N - 1) of boolean;
    variable rob_write_mask_v : rob_write_mask_t := (others => false);
    type rob_is_fp_t is array (0 to ROB_N - 1) of boolean;
    variable rob_is_fp_v : rob_is_fp_t := (others => false);
    type rob_is_vec_t is array (0 to ROB_N - 1) of boolean;
    variable rob_is_vec_v : rob_is_vec_t := (others => false);
    type rob_fp_flags_t is array (0 to ROB_N - 1) of unsigned(4 downto 0);
    variable rob_fp_flags_v : rob_fp_flags_t := (others => (others => '0'));
    type rob_done_t is array (0 to ROB_N - 1) of boolean;
    variable rob_done_v : rob_done_t := (others => false);
    type rob_result_ready_t is array (0 to ROB_N - 1) of boolean;
    variable rob_result_ready_v : rob_result_ready_t := (others => false);
    type rob_result_t is array (0 to ROB_N - 1) of uval;
    variable rob_result_v : rob_result_t := (others => (others => '0'));
    type rob_trap_t is array (0 to ROB_N - 1) of boolean;
    variable rob_trap_v : rob_trap_t := (others => false);
    type rob_cause_t is array (0 to ROB_N - 1) of u64;
    variable rob_cause_v : rob_cause_t := (others => (others => '0'));
    type rob_tval_t is array (0 to ROB_N - 1) of u64;
    variable rob_tval_v : rob_tval_t := (others => (others => '0'));
    type rob_serial_t is array (0 to ROB_N - 1) of boolean;
    variable rob_serial_v : rob_serial_t := (others => false);
    type rob_is_load_t is array (0 to ROB_N - 1) of boolean;
    variable rob_is_load_v : rob_is_load_t := (others => false);
    type rob_is_store_t is array (0 to ROB_N - 1) of boolean;
    variable rob_is_store_v : rob_is_store_t := (others => false);
    type rob_lsq_t is array (0 to ROB_N - 1) of integer range -1 to LSQ_N - 1;
    variable rob_lsq_v : rob_lsq_t := (others => -1);
    type rob_src_val_t is array (0 to ROB_N - 1) of u64;
    variable rob_src_val_v : rob_src_val_t := (others => (others => '0'));
    type rob_src2_val_t is array (0 to ROB_N - 1) of u64;
    variable rob_src2_val_v : rob_src2_val_t := (others => (others => '0'));
    type rob_mmio_t is array (0 to ROB_N - 1) of boolean;
    variable rob_mmio_v : rob_mmio_t := (others => false);
    type rob_addr_t is array (0 to ROB_N - 1) of u64;
    variable rob_addr_v : rob_addr_t := (others => (others => '0'));
    type rob_size_t is array (0 to ROB_N - 1) of natural range 1 to 16;
    variable rob_size_v : rob_size_t := (others => 8);
    type rob_sign_t is array (0 to ROB_N - 1) of boolean;
    variable rob_sign_v : rob_sign_t := (others => false);
    type rob_mem_missed_t is array (0 to ROB_N - 1) of boolean;
    variable rob_mem_missed_v : rob_mem_missed_t := (others => false);
    type rob_pred_next_t is array (0 to ROB_N - 1) of u64;
    variable rob_pred_next_v : rob_pred_next_t := (others => (others => '0'));
    type rob_pred_ghr_t is array (0 to ROB_N - 1) of natural range 0 to PHT_N - 1;
    variable rob_pred_ghr_v : rob_pred_ghr_t := (others => 0);
    type rob_is_cond_t is array (0 to ROB_N - 1) of boolean;
    variable rob_is_cond_v : rob_is_cond_t := (others => false);
    variable rob_head_v    : natural range 0 to ROB_N - 1 := 0;
    variable rob_tail_v    : natural range 0 to ROB_N - 1 := 0;
    variable rob_count_v   : natural range 0 to ROB_N := 0;
    -- IQ structure-of-arrays (decomposition slice 1):
    -- one array per field instead of an array of records, so
    -- synthesis sees narrow RAM/register arrays per field
    -- rather than wide record crossbars.  Semantics identical;
    -- pack/unpack only where a whole entry is copied locally.
    type iq_valid_t is array (0 to IQ_N - 1) of boolean;
    variable iq_valid_v : iq_valid_t := (others => false);
    type iq_rob_idx_t is array (0 to IQ_N - 1) of natural range 0 to ROB_N - 1;
    variable iq_rob_idx_v : iq_rob_idx_t := (others => 0);
    type iq_seq_t is array (0 to IQ_N - 1) of natural range 0 to SEQ_MAX;
    variable iq_seq_v : iq_seq_t := (others => 0);
    -- Precomputed select flags (slice 1 of bundle): written once
    -- at dispatch, read by issue select / prefetch so neither
    -- needs a dynamic ROB read or per-entry decode.  ROB instr /
    -- is_load / is_store are immutable while the IQ entry is
    -- valid, so flags cannot go stale; consumers gate on valid.
    type iq_flag_t is array (0 to IQ_N - 1) of boolean;
    variable iq_simple_v   : iq_flag_t := (others => false);
    variable iq_slow_v     : iq_flag_t := (others => false);
    variable iq_is_load_v  : iq_flag_t := (others => false);
    variable iq_is_store_v : iq_flag_t := (others => false);
    type iq_mem_off_t is array (0 to IQ_N - 1) of signed(15 downto 0);
    variable iq_mem_off_v  : iq_mem_off_t := (others => (others => '0'));
    type iq_rdy1_t is array (0 to IQ_N - 1) of boolean;
    variable iq_rdy1_v : iq_rdy1_t := (others => true);
    type iq_val1_t is array (0 to IQ_N - 1) of uval;
    variable iq_val1_v : iq_val1_t := (others => (others => '0'));
    type iq_tag1_t is array (0 to IQ_N - 1) of integer range -1 to ROB_N - 1;
    variable iq_tag1_v : iq_tag1_t := (others => -1);
    type iq_rdy2_t is array (0 to IQ_N - 1) of boolean;
    variable iq_rdy2_v : iq_rdy2_t := (others => true);
    type iq_val2_t is array (0 to IQ_N - 1) of uval;
    variable iq_val2_v : iq_val2_t := (others => (others => '0'));
    type iq_tag2_t is array (0 to IQ_N - 1) of integer range -1 to ROB_N - 1;
    variable iq_tag2_v : iq_tag2_t := (others => -1);
    type iq_rdy3_t is array (0 to IQ_N - 1) of boolean;
    variable iq_rdy3_v : iq_rdy3_t := (others => true);
    type iq_val3_t is array (0 to IQ_N - 1) of uval;
    variable iq_val3_v : iq_val3_t := (others => (others => '0'));
    type iq_tag3_t is array (0 to IQ_N - 1) of integer range -1 to ROB_N - 1;
    variable iq_tag3_v : iq_tag3_t := (others => -1);
    type iq_rdy4_t is array (0 to IQ_N - 1) of boolean;
    variable iq_rdy4_v : iq_rdy4_t := (others => true);
    type iq_val4_t is array (0 to IQ_N - 1) of unsigned(15 downto 0);
    variable iq_val4_v : iq_val4_t := (others => (others => '0'));
    type iq_tag4_t is array (0 to IQ_N - 1) of integer range -1 to ROB_N - 1;
    variable iq_tag4_v : iq_tag4_t := (others => -1);
    -- LSQ structure-of-arrays (decomposition slice 1):
    -- one array per field instead of an array of records, so
    -- synthesis sees narrow RAM/register arrays per field
    -- rather than wide record crossbars.  Semantics identical;
    -- pack/unpack only where a whole entry is copied locally.
    type lsq_valid_t is array (0 to LSQ_N - 1) of boolean;
    variable lsq_valid_v : lsq_valid_t := (others => false);
    type lsq_seq_t is array (0 to LSQ_N - 1) of natural range 0 to SEQ_MAX;
    variable lsq_seq_v : lsq_seq_t := (others => 0);
    type lsq_rob_idx_t is array (0 to LSQ_N - 1) of natural range 0 to ROB_N - 1;
    variable lsq_rob_idx_v : lsq_rob_idx_t := (others => 0);
    type lsq_is_store_t is array (0 to LSQ_N - 1) of boolean;
    variable lsq_is_store_v : lsq_is_store_t := (others => false);
    type lsq_addr_known_t is array (0 to LSQ_N - 1) of boolean;
    variable lsq_addr_known_v : lsq_addr_known_t := (others => false);
    type lsq_addr_t is array (0 to LSQ_N - 1) of u64;
    variable lsq_addr_v : lsq_addr_t := (others => (others => '0'));
    type lsq_data_t is array (0 to LSQ_N - 1) of uval;
    variable lsq_data_v : lsq_data_t := (others => (others => '0'));
    type lsq_size_t is array (0 to LSQ_N - 1) of natural range 1 to 16;
    variable lsq_size_v : lsq_size_t := (others => 8);
    type lsq_mask_t is array (0 to LSQ_N - 1) of unsigned(15 downto 0);
    variable lsq_mask_v : lsq_mask_t := (others => (others => '1'));
    type rat_valid_t is array (0 to 31) of boolean;
    type rat_tag_t is array (0 to 31) of natural range 0 to ROB_N - 1;
    variable rat_valid_v   : rat_valid_t := (others => false);
    variable rat_tag_v     : rat_tag_t := (others => 0);
    -- Second rename table for the FP/v register file (Stage 4a):
    -- same ROB-as-rename scheme, tags share the ROB namespace.
    variable frat_valid_v  : rat_valid_t := (others => false);
    variable frat_tag_v    : rat_tag_t := (others => 0);
    -- Third rename table for the mask file (Stage 4b), k1-k7
    -- (k0 is hardwired all-ones and never renamed).
    type krat_valid_t is array (0 to 7) of boolean;
    type krat_tag_t is array (0 to 7) of natural range 0 to ROB_N - 1;
    variable krat_valid_v  : krat_valid_t := (others => false);
    variable krat_tag_v    : krat_tag_t := (others => 0);
    variable seq_next_v    : natural range 0 to SEQ_MAX := 0;
    variable serial_in_rob_v : boolean := false;

    -- Shared multi-cycle slow unit (DECISIONS #36): integer
    -- div/rem, FP div/sqrt iterate bit-by-bit; scalar FP
    -- add/sub/mul/min/max/FMA run as a synthetic one-lane vector
    -- op; vector ops step one lane per cycle.  One unit, one
    -- datapath each -- no combinational dividers, no 16-lane
    -- replication.  The IQ entry is freed at start; the ROB entry
    -- completes (result + wakeup) when the unit finishes.
    -- Flushes cancel a younger in-flight op by seq.
    -- Fit8: core-side slow shadow only.  slow_busy_v = an op is
    -- requested/running/done-pending in the slow_unit process;
    -- issue select holds slow ops while it is set, exactly as
    -- before.  All datapath state lives in slow_unit.
    variable slow_busy_v   : boolean := false;
    variable slow_rob_v    : natural range 0 to ROB_N - 1 := 0;
    variable slow_seq_v    : natural range 0 to SEQ_MAX := 0;
    variable slow_epoch_v  : boolean := false;
    variable slow_start_pending_v : boolean := false;
    variable slow_req_kind_v  : natural range 0 to 3 := 0;
    variable slow_req_instr_v : std_logic_vector(31 downto 0)
      := (others => '0');
    variable slow_req_funct_v : natural range 0 to 63 := 0;
    variable slow_req_a_v, slow_req_b_v, slow_req_c_v : u128
      := (others => '0');
    variable slow_req_kmask_v : unsigned(15 downto 0)
      := (others => '0');
    variable slow_req_fcsr_v  : u64 := (others => '0');
    variable slow_ack_req_v    : boolean := false;
    variable slow_cancel_req_v : boolean := false;
    variable slow_cancel_epoch_v : boolean := false;

    -- Result broadcast queue (DECISIONS #36): wakeup() calls during
    -- a cycle (slow finish, lane A, lane B, MMIO commit) queue
    -- here and apply_broadcasts applies them once after issue/
    -- execute, before dispatch.  One IQ wakeup array in hardware
    -- instead of one per call site.  Dependents issue next cycle,
    -- as before; dispatch capture reads ROB result_ready, so no
    -- broadcast is missed.
    type bc_tag_t is array (0 to 3) of natural range 0 to ROB_N - 1;
    type bc_val_t is array (0 to 3) of uval;
    variable bc_tag_v   : bc_tag_t := (others => 0);
    variable bc_val_v   : bc_val_t := (others => (others => '0'));
    variable bc_count_v : natural range 0 to 4 := 0;

    variable ic_tag_v   : tag_array_t;
    variable ic_byp_valid_v : boolean := false;
    variable ic_byp_set_v   : integer range 0 to CACHE_SET_N - 1 := 0;
    variable ic_byp_way_v   : integer range 0 to CACHE_WAYS - 1
      := 0;
    variable ic_byp_data_v  : dc_line_t := (others => '0');
    variable ic_wr_req_v    : boolean := false;
    -- Area cut: ic_wr_set/way/data deleted; identical to ic_byp_*.
    variable ic_valid_v : bit_array_t := (others => (others => false));
    variable ic_lru_v   : lru_array_t := (others => '0');
    variable dc_tag_v   : tag_array_t;
    -- D-cache read-port arbitration (DECISIONS #36): clients
    -- 0 walker, 1 serial head, 2 load execute, 3 store commit,
    -- 4 dirty-victim writeback.  A client that needs a line
    -- registers (client, key, set, way) and stalls/retries;
    -- the line is captured from dc_ram at the top of the next
    -- cycle (synchronous read) and consumed by the matching
    -- client, which re-checks tag/valid/dirty before using it.
    -- dc_bypass_* forwards the most recent write so a line
    -- written earlier in the consuming cycle is seen fresh.
    -- dc_wr_used_v enforces one RAM write per cycle (fill,
    -- store commit and serial AMO/SC serialise on it).
    variable dc_pend_v       : boolean := false;
    variable dc_pend_ready_v : boolean := false;
    variable dc_pend_client_v : natural range 0 to 4 := 0;
    variable dc_pend_key_v   : u64 := (others => '0');
    variable dc_pend_set_v   : natural range 0 to CACHE_SET_N - 1 := 0;
    variable dc_pend_way_v   : natural range 0 to CACHE_WAYS - 1
      := 0;
    variable dc_rd_data_v    : line_t := (others => '0');
    variable dc_bypass_valid_v : boolean := false;
    variable dc_bypass_set_v : natural range 0 to CACHE_SET_N - 1 := 0;
    variable dc_bypass_way_v : natural range 0 to CACHE_WAYS - 1
      := 0;
    variable dc_bypass_data_v : line_t := (others => '0');
    variable dc_wr_used_v    : boolean := false;
    variable dc_wr_req_v     : boolean := false;
    -- Area cut: dc_wr_set/way/data deleted; identical to dc_bypass_*.
    variable dc_valid_v : bit_array_t := (others => (others => false));
    variable dc_dirty_v : bit_array_t := (others => (others => false));
    variable dc_mesi_v : mesi_array_t := (others => (others => "00"));
    variable fsm_mesi_v : natural range 0 to 3 := 1;
    variable dc_lru_v   : lru_array_t := (others => '0');
    variable ic_hits_v, ic_misses_v : u64 := (others => '0');
    variable dc_hits_v, dc_misses_v : u64 := (others => '0');
    -- Performance counters (#38); ic/dc misses above double as
    -- the 0xC06/0xC07 event counters.
    variable perf_rob_full_v  : u64 := (others => '0');
    variable perf_iq_full_v   : u64 := (others => '0');
    variable perf_lsq_full_v  : u64 := (others => '0');
    variable perf_mispred_v   : u64 := (others => '0');
    variable perf_fetch_bub_v : u64 := (others => '0');
    variable perf_slow_busy_v : u64 := (others => '0');

    variable cstate_v   : cache_state_t := C_IDLE;
    variable beat_v     : natural range 0 to 7 := 0;
    variable fsm_set_v  : natural range 0 to CACHE_SET_N - 1 := 0;
    variable fsm_way_v  : natural range 0 to CACHE_WAYS - 1 := 0;
    variable fsm_tag_v  : tag_t := (others => '0');
    variable fsm_addr_v : u64 := (others => '0');
    variable fill_line_v: line_t := (others => '0');
    variable wb_addr_v  : u64 := (others => '0');
    variable wb_line_v  : line_t := (others => '0');
    variable cwb_op_v   : natural range 0 to 3 := 0;

    variable btb_v : btb_t := (others => (valid => false,
                                           tag => (others => '0'),
                                           target => (others => '0')));
    variable pht_v : pht_t := (others => "10");  -- weakly taken (loops)
    variable ghr_v : natural range 0 to PHT_N - 1 := 0;

    -- serialised MMIO access in flight (port driven last cycle,
    -- captured and committed at this edge)
    variable mmio_inflight_v : boolean := false;
    -- Which client the dmem port was driven for last cycle
    -- (0 none, 1 MMIO, 2 writeback, 3 D-fill): a fill/writeback
    -- beat may only advance if the port actually carried it.
    -- MMIO has port priority, and a load miss can start a fill
    -- in the same cycle an MMIO access is inflight; without this
    -- the fill's beat 0 sampled the MMIO read data.
    variable port_owner_v : natural := 0;
    variable mmio_addr_v  : u64 := (others => '0');
    variable mmio_wdata_v : u64 := (others => '0');
    variable mmio_we_v    : boolean := false;
    variable mmio_size_v  : natural range 1 to 16 := 8;

    -- Stage 5 paging state.  One hardware walk at a time; the
    -- requester (fetch / load-store execute / serial CACHE) stalls
    -- and retries, consuming walk_done_v.  Flushes cancel the walk.
    variable itlb_v : tlb_t := (others => TLB_EMPTY);
    variable dtlb_v : tlb_t := (others => TLB_EMPTY);
    variable itlb_rr_v : natural range 0 to TLB_N - 1 := 0;
    variable dtlb_rr_v : natural range 0 to TLB_N - 1 := 0;
    variable walk_active_v : boolean := false;
    variable walk_done_v   : boolean := false;
    variable walk_fault_v  : boolean := false;
    variable walk_kind_v   : natural range 0 to 3 := 0;
    variable walk_va_v     : u64 := (others => '0');
    variable walk_pa_v     : u64 := (others => '0');
    variable walk_level_v  : natural range 0 to 2 := 2;
    variable walk_table_v  : u64 := (others => '0');  -- table PA
    variable walk_asid_v   : unsigned(15 downto 0) := (others => '0');

    -- Commit-trace slots for this cycle (max 2 commits/cycle by
    -- construction: commit loop bound + MMIO completion sets
    -- committed_v := 2).  Cleared at the top of each active cycle,
    -- driven onto the registered trace ports in phase H.
    variable trace_count_v : natural range 0 to 2 := 0;
    variable trace_wide_v  : std_logic_vector(1 downto 0) := "00";
    variable trace_pc0_v, trace_pc1_v : u64 := (others => '0');
    variable trace_rd0_v, trace_rd1_v : integer range -1 to 71 := -1;
    variable trace_val0_v, trace_val1_v : u128 := (others => '0');
    variable trace_mispredict_v : boolean := false;
    variable trace_mispredict_pc_v : u64 := (others => '0');
    variable trace_rob_full_v : boolean := false;
    variable store_commit_valid_v : boolean := false;
    variable store_commit_addr_v : u64 := (others => '0');
    variable snoop_flush_valid_v : boolean := false;
    variable snoop_flush_addr_v : u64 := (others => '0');
    variable snoop_flush_data_v : std_logic_vector(255 downto 0)
      := (others => '0');
    variable snoop_pending_v : boolean := false;
    variable snoop_pending_addr_v : u64 := (others => '0');
    variable snoop_pending_share_v : boolean := false;
    variable snoop_ack_v : boolean := false;
    -- C2 grant token: fabric grant captured, consumed by the
    -- fill/store/atomic that requested it.  A snoop to the same
    -- line before consumption cancels it (pending-install race).
    variable coh_token_valid_v : boolean := false;
    variable coh_token_write_v : boolean := false;
    variable coh_token_addr_v : u64 := (others => '0');
    variable coh_token_state_v : natural range 0 to 3 := 1;
    variable coh_req_valid_v : boolean := false;
    variable coh_req_write_v : boolean := false;
    variable coh_req_addr_v : u64 := (others => '0');
    variable coh_req_id_v : boolean := false;
    variable coh_install_ack_v : boolean := false;
    variable coh_req_spec_v : boolean := false;
    variable coh_token_spec_v : boolean := false;
    variable mmio_req_v : boolean := false;

    procedure rob_store(idx : natural; e : rob_entry_t) is
    begin
      rob_valid_v(idx) := e.valid;
      rob_seq_v(idx) := e.seq;
      rob_pc_v(idx) := e.pc;
      rob_instr_v(idx) := e.instr;
      rob_ffault_v(idx) := e.ffault;
      rob_rd_v(idx) := e.rd;
      rob_write_rd_v(idx) := e.write_rd;
      rob_write_fp_v(idx) := e.write_fp;
      rob_write_mask_v(idx) := e.write_mask;
      rob_is_fp_v(idx) := e.is_fp;
      rob_is_vec_v(idx) := e.is_vec;
      rob_fp_flags_v(idx) := e.fp_flags;
      rob_done_v(idx) := e.done;
      rob_result_ready_v(idx) := e.result_ready;
      rob_result_v(idx) := e.result;
      rob_trap_v(idx) := e.trap;
      rob_cause_v(idx) := e.cause;
      rob_tval_v(idx) := e.tval;
      rob_serial_v(idx) := e.serial;
      rob_is_load_v(idx) := e.is_load;
      rob_is_store_v(idx) := e.is_store;
      rob_lsq_v(idx) := e.lsq;
      rob_src_val_v(idx) := e.src_val;
      rob_src2_val_v(idx) := e.src2_val;
      rob_mmio_v(idx) := e.mmio;
      rob_addr_v(idx) := e.addr;
      rob_size_v(idx) := e.size;
      rob_sign_v(idx) := e.sign;
      rob_mem_missed_v(idx) := e.mem_missed;
      rob_pred_next_v(idx) := e.pred_next;
      rob_pred_ghr_v(idx) := e.pred_ghr;
      rob_is_cond_v(idx) := e.is_cond;
    end procedure;
    impure function rob_load(idx : natural) return rob_entry_t is
      variable e : rob_entry_t;
    begin
      e.valid := rob_valid_v(idx);
      e.seq := rob_seq_v(idx);
      e.pc := rob_pc_v(idx);
      e.instr := rob_instr_v(idx);
      e.ffault := rob_ffault_v(idx);
      e.rd := rob_rd_v(idx);
      e.write_rd := rob_write_rd_v(idx);
      e.write_fp := rob_write_fp_v(idx);
      e.write_mask := rob_write_mask_v(idx);
      e.is_fp := rob_is_fp_v(idx);
      e.is_vec := rob_is_vec_v(idx);
      e.fp_flags := rob_fp_flags_v(idx);
      e.done := rob_done_v(idx);
      e.result_ready := rob_result_ready_v(idx);
      e.result := rob_result_v(idx);
      e.trap := rob_trap_v(idx);
      e.cause := rob_cause_v(idx);
      e.tval := rob_tval_v(idx);
      e.serial := rob_serial_v(idx);
      e.is_load := rob_is_load_v(idx);
      e.is_store := rob_is_store_v(idx);
      e.lsq := rob_lsq_v(idx);
      e.src_val := rob_src_val_v(idx);
      e.src2_val := rob_src2_val_v(idx);
      e.mmio := rob_mmio_v(idx);
      e.addr := rob_addr_v(idx);
      e.size := rob_size_v(idx);
      e.sign := rob_sign_v(idx);
      e.mem_missed := rob_mem_missed_v(idx);
      e.pred_next := rob_pred_next_v(idx);
      e.pred_ghr := rob_pred_ghr_v(idx);
      e.is_cond := rob_is_cond_v(idx);
      return e;
    end function;
    -- Single writeback point per entry (slice 3): callers build
    -- a local record and store once, instead of many dynamic
    -- field writes scattered through dispatch.
    procedure iq_store(idx : natural; q : iq_entry_t) is
    begin
      iq_valid_v(idx) := q.valid;
      iq_rob_idx_v(idx) := q.rob_idx;
      iq_seq_v(idx) := q.seq;
      iq_rdy1_v(idx) := q.rdy1;
      iq_val1_v(idx) := q.val1;
      iq_tag1_v(idx) := q.tag1;
      iq_rdy2_v(idx) := q.rdy2;
      iq_val2_v(idx) := q.val2;
      iq_tag2_v(idx) := q.tag2;
      iq_rdy3_v(idx) := q.rdy3;
      iq_val3_v(idx) := q.val3;
      iq_tag3_v(idx) := q.tag3;
      iq_rdy4_v(idx) := q.rdy4;
      iq_val4_v(idx) := q.val4;
      iq_tag4_v(idx) := q.tag4;
    end procedure;
    procedure iq_clear(idx : natural) is
    begin
      iq_store(idx, IQ_EMPTY);
      iq_simple_v(idx) := false;
      iq_slow_v(idx) := false;
      iq_is_load_v(idx) := false;
      iq_is_store_v(idx) := false;
      iq_mem_off_v(idx) := (others => '0');
    end procedure;
    impure function iq_load(idx : natural) return iq_entry_t is
      variable e : iq_entry_t;
    begin
      e.valid := iq_valid_v(idx);
      e.rob_idx := iq_rob_idx_v(idx);
      e.seq := iq_seq_v(idx);
      e.rdy1 := iq_rdy1_v(idx);
      e.val1 := iq_val1_v(idx);
      e.tag1 := iq_tag1_v(idx);
      e.rdy2 := iq_rdy2_v(idx);
      e.val2 := iq_val2_v(idx);
      e.tag2 := iq_tag2_v(idx);
      e.rdy3 := iq_rdy3_v(idx);
      e.val3 := iq_val3_v(idx);
      e.tag3 := iq_tag3_v(idx);
      e.rdy4 := iq_rdy4_v(idx);
      e.val4 := iq_val4_v(idx);
      e.tag4 := iq_tag4_v(idx);
      return e;
    end function;
    procedure lsq_store(idx : natural; l : lsq_entry_t) is
    begin
      lsq_valid_v(idx) := l.valid;
      lsq_seq_v(idx) := l.seq;
      lsq_rob_idx_v(idx) := l.rob_idx;
      lsq_is_store_v(idx) := l.is_store;
      lsq_addr_known_v(idx) := l.addr_known;
      lsq_addr_v(idx) := l.addr;
      lsq_data_v(idx) := l.data;
      lsq_size_v(idx) := l.size;
      lsq_mask_v(idx) := l.mask;
    end procedure;
    procedure lsq_clear(idx : natural) is
    begin
      lsq_store(idx, LSQ_EMPTY);
    end procedure;
    impure function lsq_load(idx : natural) return lsq_entry_t is
      variable e : lsq_entry_t;
    begin
      e.valid := lsq_valid_v(idx);
      e.seq := lsq_seq_v(idx);
      e.rob_idx := lsq_rob_idx_v(idx);
      e.is_store := lsq_is_store_v(idx);
      e.addr_known := lsq_addr_known_v(idx);
      e.addr := lsq_addr_v(idx);
      e.data := lsq_data_v(idx);
      e.size := lsq_size_v(idx);
      e.mask := lsq_mask_v(idx);
      return e;
    end function;

    ----------------------------------------------------------------
    -- procedures (access the process variables above)
    ----------------------------------------------------------------
    procedure trace_commit(pc : u64; rd : integer; value : u64) is
    begin
      if not TRACE_ENABLE then
        null;
      elsif trace_count_v = 0 then
        trace_pc0_v := pc; trace_rd0_v := rd;
        trace_val0_v := resize(value, 128); trace_wide_v(0) := '0';
        trace_count_v := 1;
      elsif trace_count_v = 1 then
        trace_pc1_v := pc; trace_rd1_v := rd;
        trace_val1_v := resize(value, 128); trace_wide_v(1) := '0';
        trace_count_v := 2;
      end if;
    end procedure;

    procedure trace_commit128(pc : u64; rd : integer; value : u128) is
    begin
      if not TRACE_ENABLE then
        null;
      elsif trace_count_v = 0 then
        trace_pc0_v := pc; trace_rd0_v := rd;
        trace_val0_v := value; trace_wide_v(0) := '1';
        trace_count_v := 1;
      elsif trace_count_v = 1 then
        trace_pc1_v := pc; trace_rd1_v := rd;
        trace_val1_v := value; trace_wide_v(1) := '1';
        trace_count_v := 2;
      end if;
    end procedure;

    -- Rebuild the RAT from the surviving ROB (oldest to youngest, so
    -- the youngest writer of each register wins).  Used after a
    -- mispredict flush; a full flush simply clears it.
    procedure rebuild_rat is
      variable idx : natural;
    begin
      rat_valid_v := (others => false);
      frat_valid_v := (others => false);
      krat_valid_v := (others => false);
      for i in 0 to ROB_N - 1 loop
        if i < rob_count_v then
          idx := rob_wrap(rob_head_v + i);
          if rob_write_rd_v(idx) and rob_rd_v(idx) /= 0 then
            rat_valid_v(rob_rd_v(idx)) := true;
            rat_tag_v(rob_rd_v(idx)) := idx;
          end if;
          if rob_write_fp_v(idx) then
            frat_valid_v(rob_rd_v(idx)) := true;
            frat_tag_v(rob_rd_v(idx)) := idx;
          end if;
          if rob_write_mask_v(idx) and rob_rd_v(idx) /= 0 then
            krat_valid_v(rob_rd_v(idx)) := true;
            krat_tag_v(rob_rd_v(idx)) := idx;
          end if;
        end if;
      end loop;
    end procedure;

    procedure flush_all is
    begin
      rob_count_v := 0;
      rob_head_v := 0;
      rob_tail_v := 0;
      for i in 0 to ROB_N - 1 loop rob_valid_v(i) := false; end loop;
      for i in 0 to IQ_N - 1 loop iq_valid_v(i) := false; end loop;
      for i in 0 to LSQ_N - 1 loop lsq_valid_v(i) := false; end loop;
      fq_count_v := 0;
      rat_valid_v := (others => false);
      frat_valid_v := (others => false);
      krat_valid_v := (others => false);
      serial_in_rob_v := false;
      if slow_busy_v then
        slow_cancel_req_v := true;
        slow_cancel_epoch_v := slow_epoch_v;
      end if;
      slow_busy_v := false;
      slow_start_pending_v := false;
      fetch_stop_v := false;
      i_missed_v := false;
      walk_active_v := false;
      walk_done_v := false;
      dc_pend_v := false;
      dc_pend_ready_v := false;
    end procedure;

    -- Flush everything younger than the ROB entry at keep_idx (the
    -- resolving branch/jump itself survives), restore rename state,
    -- and redirect fetch.  Younger stores never wrote memory, younger
    -- MMIO/CSR/CACHE never acted (serialised at commit), so this is
    -- architecturally invisible.
    procedure flush_younger(keep_idx : natural; redirect : u64) is
      variable keep_seq : natural range 0 to SEQ_MAX := rob_seq_v(keep_idx);
      variable n : natural := 0;
    begin
      for i in 0 to ROB_N - 1 loop
        if i < rob_count_v
           and not seq_lt(keep_seq,
                          rob_seq_v(rob_wrap(rob_head_v + i))) then
          n := i + 1;
        end if;
      end loop;
      rob_count_v := n;
      rob_tail_v := rob_wrap(rob_head_v + n);
      for i in 0 to IQ_N - 1 loop
        if iq_valid_v(i) and seq_lt(keep_seq, iq_seq_v(i)) then
          iq_valid_v(i) := false;
        end if;
      end loop;
      for i in 0 to LSQ_N - 1 loop
        if lsq_valid_v(i) and seq_lt(keep_seq, lsq_seq_v(i)) then
          lsq_valid_v(i) := false;
        end if;
      end loop;
      fq_count_v := 0;
      fetch_stop_v := false;
      i_missed_v := false;
      if coh_token_valid_v and coh_token_spec_v then
        coh_token_valid_v := false;
        coh_install_ack_v := true;
      end if;
      if coh_req_valid_v and coh_req_spec_v then
        coh_req_valid_v := false;
        coh_install_ack_v := true;
      end if;
      walk_active_v := false;
      walk_done_v := false;
      -- Cancel a pending D-cache read whose requester is gone:
      -- walker (cancelled above), dirty-victim (fill not yet
      -- started; a surviving requester retries), or a flushed
      -- younger load.  Serial/store-commit requesters are at
      -- the commit head, older than the branch, and survive.
      if dc_pend_v and (dc_pend_client_v = 0
                        or dc_pend_client_v = 4
                        or (dc_pend_client_v = 2
                            and seq_lt(keep_seq,
                                       to_integer(
                                         dc_pend_key_v(11 downto 0))))) then
        dc_pend_v := false;
        dc_pend_ready_v := false;
      end if;
      if slow_busy_v and seq_lt(keep_seq, slow_seq_v) then
        slow_cancel_req_v := true;     -- flushed speculative op
        slow_cancel_epoch_v := slow_epoch_v;
        slow_busy_v := false;
        slow_start_pending_v := false;
      end if;
      serial_in_rob_v := false;
      for i in 0 to ROB_N - 1 loop
        if i < rob_count_v
           and rob_serial_v(rob_wrap(rob_head_v + i)) then
          serial_in_rob_v := true;
        end if;
      end loop;
      rebuild_rat;
      pc_fetch_v := redirect;
    end procedure;

    -- Result broadcast: queue tag/value for apply_broadcasts.
    procedure wakeup(tag : natural; value : uval) is
    begin
      if bc_count_v < 4 then
        bc_tag_v(bc_count_v) := tag;
        bc_val_v(bc_count_v) := value;
        bc_count_v := bc_count_v + 1;
      end if;
    end procedure;

    -- Wake every IQ source waiting on a queued broadcast tag.
    -- Slice 5: entry-outer, snapshot once, apply broadcasts to
    -- the local in queue order (mutated rdy checked, so a later
    -- duplicate tag does not overwrite), write rdy/val back once.
    procedure apply_broadcasts is
      variable q     : iq_entry_t;
      variable dirty : boolean;
    begin
      for i in 0 to IQ_N - 1 loop
        if iq_valid_v(i) then
          q := iq_load(i);
          dirty := false;
          for b in 0 to 3 loop
            if b < bc_count_v then
              if not q.rdy1 and q.tag1 = bc_tag_v(b) then
                q.rdy1 := true; q.val1 := bc_val_v(b); dirty := true;
              end if;
              if not q.rdy2 and q.tag2 = bc_tag_v(b) then
                q.rdy2 := true; q.val2 := bc_val_v(b); dirty := true;
              end if;
              if not q.rdy3 and q.tag3 = bc_tag_v(b) then
                q.rdy3 := true; q.val3 := bc_val_v(b); dirty := true;
              end if;
              if not q.rdy4 and q.tag4 = bc_tag_v(b) then
                q.rdy4 := true; q.val4 := bc_val_v(b)(15 downto 0);
                dirty := true;
              end if;
            end if;
          end loop;
          if dirty then
            iq_rdy1_v(i) := q.rdy1; iq_val1_v(i) := q.val1;
            iq_rdy2_v(i) := q.rdy2; iq_val2_v(i) := q.val2;
            iq_rdy3_v(i) := q.rdy3; iq_val3_v(i) := q.val3;
            iq_rdy4_v(i) := q.rdy4; iq_val4_v(i) := q.val4;
          end if;
        end if;
      end loop;
      bc_count_v := 0;
    end procedure;

    -- Cache lookup shared shape for I and D (which = 0 I, 1 D).
    procedure cache_lookup(which : integer; addr : u64;
                           hit : out boolean; way : out natural;
                           victim : out natural; set : out natural) is
      variable s : natural := cache_set(addr);
    begin
      set := s;
      hit := false; way := 0;
      -- Fit11: CACHE_WAYS=1 is direct-mapped; the way-1 arms
      -- are constant-folded out, victim is always way 0.
      if which = 0 then
        if ic_valid_v(s, 0) and ic_tag_v(s, 0) = cache_tag(addr) then
          hit := true; way := 0;
        elsif CACHE_WAYS = 2 and ic_valid_v(s, 1)
              and ic_tag_v(s, 1) = cache_tag(addr) then
          hit := true; way := 1;
        end if;
        if not ic_valid_v(s, 0) then victim := 0;
        elsif CACHE_WAYS = 2 and not ic_valid_v(s, 1) then
          victim := 1;
        elsif CACHE_WAYS = 2 and ic_lru_v(s) = '1' then
          victim := 1;
        else victim := 0; end if;
      else
        if dc_valid_v(s, 0) and dc_tag_v(s, 0) = cache_tag(addr) then
          hit := true; way := 0;
        elsif CACHE_WAYS = 2 and dc_valid_v(s, 1)
              and dc_tag_v(s, 1) = cache_tag(addr) then
          hit := true; way := 1;
        end if;
        if not dc_valid_v(s, 0) then victim := 0;
        elsif CACHE_WAYS = 2 and not dc_valid_v(s, 1) then
          victim := 1;
        elsif CACHE_WAYS = 2 and dc_lru_v(s) = '1' then
          victim := 1;
        else victim := 0; end if;
      end if;
    end procedure;

    -- Request/consume the single D-cache read port.  ready is
    -- true only for the registered client/key/set/way once the
    -- synchronous capture has landed; otherwise the request is
    -- registered (if the port is free) and the caller stalls
    -- and retries next cycle, as every client already does
    -- for fills and walks.
    procedure dc_read_req(client : natural; key : u64;
                          set : natural; way : natural;
                          ready : out boolean;
                          data : out line_t) is
    begin
      ready := false;
      data := (others => '0');
      if dc_pend_v and dc_pend_ready_v
         and dc_pend_client_v = client and dc_pend_key_v = key
         and dc_pend_set_v = set and dc_pend_way_v = way then
        if dc_bypass_valid_v and dc_bypass_set_v = set
           and dc_bypass_way_v = way then
          data := dc_bypass_data_v;
        else
          data := dc_rd_data_v;
        end if;
        dc_pend_v := false;
        dc_pend_ready_v := false;
        ready := true;
      elsif not dc_pend_v then
        dc_pend_v := true;
        dc_pend_ready_v := false;
        dc_pend_client_v := client;
        dc_pend_key_v := key;
        dc_pend_set_v := set;
        dc_pend_way_v := way;
      end if;
    end procedure;

    -- Drop a stale pending request (context changed under it:
    -- hit became miss, dirty became clean, and so on).
    procedure dc_read_cancel(client : natural; key : u64) is
    begin
      if dc_pend_v and dc_pend_client_v = client
         and dc_pend_key_v = key then
        dc_pend_v := false;
        dc_pend_ready_v := false;
      end if;
    end procedure;

    -- The single D-cache RAM write port.  Callers check
    -- dc_wr_used_v first and stall if it is already taken
    -- this cycle.  The write itself is registered here and
    -- applied at the single dc_ram assignment site in phase
    -- H, so synthesis sees one write port (multiple call
    -- sites assigning the RAM directly defeat RAM inference
    -- in GHDL, measured: 64-Kibit flattened register).
    procedure dc_write(set : natural; way : natural;
                       data : line_t) is
    begin
      dc_wr_req_v := true;
      dc_bypass_valid_v := true;
      dc_bypass_set_v := set;
      dc_bypass_way_v := way;
      dc_bypass_data_v := data;
      dc_wr_used_v := true;
    end procedure;

    -- Start a D-cache fill (dirty victim written back first).
    -- started is false while the dirty-victim line read is
    -- queued on the read port; the caller stalls and retries.
    procedure coh_acquire(addr : u64; write : boolean;
                          ready : out boolean;
                          state : out natural;
                          spec : boolean := false) is
    begin
      ready := true; state := 1;
      if write then state := 3; end if;
      if not COHERENT then
        return;
      end if;
      if coh_token_valid_v
         and shift_right(coh_token_addr_v, 5)
             = shift_right(addr, 5)
         and (coh_token_write_v or not write) then
        state := coh_token_state_v;
        return;
      end if;
      ready := false;
      if not coh_req_valid_v then
        coh_req_valid_v := true;
        coh_req_write_v := write;
        coh_req_addr_v := shift_left(shift_right(addr, 5), 5);
        coh_req_id_v := not coh_req_id_v;
        coh_req_spec_v := spec;
      end if;
    end procedure;

    procedure coh_consume is
    begin
      coh_token_valid_v := false;
    end procedure;

    procedure coh_installed is
    begin
      coh_token_valid_v := false;
      coh_install_ack_v := true;
    end procedure;

    procedure start_dfill(addr : u64; set : natural;
                          victim : natural;
                          started : out boolean;
                          write_intent : boolean := false;
                          spec : boolean := false) is
      variable rd_ready : boolean;
      variable rd_data : line_t;
      variable coh_ready : boolean;
      variable coh_state : natural;
    begin
      started := false;
      coh_acquire(addr, write_intent, coh_ready, coh_state, spec);
      if not coh_ready then
        return;
      end if;
      if dc_valid_v(set, victim) and dc_dirty_v(set, victim) then
        dc_read_req(4, addr, set, victim, rd_ready, rd_data);
        if not rd_ready then
          return;
        end if;
        wb_addr_v := resize(dc_tag_v(set, victim)
                     & to_unsigned(set, CACHE_IDX_W) & "00000", 64);
        wb_line_v := rd_data;
        cstate_v := C_DWB;
      else
        dc_read_cancel(4, addr);
        cstate_v := C_DFILL;
      end if;
      fsm_set_v := set;
      fsm_way_v := victim;
      fsm_tag_v := cache_tag(addr);
      fsm_addr_v := shift_left(shift_right(addr, 5), 5);
      fsm_mesi_v := coh_state;
      beat_v := 0;
      started := true;
      coh_consume;
    end procedure;

    -- C2 snoop processing, shared by running and halted cores
    -- (a halted hart must still ack/flush or peers deadlock).
    procedure coh_process_snoop is
      variable set_i : natural;
    begin
      if snoop_valid = '1' then
        snoop_pending_v := true;
        snoop_pending_addr_v := unsigned(snoop_addr);
        snoop_pending_share_v := snoop_share = '1';
      end if;
      if not snoop_pending_v then
        return;
      end if;
      -- Defer only while a dirty writeback for the snooped
      -- line is in flight (aborting it would lose data); a
      -- pending fill for the line is cancelled instead.
      if (cstate_v = C_DWB or cstate_v = C_CWB)
         and shift_right(fsm_addr_v, 5)
             = shift_right(snoop_pending_addr_v, 5) then
        return;
      end if;
      snoop_pending_v := false;
      snoop_ack_v := true;
      set_i := cache_set(snoop_pending_addr_v);
      if coh_token_valid_v
         and shift_right(coh_token_addr_v, 5)
             = shift_right(snoop_pending_addr_v, 5) then
        coh_token_valid_v := false;
      end if;
      if (cstate_v = C_DFILL or cstate_v = C_IFILL)
         and shift_right(fsm_addr_v, 5)
             = shift_right(snoop_pending_addr_v, 5) then
        cstate_v := C_IDLE; beat_v := 0;
      end if;
      if not snoop_pending_share_v and res_valid_v
         and shift_right(res_line_v, 5)
             = shift_right(snoop_pending_addr_v, 5) then
        res_valid_v := false;
      end if;
      for way_i in 0 to CACHE_WAYS - 1 loop
        if not snoop_pending_share_v
           and ic_valid_v(set_i, way_i)
           and ic_tag_v(set_i, way_i)
               = cache_tag(snoop_pending_addr_v) then
          ic_valid_v(set_i, way_i) := false;
        end if;
        if dc_valid_v(set_i, way_i)
           and dc_tag_v(set_i, way_i)
               = cache_tag(snoop_pending_addr_v) then
          if dc_mesi_v(set_i, way_i) = 3
             or dc_dirty_v(set_i, way_i) then
            snoop_flush_valid_v := true;
            snoop_flush_addr_v :=
              snoop_pending_addr_v(63 downto 5) & "00000";
            if dc_bypass_valid_v
               and dc_bypass_set_v = set_i
               and dc_bypass_way_v = way_i then
              snoop_flush_data_v := dc_bypass_data_v;
            else
              snoop_flush_data_v :=
                dc_ram(set_i * CACHE_WAYS + way_i);
            end if;
          end if;
          if snoop_pending_share_v then
            if dc_mesi_v(set_i, way_i) = 3
               or dc_mesi_v(set_i, way_i) = 2 then
              dc_mesi_v(set_i, way_i) := "01";
            end if;
            dc_dirty_v(set_i, way_i) := false;
          else
            dc_valid_v(set_i, way_i) := false;
            dc_dirty_v(set_i, way_i) := false;
            dc_mesi_v(set_i, way_i) := "00";
          end if;
        end if;
      end loop;
    end procedure;

    procedure tlb_flush is
    begin
      itlb_v := (others => TLB_EMPTY);
      dtlb_v := (others => TLB_EMPTY);
      itlb_rr_v := 0;
      dtlb_rr_v := 0;
      walk_active_v := false;
      walk_done_v := false;
    end procedure;

    -- Translation request (Stage 5).  status: 0 = pa valid,
    -- 1 = page fault, 2 = stall (walk started / in flight / done
    -- for another requester; retry next cycle).  Paging off is the
    -- identity in both modes.  Only a successful walk installs a
    -- TLB entry, so fixing a PTE after a permission/A/D fault
    -- retries cleanly without SFENCE.VMA (DECISIONS #16).
    procedure translate_req(kind : integer; va : u64; tlb : in tlb_t;
                            status : out integer; pa : out u64) is
      variable ent : tlb_entry_t;
      variable sel : tlb_entry_t;
      variable sel_valid : boolean;
      variable diff : unsigned(26 downto 0);
      variable pa40 : unsigned(39 downto 0);
    begin
      status := 0;
      pa := va;
      if not INCLUDE_PAGING then
        return;               -- fit9: identity, walker/TLB dead
      end if;
      if ptbr_v(63) = '0' then
        return;                                        -- identity
      end if;
      -- Canonical 39-bit VA: bits [63:39] replicate bit 38.
      if va(63 downto 39) /= (63 downto 39 => va(38)) then
        status := 1;
        return;
      end if;
      -- Consume a completed walk for this request first: on success
      -- the entry is in the TLB and the lookup below hits; clearing
      -- walk_done here is what unblocks the next walker user.
      if walk_done_v and walk_va_v = va and walk_kind_v = kind then
        walk_done_v := false;
        if walk_fault_v then
          status := 1;
          return;
        end if;
      end if;
      -- Select first match (index order matters), then evaluate
      -- permission/PA once (slice 4).  Masked 27-bit VPN compare;
      -- va(38)='0' gate preserves the old 64-bit compare exactly
      -- (canonical negative VA never hits -- pre-existing RTL
      -- behaviour vs golden, not changed in this slice).
      sel_valid := false;
      sel := TLB_EMPTY;
      for i in 0 to TLB_N - 1 loop
        ent := tlb(i);
        diff := va(38 downto 12) xor ent.vpn;
        if not sel_valid and ent.valid and va(38) = '0'
           and (ent.flags(5) = '1'
                or ent.asid = ptbr_v(59 downto 44))
           and diff(26 downto 18) = 0
           and (ent.level = 2 or diff(17 downto 9) = 0)
           and (ent.level /= 0 or diff(8 downto 0) = 0) then
          sel := ent;
          sel_valid := true;
        end if;
      end loop;
      if sel_valid then
        if pte_perm_ok(sel.flags, kind, mode_s_v,
                       sstatus_v(3) = '1', sstatus_v(4) = '1') then
          pa40 := sel.ppn & va(11 downto 0);
          if sel.level >= 1 then
            pa40(20 downto 12) := va(20 downto 12);
          end if;
          if sel.level = 2 then
            pa40(29 downto 21) := va(29 downto 21);
          end if;
          pa := resize(pa40, 64);
          status := 0;
        else
          status := 1;
        end if;
        return;
      end if;
      -- TLB miss.
      if walk_active_v or walk_done_v then
        status := 2;            -- walker busy with another request
        return;
      end if;
      walk_active_v := true;
      walk_done_v := false;
      walk_fault_v := false;
      walk_kind_v := kind;
      walk_va_v := va;
      walk_level_v := 2;
      walk_table_v := shift_left(resize(ptbr_v(43 downto 0), 64), 12);
      walk_asid_v := ptbr_v(59 downto 44);
      status := 2;
    end procedure;

    -- One walker step, called once per cycle when the cache FSM is
    -- idle.  PTEs are read through the D-cache (so committed stores
    -- to page tables are seen, dirty lines included); a miss starts
    -- the usual blocking D fill and the walker retries after it.
    -- Page-table reads are PMP-checked as S loads; a denied or
    -- out-of-RAM PTE read is a page fault for the original access.
    procedure walk_step is
      variable idx : natural;
      variable pte_pa : u64;
      variable hit : boolean;
      variable way, victim, set : natural;
      variable line_v : line_t;
      variable rd_ready : boolean;
      variable dfill_started : boolean;
      variable pte : u64;
      variable ppn : unsigned(43 downto 0);
      variable shift : natural;
      procedure walk_fault is
      begin
        walk_active_v := false;
        walk_done_v := true;
        walk_fault_v := true;
      end procedure;
    begin
      if not INCLUDE_PAGING then
        return;               -- fit9: walker gated out
      end if;
      if not walk_active_v or cstate_v /= C_IDLE then
        return;
      end if;
      idx := to_integer(resize(
        shift_right(walk_va_v, 12 + 9 * walk_level_v), 9));
      pte_pa := walk_table_v + to_unsigned(idx * 8, 64);
      if walk_table_v >= shift_left(to_unsigned(1, 64), 40)
         or pte_pa + 8 > to_unsigned(RAM_SIZE, 64)
         or pmp_fault(pmp_reg_v, '1', pte_pa, 0)
         or pmp_fault(pmp_reg_v, '1', pte_pa + 7, 0) then
        walk_fault;
        return;
      end if;
      cache_lookup(1, pte_pa, hit, way, victim, set);
      if not hit then
        dc_read_cancel(0, pte_pa);
        start_dfill(pte_pa, set, victim, dfill_started, false, true);
        if dfill_started then
          dc_misses_v := dc_misses_v + 1;
        end if;
        return;
      end if;
      dc_read_req(0, pte_pa, set, way, rd_ready, line_v);
      if not rd_ready then
        return;                 -- read port queued; retry
      end if;
      if way = 0 then dc_lru_v(set) := '1';
      else dc_lru_v(set) := '0'; end if;
      for i in 0 to 7 loop
        pte(i * 8 + 7 downto i * 8) := resize(shift_right(
          unsigned(line_v),
          to_integer(pte_pa(4 downto 3)) * 64 + i * 8), 8);
      end loop;
      ppn := pte(53 downto 10);
      if pte(0) = '0' or pte(9 downto 8) /= "00"
         or (pte(2) = '1' and pte(1) = '0') then
        walk_fault;             -- invalid / reserved / W-without-R
        return;
      end if;
      if pte(3 downto 1) = "000" then
        if walk_level_v = 0 then
          walk_fault;           -- pointer PTE at L0
        else
          walk_level_v := walk_level_v - 1;
          walk_table_v := shift_left(resize(ppn, 64), 12);
        end if;
        return;
      end if;
      -- Leaf: superpage PPN alignment, 40-bit PA range, permissions.
      if (walk_level_v = 1 and ppn(8 downto 0) /= 0)
         or (walk_level_v = 2 and ppn(17 downto 0) /= 0)
         or ppn(43 downto 28) /= 0
         or not pte_perm_ok(pte(7 downto 0), walk_kind_v, mode_s_v,
                            sstatus_v(3) = '1', sstatus_v(4) = '1') then
        walk_fault;
        return;
      end if;
      shift := 12 + 9 * walk_level_v;
      walk_pa_v := shift_left(resize(ppn(27 downto 0), 64), 12)
        or (walk_va_v and (shift_left(to_unsigned(1, 64), shift) - 1));
      if walk_kind_v = 0 then
        itlb_v(itlb_rr_v) := (valid => true,
          vpn => walk_va_v(38 downto 12), level => walk_level_v,
          asid => walk_asid_v, ppn => ppn(27 downto 0),
          flags => pte(7 downto 0));
        if itlb_rr_v = TLB_N - 1 then itlb_rr_v := 0; else itlb_rr_v := itlb_rr_v + 1; end if;
      else
        dtlb_v(dtlb_rr_v) := (valid => true,
          vpn => walk_va_v(38 downto 12), level => walk_level_v,
          asid => walk_asid_v, ppn => ppn(27 downto 0),
          flags => pte(7 downto 0));
        if dtlb_rr_v = TLB_N - 1 then dtlb_rr_v := 0; else dtlb_rr_v := dtlb_rr_v + 1; end if;
      end if;
      walk_active_v := false;
      walk_done_v := true;
      walk_fault_v := false;
    end procedure;

    impure function pending_vec return u64 is
      variable v : u64 := (others => '0');
    begin
      if irq_software = '1' or sip_sw_v then v(1) := '1'; end if;
      if irq_timer = '1' or time_v >= stimecmp_v then v(5) := '1'; end if;
      if irq_external = '1' then v(9) := '1'; end if;
      return v;
    end function;

    -- Precise trap/interrupt dispatch at the commit boundary: the
    -- whole ROB is flushed, nothing younger has acted architecturally.
    -- SPP polarity per ISA/model: SPP = 1 iff previous mode was U.
    procedure trap_dispatch(cause : u64; tval : u64; epc : u64;
                            vector_index : natural) is
    begin
      coh_install_ack_v := true;  -- release fabric install hold
      res_valid_v := false;      -- trap/irq entry loses reservation
      sepc_v := epc;
      scause_v := cause;
      stval_v := tval;
      cause_v := cause;
      if mode_s_v then sstatus_v(2) := '0'; else sstatus_v(2) := '1'; end if;
      sstatus_v(1) := sstatus_v(0);          -- SPIE <- SIE
      sstatus_v(0) := '0';                   -- SIE <- 0
      mode_s_v := true;
      if stvec_v(1 downto 0) = "01" then
        pc_fetch_v := (stvec_v and x"FFFFFFFFFFFFFFFC")
                      + to_unsigned(4 * vector_index, 64);
      else
        pc_fetch_v := stvec_v and x"FFFFFFFFFFFFFFFC";
      end if;
      flush_all;
    end procedure;

    -- Pop the ROB head after a commit: architectural register write
    -- (GPR, v -- scalar FP results already carry zero upper bits,
    -- vector results the full 128 -- or mask k), RAT release, LSQ
    -- release, instret and the trace line (rd = 32+vd with the
    -- 128-bit value for a v write, 64+kd for a mask write).  FP
    -- exception flags OR into fcsr and sstatus.FS/VS go Dirty
    -- here, at commit, so wrong-path and younger-than-trap FP/
    -- vector work never touches architectural state -- precise
    -- traps/interrupts for free.
    procedure commit_pop is
      variable e : rob_entry_t := rob_load(rob_head_v);
    begin
      if e.write_rd and e.rd /= 0 then
        regs_v(e.rd) := e.result(63 downto 0);
      end if;
      -- Fit11: FP/vector regfiles are dead state when
      -- INCLUDE_FP_VEC=false (those instructions are illegal
      -- and never commit a write); gate both ends so synthesis
      -- drops the arrays.  Defaults unchanged.
      if INCLUDE_FP_VEC and e.write_fp then
        vregs_v(e.rd) := resize(e.result, 128);
      end if;
      if INCLUDE_FP_VEC and e.write_mask and e.rd /= 0 then
        kregs_v(e.rd) := e.result(15 downto 0);
      end if;
      if e.is_fp then
        fcsr_v(4 downto 0) := fcsr_v(4 downto 0) or e.fp_flags;
        sstatus_v(6 downto 5) := "11";           -- FS = Dirty
      end if;
      if e.is_vec then
        sstatus_v(8 downto 7) := "11";           -- VS = Dirty
      end if;
      if e.write_fp then
        trace_commit128(e.pc, 32 + e.rd, resize(e.result, 128));
      elsif e.write_mask then
        if e.rd /= 0 then
          trace_commit(e.pc, 64 + e.rd,
                       resize(e.result(15 downto 0), 64));
        else
          trace_commit(e.pc, 64, (others => '0'));
        end if;
      elsif e.write_rd then
        if e.rd /= 0 then
          trace_commit(e.pc, e.rd, e.result(63 downto 0));
        else
          trace_commit(e.pc, 0, (others => '0'));
        end if;
      else
        trace_commit(e.pc, -1, (others => '0'));
      end if;
      if e.write_rd and e.rd /= 0 and rat_valid_v(e.rd)
         and rat_tag_v(e.rd) = rob_head_v then
        rat_valid_v(e.rd) := false;
      end if;
      if e.write_fp and frat_valid_v(e.rd)
         and frat_tag_v(e.rd) = rob_head_v then
        frat_valid_v(e.rd) := false;
      end if;
      if e.write_mask and e.rd /= 0 and krat_valid_v(e.rd)
         and krat_tag_v(e.rd) = rob_head_v then
        krat_valid_v(e.rd) := false;
      end if;
      if e.lsq >= 0 then
        lsq_valid_v(e.lsq) := false;
      end if;
      rob_valid_v(rob_head_v) := false;
      rob_head_v := rob_wrap(rob_head_v + 1);
      rob_count_v := rob_count_v - 1;
      instret_v := instret_v + 1;
    end procedure;

    procedure apply_csr_write(num : integer; new_val : u64) is
      variable cfg_v : u64;
      variable byte_v : unsigned(7 downto 0);
    begin
      -- Fit11 CSR gating: storage for a gated-out block
      -- (FP/paging/PMP) is not implemented; writes are ignored
      -- and reads return zero (below).  Labelled bring-up
      -- reduction -- those blocks are already absent in the
      -- fit9+ configuration.  Defaults keep every CSR exact.
      case num is
        when 16#003# =>
          if INCLUDE_FP_VEC then
            fcsr_v := resize(new_val(8 downto 0), 64);
          end if;
        when 16#100# => sstatus_v := resize(new_val(9 downto 0), 64);
        when 16#104# => sie_v := new_val and x"0000000000000222";
        when 16#105# => stvec_v := new_val;
        when 16#140# => sscratch_v := new_val;
        when 16#141# => sepc_v := new_val;
        when 16#142# => scause_v := new_val;
        when 16#143# => stval_v := new_val;
        when 16#144# => sip_sw_v := new_val(1) = '1';
        when 16#14D# => stimecmp_v := new_val;
        when 16#180# =>
          -- mode[63], ASID[59:44], root PPN[43:0]; [62:60] read zero.
          -- A ptbr write does not flush the TLBs (SFENCE.VMA does).
          if INCLUDE_PAGING then
            ptbr_v := new_val and x"8FFFFFFFFFFFFFFF";
          end if;
        when 16#3A0# =>
          if INCLUDE_PMP then
          cfg_v := pmpcfg_v;
          for i in 0 to 7 loop
            if cfg_v(i * 8 + 7) = '0' then
              byte_v := resize(shift_right(new_val, i * 8), 8) and x"9F";
              cfg_v(i * 8 + 7 downto i * 8) := byte_v;
            end if;
          end loop;
          pmpcfg_v := cfg_v;
          end if;
        when 16#3B0# to 16#3B7# =>
          if INCLUDE_PMP
             and pmpcfg_v((num - 16#3B0#) * 8 + 7) = '0' then
            pmpaddr_v(num - 16#3B0#) := new_val;
          end if;
        when others => null;
      end case;
      if INCLUDE_PMP and (num = 16#3A0#
         or (num >= 16#3B0# and num <= 16#3B7#)) then
        pmp_reg_v := pmp_decode(pmpcfg_v, pmpaddr_v);
      end if;
    end procedure;

    -- Predictor update at branch/jump execute.
    procedure predictor_update(pc : u64; is_cond : boolean;
                               taken : boolean; target : u64;
                               pred_ghr : natural) is
      variable idx : natural;
    begin
      if not INCLUDE_PREDICTOR then
        return;               -- fit9: BTB/gshare gated out
      end if;
      if is_cond then
        idx := to_integer(unsigned(pc(PHT_IDX_W + 2 downto 3))
                          xor to_unsigned(pred_ghr, PHT_IDX_W));
        if taken then
          if pht_v(idx) < 3 then pht_v(idx) := pht_v(idx) + 1; end if;
        else
          if pht_v(idx) > 0 then pht_v(idx) := pht_v(idx) - 1; end if;
        end if;
      end if;
      if taken then
        idx := to_integer(pc(BTB_IDX_W + 1 downto 2));
        btb_v(idx).valid := true;
        btb_v(idx).tag := pc(29 downto BTB_IDX_W + 2);
        btb_v(idx).target := target;
      end if;
    end procedure;

    impure function mode_sl return std_logic is
    begin
      if mode_s_v then return '1'; else return '0'; end if;
    end function;

    -- D-cache load-read lookahead (DECISIONS #40).  Without it a
    -- hitting load requests the read port in cycle N, the line
    -- captures at the top of N+1 and the load consumes in N+1,
    -- so the next load can only request in N+2: 0.5 loads/cycle.
    -- Called in phase E after both lanes execute and broadcasts
    -- apply, when the port is free (typically because lane A just
    -- consumed a grant): register the next load's read now, so it
    -- captures at the top of next cycle and consumes then --
    -- 1 load/cycle sustained on hits.
    --
    -- Optimisation only; correctness never depends on it.  The
    -- candidate is the oldest ready load (sources woken, every
    -- older store's address known, as issue select requires) and
    -- only when execute would take the plain hit path: paging
    -- off (identity translation; paging loads keep the old
    -- timing rather than duplicating TLB/walk rules here), FS/VS
    -- gates open, VLD mask nonzero, aligned, fully in RAM (no
    -- MMIO), no PMP fault, cache hit.  Anything else is skipped
    -- and takes the normal request path next cycle.  Execute
    -- re-checks every condition before consuming, and cancels a
    -- stale grant on any non-consume outcome (trap/MMIO/miss/
    -- walk stall), so a line evicted or invalidated between
    -- registration and consume, or a state change under the
    -- candidate, degrades to a retry, never wrong data: the
    -- grant only supplies the line for the set/way execute
    -- itself looked up, store forwarding still merges over it,
    -- and a store commit cannot write the line in the consume
    -- cycle (it needs this same read port first, phase D).
    --
    -- Arbitration guards, so the lookahead cannot starve the
    -- higher-priority clients phase order normally prefers: no
    -- registration while a fill/writeback FSM is busy, a page
    -- walk is active, or the ROB head is a store/serialising
    -- instruction (the clients that need the port in phases
    -- B2/D next cycle).  A client that becomes head/active
    -- after registration waits at most the one consume cycle,
    -- because the guard then blocks the next registration.
    -- Likewise an older ready non-simple non-load (branch,
    -- store, slow op with the unit free) keeps lane A next
    -- cycle: the candidate must be older than it, so a ready
    -- loop branch is not delayed by a speculative load chain.
    procedure dc_load_prefetch is
      variable cand     : integer := -1;
      variable cand_seq : natural range 0 to SEQ_MAX := 0;
      variable lane_a_seq : natural range 0 to SEQ_MAX := 0;
      variable lane_a_valid : boolean := false;
      variable unknown_store_seq : natural range 0 to SEQ_MAX := 0;
      variable unknown_store_valid : boolean := false;
      variable e        : rob_entry_t;
      variable op       : integer;
      variable size     : natural;
      variable addr     : u64;
      variable hit      : boolean;
      variable way, victim, set : natural;
      variable rd_ready : boolean;
      variable rd_data  : line_t;
    begin
      if COHERENT or dc_pend_v or cstate_v /= C_IDLE
         or ptbr_v(63) = '1' or walk_active_v then
        -- Coherent: no lookahead capture; it would sample a
        -- line before an older load/branch resolves (MP).
        return;
      end if;
      if rob_count_v > 0
         and (rob_is_store_v(rob_head_v)
              or rob_serial_v(rob_head_v)) then
        return;
      end if;
      -- One pass each over IQ and LSQ (not the IQxLSQ product
      -- issue select already pays): oldest ready load, oldest
      -- ready lane-A non-load, oldest address-unknown store.
      -- A load is blocked by an older unknown store iff the
      -- oldest unknown store is older than it, and if the
      -- oldest ready load is blocked every younger load is
      -- blocked by the same store, so one candidate suffices.
      for i in 0 to IQ_N - 1 loop
        if iq_valid_v(i) and iq_rdy1_v(i) and iq_rdy2_v(i)
           and iq_rdy3_v(i) and iq_rdy4_v(i) then
          if iq_is_load_v(i) then
            if cand = -1 or seq_lt(iq_seq_v(i), cand_seq) then
              cand := i;
              cand_seq := iq_seq_v(i);
            end if;
          elsif not iq_simple_v(i)
             and not (slow_busy_v and iq_slow_v(i))
             and (not lane_a_valid
                  or seq_lt(iq_seq_v(i), lane_a_seq)) then
            lane_a_seq := iq_seq_v(i);
            lane_a_valid := true;
          end if;
        end if;
      end loop;
      if cand = -1 then
        return;
      end if;
      if lane_a_valid and seq_lt(lane_a_seq, cand_seq) then
        return;                 -- older lane-A work goes first
      end if;
      for s in 0 to LSQ_N - 1 loop
        if lsq_valid_v(s) and lsq_is_store_v(s)
           and not lsq_addr_known_v(s)
           and (not unknown_store_valid
                or seq_lt(lsq_seq_v(s), unknown_store_seq)) then
          unknown_store_seq := lsq_seq_v(s);
          unknown_store_valid := true;
        end if;
      end loop;
      if unknown_store_valid
         and seq_lt(unknown_store_seq, cand_seq) then
        return;                 -- older store address unknown
      end if;
      e := rob_load(iq_rob_idx_v(cand));
      op := op_of(e.instr);
      size := mem_size_of(op);
      addr := iq_val1_v(cand)(63 downto 0)
        + unsigned(resize(iq_mem_off_v(cand), 64));
      if ((op = 16#30# or op = 16#31#)
           and sstatus_v(6 downto 5) = "00")
         or (op = 16#38# and sstatus_v(8 downto 7) = "00")
         or (op = 16#38# and iq_val4_v(cand) = 0)
         or (size = 2 and addr(0) = '1')
         or (size = 4 and addr(1 downto 0) /= "00")
         or (size = 8 and addr(2 downto 0) /= "000")
         or (size = 16 and addr(3 downto 0) /= "0000") then
        return;                 -- illegal/misaligned/mask=0
      end if;
      if addr >= to_unsigned(RAM_SIZE, 64)
         or addr > to_unsigned(RAM_SIZE - size, 64) then
        return;                 -- MMIO / bus fault / wrap
      end if;
      -- PMP endpoints only: execute re-checks every active VLD
      -- lane and cancels the grant if it traps, so a mid-access
      -- region here costs a retry, never correctness -- and
      -- avoids replicating pmp_fault sixteen ways.
      if pmp_fault(pmp_reg_v, mode_sl, addr, 0)
         or pmp_fault(pmp_reg_v, mode_sl,
                      addr + to_unsigned(size - 1, 64), 0) then
        return;
      end if;
      cache_lookup(1, addr, hit, way, victim, set);
      if not hit then
        return;                 -- miss: normal fill path
      end if;
      dc_read_req(2, to_unsigned(cand_seq, 64), set, way,
                  rd_ready, rd_data);
    end procedure;

    -- Serialising instruction at the ROB head: execute and commit it
    -- now (action 0), stall commit (1: WFI waiting, CACHE writeback
    -- in flight), or trap/halt (2: already dispatched/frozen).
    -- Younger instructions were never dispatched behind it, so CSR,
    -- mode, PMP and cache state seen here are exactly program-order.
    procedure exec_serial_head(action : out integer) is
      variable e : rob_entry_t := rob_load(rob_head_v);
      variable op : integer := op_of(e.instr);
      variable funct15 : integer :=
        to_integer(unsigned(e.instr(14 downto 0)));
      variable csr_num : integer := funct15;
      variable csr_old : u64 := (others => '0');
      variable csr_known, csr_ro, csr_sup, csr_writes : boolean;
      variable csr_src, csr_new : u64;
      variable hit : boolean;
      variable way, victim, set : natural;
      variable coh_ready : boolean;
      variable coh_state : natural;
      variable tstatus : integer;
      variable tpa : u64;
      variable a_size : natural;
      variable a_old, a_src, a_new, a_res : u64;
      variable a_line : line_t;
      variable a_success : boolean;
      variable rd_ready : boolean;
      variable dfill_started : boolean;
      procedure resume_commit is
      begin
        commit_pop;
        serial_in_rob_v := false;
        fetch_stop_v := false;
        fq_count_v := 0;
        pc_fetch_v := e.pc + 4;
        action := 0;
      end procedure;
      procedure do_trap(cause : u64; tval : u64) is
      begin
        trap_dispatch(cause, tval, e.pc,
                      to_integer(cause(15 downto 0)));
        action := 2;
      end procedure;
      procedure do_illegal is
      begin
        do_trap(to_unsigned(2, 64), resize(unsigned(e.instr), 64));
      end procedure;
    begin
      action := 1;
      if op = 16#40# then                                    -- SYSTEM
        if e.instr(24 downto 15) /= "0000000000" then
          do_illegal;
        else
          case funct15 is
            when 0 =>                                        -- ECALL
              if mode_s_v then
                do_trap(to_unsigned(9, 64), (others => '0'));
              else
                do_trap(to_unsigned(8, 64), (others => '0'));
              end if;
            when 1 =>                                        -- EBREAK
              if stvec_v = 0 then
                halted_v := true;
                halt_pc_v := e.pc;
                cause_v := to_unsigned(3, 64);
                action := 2;
              else
                do_trap(to_unsigned(3, 64), (others => '0'));
              end if;
            when 2 =>                                        -- WFI
              if not mode_s_v then
                do_illegal;
              elsif (sie_v and pending_vec) = 0 then
                action := 1;                                 -- wait
              else
                resume_commit;   -- wakes, retires; irq on next instr
              end if;
            when 3 =>                                        -- ERET
              if not mode_s_v then
                do_illegal;
              else
                -- SPP = 1 -> U, SPP = 0 -> S (ISA polarity)
                res_valid_v := false;  -- ERET loses reservation
                mode_s_v := sstatus_v(2) = '0';
                sstatus_v(0) := sstatus_v(1);                -- SIE<-SPIE
                sstatus_v(1) := '1';                         -- SPIE<-1
                resume_commit;
                pc_fetch_v := sepc_v;
              end if;
            when 4 => resume_commit;                         -- FENCE
            when 5 =>                                        -- FENCE.I
              for si in 0 to CACHE_SET_N - 1 loop
                for wi in 0 to CACHE_WAYS - 1 loop
                  ic_valid_v(si, wi) := false;
                end loop;
              end loop;
              resume_commit;
            when 6 =>                                        -- SFENCE.VMA
              if not mode_s_v then
                do_illegal;
              else
                tlb_flush;          -- flush all I/D TLB entries
                resume_commit;
              end if;
            when others => do_illegal;
          end case;
        end if;
      elsif op >= 16#41# and op <= 16#46# then               -- CSR ops
        csr_known := true; csr_ro := false; csr_sup := true;
        case csr_num is
          when 16#003# =>
            if INCLUDE_FP_VEC then csr_old := fcsr_v;
            else csr_old := (others => '0'); end if;
            csr_sup := false;
          when 16#100# => csr_old := sstatus_v;
          when 16#104# => csr_old := sie_v;
          when 16#105# => csr_old := stvec_v;
          when 16#140# => csr_old := sscratch_v;
          when 16#141# => csr_old := sepc_v;
          when 16#142# => csr_old := scause_v;
          when 16#143# => csr_old := stval_v;
          when 16#144# => csr_old := pending_vec;
          when 16#14D# => csr_old := stimecmp_v;
          when 16#180# =>
            if INCLUDE_PAGING then csr_old := ptbr_v;
            else csr_old := (others => '0'); end if;
          when 16#3A0# =>
            if INCLUDE_PMP then csr_old := pmpcfg_v;
            else csr_old := (others => '0'); end if;
          when 16#3B0# to 16#3B7# =>
            if INCLUDE_PMP then
              csr_old := pmpaddr_v(csr_num - 16#3B0#);
            else csr_old := (others => '0'); end if;
          when 16#C00# => csr_old := cycle_v; csr_ro := true; csr_sup := false;
          when 16#C01# => csr_old := time_v; csr_ro := true; csr_sup := false;
          when 16#C02# => csr_old := instret_v; csr_ro := true; csr_sup := false;
          when 16#C03# => csr_old := perf_rob_full_v; csr_ro := true; csr_sup := false;
          when 16#C04# => csr_old := perf_iq_full_v; csr_ro := true; csr_sup := false;
          when 16#C05# => csr_old := perf_lsq_full_v; csr_ro := true; csr_sup := false;
          when 16#C06# => csr_old := ic_misses_v; csr_ro := true; csr_sup := false;
          when 16#C07# => csr_old := dc_misses_v; csr_ro := true; csr_sup := false;
          when 16#C08# => csr_old := perf_mispred_v; csr_ro := true; csr_sup := false;
          when 16#C09# => csr_old := perf_fetch_bub_v; csr_ro := true; csr_sup := false;
          when 16#C0A# => csr_old := perf_slow_busy_v; csr_ro := true; csr_sup := false;
          when 16#F14# => csr_old := to_unsigned(HART_ID, 64); csr_ro := true; csr_sup := false;
          when 16#F15# => csr_old := to_unsigned(16#1017#, 64); csr_ro := true; csr_sup := false;
            -- sarch: FP+SIMD+atomics+paging, VLEN 16 (#21)
          when others => csr_known := false;
        end case;
        if op >= 16#44# then
          csr_src := resize(unsigned(e.instr(19 downto 15)), 64);
        else
          csr_src := e.src_val;
        end if;
        csr_writes := not ((op = 16#42# or op = 16#43#
                            or op = 16#45# or op = 16#46#)
                           and e.instr(19 downto 15) = "00000");
        if not csr_known then
          do_illegal;
        elsif csr_num = 16#003# and sstatus_v(6 downto 5) = "00" then
          do_illegal;      -- fcsr access with FS = 0 (DECISIONS #14)
        elsif csr_sup and not mode_s_v then
          do_illegal;
        elsif csr_writes and csr_ro then
          do_illegal;
        else
          if csr_writes then
            case op is
              when 16#41# | 16#44# => csr_new := csr_src;
              when 16#42# | 16#45# => csr_new := csr_old or csr_src;
              when others          => csr_new := csr_old and not csr_src;
            end case;
            apply_csr_write(csr_num, csr_new);
            if csr_num = 16#003# then
              sstatus_v(6 downto 5) := "11";     -- FS = Dirty
            end if;
          end if;
          rob_result_v(rob_head_v) := resize(csr_old, VALUE_WIDTH);
          rob_result_ready_v(rob_head_v) := true;
          resume_commit;
        end if;
      elsif op = 16#47# then                                 -- CACHE
        if funct15 > 2 then
          resume_commit;                    -- other selectors: NOP
        else
          -- Address is virtual with paging on: translate (kind 3),
          -- then PMP-check the physical address like a store
          -- (DECISIONS #12/#16).  A walk stalls the serial head.
          translate_req(3, e.src_val, dtlb_v, tstatus, tpa);
          if tstatus = 2 then
            action := 1;                    -- walk in flight
          elsif tstatus = 1 then
            do_trap(to_unsigned(15, 64), e.src_val);
          elsif pmp_fault(pmp_reg_v,
                          mode_sl, tpa, 1) then
            do_trap(to_unsigned(7, 64), e.src_val);
          elsif tpa >= to_unsigned(RAM_SIZE, 64) then
            resume_commit;                  -- non-RAM: NOP
          else
          if funct15 /= 0 and res_valid_v
             and shift_right(tpa, 5) = shift_right(res_line_v, 5) then
            res_valid_v := false;  -- invalidate/flush reserved line
          end if;
          cache_lookup(1, tpa, hit, way, victim, set);
          if hit and dc_dirty_v(set, way) and funct15 /= 1 then
            -- clean/flush of a dirty line: write back first, then
            -- this same head entry commits on a later cycle.
            if cstate_v = C_IDLE then
              dc_read_req(1, to_unsigned(e.seq, 64), set, way,
                          rd_ready, wb_line_v);
              if rd_ready then
                fsm_set_v := set;
                fsm_way_v := way;
                cwb_op_v := funct15 + 1;
                wb_addr_v := shift_left(shift_right(tpa, 5), 5);
                beat_v := 0;
                cstate_v := C_CWB;
              end if;
            end if;
            action := 1;
          else
            dc_read_cancel(1, to_unsigned(e.seq, 64));
            if hit and funct15 /= 0 then   -- invalidate / flush
              dc_valid_v(set, way) := false;
              dc_dirty_v(set, way) := false;
              dc_mesi_v(set, way) := "00";
            end if;
            resume_commit;
          end if;
          end if;
        end if;
      else
        -- LR/SC/AMO (DECISIONS #21), serialised at the commit
        -- head: older stores have committed, nothing younger has
        -- dispatched, so this is a full barrier (stronger than
        -- aq/rl and plain-AMO seq-cst under TSO) and the
        -- reservation update is precise.  Check order mirrors
        -- the golden model: encoding, alignment, paging+PMP
        -- (LR read; SC write; AMO read then write), RAM-only
        -- bus decode (MMIO access-faults, no side effect).
        if not atomic_valid(e.instr) then
          do_illegal;
        else
          if e.instr(9 downto 7) = "010" then a_size := 4;
          else a_size := 8; end if;
          if (a_size = 4 and e.src_val(1 downto 0) /= "00")
             or (a_size = 8 and e.src_val(2 downto 0) /= "000") then
            if op = 16#48# then
              do_trap(to_unsigned(4, 64), e.src_val);
            else
              do_trap(to_unsigned(6, 64), e.src_val);
            end if;
          else
            tstatus := 0;
            tpa := e.src_val;
            if op /= 16#49# then
              translate_req(1, e.src_val, dtlb_v, tstatus, tpa);
            end if;
            if tstatus = 2 then
              action := 1;                  -- walk in flight
            elsif tstatus = 1 then
              do_trap(to_unsigned(13, 64), e.src_val);
            elsif op /= 16#49#
                  and (pmp_fault(pmp_reg_v, mode_sl,
                                 tpa, 0)
                       or pmp_fault(pmp_reg_v, mode_sl,
                                    tpa + to_unsigned(a_size - 1, 64),
                                    0)) then
              do_trap(to_unsigned(5, 64), e.src_val);
            else
              if op /= 16#48# then
                translate_req(2, e.src_val, dtlb_v, tstatus, tpa);
              end if;
              if tstatus = 2 then
                action := 1;                -- walk in flight
              elsif tstatus = 1 then
                do_trap(to_unsigned(15, 64), e.src_val);
              elsif op /= 16#48#
                    and (pmp_fault(pmp_reg_v, mode_sl,
                                   tpa, 1)
                         or pmp_fault(pmp_reg_v, mode_sl,
                                      tpa
                                        + to_unsigned(a_size - 1, 64),
                                      1)) then
                do_trap(to_unsigned(7, 64), e.src_val);
              elsif tpa >= to_unsigned(RAM_SIZE, 64) then
                if op = 16#48# then
                  do_trap(to_unsigned(5, 64), e.src_val);
                else
                  do_trap(to_unsigned(7, 64), e.src_val);
                end if;
              else
                cache_lookup(1, tpa, hit, way, victim, set);
                coh_ready := true;
                if hit and op /= 16#48# and COHERENT
                   and dc_mesi_v(set, way) = 1 then
                  coh_acquire(tpa, true, coh_ready, coh_state);
                end if;
                if not hit then
                  dc_read_cancel(1, to_unsigned(e.seq, 64));
                  if cstate_v = C_IDLE then
                    start_dfill(tpa, set, victim, dfill_started,
                                op /= 16#48#);
                    if dfill_started and not e.mem_missed then
                      dc_misses_v := dc_misses_v + 1;
                      rob_mem_missed_v(rob_head_v) := true;
                    end if;
                  end if;
                  action := 1;              -- fill, then retry head
                elsif not coh_ready then
                  action := 1;    -- BusUpgr in flight; retry head
                elsif dc_wr_used_v and op /= 16#48# then
                  action := 1;    -- RAM write port taken; retry
                else
                  dc_read_req(1, to_unsigned(e.seq, 64), set, way,
                              rd_ready, a_line);
                  if not rd_ready then
                    action := 1;  -- read port queued; retry head
                  else
                  if not e.mem_missed then
                    dc_hits_v := dc_hits_v + 1;
                  end if;
                  if way = 0 then dc_lru_v(set) := '1';
                  else dc_lru_v(set) := '0'; end if;
                  a_old := (others => '0');
                  for i in 0 to 7 loop
                    if i < a_size then
                      a_old(i * 8 + 7 downto i * 8) := resize(
                        shift_right(unsigned(a_line),
                          (to_integer(tpa(4 downto 0)) + i) * 8), 8);
                    end if;
                  end loop;
                  if a_size = 4 then
                    a_src := resize(e.src2_val(31 downto 0), 64);
                  else
                    a_src := e.src2_val;
                  end if;
                  a_new := a_src;
                  if op = 16#48# then                    -- LR
                    res_valid_v := true;
                    res_line_v := shift_left(
                      shift_right(tpa, 5), 5);
                    if a_size = 4 then
                      a_res := sext32(a_old(31 downto 0));
                    else
                      a_res := a_old;
                    end if;
                  elsif op = 16#49# then                 -- SC
                    a_success := res_valid_v
                      and shift_right(tpa, 5)
                          = shift_right(res_line_v, 5);
                    res_valid_v := false;  -- any SC consumes it
                    if a_success then
                      a_res := (others => '0');
                      a_line := merge_line(
                        a_line, to_integer(tpa(4 downto 0)),
                        resize(a_src, 128), a_size,
                        (others => '1'));
                      dc_write(set, way, a_line);
                      dc_dirty_v(set, way) := true;
                      dc_mesi_v(set, way) := "11"; coh_installed;
                      store_commit_valid_v := true;
                      store_commit_addr_v := tpa;
                    else
                      a_res := to_unsigned(1, 64);
                    end if;
                  else                                   -- AMO
                    case to_integer(unsigned(e.instr(4 downto 0))) is
                      when 0 => a_new := a_old + a_src;      -- ADD
                      when 1 => a_new := a_src;              -- SWAP
                      when 2 => a_new := a_old xor a_src;    -- XOR
                      when 3 => a_new := a_old and a_src;    -- AND
                      when 4 => a_new := a_old or a_src;     -- OR
                      when 5 =>                              -- MIN
                        if (a_size = 4
                            and signed(a_old(31 downto 0))
                                < signed(a_src(31 downto 0)))
                           or (a_size = 8
                               and signed(a_old) < signed(a_src)) then
                          a_new := a_old;
                        end if;
                      when 6 =>                              -- MAX
                        if (a_size = 4
                            and signed(a_old(31 downto 0))
                                > signed(a_src(31 downto 0)))
                           or (a_size = 8
                               and signed(a_old) > signed(a_src)) then
                          a_new := a_old;
                        end if;
                      when 7 =>                              -- MINU
                        if a_old < a_src then a_new := a_old; end if;
                      when others =>                         -- MAXU
                        if a_old > a_src then a_new := a_old; end if;
                    end case;
                    if a_size = 4 then
                      a_new := resize(a_new(31 downto 0), 64);
                      a_res := sext32(a_old(31 downto 0));
                    else
                      a_res := a_old;
                    end if;
                    a_line := merge_line(
                      a_line, to_integer(tpa(4 downto 0)),
                      resize(a_new, 128), a_size, (others => '1'));
                    dc_write(set, way, a_line);
                    dc_dirty_v(set, way) := true;
                    dc_mesi_v(set, way) := "11"; coh_installed;
                      store_commit_valid_v := true;
                      store_commit_addr_v := tpa;
                    if res_valid_v
                       and shift_right(tpa, 5)
                           = shift_right(res_line_v, 5) then
                      res_valid_v := false;
                    end if;
                  end if;
                  rob_result_v(rob_head_v) := resize(a_res, VALUE_WIDTH);
                  rob_result_ready_v(rob_head_v) := true;
                  resume_commit;
                  end if;
                end if;
              end if;
            end if;
          end if;
        end if;
      end if;
    end procedure;

    ----------------------------------------------------------------
    -- Fit8: slow requests.  execute_iq registers a request here;
    -- phase H drives it onto the handshake signals and the
    -- slow_unit process computes the start state on accept.
    -- Issue select holds slow ops while slow_busy_v (shadow).
    ----------------------------------------------------------------
    procedure slow_request(kind : natural; ri : natural;
                           instr : std_logic_vector(31 downto 0);
                           funct : natural;
                           a : u128; b : u128; c : u128;
                           kmask : unsigned(15 downto 0);
                           fcsr : u64) is
    begin
      slow_epoch_v := not slow_epoch_v;
      slow_busy_v := true;
      slow_rob_v := ri;
      slow_seq_v := rob_seq_v(ri);
      slow_start_pending_v := true;
      slow_req_kind_v := kind;
      slow_req_instr_v := instr;
      slow_req_funct_v := funct;
      slow_req_a_v := a;
      slow_req_b_v := b;
      slow_req_c_v := c;
      slow_req_kmask_v := kmask;
      slow_req_fcsr_v := fcsr;
    end procedure;

    procedure slow_start_intdiv(ri : natural; funct : integer;
                                opa : u64; opb : u64) is
    begin
      slow_request(0, ri, (others => '0'), funct,
                   resize(opa, 128), resize(opb, 128),
                   (others => '0'), (others => '0'),
                   (others => '0'));
    end procedure;

    procedure slow_start_intmul(ri : natural; funct : integer;
                                opa : u64; opb : u64;
                                addend : u64 := (others => '0')) is
    begin
      slow_request(3, ri, (others => '0'), funct,
                   resize(opa, 128), resize(opb, 128),
                   resize(addend, 128), (others => '0'),
                   (others => '0'));
    end procedure;

    procedure slow_start_fp(ri : natural;
                            instr : std_logic_vector(31 downto 0);
                            opa : u64; opb : u64; val3 : u128;
                            fcsr : u64) is
    begin
      if not INCLUDE_FP_VEC then return; end if;
      slow_request(1, ri, instr, 0,
                   resize(opa, 128), resize(opb, 128), val3,
                   (others => '0'), fcsr);
    end procedure;

    procedure slow_start_vec(ri : natural;
                             instr : std_logic_vector(31 downto 0);
                             val1 : u128; val2 : u128;
                             val3 : u128;
                             kmask : unsigned(15 downto 0);
                             fcsr : u64) is
    begin
      if not INCLUDE_FP_VEC then return; end if;
      slow_request(2, ri, instr, 0, val1, val2, val3, kmask,
                   fcsr);
    end procedure;

    -- Execute one issued IQ entry (single-cycle execute; multiply /
    -- divide combinational, as in earlier stages).  On a D-cache miss
    -- the load stays in the IQ and re-issues after the fill; every
    -- other outcome frees the IQ entry, marks the ROB entry done and
    -- broadcasts the result tag for wakeup.  A branch/jump mispredict
    -- flushes all younger state and redirects fetch.
    procedure execute_iq(iq_idx : natural) is
      variable q : iq_entry_t := iq_load(iq_idx);
      variable ri : natural := q.rob_idx;
      variable e : rob_entry_t := rob_load(ri);
      variable instr : std_logic_vector(31 downto 0) := e.instr;
      variable op : integer := op_of(instr);
      variable funct : integer := to_integer(unsigned(instr(9 downto 0)));
      variable imm15 : integer := to_integer(signed(instr(14 downto 0)));
      variable imm15u : u64 :=
        unsigned(resize(signed(instr(14 downto 0)), 64));
      variable imm20 : unsigned(19 downto 0) := unsigned(instr(19 downto 0));
      variable b_imm : integer := to_integer(signed(
        std_logic_vector'(instr(24 downto 20) & instr(9 downto 0))));
      variable opa : u64 := q.val1(63 downto 0);
      variable opb : u64 := q.val2(63 downto 0);
      variable addr : u64;
      variable size : natural;
      variable bus_ok : boolean;
      variable taken : boolean;
      variable next_pc : u64;
      variable hit : boolean;
      variable way, victim, set : natural;
      variable line_v : line_t;
      variable chunk, raw : u64;
      variable keep_iq : boolean := false;
      variable fmt_v, rm_v, cmp_v : integer;
      variable fa_v, fb_v, fc_v : fp_val_t;
      variable fres_v : fp_res_t;
      variable vres_v : vec_res_t;
      variable raw128 : u128;
      variable kmask_v : unsigned(15 downto 0) :=
        q.val4;
      variable pmp_bad : boolean;
      variable fwd_diff : integer;
      variable fwd_data : u128;
      variable fwd_mask : unsigned(15 downto 0);
      variable fwd_expand : u128;
      variable lsq_e : lsq_entry_t;
      variable lsq_wb : lsq_entry_t := LSQ_EMPTY;
      variable lsq_wb_valid : boolean := false;
      variable va : u64;
      variable tstatus : integer;
      variable tpa : u64;
      variable rd_ready : boolean;
      variable dfill_started : boolean;
      procedure set_result(v : u64) is
      begin
        e.result := resize(v, VALUE_WIDTH);
        e.result_ready := true;
        e.done := true;
        wakeup(ri, resize(v, VALUE_WIDTH));
      end procedure;
      procedure set_result128(v : u128) is
      begin
        e.result := resize(v, VALUE_WIDTH);
        e.result_ready := true;
        e.done := true;
        wakeup(ri, resize(v, VALUE_WIDTH));
      end procedure;
      procedure set_trap(cause : u64; tval : u64) is
      begin
        e.trap := true;
        e.cause := cause;
        e.tval := tval;
        e.done := true;
      end procedure;
      procedure set_illegal is
      begin
        set_trap(to_unsigned(2, 64), resize(unsigned(instr), 64));
      end procedure;
      procedure resolve_control(actual_next : u64; was_taken : boolean;
                                target : u64) is
      begin
        predictor_update(e.pc, e.is_cond, was_taken, target, e.pred_ghr);
        e.done := true;
        if actual_next /= e.pred_next then
          trace_mispredict_v := true; trace_mispredict_pc_v := e.pc;
          if e.is_cond then
            ghr_v := ((e.pred_ghr mod (PHT_N / 2)) * 2)
                     + boolean'pos(was_taken);
          else
            ghr_v := e.pred_ghr;
          end if;
          flush_younger(ri, actual_next);
        end if;
      end procedure;
    begin
      if instr = x"00000000" then
        set_illegal;
      elsif not INCLUDE_FP_VEC and op >= 16#30#
            and op <= 16#3D# then
        set_illegal;  -- fit4 reduced ISA (labelled Tang config)
      elsif op = 16#00# then                                   -- ALU_R
        if funct > 40 then
          set_illegal;
        elsif is_unary(funct) and instr(14 downto 10) /= "00000" then
          set_illegal;
        elsif (funct >= 14 and funct <= 17)
              or (funct >= 34 and funct <= 37) then
          slow_start_intdiv(ri, funct, opa, opb);
        elsif SERIAL_MUL
              and ((funct >= 10 and funct <= 13)
                   or funct = 33) then
          slow_start_intmul(ri, funct, opa, opb);
        else
          set_result(alu_r(funct, opa, opb));
        end if;
      elsif op >= 16#01# and op <= 16#06# then                 -- imm ALU
        case op is
          when 16#01# => set_result(opa + imm15u);
          when 16#02# => set_result(opa and imm15u);
          when 16#03# => set_result(opa or imm15u);
          when 16#04# => set_result(opa xor imm15u);
          when 16#05# =>
            if signed(opa) < imm15 then set_result(to_unsigned(1, 64));
            else set_result((others => '0')); end if;
          when others =>
            if opa < imm15u then set_result(to_unsigned(1, 64));
            else set_result((others => '0')); end if;
        end case;
      elsif op = 16#0D# then                                   -- ADDIW
        set_result(sext32(opa(31 downto 0)
                          + unsigned(to_signed(imm15, 32))));
      elsif (op >= 16#07# and op <= 16#09#)
            or (op >= 16#0E# and op <= 16#10#) then            -- shift-imm
        if instr(14 downto 6) /= "000000000" then
          set_illegal;
        else
          case op is
            when 16#07# => set_result(shift_left(opa,
              to_integer(unsigned(instr(5 downto 0)))));
            when 16#08# => set_result(shift_right(opa,
              to_integer(unsigned(instr(5 downto 0)))));
            when 16#09# => set_result(unsigned(shift_right(signed(opa),
              to_integer(unsigned(instr(5 downto 0))))));
            when 16#0E# => set_result(sext32(shift_left(opa(31 downto 0),
              to_integer(unsigned(instr(4 downto 0))))));
            when 16#0F# => set_result(sext32(shift_right(opa(31 downto 0),
              to_integer(unsigned(instr(4 downto 0))))));
            when others => set_result(sext32(unsigned(shift_right(
              signed(opa(31 downto 0)),
              to_integer(unsigned(instr(4 downto 0)))))));
          end case;
        end if;
      elsif op = 16#0A# then                                   -- LUI
        set_result(sext32(imm20 & x"000"));
      elsif op = 16#0B# then                                   -- AUIPC
        set_result(e.pc + sext32(imm20 & x"000"));
      elsif op = 16#0C# then                                   -- LI20
        set_result(unsigned(resize(signed(imm20), 64)));
      elsif op = 16#11# then                                   -- ALU_R3
        case to_integer(unsigned(instr(4 downto 0))) is
          when 0 =>
            if q.val3(0) = '1' then set_result(opa + opb + 1);
            else set_result(opa + opb); end if;
          when 1 =>
            if q.val3(0) = '1' then set_result(opa - opb - 1);
            else set_result(opa - opb); end if;
          when 2 =>
            if SERIAL_MUL then
              -- funct 41 = serial mul-add (area cut, see is_slow_op)
              slow_start_intmul(ri, 41, opa, opb,
                                q.val3(63 downto 0));
            else
              set_result(resize(opa * opb, 64)
                         + q.val3(63 downto 0));
            end if;
          when others => set_illegal;
        end case;
      elsif is_load_op(op) then                                -- loads
        size := mem_size_of(op);
        if op = 16#38# then
          addr := opa + unsigned(shift_left(
                    resize(signed(instr(14 downto 3)), 64), 4));
        else
          addr := opa + imm15u;
        end if;
        e.size := size;
        e.sign := load_sign_of(op);
        -- Translate (Stage 5) unless an earlier trap (FS/VS gate,
        -- mask=0, misalignment) already decides; addr becomes the
        -- physical address, va is kept for trap tval.
        va := addr; tstatus := 0; tpa := addr;
        if not (((op = 16#30# or op = 16#31#)
                 and sstatus_v(6 downto 5) = "00")
                or (op = 16#38# and sstatus_v(8 downto 7) = "00")
                or (op = 16#38# and kmask_v = 0)
                or (size = 2 and addr(0) = '1')
                or (size = 4 and addr(1 downto 0) /= "00")
                or (size = 8 and addr(2 downto 0) /= "000")
                or (size = 16 and addr(3 downto 0) /= "0000")) then
          translate_req(1, va, dtlb_v, tstatus, tpa);
        end if;
        addr := tpa;
        e.addr := addr;
        bus_ok := (addr + to_unsigned(size, 64)
                     <= to_unsigned(RAM_SIZE, 64))
                  or mmio_load_ok(addr);
        if op = 16#38# then
          -- VLD: masked-off byte lanes do not fault; no vector MMIO.
          pmp_bad := false;
          -- PMP status is constant within an aligned 4-byte
          -- granule (TOR/NA4/NAPOT bounds), and pmp_bad is only
          -- consumed for 16-aligned accesses: one check per
          -- active granule (slice 4 replication cut).
          for g in 0 to 3 loop
            if kmask_v(g * 4 + 3 downto g * 4) /= 0
               and pmp_fault(pmp_reg_v, mode_sl,
                             addr + to_unsigned(g * 4, 64), 0) then
              pmp_bad := true;
            end if;
          end loop;
          for i in 0 to 15 loop
            if kmask_v(i) = '1'
               and addr + to_unsigned(i, 64)
                   >= to_unsigned(RAM_SIZE, 64) then
              bus_ok := false;
            end if;
          end loop;
          if kmask_v = 0 then bus_ok := true; end if;
        else
          pmp_bad := pmp_fault(pmp_reg_v, mode_sl, addr, 0)
              or pmp_fault(pmp_reg_v, mode_sl,
                           addr + to_unsigned(size - 1, 64), 0);
        end if;
        -- Any non-consume outcome below cancels a lookahead
        -- grant registered for this load (DECISIONS #40); the
        -- miss path already cancels.  Without this a stale
        -- grant would hold the read port for a load that is
        -- done/trapping/serialising at commit.
        if (op = 16#30# or op = 16#31#)
           and sstatus_v(6 downto 5) = "00" then
          dc_read_cancel(2, to_unsigned(e.seq, 64));
          set_illegal;                 -- FLW/FLD with FS = 0
        elsif op = 16#38# and sstatus_v(8 downto 7) = "00" then
          dc_read_cancel(2, to_unsigned(e.seq, 64));
          set_illegal;                 -- VLD with VS = 0
        elsif op = 16#38# and kmask_v = 0 then
          dc_read_cancel(2, to_unsigned(e.seq, 64));
          set_result128(resize(q.val3, 128));       -- no active lanes: no fault,
                                       -- vd undisturbed
        elsif (size = 2 and va(0) = '1')
           or (size = 4 and va(1 downto 0) /= "00")
           or (size = 8 and va(2 downto 0) /= "000")
           or (size = 16 and va(3 downto 0) /= "0000") then
          dc_read_cancel(2, to_unsigned(e.seq, 64));
          set_trap(to_unsigned(4, 64), va);
        elsif tstatus = 2 then
          -- Page-table walk in flight; drop any grant so the
          -- walker (client 0) is not blocked behind this load.
          dc_read_cancel(2, to_unsigned(e.seq, 64));
          keep_iq := true;
        elsif tstatus = 1 then
          dc_read_cancel(2, to_unsigned(e.seq, 64));
          set_trap(to_unsigned(13, 64), va);   -- load page fault
        elsif pmp_bad then
          dc_read_cancel(2, to_unsigned(e.seq, 64));
          set_trap(to_unsigned(5, 64), va);
        elsif not bus_ok then
          dc_read_cancel(2, to_unsigned(e.seq, 64));
          set_trap(to_unsigned(5, 64), va);
        elsif addr >= to_unsigned(RAM_SIZE, 64) then
          dc_read_cancel(2, to_unsigned(e.seq, 64));
          -- MMIO load: address known, side effect serialised at
          -- commit; result (and wakeup) only exist then.
          e.mmio := true;
          e.done := true;
        else
          cache_lookup(1, addr, hit, way, victim, set);
          if not hit then
            -- Blocking fill for the memory port; this load waits in
            -- the IQ, younger ALU work continues around it.
            -- Fit11 fill hazard (found by cache_eviction_lru at
            -- CACHE_WAYS=1): a younger load's fill must not evict
            -- the set an older uncommitted store is still to
            -- commit into.  With 2 ways LRU made the victim the
            -- other way; direct-mapped, the fill overwrote the
            -- store's merge and its dirty writeback carried the
            -- pre-store data.  Stall the fill until that store
            -- commits (it is older, so it always can).
            dfill_started := false;
            for s in 0 to LSQ_N - 1 loop
              if lsq_valid_v(s) and lsq_is_store_v(s)
                 and seq_lt(lsq_seq_v(s), e.seq)
                 and (not lsq_addr_known_v(s)
                      or cache_set(lsq_addr_v(s)) = set) then
                dfill_started := true;  -- reuse as "blocked"
              end if;
            end loop;
            dc_read_cancel(2, to_unsigned(e.seq, 64));
            if cstate_v = C_IDLE and not dfill_started then
              start_dfill(addr, set, victim, dfill_started, false, true);
              if dfill_started then
                dc_misses_v := dc_misses_v + 1;
                e.mem_missed := true;
              end if;
            end if;
            keep_iq := true;
          else
            -- A lookahead grant for a different set/way (line
            -- evicted and refilled in the other way since
            -- registration) would never match: drop it and
            -- register fresh instead of holding the port.
            if dc_pend_v and dc_pend_client_v = 2
               and dc_pend_key_v = to_unsigned(e.seq, 64)
               and (dc_pend_set_v /= set
                    or dc_pend_way_v /= way) then
              dc_read_cancel(2, to_unsigned(e.seq, 64));
            end if;
            dc_read_req(2, to_unsigned(e.seq, 64), set, way,
                        rd_ready, line_v);
            if not rd_ready then
              keep_iq := true;  -- read port queued; retry
            else
            if not e.mem_missed then
              dc_hits_v := dc_hits_v + 1;
            end if;
            if way = 0 then dc_lru_v(set) := '1';
            else dc_lru_v(set) := '0'; end if;
            -- Address-aligned 16 bytes from the line (loads never
            -- cross a 32-byte line: alignment rules, size <= 16).
            raw128 := resize(shift_right(unsigned(line_v),
                              to_integer(addr(4 downto 0)) * 8), 128);
            -- Store-to-load forwarding: merge bytes from every older
            -- uncommitted store (oldest first, youngest wins) by
            -- shifting each store's data/mask into load byte
            -- positions (DECISIONS #36; was a 96x16x16 byte-compare
            -- array).  Issue selection guaranteed all older store
            -- addresses are known, so overlap is decidable here.
            for oi in 0 to ROB_N - 1 loop
              if oi < rob_count_v
                 and seq_lt(rob_seq_v(rob_wrap(rob_head_v + oi)),
                            e.seq)
                 and rob_is_store_v(rob_wrap(rob_head_v + oi))
                 and rob_lsq_v(rob_wrap(rob_head_v + oi)) >= 0 then
                lsq_e := lsq_load(rob_lsq_v(rob_wrap(rob_head_v + oi)));
                if lsq_e.addr + 15 >= addr
                   and lsq_e.addr <= addr + 15 then
                  fwd_diff := to_integer(signed(
                    resize(lsq_e.addr, 65) - resize(addr, 65)));
                  if fwd_diff >= 0 then
                    fwd_data := shift_left(resize(lsq_e.data, 128), fwd_diff * 8);
                    fwd_mask := shift_left(lsq_e.mask, fwd_diff);
                  else
                    fwd_data := shift_right(resize(lsq_e.data, 128), -fwd_diff * 8);
                    fwd_mask := shift_right(lsq_e.mask, -fwd_diff);
                  end if;
                  if size < 16 then
                    fwd_mask := fwd_mask
                      and (shift_left(to_unsigned(1, 16), size) - 1);
                  end if;
                  fwd_expand := (others => '0');
                  for i in 0 to 15 loop
                    if fwd_mask(i) = '1' then
                      fwd_expand(i * 8 + 7 downto i * 8) :=
                        (others => '1');
                    end if;
                  end loop;
                  raw128 := (raw128 and not fwd_expand)
                            or (fwd_data and fwd_expand);
                end if;
              end if;
            end loop;
            raw := raw128(63 downto 0);
            if size = 16 then
              -- VLD: active byte lanes from memory/forwarding,
              -- masked-off lanes undisturbed (old vd in slot 3).
              for i in 0 to 15 loop
                if kmask_v(i) = '0' then
                  raw128(i * 8 + 7 downto i * 8) :=
                    resize(q.val3, 128)(i * 8 + 7 downto i * 8);
                end if;
              end loop;
              set_result128(raw128);
            else
            case size is
              when 1 =>
                if load_sign_of(op) then
                  set_result(unsigned(resize(signed(raw(7 downto 0)), 64)));
                else
                  set_result(resize(raw(7 downto 0), 64));
                end if;
              when 2 =>
                if load_sign_of(op) then
                  set_result(unsigned(resize(signed(raw(15 downto 0)), 64)));
                else
                  set_result(resize(raw(15 downto 0), 64));
                end if;
              when 4 =>
                if op = 16#30# then    -- FLW: NaN-box
                  set_result(fp_box(0, raw));
                elsif load_sign_of(op) then
                  set_result(sext32(raw(31 downto 0)));
                else
                  set_result(resize(raw(31 downto 0), 64));
                end if;
              when others =>
                set_result(raw);
            end case;
            end if;
            end if;
          end if;
        end if;
      elsif op = 16#1F# then                                   -- PREFETCH
        e.done := true;               -- hint, never traps
      elsif is_store_op(op) then                               -- stores
        size := mem_size_of(op);
        if op = 16#39# then
          addr := opa + unsigned(shift_left(
                    resize(signed(instr(14 downto 3)), 64), 4));
        else
          addr := opa + imm15u;
        end if;
        e.size := size;
        va := addr; tstatus := 0; tpa := addr;
        if not (((op = 16#32# or op = 16#33#)
                 and sstatus_v(6 downto 5) = "00")
                or (op = 16#39# and sstatus_v(8 downto 7) = "00")
                or (op = 16#39# and kmask_v = 0)
                or (size = 2 and addr(0) = '1')
                or (size = 4 and addr(1 downto 0) /= "00")
                or (size = 8 and addr(2 downto 0) /= "000")
                or (size = 16 and kmask_v /= 0
                    and addr(3 downto 0) /= "0000")) then
          translate_req(2, va, dtlb_v, tstatus, tpa);
        end if;
        addr := tpa;
        e.addr := addr;
        bus_ok := (addr + to_unsigned(size, 64)
                     <= to_unsigned(RAM_SIZE, 64))
                  or mmio_store_ok(addr);
        if op = 16#39# then
          -- VST: masked-off byte lanes do not fault; no vector MMIO.
          pmp_bad := false;
          -- PMP status is constant within an aligned 4-byte
          -- granule (TOR/NA4/NAPOT bounds), and pmp_bad is only
          -- consumed for 16-aligned accesses: one check per
          -- active granule (slice 4 replication cut).
          for g in 0 to 3 loop
            if kmask_v(g * 4 + 3 downto g * 4) /= 0
               and pmp_fault(pmp_reg_v, mode_sl,
                             addr + to_unsigned(g * 4, 64), 1) then
              pmp_bad := true;
            end if;
          end loop;
          for i in 0 to 15 loop
            if kmask_v(i) = '1'
               and addr + to_unsigned(i, 64)
                   >= to_unsigned(RAM_SIZE, 64) then
              bus_ok := false;
            end if;
          end loop;
          if kmask_v = 0 then bus_ok := true; end if;
        else
          pmp_bad := pmp_fault(pmp_reg_v, mode_sl, addr, 1)
              or pmp_fault(pmp_reg_v, mode_sl,
                           addr + to_unsigned(size - 1, 64), 1);
        end if;
        if (op = 16#32# or op = 16#33#)
           and sstatus_v(6 downto 5) = "00" then
          set_illegal;                 -- FSW/FSD with FS = 0
        elsif op = 16#39# and sstatus_v(8 downto 7) = "00" then
          set_illegal;                 -- VST with VS = 0
        elsif (size = 2 and va(0) = '1')
           or (size = 4 and va(1 downto 0) /= "00")
           or (size = 8 and va(2 downto 0) /= "000")
           or (size = 16 and kmask_v /= 0
               and va(3 downto 0) /= "0000") then
          set_trap(to_unsigned(6, 64), va);
        elsif tstatus = 2 then
          keep_iq := true;              -- page-table walk in flight
        elsif tstatus = 1 then
          set_trap(to_unsigned(15, 64), va);   -- store page fault
        elsif pmp_bad then
          set_trap(to_unsigned(7, 64), va);
        elsif not bus_ok then
          set_trap(to_unsigned(7, 64), va);
        else
          -- Address/data known for forwarding; the cache/memory write
          -- itself happens only at commit (precise stores).
          if e.lsq >= 0 then
            lsq_wb_valid := true;
            lsq_wb.addr_known := true;
            lsq_wb.addr := addr;
            lsq_wb.data := q.val2;
            lsq_wb.size := size;
            if op = 16#39# then
              lsq_wb.mask := kmask_v;
            else
              -- Scalar store: active bytes are exactly size.
              -- (Mask was left all-ones, so forwarding leaked
              -- upper data bytes into adjacent loads: seed 6.)
              lsq_wb.mask :=
                shift_left(to_unsigned(1, 16), size) - 1;
            end if;
          end if;
          if size <= 8 and addr >= to_unsigned(RAM_SIZE, 64) then
            e.mmio := true;
          end if;
          e.done := true;
        end if;
      elsif is_branch_op(op) then                              -- branches
        case op is
          when 16#28# => taken := opa = opb;
          when 16#29# => taken := opa /= opb;
          when 16#2A# => taken := signed(opa) < signed(opb);
          when 16#2B# => taken := signed(opa) >= signed(opb);
          when 16#2C# => taken := opa < opb;
          when others => taken := opa >= opb;
        end case;
        if taken then
          next_pc := e.pc + unsigned(shift_left(to_signed(b_imm, 64), 2));
        else
          next_pc := e.pc + 4;
        end if;
        resolve_control(next_pc, taken, next_pc);
      elsif op = 16#2E# then                                   -- JAL
        set_result(e.pc + 4);
        next_pc := e.pc
          + unsigned(shift_left(resize(signed(imm20), 64), 2));
        resolve_control(next_pc, true, next_pc);
      elsif op = 16#2F# then                                   -- JALR
        set_result(e.pc + 4);
        next_pc := opa + imm15u;              -- no bit-clearing
        resolve_control(next_pc, true, next_pc);
      elsif op = 16#34# or op = 16#35# or op = 16#36# then
        -- Scalar FP arithmetic / FMA / convert-move (Stage 4a),
        -- via the slow unit (DECISIONS #36).  FS gate / encoding /
        -- rounding-mode validity first -- the golden model's trap
        -- order.  Flags ride the ROB entry and OR into fcsr only
        -- at commit.
        if not fp_scalar_valid(instr, fcsr_v,
                               sstatus_v(6 downto 5)) then
          set_illegal;
        else
          slow_start_fp(ri, instr, opa, opb, resize(q.val3, 128), fcsr_v);
        end if;
      elsif op >= 16#3A# and op <= 16#3D# then
        -- SIMD arithmetic / broadcast / immediate / mask ops
        -- (Stage 4b).  VS gate first, then encoding, then the FS
        -- gate + dynamic-rounding validity for FP-width
        -- arithmetic -- the golden model's trap order.  Flags ride
        -- the ROB entry and OR into fcsr only at commit.
        if sstatus_v(8 downto 7) = "00" then
          set_illegal;                 -- VS = 0
        elsif not vec_valid(instr) then
          set_illegal;
        elsif vec_is_fp_arith(instr)
              and (sstatus_v(6 downto 5) = "00"
                   or to_integer(fcsr_v(7 downto 5)) > 4) then
          set_illegal;                 -- FS = 0 / bad dynamic rm
        else
          slow_start_vec(ri, instr, resize(q.val1, 128), resize(q.val2, 128), resize(q.val3, 128),
                         kmask_v, fcsr_v);
        end if;
      else
        -- Crypto/reserved: illegal until later stages.  (Atomics
        -- are serialising and never reach the IQ.)
        set_illegal;
      end if;
      -- Single narrow writeback (slice 3), on every path incl.
      -- keep_iq retries (mem_missed/size/sign/addr re-read on
      -- re-issue), before lane B / prefetch / dispatch readers.
      if lsq_wb_valid then
        lsq_addr_known_v(e.lsq) := lsq_wb.addr_known;
        lsq_addr_v(e.lsq) := lsq_wb.addr;
        lsq_data_v(e.lsq) := lsq_wb.data;
        lsq_size_v(e.lsq) := lsq_wb.size;
        lsq_mask_v(e.lsq) := lsq_wb.mask;
      end if;
      rob_result_v(ri) := e.result;
      rob_result_ready_v(ri) := e.result_ready;
      rob_done_v(ri) := e.done;
      rob_trap_v(ri) := e.trap;
      rob_cause_v(ri) := e.cause;
      rob_tval_v(ri) := e.tval;
      rob_size_v(ri) := e.size;
      rob_sign_v(ri) := e.sign;
      rob_addr_v(ri) := e.addr;
      rob_mmio_v(ri) := e.mmio;
      rob_mem_missed_v(ri) := e.mem_missed;
      if not keep_iq then
        iq_valid_v(iq_idx) := false;
      end if;
    end procedure;


    ----------------------------------------------------------------
    -- Lane B execute: simple-ALU only (is_simple_alu).  A separate
    -- procedure so synthesis does not replicate lane A's full
    -- datapath (loads/FP/vector/branch) on lane B -- previously
    -- execute_iq was instantiated twice and the tool could not
    -- prove lane B never sees a non-simple instruction
    -- (DECISIONS #36).  Semantics mirror execute_iq for these ops.
    ----------------------------------------------------------------
    procedure execute_simple_b(iq_idx : natural) is
      variable q : iq_entry_t := iq_load(iq_idx);
      variable ri : natural := q.rob_idx;
      variable e : rob_entry_t := rob_load(ri);
      variable instr : std_logic_vector(31 downto 0) := e.instr;
      variable op : integer := op_of(instr);
      variable funct : integer := to_integer(unsigned(instr(9 downto 0)));
      variable imm15 : integer := to_integer(signed(instr(14 downto 0)));
      variable imm15u : u64 :=
        unsigned(resize(signed(instr(14 downto 0)), 64));
      variable imm20 : unsigned(19 downto 0) := unsigned(instr(19 downto 0));
      variable opa : u64 := q.val1(63 downto 0);
      variable opb : u64 := q.val2(63 downto 0);
      procedure set_result_b(v : u64) is
      begin
        e.result := resize(v, VALUE_WIDTH);
        e.result_ready := true;
        e.done := true;
        wakeup(ri, resize(v, VALUE_WIDTH));
      end procedure;
      procedure set_illegal_b is
      begin
        e.trap := true;
        e.cause := to_unsigned(2, 64);
        e.tval := resize(unsigned(instr), 64);
        e.done := true;
      end procedure;
    begin
      if instr = x"00000000" then
        set_illegal_b;
      elsif op = 16#00# then                                   -- ALU_R
        if funct > 40 then
          set_illegal_b;
        elsif is_unary(funct) and instr(14 downto 10) /= "00000" then
          set_illegal_b;
        else
          set_result_b(alu_r(funct, opa, opb));
        end if;
      elsif op >= 16#01# and op <= 16#06# then                 -- imm ALU
        case op is
          when 16#01# => set_result_b(opa + imm15u);
          when 16#02# => set_result_b(opa and imm15u);
          when 16#03# => set_result_b(opa or imm15u);
          when 16#04# => set_result_b(opa xor imm15u);
          when 16#05# =>
            if signed(opa) < imm15 then
              set_result_b(to_unsigned(1, 64));
            else set_result_b((others => '0')); end if;
          when others =>
            if opa < imm15u then set_result_b(to_unsigned(1, 64));
            else set_result_b((others => '0')); end if;
        end case;
      elsif op = 16#0D# then                                   -- ADDIW
        set_result_b(sext32(opa(31 downto 0)
                          + unsigned(to_signed(imm15, 32))));
      elsif (op >= 16#07# and op <= 16#09#)
            or (op >= 16#0E# and op <= 16#10#) then            -- shift-imm
        if instr(14 downto 6) /= "000000000" then
          set_illegal_b;
        else
          case op is
            when 16#07# => set_result_b(shift_left(opa,
              to_integer(unsigned(instr(5 downto 0)))));
            when 16#08# => set_result_b(shift_right(opa,
              to_integer(unsigned(instr(5 downto 0)))));
            when 16#09# => set_result_b(unsigned(shift_right(signed(opa),
              to_integer(unsigned(instr(5 downto 0))))));
            when 16#0E# => set_result_b(sext32(shift_left(opa(31 downto 0),
              to_integer(unsigned(instr(4 downto 0))))));
            when 16#0F# => set_result_b(sext32(shift_right(opa(31 downto 0),
              to_integer(unsigned(instr(4 downto 0))))));
            when others => set_result_b(sext32(unsigned(shift_right(
              signed(opa(31 downto 0)),
              to_integer(unsigned(instr(4 downto 0)))))));
          end case;
        end if;
      elsif op = 16#0A# then                                   -- LUI
        set_result_b(sext32(imm20 & x"000"));
      elsif op = 16#0B# then                                   -- AUIPC
        set_result_b(e.pc + sext32(imm20 & x"000"));
      elsif op = 16#0C# then                                   -- LI20
        set_result_b(unsigned(resize(signed(imm20), 64)));
      else
        set_illegal_b;   -- unreachable via is_simple_alu
      end if;
      rob_result_v(ri) := e.result;
      rob_result_ready_v(ri) := e.result_ready;
      rob_done_v(ri) := e.done;
      rob_trap_v(ri) := e.trap;
      rob_cause_v(ri) := e.cause;
      rob_tval_v(ri) := e.tval;
      iq_valid_v(iq_idx) := false;
    end procedure;

    ----------------------------------------------------------------
    -- cycle-local variables
    ----------------------------------------------------------------
    variable e_v : rob_entry_t;
    variable q_v : iq_entry_t;
    variable l_v : lsq_entry_t;
    variable mmio_result_v : u128;
    variable committed_v : natural range 0 to 2;
    variable action_v : integer;
    variable act_v : u64;
    variable irq_num_v : natural range 0 to 15;
    variable hit_v : boolean;
    variable way_v, victim_v, set_v : natural;
    variable line_v : line_t;
    variable raw_v : u64;
    variable raw2_v : u64;
    variable cap_stall_v : boolean;
    variable lane_a_v, lane_b_v : integer range -1 to IQ_N - 1;
    variable lane_a_seq_v, lane_b_seq_v :
      natural range 0 to SEQ_MAX;
    variable lane_b2_v : integer range -1 to IQ_N - 1;
    variable lane_b2_seq_v : natural range 0 to SEQ_MAX;
    variable blk_store_seq_v, blk_unknown_seq_v, blk_lc_seq_v :
      natural range 0 to SEQ_MAX;
    variable blk_store_valid_v, blk_unknown_valid_v,
             blk_lc_valid_v : boolean;
    variable ready_v : boolean;
    variable addr_v : u64;
    variable dispatched_v : natural range 0 to 2;
    variable fetched_v : natural range 0 to 2;
    variable fq_e_v : fq_entry_t;
    variable op_v : integer;
    variable iq_free_v, lsq_free_v : integer;
    variable kind_v : integer;
    variable src_reg_v : natural range 0 to 31;
    variable pred_next_v : u64;
    variable pred_taken_v : boolean;
    variable btb_idx_v : natural;
    variable instr_v : std_logic_vector(31 downto 0);
    variable ffault_v : boolean;
    variable fcause_v : u64;
    variable chunk_v : std_logic_vector(63 downto 0);
    variable cap_tag_v : natural range 0 to ROB_N - 1;
    variable cap_val_v : u128;
    variable cap_wait_v : boolean;
    variable tstatus_v : integer;
    variable fpa_v : u64;
    variable rd_ready_v : boolean;
    variable coh_ready_v : boolean;
    variable coh_state_v : natural;
    variable dfill_started_v : boolean;

  begin
    if rising_edge(clk) then
      if rst = '1' then
        regs_v := (others => (others => '0'));
        vregs_v := (others => (others => '0'));
        kregs_v := (0 => (others => '1'),
                    others => (others => '0'));
        mode_s_v := true;
        fcsr_v := (others => '0'); sstatus_v := (others => '0');
        sie_v := (others => '0'); stvec_v := (others => '0');
        sscratch_v := (others => '0'); sepc_v := (others => '0');
        scause_v := (others => '0'); stval_v := (others => '0');
        sip_sw_v := false; stimecmp_v := (others => '1');
        ptbr_v := (others => '0'); pmpcfg_v := (others => '0');
        pmpaddr_v := (others => (others => '0'));
        pmp_reg_v := PMP_REGS_EMPTY;
        cycle_v := (others => '0'); time_v := (others => '0');
        instret_v := (others => '0');
        res_valid_v := false; res_line_v := (others => '0');
        halted_v := false; halt_pc_v := (others => '0');
        cause_v := (others => '0');
        pc_fetch_v := to_unsigned(RESET_PC, 64);
        fq_count_v := 0; fetch_stop_v := false; i_missed_v := false;
        rob_head_v := 0; rob_tail_v := 0; rob_count_v := 0;
        for i in 0 to ROB_N - 1 loop rob_store(i, ROB_EMPTY); end loop;
        for i in 0 to IQ_N - 1 loop iq_clear(i); end loop;
        for i in 0 to LSQ_N - 1 loop lsq_clear(i); end loop;
        rat_valid_v := (others => false);
        frat_valid_v := (others => false);
        krat_valid_v := (others => false);
        seq_next_v := 0;
        serial_in_rob_v := false;
        slow_busy_v := false;
        slow_epoch_v := false;
        slow_start_pending_v := false;
        slow_ack_req_v := false;
        slow_cancel_req_v := false;
        slow_start_valid_r <= '0';
        slow_done_ack_r <= '0';
        slow_cancel_valid_r <= '0';
        ic_valid_v := (others => (others => false));
        dc_valid_v := (others => (others => false));
        dc_dirty_v := (others => (others => false));
        dc_mesi_v := (others => (others => "00"));
        coh_token_valid_v := false; coh_req_valid_v := false;
        snoop_ack_v := false; mmio_req_v := false;
        ic_hits_v := (others => '0'); ic_misses_v := (others => '0');
        dc_hits_v := (others => '0'); dc_misses_v := (others => '0');
        perf_rob_full_v := (others => '0');
        perf_iq_full_v := (others => '0');
        perf_lsq_full_v := (others => '0');
        perf_mispred_v := (others => '0');
        perf_fetch_bub_v := (others => '0');
        perf_slow_busy_v := (others => '0');
        cstate_v := C_IDLE; beat_v := 0;
        btb_v := (others => (valid => false, tag => (others => '0'),
                             target => (others => '0')));
        pht_v := (others => "10");
        ghr_v := 0;
        mmio_inflight_v := false;
        port_owner_v := 0;
        itlb_v := (others => TLB_EMPTY);
        dtlb_v := (others => TLB_EMPTY);
        itlb_rr_v := 0; dtlb_rr_v := 0;
        walk_active_v := false; walk_done_v := false;
        dc_pend_v := false; dc_pend_ready_v := false;
        dc_bypass_valid_v := false; dc_wr_used_v := false;
        imem_addr_r <= std_logic_vector(to_unsigned(RESET_PC, 64));
        dmem_addr_r <= (others => '0');
        dmem_wdata_r <= (others => '0');
        dmem_we_r <= '0'; dmem_re_r <= '0'; dmem_size_r <= x"8";
        mem_req_valid_r <= '0'; mem_req_write_r <= '0';
        mem_req_imem_r <= '0';
        dbg_pc_r <= std_logic_vector(to_unsigned(RESET_PC, 64));
        dbg_halted_r <= '0';
        dbg_cause_r <= (others => '0');
        ic_hits_r <= (others => '0'); ic_misses_r <= (others => '0');
        dc_hits_r <= (others => '0'); dc_misses_r <= (others => '0');
        regs_sig <= (others => (others => '0'));
        trace_count_v := 0; trace_wide_v := "00";
        trace_mispredict_v := false; trace_rob_full_v := false;
        trace_valid_r <= "00"; trace_wide_r <= "00";
        trace_mispredict_r <= '0'; trace_rob_full_r <= '0';
        store_commit_valid_r <= '0'; snoop_flush_valid_r <= '0';
        snoop_ack_r <= '0'; coh_req_valid_r <= '0'; coh_install_ack_r <= '0';
        mmio_req_r <= '0';
        snoop_pending_v := false;

      elsif halted_v then
        trace_valid_r <= "00"; trace_wide_r <= "00";
        trace_mispredict_r <= '0'; trace_rob_full_r <= '0';
        store_commit_valid_r <= '0';
        mem_req_valid_r <= '0'; mem_req_write_r <= '0';
        mem_req_imem_r <= '0';
        snoop_flush_valid_v := false; snoop_ack_v := false;
        -- Area cut: snoop path (async dc_ram read) only when COHERENT.
        if COHERENT then coh_process_snoop; end if;
        if snoop_flush_valid_v then
          snoop_flush_valid_r <= '1';
        else snoop_flush_valid_r <= '0'; end if;
        snoop_flush_addr_r <= snoop_flush_addr_v;
        snoop_flush_data_r <= snoop_flush_data_v;
        if snoop_ack_v then snoop_ack_r <= '1';
        else snoop_ack_r <= '0'; end if;
        coh_req_valid_r <= '0'; mmio_req_r <= '0';
        slow_start_valid_r <= '0';
        slow_done_ack_r <= '0';
        slow_cancel_valid_r <= '0';
        dmem_we_r <= '0';
        dmem_re_r <= '0';
        dbg_halted_r <= '1';
        dbg_pc_r <= std_logic_vector(halt_pc_v);
        dbg_cause_r <= std_logic_vector(cause_v);

      else
        ----------------------------------------------------------
        bc_count_v := 0;
        slow_ack_req_v := false;
        slow_cancel_req_v := false;
        if slow_start_pending_v and slow_start_ack_r = '1' then
          slow_start_pending_v := false;  -- accepted, withdraw
        end if;
        ic_byp_valid_v := false; ic_wr_req_v := false;
        store_commit_valid_v := false;
        snoop_flush_valid_v := false;
        -- C2: capture fabric grant as token, then process
        -- snoop share/invalidate with ack (+dirty flush).
        snoop_ack_v := false;
        mmio_req_v := false;
        if COHERENT and coh_grant_valid = '1'
           and coh_req_valid_v then
          coh_token_valid_v := true;
          coh_token_write_v := coh_req_write_v;
          coh_token_addr_v := coh_req_addr_v;
          coh_token_state_v :=
            to_integer(unsigned(coh_grant_state));
          coh_token_spec_v := coh_req_spec_v;
          coh_install_ack_v := false;
          coh_req_valid_v := false;
        end if;
        -- Area cut: snoop path (async dc_ram read) only when COHERENT.
        if COHERENT then coh_process_snoop; end if;
        dc_wr_used_v := false;
        dc_wr_req_v := false;
        -- Synchronous D-cache RAM read: capture the line for
        -- the request registered last cycle.  This is the only
        -- dc_ram read in the design.
        if dc_pend_v and not dc_pend_ready_v then
          dc_rd_data_v :=
            dc_ram(dc_pend_set_v * CACHE_WAYS + dc_pend_way_v);
          dc_pend_ready_v := true;
        end if;
        -- Phase A: cache miss/writeback FSM beat.  The address for
        -- this beat was driven at the end of last cycle, so the
        -- combinational backing data is valid now.  Other phases
        -- below still run: a fill blocks only the memory port.
        ----------------------------------------------------------
        if mem_ready_i = '0' then
          null;  -- hold fill/writeback beat; see mem_ready_i port
        elsif cstate_v = C_IFILL then
          line_v := fill_line_v;
          for i in 0 to 3 loop
            line_v(beat_v * 32 + i * 8 + 7 downto beat_v * 32 + i * 8)
              := imem_data(i * 8 + 7 downto i * 8);
          end loop;
          fill_line_v := line_v;
          if beat_v = 7 then
            ic_byp_valid_v := true;
            ic_byp_set_v := fsm_set_v; ic_byp_way_v := fsm_way_v;
            ic_byp_data_v := line_v;
            ic_wr_req_v := true;
            ic_tag_v(fsm_set_v, fsm_way_v) := fsm_tag_v;
            ic_valid_v(fsm_set_v, fsm_way_v) := true;
            coh_install_ack_v := true;
            if fsm_way_v = 0 then ic_lru_v(fsm_set_v) := '1';
            else ic_lru_v(fsm_set_v) := '0'; end if;
            cstate_v := C_IDLE; beat_v := 0;
          else
            beat_v := beat_v + 1;
          end if;
        elsif cstate_v = C_DFILL and port_owner_v = 3 then
          line_v := fill_line_v;
          for i in 0 to 7 loop
            line_v(beat_v * 64 + i * 8 + 7 downto beat_v * 64 + i * 8)
              := dmem_rdata(i * 8 + 7 downto i * 8);
          end loop;
          fill_line_v := line_v;
          if beat_v = 3 then
            dc_write(fsm_set_v, fsm_way_v, line_v);
            dc_tag_v(fsm_set_v, fsm_way_v) := fsm_tag_v;
            dc_valid_v(fsm_set_v, fsm_way_v) := true;
            dc_mesi_v(fsm_set_v, fsm_way_v) := to_unsigned(fsm_mesi_v, 2);
            coh_install_ack_v := true;
            dc_dirty_v(fsm_set_v, fsm_way_v) := fsm_mesi_v = 3;
            if fsm_way_v = 0 then dc_lru_v(fsm_set_v) := '1';
            else dc_lru_v(fsm_set_v) := '0'; end if;
            cstate_v := C_IDLE; beat_v := 0;
          else
            beat_v := beat_v + 1;
          end if;
        elsif cstate_v = C_DWB and port_owner_v = 2 then
          -- beat written by the SoC at this edge
          if beat_v = 3 then
            cstate_v := C_DFILL; beat_v := 0;
          else
            beat_v := beat_v + 1;
          end if;
        elsif cstate_v = C_CWB and port_owner_v = 2 then
          if beat_v = 3 then
            dc_dirty_v(fsm_set_v, fsm_way_v) := false;
            if cwb_op_v = 3 then          -- flush: clean+invalidate
              dc_valid_v(fsm_set_v, fsm_way_v) := false;
              dc_mesi_v(fsm_set_v, fsm_way_v) := "00";
            elsif dc_mesi_v(fsm_set_v, fsm_way_v) = 3 then
              dc_mesi_v(fsm_set_v, fsm_way_v) := "10";  -- M->E clean
            end if;
            cstate_v := C_IDLE; beat_v := 0;
          else
            beat_v := beat_v + 1;
          end if;
        end if;

        committed_v := 0;
        trace_count_v := 0; trace_wide_v := "00";
        trace_mispredict_v := false; trace_rob_full_v := false;

        ----------------------------------------------------------
        -- Phase B: complete a serialised MMIO access driven last
        -- cycle.  The UART side effect happens at this edge in the
        -- SoC; the load result is captured and broadcast now.
        ----------------------------------------------------------
        if mmio_inflight_v and mem_ready_i = '1' then
          e_v := rob_load(rob_head_v);
          if e_v.is_load then
            raw_v := unsigned(dmem_rdata);
            case e_v.size is
              when 1 =>
                if e_v.sign then
                  mmio_result_v := resize(
                    unsigned(resize(signed(raw_v(7 downto 0)), 64)),
                    128);
                else
                  mmio_result_v :=
                    resize(raw_v(7 downto 0), 128);
                end if;
              when 2 =>
                if e_v.sign then
                  mmio_result_v := resize(
                    unsigned(resize(signed(raw_v(15 downto 0)), 64)),
                    128);
                else
                  mmio_result_v :=
                    resize(raw_v(15 downto 0), 128);
                end if;
              when 4 =>
                if op_of(e_v.instr) = 16#30# then   -- FLW: NaN-box
                  mmio_result_v :=
                    resize(fp_box(0, raw_v), 128);
                elsif e_v.sign then
                  mmio_result_v :=
                    resize(sext32(raw_v(31 downto 0)), 128);
                else
                  mmio_result_v :=
                    resize(raw_v(31 downto 0), 128);
                end if;
              when others =>
                mmio_result_v := resize(raw_v, 128);
            end case;
            rob_result_v(rob_head_v) := resize(mmio_result_v, VALUE_WIDTH);
            rob_result_ready_v(rob_head_v) := true;
            wakeup(rob_head_v, resize(mmio_result_v, VALUE_WIDTH));
          end if;
          commit_pop;
          -- No second commit this cycle: the SoC side effect lands
          -- at this cycle's closing edge, so a younger instruction
          -- (e.g. a CSR sip read, WFI, or an interrupt check against
          -- the new pin levels) must observe it from the next cycle,
          -- exactly as program order requires.
          committed_v := 2;
          mmio_inflight_v := false;
        end if;

        ----------------------------------------------------------
        -- Phase B2: page-table walker step (Stage 5).  Runs after
        -- the MMIO completion so it never starts a D fill on a
        -- cycle whose port drive belongs to the UART access.
        ----------------------------------------------------------
        walk_step;

        ----------------------------------------------------------
        -- Phase C: interrupt at the commit boundary.  Taken before
        -- the head instruction commits (sepc = its PC, it re-executes
        -- after ERET); a trapping head traps first, WFI wakes and
        -- retires first.  Everything in flight is flushed; nothing
        -- younger has acted architecturally.
        ----------------------------------------------------------
        act_v := sie_v and pending_vec;
        irq_num_v := 0;
        if act_v(9) = '1' then irq_num_v := 9;
        elsif act_v(5) = '1' then irq_num_v := 5;
        elsif act_v(1) = '1' then irq_num_v := 1;
        end if;
        if sstatus_v(0) = '1' and act_v /= 0 and rob_count_v > 0
           and not rob_trap_v(rob_head_v)
           and not (rob_serial_v(rob_head_v)
                    and op_of(rob_instr_v(rob_head_v)) = 16#40#
                    and to_integer(unsigned(
                          rob_instr_v(rob_head_v)(14 downto 0))) = 2
                    and rob_instr_v(rob_head_v)(24 downto 15)
                        = "0000000000") then
          raw_v := (others => '0');
          raw_v(63) := '1';
          raw_v(3 downto 0) := to_unsigned(irq_num_v, 4);
          trap_dispatch(raw_v, (others => '0'),
                        rob_pc_v(rob_head_v), irq_num_v);
        else
          --------------------------------------------------------
          -- Phase D: in-order commit, up to 2 per cycle.  Stores
          -- write the D-cache here (fill first on a miss), MMIO
          -- starts its serialised port cycle here, serialising
          -- instructions execute here, traps dispatch here.
          --------------------------------------------------------
          for commit_iter in 0 to COMMIT_PER_CYCLE - 1 loop
            exit when committed_v >= COMMIT_PER_CYCLE or rob_count_v = 0;
            e_v := rob_load(rob_head_v);
            if e_v.trap then
              trap_dispatch(e_v.cause, e_v.tval, e_v.pc,
                            to_integer(e_v.cause(15 downto 0)));
              exit;
            elsif e_v.serial then
              exec_serial_head(action_v);
              if action_v = 0 then
                committed_v := committed_v + 1;
              end if;
              exit;   -- serialising ops commit alone / stall / trap
            elsif not e_v.done then
              exit;
            elsif e_v.mmio and mmio_inflight_v then
              exit;   -- wait-state MMIO beat held; do not reissue
            elsif e_v.mmio and cstate_v /= C_IDLE then
              exit;   -- memory port busy with a fill; retry
            elsif e_v.mmio and COHERENT and mmio_grant_i = '0' then
              mmio_req_v := true;  -- stall, never drop (C2)
              exit;
            elsif e_v.mmio then
              mmio_req_v := true;
              -- drive the port for next cycle; commit completes in
              -- phase B of that cycle, exactly one side effect.
              mmio_inflight_v := true;
              mmio_addr_v := e_v.addr;
              mmio_size_v := e_v.size;
              mmio_we_v := e_v.is_store;
              if e_v.is_store and e_v.lsq >= 0 then
                mmio_wdata_v := lsq_data_v(e_v.lsq)(63 downto 0);
              else
                mmio_wdata_v := (others => '0');
              end if;
              exit;
            elsif e_v.is_store and e_v.lsq >= 0
                  and lsq_mask_v(e_v.lsq) = 0 then
              commit_pop;              -- VST mask=0: no memory action
              committed_v := committed_v + 1;
            elsif e_v.is_store then
              cache_lookup(1, e_v.addr, hit_v, way_v, victim_v, set_v);
              coh_ready_v := true;
              if hit_v and COHERENT
                 and dc_mesi_v(set_v, way_v) = 1 then
                coh_acquire(e_v.addr, true,
                            coh_ready_v, coh_state_v);
              end if;
              if hit_v and not coh_ready_v then
                exit;   -- BusUpgr in flight; retry commit
              elsif hit_v and dc_wr_used_v then
                exit;   -- RAM write port taken this cycle; retry
              elsif hit_v then
                dc_read_req(3, to_unsigned(e_v.seq, 64), set_v,
                            way_v, rd_ready_v, line_v);
                if not rd_ready_v then
                  exit; -- read port queued; retry next cycle
                end if;
                if not e_v.mem_missed then
                  dc_hits_v := dc_hits_v + 1;
                end if;
                if way_v = 0 then dc_lru_v(set_v) := '1';
                else dc_lru_v(set_v) := '0'; end if;
                if e_v.lsq >= 0 then
                  line_v := merge_line(
                    line_v, to_integer(e_v.addr(4 downto 0)),
                    resize(lsq_data_v(e_v.lsq), 128), e_v.size,
                    lsq_mask_v(e_v.lsq));
                end if;
                dc_write(set_v, way_v, line_v);
                dc_dirty_v(set_v, way_v) := true;
                dc_mesi_v(set_v, way_v) := "11"; coh_installed;
                for wi in 0 to CACHE_WAYS - 1 loop
                  if ic_valid_v(set_v, wi)
                     and ic_tag_v(set_v, wi)
                         = cache_tag(e_v.addr) then
                    ic_valid_v(set_v, wi) := false;
                  end if;
                end loop;
                store_commit_valid_v := true;
                store_commit_addr_v := e_v.addr;
                if res_valid_v
                   and shift_right(e_v.addr, 5)
                       = shift_right(res_line_v, 5) then
                  res_valid_v := false;  -- store to reserved line
                end if;
                commit_pop;
                committed_v := committed_v + 1;
              elsif cstate_v = C_IDLE then
                dc_read_cancel(3, to_unsigned(e_v.seq, 64));
                start_dfill(e_v.addr, set_v, victim_v,
                            dfill_started_v, true);
                if dfill_started_v then
                  dc_misses_v := dc_misses_v + 1;
                  rob_mem_missed_v(rob_head_v) := true;
                end if;
                exit;
              else
                exit;   -- memory port busy; ALU work continues
              end if;
            else
              commit_pop;
              committed_v := committed_v + 1;
            end if;
          end loop;
        end if;

        ----------------------------------------------------------
        -- Phase E: issue select + execute, 2-wide.  Lane A takes the
        -- oldest ready non-simple instruction if any (else the oldest
        -- ready), lane B the oldest ready simple-ALU instruction.
        -- Ready = all renamed sources woken.  A RAM load also needs
        -- every older store's address known (so forwarding/overlap
        -- is decidable) and the memory port free.  Wakeup from this
        -- cycle's executes makes dependents issuable next cycle
        -- (1-cycle execute latency, no same-cycle bypass chains).
        ----------------------------------------------------------
        if slow_busy_v then
          if PERF_COUNTERS then perf_slow_busy_v := perf_slow_busy_v + 1; end if;
        end if;
        -- Fit8: consume slow done (registered by slow_unit).
        -- Stale done (flushed op, epoch/seq mismatch) is acked
        -- and discarded so the unit can accept the next start.
        if slow_done_valid_r = '1' then
          slow_ack_req_v := true;
          if slow_busy_v
             and (slow_done_epoch_r = '1') = slow_epoch_v
             and slow_done_seq_r = slow_seq_v
             and slow_done_rob_r = slow_rob_v then
            rob_result_v(slow_rob_v) :=
              resize(slow_done_result_r, VALUE_WIDTH);
            rob_result_ready_v(slow_rob_v) := true;
            rob_done_v(slow_rob_v) := true;
            if slow_done_set_flags_r = '1' then
              rob_fp_flags_v(slow_rob_v) := slow_done_flags_r;
            end if;
            wakeup(slow_rob_v,
                   resize(slow_done_result_r, VALUE_WIDTH));
            slow_busy_v := false;
          end if;
        end if;
        -- Oldest-blocker snapshot (slice 1): each old per-entry
        -- existence scan "some blocker older than me" is exactly
        -- "oldest blocker older than me" (unique seqs, window far
        -- inside seq_lt half-range; self seq never blocks itself).
        -- Taken after slow_step, same state the scans observed;
        -- nothing mutates LSQ/ROB/ptbr/cstate during select.
        blk_store_valid_v := false;
        blk_unknown_valid_v := false;
        for s in 0 to LSQ_N - 1 loop
          if lsq_valid_v(s) and lsq_is_store_v(s) then
            if not blk_store_valid_v
               or seq_lt(lsq_seq_v(s), blk_store_seq_v) then
              blk_store_seq_v := lsq_seq_v(s);
              blk_store_valid_v := true;
            end if;
            if not lsq_addr_known_v(s)
               and (not blk_unknown_valid_v
                    or seq_lt(lsq_seq_v(s), blk_unknown_seq_v)) then
              blk_unknown_seq_v := lsq_seq_v(s);
              blk_unknown_valid_v := true;
            end if;
          end if;
        end loop;
        blk_lc_valid_v := false;
        if COHERENT then
          -- TSO load-load order: a younger load must not perform
          -- before an older load/branch resolves (MP).  Scan
          -- domain preserved exactly: oi < rob_count from head.
          for oi in 0 to ROB_N - 1 loop
            if oi < rob_count_v
               and (rob_is_load_v(rob_wrap(rob_head_v + oi))
                    or rob_is_cond_v(rob_wrap(rob_head_v + oi)))
               and not rob_done_v(rob_wrap(rob_head_v + oi))
               and (not blk_lc_valid_v
                    or seq_lt(rob_seq_v(rob_wrap(rob_head_v + oi)),
                              blk_lc_seq_v)) then
              blk_lc_seq_v := rob_seq_v(rob_wrap(rob_head_v + oi));
              blk_lc_valid_v := true;
            end if;
          end loop;
        end if;
        lane_a_v := -1; lane_b_v := -1; lane_b2_v := -1;
        lane_a_seq_v := 0; lane_b_seq_v := 0; lane_b2_seq_v := 0;
        for i in 0 to IQ_N - 1 loop
          if iq_valid_v(i) and iq_rdy1_v(i) and iq_rdy2_v(i)
             and iq_rdy3_v(i) and iq_rdy4_v(i) then
            ready_v := true;
            if iq_is_store_v(i) and ptbr_v(63) = '1' then
              -- walk sees older stores done; memory port free
              if cstate_v /= C_IDLE
                 or (blk_store_valid_v
                     and seq_lt(blk_store_seq_v, iq_seq_v(i))) then
                ready_v := false;
              end if;
            end if;
            if iq_is_load_v(i) then
              if COHERENT and blk_lc_valid_v
                 and seq_lt(blk_lc_seq_v, iq_seq_v(i)) then
                ready_v := false;
              end if;
              if ptbr_v(63) = '1' then
                -- load walk must see every older store committed
                if blk_store_valid_v
                   and seq_lt(blk_store_seq_v, iq_seq_v(i)) then
                  ready_v := false;
                end if;
              elsif blk_unknown_valid_v
                    and seq_lt(blk_unknown_seq_v, iq_seq_v(i)) then
                ready_v := false;
              end if;
              if cstate_v /= C_IDLE then
                addr_v := iq_val1_v(i)(63 downto 0)
                  + unsigned(resize(iq_mem_off_v(i), 64));
                if ptbr_v(63) = '1'
                   or addr_v < to_unsigned(RAM_SIZE, 64) then
                  ready_v := false;
                end if;
              end if;
            end if;
            if slow_busy_v and iq_slow_v(i) then
              ready_v := false;
            end if;
            if ready_v then
              if iq_simple_v(i) then
                -- Track oldest + second-oldest simple in one pass
                -- (replaces lane-B rescan).  Exact because simple
                -- ops are never load/store/slow (disjoint op
                -- ranges), so every valid+rdy+simple entry was
                -- ready here, as the old rescan assumed.
                if lane_b_v = -1
                   or seq_lt(iq_seq_v(i), lane_b_seq_v) then
                  lane_b2_v := lane_b_v;
                  lane_b2_seq_v := lane_b_seq_v;
                  lane_b_v := i; lane_b_seq_v := iq_seq_v(i);
                elsif lane_b2_v = -1
                      or seq_lt(iq_seq_v(i), lane_b2_seq_v) then
                  lane_b2_v := i; lane_b2_seq_v := iq_seq_v(i);
                end if;
              elsif lane_a_v = -1
                    or seq_lt(iq_seq_v(i), lane_a_seq_v) then
                lane_a_v := i; lane_a_seq_v := iq_seq_v(i);
              end if;
            end if;
          end if;
        end loop;
        if lane_a_v = -1 and lane_b_v /= -1 then
          -- no full-lane work: oldest simple to lane A, second
          -- oldest simple to lane B.
          lane_a_v := lane_b_v; lane_a_seq_v := lane_b_seq_v;
          lane_b_v := lane_b2_v; lane_b_seq_v := lane_b2_seq_v;
        end if;
        -- A load holding the D-cache read grant issues first:
        -- every other D-cache client is queued behind it, and
        -- an older load selected instead would deadlock (it
        -- cannot request while the grant is held).
        if dc_pend_v and dc_pend_ready_v
           and dc_pend_client_v = 2 then
          for i in 0 to IQ_N - 1 loop
            if iq_valid_v(i)
               and iq_seq_v(i) = to_integer(
                     dc_pend_key_v(11 downto 0)) then
              if lane_b_v = i then
                lane_b_v := -1; lane_b_seq_v := 0;
              end if;
              lane_a_v := i;
              lane_a_seq_v := iq_seq_v(i);
            end if;
          end loop;
        end if;
        if lane_a_v /= -1 then
          execute_iq(lane_a_v);
        end if;
        if ISSUE_PER_CYCLE >= 2 and lane_b_v /= -1
           and iq_valid_v(lane_b_v) then  -- fit9: 1 = lane A only
          -- lane B is simple-ALU only; if lane A was a mispredicted
          -- branch, flush_younger already invalidated younger IQ
          -- entries, so the valid check is the guard.
          execute_simple_b(lane_b_v);
        end if;

        ----------------------------------------------------------
        apply_broadcasts;

        -- Register the next hitting load's D-cache read in the
        -- cycle the port frees (DECISIONS #40), so it captures
        -- and consumes next cycle instead of requesting then.
        -- Area cut: dc_load_prefetch call removed (pure optimisation,
        -- correctness never depends on it; load-hit throughput only).
        -- dc_load_prefetch;

        -- Phase F: rename/dispatch, up to 2 per cycle in program
        -- order.  Sources capture from the architectural file, a
        -- completed ROB entry, or wait on its tag; the RAT then
        -- points at this entry for younger readers (WAW/WAR gone).
        -- Dispatch stalls on ROB/IQ/LSQ full (backpressure, never
        -- loss) and behind a serialising instruction.
        ----------------------------------------------------------
        dispatched_v := 0;
        for dispatch_iter in 0 to DISPATCH_PER_CYCLE - 1 loop
          exit when dispatched_v >= DISPATCH_PER_CYCLE or fq_count_v = 0;
          fq_e_v := fq_v(0);
          op_v := op_of(fq_e_v.instr);
          if rob_count_v = ROB_N then
            trace_rob_full_v := true;
            if dispatch_iter = 0 then
              if PERF_COUNTERS then perf_rob_full_v := perf_rob_full_v + 1; end if;
            end if;
            exit;
          end if;
          if serial_in_rob_v then
            exit;
          end if;
          -- free IQ / LSQ slots
          iq_free_v := -1; lsq_free_v := -1;
          for i in 0 to IQ_N - 1 loop
            if not iq_valid_v(i) and iq_free_v = -1 then
              iq_free_v := i;
            end if;
          end loop;
          for i in 0 to LSQ_N - 1 loop
            if not lsq_valid_v(i) and lsq_free_v = -1 then
              lsq_free_v := i;
            end if;
          end loop;
          if not fq_e_v.ffault and not is_serial_op(op_v)
             and op_v /= 16#1F# and iq_free_v = -1 then
            if dispatch_iter = 0 then
              if PERF_COUNTERS then perf_iq_full_v := perf_iq_full_v + 1; end if;
            end if;
            exit;
          end if;
          if not fq_e_v.ffault
             and (is_load_op(op_v) or is_store_op(op_v))
             and lsq_free_v = -1 then
            if dispatch_iter = 0 then
              if PERF_COUNTERS then perf_lsq_full_v := perf_lsq_full_v + 1; end if;
            end if;
            exit;
          end if;
          -- Serialising operands (CSR register form / CACHE
          -- address / atomic rs1, plus atomic rs2 for SC/AMO)
          -- must be capturable now; dispatch waits for producers.
          -- Captured before the RAT update below, so rd = rs1/rs2
          -- reads the old value, as program order requires.
          raw_v := (others => '0');
          raw2_v := (others => '0');
          cap_stall_v := false;
          if not fq_e_v.ffault and is_serial_op(op_v)
             and ((op_v >= 16#41# and op_v <= 16#43#)
                  or op_v >= 16#47#) then
            for cap in 1 to 2 loop
              if cap = 1 or op_v = 16#49# or op_v = 16#4A# then
                if cap = 1 then
                  src_reg_v := to_integer(
                    unsigned(fq_e_v.instr(19 downto 15)));
                else
                  src_reg_v := to_integer(
                    unsigned(fq_e_v.instr(14 downto 10)));
                end if;
                if src_reg_v = 0 then
                  null;                      -- value 0
                elsif rat_valid_v(src_reg_v) then
                  if rob_result_ready_v(rat_tag_v(src_reg_v)) then
                    if cap = 1 then
                      raw_v := rob_result_v(rat_tag_v(src_reg_v))
                                 (63 downto 0);
                    else
                      raw2_v := rob_result_v(rat_tag_v(src_reg_v))
                                  (63 downto 0);
                    end if;
                  else
                    cap_stall_v := true;     -- producer not done
                  end if;
                elsif cap = 1 then
                  raw_v := regs_v(src_reg_v);
                else
                  raw2_v := regs_v(src_reg_v);
                end if;
              end if;
            end loop;
          end if;
          if cap_stall_v then
            exit;
          end if;
          -- allocate ROB entry
          e_v := ROB_EMPTY;
          e_v.valid := true;
          e_v.seq := seq_next_v;
          if seq_next_v = SEQ_MAX then seq_next_v := 0; else seq_next_v := seq_next_v + 1; end if;
          e_v.pc := fq_e_v.pc;
          e_v.instr := fq_e_v.instr;
          e_v.ffault := fq_e_v.ffault;
          e_v.rd := to_integer(unsigned(fq_e_v.instr(24 downto 20)));
          e_v.pred_next := fq_e_v.pred_next;
          e_v.pred_ghr := fq_e_v.pred_ghr;
          e_v.is_cond := fq_e_v.is_cond;
          if fq_e_v.ffault then
            e_v.trap := true;
            e_v.cause := fq_e_v.fcause;
            e_v.tval := fq_e_v.pc;
            e_v.done := true;
          elsif is_serial_op(op_v) then
            e_v.serial := true;
            e_v.done := true;       -- executes at commit head
            e_v.write_rd := writes_rd(fq_e_v.instr);
            e_v.src_val := raw_v;
            e_v.src2_val := raw2_v;
          else
            e_v.write_rd := writes_rd(fq_e_v.instr);
            e_v.write_fp := dest_kind(fq_e_v.instr) = 2;
            e_v.write_mask := dest_kind(fq_e_v.instr) = 3;
            e_v.is_fp := is_fp_op(op_v)
                         or vec_is_fp_arith(fq_e_v.instr);
            e_v.is_vec := is_vec_op(op_v);
            e_v.is_load := is_load_op(op_v);
            e_v.is_store := is_store_op(op_v);
            if op_v = 16#1F# then
              e_v.done := true;     -- PREFETCH: no IQ entry needed
            end if;
            if e_v.is_load or e_v.is_store then
              e_v.lsq := lsq_free_v;
              l_v := LSQ_EMPTY;
              l_v.valid := true;
              l_v.seq := e_v.seq;
              l_v.rob_idx := rob_tail_v;
              l_v.is_store := e_v.is_store;
              l_v.size := mem_size_of(op_v);
              lsq_store(lsq_free_v, l_v);
            end if;
            if op_v /= 16#1F# then
              -- IQ entry with renamed sources (local + one store)
              q_v := IQ_EMPTY;
              q_v.valid := true;
              q_v.rob_idx := rob_tail_v;
              q_v.seq := e_v.seq;
              iq_simple_v(iq_free_v) := is_simple_alu(fq_e_v.instr);
              iq_slow_v(iq_free_v) := is_slow_op(fq_e_v.instr);
              iq_is_load_v(iq_free_v) := e_v.is_load;
              iq_is_store_v(iq_free_v) := e_v.is_store;
              if op_v = 16#38# then
                iq_mem_off_v(iq_free_v) := shift_left(
                  resize(signed(fq_e_v.instr(14 downto 3)), 16), 4);
              else
                iq_mem_off_v(iq_free_v) :=
                  resize(signed(fq_e_v.instr(14 downto 0)), 16);
              end if;
              for src in 1 to 4 loop
                kind_v := src_kind(fq_e_v.instr, src);
                if kind_v /= 0 then
                  if src = 1 then
                    src_reg_v :=
                      to_integer(unsigned(fq_e_v.instr(19 downto 15)));
                    if kind_v = 3 then
                      src_reg_v := to_integer(
                        unsigned(fq_e_v.instr(17 downto 15)));
                    end if;
                  elsif src = 2 then
                    if e_v.is_store then
                      src_reg_v :=
                        to_integer(unsigned(fq_e_v.instr(24 downto 20)));
                    elsif kind_v = 3 then
                      src_reg_v := to_integer(
                        unsigned(fq_e_v.instr(12 downto 10)));
                    else
                      src_reg_v :=
                        to_integer(unsigned(fq_e_v.instr(14 downto 10)));
                    end if;
                  elsif src = 3 then
                    if is_vec_op(op_v) then
                      -- old vd (undisturbed/accumulate lanes)
                      src_reg_v :=
                        to_integer(unsigned(fq_e_v.instr(24 downto 20)));
                    else
                      src_reg_v :=
                        to_integer(unsigned(fq_e_v.instr(9 downto 5)));
                    end if;
                  else
                    -- governing mask register
                    src_reg_v :=
                      to_integer(unsigned(fq_e_v.instr(2 downto 0)));
                  end if;
                  -- Capture from the architectural file, a completed
                  -- ROB entry, or wait on its tag.  GPR r0 is zero,
                  -- mask k0 is all-ones; v0 is ordinary.  One read
                  -- port per source slot (DECISIONS #36): value is
                  -- captured once, then routed to the slot.
                  cap_val_v := (others => '0');
                  cap_wait_v := false;
                  if kind_v = 1 and src_reg_v = 0 then
                    null;           -- rdy, value 0 (IQ_EMPTY)
                  elsif kind_v = 3 and src_reg_v = 0 then
                    cap_val_v := resize(x"FFFF", 128);
                  elsif (kind_v = 1 and rat_valid_v(src_reg_v))
                     or (kind_v = 2 and frat_valid_v(src_reg_v))
                     or (kind_v = 3 and krat_valid_v(src_reg_v)) then
                    if kind_v = 1 then
                      cap_tag_v := rat_tag_v(src_reg_v);
                    elsif kind_v = 2 then
                      cap_tag_v := frat_tag_v(src_reg_v);
                    else
                      cap_tag_v := krat_tag_v(src_reg_v);
                    end if;
                    if rob_result_ready_v(cap_tag_v) then
                      cap_val_v := resize(rob_result_v(cap_tag_v), 128);
                    else
                      cap_wait_v := true;
                    end if;
                  elsif kind_v = 1 then
                    cap_val_v := resize(regs_v(src_reg_v), 128);
                  elsif kind_v = 2 then
                    if INCLUDE_FP_VEC then
                      cap_val_v := vregs_v(src_reg_v);
                    end if;  -- else zero (illegal op, traps)
                  else
                    if INCLUDE_FP_VEC then
                      cap_val_v :=
                        resize(kregs_v(src_reg_v), 128);
                    end if;
                  end if;
                  case src is
                    when 1 =>
                      q_v.val1 := resize(cap_val_v, VALUE_WIDTH);
                      if cap_wait_v then
                        q_v.rdy1 := false;
                        q_v.tag1 := cap_tag_v;
                      end if;
                    when 2 =>
                      q_v.val2 := resize(cap_val_v, VALUE_WIDTH);
                      if cap_wait_v then
                        q_v.rdy2 := false;
                        q_v.tag2 := cap_tag_v;
                      end if;
                    when 3 =>
                      q_v.val3 := resize(cap_val_v, VALUE_WIDTH);
                      if cap_wait_v then
                        q_v.rdy3 := false;
                        q_v.tag3 := cap_tag_v;
                      end if;
                    when others =>
                      q_v.val4 := cap_val_v(15 downto 0);
                      if cap_wait_v then
                        q_v.rdy4 := false;
                        q_v.tag4 := cap_tag_v;
                      end if;
                  end case;
                end if;
              end loop;
              iq_store(iq_free_v, q_v);
            end if;
          end if;
          rob_store(rob_tail_v, e_v);
          if e_v.write_rd and e_v.rd /= 0 then
            rat_valid_v(e_v.rd) := true;
            rat_tag_v(e_v.rd) := rob_tail_v;
          end if;
          if e_v.write_fp then
            frat_valid_v(e_v.rd) := true;
            frat_tag_v(e_v.rd) := rob_tail_v;
          end if;
          if e_v.write_mask and e_v.rd /= 0 then
            krat_valid_v(e_v.rd) := true;
            krat_tag_v(e_v.rd) := rob_tail_v;
          end if;
          rob_tail_v := rob_wrap(rob_tail_v + 1);
          rob_count_v := rob_count_v + 1;
          -- pop fetch queue head
          for i in 0 to FQ_N - 2 loop
            fq_v(i) := fq_v(i + 1);
          end loop;
          fq_count_v := fq_count_v - 1;
          dispatched_v := dispatched_v + 1;
          if e_v.serial then
            serial_in_rob_v := true;
            exit;   -- nothing younger dispatches behind it
          end if;
        end loop;

        ----------------------------------------------------------
        -- Phase G: fetch, up to 2 per cycle, BTB+gshare predicted.
        -- Fetch stops after a predicted-taken control transfer, a
        -- serialising instruction or a fetch fault (the latter two
        -- resume only after they commit/flush, so no younger fetch
        -- ever crosses them).  An I-cache miss starts a fill and
        -- fetch waits; D-side fills do not block fetch hits.
        ----------------------------------------------------------
        fetched_v := 0;
        for fetch_iter in 0 to FETCH_PER_CYCLE - 1 loop
          exit when fetched_v >= FETCH_PER_CYCLE or fq_count_v >= FQ_N
                    or fetch_stop_v or halted_v;
          -- fetch fault check (misalign, then page fault, then PMP
          -- on the physical address, then bus)
          ffault_v := false;
          fcause_v := (others => '0');
          fpa_v := pc_fetch_v;
          if pc_fetch_v(1 downto 0) /= "00" then
            ffault_v := true; fcause_v := to_unsigned(0, 64);
          else
            translate_req(0, pc_fetch_v, itlb_v, tstatus_v, fpa_v);
            if tstatus_v = 2 then
              exit;                     -- walk in flight; retry
            elsif tstatus_v = 1 then
              ffault_v := true; fcause_v := to_unsigned(12, 64);
            elsif pmp_fault(pmp_reg_v, mode_sl, fpa_v, 2) then
              -- fpa_v+3 is the same PMP granule (aligned fetch)
              ffault_v := true; fcause_v := to_unsigned(1, 64);
            elsif fpa_v >= to_unsigned(RAM_SIZE, 64)
                  and not (fpa_v >= BOOTROM_BASE
                           and fpa_v + 4 <= BOOTROM_BASE + 16#10000#)
                  then
              ffault_v := true; fcause_v := to_unsigned(1, 64);
            end if;
          end if;
          if ffault_v then
            fq_v(fq_count_v).pc := pc_fetch_v;
            fq_v(fq_count_v).instr := (others => '0');
            fq_v(fq_count_v).ffault := true;
            fq_v(fq_count_v).fcause := fcause_v;
            fq_v(fq_count_v).pred_next := pc_fetch_v + 4;
            fq_v(fq_count_v).pred_ghr := ghr_v;
            fq_v(fq_count_v).is_cond := false;
            fq_count_v := fq_count_v + 1;
            pc_fetch_v := pc_fetch_v + 4;
            fetch_stop_v := true;
            fetched_v := fetched_v + 1;
            exit;
          end if;
          cache_lookup(0, fpa_v, hit_v, way_v, victim_v, set_v);
          if not hit_v then
            if cstate_v = C_IDLE then
              coh_acquire(fpa_v, false, coh_ready_v, coh_state_v, true);
              if coh_ready_v then
                coh_consume;
                if not i_missed_v then
                  ic_misses_v := ic_misses_v + 1;
                end if;
                i_missed_v := true;
                fsm_set_v := set_v;
                fsm_way_v := victim_v;
                fsm_tag_v := cache_tag(fpa_v);
                fsm_addr_v := shift_left(shift_right(fpa_v, 5), 5);
                beat_v := 0;
                cstate_v := C_IFILL;
              end if;
            end if;
            exit;
          end if;
          if ic_byp_valid_v and ic_byp_set_v = set_v
             and ic_byp_way_v = way_v then
            line_v := ic_byp_data_v;
          else
            line_v := ic_ram(set_v * CACHE_WAYS + way_v);
          end if;
          for i in 0 to 3 loop
            instr_v(i * 8 + 7 downto i * 8) := std_logic_vector(
              resize(shift_right(unsigned(line_v),
                to_integer(fpa_v(4 downto 2)) * 32 + i * 8), 8));
          end loop;
          if not i_missed_v then
            ic_hits_v := ic_hits_v + 1;
          end if;
          i_missed_v := false;
          if way_v = 0 then ic_lru_v(set_v) := '1';
          else ic_lru_v(set_v) := '0'; end if;
          op_v := op_of(instr_v);
          -- prediction
          pred_next_v := pc_fetch_v + 4;
          pred_taken_v := false;
          btb_idx_v := to_integer(pc_fetch_v(BTB_IDX_W + 1 downto 2));
          if is_branch_op(op_v) then
            if INCLUDE_PREDICTOR and btb_v(btb_idx_v).valid
               and btb_v(btb_idx_v).tag
                         = pc_fetch_v(29 downto BTB_IDX_W + 2)
               and pht_v(to_integer(
                     unsigned(pc_fetch_v(PHT_IDX_W + 2 downto 3))
                     xor to_unsigned(ghr_v, PHT_IDX_W))) >= 2 then
              pred_taken_v := true;
              pred_next_v := btb_v(btb_idx_v).target;
            end if;
          elsif op_v = 16#2E# then                          -- JAL
            pred_taken_v := true;
            pred_next_v := pc_fetch_v + unsigned(shift_left(
              resize(signed(unsigned(instr_v(19 downto 0))), 64), 2));
          elsif op_v = 16#2F# then                          -- JALR
            if INCLUDE_PREDICTOR and btb_v(btb_idx_v).valid
               and btb_v(btb_idx_v).tag
                         = pc_fetch_v(29 downto BTB_IDX_W + 2) then
              pred_taken_v := true;
              pred_next_v := btb_v(btb_idx_v).target;
            end if;
          end if;
          fq_v(fq_count_v).pc := pc_fetch_v;
          fq_v(fq_count_v).instr := instr_v;
          fq_v(fq_count_v).ffault := false;
          fq_v(fq_count_v).fcause := (others => '0');
          fq_v(fq_count_v).pred_next := pred_next_v;
          fq_v(fq_count_v).pred_ghr := ghr_v;
          fq_v(fq_count_v).is_cond := is_branch_op(op_v);
          fq_count_v := fq_count_v + 1;
          fetched_v := fetched_v + 1;
          if is_branch_op(op_v) then
            ghr_v := ((ghr_v mod (PHT_N / 2)) * 2)
                   + boolean'pos(pred_taken_v);
          end if;
          pc_fetch_v := pred_next_v;
          if pred_taken_v then
            exit;
          end if;
          if is_serial_op(op_v) then
            fetch_stop_v := true;
            exit;
          end if;
        end loop;

        ----------------------------------------------------------
        -- Phase H: counters, port drive for next cycle, debug.
        ----------------------------------------------------------
        if sstatus_v(9) = '0' then                          -- CFREEZE
          cycle_v := cycle_v + 1;
          time_v := time_v + 1;
        end if;
        -- Perf events sampled once per cycle (#38).  Dispatch
        -- stalls and slow-busy are counted at their phases below/
        -- above; mispredict and fetch bubble land here so each
        -- counts at most once per cycle.
        if trace_mispredict_v then
          if PERF_COUNTERS then perf_mispred_v := perf_mispred_v + 1; end if;
        end if;
        if fetched_v = 0 and fq_count_v < FQ_N
           and not fetch_stop_v and not halted_v then
          if PERF_COUNTERS then perf_fetch_bub_v := perf_fetch_bub_v + 1; end if;
        end if;

        if cstate_v = C_IFILL then
          imem_addr_r <= std_logic_vector(
            fsm_addr_v + to_unsigned(beat_v * 4, 64));
        else
          imem_addr_r <= std_logic_vector(pc_fetch_v);
        end if;

        chunk_v := (others => '0');
        if beat_v <= 3 then
          for i in 0 to 7 loop
            chunk_v(i * 8 + 7 downto i * 8) := std_logic_vector(
              resize(shift_right(unsigned(wb_line_v),
                                  beat_v * 64 + i * 8), 8));
          end loop;
        end if;
        mem_req_valid_r <= '0'; mem_req_write_r <= '0';
        mem_req_imem_r <= '0';
        if cstate_v = C_IFILL then
          mem_req_valid_r <= '1'; mem_req_imem_r <= '1';
        end if;
        if mmio_inflight_v then
          mem_req_valid_r <= '1'; mem_req_imem_r <= '0';
          if mmio_we_v then mem_req_write_r <= '1'; end if;
          port_owner_v := 1;
          dmem_addr_r <= std_logic_vector(mmio_addr_v);
          dmem_wdata_r <= std_logic_vector(mmio_wdata_v);
          dmem_size_r <= std_logic_vector(to_unsigned(mmio_size_v, 4));
          if mmio_we_v then
            dmem_we_r <= '1'; dmem_re_r <= '0';
          else
            dmem_we_r <= '0'; dmem_re_r <= '1';
          end if;
        elsif cstate_v = C_DWB or cstate_v = C_CWB then
          mem_req_valid_r <= '1'; mem_req_write_r <= '1';
          port_owner_v := 2;
          dmem_addr_r <= std_logic_vector(
            wb_addr_v + to_unsigned(beat_v * 8, 64));
          dmem_wdata_r <= chunk_v;
          dmem_we_r <= '1'; dmem_re_r <= '0'; dmem_size_r <= x"8";
        elsif cstate_v = C_DFILL then
          mem_req_valid_r <= '1'; mem_req_write_r <= '0';
          port_owner_v := 3;
          dmem_addr_r <= std_logic_vector(
            fsm_addr_v + to_unsigned(beat_v * 8, 64));
          dmem_wdata_r <= (others => '0');
          dmem_we_r <= '0'; dmem_re_r <= '0'; dmem_size_r <= x"8";
        else
          port_owner_v := 0;
          dmem_addr_r <= (others => '0');
          dmem_wdata_r <= (others => '0');
          dmem_we_r <= '0'; dmem_re_r <= '0'; dmem_size_r <= x"8";
        end if;

        if halted_v then
          dbg_pc_r <= std_logic_vector(halt_pc_v);
          dbg_halted_r <= '1';
        else
          dbg_pc_r <= std_logic_vector(pc_fetch_v);
          dbg_halted_r <= '0';
        end if;
        -- Single D-cache RAM write site (see dc_write).
        if dc_wr_req_v then
          dc_ram(dc_bypass_set_v * CACHE_WAYS + dc_bypass_way_v)
            <= dc_bypass_data_v;
        end if;
        if ic_wr_req_v then
          ic_ram(ic_byp_set_v * CACHE_WAYS + ic_byp_way_v)
            <= ic_byp_data_v;
        end if;
        dbg_cause_r <= std_logic_vector(cause_v);
        ic_hits_r <= ic_hits_v; ic_misses_r <= ic_misses_v;
        dc_hits_r <= dc_hits_v; dc_misses_r <= dc_misses_v;
        regs_sig <= regs_v;
        if trace_count_v >= 1 then trace_valid_r(0) <= '1';
        else trace_valid_r(0) <= '0'; end if;
        if trace_count_v >= 2 then trace_valid_r(1) <= '1';
        else trace_valid_r(1) <= '0'; end if;
        trace_wide_r <= trace_wide_v;
        trace_pc0_r <= trace_pc0_v; trace_pc1_r <= trace_pc1_v;
        trace_rd0_r <= to_signed(trace_rd0_v, 8);
        trace_rd1_r <= to_signed(trace_rd1_v, 8);
        trace_val0_r <= trace_val0_v; trace_val1_r <= trace_val1_v;
        if trace_mispredict_v then trace_mispredict_r <= '1';
        else trace_mispredict_r <= '0'; end if;
        trace_mispredict_pc_r <= trace_mispredict_pc_v;
        if trace_rob_full_v then trace_rob_full_r <= '1';
        else trace_rob_full_r <= '0'; end if;
        if store_commit_valid_v then
          store_commit_valid_r <= '1';
        else store_commit_valid_r <= '0'; end if;
        store_commit_addr_r <= store_commit_addr_v;
        if snoop_flush_valid_v then
          snoop_flush_valid_r <= '1';
        else snoop_flush_valid_r <= '0'; end if;
        snoop_flush_addr_r <= snoop_flush_addr_v;
        snoop_flush_data_r <= snoop_flush_data_v;
        if snoop_ack_v then snoop_ack_r <= '1';
        else snoop_ack_r <= '0'; end if;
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
        -- Fit8 slow handshake drive (registered).
        if slow_start_pending_v then
          slow_start_valid_r <= '1';
        else
          slow_start_valid_r <= '0';
        end if;
        slow_start_kind_r <= slow_req_kind_v;
        slow_start_rob_r <= slow_rob_v;
        slow_start_seq_r <= slow_seq_v;
        if slow_epoch_v then slow_start_epoch_r <= '1';
        else slow_start_epoch_r <= '0'; end if;
        slow_start_instr_r <= slow_req_instr_v;
        slow_start_funct_r <= slow_req_funct_v;
        slow_start_a_r <= slow_req_a_v;
        slow_start_b_r <= slow_req_b_v;
        slow_start_c_r <= slow_req_c_v;
        slow_start_kmask_r <= slow_req_kmask_v;
        slow_start_fcsr_r <= slow_req_fcsr_v;
        if slow_ack_req_v then slow_done_ack_r <= '1';
        else slow_done_ack_r <= '0'; end if;
        if slow_cancel_req_v then
          slow_cancel_valid_r <= '1';
          if slow_cancel_epoch_v then
            slow_cancel_epoch_r <= '1';
          else
            slow_cancel_epoch_r <= '0';
          end if;
        else
          slow_cancel_valid_r <= '0';
        end if;
      end if;
    end if;
  end process core;


  ------------------------------------------------------------------
  -- Fit8: slow unit process (split from core mega-process).
  -- Owns all slow_* datapath state; registered handshake with
  -- the core process (see signal declarations).  One op at a
  -- time; done held until acked; cancel by epoch.
  ------------------------------------------------------------------
  slow_unit : process(clk)
    variable slow_busy_v   : boolean := false;
    variable slow_kind_v   : natural range 0 to 5 := 0;
    -- 0 int div/rem, 1 FP div, 2 FP sqrt, 3 vec lanes, 4 oneshot,
    -- 5 int mul (fit10 SERIAL_MUL shift-add)
    variable slow_rob_v    : natural range 0 to ROB_N - 1 := 0;
    variable slow_seq_v    : natural range 0 to SEQ_MAX := 0;
    variable slow_scalar_v : boolean := false;
    variable slow_instr_v  : std_logic_vector(31 downto 0) :=
      (others => '0');
    variable slow_a_v, slow_b_v, slow_old_v : u128 :=
      (others => '0');
    variable slow_kmask_v  : unsigned(15 downto 0) := (others => '0');
    variable slow_fcsr_v   : u64 := (others => '0');
    variable slow_res_v    : u128 := (others => '0');
    variable slow_flags_v  : unsigned(4 downto 0) := (others => '0');
    variable slow_i_v      : natural range 0 to 255 := 0;
    variable slow_lanes_v  : natural range 1 to 16 := 1;
    variable slow_result_v : u64 := (others => '0');
    variable slow_dvd_v    : unsigned(127 downto 0) := (others => '0');
    variable slow_dvs_v    : unsigned(127 downto 0) := (others => '0');
    variable slow_quot_v   : unsigned(127 downto 0) := (others => '0');
    variable slow_rem_v    : unsigned(127 downto 0) := (others => '0');
    variable slow_bit_v    : unsigned(127 downto 0) := (others => '0');
    variable slow_exp_v    : integer := 0;
    variable slow_sign_v   : std_logic := '0';
    variable slow_fmt_v    : integer := 0;
    variable slow_rm_v     : integer := 0;
    variable slow_funct_v  : integer := 0;
    variable slow_negq_v   : boolean := false;
    variable slow_negr_v   : boolean := false;
    variable slow_w32_v    : boolean := false;

    variable slow_epoch_v : boolean := false;
    variable slow_done_pending_v : boolean := false;
    variable slow_start_seen_v : boolean := false;
    ----------------------------------------------------------------
    -- Slow unit start/step (DECISIONS #36), fit8: own process.
    -- Start state computed on accept; finish registers done
    -- for the core to consume (ROB write + wakeup there).
    ----------------------------------------------------------------
    procedure slow_finish(result : u128;
                          flags : unsigned(4 downto 0);
                          set_flags : boolean) is
    begin
      slow_done_valid_r <= '1';
      slow_done_rob_r <= slow_rob_v;
      slow_done_seq_r <= slow_seq_v;
      if slow_epoch_v then slow_done_epoch_r <= '1';
      else slow_done_epoch_r <= '0'; end if;
      slow_done_result_r <= result;
      slow_done_flags_r <= flags;
      if set_flags then slow_done_set_flags_r <= '1';
      else slow_done_set_flags_r <= '0'; end if;
      slow_done_pending_v := true;
      slow_busy_v := false;
    end procedure;

    procedure slow_start_intdiv(ri : natural; seq : natural;
                                funct : integer;
                                opa : u64; opb : u64) is
      variable mag_a, mag_b : u64;
      variable width : natural;
    begin
      slow_busy_v := true;
      slow_rob_v := ri;
      slow_seq_v := seq;
      slow_scalar_v := true;
      slow_funct_v := funct;
      slow_flags_v := (others => '0');
      slow_w32_v := funct >= 34;
      -- Special cases finish as a one-shot next cycle.
      if (funct >= 34 and opb(31 downto 0) = 0)
         or (funct < 34 and opb = 0) then
        slow_kind_v := 4;
        if funct = 14 or funct = 15 then
          slow_result_v := (others => '1');
        elsif funct = 16 or funct = 17 then
          slow_result_v := opa;
        elsif funct = 34 or funct = 35 then
          slow_result_v := (others => '1');
        else
          slow_result_v := sext32(opa(31 downto 0));
        end if;
        return;
      end if;
      if (funct = 14 or funct = 16)
         and opa = x"8000000000000000"
         and opb = x"FFFFFFFFFFFFFFFF" then
        slow_kind_v := 4;
        if funct = 14 then slow_result_v := opa;
        else slow_result_v := (others => '0'); end if;
        return;
      end if;
      if (funct = 34 or funct = 36)
         and opa(31 downto 0) = x"80000000"
         and opb(31 downto 0) = x"FFFFFFFF" then
        slow_kind_v := 4;
        if funct = 34 then
          slow_result_v := sext32(opa(31 downto 0));
        else
          slow_result_v := (others => '0');
        end if;
        return;
      end if;
      slow_kind_v := 0;
      slow_negq_v := false;
      slow_negr_v := false;
      if funct >= 34 then
        width := 32;
        mag_a := resize(opa(31 downto 0), 64);
        mag_b := resize(opb(31 downto 0), 64);
        if funct = 34 or funct = 36 then
          if opa(31) = '1' then
            mag_a := resize(0 - opa(31 downto 0), 64);
            slow_negr_v := true;
          end if;
          if opb(31) = '1' then
            mag_b := resize(0 - opb(31 downto 0), 64);
          end if;
          slow_negq_v := (opa(31) = '1') /= (opb(31) = '1');
        end if;
      else
        width := 64;
        mag_a := opa;
        mag_b := opb;
        if funct = 14 or funct = 16 then
          if opa(63) = '1' then
            mag_a := 0 - opa;
            slow_negr_v := true;
          end if;
          if opb(63) = '1' then
            mag_b := 0 - opb;
          end if;
          slow_negq_v := (opa(63) = '1') /= (opb(63) = '1');
        end if;
      end if;
      slow_dvd_v := shift_left(resize(mag_a, 128), 128 - width);
      slow_dvs_v := resize(mag_b, 128);
      slow_quot_v := (others => '0');
      slow_rem_v := (others => '0');
      slow_i_v := width;
    end procedure;

    -- Normalise a finite nonzero mantissa to bit 52, adjusting
    -- exp, so div/sqrt iteration widths are bounded regardless
    -- of subnormal inputs.
    procedure slow_norm(mant : inout u64; exp : inout integer) is
      variable sh : integer := 0;
    begin
      for i in 63 downto 0 loop
        if mant(i) = '1' then
          sh := i - 52;
          exit;
        end if;
      end loop;
      if sh > 0 then
        mant := shift_right(mant, sh);
        exp := exp + sh;
      elsif sh < 0 then
        mant := shift_left(mant, -sh);
        exp := exp + sh;
      end if;
    end procedure;

    procedure slow_start_fp(ri : natural; seq : natural;
                            instr : std_logic_vector(31 downto 0);
                            opa : u64; opb : u64; val3 : u128;
                            fcsr : u64) is
      variable op : integer := op_of(instr);
      variable funct : integer := to_integer(unsigned(instr(9 downto 0)));
      variable fmt_v, rm_v, o_v : integer;
      variable fa_v, fb_v : fp_val_t;
      variable fres_v : fp_res_t;
      variable a64, b64, c64 : u64;
    begin
      if not INCLUDE_FP_VEC then return; end if;
      slow_busy_v := true;
      slow_rob_v := ri;
      slow_seq_v := seq;
      slow_scalar_v := true;
      slow_flags_v := (others => '0');
      if op = 16#34# and (funct mod 16) = 3 then      -- FDIV
        fmt_v := to_integer(unsigned(instr(9 downto 7)));
        rm_v := to_integer(unsigned(instr(6 downto 4)));
        if rm_v = 7 then rm_v := to_integer(fcsr(7 downto 5)); end if;
        fa_v := fp_flush(fp_parse(fmt_v, opa), fcsr(8) = '1');
        fb_v := fp_flush(fp_parse(fmt_v, opb), fcsr(8) = '1');
        slow_fmt_v := fmt_v;
        slow_rm_v := rm_v;
        slow_fcsr_v := fcsr;
        slow_sign_v := fa_v.sign xor fb_v.sign;
        if fa_v.kind = 3 or fb_v.kind = 3 then
          slow_kind_v := 4;
          if (fa_v.kind = 3 and not fa_v.quiet)
             or (fb_v.kind = 3 and not fb_v.quiet) then
            slow_flags_v := "10000";
          end if;
          slow_result_v := fp_nan_bits(fmt_v);
        elsif (fa_v.kind = 2 and fb_v.kind = 2)
              or (fa_v.kind = 0 and fb_v.kind = 0) then
          slow_kind_v := 4;
          slow_flags_v := "10000";
          slow_result_v := fp_nan_bits(fmt_v);
        elsif fa_v.kind = 2 then
          slow_kind_v := 4;
          slow_result_v := fp_inf_bits(fmt_v, slow_sign_v);
        elsif fb_v.kind = 2 or fa_v.kind = 0 then
          slow_kind_v := 4;
          slow_result_v := fp_zero_bits(fmt_v, slow_sign_v);
        elsif fb_v.kind = 0 then
          slow_kind_v := 4;
          slow_flags_v := "01000";                     -- DZ
          slow_result_v := fp_inf_bits(fmt_v, slow_sign_v);
        else
          slow_kind_v := 1;
          slow_norm(fa_v.mant, fa_v.exp);
          slow_norm(fb_v.mant, fb_v.exp);
          -- quotient = (mant_a << 64) / mant_b, exact floor with
          -- remainder sticky: 12+ guard bits past binary64, so
          -- fp_round rounding is exact (see SYNTHESIS.md).
          slow_dvd_v := shift_left(resize(fa_v.mant, 128), 75);
          slow_dvs_v := resize(fb_v.mant, 128);
          slow_quot_v := (others => '0');
          slow_rem_v := (others => '0');
          slow_exp_v := fa_v.exp - fb_v.exp - 64;
          slow_i_v := 117;
        end if;
      elsif op = 16#34# and (funct mod 16) = 4 then   -- FSQRT
        fmt_v := to_integer(unsigned(instr(9 downto 7)));
        rm_v := to_integer(unsigned(instr(6 downto 4)));
        if rm_v = 7 then rm_v := to_integer(fcsr(7 downto 5)); end if;
        fa_v := fp_flush(fp_parse(fmt_v, opa), fcsr(8) = '1');
        slow_fmt_v := fmt_v;
        slow_rm_v := rm_v;
        slow_fcsr_v := fcsr;
        if fa_v.kind = 3 then
          slow_kind_v := 4;
          if not fa_v.quiet then slow_flags_v := "10000"; end if;
          slow_result_v := fp_nan_bits(fmt_v);
        elsif fa_v.kind = 0 then
          slow_kind_v := 4;
          slow_result_v := fp_zero_bits(fmt_v, fa_v.sign);
        elsif fa_v.sign = '1' then
          slow_kind_v := 4;
          slow_flags_v := "10000";
          slow_result_v := fp_nan_bits(fmt_v);
        elsif fa_v.kind = 2 then
          slow_kind_v := 4;
          slow_result_v := fp_inf_bits(fmt_v, '0');
        else
          slow_kind_v := 2;
          slow_norm(fa_v.mant, fa_v.exp);
          if fa_v.exp mod 2 /= 0 then
            fa_v.mant := shift_left(fa_v.mant, 1);
            fa_v.exp := fa_v.exp - 1;
          end if;
          -- root = floor(sqrt(mant << 64)), remainder sticky.
          slow_rem_v := shift_left(resize(fa_v.mant, 128), 64);
          slow_quot_v := (others => '0');              -- root
          slow_bit_v := shift_left(to_unsigned(1, 128), 116);
          slow_exp_v := fa_v.exp / 2 - 32;
          slow_i_v := 59;
        end if;
      elsif op = 16#35#
            or (op = 16#34# and (funct mod 16) <= 6) then
        -- add/sub/mul/min/max/FMA as synthetic one-lane vector op
        if op = 16#35# then
          fmt_v := to_integer(unsigned(instr(4 downto 4)));
          rm_v := to_integer(fcsr(7 downto 5));
          o_v := 15;
          a64 := opa;
          c64 := val3(63 downto 0);
          if instr(3) = '1' then                       -- variant >= 2
            if fmt_v = 0 then a64(31) := not a64(31);
            else a64(63) := not a64(63); end if;
          end if;
          if instr(2) = '1' then                       -- variant odd
            if fmt_v = 0 then c64(31) := not c64(31);
            else c64(63) := not c64(63); end if;
          end if;
        else
          fmt_v := to_integer(unsigned(instr(9 downto 7)));
          rm_v := to_integer(unsigned(instr(6 downto 4)));
          if rm_v = 7 then rm_v := to_integer(fcsr(7 downto 5)); end if;
          case funct mod 16 is
            when 0 => o_v := 0;
            when 1 => o_v := 1;
            when 2 => o_v := 2;
            when 5 => o_v := 3;
            when others => o_v := 4;
          end case;
          a64 := opa;
          c64 := val3(63 downto 0);
        end if;
        b64 := opb;
        if fmt_v = 0 then
          -- scalar f32 operands must be NaN-boxed; the vector
          -- lane would re-box packed bits and lose that check
          if a64(63 downto 32) /= x"FFFFFFFF" then
            a64 := fp_nan_bits(0);
          end if;
          if b64(63 downto 32) /= x"FFFFFFFF" then
            b64 := fp_nan_bits(0);
          end if;
          if o_v = 15 and c64(63 downto 32) /= x"FFFFFFFF" then
            c64 := fp_nan_bits(0);
          end if;
        end if;
        slow_kind_v := 3;
        slow_instr_v := "0111010" & "000000000000000"
          & std_logic_vector(to_unsigned(fmt_v + 4, 3))
          & std_logic_vector(to_unsigned(o_v, 4)) & "000";
        slow_a_v := resize(a64, 128);
        slow_b_v := resize(b64, 128);
        slow_old_v := resize(c64, 128);
        slow_kmask_v := to_unsigned(1, 16);
        slow_fcsr_v := fcsr;
        slow_fcsr_v(7 downto 5) := to_unsigned(rm_v, 3);
        if fmt_v = 0 then
          slow_res_v := (others => '1');               -- NaN-boxing
        else
          slow_res_v := (others => '0');
        end if;
        slow_i_v := 0;
        slow_lanes_v := 1;
      else
        -- compare/sign-inject/convert/move/class one-shot
        fres_v := fp_scalar_misc(instr, opa, opb, fcsr);
        slow_kind_v := 4;
        slow_result_v := fres_v.bits;
        slow_flags_v := fres_v.flags;
      end if;
    end procedure;

    -- Fit10 SERIAL_MUL: 64-cycle shift-add unsigned product in
    -- the div registers (dvd=mcand<<i, quot=mplier>>i, rem=acc).
    -- Sign correction for MULH/MULHSU at finish, as alu_r.
    procedure slow_start_intmul(ri : natural; seq : natural;
                                funct : integer;
                                opa : u64; opb : u64;
                                addend : u64 := (others => '0')) is
    begin
      slow_busy_v := true;
      slow_kind_v := 5;
      slow_rob_v := ri;
      slow_seq_v := seq;
      slow_scalar_v := true;
      slow_funct_v := funct;
      slow_flags_v := (others => '0');
      slow_a_v := resize(opa, 128);
      slow_b_v := resize(opb, 128);
      slow_old_v := resize(addend, 128);  -- mul-add addend
      slow_dvd_v := resize(opa, 128);
      slow_quot_v := resize(opb, 128);
      slow_rem_v := (others => '0');
      slow_i_v := 64;
    end procedure;

    procedure slow_start_vec(ri : natural; seq : natural;
                             instr : std_logic_vector(31 downto 0);
                             val1 : u128; val2 : u128; val3 : u128;
                             kmask : unsigned(15 downto 0);
                             fcsr : u64) is
    begin
      if not INCLUDE_FP_VEC then return; end if;
      slow_busy_v := true;
      slow_kind_v := 3;
      slow_rob_v := ri;
      slow_seq_v := seq;
      slow_scalar_v := false;
      slow_instr_v := instr;
      slow_a_v := val1;
      slow_b_v := val2;
      slow_old_v := val3;
      slow_kmask_v := kmask;
      slow_fcsr_v := fcsr;
      slow_flags_v := (others => '0');
      if (op_of(instr) = 16#3A#
          and (vec_op(instr) = 11 or vec_op(instr) = 12))
         or (op_of(instr) = 16#3D# and vec_op(instr) >= 8) then
        slow_res_v := (others => '0');                 -- VCMP/mask
      else
        slow_res_v := val3;
      end if;
      slow_i_v := 0;
      slow_lanes_v := 16;
    end procedure;

    procedure slow_step is
      variable rem_next : unsigned(127 downto 0);
      variable fres_v : fp_res_t;
      variable vres_v : vec_res_t;
      variable q64, r64, out64 : u64;
    begin
      if not slow_busy_v then
        return;
      end if;
      case slow_kind_v is
        when 0 | 1 =>                                  -- restoring div
          -- Two restoring steps per cycle (radix-4 equivalent,
          -- DECISIONS #39): counters showed slow_busy dominating
          -- divide kernels (25,600 of 25,653 cycles).  The loop
          -- is combinational unrolling of the same recurrence,
          -- so quotient/remainder are bit-identical; an odd
          -- remaining count (FP div, 117) takes a single step.
          for step in 0 to 1 loop
            if slow_i_v > 0 then
              rem_next := slow_rem_v(126 downto 0)
                          & slow_dvd_v(127);
              slow_dvd_v := shift_left(slow_dvd_v, 1);
              slow_quot_v := shift_left(slow_quot_v, 1);
              if rem_next >= slow_dvs_v then
                slow_rem_v := rem_next - slow_dvs_v;
                slow_quot_v(0) := '1';
              else
                slow_rem_v := rem_next;
              end if;
              slow_i_v := slow_i_v - 1;
            end if;
          end loop;
          if slow_i_v = 0 then
            if slow_kind_v = 1 and INCLUDE_FP_VEC then
              fres_v := fp_round(slow_fmt_v, slow_sign_v,
                                 slow_quot_v, slow_exp_v,
                                 slow_rem_v /= 0, slow_rm_v,
                                 slow_fcsr_v(8) = '1');
              slow_finish(resize(fres_v.bits, 128), fres_v.flags,
                          true);
            else
              q64 := slow_quot_v(63 downto 0);
              r64 := slow_rem_v(63 downto 0);
              if slow_negq_v then q64 := 0 - q64; end if;
              if slow_negr_v then r64 := 0 - r64; end if;
              if slow_funct_v = 16 or slow_funct_v = 17
                 or slow_funct_v = 36 or slow_funct_v = 37 then
                out64 := r64;
              else
                out64 := q64;
              end if;
              if slow_w32_v then
                out64 := sext32(out64(31 downto 0));
              end if;
              slow_finish(resize(out64, 128), (others => '0'),
                          false);
            end if;
          end if;
        when 2 =>                                      -- sqrt recurrence
          if not INCLUDE_FP_VEC then
            slow_busy_v := false;
          elsif slow_rem_v >= slow_quot_v + slow_bit_v then
            slow_rem_v := slow_rem_v - (slow_quot_v + slow_bit_v);
            slow_quot_v := shift_right(slow_quot_v, 1) + slow_bit_v;
          else
            slow_quot_v := shift_right(slow_quot_v, 1);
          end if;
          if INCLUDE_FP_VEC then
            slow_bit_v := shift_right(slow_bit_v, 2);
            slow_i_v := slow_i_v - 1;
            if slow_i_v = 0 then
              fres_v := fp_round(slow_fmt_v, '0', slow_quot_v,
                                 slow_exp_v, slow_rem_v /= 0,
                                 slow_rm_v, slow_fcsr_v(8) = '1');
              slow_finish(resize(fres_v.bits, 128), fres_v.flags,
                          true);
            end if;
          end if;
        when 3 =>                                      -- vector lanes
          if not INCLUDE_FP_VEC then
            slow_busy_v := false;
          else
          vres_v := vec_step(slow_instr_v, slow_a_v, slow_b_v,
                             slow_old_v, slow_kmask_v,
                             slow_fcsr_v, slow_i_v, slow_res_v,
                             slow_flags_v);
          slow_res_v := vres_v.result;
          slow_flags_v := vres_v.flags;
          slow_i_v := slow_i_v + 1;
          if slow_i_v = slow_lanes_v then
            if slow_scalar_v then
              slow_finish(resize(slow_res_v(63 downto 0), 128),
                          slow_flags_v, true);
            else
              slow_finish(slow_res_v, slow_flags_v, true);
            end if;
          end if;
          end if;
        when 5 =>                                      -- int mul
          for step in 0 to 3 loop
            if slow_i_v > 0 then
              if slow_quot_v(0) = '1' then
                slow_rem_v := slow_rem_v + slow_dvd_v;
              end if;
              slow_dvd_v := shift_left(slow_dvd_v, 1);
              slow_quot_v := shift_right(slow_quot_v, 1);
              slow_i_v := slow_i_v - 1;
            end if;
          end loop;
          if slow_i_v = 0 then
            case slow_funct_v is
              when 10 => out64 := slow_rem_v(63 downto 0);
              when 41 => out64 := slow_rem_v(63 downto 0)
                                  + slow_old_v(63 downto 0);
              when 11 =>
                out64 := slow_rem_v(127 downto 64);
                if slow_a_v(63) = '1' then
                  out64 := out64 - slow_b_v(63 downto 0);
                end if;
                if slow_b_v(63) = '1' then
                  out64 := out64 - slow_a_v(63 downto 0);
                end if;
              when 12 =>
                out64 := slow_rem_v(127 downto 64);
                if slow_a_v(63) = '1' then
                  out64 := out64 - slow_b_v(63 downto 0);
                end if;
              when 33 =>
                out64 := sext32(slow_rem_v(31 downto 0));
              when others =>
                out64 := slow_rem_v(127 downto 64);  -- MULHU
            end case;
            slow_finish(resize(out64, 128), (others => '0'),
                        false);
          end if;
        when others =>                                 -- one-shot
          slow_finish(resize(slow_result_v, 128), slow_flags_v,
                      true);
      end case;
    end procedure;

  begin
    if rising_edge(clk) then
      if rst = '1' then
        slow_busy_v := false;
        slow_done_pending_v := false;
        slow_done_valid_r <= '0';
        slow_start_ack_r <= '0';
        slow_start_seen_v := false;
      else
        slow_start_ack_r <= '0';
        if slow_start_valid_r = '0' then
          slow_start_seen_v := false;
        end if;
        if slow_done_ack_r = '1' and slow_done_pending_v then
          slow_done_pending_v := false;
          slow_done_valid_r <= '0';
        end if;
        if slow_cancel_valid_r = '1' then
          if slow_busy_v
             and slow_epoch_v = (slow_cancel_epoch_r = '1') then
            slow_busy_v := false;
          end if;
          if slow_done_pending_v
             and slow_done_epoch_r = slow_cancel_epoch_r then
            slow_done_pending_v := false;
            slow_done_valid_r <= '0';
          end if;
        end if;
        if slow_busy_v then
          slow_step;
        end if;
        if slow_start_valid_r = '1' and not slow_start_seen_v
           and not slow_busy_v
           and not slow_done_pending_v then
          slow_start_seen_v := true;
          slow_start_ack_r <= '1';
          slow_epoch_v := slow_start_epoch_r = '1';
          case slow_start_kind_r is
            when 0 =>
              slow_start_intdiv(slow_start_rob_r,
                                slow_start_seq_r,
                                slow_start_funct_r,
                                slow_start_a_r(63 downto 0),
                                slow_start_b_r(63 downto 0));
            when 3 =>
              slow_start_intmul(slow_start_rob_r,
                                slow_start_seq_r,
                                slow_start_funct_r,
                                slow_start_a_r(63 downto 0),
                                slow_start_b_r(63 downto 0),
                                slow_start_c_r(63 downto 0));
            when 1 =>
              slow_start_fp(slow_start_rob_r, slow_start_seq_r,
                            slow_start_instr_r,
                            slow_start_a_r(63 downto 0),
                            slow_start_b_r(63 downto 0),
                            slow_start_c_r, slow_start_fcsr_r);
            when others =>
              slow_start_vec(slow_start_rob_r, slow_start_seq_r,
                             slow_start_instr_r, slow_start_a_r,
                             slow_start_b_r, slow_start_c_r,
                             slow_start_kmask_r,
                             slow_start_fcsr_r);
          end case;
        end if;
      end if;
    end if;
  end process slow_unit;

end architecture rtl;
