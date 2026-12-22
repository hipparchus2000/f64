-- f64 coherence slice C1 -- self-checking testbench for f64_l2_directory
--
-- SIMULATION ONLY. Two harts on the main DUT (plus a second DUT instance
-- with N_HARTS=8 to prove parameterisation to 8). Each hart has a small
-- behavioural L1 MESI model in the stimulus process: it issues
-- BusRd/BusRdX/BusUpgr/writeback/evict/AMO transactions, acks snoops
-- (flushing dirty data), and tracks LR/SC reservations cleared via the
-- directory's resv_clear hook.
--
-- Litmus note (honest scope): MP/SB/LB here are transaction sequences
-- serialised at the coherence point. They check the coherence guarantee
-- (a read issued after a write transaction completes sees that write or
-- a later one; flag/data ordering preserved). They do NOT test core-side
-- TSO store-buffer reordering (e.g. the SB both-read-old outcome), which
-- belongs to core integration in slice C2.
--
-- Checks: SWMR after transactions, no stale read after invalidate ack,
-- MP/SB/LB sequences, LR/SC lock handover ping-pong with counter
-- integrity, reservation lost on snoop, AMO serialisation at L2,
-- writeback/clean-evict, directory conflict via backing store, and a
-- deterministic pseudo-random read/write mix against a shadow memory.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.f64_coherence_pkg.all;

entity tb_coherence is
end entity tb_coherence;

architecture sim of tb_coherence is

  signal clk : std_logic := '0';
  signal rst : std_logic := '1';

  -- main DUT, 2 harts
  signal req       : coh_req_array_t(0 to 1)       := (others => COH_REQ_IDLE);
  signal rsp       : coh_rsp_array_t(0 to 1);
  signal snoop_req : coh_snoop_req_array_t(0 to 1);
  signal snoop_rsp : coh_snoop_rsp_array_t(0 to 1) := (others => COH_SNP_RSP_IDLE);
  signal resv_clear      : std_logic_vector(1 downto 0);
  signal resv_clear_addr : std_logic_vector(63 downto 0);
  signal stat_txns, stat_snoops : natural;

  -- second DUT, 8 harts (parameterisation proof)
  signal req8       : coh_req_array_t(0 to 7)       := (others => COH_REQ_IDLE);
  signal rsp8       : coh_rsp_array_t(0 to 7);
  signal snoop_req8 : coh_snoop_req_array_t(0 to 7);
  signal snoop_rsp8 : coh_snoop_rsp_array_t(0 to 7) := (others => COH_SNP_RSP_IDLE);
  signal resv_clear8      : std_logic_vector(7 downto 0);
  signal resv_clear_addr8 : std_logic_vector(63 downto 0);
  signal stat_txns8, stat_snoops8 : natural;

  function a(n : natural) return std_logic_vector is
  begin
    return std_logic_vector(to_unsigned(n, 64));
  end function;

  -- test addresses (distinct directory indices except A / A_CONFLICT)
  constant A_LINE     : std_logic_vector(63 downto 0) := a(16#1000#);
  constant A_CONFLICT : std_logic_vector(63 downto 0) := a(16#5000#); -- same index
  constant MP_DATA    : std_logic_vector(63 downto 0) := a(16#3000#);
  constant MP_FLAG    : std_logic_vector(63 downto 0) := a(16#4000#);
  constant SB_X       : std_logic_vector(63 downto 0) := a(16#6000#);
  constant SB_Y       : std_logic_vector(63 downto 0) := a(16#7000#);
  constant LB_P       : std_logic_vector(63 downto 0) := a(16#8000#);
  constant LB_Q       : std_logic_vector(63 downto 0) := a(16#9000#);
  constant LOCK_LINE  : std_logic_vector(63 downto 0) := a(16#A000#);
  constant CTR_LINE   : std_logic_vector(63 downto 0) := a(16#B000#);
  constant AMO_LINE   : std_logic_vector(63 downto 0) := a(16#C000#);
  constant C_LINE     : std_logic_vector(63 downto 0) := a(16#D000#);

begin

  clk <= not clk after 5 ns;

  dut : entity work.f64_l2_directory
    generic map (N_HARTS => 2, N_LINES => 256)
    port map (clk => clk, rst => rst, req => req, rsp => rsp,
              snoop_req => snoop_req, snoop_rsp => snoop_rsp,
              resv_clear => resv_clear, resv_clear_addr => resv_clear_addr,
              stat_txns => stat_txns, stat_snoops => stat_snoops);

  dut8 : entity work.f64_l2_directory
    generic map (N_HARTS => 8, N_LINES => 256)
    port map (clk => clk, rst => rst, req => req8, rsp => rsp8,
              snoop_req => snoop_req8, snoop_rsp => snoop_rsp8,
              resv_clear => resv_clear8,
              resv_clear_addr => resv_clear_addr8,
              stat_txns => stat_txns8, stat_snoops => stat_snoops8);

  stimulus : process
    -- behavioural L1 model: 16 lines per hart
    type l1_entry_t is record
      valid : boolean;
      addr  : std_logic_vector(63 downto 0);
      state : mesi_t;
      data  : std_logic_vector(63 downto 0);
    end record;
    type l1_array_t is array (0 to 1, 0 to 15) of l1_entry_t;
    variable l1 : l1_array_t :=
      (others => (others => (valid => false, addr => (others => '0'),
                             state => MESI_I, data => (others => '0'))));
    type bool_array_t is array (0 to 1) of boolean;
    type addr_array_t is array (0 to 1) of std_logic_vector(63 downto 0);
    variable resv_valid : bool_array_t := (others => false);
    variable resv_addr  : addr_array_t := (others => (others => '0'));
    variable checks : natural := 0;
    variable errors : natural := 0;
    variable next_id : natural := 0;

    procedure check(cond : boolean; msg : string) is
    begin
      checks := checks + 1;
      if not cond then
        errors := errors + 1;
        report "FAIL: " & msg severity error;
      end if;
    end procedure;

    procedure check_eq(got, exp : std_logic_vector(63 downto 0);
                       msg : string) is
    begin
      checks := checks + 1;
      if got /= exp then
        errors := errors + 1;
        report "FAIL: " & msg & " got=" & to_hstring(got)
               & " exp=" & to_hstring(exp) severity error;
      end if;
    end procedure;

    procedure find_entry(h : natural; addr : std_logic_vector(63 downto 0);
                         idx : out integer) is
    begin
      idx := -1;
      for i in 0 to 15 loop
        if l1(h, i).valid and l1(h, i).addr = addr then
          idx := i;
        end if;
      end loop;
    end procedure;

    procedure alloc_entry(h : natural; addr : std_logic_vector(63 downto 0);
                          idx : out integer) is
    begin
      find_entry(h, addr, idx);
      if idx < 0 then
        for i in 0 to 15 loop
          if idx < 0 and not l1(h, i).valid then
            idx := i;
          end if;
        end loop;
      end if;
      check(idx >= 0, "L1 model full");
      if idx >= 0 then
        l1(h, idx).valid := true;
        l1(h, idx).addr  := addr;
      end if;
    end procedure;

    -- SWMR over the L1 models for one line.
    procedure check_swmr(addr : std_logic_vector(63 downto 0);
                         msg : string) is
      variable idx : integer;
      variable n_m, n_e, n_s : natural := 0;
    begin
      for h in 0 to 1 loop
        find_entry(h, addr, idx);
        if idx >= 0 then
          case l1(h, idx).state is
            when MESI_M => n_m := n_m + 1;
            when MESI_E => n_e := n_e + 1;
            when MESI_S => n_s := n_s + 1;
            when others => null;
          end case;
        end if;
      end loop;
      check(n_m <= 1 and n_e <= 1 and not (n_m = 1 and n_e = 1),
            "SWMR single writer/owner: " & msg);
      check(not ((n_m = 1 or n_e = 1) and n_s > 0),
            "SWMR no readers with writer: " & msg);
    end procedure;

    -- One directory transaction; services snoops and reservation clears
    -- from all harts while waiting for the response.
    procedure transact(h : natural; txn : coh_txn_t;
                       addr : std_logic_vector(63 downto 0);
                       wdata : std_logic_vector(63 downto 0);
                       op : amo_op_t;
                       grant : out mesi_t;
                       data : out std_logic_vector(63 downto 0)) is
      variable acked : bool_array_t := (others => false);
      variable idx : integer;
      variable done : boolean := false;
    begin
      next_id := next_id + 1;
      req(h) <= (valid => '1', txn => txn, addr => addr, wdata => wdata,
                 amo_op => op,
                 id => std_logic_vector(to_unsigned(next_id mod 16, 4)));
      for cycle in 0 to 199 loop
        wait until rising_edge(clk);
        wait for 1 ns;
        -- reservation invalidation hook
        for i in 0 to 1 loop
          if resv_clear(i) = '1' and resv_valid(i)
             and resv_addr(i) = resv_clear_addr then
            resv_valid(i) := false;
          end if;
        end loop;
        -- snoop service
        for i in 0 to 1 loop
          if snoop_req(i).valid = '1' and not acked(i) then
            find_entry(i, snoop_req(i).addr, idx);
            snoop_rsp(i).valid <= '1';
            if idx >= 0 and l1(i, idx).state = MESI_M then
              snoop_rsp(i).dirty <= '1';
              snoop_rsp(i).data  <= l1(i, idx).data;
            else
              snoop_rsp(i).dirty <= '0';
              snoop_rsp(i).data  <= (others => '0');
            end if;
            if idx >= 0 then
              if snoop_req(i).kind = SNP_SHARE then
                if l1(i, idx).state = MESI_M
                   or l1(i, idx).state = MESI_E then
                  l1(i, idx).state := MESI_S;
                end if;
              else  -- SNP_INVALIDATE
                l1(i, idx).state := MESI_I;
              end if;
            end if;
            acked(i) := true;
          elsif snoop_req(i).valid = '0' then
            acked(i) := false;
            snoop_rsp(i) <= COH_SNP_RSP_IDLE;
          end if;
        end loop;
        if rsp(h).valid = '1' then
          grant := rsp(h).grant_state;
          data  := rsp(h).data;
          check(rsp(h).id
                = std_logic_vector(to_unsigned(next_id mod 16, 4)),
                "rsp id echo");
          done := true;
          exit;
        end if;
      end loop;
      check(done, "transaction completed (no deadlock)");
      req(h) <= COH_REQ_IDLE;
    end procedure;

    procedure pr_rd(h : natural; addr : std_logic_vector(63 downto 0);
                    data : out std_logic_vector(63 downto 0)) is
      variable idx : integer;
      variable grant : mesi_t;
      variable rdata : std_logic_vector(63 downto 0);
    begin
      find_entry(h, addr, idx);
      if idx >= 0 and l1(h, idx).state /= MESI_I then
        data := l1(h, idx).data;
      else
        transact(h, TXN_BUS_RD, addr, (others => '0'), AMO_ADD,
                 grant, rdata);
        check(grant = MESI_S or grant = MESI_E, "BusRd grant S/E");
        alloc_entry(h, addr, idx);
        l1(h, idx).state := grant;
        l1(h, idx).data  := rdata;
        data := rdata;
      end if;
      check_swmr(addr, "after pr_rd");
    end procedure;

    procedure pr_wr(h : natural; addr : std_logic_vector(63 downto 0);
                    val : std_logic_vector(63 downto 0)) is
      variable idx : integer;
      variable grant : mesi_t;
      variable rdata : std_logic_vector(63 downto 0);
    begin
      find_entry(h, addr, idx);
      if idx >= 0 and l1(h, idx).state = MESI_M then
        l1(h, idx).data := val;
      elsif idx >= 0 and l1(h, idx).state = MESI_E then
        l1(h, idx).state := MESI_M;  -- silent E->M, no transaction
        l1(h, idx).data  := val;
      elsif idx >= 0 and l1(h, idx).state = MESI_S then
        transact(h, TXN_BUS_UPGR, addr, (others => '0'), AMO_ADD,
                 grant, rdata);
        check(grant = MESI_M, "BusUpgr grant M");
        l1(h, idx).state := MESI_M;
        l1(h, idx).data  := val;
      else
        transact(h, TXN_BUS_RDX, addr, (others => '0'), AMO_ADD,
                 grant, rdata);
        check(grant = MESI_M, "BusRdX grant M");
        alloc_entry(h, addr, idx);
        l1(h, idx).state := MESI_M;
        l1(h, idx).data  := val;
      end if;
      check_swmr(addr, "after pr_wr");
    end procedure;

    procedure pr_evict(h : natural; addr : std_logic_vector(63 downto 0)) is
      variable idx : integer;
      variable grant : mesi_t;
      variable rdata : std_logic_vector(63 downto 0);
    begin
      find_entry(h, addr, idx);
      if idx >= 0 and l1(h, idx).state = MESI_M then
        transact(h, TXN_WRITEBACK, addr, l1(h, idx).data, AMO_ADD,
                 grant, rdata);
        check(grant = MESI_I, "writeback grant I");
        l1(h, idx).state := MESI_I;
      elsif idx >= 0 and l1(h, idx).state /= MESI_I then
        transact(h, TXN_EVICT, addr, (others => '0'), AMO_ADD,
                 grant, rdata);
        check(grant = MESI_I, "evict grant I");
        l1(h, idx).state := MESI_I;
      end if;
      check_swmr(addr, "after pr_evict");
    end procedure;

    procedure amo(h : natural; addr : std_logic_vector(63 downto 0);
                  op : amo_op_t; operand : std_logic_vector(63 downto 0);
                  old_v : out std_logic_vector(63 downto 0)) is
      variable grant : mesi_t;
      variable rdata : std_logic_vector(63 downto 0);
    begin
      pr_evict(h, addr);  -- contract: AMO requester holds no copy
      transact(h, TXN_AMO, addr, operand, op, grant, rdata);
      check(grant = MESI_I, "AMO grant I (executed at L2)");
      old_v := rdata;
      check_swmr(addr, "after AMO");
    end procedure;

    procedure lr(h : natural; addr : std_logic_vector(63 downto 0);
                 data : out std_logic_vector(63 downto 0)) is
    begin
      pr_rd(h, addr, data);
      resv_valid(h) := true;
      resv_addr(h)  := addr;
    end procedure;

    procedure sc(h : natural; addr : std_logic_vector(63 downto 0);
                 val : std_logic_vector(63 downto 0);
                 success : out boolean) is
    begin
      if resv_valid(h) and resv_addr(h) = addr then
        pr_wr(h, addr, val);
        resv_valid(h) := false;
        success := true;
      else
        success := false;
      end if;
    end procedure;

    -- minimal transaction on the 8-hart DUT (clean snoops only)
    procedure transact8(h : natural; txn : coh_txn_t;
                        addr : std_logic_vector(63 downto 0);
                        wdata : std_logic_vector(63 downto 0);
                        grant : out mesi_t;
                        data : out std_logic_vector(63 downto 0)) is
      variable done : boolean := false;
      type ack8_t is array (0 to 7) of boolean;
      variable acked : ack8_t := (others => false);
    begin
      req8(h) <= (valid => '1', txn => txn, addr => addr, wdata => wdata,
                  amo_op => AMO_ADD, id => "0001");
      for cycle in 0 to 199 loop
        wait until rising_edge(clk);
        wait for 1 ns;
        for i in 0 to 7 loop
          if snoop_req8(i).valid = '1' and not acked(i) then
            snoop_rsp8(i) <= (valid => '1', dirty => '0',
                              data => (others => '0'));
            acked(i) := true;
          elsif snoop_req8(i).valid = '0' then
            acked(i) := false;
            snoop_rsp8(i) <= COH_SNP_RSP_IDLE;
          end if;
        end loop;
        if rsp8(h).valid = '1' then
          grant := rsp8(h).grant_state;
          data  := rsp8(h).data;
          done  := true;
          exit;
        end if;
      end loop;
      check(done, "8-hart transaction completed");
      req8(h) <= COH_REQ_IDLE;
    end procedure;

    variable d, d2, old_v : std_logic_vector(63 downto 0);
    variable ok : boolean;
    variable grant : mesi_t;
    variable lfsr : unsigned(31 downto 0) := x"1ACE_B00C";
    type shadow_t is array (0 to 3) of std_logic_vector(63 downto 0);
    variable shadow : shadow_t := (others => (others => '0'));
    variable raddr : shadow_t :=
      (a(16#10000#), a(16#11000#), a(16#12000#), a(16#13000#));
    variable rh, ri : natural;

  begin
    rst <= '1';
    wait until rising_edge(clk);
    wait until rising_edge(clk);
    wait for 1 ns;
    rst <= '0';

    ------------------------------------------------------------------
    report "TEST: basic MESI share/upgrade, no stale read" severity note;
    pr_rd(0, A_LINE, d);
    check_eq(d, a(0), "cold BusRd returns 0");
    pr_wr(0, A_LINE, a(16#11#));            -- silent E->M
    pr_rd(1, A_LINE, d);                    -- snoop share + flush
    check_eq(d, a(16#11#), "BusRd on M flushes latest data");
    pr_wr(1, A_LINE, a(16#22#));            -- BusUpgr, invalidate hart0
    pr_rd(0, A_LINE, d);
    check_eq(d, a(16#22#),
             "no stale read after invalidate ack (hart0 re-read)");
    pr_rd(1, A_LINE, d);
    check_eq(d, a(16#22#), "sharers agree");

    ------------------------------------------------------------------
    report "TEST: directory conflict via backing store" severity note;
    pr_wr(0, A_CONFLICT, a(16#AAAA#));      -- evicts A_LINE copies
    pr_rd(1, A_LINE, d);
    check_eq(d, a(16#22#), "A_LINE survives conflict in backing store");
    pr_rd(0, A_CONFLICT, d);
    check_eq(d, a(16#AAAA#), "dirty conflict line flushed to backing");

    ------------------------------------------------------------------
    report "TEST: MP litmus sequence" severity note;
    pr_rd(1, MP_FLAG, d);
    check_eq(d, a(0), "MP flag initially 0");
    pr_wr(0, MP_DATA, a(16#DADA#));
    pr_wr(0, MP_FLAG, a(1));
    pr_rd(1, MP_FLAG, d);
    check_eq(d, a(1), "MP reader sees flag=1");
    pr_rd(1, MP_DATA, d);
    check_eq(d, a(16#DADA#), "MP flag=1 implies data visible");

    ------------------------------------------------------------------
    report "TEST: SB litmus sequence (serialised at coherence point)"
      severity note;
    pr_wr(0, SB_X, a(1));
    pr_wr(1, SB_Y, a(1));
    pr_rd(0, SB_Y, d);
    check_eq(d, a(1), "SB hart0 reads y=1 after both writes complete");
    pr_rd(1, SB_X, d);
    check_eq(d, a(1), "SB hart1 reads x=1 after both writes complete");

    ------------------------------------------------------------------
    report "TEST: LB litmus sequence" severity note;
    pr_rd(0, LB_P, d);
    check_eq(d, a(0), "LB hart0 reads p=0");
    pr_rd(1, LB_Q, d);
    check_eq(d, a(0), "LB hart1 reads q=0");
    pr_wr(0, LB_Q, a(1));
    pr_wr(1, LB_P, a(1));
    pr_rd(0, LB_P, d);
    check_eq(d, a(1), "LB final p=1");
    pr_rd(1, LB_Q, d);
    check_eq(d, a(1), "LB final q=1");

    ------------------------------------------------------------------
    report "TEST: LR/SC lock handover ping-pong" severity note;
    for round in 0 to 19 loop
      rh := round mod 2;
      ok := false;
      for attempt in 0 to 9 loop
        exit when ok;
        lr(rh, LOCK_LINE, d);
        if d = a(0) then
          sc(rh, LOCK_LINE, a(1), ok);
        end if;
      end loop;
      check(ok, "lock acquired round " & integer'image(round));
      pr_rd(rh, CTR_LINE, d);               -- critical section
      pr_wr(rh, CTR_LINE, std_logic_vector(unsigned(d) + 1));
      pr_wr(rh, LOCK_LINE, a(0));           -- release
    end loop;
    pr_rd(0, CTR_LINE, d);
    check_eq(d, a(20), "counter integrity over 20 handovers");
    pr_rd(1, LOCK_LINE, d);
    check_eq(d, a(0), "lock free at end");

    ------------------------------------------------------------------
    report "TEST: reservation lost on snoop invalidate" severity note;
    lr(0, LOCK_LINE, d);                    -- hart0 takes lock
    check_eq(d, a(0), "hart0 LR sees free lock");
    sc(0, LOCK_LINE, a(1), ok);
    check(ok, "hart0 SC acquires");
    lr(1, LOCK_LINE, d);                    -- hart1 reserves, sees held
    check_eq(d, a(1), "hart1 LR sees held lock");
    pr_wr(0, LOCK_LINE, a(0));              -- release: invalidates hart1
    sc(1, LOCK_LINE, a(1), ok);
    check(not ok, "SC fails after reservation cleared by snoop");
    lr(1, LOCK_LINE, d);
    check_eq(d, a(0), "hart1 re-LR sees free lock");
    sc(1, LOCK_LINE, a(1), ok);
    check(ok, "hart1 SC acquires after re-LR");
    pr_wr(1, LOCK_LINE, a(0));

    ------------------------------------------------------------------
    report "TEST: AMO serialisation at L2" severity note;
    pr_wr(0, AMO_LINE, a(10));
    amo(1, AMO_LINE, AMO_ADD, a(5), old_v); -- flushes hart0 M copy first
    check_eq(old_v, a(10), "AMOADD old value");
    pr_rd(0, AMO_LINE, d);
    check_eq(d, a(15), "AMO result visible to other hart");
    pr_evict(0, AMO_LINE);
    amo(0, AMO_LINE, AMO_ADD, a(1), old_v);
    check_eq(old_v, a(15), "back-to-back AMOADD old #1");
    amo(1, AMO_LINE, AMO_ADD, a(1), old_v);
    check_eq(old_v, a(16), "back-to-back AMOADD old #2 (serialised)");
    amo(0, AMO_LINE, AMO_SWAP, a(16#FF#), old_v);
    check_eq(old_v, a(17), "AMOSWAP old value");
    pr_rd(1, AMO_LINE, d);
    check_eq(d, a(16#FF#), "AMOSWAP result visible");

    ------------------------------------------------------------------
    report "TEST: writeback and clean evict" severity note;
    pr_wr(0, C_LINE, a(16#77#));
    pr_evict(0, C_LINE);                    -- dirty writeback
    pr_rd(1, C_LINE, d);
    check_eq(d, a(16#77#), "writeback data read by other hart");
    pr_evict(1, C_LINE);                    -- clean (E) evict
    pr_wr(0, C_LINE, a(16#78#));
    pr_rd(1, C_LINE, d);
    check_eq(d, a(16#78#), "read after clean evict + rewrite");

    ------------------------------------------------------------------
    report "TEST: pseudo-random mix vs shadow memory" severity note;
    for iter in 0 to 199 loop
      lfsr := lfsr xor (lfsr sll 13);
      lfsr := lfsr xor (lfsr srl 17);
      lfsr := lfsr xor (lfsr sll 5);
      rh := to_integer(lfsr(0 downto 0));
      ri := to_integer(lfsr(2 downto 1));
      if lfsr(3) = '1' then
        d := std_logic_vector(resize(lfsr, 64));
        pr_wr(rh, raddr(ri), d);
        shadow(ri) := d;
      else
        pr_rd(rh, raddr(ri), d);
        check_eq(d, shadow(ri),
                 "random read matches shadow iter " & integer'image(iter));
      end if;
    end loop;
    for i in 0 to 3 loop
      pr_rd(0, raddr(i), d);
      check_eq(d, shadow(i), "final shadow line " & integer'image(i));
      pr_rd(1, raddr(i), d2);
      check_eq(d2, shadow(i), "final shadow line other hart "
               & integer'image(i));
    end loop;

    ------------------------------------------------------------------
    report "TEST: 8-hart parameterisation" severity note;
    transact8(7, TXN_BUS_RD, a(16#20000#), (others => '0'), grant, d);
    check(grant = MESI_E, "hart7 cold BusRd grant E");
    transact8(3, TXN_BUS_RDX, a(16#20000#), (others => '0'), grant, d);
    check(grant = MESI_M, "hart3 BusRdX grant M (hart7 invalidated)");
    transact8(3, TXN_WRITEBACK, a(16#20000#), a(16#99#), grant, d);
    check(grant = MESI_I, "hart3 writeback grant I");
    transact8(7, TXN_BUS_RD, a(16#20000#), (others => '0'), grant, d);
    check_eq(d, a(16#99#), "hart7 reads hart3 writeback data");

    ------------------------------------------------------------------
    wait until rising_edge(clk);
    wait for 1 ns;
    if errors = 0 then
      report "TB_COHERENCE PASS checks=" & integer'image(checks)
             & " stat_txns=" & integer'image(stat_txns)
             & " stat_snoops=" & integer'image(stat_snoops)
             & " stat_txns8=" & integer'image(stat_txns8)
        severity note;
    else
      report "TB_COHERENCE FAIL errors=" & integer'image(errors)
             & " checks=" & integer'image(checks) severity error;
      assert false report "tb_coherence failed" severity failure;
    end if;
    std.env.stop;
    wait;
  end process stimulus;

end architecture sim;
