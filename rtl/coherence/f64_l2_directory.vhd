-- f64 coherence slice C1 -- shared L2 directory / coherence point model
-- (docs/COHERENCE-SLICE.md)
--
-- SIMULATION-GRADE MODEL. No LUT/Fmax claim, not wired into f64_core,
-- single-core gate untouched. What it models honestly:
--   * One serialisation point: transactions are arbitrated round-robin
--     and processed one at a time to completion (no MSHRs, no pipelining,
--     no split transactions). This is the coherence order; TSO store
--     buffering etc. are core-side concerns for slice C2.
--   * Per-line directory entry: present-in-hart mask (snoop filter),
--     owner + owner_dirty. Owner+dirty = M in that hart; owner+clean = E;
--     present without owner = S copies. SWMR is asserted internally on
--     every completed transaction.
--   * BusRd: snoops the owner (SNP_SHARE: flush if M, downgrade to S),
--     grants S if any other copy remains, else E.
--   * BusRdX / BusUpgr: SNP_INVALIDATE to every other present hart,
--     collects the dirty flush if any, grants M only after all acks --
--     so no stale read can be granted after an invalidate ack.
--   * Writeback / clean evict: present bit (and ownership) dropped.
--   * AMO: serialised here, executed on the current line data (after
--     invalidating/flushing other copies), old value returned, line left
--     uncached in L2. Contract: the requesting hart must not hold a copy
--     (self-evict first); asserted in simulation.
--   * LR/SC hook: invalidate-class transactions pulse resv_clear to all
--     non-requesting harts with the line address; L1s drop a matching
--     reservation, so the SC fails. The directory does not track
--     reservations itself.
--   * Directory conflicts (different line, same index): present copies
--     are invalidated/flushed first (inclusive L2 behaviour), the old
--     line is written to a simulation backing store, the new line is
--     loaded from it. The backing store is an associative simulation
--     array standing in for DRAM -- there is no DRAM controller here.
--
-- What C1 does NOT do: core/L1 integration, I-cache snoops in a real
-- core, IPI/mailbox, TLB shootdown, DMA coherence, pipelining/MSHRs,
-- synthesis timing/area. Those are later slices.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.f64_coherence_pkg.all;

entity f64_l2_directory is
  generic (
    N_HARTS     : natural := 2;    -- parameterisable 2..8
    N_LINES     : natural := 256;  -- directory entries (power of two)
    MEM_ENTRIES : natural := 1024  -- simulation backing store lines
  );
  port (
    clk : in std_logic;
    rst : in std_logic;            -- synchronous, active high
    req       : in  coh_req_array_t(0 to N_HARTS - 1);
    rsp       : out coh_rsp_array_t(0 to N_HARTS - 1);
    snoop_req : out coh_snoop_req_array_t(0 to N_HARTS - 1);
    snoop_rsp : in  coh_snoop_rsp_array_t(0 to N_HARTS - 1);
    -- LR/SC reservation invalidation hook (one-cycle pulse)
    resv_clear      : out std_logic_vector(N_HARTS - 1 downto 0);
    resv_clear_addr : out std_logic_vector(COH_ADDR_W - 1 downto 0);
    -- simulation/debug counters
    stat_txns   : out natural;
    stat_snoops : out natural
  );
end entity f64_l2_directory;

architecture sim of f64_l2_directory is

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

  constant OFFSET_BITS : natural := 6;  -- 64-byte lines
  constant INDEX_BITS  : natural := clog2(N_LINES);

  type dir_entry_t is record
    valid       : std_logic;
    line_addr   : std_logic_vector(COH_ADDR_W - 1 downto 0);
    present     : std_logic_vector(N_HARTS - 1 downto 0);
    owner_valid : std_logic;
    owner       : natural range 0 to N_HARTS - 1;
    owner_dirty : std_logic;  -- owner holds M (vs E when clean)
    data        : std_logic_vector(COH_DATA_W - 1 downto 0);
  end record;
  type dir_array_t is array (0 to N_LINES - 1) of dir_entry_t;

  type mem_addr_array_t is array (0 to MEM_ENTRIES - 1)
    of std_logic_vector(COH_ADDR_W - 1 downto 0);
  type mem_data_array_t is array (0 to MEM_ENTRIES - 1)
    of std_logic_vector(COH_DATA_W - 1 downto 0);

  type state_t is (ST_IDLE, ST_SNOOP, ST_FINISH);

  signal rsp_r       : coh_rsp_array_t(0 to N_HARTS - 1) :=
    (others => COH_RSP_IDLE);
  signal snoop_req_r : coh_snoop_req_array_t(0 to N_HARTS - 1) :=
    (others => COH_SNP_REQ_IDLE);
  signal resv_clear_r : std_logic_vector(N_HARTS - 1 downto 0) :=
    (others => '0');
  signal stat_txns_r   : natural := 0;
  signal stat_snoops_r : natural := 0;

begin

  assert N_HARTS >= 2 and N_HARTS <= 8
    report "f64_l2_directory: N_HARTS must be 2..8" severity failure;

  rsp         <= rsp_r;
  snoop_req   <= snoop_req_r;
  resv_clear  <= resv_clear_r;
  stat_txns   <= stat_txns_r;
  stat_snoops <= stat_snoops_r;

  main : process(clk)
    variable entries   : dir_array_t;
    variable mem_addr  : mem_addr_array_t;
    variable mem_data  : mem_data_array_t;
    variable mem_valid : std_logic_vector(MEM_ENTRIES - 1 downto 0) :=
      (others => '0');
    variable state     : state_t := ST_IDLE;
    variable rr        : natural range 0 to N_HARTS - 1 := 0;
    -- latched transaction
    variable cur_hart  : natural range 0 to N_HARTS - 1 := 0;
    variable cur_req   : coh_req_t := COH_REQ_IDLE;
    variable cur_idx   : natural range 0 to N_LINES - 1 := 0;
    variable cur_line  : std_logic_vector(COH_ADDR_W - 1 downto 0) :=
      (others => '0');
    variable cur_match : boolean := false;
    variable cur_data  : std_logic_vector(COH_DATA_W - 1 downto 0) :=
      (others => '0');
    -- snoop phase
    variable snp_mask     : std_logic_vector(N_HARTS - 1 downto 0) :=
      (others => '0');
    variable snp_acked    : std_logic_vector(N_HARTS - 1 downto 0) :=
      (others => '0');
    variable snp_conflict : boolean := false;
    variable flush_data   : std_logic_vector(COH_DATA_W - 1 downto 0) :=
      (others => '0');
    variable flush_valid  : boolean := false;
    variable snp_wait     : natural := 0;
    variable n_snoops     : natural := 0;
    variable e            : dir_entry_t;
    variable picked       : boolean;
    variable idx          : natural;
    variable found        : boolean;
    variable others_present : std_logic_vector(N_HARTS - 1 downto 0);
  begin
    if rising_edge(clk) then
      -- one-cycle pulses default off
      for i in 0 to N_HARTS - 1 loop
        rsp_r(i).valid <= '0';
      end loop;
      resv_clear_r <= (others => '0');

      if rst = '1' then
        state := ST_IDLE;
        rr := 0;
        for i in 0 to N_LINES - 1 loop
          entries(i).valid       := '0';
          entries(i).present     := (others => '0');
          entries(i).owner_valid := '0';
          entries(i).owner_dirty := '0';
          entries(i).data        := (others => '0');
          entries(i).line_addr   := (others => '0');
          entries(i).owner       := 0;
        end loop;
        mem_valid := (others => '0');
        for i in 0 to N_HARTS - 1 loop
          rsp_r(i)       <= COH_RSP_IDLE;
          snoop_req_r(i) <= COH_SNP_REQ_IDLE;
        end loop;
        resv_clear_addr <= (others => '0');
        stat_txns_r   <= 0;
        stat_snoops_r <= 0;
        n_snoops := 0;

      else
        case state is

          when ST_IDLE =>
            picked := false;
            for d in 0 to N_HARTS - 1 loop
              idx := (rr + d) mod N_HARTS;
              if not picked and req(idx).valid = '1' then
                picked   := true;
                cur_hart := idx;
                cur_req  := req(idx);
              end if;
            end loop;

            if picked then
              cur_line := cur_req.addr(COH_ADDR_W - 1 downto OFFSET_BITS)
                          & (OFFSET_BITS - 1 downto 0 => '0');
              cur_idx := to_integer(unsigned(
                cur_req.addr(OFFSET_BITS + INDEX_BITS - 1 downto OFFSET_BITS)));
              e := entries(cur_idx);
              cur_match := (e.valid = '1' and e.line_addr = cur_line);
              flush_valid := false;
              snp_conflict := false;
              snp_mask := (others => '0');

              -- LR/SC hook: invalidate-class txns clear reservations in
              -- every other hart (address compare is done in the L1).
              if cur_req.txn = TXN_BUS_RDX or cur_req.txn = TXN_BUS_UPGR
                 or cur_req.txn = TXN_AMO then
                for i in 0 to N_HARTS - 1 loop
                  if i /= cur_hart then
                    resv_clear_r(i) <= '1';
                  end if;
                end loop;
                resv_clear_addr <= cur_line;
              end if;

              if cur_req.txn = TXN_WRITEBACK or cur_req.txn = TXN_EVICT then
                -- Never disturb a different resident line for an eviction.
                if cur_match then
                  cur_data := e.data;
                else
                  cur_data := (others => '0');
                  if cur_req.txn = TXN_WRITEBACK then
                    report "writeback of non-resident line: data to backing store"
                      severity warning;
                  end if;
                end if;
                state := ST_FINISH;

              elsif cur_match then
                cur_data := e.data;
                if cur_req.txn = TXN_BUS_RD then
                  -- Snoop only the owner (M flush+downgrade, E downgrade).
                  if e.owner_valid = '1' and e.owner /= cur_hart then
                    snp_mask(e.owner) := '1';
                  end if;
                else  -- BusRdX / BusUpgr / AMO: invalidate other copies
                  snp_mask := e.present;
                  snp_mask(cur_hart) := '0';
                  if cur_req.txn = TXN_BUS_UPGR
                     and e.present(cur_hart) = '0' then
                    report "BusUpgr from hart without a copy (treated as BusRdX)"
                      severity warning;
                  end if;
                  if cur_req.txn = TXN_AMO and e.present(cur_hart) = '1' then
                    report "AMO requester holds a copy: contract is self-evict first"
                      severity error;
                  end if;
                end if;
                if snp_mask = (snp_mask'range => '0') then
                  state := ST_FINISH;
                else
                  for i in 0 to N_HARTS - 1 loop
                    if snp_mask(i) = '1' then
                      snoop_req_r(i).valid <= '1';
                      snoop_req_r(i).addr  <= cur_line;
                      if cur_req.txn = TXN_BUS_RD then
                        snoop_req_r(i).kind <= SNP_SHARE;
                      else
                        snoop_req_r(i).kind <= SNP_INVALIDATE;
                      end if;
                      n_snoops := n_snoops + 1;
                    end if;
                  end loop;
                  snp_acked := (others => '0');
                  snp_wait  := 0;
                  state := ST_SNOOP;
                end if;

              elsif e.valid = '1' and e.present /= (e.present'range => '0') then
                -- Inclusive conflict: invalidate/flush resident copies first.
                snp_conflict := true;
                snp_mask := e.present;
                for i in 0 to N_HARTS - 1 loop
                  if snp_mask(i) = '1' then
                    snoop_req_r(i).valid <= '1';
                    snoop_req_r(i).kind  <= SNP_INVALIDATE;
                    snoop_req_r(i).addr  <= e.line_addr;
                    n_snoops := n_snoops + 1;
                  end if;
                end loop;
                snp_acked := (others => '0');
                snp_wait  := 0;
                state := ST_SNOOP;

              else
                -- Miss, no resident copies: install from backing store.
                if e.valid = '1' then
                  -- write old line back to backing store
                  found := false;
                  for i in 0 to MEM_ENTRIES - 1 loop
                    if not found and mem_valid(i) = '1'
                       and mem_addr(i) = e.line_addr then
                      mem_data(i) := e.data;
                      found := true;
                    end if;
                  end loop;
                  if not found then
                    for i in 0 to MEM_ENTRIES - 1 loop
                      if not found and mem_valid(i) = '0' then
                        mem_valid(i) := '1';
                        mem_addr(i)  := e.line_addr;
                        mem_data(i)  := e.data;
                        found := true;
                      end if;
                    end loop;
                  end if;
                  assert found report "backing store full" severity failure;
                end if;
                cur_data := (others => '0');
                for i in 0 to MEM_ENTRIES - 1 loop
                  if mem_valid(i) = '1' and mem_addr(i) = cur_line then
                    cur_data := mem_data(i);
                  end if;
                end loop;
                e.valid       := '1';
                e.line_addr   := cur_line;
                e.present     := (others => '0');
                e.owner_valid := '0';
                e.owner_dirty := '0';
                e.data        := cur_data;
                entries(cur_idx) := e;
                cur_match := true;
                state := ST_FINISH;
              end if;
            end if;

          when ST_SNOOP =>
            snp_wait := snp_wait + 1;
            assert snp_wait < 1000
              report "snoop ack timeout (deadlock?)" severity failure;
            for i in 0 to N_HARTS - 1 loop
              if snp_mask(i) = '1' and snoop_rsp(i).valid = '1' then
                snp_acked(i) := '1';
                if snoop_rsp(i).dirty = '1' then
                  assert not flush_valid
                    report "two dirty flushes for one line (SWMR broken)"
                    severity error;
                  flush_valid := true;
                  flush_data  := snoop_rsp(i).data;
                end if;
              end if;
            end loop;
            if (snp_acked and snp_mask) = snp_mask then
              for i in 0 to N_HARTS - 1 loop
                snoop_req_r(i) <= COH_SNP_REQ_IDLE;
              end loop;
              e := entries(cur_idx);
              if snp_conflict then
                -- Old line to backing store (flushed data wins), then
                -- install the requested line; no copies exist yet, so
                -- the main transaction needs no further snoops.
                if flush_valid then
                  e.data := flush_data;
                end if;
                found := false;
                for i in 0 to MEM_ENTRIES - 1 loop
                  if not found and mem_valid(i) = '1'
                     and mem_addr(i) = e.line_addr then
                    mem_data(i) := e.data;
                    found := true;
                  end if;
                end loop;
                if not found then
                  for i in 0 to MEM_ENTRIES - 1 loop
                    if not found and mem_valid(i) = '0' then
                      mem_valid(i) := '1';
                      mem_addr(i)  := e.line_addr;
                      mem_data(i)  := e.data;
                      found := true;
                    end if;
                  end loop;
                end if;
                assert found report "backing store full" severity failure;
                cur_data := (others => '0');
                for i in 0 to MEM_ENTRIES - 1 loop
                  if mem_valid(i) = '1' and mem_addr(i) = cur_line then
                    cur_data := mem_data(i);
                  end if;
                end loop;
                e.valid       := '1';
                e.line_addr   := cur_line;
                e.present     := (others => '0');
                e.owner_valid := '0';
                e.owner_dirty := '0';
                e.data        := cur_data;
                entries(cur_idx) := e;
                cur_match := true;
                flush_valid := false;
              elsif flush_valid then
                cur_data := flush_data;
              end if;
              state := ST_FINISH;
            end if;

          when ST_FINISH =>
            e := entries(cur_idx);
            rsp_r(cur_hart).valid <= '1';
            rsp_r(cur_hart).id    <= cur_req.id;
            rsp_r(cur_hart).data  <= cur_data;

            case cur_req.txn is
              when TXN_BUS_RD =>
                others_present := e.present;
                others_present(cur_hart) := '0';
                e.present(cur_hart) := '1';
                e.data := cur_data;
                if others_present /= (others_present'range => '0') then
                  rsp_r(cur_hart).grant_state <= MESI_S;
                  e.owner_valid := '0';  -- owner downgraded to S
                  e.owner_dirty := '0';
                else
                  rsp_r(cur_hart).grant_state <= MESI_E;
                  e.owner_valid := '1';
                  e.owner       := cur_hart;
                  e.owner_dirty := '0';
                end if;

              when TXN_BUS_RDX | TXN_BUS_UPGR =>
                e.present     := (others => '0');
                e.present(cur_hart) := '1';
                e.owner_valid := '1';
                e.owner       := cur_hart;
                e.owner_dirty := '1';  -- M; L2 data stale until flush/WB
                e.data        := cur_data;
                rsp_r(cur_hart).grant_state <= MESI_M;

              when TXN_AMO =>
                -- Serialised at L2; line left uncached, latest data in L2.
                e.present     := (others => '0');
                e.owner_valid := '0';
                e.owner_dirty := '0';
                e.data := amo_apply(cur_req.amo_op, cur_data, cur_req.wdata);
                rsp_r(cur_hart).grant_state <= MESI_I;
                rsp_r(cur_hart).data <= cur_data;  -- old value

              when TXN_WRITEBACK =>
                if cur_match then
                  e.data := cur_req.wdata;
                  e.present(cur_hart) := '0';
                  if e.owner_valid = '1' and e.owner = cur_hart then
                    e.owner_valid := '0';
                    e.owner_dirty := '0';
                  end if;
                else
                  found := false;
                  for i in 0 to MEM_ENTRIES - 1 loop
                    if not found and mem_valid(i) = '1'
                       and mem_addr(i) = cur_line then
                      mem_data(i) := cur_req.wdata;
                      found := true;
                    end if;
                  end loop;
                  if not found then
                    for i in 0 to MEM_ENTRIES - 1 loop
                      if not found and mem_valid(i) = '0' then
                        mem_valid(i) := '1';
                        mem_addr(i)  := cur_line;
                        mem_data(i)  := cur_req.wdata;
                        found := true;
                      end if;
                    end loop;
                  end if;
                  assert found report "backing store full" severity failure;
                end if;
                rsp_r(cur_hart).grant_state <= MESI_I;
                rsp_r(cur_hart).data <= (others => '0');

              when TXN_EVICT =>
                if cur_match then
                  e.present(cur_hart) := '0';
                  if e.owner_valid = '1' and e.owner = cur_hart then
                    e.owner_valid := '0';
                    e.owner_dirty := '0';
                  end if;
                end if;
                rsp_r(cur_hart).grant_state <= MESI_I;
                rsp_r(cur_hart).data <= (others => '0');

              when others =>
                rsp_r(cur_hart).grant_state <= MESI_I;
            end case;

            if cur_match then
              entries(cur_idx) := e;
              -- SWMR invariant on the directory's own bookkeeping.
              if e.owner_valid = '1' then
                assert e.present(e.owner) = '1'
                  report "SWMR: owner not present" severity error;
                others_present := e.present;
                others_present(e.owner) := '0';
                assert others_present = (others_present'range => '0')
                  report "SWMR: E/M owner coexists with other copies"
                  severity error;
              end if;
            end if;

            stat_txns_r <= stat_txns_r + 1;
            stat_snoops_r <= n_snoops;
            if cur_hart = N_HARTS - 1 then
              rr := 0;
            else
              rr := cur_hart + 1;
            end if;
            state := ST_IDLE;

        end case;
      end if;
    end if;
  end process main;

end architecture sim;
