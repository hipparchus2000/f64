-- f64_mem_arbiter: pre-Gowin wait-state external-memory channel.
--
-- One arbitrated 64-bit beat channel shared by core fill/writeback/
-- MMIO beats, DMA and accelerator clients.  This is the adapter
-- between the core's held-beat protocol (mem_req_valid_o +
-- mem_ready_i, rtl/f64_core.vhd) and a real BRAM/DDR backend:
--
--   * A client asserts req_valid and holds addr/wdata/size/write
--     stable until the cycle req_ready is asserted; it captures
--     req_rdata at that closing edge.  Exactly one ready pulse
--     completes exactly one beat -- no dropped or duplicated
--     accesses under contention (round-robin, one beat at a time).
--   * The backend sees the same held-beat protocol on be_*:
--     be_req_valid until be_ready; be_rdata is valid in the
--     be_ready cycle.  A synchronous BRAM (1-cycle read), a DDR
--     controller (variable latency, refresh stalls) and the
--     combinational simulation RAM (be_ready tied '1') all fit.
--   * Cancellation: a read client may drop req_valid before
--     ready (coherence snoop cancelling a pending fill).  The
--     arbiter then drops be_req_valid; a backend must tolerate
--     valid dropping before ready for reads and discard the
--     result.  Writes are never cancelled once granted: the
--     arbiter completes the backend write even if the client
--     drops req_valid (reset is the only abort), so a writeback
--     beat can never be half-landed by arbitration.
--   * Ordering: beats complete in grant order; round-robin from
--     the last granted client bounds starvation to N-1 beats.
--     No reordering, no MSHRs, no burst coalescing -- correctness
--     first, bandwidth is a post-board optimisation.
--
-- Counters are observability only (not architectural): grants,
-- client stall cycles (req_valid without ready, summed over
-- clients), and the maximum wait of any completed beat.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_mem_arbiter is
  generic (
    N_CLIENTS : natural range 1 to 8 := 4
  );
  port (
    clk : in std_logic;
    rst : in std_logic;               -- synchronous, active high
    -- clients, client c at bits [64c+63:64c] etc.
    req_valid_i : in  std_logic_vector(N_CLIENTS - 1 downto 0);
    req_write_i : in  std_logic_vector(N_CLIENTS - 1 downto 0);
    req_addr_i  : in  std_logic_vector(N_CLIENTS * 64 - 1 downto 0);
    req_wdata_i : in  std_logic_vector(N_CLIENTS * 64 - 1 downto 0);
    req_size_i  : in  std_logic_vector(N_CLIENTS * 4 - 1 downto 0);
    req_ready_o : out std_logic_vector(N_CLIENTS - 1 downto 0);
    req_rdata_o : out std_logic_vector(N_CLIENTS * 64 - 1 downto 0);
    -- backend (BRAM / DDR controller / simulation RAM)
    be_req_valid_o : out std_logic;
    be_req_write_o : out std_logic;
    be_req_addr_o  : out std_logic_vector(63 downto 0);
    be_req_wdata_o : out std_logic_vector(63 downto 0);
    be_req_size_o  : out std_logic_vector(3 downto 0);
    be_ready_i     : in  std_logic;
    be_rdata_i     : in  std_logic_vector(63 downto 0);
    -- observability
    dbg_grants_o    : out std_logic_vector(31 downto 0);
    dbg_stalls_o    : out std_logic_vector(31 downto 0);
    dbg_max_wait_o  : out std_logic_vector(31 downto 0);
    dbg_grant_idx_o : out std_logic_vector(2 downto 0)
  );
end entity f64_mem_arbiter;

architecture rtl of f64_mem_arbiter is
  signal busy_r     : std_logic := '0';
  signal grant_r    : natural range 0 to 7 := 0;
  signal last_r     : natural range 0 to 7 := 7;  -- RR cursor
  signal write_r    : std_logic := '0';
  signal addr_r     : std_logic_vector(63 downto 0) := (others => '0');
  signal wdata_r    : std_logic_vector(63 downto 0) := (others => '0');
  signal size_r     : std_logic_vector(3 downto 0) := x"8";
  signal wait_r     : unsigned(31 downto 0) := (others => '0');
  signal grants_r   : unsigned(31 downto 0) := (others => '0');
  signal stalls_r   : unsigned(31 downto 0) := (others => '0');
  signal max_wait_r : unsigned(31 downto 0) := (others => '0');

  -- Next round-robin requester after last_r (combinational).
  signal sel_valid : std_logic;
  signal sel_idx   : natural range 0 to 7;
begin
  assert N_CLIENTS >= 1 and N_CLIENTS <= 8
    report "f64_mem_arbiter: N_CLIENTS out of range"
    severity failure;

  select_proc : process (all)
    variable found : boolean;
    variable idx   : natural range 0 to 7;
  begin
    found := false;
    idx := 0;
    for d in 1 to 8 loop
      if not found and d <= N_CLIENTS then
        idx := (last_r + d) mod N_CLIENTS;
        if req_valid_i(idx) = '1' then
          found := true;
        end if;
      end if;
    end loop;
    if found then
      sel_valid <= '1';
      sel_idx <= idx;
    else
      sel_valid <= '0';
      sel_idx <= 0;
    end if;
  end process;

  -- Backend drive: the granted client's held beat.  Client
  -- protocol guarantees stability while req_valid is asserted;
  -- for a granted write the latched write_r keeps be_req_write
  -- asserted even if the client drops req_valid early.
  be_req_valid_o <= busy_r;
  be_req_write_o <= write_r;
  -- Latched at grant: a granted write lands with the granted
  -- addr/data even if the client drops req_valid early.
  be_req_addr_o  <= addr_r;
  be_req_wdata_o <= wdata_r;
  be_req_size_o  <= size_r;

  -- Ready is a one-cycle pulse in the backend-ready cycle, to
  -- the granted client only, and only if it still wants the beat
  -- (a cancelled read gets no ready; a completed write whose
  -- client vanished also gets none, but the write has landed).
  ready_proc : process (all)
  begin
    req_ready_o <= (others => '0');
    if busy_r = '1' and be_ready_i = '1'
       and req_valid_i(grant_r) = '1' then
      req_ready_o(grant_r) <= '1';
    end if;
    for c in 0 to N_CLIENTS - 1 loop
      req_rdata_o(c * 64 + 63 downto c * 64) <= be_rdata_i;
    end loop;
  end process;

  dbg_grants_o    <= std_logic_vector(grants_r);
  dbg_stalls_o    <= std_logic_vector(stalls_r);
  dbg_max_wait_o  <= std_logic_vector(max_wait_r);
  dbg_grant_idx_o <= std_logic_vector(to_unsigned(grant_r, 3));

  main : process (clk)
    variable stall_inc : natural range 0 to 8;
  begin
    if rising_edge(clk) then
      if rst = '1' then
        busy_r <= '0';
        grant_r <= 0;
        last_r <= 7;
        write_r <= '0';
        wait_r <= (others => '0');
        grants_r <= (others => '0');
        stalls_r <= (others => '0');
        max_wait_r <= (others => '0');
      else
        -- Stall accounting: every requesting client that does
        -- not complete this cycle stalls one cycle.
        stall_inc := 0;
        for c in 0 to N_CLIENTS - 1 loop
          if req_valid_i(c) = '1'
             and not (busy_r = '1' and be_ready_i = '1'
                      and grant_r = c) then
            stall_inc := stall_inc + 1;
          end if;
        end loop;
        stalls_r <= stalls_r + stall_inc;

        if busy_r = '0' then
          if sel_valid = '1' then
            busy_r  <= '1';
            grant_r <= sel_idx;
            last_r  <= sel_idx;
            write_r <= req_write_i(sel_idx);
            addr_r  <= req_addr_i(sel_idx * 64 + 63 downto sel_idx * 64);
            wdata_r <= req_wdata_i(sel_idx * 64 + 63 downto sel_idx * 64);
            size_r  <= req_size_i(sel_idx * 4 + 3 downto sel_idx * 4);
            wait_r  <= to_unsigned(1, 32);
            grants_r <= grants_r + 1;
          end if;
        elsif be_ready_i = '1' then
          -- Beat completes at this edge (ready pulse above).
          busy_r <= '0';
          write_r <= '0';
          if wait_r > max_wait_r then
            max_wait_r <= wait_r;
          end if;
          wait_r <= (others => '0');
        elsif write_r = '0' and req_valid_i(grant_r) = '0' then
          -- Cancelled read (snoop): drop backend request.
          busy_r <= '0';
          wait_r <= (others => '0');
        else
          wait_r <= wait_r + 1;
        end if;
      end if;
    end if;
  end process;
end architecture rtl;
