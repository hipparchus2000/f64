-- tb_ddr3_system: f64_ddr3_ctrl wired to f64_ddr3_model.
-- Checks controller logic against a device model with memory
-- and protocol rules (no PHY/calibration claim anywhere):
--   * init sequence accepted by the model, no violations;
--   * per-bank open rows: touching bank 1 does not close bank 0
--     (returning to bank 0's row is a bare READ, no PRE/ACT);
--   * 600 seeded-random beats (reads/writes, partial sizes and
--     lanes, 16 rows x 8 banks x 64 cols) against a reference
--     array, with refresh firing throughout (short interval);
--   * model violation count stays zero (tRCD/tRAS/tWR/tRRD,
--     closed-bank, REF-with-open-bank, refresh deadline).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_ddr3_system is
end entity tb_ddr3_system;

architecture sim of tb_ddr3_system is
  constant READ_LATENCY : natural := 5;
  signal clk : std_logic := '0';
  signal rst : std_logic := '1';
  signal be_valid, be_write, be_ready : std_logic := '0';
  signal be_addr, be_wdata, be_rdata :
    std_logic_vector(63 downto 0) := (others => '0');
  signal be_size : std_logic_vector(3 downto 0) := x"8";
  signal ctrl_init_done, busy, refresh : std_logic;
  signal ddr_reset_n, ddr_cke, ddr_cs_n, ddr_ras_n, ddr_cas_n,
         ddr_we_n, ddr_odt : std_logic;
  signal ddr_ba : std_logic_vector(2 downto 0);
  signal ddr_addr : std_logic_vector(13 downto 0);
  signal ddr_dq_o, ddr_dq_i : std_logic_vector(63 downto 0);
  signal ddr_dm : std_logic_vector(7 downto 0);
  signal ddr_cmd : std_logic_vector(2 downto 0);
  signal model_init_done, violation : std_logic;
  signal violation_count, refresh_count : natural;
  signal cmd_n, pre_n, act_n : natural := 0;
  signal errors : natural := 0;
begin
  clk <= not clk after 5 ns;

  ctrl : entity work.f64_ddr3_ctrl
    generic map (INIT_RESET_CYCLES => 4, INIT_CKE_CYCLES => 4,
                 INIT_MRS_GAP => 2, INIT_ZQ_CYCLES => 4,
                 T_RCD => 3, T_RP => 3, T_RAS => 6, T_WR => 4,
                 T_RRD => 3, T_RFC => 8,
                 READ_LATENCY => READ_LATENCY,
                 REFRESH_INTERVAL => 120)
    port map (clk => clk, rst => rst,
              be_req_valid_i => be_valid,
              be_req_write_i => be_write,
              be_req_addr_i => be_addr,
              be_req_wdata_i => be_wdata,
              be_req_size_i => be_size,
              be_ready_o => be_ready, be_rdata_o => be_rdata,
              init_done_o => ctrl_init_done, busy_o => busy,
              refresh_o => refresh,
              ddr_reset_n_o => ddr_reset_n, ddr_cke_o => ddr_cke,
              ddr_cs_n_o => ddr_cs_n, ddr_ras_n_o => ddr_ras_n,
              ddr_cas_n_o => ddr_cas_n, ddr_we_n_o => ddr_we_n,
              ddr_ba_o => ddr_ba, ddr_addr_o => ddr_addr,
              ddr_odt_o => ddr_odt, ddr_dq_o => ddr_dq_o,
              ddr_dm_o => ddr_dm, ddr_dq_i => ddr_dq_i,
              ddr_cmd_o => ddr_cmd);

  model : entity work.f64_ddr3_model
    generic map (READ_LATENCY => READ_LATENCY,
                 T_RCD => 3, T_RAS => 6, T_WR => 4, T_RRD => 3,
                 -- Controller refreshes every ~120 cycles plus at
                 -- most one beat of postponement; deadline 400
                 -- must never trip.
                 REFRESH_DEADLINE => 400)
    port map (clk => clk, rst => rst,
              ddr_reset_n_i => ddr_reset_n, ddr_cke_i => ddr_cke,
              ddr_cs_n_i => ddr_cs_n, ddr_ras_n_i => ddr_ras_n,
              ddr_cas_n_i => ddr_cas_n, ddr_we_n_i => ddr_we_n,
              ddr_ba_i => ddr_ba, ddr_addr_i => ddr_addr,
              ddr_dq_i => ddr_dq_o, ddr_dm_i => ddr_dm,
              ddr_dq_o => ddr_dq_i,
              init_done_o => model_init_done,
              violation_o => violation,
              violation_count_o => violation_count,
              refresh_count_o => refresh_count);

  monitor : process (clk)
  begin
    if rising_edge(clk) and ddr_cmd /= "000" then
      cmd_n <= cmd_n + 1;
      if ddr_cmd = "100" then pre_n <= pre_n + 1; end if;
      if ddr_cmd = "001" then act_n <= act_n + 1; end if;
    end if;
  end process;

  stim : process
    procedure check(cond : boolean; msg : string) is
    begin
      if not cond then
        errors <= errors + 1;
        report msg severity error;
      end if;
    end procedure;

    procedure beat(write : std_logic;
                   addr : std_logic_vector(63 downto 0);
                   wdata : std_logic_vector(63 downto 0);
                   size : natural) is
      variable timeout : natural := 0;
    begin
      be_write <= write; be_addr <= addr; be_wdata <= wdata;
      be_size <= std_logic_vector(to_unsigned(size, 4));
      be_valid <= '1';
      loop
        wait until rising_edge(clk);
        timeout := timeout + 1;
        exit when be_ready = '1' or timeout > 3000;
      end loop;
      check(be_ready = '1', "beat timeout");
      wait for 1 ns;
      be_valid <= '0';
      wait until rising_edge(clk);
      wait for 1 ns;
    end procedure;

    function mkaddr(row, bank, col, lane : natural)
      return std_logic_vector is
    begin
      return std_logic_vector(to_unsigned(
        row * 65536 + bank * 8192 + col * 8 + lane, 64));
    end function;

    -- Reference memory: 16 rows x 8 banks x 64 cols.
    type ref_t is array (0 to 16 * 8 * 64 - 1) of
      std_logic_vector(63 downto 0);
    variable ref : ref_t := (others => (others => '0'));
    variable lfsr : unsigned(31 downto 0) := x"1ACEB00C";
    variable row, bank, col, lane, size, idx : natural;
    variable wdata, expect : std_logic_vector(63 downto 0);
    variable mark_cmd, mark_pre, mark_act : natural;

    procedure rnd is
    begin
      lfsr := lfsr(30 downto 0) &
              (lfsr(31) xor lfsr(21) xor lfsr(1) xor lfsr(0));
    end procedure;
  begin
    wait for 23 ns;
    rst <= '0';
    -- Wait for init (both sides agree).
    for i in 0 to 500 loop
      wait until rising_edge(clk);
      exit when ctrl_init_done = '1';
    end loop;
    check(ctrl_init_done = '1', "controller init_done");
    wait until rising_edge(clk);
    check(model_init_done = '1', "model init_done");
    check(violation_count = 0, "violations during init");

    -- Per-bank open rows: write bank0/row1, write bank1/row2,
    -- read bank0/row1 again: must be a bare READ (row still
    -- open), data intact.
    beat('1', mkaddr(1, 0, 4, 0), x"AAAA000000000001", 8);
    ref((1 * 8 + 0) * 64 + 4) := x"AAAA000000000001";
    beat('1', mkaddr(2, 1, 4, 0), x"BBBB000000000002", 8);
    ref((2 * 8 + 1) * 64 + 4) := x"BBBB000000000002";
    mark_cmd := cmd_n; mark_pre := pre_n; mark_act := act_n;
    beat('0', mkaddr(1, 0, 4, 0), (others => '0'), 8);
    check(be_rdata = x"AAAA000000000001",
          "bank0 row data after bank1 traffic");
    check(cmd_n = mark_cmd + 1 and pre_n = mark_pre
          and act_n = mark_act,
          "bank0 row was closed by bank1 traffic (not per-bank)");

    -- Seeded random traffic vs reference, refresh throughout.
    for op in 0 to 599 loop
      rnd; row  := to_integer(lfsr(3 downto 0));
      rnd; bank := to_integer(lfsr(2 downto 0));
      rnd; col  := to_integer(lfsr(5 downto 0));
      rnd; lane := to_integer(lfsr(2 downto 0));
      rnd; size := 1 + (to_integer(lfsr(2 downto 0)) mod (8 - lane));
      rnd; wdata(63 downto 32) := std_logic_vector(lfsr);
      rnd; wdata(31 downto 0)  := std_logic_vector(lfsr);
      idx := (row * 8 + bank) * 64 + col;
      if lfsr(7) = '1' then
        beat('1', mkaddr(row, bank, col, lane), wdata, size);
        expect := ref(idx);
        for i in 0 to 7 loop
          if i >= lane and i < lane + size then
            expect(i * 8 + 7 downto i * 8) :=
              wdata(i * 8 + 7 downto i * 8);
          end if;
        end loop;
        ref(idx) := expect;
      else
        beat('0', mkaddr(row, bank, col, 0), (others => '0'), 8);
        check(be_rdata = ref(idx),
              "random read mismatch op " & integer'image(op) &
              " row " & integer'image(row) &
              " bank " & integer'image(bank) &
              " col " & integer'image(col));
      end if;
    end loop;

    check(refresh_count >= 3,
          "refresh did not fire during traffic, count=" &
          integer'image(refresh_count));
    check(violation = '0' and violation_count = 0,
          "model violations=" & integer'image(violation_count));

    if errors = 0 then
      report "TB_DDR3_SYSTEM PASS (per-bank rows, 600 random "
        & "beats vs reference, refresh x" &
        integer'image(refresh_count) & ", 0 violations)"
        severity note;
    else
      report "TB_DDR3_SYSTEM FAIL errors=" & integer'image(errors)
        severity failure;
    end if;
    stop;
  end process stim;
end architecture sim;
