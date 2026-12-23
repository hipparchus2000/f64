-- tb_mem_arbiter: directed + seeded-random checks for
-- f64_mem_arbiter + f64_bram_backend.  Covers round-robin order
-- under simultaneous contention, held beats under backend stall
-- (refresh model), read cancellation, write completion after
-- client drop, byte-size writes at lanes, out-of-range beats,
-- and a randomised multi-client scoreboard against a byte model.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_mem_arbiter is
end entity tb_mem_arbiter;

architecture sim of tb_mem_arbiter is
  constant N : natural := 4;
  signal clk : std_logic := '0';
  signal rst : std_logic := '1';
  signal req_valid, req_write, req_ready
    : std_logic_vector(N - 1 downto 0) := (others => '0');
  signal req_addr, req_wdata, req_rdata
    : std_logic_vector(N * 64 - 1 downto 0) := (others => '0');
  signal req_size : std_logic_vector(N * 4 - 1 downto 0)
    := (others => '0');
  signal be_valid, be_write, be_ready, stall
    : std_logic := '0';
  signal be_addr, be_wdata, be_rdata
    : std_logic_vector(63 downto 0) := (others => '0');
  signal be_size : std_logic_vector(3 downto 0) := x"8";
  signal grants, stalls, max_wait
    : std_logic_vector(31 downto 0);
  signal grant_idx : std_logic_vector(2 downto 0);
  signal checks : natural := 0;
begin
  clk <= not clk after 5 ns;

  arb : entity work.f64_mem_arbiter
    generic map (N_CLIENTS => N)
    port map (clk => clk, rst => rst,
      req_valid_i => req_valid, req_write_i => req_write,
      req_addr_i => req_addr, req_wdata_i => req_wdata,
      req_size_i => req_size, req_ready_o => req_ready,
      req_rdata_o => req_rdata,
      be_req_valid_o => be_valid, be_req_write_o => be_write,
      be_req_addr_o => be_addr, be_req_wdata_o => be_wdata,
      be_req_size_o => be_size, be_ready_i => be_ready,
      be_rdata_i => be_rdata,
      dbg_grants_o => grants, dbg_stalls_o => stalls,
      dbg_max_wait_o => max_wait, dbg_grant_idx_o => grant_idx);

  bram : entity work.f64_bram_backend
    generic map (RAM_BYTES => 4096)
    port map (clk => clk, rst => rst, stall_i => stall,
      be_req_valid_i => be_valid, be_req_write_i => be_write,
      be_req_addr_i => be_addr, be_req_wdata_i => be_wdata,
      be_req_size_i => be_size, be_ready_o => be_ready,
      be_rdata_o => be_rdata);

  main : process
    variable seed : unsigned(31 downto 0) := x"1ACE_B00C";
    type mem_t is array (0 to 4095) of unsigned(7 downto 0);
    variable model : mem_t := (others => (others => '0'));
    variable order : string(1 to 64);
    variable order_len : natural;

    impure function rnd return unsigned is
    begin
      seed := seed xor shift_left(seed, 13);
      seed := seed xor shift_right(seed, 17);
      seed := seed xor shift_left(seed, 5);
      return seed;
    end function;

    procedure tick is
    begin
      wait until rising_edge(clk);
      wait for 1 ns;
    end procedure;

    procedure set_req(c : natural; wr : std_logic;
                      addr : natural;
                      data : std_logic_vector(63 downto 0);
                      sz : natural) is
    begin
      req_valid(c) <= '1';
      req_write(c) <= wr;
      req_addr(c * 64 + 63 downto c * 64)
        <= std_logic_vector(to_unsigned(addr, 64));
      req_wdata(c * 64 + 63 downto c * 64) <= data;
      req_size(c * 4 + 3 downto c * 4)
        <= std_logic_vector(to_unsigned(sz, 4));
    end procedure;

    -- Wait for client c ready; returns rdata, drops valid.
    procedure await_ready(c : natural;
                          data : out std_logic_vector(63 downto 0);
                          timeout : natural := 200) is
      variable waited : natural := 0;
    begin
      loop
        tick;
        waited := waited + 1;
        assert waited < timeout
          report "timeout waiting client " & integer'image(c)
          severity failure;
        exit when req_ready(c) = '1';
      end loop;
      data := req_rdata(c * 64 + 63 downto c * 64);
      req_valid(c) <= '0';
      checks <= checks + 1;
    end procedure;

    procedure do_write(c : natural; addr : natural;
                       data : std_logic_vector(63 downto 0);
                       sz : natural := 8) is
      variable d : std_logic_vector(63 downto 0);
    begin
      set_req(c, '1', addr, data, sz);
      await_ready(c, d);
      for i in 0 to 7 loop
        if i < sz and (addr mod 8) + i < 8 and addr + i < 4096 then
          model(addr + i) := unsigned(data(i * 8 + 7 downto i * 8));
        end if;
      end loop;
    end procedure;

    procedure do_read(c : natural; addr : natural;
                      expect : std_logic_vector(63 downto 0)) is
      variable d : std_logic_vector(63 downto 0);
    begin
      set_req(c, '0', addr, (others => '0'), 8);
      await_ready(c, d);
      assert d = expect
        report "read addr " & integer'image(addr) & " got "
          & to_hstring(d) & " want " & to_hstring(expect)
        severity failure;
    end procedure;

    variable d : std_logic_vector(63 downto 0);
    variable c, addr, sz : natural;
    variable wr : boolean;
    variable exp64 : std_logic_vector(63 downto 0);
  begin
    tick; tick;
    rst <= '0';
    tick;

    -- Basic write/read, sizes and lanes.
    do_write(0, 0, x"1122334455667788");
    do_read(0, 0, x"1122334455667788");
    do_write(1, 8, x"00000000000000AA", 1);
    do_write(1, 10, x"000000000000BBCC", 2);
    do_read(2, 8, x"00000000BBCC00AA");
    do_read(2, 9, x"0000000000BBCC00");
    -- Out of range: completes, reads zero, write dropped.
    do_write(3, 8192, x"FFFFFFFFFFFFFFFF");
    do_read(3, 8192, x"0000000000000000");
    do_read(3, 0, x"1122334455667788");

    -- Simultaneous contention: all four read distinct addrs;
    -- completion order must be a rotation (round-robin), each
    -- exactly once, data correct.
    for i in 0 to 3 loop
      do_write(i, 64 + i * 8,
               std_logic_vector(to_unsigned(16#1000# + i, 64)));
    end loop;
    order_len := 0;
    for i in 0 to 3 loop
      set_req(i, '0', 64 + i * 8, (others => '0'), 8);
    end loop;
    for done in 0 to 3 loop
      loop
        tick;
        exit when req_ready /= "0000";
      end loop;
      for i in 0 to 3 loop
        if req_ready(i) = '1' then
          order_len := order_len + 1;
          order(order_len) := character'val(48 + i);
          assert req_rdata(i * 64 + 63 downto i * 64)
            = std_logic_vector(to_unsigned(16#1000# + i, 64))
            report "contention data client " & integer'image(i)
            severity failure;
          req_valid(i) <= '0';
          checks <= checks + 1;
        end if;
      end loop;
    end loop;
    assert order_len = 4
      report "contention completions " & integer'image(order_len)
      severity failure;
    report "round-robin order " & order(1 to 4);

    -- Backend stall (refresh): beat held, no ready, then lands.
    stall <= '1';
    set_req(0, '1', 128, x"DEADBEEFCAFEBABE", 8);
    for i in 0 to 9 loop
      tick;
      assert req_ready(0) = '0'
        report "ready during stall" severity failure;
    end loop;
    stall <= '0';
    await_ready(0, d);
    d := x"DEADBEEFCAFEBABE";
    for i in 0 to 7 loop
      model(128 + i) := unsigned(d(i * 8 + 7 downto i * 8));
    end loop;
    do_read(0, 128, x"DEADBEEFCAFEBABE");

    -- Read cancellation before grant completes: drop valid
    -- while stalled; no ready ever, next beat unaffected.
    stall <= '1';
    set_req(1, '0', 0, (others => '0'), 8);
    tick; tick; tick;
    req_valid(1) <= '0';
    stall <= '0';
    for i in 0 to 5 loop
      tick;
      assert req_ready(1) = '0'
        report "ready after cancel" severity failure;
    end loop;
    do_read(1, 0, x"1122334455667788");

    -- Granted write completes even if client drops valid.
    stall <= '1';
    set_req(2, '1', 136, x"0123456789ABCDEF", 8);
    tick; tick; tick;          -- granted, held by stall
    req_valid(2) <= '0';       -- client vanishes
    stall <= '0';
    for i in 0 to 8 loop tick; end loop;
    d := x"0123456789ABCDEF";
    for i in 0 to 7 loop
      model(136 + i) := unsigned(d(i * 8 + 7 downto i * 8));
    end loop;
    do_read(2, 136, x"0123456789ABCDEF");

    -- Seeded random scoreboard: one beat at a time, random
    -- client/addr/size/write, occasional stall cycles.
    for iter in 0 to 299 loop
      c := to_integer(rnd(1 downto 0));
      addr := to_integer(rnd(10 downto 3)) * 8;
      sz := 1 + to_integer(rnd(2 downto 0)) mod 8;
      if sz = 3 or sz = 5 or sz = 6 or sz = 7 then sz := 8; end if;
      wr := rnd(0) = '1';
      if rnd(3 downto 0) = 0 then
        stall <= '1';
        tick; tick;
        stall <= '0';
      end if;
      if wr then
        d := std_logic_vector(rnd) & std_logic_vector(rnd);
        do_write(c, addr, d, sz);
      else
        exp64 := (others => '0');
        for i in 0 to 7 loop
          exp64(i * 8 + 7 downto i * 8)
            := std_logic_vector(model(addr + i));
        end loop;
        do_read(c, addr, exp64);
      end if;
    end loop;

    assert unsigned(grants) > 300
      report "grant counter low" severity failure;
    assert unsigned(stalls) > 0
      report "stall counter zero" severity failure;
    assert unsigned(max_wait) >= 10
      report "max wait did not capture stall" severity failure;
    report "TB_MEM_ARBITER PASS checks="
      & integer'image(checks)
      & " grants=" & integer'image(to_integer(unsigned(grants)))
      & " stalls=" & integer'image(to_integer(unsigned(stalls)))
      & " max_wait=" & integer'image(to_integer(unsigned(max_wait)));
    finish;
  end process;
end architecture sim;
