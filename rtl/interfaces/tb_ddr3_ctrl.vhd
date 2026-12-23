-- tb_ddr3_ctrl: small placeholder timings.  Checks:
--  * backend beat presented during init stalls (no ready)
--    until init completes; init issues MRS(ba 2,3,1,0) then ZQ;
--  * write then read same row: ACT,WRITE then READ only (hit),
--    read data captured READ_LATENCY cycles after READ;
--  * read different row: PRE,ACT,READ (miss);
--  * partial write size/lane -> DM mask;
--  * beat presented during refresh stalls until REF completes.
-- Address map {row,bank,col,lane}: row1/bank2/col4 = 0x14020,
-- row2/bank2/col4 = 0x24020 (ROW14/COL10/BANK3).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_ddr3_ctrl is
end entity tb_ddr3_ctrl;

architecture sim of tb_ddr3_ctrl is
  constant READ_LATENCY : natural := 4;
  signal clk : std_logic := '0';
  signal rst : std_logic := '1';
  signal be_valid, be_write, be_ready : std_logic := '0';
  signal be_addr, be_wdata, be_rdata :
    std_logic_vector(63 downto 0) := (others => '0');
  signal be_size : std_logic_vector(3 downto 0) := x"8";
  signal init_done, busy, refresh : std_logic;
  signal ddr_reset_n, ddr_cke, ddr_cs_n, ddr_ras_n, ddr_cas_n,
         ddr_we_n, ddr_odt : std_logic;
  signal ddr_ba : std_logic_vector(2 downto 0);
  signal ddr_addr : std_logic_vector(13 downto 0);
  signal ddr_dq_o, ddr_dq_i : std_logic_vector(63 downto 0) :=
    (others => '0');
  signal ddr_dm : std_logic_vector(7 downto 0);
  signal ddr_cmd : std_logic_vector(2 downto 0);
  signal errors : natural := 0;

  -- Command monitor: every non-NOP command, in order.
  type cmd_arr_t is array (0 to 255) of
    std_logic_vector(2 downto 0);
  type ba_arr_t is array (0 to 255) of
    std_logic_vector(2 downto 0);
  signal cmd_log : cmd_arr_t := (others => "000");
  signal ba_log  : ba_arr_t := (others => "000");
  signal cmd_n   : natural := 0;
  signal dm_at_write : std_logic_vector(7 downto 0) :=
    (others => '1');
  signal dq_at_write : std_logic_vector(63 downto 0) :=
    (others => '0');
  -- Data the TB "device" returns on the next read.
  signal read_data_next : std_logic_vector(63 downto 0) :=
    x"1122334455667788";
begin
  clk <= not clk after 5 ns;

  dut : entity work.f64_ddr3_ctrl
    generic map (INIT_RESET_CYCLES => 4, INIT_CKE_CYCLES => 4,
                 INIT_MRS_GAP => 2, INIT_ZQ_CYCLES => 4,
                 T_RCD => 3, T_RP => 3, T_RAS => 5, T_WR => 3,
                 T_RFC => 6, READ_LATENCY => READ_LATENCY,
                 REFRESH_INTERVAL => 90)
    port map (clk => clk, rst => rst,
              be_req_valid_i => be_valid,
              be_req_write_i => be_write,
              be_req_addr_i => be_addr,
              be_req_wdata_i => be_wdata,
              be_req_size_i => be_size,
              be_ready_o => be_ready, be_rdata_o => be_rdata,
              init_done_o => init_done, busy_o => busy,
              refresh_o => refresh,
              ddr_reset_n_o => ddr_reset_n, ddr_cke_o => ddr_cke,
              ddr_cs_n_o => ddr_cs_n, ddr_ras_n_o => ddr_ras_n,
              ddr_cas_n_o => ddr_cas_n, ddr_we_n_o => ddr_we_n,
              ddr_ba_o => ddr_ba, ddr_addr_o => ddr_addr,
              ddr_odt_o => ddr_odt, ddr_dq_o => ddr_dq_o,
              ddr_dm_o => ddr_dm, ddr_dq_i => ddr_dq_i,
              ddr_cmd_o => ddr_cmd);

  monitor : process (clk)
  begin
    if rising_edge(clk) and ddr_cmd /= "000" then
      cmd_log(cmd_n) <= ddr_cmd;
      ba_log(cmd_n)  <= ddr_ba;
      cmd_n <= cmd_n + 1;
      if ddr_cmd = "011" then  -- WRITE
        dm_at_write <= ddr_dm;
        dq_at_write <= ddr_dq_o;
      end if;
    end if;
  end process;

  -- Fake device read data: valid READ_LATENCY cycles after READ.
  device : process
  begin
    wait until rising_edge(clk);
    if ddr_cmd = "010" then
      for i in 1 to READ_LATENCY - 1 loop
        wait until rising_edge(clk);
      end loop;
      wait for 1 ns;
      ddr_dq_i <= read_data_next;
      wait until rising_edge(clk);
      wait for 1 ns;
      ddr_dq_i <= (others => '0');
    end if;
  end process;

  stim : process
    procedure check(cond : boolean; msg : string) is
    begin
      if cond = false then
        errors <= errors + 1;
        report msg severity error;
      end if;
    end procedure;

    -- Present a held beat; wait for ready pulse; drop valid.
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
        exit when be_ready = '1' or timeout > 2000;
      end loop;
      check(be_ready = '1', "beat timeout");
      wait for 1 ns;
      be_valid <= '0';
      wait until rising_edge(clk);
      wait for 1 ns;
    end procedure;

    variable mark : natural;
    variable cycles : natural;
  begin
    wait for 23 ns;
    rst <= '0';
    -- Beat during init must stall: present write immediately,
    -- ready must not pulse before init_done.
    be_write <= '1';
    be_addr  <= x"0000000000014020";
    be_wdata <= x"DEADBEEFCAFEBABE";
    be_size  <= x"8";
    be_valid <= '1';
    cycles := 0;
    loop
      wait until rising_edge(clk);
      cycles := cycles + 1;
      if be_ready = '1' then
        check(init_done = '1',
              "ready pulsed before init_done");
        exit;
      end if;
      check(cycles < 500, "init/write timeout");
      exit when cycles >= 500;
    end loop;
    wait for 1 ns;
    be_valid <= '0';
    wait until rising_edge(clk);
    wait for 1 ns;
    check(init_done = '1', "init_done not set");
    -- Init commands: MRS x4 (ba 2,3,1,0), ZQ, then ACT, WRITE.
    check(cmd_log(0) = "110" and ba_log(0) = "010", "MRS2 first");
    check(cmd_log(1) = "110" and ba_log(1) = "011", "MRS3 second");
    check(cmd_log(2) = "110" and ba_log(2) = "001", "MRS1 third");
    check(cmd_log(3) = "110" and ba_log(3) = "000", "MRS0 fourth");
    check(cmd_log(4) = "111", "ZQ after MRS");
    check(cmd_log(5) = "001", "ACT for first write");
    check(cmd_log(6) = "011", "WRITE after ACT");
    check(dm_at_write = x"00", "DM for full 8-byte write");
    check(dq_at_write = x"DEADBEEFCAFEBABE", "DQ write data");

    -- Read same row: READ only, data captured.
    mark := cmd_n;
    beat('0', x"0000000000014020", (others => '0'), 8);
    check(be_rdata = x"1122334455667788", "read data captured");
    check(cmd_n = mark + 1 and cmd_log(mark) = "010",
          "row hit should issue READ only");

    -- Read different row, same bank: PRE, ACT, READ.
    read_data_next <= x"A5A5A5A5A5A5A5A5";
    mark := cmd_n;
    beat('0', x"0000000000024020", (others => '0'), 8);
    check(be_rdata = x"A5A5A5A5A5A5A5A5", "row-miss read data");
    check(cmd_n = mark + 3 and cmd_log(mark) = "100"
          and cmd_log(mark + 1) = "001"
          and cmd_log(mark + 2) = "010",
          "row miss should be PRE,ACT,READ");

    -- Partial write: size 2 at lane 1 -> DM = not 00000110.
    beat('1', x"0000000000024021", x"000000000000BEEF", 2);
    check(dm_at_write = "11111001", "DM mask for size2 lane1");

    -- Refresh stall: wait for a REF command, present a beat at
    -- once; ready must wait for refresh (T_RFC=6) plus the beat.
    cycles := 0;
    loop
      wait until rising_edge(clk);
      cycles := cycles + 1;
      exit when ddr_cmd = "101" or cycles > 1000;
    end loop;
    check(ddr_cmd = "101", "no REF command seen");
    be_write <= '0';
    be_addr  <= x"0000000000024020";
    be_size  <= x"8";
    be_valid <= '1';
    cycles := 0;
    loop
      wait until rising_edge(clk);
      cycles := cycles + 1;
      exit when be_ready = '1' or cycles > 500;
    end loop;
    check(be_ready = '1', "post-refresh beat timeout");
    check(cycles >= 6,
          "beat completed during refresh, cycles=" &
          integer'image(cycles));
    wait for 1 ns;
    be_valid <= '0';

    wait for 50 ns;
    if errors = 0 then
      report "TB_DDR3_CTRL PASS (init stall+sequence, row hit/"
        & "miss, DM mask, refresh stall)" severity note;
    else
      report "TB_DDR3_CTRL FAIL errors=" & integer'image(errors)
        severity failure;
    end if;
    stop;
  end process stim;
end architecture sim;
