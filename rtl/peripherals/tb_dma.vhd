-- tb_dma: f64_dma driving f64_ddr3_ctrl + f64_ddr3_model.
-- TB preloads/verifies through a muxed backend master, DMA
-- copies DDR->DDR across rows/banks (refresh firing), unaligned
-- same-lane head/tail partial beats, zero length, BAD_ALIGN.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_dma is
end entity tb_dma;

architecture sim of tb_dma is
  signal clk : std_logic := '0';
  signal rst : std_logic := '1';
  signal addr : std_logic_vector(11 downto 0) := (others => '0');
  signal wdata, rdata : std_logic_vector(63 downto 0) :=
    (others => '0');
  signal we, irq : std_logic := '0';

  -- Backend mux: TB master vs DMA master.
  signal use_dma : std_logic := '0';
  signal tb_valid, tb_write : std_logic := '0';
  signal tb_addr, tb_wdata : std_logic_vector(63 downto 0) :=
    (others => '0');
  signal tb_size : std_logic_vector(3 downto 0) := x"8";
  signal dma_valid, dma_write : std_logic;
  signal dma_addr, dma_wdata : std_logic_vector(63 downto 0);
  signal dma_size : std_logic_vector(3 downto 0);
  signal be_valid, be_write, be_ready : std_logic;
  signal be_addr, be_wdata, be_rdata :
    std_logic_vector(63 downto 0);
  signal be_size : std_logic_vector(3 downto 0);

  signal ctrl_init, busy, refresh : std_logic;
  signal ddr_reset_n, ddr_cke, ddr_cs_n, ddr_ras_n, ddr_cas_n,
         ddr_we_n, ddr_odt : std_logic;
  signal ddr_ba : std_logic_vector(2 downto 0);
  signal ddr_addr : std_logic_vector(13 downto 0);
  signal ddr_dq_o, ddr_dq_i : std_logic_vector(63 downto 0);
  signal ddr_dm : std_logic_vector(7 downto 0);
  signal ddr_cmd : std_logic_vector(2 downto 0);
  signal model_init, violation : std_logic;
  signal violation_count, refresh_count : natural;
  signal errors : natural := 0;
begin
  clk <= not clk after 5 ns;

  be_valid <= dma_valid when use_dma = '1' else tb_valid;
  be_write <= dma_write when use_dma = '1' else tb_write;
  be_addr  <= dma_addr  when use_dma = '1' else tb_addr;
  be_wdata <= dma_wdata when use_dma = '1' else tb_wdata;
  be_size  <= dma_size  when use_dma = '1' else tb_size;

  dma : entity work.f64_dma
    port map (clk => clk, rst => rst,
              mmio_addr_i => addr, mmio_wdata_i => wdata,
              mmio_we_i => we, mmio_rdata_o => rdata,
              irq_o => irq,
              be_req_valid_o => dma_valid,
              be_req_write_o => dma_write,
              be_req_addr_o => dma_addr,
              be_req_wdata_o => dma_wdata,
              be_req_size_o => dma_size,
              be_ready_i => be_ready, be_rdata_i => be_rdata);

  ctrl : entity work.f64_ddr3_ctrl
    generic map (INIT_RESET_CYCLES => 4, INIT_CKE_CYCLES => 4,
                 INIT_MRS_GAP => 2, INIT_ZQ_CYCLES => 4,
                 T_RCD => 3, T_RP => 3, T_RAS => 6, T_WR => 4,
                 T_RRD => 3, T_RFC => 8, READ_LATENCY => 5,
                 REFRESH_INTERVAL => 200)
    port map (clk => clk, rst => rst,
              be_req_valid_i => be_valid,
              be_req_write_i => be_write,
              be_req_addr_i => be_addr,
              be_req_wdata_i => be_wdata,
              be_req_size_i => be_size,
              be_ready_o => be_ready, be_rdata_o => be_rdata,
              init_done_o => ctrl_init, busy_o => busy,
              refresh_o => refresh,
              ddr_reset_n_o => ddr_reset_n, ddr_cke_o => ddr_cke,
              ddr_cs_n_o => ddr_cs_n, ddr_ras_n_o => ddr_ras_n,
              ddr_cas_n_o => ddr_cas_n, ddr_we_n_o => ddr_we_n,
              ddr_ba_o => ddr_ba, ddr_addr_o => ddr_addr,
              ddr_odt_o => ddr_odt, ddr_dq_o => ddr_dq_o,
              ddr_dm_o => ddr_dm, ddr_dq_i => ddr_dq_i,
              ddr_cmd_o => ddr_cmd);

  model : entity work.f64_ddr3_model
    generic map (READ_LATENCY => 5, T_RCD => 3, T_RAS => 6,
                 T_WR => 4, T_RRD => 3, REFRESH_DEADLINE => 600)
    port map (clk => clk, rst => rst,
              ddr_reset_n_i => ddr_reset_n, ddr_cke_i => ddr_cke,
              ddr_cs_n_i => ddr_cs_n, ddr_ras_n_i => ddr_ras_n,
              ddr_cas_n_i => ddr_cas_n, ddr_we_n_i => ddr_we_n,
              ddr_ba_i => ddr_ba, ddr_addr_i => ddr_addr,
              ddr_dq_i => ddr_dq_o, ddr_dm_i => ddr_dm,
              ddr_dq_o => ddr_dq_i, init_done_o => model_init,
              violation_o => violation,
              violation_count_o => violation_count,
              refresh_count_o => refresh_count);

  stim : process
    procedure check(cond : boolean; msg : string) is
    begin
      if not cond then
        errors <= errors + 1;
        report msg severity error;
      end if;
    end procedure;

    procedure wr(off : natural;
                 val : std_logic_vector(63 downto 0)) is
    begin
      addr <= std_logic_vector(to_unsigned(off, 12));
      wdata <= val;
      we <= '1';
      wait until rising_edge(clk);
      wait for 1 ns;
      we <= '0';
    end procedure;

    procedure rd(off : natural;
                 val : out std_logic_vector(63 downto 0)) is
    begin
      addr <= std_logic_vector(to_unsigned(off, 12));
      wait for 2 ns;
      val := rdata;
    end procedure;

    procedure beat(write : std_logic;
                   a : std_logic_vector(63 downto 0);
                   wd : std_logic_vector(63 downto 0);
                   size : natural) is
      variable timeout : natural := 0;
    begin
      tb_write <= write; tb_addr <= a; tb_wdata <= wd;
      tb_size <= std_logic_vector(to_unsigned(size, 4));
      tb_valid <= '1';
      loop
        wait until rising_edge(clk);
        timeout := timeout + 1;
        exit when be_ready = '1' or timeout > 3000;
      end loop;
      check(be_ready = '1', "TB beat timeout");
      wait for 1 ns;
      tb_valid <= '0';
      wait until rising_edge(clk);
      wait for 1 ns;
    end procedure;

    procedure wait_dma_done(msg : string) is
      variable v : std_logic_vector(63 downto 0);
      variable n : natural := 0;
    begin
      loop
        wait until rising_edge(clk);
        rd(16#08#, v);
        n := n + 1;
        exit when v(1) = '1' or n > 100000;
      end loop;
      check(v(1) = '1', "DMA done timeout: " & msg);
    end procedure;

    -- src row1 bank0 col0 = 0x10000; dst row2 bank3 col16.
    constant SRC : std_logic_vector(63 downto 0) :=
      x"0000000000010000";
    constant DST : std_logic_vector(63 downto 0) :=
      x"0000000000026080";
    variable v, expect : std_logic_vector(63 downto 0);
  begin
    wait for 23 ns;
    rst <= '0';
    for i in 0 to 500 loop
      wait until rising_edge(clk);
      exit when ctrl_init = '1';
    end loop;
    check(ctrl_init = '1', "DDR init");

    -- Preload 128 bytes at SRC (pattern byte i = i*5+3), and
    -- poison DST range with 0xEE.
    for w in 0 to 15 loop
      for i in 0 to 7 loop
        expect(i * 8 + 7 downto i * 8) :=
          std_logic_vector(to_unsigned(
            ((w * 8 + i) * 5 + 3) mod 256, 8));
      end loop;
      beat('1', std_logic_vector(unsigned(SRC) + w * 8),
           expect, 8);
      beat('1', std_logic_vector(unsigned(DST) + w * 8),
           x"EEEEEEEEEEEEEEEE", 8);
    end loop;

    -- DMA copy 100 bytes SRC+3 -> DST+3 (same lane 3).
    use_dma <= '1';
    wr(16#28#, x"0000000000000001");  -- irq enable
    wr(16#10#, std_logic_vector(unsigned(SRC) + 3));
    wr(16#18#, std_logic_vector(unsigned(DST) + 3));
    wr(16#20#, x"0000000000000064");  -- 100
    wr(16#00#, x"0000000000000001");
    rd(16#08#, v);
    check(v(0) = '1', "DMA busy");
    wait_dma_done("copy 100");
    check(irq = '1', "DMA IRQ");
    rd(16#30#, v);
    check(v = x"0000000000000064", "DONE_BYTES=100");
    wr(16#08#, x"0000000000000002");  -- W1C done
    check(irq = '0', "DMA IRQ cleared");
    use_dma <= '0';
    wait until rising_edge(clk);
    wait for 1 ns;

    -- Verify DST: bytes 0..2 still 0xEE, 3..102 pattern,
    -- 103..127 still 0xEE.
    for w in 0 to 15 loop
      beat('0', std_logic_vector(unsigned(DST) + w * 8),
           (others => '0'), 8);
      for i in 0 to 7 loop
        if w * 8 + i >= 3 and w * 8 + i < 103 then
          expect(i * 8 + 7 downto i * 8) :=
            std_logic_vector(to_unsigned(
              ((w * 8 + i) * 5 + 3) mod 256, 8));
        else
          expect(i * 8 + 7 downto i * 8) := x"EE";
        end if;
      end loop;
      check(be_rdata = expect, "DST word " & integer'image(w));
    end loop;

    -- Zero length completes immediately.
    use_dma <= '1';
    wr(16#20#, x"0000000000000000");
    wr(16#00#, x"0000000000000001");
    rd(16#08#, v);
    check(v(1) = '1' and v(2) = '0', "zero-len done");
    wr(16#08#, x"0000000000000002");

    -- Mismatched lanes -> BAD_ALIGN, error+done.
    wr(16#10#, SRC);
    wr(16#18#, std_logic_vector(unsigned(DST) + 1));
    wr(16#20#, x"0000000000000010");
    wr(16#00#, x"0000000000000001");
    rd(16#08#, v);
    check(v(1) = '1' and v(2) = '1'
          and v(15 downto 8) = x"01", "BAD_ALIGN status");
    use_dma <= '0';

    check(violation_count = 0, "DDR violations=" &
          integer'image(violation_count));
    check(refresh_count >= 1, "refresh during DMA test");

    if errors = 0 then
      report "TB_DMA PASS (DDR->DDR 100B unaligned copy via "
        & "ctrl+model, zero-len, BAD_ALIGN, IRQ/W1C, refresh x"
        & integer'image(refresh_count) & ")" severity note;
    else
      report "TB_DMA FAIL errors=" & integer'image(errors)
        severity failure;
    end if;
    stop;
  end process stim;
end architecture sim;
