-- tb_rmii_shim: sys_clk 100 MHz, ref_clk 50 MHz (offset phase).
-- FIFO_ADDR_BITS=4 (16-byte max frame) so truncation is testable.
-- 1) TX 4-byte frame: wire must be 7x55 D5 + data, LSB dibit
--    first, tx_en framing exactly those dibits.
-- 2) RX with CRS_DV starting mid-preamble (3 preamble bytes):
--    preamble/SFD stripped, 3 bytes out, last on final byte.
-- 3) RX truncated mid-byte with RX_ER: last byte flagged err.
-- 4) TX 20-byte frame: truncated to 16 on the wire, overflow
--    sticky set.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_rmii_shim is
end entity tb_rmii_shim;

architecture sim of tb_rmii_shim is
  signal sys_clk : std_logic := '0';
  signal ref_clk : std_logic := '0';
  signal rst     : std_logic := '1';
  signal tx_data : std_logic_vector(7 downto 0) := (others => '0');
  signal tx_valid, tx_ready, tx_last, tx_ovf : std_logic := '0';
  signal rx_data : std_logic_vector(7 downto 0);
  signal rx_valid, rx_last, rx_err, rx_ovf : std_logic;
  signal rx_ready : std_logic := '0';
  signal rmii_txd : std_logic_vector(1 downto 0);
  signal rmii_tx_en : std_logic;
  signal rmii_rxd : std_logic_vector(1 downto 0) := "00";
  signal rmii_crs_dv, rmii_rx_er : std_logic := '0';
  signal errors : natural := 0;

  -- Wire capture (dibts sampled as a PHY would, on ref rising).
  type dibit_arr_t is array (0 to 255) of
    std_logic_vector(1 downto 0);
  signal cap : dibit_arr_t := (others => "00");
  signal cap_n : natural := 0;
  signal cap_clear : std_logic := '0';
begin
  sys_clk <= not sys_clk after 5 ns;
  ref_gen : process
  begin
    wait for 3 ns;
    loop
      ref_clk <= not ref_clk;
      wait for 10 ns;
    end loop;
  end process;

  dut : entity work.f64_rmii_shim
    generic map (FIFO_ADDR_BITS => 4, IFG_DIBITS => 8)
    port map (sys_clk => sys_clk, ref_clk => ref_clk, rst => rst,
              tx_data_i => tx_data, tx_valid_i => tx_valid,
              tx_ready_o => tx_ready, tx_last_i => tx_last,
              tx_overflow_o => tx_ovf,
              rx_data_o => rx_data, rx_valid_o => rx_valid,
              rx_ready_i => rx_ready, rx_last_o => rx_last,
              rx_err_o => rx_err, rx_overflow_o => rx_ovf,
              rmii_txd_o => rmii_txd, rmii_tx_en_o => rmii_tx_en,
              rmii_rxd_i => rmii_rxd,
              rmii_crs_dv_i => rmii_crs_dv,
              rmii_rx_er_i => rmii_rx_er);

  capture : process (ref_clk)
  begin
    if rising_edge(ref_clk) then
      if cap_clear = '1' then
        cap_n <= 0;
      elsif rmii_tx_en = '1' then
        cap(cap_n) <= rmii_txd;
        cap_n <= cap_n + 1;
      end if;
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

    procedure tx_byte(b : std_logic_vector(7 downto 0);
                      last : std_logic) is
    begin
      tx_data <= b; tx_last <= last; tx_valid <= '1';
      loop
        wait until rising_edge(sys_clk);
        exit when tx_ready = '1';
      end loop;
      wait for 1 ns;
      tx_valid <= '0'; tx_last <= '0';
    end procedure;

    procedure wait_cap(n : natural) is
      variable timeout : natural := 0;
    begin
      while cap_n < n and timeout < 2000 loop
        wait until rising_edge(ref_clk);
        timeout := timeout + 1;
      end loop;
      check(cap_n >= n, "timeout waiting for TX dibits");
      wait for 100 ns;  -- let tx_en drop; no extra dibits
    end procedure;

    impure function cap_byte(i : natural)
      return std_logic_vector is
      variable b : std_logic_vector(7 downto 0);
    begin
      for k in 0 to 3 loop
        b(k * 2 + 1 downto k * 2) := cap(i * 4 + k);
      end loop;
      return b;
    end function;

    procedure clear_cap is
    begin
      cap_clear <= '1';
      wait until rising_edge(ref_clk);
      wait for 1 ns;
      cap_clear <= '0';
    end procedure;

    -- Drive one byte onto RMII RX, changing after ref rising.
    procedure rx_drive_byte(b : std_logic_vector(7 downto 0)) is
    begin
      for k in 0 to 3 loop
        rmii_rxd <= b(k * 2 + 1 downto k * 2);
        wait until rising_edge(ref_clk);
        wait for 1 ns;
      end loop;
    end procedure;

    procedure rx_expect(b : std_logic_vector(7 downto 0);
                        last, err : std_logic) is
      variable timeout : natural := 0;
    begin
      rx_ready <= '1';
      while rx_valid /= '1' and timeout < 500 loop
        wait until rising_edge(sys_clk);
        timeout := timeout + 1;
      end loop;
      check(rx_valid = '1', "timeout waiting for RX byte");
      check(rx_data = b, "RX data mismatch");
      check(rx_last = last, "RX last mismatch");
      check(rx_err = err, "RX err mismatch");
      wait until rising_edge(sys_clk);
      wait for 1 ns;
      rx_ready <= '0';
    end procedure;
  begin
    wait for 47 ns;
    rst <= '0';
    wait for 50 ns;

    -- 1) TX normal frame DE AD BE EF.
    clear_cap;
    tx_byte(x"DE", '0'); tx_byte(x"AD", '0');
    tx_byte(x"BE", '0'); tx_byte(x"EF", '1');
    wait_cap(48);
    check(cap_n = 48, "TX dibit count /= 48");
    for i in 0 to 6 loop
      check(cap_byte(i) = x"55", "preamble byte mismatch");
    end loop;
    check(cap_byte(7) = x"D5", "SFD mismatch");
    check(cap_byte(8) = x"DE" and cap_byte(9) = x"AD" and
          cap_byte(10) = x"BE" and cap_byte(11) = x"EF",
          "TX data mismatch");
    check(tx_ovf = '0', "tx overflow set on normal frame");

    -- 2) RX, CRS_DV from mid-preamble.
    rmii_crs_dv <= '1';
    rx_drive_byte(x"55"); rx_drive_byte(x"55");
    rx_drive_byte(x"55"); rx_drive_byte(x"D5");
    rx_drive_byte(x"01"); rx_drive_byte(x"02");
    rx_drive_byte(x"03");
    rmii_crs_dv <= '0'; rmii_rxd <= "00";
    rx_expect(x"01", '0', '0');
    rx_expect(x"02", '0', '0');
    rx_expect(x"03", '1', '0');

    -- 3) RX truncated mid-byte + RX_ER.
    rmii_crs_dv <= '1';
    for i in 0 to 6 loop rx_drive_byte(x"55"); end loop;
    rx_drive_byte(x"D5");
    rx_drive_byte(x"11");
    rmii_rx_er <= '1';
    rmii_rxd <= "10"; wait until rising_edge(ref_clk);
    wait for 1 ns;
    rmii_rxd <= "01"; wait until rising_edge(ref_clk);
    wait for 1 ns;
    rmii_crs_dv <= '0'; rmii_rx_er <= '0'; rmii_rxd <= "00";
    rx_expect(x"11", '1', '1');

    -- 4) TX oversize frame: 20 bytes, depth 16.
    clear_cap;
    for i in 0 to 19 loop
      if i = 19 then
        tx_byte(std_logic_vector(to_unsigned(i, 8)), '1');
      else
        tx_byte(std_logic_vector(to_unsigned(i, 8)), '0');
      end if;
    end loop;
    wait_cap(96);
    check(cap_n = 96, "oversize TX dibit count /= 96");
    check(cap_byte(8) = x"00" and cap_byte(23) = x"0F",
          "oversize TX data mismatch (expect bytes 0..15)");
    check(tx_ovf = '1', "tx overflow not set on oversize frame");

    -- 5) Back-to-back TX frames queued before transmission.
    clear_cap;
    tx_byte(x"AA", '0'); tx_byte(x"BB", '1');
    tx_byte(x"CC", '1');
    wait_cap(76);
    check(cap_n = 76, "back-to-back TX dibit count /= 76");
    check(cap_byte(8) = x"AA" and cap_byte(9) = x"BB",
          "back-to-back frame 1 data");
    check(cap_byte(17) = x"D5" and cap_byte(18) = x"CC",
          "back-to-back frame 2 SFD/data");

    -- 6) RX overflow: 20 data bytes, 16-deep FIFO, no reader.
    rmii_crs_dv <= '1';
    for i in 0 to 6 loop rx_drive_byte(x"55"); end loop;
    rx_drive_byte(x"D5");
    for i in 0 to 19 loop
      rx_drive_byte(std_logic_vector(to_unsigned(i, 8)));
    end loop;
    rmii_crs_dv <= '0'; rmii_rxd <= "00";
    wait for 200 ns;
    check(rx_ovf = '1', "rx overflow not set");

    wait for 50 ns;
    if errors = 0 then
      report "TB_RMII_SHIM PASS (TX preamble/SFD/data, RX strip/"
        & "last, RX trunc+err, TX truncation, back-to-back, "
        & "RX overflow)" severity note;
    else
      report "TB_RMII_SHIM FAIL errors=" & integer'image(errors)
        severity failure;
    end if;
    stop;
  end process stim;
end architecture sim;
