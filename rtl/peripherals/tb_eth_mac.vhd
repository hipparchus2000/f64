-- tb_eth_mac: f64_eth_mac + f64_rmii_shim wired TX pins back
-- into RX pins (100 Mb/s RMII loopback shape; the NEO PHY is
-- unknown and may be RGMII -- this proves MAC/shim logic, not
-- the board interface).  Checks:
--   * TX pad+FCS byte-exact on the MAC stream (TB CRC);
--   * looped frame delivered: RX_LEN, buffer bytes, counters,
--     IRQ, RX_ACK release;
--   * other-unicast filtered (counter, no error), then
--     delivered with promiscuous on;
--   * bad TX_LEN error-completes with no frame;
--   * injected bad-FCS and runt frames -> rx_errors;
--   * injected broadcast frame delivered.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_eth_mac is
end entity tb_eth_mac;

architecture sim of tb_eth_mac is
  signal sys_clk : std_logic := '0';
  signal ref_clk : std_logic := '0';
  signal rst : std_logic := '1';
  signal addr : std_logic_vector(12 downto 0) := (others => '0');
  signal wdata, rdata : std_logic_vector(63 downto 0) :=
    (others => '0');
  signal we, irq : std_logic := '0';
  -- MAC <-> shim streams
  signal mac_tx_data, shim_rx_data : std_logic_vector(7 downto 0);
  signal mac_tx_valid, mac_tx_ready, mac_tx_last : std_logic;
  signal shim_rx_valid, shim_rx_last, shim_rx_err : std_logic;
  signal mac_rx_ready : std_logic;
  -- RMII loopback pins
  signal rmii_txd : std_logic_vector(1 downto 0);
  signal rmii_tx_en : std_logic;
  signal tx_ovf, rx_ovf : std_logic;
  -- TB injection into MAC RX (muxed over shim RX)
  signal inject : std_logic := '0';
  signal inj_data : std_logic_vector(7 downto 0) := (others => '0');
  signal inj_valid, inj_last : std_logic := '0';
  signal mac_rx_data : std_logic_vector(7 downto 0);
  signal mac_rx_valid, mac_rx_last, mac_rx_err : std_logic;
  -- TX stream capture
  type cap_t is array (0 to 2047) of std_logic_vector(7 downto 0);
  signal cap : cap_t := (others => (others => '0'));
  signal cap_n : natural := 0;
  signal cap_clear : std_logic := '0';
  signal errors : natural := 0;

  function crc32(crc : unsigned(31 downto 0);
                 byte_v : std_logic_vector(7 downto 0))
    return unsigned is
    variable c : unsigned(31 downto 0) := crc;
  begin
    for i in 0 to 7 loop
      if (c(0) xor byte_v(i)) = '1' then
        c := ('0' & c(31 downto 1)) xor x"EDB88320";
      else
        c := '0' & c(31 downto 1);
      end if;
    end loop;
    return c;
  end function;
begin
  sys_clk <= not sys_clk after 5 ns;
  ref_clk <= not ref_clk after 10 ns;  -- 50 MHz RMII ref

  mac_rx_data  <= inj_data  when inject = '1' else shim_rx_data;
  mac_rx_valid <= inj_valid when inject = '1' else shim_rx_valid;
  mac_rx_last  <= inj_last  when inject = '1' else shim_rx_last;
  mac_rx_err   <= '0'       when inject = '1' else shim_rx_err;

  mac : entity work.f64_eth_mac
    port map (clk => sys_clk, rst => rst,
              mmio_addr_i => addr, mmio_wdata_i => wdata,
              mmio_we_i => we, mmio_rdata_o => rdata,
              irq_o => irq, link_up_i => '1',
              tx_data_o => mac_tx_data, tx_valid_o => mac_tx_valid,
              tx_ready_i => mac_tx_ready, tx_last_o => mac_tx_last,
              rx_data_i => mac_rx_data, rx_valid_i => mac_rx_valid,
              rx_ready_o => mac_rx_ready, rx_last_i => mac_rx_last,
              rx_err_i => mac_rx_err);

  shim : entity work.f64_rmii_shim
    port map (sys_clk => sys_clk, ref_clk => ref_clk, rst => rst,
              tx_data_i => mac_tx_data, tx_valid_i => mac_tx_valid,
              tx_ready_o => mac_tx_ready, tx_last_i => mac_tx_last,
              tx_overflow_o => tx_ovf,
              rx_data_o => shim_rx_data, rx_valid_o => shim_rx_valid,
              rx_ready_i => mac_rx_ready, rx_last_o => shim_rx_last,
              rx_err_o => shim_rx_err, rx_overflow_o => rx_ovf,
              rmii_txd_o => rmii_txd, rmii_tx_en_o => rmii_tx_en,
              rmii_rxd_i => rmii_txd, rmii_crs_dv_i => rmii_tx_en,
              rmii_rx_er_i => '0');

  capture : process (sys_clk)
  begin
    if rising_edge(sys_clk) then
      if cap_clear = '1' then
        cap_n <= 0;
      elsif mac_tx_valid = '1' and mac_tx_ready = '1' then
        cap(cap_n) <= mac_tx_data;
        cap_n <= cap_n + 1;
      end if;
    end if;
  end process capture;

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
      addr <= std_logic_vector(to_unsigned(off, 13));
      wdata <= val;
      we <= '1';
      wait until rising_edge(sys_clk);
      wait for 1 ns;
      we <= '0';
    end procedure;

    procedure rd(off : natural;
                 val : out std_logic_vector(63 downto 0)) is
    begin
      addr <= std_logic_vector(to_unsigned(off, 13));
      wait for 2 ns;
      val := rdata;
    end procedure;

    -- Write a frame (dst, src, ethertype, payload pattern) into
    -- the TX window; frame length len (>=14).
    procedure load_frame(dst0 : std_logic_vector(7 downto 0);
                         len : natural) is
      variable slot_v : std_logic_vector(63 downto 0);
      variable byte_v : std_logic_vector(7 downto 0);
    begin
      for s in 0 to (len + 7) / 8 - 1 loop
        for i in 0 to 7 loop
          case s * 8 + i is
            when 0 => byte_v := dst0;
            when 1 => byte_v := x"66";
            when 2 => byte_v := x"34";
            when 3 => byte_v := x"00";
            when 4 => byte_v := x"00";
            when 5 => byte_v := x"01";
            when 6 => byte_v := x"02";
            when 7 => byte_v := x"66";
            when 8 => byte_v := x"34";
            when 9 => byte_v := x"00";
            when 10 => byte_v := x"00";
            when 11 => byte_v := x"01";
            when 12 => byte_v := x"08";
            when 13 => byte_v := x"00";
            when others =>
              byte_v := std_logic_vector(
                to_unsigned((s * 8 + i) mod 256, 8));
          end case;
          slot_v(i * 8 + 7 downto i * 8) := byte_v;
        end loop;
        wr(16#800# + s * 8, slot_v);
      end loop;
      wr(16#28#, std_logic_vector(to_unsigned(len, 64)));
    end procedure;

    procedure wait_status(bit_i : natural; msg : string) is
      variable v : std_logic_vector(63 downto 0);
      variable n : natural := 0;
    begin
      loop
        wait until rising_edge(sys_clk);
        rd(16#08#, v);
        n := n + 1;
        exit when v(bit_i) = '1' or n > 100000;
      end loop;
      check(v(bit_i) = '1', "status timeout: " & msg);
    end procedure;

    procedure inject_frame(dst0 : std_logic_vector(7 downto 0);
                           len : natural;  -- incl FCS
                           good_fcs : boolean) is
      variable crc : unsigned(31 downto 0) := (others => '1');
      variable byte_v : std_logic_vector(7 downto 0);
      variable fcs : unsigned(31 downto 0);
    begin
      inject <= '1';
      for i in 0 to len - 5 loop
        case i is
          when 0 => byte_v := dst0;
          when 1 => byte_v := x"66";
          when 2 => byte_v := x"34";
          when 3 => byte_v := x"00";
          when 4 => byte_v := x"00";
          when 5 => byte_v := x"01";
          when others =>
            byte_v := std_logic_vector(to_unsigned(i mod 256, 8));
        end case;
        crc := crc32(crc, byte_v);
        inj_data <= byte_v;
        inj_valid <= '1';
        inj_last <= '0';
        wait until rising_edge(sys_clk);
        wait for 1 ns;
      end loop;
      fcs := not crc;
      if not good_fcs then fcs := fcs xor x"000000FF"; end if;
      for i in 0 to 3 loop
        inj_data <= std_logic_vector(fcs(i * 8 + 7 downto i * 8));
        inj_valid <= '1';
        if i = 3 then inj_last <= '1'; else inj_last <= '0'; end if;
        wait until rising_edge(sys_clk);
        wait for 1 ns;
      end loop;
      inj_valid <= '0';
      inj_last <= '0';
      inject <= '0';
      wait until rising_edge(sys_clk);
      wait for 1 ns;
    end procedure;

    variable v : std_logic_vector(63 downto 0);
    variable crc : unsigned(31 downto 0);
    variable fcs : unsigned(31 downto 0);
  begin
    wait for 43 ns;
    rst <= '0';
    wait until rising_edge(sys_clk);
    wait for 1 ns;

    rd(16#48#, v);
    check(v = x"0000000000640003", "LINK 100FD");
    wr(16#10#, x"0000000000000007");  -- irq rx|tx|error

    --------------------------------------------------------------
    -- Loopback frame to own MAC, len 42 -> padded to 60 + FCS.
    --------------------------------------------------------------
    cap_clear <= '1';
    wait until rising_edge(sys_clk);
    wait for 1 ns;
    cap_clear <= '0';
    load_frame(x"02", 42);
    wr(16#30#, x"0000000000000001");
    wait_status(3, "tx_done loopback");
    -- Captured wire frame: 64 bytes, pad zeros, FCS exact.
    check(cap_n = 64, "wire length 64, got " &
          integer'image(cap_n));
    crc := (others => '1');
    for i in 0 to 59 loop
      crc := crc32(crc, cap(i));
      if i >= 42 then
        check(cap(i) = x"00", "pad byte zero");
      end if;
    end loop;
    fcs := not crc;
    for i in 0 to 3 loop
      check(cap(60 + i) =
            std_logic_vector(fcs(i * 8 + 7 downto i * 8)),
            "FCS byte " & integer'image(i));
    end loop;
    -- RX delivery through RMII loopback.
    wait_status(2, "rx_ready loopback");
    check(irq = '1', "IRQ on rx/tx");
    rd(16#38#, v);
    check(v = x"000000000000003C", "RX_LEN 60 (padded)");
    rd(16#1000#, v);
    check(v(7 downto 0) = x"02" and v(15 downto 8) = x"66",
          "RX buffer dst MAC");
    rd(16#58#, v);
    check(v(31 downto 0) = x"00000001", "tx_frames=1");
    rd(16#60#, v);
    check(v(31 downto 0) = x"00000001", "rx_frames=1");
    wr(16#40#, x"0000000000000001");  -- RX_ACK
    wr(16#08#, x"0000000000000018");  -- W1C tx_done+error
    rd(16#08#, v);
    check(v(2) = '0' and v(3) = '0', "rx_ready/tx_done cleared");

    --------------------------------------------------------------
    -- Other-unicast: filtered, no error, no rx_ready.
    --------------------------------------------------------------
    load_frame(x"00", 60);  -- dst 00:66:34:00:00:01, not ours
    wr(16#30#, x"0000000000000001");
    wait_status(3, "tx_done filtered");
    for i in 0 to 3000 loop
      wait until rising_edge(sys_clk);
      rd(16#78#, v);
      exit when v(31 downto 0) = x"00000001";
    end loop;
    check(v(31 downto 0) = x"00000001", "rx_filtered=1");
    rd(16#08#, v);
    check(v(2) = '0' and v(4) = '0',
          "filtered: no rx_ready, no error");
    wr(16#08#, x"0000000000000008");

    -- Promiscuous: same frame delivered.
    wr(16#00#, x"0000000000000003");
    wr(16#30#, x"0000000000000001");
    wait_status(2, "rx_ready promiscuous");
    wr(16#40#, x"0000000000000001");
    wr(16#08#, x"0000000000000008");
    wr(16#00#, x"0000000000000001");

    --------------------------------------------------------------
    -- Bad TX_LEN error-completes.
    --------------------------------------------------------------
    wr(16#28#, x"000000000000000A");
    wr(16#30#, x"0000000000000001");
    rd(16#08#, v);
    check(v(3) = '1' and v(4) = '1', "bad len tx_done+error");
    rd(16#68#, v);
    check(v(31 downto 0) = x"00000001", "tx_errors=1");
    wr(16#08#, x"0000000000000018");

    --------------------------------------------------------------
    -- Injected bad FCS, runt, broadcast.
    --------------------------------------------------------------
    inject_frame(x"02", 64, false);
    rd(16#70#, v);
    check(v(31 downto 0) = x"00000001", "rx_errors bad FCS");
    inject_frame(x"02", 40, true);  -- runt (<64 incl FCS)
    rd(16#70#, v);
    check(v(31 downto 0) = x"00000002", "rx_errors runt");
    wr(16#08#, x"0000000000000010");  -- W1C error
    inject_frame(x"FF", 64, true);   -- broadcast dst
    rd(16#08#, v);
    check(v(2) = '1', "broadcast delivered");
    rd(16#38#, v);
    check(v = x"000000000000003C", "broadcast RX_LEN 60");
    wr(16#40#, x"0000000000000001");

    check(tx_ovf = '0' and rx_ovf = '0', "shim overflow flags");

    if errors = 0 then
      report "TB_ETH_MAC PASS (RMII loopback, pad+FCS exact, "
        & "filter/promiscuous, bad-len/FCS/runt, broadcast)"
        severity note;
    else
      report "TB_ETH_MAC FAIL errors=" & integer'image(errors)
        severity failure;
    end if;
    stop;
  end process stim;
end architecture sim;
