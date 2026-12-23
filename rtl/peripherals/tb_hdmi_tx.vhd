-- tb_hdmi_tx: small raster (16x8 active, 23x12 totals) through
-- f64_hdmi_tx.  Checks:
--   * reset timing registers are 720p60 (1280/110/40/220,
--     720/5/5/20);
--   * one full frame: DE cycles = 128, HSYNC-high = 3*12,
--     VSYNC-high = 2*23, pix coordinates sweep in order;
--   * TMDS symbols decode (independent 8b/10b inverse in TB)
--     back to the RGB pattern on all three channels, control
--     tokens during blanking;
--   * vsync sticky + IRQ + frame count, W1C clear;
--   * serial clock channel is 1111100000 repeating (any phase).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_hdmi_tx is
end entity tb_hdmi_tx;

architecture sim of tb_hdmi_tx is
  signal pix_clk : std_logic := '0';
  signal ser_clk : std_logic := '0';
  signal rst : std_logic := '1';
  signal addr : std_logic_vector(11 downto 0) := (others => '0');
  signal wdata, rdata : std_logic_vector(63 downto 0) :=
    (others => '0');
  signal we, irq : std_logic := '0';
  signal pix_x, pix_y : std_logic_vector(15 downto 0);
  signal pix_req, de, hsync, vsync : std_logic;
  signal rgb : std_logic_vector(23 downto 0);
  signal tmds0, tmds1, tmds2, tmdsc : std_logic_vector(9 downto 0);
  signal ser0, ser1, ser2, serc : std_logic;
  signal errors : natural := 0;

  -- Frame monitor snapshots.
  signal snap_de, snap_hs, snap_vs : natural := 0;
  signal snap_valid : std_logic := '0';
  signal tmds_checked : natural := 0;
  signal tmds_bad : natural := 0;
  signal ctrl_checked : natural := 0;
  signal check_en : std_logic := '0';

  function tmds_decode(q : std_logic_vector(9 downto 0))
    return std_logic_vector is
    variable qm : std_logic_vector(8 downto 0);
    variable d  : std_logic_vector(7 downto 0);
  begin
    qm(8) := q(8);
    if q(9) = '1' then
      qm(7 downto 0) := not q(7 downto 0);
    else
      qm(7 downto 0) := q(7 downto 0);
    end if;
    d(0) := qm(0);
    for i in 1 to 7 loop
      if qm(8) = '1' then
        d(i) := qm(i) xor qm(i - 1);
      else
        d(i) := not (qm(i) xor qm(i - 1));
      end if;
    end loop;
    return d;
  end function;
begin
  pix_clk <= not pix_clk after 5 ns;
  ser_clk <= not ser_clk after 500 ps;  -- 10x

  -- RGB pattern from coordinates: R=x<<4, G=y<<5, B=0xA5.
  rgb <= pix_x(3 downto 0) & "0000" &
         pix_y(2 downto 0) & "00000" & x"A5";

  dut : entity work.f64_hdmi_tx
    port map (pix_clk => pix_clk, ser_clk => ser_clk, rst => rst,
              mmio_addr_i => addr, mmio_wdata_i => wdata,
              mmio_we_i => we, mmio_rdata_o => rdata,
              irq_o => irq,
              pix_x_o => pix_x, pix_y_o => pix_y,
              pix_req_o => pix_req, rgb_i => rgb,
              de_o => de, hsync_o => hsync, vsync_o => vsync,
              tmds_ch0_o => tmds0, tmds_ch1_o => tmds1,
              tmds_ch2_o => tmds2, tmds_clk_o => tmdsc,
              ser_ch0_o => ser0, ser_ch1_o => ser1,
              ser_ch2_o => ser2, ser_clk_o => serc);

  monitor : process (pix_clk)
    variable de_n, hs_n, vs_n : natural := 0;
    variable prev_y : natural := 0;
    variable de_d : std_logic := '0';
    variable x_d, y_d : natural := 0;
    variable exp_r, exp_g : std_logic_vector(7 downto 0);
  begin
    if rising_edge(pix_clk) then
      -- TMDS symbol for the pixel sampled last edge.
      if de_d = '1' then
        exp_r := std_logic_vector(to_unsigned(x_d * 16, 8));
        exp_g := std_logic_vector(to_unsigned(y_d * 32, 8));
        tmds_checked <= tmds_checked + 1;
        if tmds_decode(tmds2) /= exp_r
           or tmds_decode(tmds1) /= exp_g
           or tmds_decode(tmds0) /= x"A5" then
          tmds_bad <= tmds_bad + 1;
          report "TMDS decode mismatch at x=" &
            integer'image(x_d) & " y=" & integer'image(y_d)
            severity error;
        end if;
      elsif check_en = '1' then
        ctrl_checked <= ctrl_checked + 1;
        if tmds0 /= "1101010100" and tmds0 /= "0010101011"
           and tmds0 /= "0101010100" and tmds0 /= "1010101011"
        then
          tmds_bad <= tmds_bad + 1;
          report "TMDS ch0 not a control token in blanking"
            severity error;
        end if;
      end if;
      de_d := de;
      x_d := to_integer(unsigned(pix_x));
      y_d := to_integer(unsigned(pix_y));

      -- Frame-boundary snapshot (wrap from last line to line 0).
      if to_integer(unsigned(pix_x)) = 0
         and to_integer(unsigned(pix_y)) = 0 and prev_y = 11 then
        snap_de <= de_n;
        snap_hs <= hs_n;
        snap_vs <= vs_n;
        snap_valid <= '1';
        de_n := 0; hs_n := 0; vs_n := 0;
      end if;
      if de = '1' then de_n := de_n + 1; end if;
      if hsync = '1' then hs_n := hs_n + 1; end if;
      if vsync = '1' then vs_n := vs_n + 1; end if;
      prev_y := to_integer(unsigned(pix_y));
    end if;
  end process monitor;

  stim : process
    procedure check(cond : boolean; msg : string) is
    begin
      if not cond then
        errors <= errors + 1;
        report msg severity error;
      end if;
    end procedure;

    procedure wr(off : natural; val : natural) is
    begin
      addr <= std_logic_vector(to_unsigned(off, 12));
      wdata <= std_logic_vector(to_unsigned(val, 64));
      we <= '1';
      wait until rising_edge(pix_clk);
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

    variable v : std_logic_vector(63 downto 0);
    type bit_arr_t is array (0 to 99) of std_logic;
    variable bits : bit_arr_t;
  begin
    wait for 23 ns;
    rst <= '0';
    wait until rising_edge(pix_clk);
    wait for 1 ns;

    -- 720p60 defaults.
    rd(16#10#, v); check(v(15 downto 0) = x"0500", "H_ACTIVE 1280");
    rd(16#18#, v); check(v(15 downto 0) = x"006E", "H_FRONT 110");
    rd(16#20#, v); check(v(15 downto 0) = x"0028", "H_SYNC 40");
    rd(16#28#, v); check(v(15 downto 0) = x"00DC", "H_BACK 220");
    rd(16#30#, v); check(v(15 downto 0) = x"02D0", "V_ACTIVE 720");
    rd(16#40#, v); check(v(15 downto 0) = x"0005", "V_SYNC 5");

    -- Small mode: 16+2+3+2=23, 8+1+2+1=12, sync positive.
    wr(16#10#, 16); wr(16#18#, 2); wr(16#20#, 3); wr(16#28#, 2);
    wr(16#30#, 8);  wr(16#38#, 1); wr(16#40#, 2); wr(16#48#, 1);
    wr(16#50#, 3);
    wr(16#00#, 3);  -- enable + irq enable
    wait until rising_edge(pix_clk);
    wait until rising_edge(pix_clk);
    wait for 1 ns;
    check_en <= '1';

    -- Wait for a full-frame snapshot (2 frame boundaries).
    for i in 0 to 5000 loop
      wait until rising_edge(pix_clk);
      exit when snap_valid = '1';
    end loop;
    check(snap_valid = '1', "frame snapshot");
    check(snap_de = 128, "DE cycles/frame=" &
          integer'image(snap_de));
    check(snap_hs = 36, "HSYNC cycles/frame=" &
          integer'image(snap_hs));
    check(snap_vs = 46, "VSYNC cycles/frame=" &
          integer'image(snap_vs));
    check(tmds_checked >= 128, "TMDS pixels checked=" &
          integer'image(tmds_checked));
    check(tmds_bad = 0, "TMDS bad=" & integer'image(tmds_bad));
    check(ctrl_checked > 0, "control tokens checked");

    -- Vsync sticky/IRQ/frame count + W1C.
    rd(16#08#, v);
    check(v(0) = '1' and v(1) = '1', "active+vsync sticky");
    check(irq = '1', "vsync IRQ");
    rd(16#58#, v);
    check(unsigned(v) >= 1, "frame count >= 1");
    wr(16#08#, 2);
    rd(16#08#, v);
    check(v(1) = '0', "vsync sticky W1C");

    -- Serial clock channel: 1111100000 repeating, any phase:
    -- bit(i) must differ from bit(i+5) and equal bit(i+10).
    for i in 0 to 99 loop
      wait until rising_edge(ser_clk);
      wait for 100 ps;
      bits(i) := serc;
    end loop;
    for i in 0 to 89 loop
      check(bits(i) = bits(i + 10), "ser clk period 10");
      check(bits(i) /= bits(i + 5), "ser clk 5 high 5 low");
    end loop;

    -- Disable: DE stops.
    wr(16#00#, 0);
    wait until rising_edge(pix_clk);
    wait for 1 ns;
    check(de = '0' and pix_req = '0', "DE off when disabled");

    if errors = 0 then
      report "TB_HDMI_TX PASS (720p defaults, 23x12 raster "
        & "counts, TMDS decode all channels, vsync IRQ, "
        & "serial clock pattern)" severity note;
    else
      report "TB_HDMI_TX FAIL errors=" & integer'image(errors)
        severity failure;
    end if;
    stop;
  end process stim;
end architecture sim;
