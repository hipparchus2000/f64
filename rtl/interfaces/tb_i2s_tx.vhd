-- tb_i2s_tx: capture SDATA/WS on BCLK rising edges and check
-- Philips framing: WS low cycles 0..15, high 16..31; cycle 0
-- carries previous right LSB, left MSB..LSB at cycles 1..16,
-- right MSB..bit1 at 17..31.  Frames: A53C/1234 len16, then
-- ABFF/3CFF len8 (must transmit AB00/3C00: low bits suppressed),
-- then nothing queued -> silent frame + one underrun pulse.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_i2s_tx is
end entity tb_i2s_tx;

architecture sim of tb_i2s_tx is
  signal clk    : std_logic := '0';
  signal rst    : std_logic := '1';
  signal enable : std_logic := '0';
  signal fdata  : std_logic_vector(31 downto 0) := (others => '0');
  signal flen   : unsigned(5 downto 0) := to_unsigned(16, 6);
  signal fvalid : std_logic := '0';
  signal fready : std_logic;
  signal underrun : std_logic;
  signal bclk, ws, sdata : std_logic;
  signal underrun_count : natural := 0;
  signal errors : natural := 0;

  -- Effective transmitted halves per frame (after len masking).
  type frame_arr_t is array (0 to 2) of
    std_logic_vector(31 downto 0);
  constant FRAMES : frame_arr_t :=
    (x"A53C1234", x"AB003C00", x"00000000");

  function expected_sdata(sample : natural) return std_logic is
    variable f : natural := sample / 32;
    variable p : natural := sample mod 32;
  begin
    if p = 0 then
      if f = 0 then return '0';
      else return FRAMES(f - 1)(0); end if;  -- prev right LSB
    elsif p <= 16 then
      return FRAMES(f)(32 - p);              -- left bit 16-p
    else
      return FRAMES(f)(32 - p);              -- right bit 32-p
    end if;
  end function;
begin
  clk <= not clk after 5 ns;

  dut : entity work.f64_i2s_tx
    generic map (HALF_DIV => 2)
    port map (clk => clk, rst => rst, enable_i => enable,
              frame_data_i => fdata, frame_len_i => flen,
              frame_valid_i => fvalid, frame_ready_o => fready,
              underrun_o => underrun, bclk_o => bclk, ws_o => ws,
              sdata_o => sdata);

  count_underrun : process (clk)
  begin
    if rising_edge(clk) and underrun = '1' then
      underrun_count <= underrun_count + 1;
    end if;
  end process;

  stim : process
    procedure push(data : std_logic_vector(31 downto 0);
                   len : natural) is
    begin
      fdata  <= data;
      flen   <= to_unsigned(len, 6);
      fvalid <= '1';
      loop
        wait until rising_edge(clk);
        exit when fready = '1';
      end loop;
      wait for 1 ns;
      fvalid <= '0';
    end procedure;
  begin
    wait for 23 ns;
    rst <= '0';
    -- Queue frame 0 before enabling; ready must drop while held.
    push(x"A53C1234", 16);
    if fready /= '0' then
      errors <= errors + 1;
      report "ready not low with frame held" severity error;
    end if;
    enable <= '1';
    -- Capture 3 frames = 96 BCLK samples; queue frame 1 early.
    for i in 0 to 95 loop
      if i = 4 then
        push(x"ABFF3CFF", 8);
      end if;
      wait until rising_edge(bclk);
      wait for 1 ns;
      if sdata /= expected_sdata(i) then
        errors <= errors + 1;
        report "sdata mismatch sample " & integer'image(i)
          severity error;
      end if;
      if (i mod 32) < 16 and ws /= '0' then
        errors <= errors + 1;
        report "ws should be low sample " & integer'image(i)
          severity error;
      end if;
      if (i mod 32) >= 16 and ws /= '1' then
        errors <= errors + 1;
        report "ws should be high sample " & integer'image(i)
          severity error;
      end if;
    end loop;
    enable <= '0';  -- before a 4th silent frame can underrun
    wait for 30 ns;
    if underrun_count /= 1 then
      errors <= errors + 1;
      report "underrun count = " &
        integer'image(underrun_count) & ", expected 1"
        severity error;
    end if;
    -- Disabled: BCLK/WS/SDATA must park low.
    wait for 100 ns;
    if bclk /= '0' or ws /= '0' or sdata /= '0' then
      errors <= errors + 1;
      report "outputs not parked low when disabled" severity error;
    end if;
    -- Re-enable with len=31: must clamp to 16 (full frame out).
    push(x"80017FFE", 31);
    enable <= '1';
    for i in 0 to 31 loop
      wait until rising_edge(bclk);
      wait for 1 ns;
      if i = 1 and sdata /= '1' then
        errors <= errors + 1;
        report "len clamp: left MSB missing" severity error;
      end if;
      if i = 16 and sdata /= '1' then
        errors <= errors + 1;
        report "len clamp: left LSB missing" severity error;
      end if;
      if i = 17 and sdata /= '0' then
        errors <= errors + 1;
        report "len clamp: right MSB wrong" severity error;
      end if;
    end loop;
    enable <= '0';
    if errors = 0 then
      report "TB_I2S_TX PASS (96 BCLK samples, len masking, "
        & "underrun silence, len clamp)" severity note;
    else
      report "TB_I2S_TX FAIL errors=" & integer'image(errors)
        severity failure;
    end if;
    stop;
  end process stim;
end architecture sim;
