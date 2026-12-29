-- tang_ps2_rx: PS/2 device-to-host byte receiver.
--
-- f64_soc (DECISIONS #20) takes already-decoded bytes on
-- ps2_*_rx_data / ps2_*_rx_valid (one-cycle pulse) and the wire
-- protocol was left as "FPGA-stage".  This is that stage for the
-- receive direction only: 11-bit frames (start 0, 8 data bits
-- LSB-first, odd parity, stop 1), sampled on falling edges of
-- the device clock, which is asynchronous to clk and therefore
-- passed through two-flop synchronisers.
--
-- Host-to-device transmit (the soc's ps2_*_tx_data/valid) is NOT
-- implemented here: it needs open-drain clock/data control with
-- inhibit timing and an ACK handshake, and whether the board
-- even routes PS/2 (vs USB) is unverified.  The top ties the
-- pins to 'Z' and drops soc TX bytes; see README.md TODOs.
--
-- A frame with bad start/parity/stop is dropped.  If the device
-- clock stalls mid-frame for TIMEOUT_CYCLES sys clocks the
-- partial frame is abandoned, so a hot-plug or a missed edge
-- cannot wedge the receiver permanently.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tang_ps2_rx is
  generic (
    -- ~100 us at 50 MHz.  PS/2 clock is 10-16.7 kHz, so a whole
    -- frame is ~0.7-1.1 ms; the timeout only needs to exceed the
    -- longest legitimate inter-edge gap (~50 us).
    TIMEOUT_CYCLES : natural := 5000
  );
  port (
    clk        : in  std_logic;
    rst        : in  std_logic;        -- synchronous, active high
    ps2_clk    : in  std_logic;        -- asynchronous device clock
    ps2_data   : in  std_logic;        -- asynchronous device data
    byte_data  : out std_logic_vector(7 downto 0);
    byte_valid : out std_logic         -- one-cycle pulse
  );
end entity tang_ps2_rx;

architecture rtl of tang_ps2_rx is
  signal clk_sync_r  : std_logic_vector(2 downto 0) := (others => '1');
  signal data_sync_r : std_logic_vector(1 downto 0) := (others => '1');
  signal shift_r     : std_logic_vector(10 downto 0) := (others => '0');
  signal bit_cnt_r   : natural range 0 to 11 := 0;
  signal idle_cnt_r  : natural range 0 to TIMEOUT_CYCLES := 0;
  signal byte_r      : std_logic_vector(7 downto 0) := (others => '0');
  signal valid_r     : std_logic := '0';

  -- Odd parity: data bits + parity bit must contain an odd
  -- number of 1s, i.e. their XOR is 1.
  function parity_ok(frame : std_logic_vector(10 downto 0))
    return boolean is
    variable x : std_logic := '0';
  begin
    for i in 1 to 9 loop               -- data (1..8) + parity (9)
      x := x xor frame(i);
    end loop;
    return x = '1';
  end function;
begin
  byte_data  <= byte_r;
  byte_valid <= valid_r;

  process (clk)
    variable falling : boolean;
    variable frame   : std_logic_vector(10 downto 0);
  begin
    if rising_edge(clk) then
      clk_sync_r  <= clk_sync_r(1 downto 0) & ps2_clk;
      data_sync_r <= data_sync_r(0) & ps2_data;
      valid_r     <= '0';
      if rst = '1' then
        bit_cnt_r  <= 0;
        idle_cnt_r <= 0;
      else
        falling := (clk_sync_r(2) = '1') and (clk_sync_r(1) = '0');
        if falling then
          idle_cnt_r <= 0;
          frame := data_sync_r(1) & shift_r(10 downto 1);
          shift_r <= frame;
          if bit_cnt_r = 10 then
            bit_cnt_r <= 0;
            -- frame(0)=start, frame(8..1)=data, frame(9)=parity,
            -- frame(10)=stop after the shift above.
            if frame(0) = '0' and frame(10) = '1'
               and parity_ok(frame) then
              byte_r  <= frame(8 downto 1);
              valid_r <= '1';
            end if;
          else
            bit_cnt_r <= bit_cnt_r + 1;
          end if;
        elsif bit_cnt_r > 0 then
          if idle_cnt_r = TIMEOUT_CYCLES then
            bit_cnt_r  <= 0;           -- abandon partial frame
            idle_cnt_r <= 0;
          else
            idle_cnt_r <= idle_cnt_r + 1;
          end if;
        end if;
      end if;
    end if;
  end process;
end architecture rtl;
