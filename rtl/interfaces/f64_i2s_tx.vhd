-- f64_i2s_tx: Philips I2S transmitter from a 32-bit frame stream.
--
-- Input stream (clk domain): one frame = {left(15 downto 0),
-- right(15 downto 0)} in frame_data_i(31 downto 16 / 15 downto 0),
-- frame_len_i = valid bits per channel, left-justified in each
-- 16-bit half (bits past len are transmitted as zero; len = 0 is
-- a mute frame, len > 16 clamps to 16).  Standard valid/ready:
-- transfer on a clk edge with frame_valid_i and frame_ready_o
-- both high.  One holding register: a frame may be queued at any
-- time (including before enable_i), ready drops while it waits.
--
-- Output: BCLK divided from clk by 2*HALF_DIV, 32 BCLK per frame
-- (16 per channel), WS low = left, high = right.  Philips
-- timing: SDATA/WS change on the BCLK falling edge, receivers
-- sample on the rising edge, and WS changes one BCLK before the
-- MSB -- so the cycle in which WS toggles still carries the
-- previous channel's LSB, and each channel's MSB..LSB occupy
-- the following 16 BCLK cycles.  MSB first.
--
-- If no frame is queued at a frame boundary, a silent frame is
-- transmitted and underrun_o pulses for one clk.  enable_i low
-- stops BCLK low, WS/SDATA low, and resets the frame phase (a
-- queued frame is kept).  No MCLK generation and no codec
-- register interface: whether the board codec is clock master
-- or slave is a board decision not made here.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_i2s_tx is
  generic (
    HALF_DIV : positive := 4  -- clk cycles per BCLK half period
  );
  port (
    clk           : in  std_logic;
    rst           : in  std_logic;  -- synchronous, active high
    enable_i      : in  std_logic;
    frame_data_i  : in  std_logic_vector(31 downto 0);
    frame_len_i   : in  unsigned(5 downto 0);  -- bits/channel
    frame_valid_i : in  std_logic;
    frame_ready_o : out std_logic;
    underrun_o    : out std_logic;
    bclk_o        : out std_logic;
    ws_o          : out std_logic;
    sdata_o       : out std_logic
  );
end entity f64_i2s_tx;

architecture rtl of f64_i2s_tx is
  signal hold_data_r : std_logic_vector(31 downto 0) :=
    (others => '0');
  signal hold_len_r  : unsigned(5 downto 0) := (others => '0');
  signal hold_valid_r : std_logic := '0';

  signal cur_data_r : std_logic_vector(31 downto 0) :=
    (others => '0');
  signal cur_len_r  : unsigned(5 downto 0) := (others => '0');

  signal running_r  : std_logic := '0';
  signal phase_r    : natural range 0 to 2 * HALF_DIV - 1 := 0;
  signal pos_r      : natural range 0 to 31 := 0;  -- BCLK cycle
  signal ws_r       : std_logic := '0';
  signal sdata_r    : std_logic := '0';
  signal underrun_r : std_logic := '0';

  -- SDATA for BCLK cycle p of a frame (p=0 handled by caller:
  -- it carries the previous frame's right LSB).
  function sdata_at(p : natural;
                    frame : std_logic_vector(31 downto 0);
                    len : unsigned(5 downto 0))
    return std_logic is
    variable k : natural;  -- 0 = MSB of channel
  begin
    if p >= 1 and p <= 16 then        -- left bits 15..0
      k := p - 1;
      if k < to_integer(len) then
        return frame(31 - k);
      else
        return '0';
      end if;
    elsif p >= 17 then                -- right bits 15..1
      k := p - 17;
      if k < to_integer(len) then
        return frame(15 - k);
      else
        return '0';
      end if;
    else
      return '0';
    end if;
  end function;

  function clamp_len(len : unsigned(5 downto 0))
    return unsigned is
  begin
    if len > 16 then return to_unsigned(16, 6);
    else return len; end if;
  end function;
begin
  frame_ready_o <= not hold_valid_r;
  underrun_o    <= underrun_r;
  ws_o          <= ws_r;
  sdata_o       <= sdata_r;
  bclk_o <= '1' when running_r = '1' and phase_r >= HALF_DIV
            else '0';

  main : process (clk)
    variable next_pos : natural range 0 to 31;
  begin
    if rising_edge(clk) then
      underrun_r <= '0';
      if rst = '1' then
        hold_valid_r <= '0';
        running_r    <= '0';
        phase_r      <= 0;
        pos_r        <= 0;
        ws_r         <= '0';
        sdata_r      <= '0';
        cur_data_r   <= (others => '0');
        cur_len_r    <= (others => '0');
      else
        -- Input holding register.
        if frame_valid_i = '1' and hold_valid_r = '0' then
          hold_data_r  <= frame_data_i;
          hold_len_r   <= clamp_len(frame_len_i);
          hold_valid_r <= '1';
        end if;

        if enable_i = '0' then
          running_r  <= '0';
          phase_r    <= 0;
          pos_r      <= 0;
          ws_r       <= '0';
          sdata_r    <= '0';
        elsif running_r = '0' then
          -- Start at BCLK cycle 0 (WS low, previous LSB = 0) and
          -- latch the first frame.
          running_r <= '1';
          phase_r   <= 0;
          pos_r     <= 0;
          ws_r      <= '0';
          sdata_r   <= '0';
          if hold_valid_r = '1' then
            cur_data_r   <= hold_data_r;
            cur_len_r    <= hold_len_r;
            hold_valid_r <= '0';
          else
            cur_data_r  <= (others => '0');
            cur_len_r   <= to_unsigned(16, 6);
            underrun_r  <= '1';
          end if;
        elsif phase_r = 2 * HALF_DIV - 1 then
          -- BCLK falling edge: advance cycle, update WS/SDATA.
          phase_r <= 0;
          if pos_r = 31 then next_pos := 0;
          else next_pos := pos_r + 1; end if;
          pos_r <= next_pos;
          if next_pos < 16 then ws_r <= '0';
          else ws_r <= '1'; end if;
          if next_pos = 0 then
            -- Right LSB of the finishing frame, then latch next.
            if cur_len_r = 16 then
              sdata_r <= cur_data_r(0);
            else
              sdata_r <= '0';
            end if;
            if hold_valid_r = '1' then
              cur_data_r   <= hold_data_r;
              cur_len_r    <= hold_len_r;
              hold_valid_r <= '0';
            else
              cur_data_r <= (others => '0');
              cur_len_r  <= to_unsigned(16, 6);
              underrun_r <= '1';
            end if;
          else
            sdata_r <= sdata_at(next_pos, cur_data_r, cur_len_r);
          end if;
        else
          phase_r <= phase_r + 1;
        end if;
      end if;
    end if;
  end process main;
end architecture rtl;
