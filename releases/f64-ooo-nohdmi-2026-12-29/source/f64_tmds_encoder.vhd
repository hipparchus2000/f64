-- f64_tmds_encoder: one DVI/HDMI TMDS channel, 8b/10b encoder.
--
-- Implements the DVI 1.0 TMDS encoding algorithm (the same code
-- words HDMI uses for video data periods and control periods):
--   stage 1: XOR/XNOR chain chosen by input popcount, q_m(8)
--            records which was used (1 = XOR, 0 = XNOR);
--   stage 2: optional inversion of q_m(7 downto 0) chosen from
--            the running disparity counter, q_out(9) is the
--            inversion flag, q_out(8) = q_m(8).
-- With de_i = '0' the four control tokens are emitted from
-- ctrl_i (c1 & c0; on the blue channel c0 = HSYNC, c1 = VSYNC)
-- and the disparity counter is reset to zero, per spec.
--
-- This is the encoder only: no serialiser (that needs the 10x
-- pixel clock / OSERDES-equivalent), no differential driver, no
-- HDMI data-island (TERC4) encoding, no scrambling.  One symbol
-- per clk cycle, registered output, 1-cycle latency: data_i /
-- de_i / ctrl_i sampled at a rising edge appear on tmds_o after
-- that edge, with valid_o high from the first symbol after reset.
-- disparity_o exposes the counter (ones minus zeros so far) for
-- test/debug; it is not needed by a serialiser.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_tmds_encoder is
  port (
    clk         : in  std_logic;   -- pixel clock
    rst         : in  std_logic;   -- synchronous, active high
    data_i      : in  std_logic_vector(7 downto 0);
    de_i        : in  std_logic;   -- data enable (video period)
    ctrl_i      : in  std_logic_vector(1 downto 0);  -- c1 & c0
    tmds_o      : out std_logic_vector(9 downto 0);
    valid_o     : out std_logic;
    disparity_o : out signed(4 downto 0)
  );
end entity f64_tmds_encoder;

architecture rtl of f64_tmds_encoder is
  signal cnt_r   : signed(4 downto 0) := (others => '0');
  signal tmds_r  : std_logic_vector(9 downto 0) := (others => '0');
  signal valid_r : std_logic := '0';

  function popcount8(v : std_logic_vector(7 downto 0))
    return natural is
    variable n : natural range 0 to 8 := 0;
  begin
    for i in 0 to 7 loop
      if v(i) = '1' then n := n + 1; end if;
    end loop;
    return n;
  end function;
begin
  tmds_o      <= tmds_r;
  valid_o     <= valid_r;
  disparity_o <= cnt_r;

  main : process (clk)
    variable n1d  : natural range 0 to 8;
    variable xnor_v : boolean;
    variable qm   : std_logic_vector(8 downto 0);
    variable n1, n0 : natural range 0 to 8;
    variable cnt  : integer range -16 to 15;
  begin
    if rising_edge(clk) then
      if rst = '1' then
        cnt_r   <= (others => '0');
        tmds_r  <= (others => '0');
        valid_r <= '0';
      else
        valid_r <= '1';
        cnt := to_integer(cnt_r);
        if de_i = '0' then
          -- Control period tokens (DVI spec table), disparity reset.
          case ctrl_i is
            when "00"   => tmds_r <= "1101010100";
            when "01"   => tmds_r <= "0010101011";
            when "10"   => tmds_r <= "0101010100";
            when others => tmds_r <= "1010101011";
          end case;
          cnt_r <= (others => '0');
        else
          -- Stage 1: minimise transitions.
          n1d := popcount8(data_i);
          xnor_v := (n1d > 4) or (n1d = 4 and data_i(0) = '0');
          qm(0) := data_i(0);
          for i in 1 to 7 loop
            if xnor_v then
              qm(i) := not (qm(i - 1) xor data_i(i));
            else
              qm(i) := qm(i - 1) xor data_i(i);
            end if;
          end loop;
          if xnor_v then qm(8) := '0'; else qm(8) := '1'; end if;
          n1 := popcount8(qm(7 downto 0));
          n0 := 8 - n1;
          -- Stage 2: DC balance.
          if cnt = 0 or n1 = n0 then
            tmds_r(9) <= not qm(8);
            tmds_r(8) <= qm(8);
            if qm(8) = '1' then
              tmds_r(7 downto 0) <= qm(7 downto 0);
              cnt_r <= to_signed(cnt + (n1 - n0), 5);
            else
              tmds_r(7 downto 0) <= not qm(7 downto 0);
              cnt_r <= to_signed(cnt + (n0 - n1), 5);
            end if;
          elsif (cnt > 0 and n1 > n0) or (cnt < 0 and n0 > n1) then
            tmds_r(9) <= '1';
            tmds_r(8) <= qm(8);
            tmds_r(7 downto 0) <= not qm(7 downto 0);
            if qm(8) = '1' then
              cnt_r <= to_signed(cnt + 2 + (n0 - n1), 5);
            else
              cnt_r <= to_signed(cnt + (n0 - n1), 5);
            end if;
          else
            tmds_r(9) <= '0';
            tmds_r(8) <= qm(8);
            tmds_r(7 downto 0) <= qm(7 downto 0);
            if qm(8) = '1' then
              cnt_r <= to_signed(cnt + (n1 - n0), 5);
            else
              cnt_r <= to_signed(cnt - 2 + (n1 - n0), 5);
            end if;
          end if;
        end if;
      end if;
    end if;
  end process main;
end architecture rtl;
