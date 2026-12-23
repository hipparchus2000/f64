-- tb_tmds_encoder: known-vector + round-trip/disparity checks.
-- Known vectors were computed with an independent implementation
-- of the DVI spec flowchart (not by reading this RTL back):
--   from cnt=0: 00->0100000000 (cnt -8), 00->1111111111 (+2),
--   00->0100000000 (-6), FF->0011111111 (0), FF->1000000000 (-8),
--   55->0100110011 (-8), AA->1000110011 (-8), 01->0111111111 (0),
--   80->0110000000 (-6), 0F->1111111010 (0), F0->1000000101 (-4),
--   3C->0010111110 (-2).
-- Control tokens: 00/01/10/11 -> 1101010100 / 0010101011 /
-- 0101010100 / 1010101011, disparity reset to 0.
-- Then an LFSR byte stream is decoded in the TB (invert if bit9,
-- XOR/XNOR chain per bit8) and must round-trip, with |cnt| <= 8
-- throughout (the algorithm's bound for arbitrary data).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_tmds_encoder is
end entity tb_tmds_encoder;

architecture sim of tb_tmds_encoder is
  signal clk   : std_logic := '0';
  signal rst   : std_logic := '1';
  signal data  : std_logic_vector(7 downto 0) := (others => '0');
  signal de    : std_logic := '0';
  signal ctrl  : std_logic_vector(1 downto 0) := "00";
  signal tmds  : std_logic_vector(9 downto 0);
  signal valid : std_logic;
  signal disp  : signed(4 downto 0);
  signal errors : natural := 0;

  type vec_t is record
    d    : std_logic_vector(7 downto 0);
    code : std_logic_vector(9 downto 0);
    cnt  : integer;
  end record;
  type vec_arr_t is array (natural range <>) of vec_t;
  constant VECS : vec_arr_t := (
    (x"00", "0100000000", -8), (x"00", "1111111111",  2),
    (x"00", "0100000000", -6), (x"FF", "0011111111",  0),
    (x"FF", "1000000000", -8), (x"55", "0100110011", -8),
    (x"AA", "1000110011", -8), (x"01", "0111111111",  0),
    (x"80", "0110000000", -6), (x"0F", "1111111010",  0),
    (x"F0", "1000000101", -4), (x"3C", "0010111110", -2));
  type tok_arr_t is array (0 to 3) of std_logic_vector(9 downto 0);
  constant TOKS : tok_arr_t :=
    ("1101010100", "0010101011", "0101010100", "1010101011");

  function decode(code : std_logic_vector(9 downto 0))
    return std_logic_vector is
    variable qm : std_logic_vector(7 downto 0);
    variable d  : std_logic_vector(7 downto 0);
  begin
    if code(9) = '1' then qm := not code(7 downto 0);
    else qm := code(7 downto 0); end if;
    d(0) := qm(0);
    for i in 1 to 7 loop
      if code(8) = '1' then d(i) := qm(i) xor qm(i - 1);
      else d(i) := not (qm(i) xor qm(i - 1)); end if;
    end loop;
    return d;
  end function;
begin
  clk <= not clk after 5 ns;

  dut : entity work.f64_tmds_encoder
    port map (clk => clk, rst => rst, data_i => data, de_i => de,
              ctrl_i => ctrl, tmds_o => tmds, valid_o => valid,
              disparity_o => disp);

  stim : process
    variable lfsr : std_logic_vector(15 downto 0) := x"ACE1";
    variable byte_v : std_logic_vector(7 downto 0);
  begin
    wait for 23 ns;
    rst <= '0';
    -- Known data vectors (de=1), one per clock.
    de <= '1';
    for i in VECS'range loop
      data <= VECS(i).d;
      wait until rising_edge(clk);
      wait for 1 ns;
      if tmds /= VECS(i).code or to_integer(disp) /= VECS(i).cnt
         or valid /= '1' then
        errors <= errors + 1;
        report "vec " & integer'image(i) & " data=" &
          integer'image(to_integer(unsigned(VECS(i).d))) &
          " got code/cnt mismatch" severity error;
      end if;
    end loop;
    -- Control tokens; disparity must reset each time.
    de <= '0';
    for c in 0 to 3 loop
      ctrl <= std_logic_vector(to_unsigned(c, 2));
      wait until rising_edge(clk);
      wait for 1 ns;
      if tmds /= TOKS(c) or disp /= 0 then
        errors <= errors + 1;
        report "ctrl token " & integer'image(c) & " mismatch"
          severity error;
      end if;
    end loop;
    -- LFSR round-trip + disparity bound.
    de <= '1';
    for i in 0 to 4095 loop
      lfsr := lfsr(14 downto 0) &
              (lfsr(15) xor lfsr(13) xor lfsr(12) xor lfsr(10));
      byte_v := lfsr(15 downto 8) xor lfsr(7 downto 0);
      data <= byte_v;
      wait until rising_edge(clk);
      wait for 1 ns;
      if decode(tmds) /= byte_v then
        errors <= errors + 1;
        report "round-trip fail at " & integer'image(i)
          severity error;
      end if;
      if abs(to_integer(disp)) > 8 then
        errors <= errors + 1;
        report "disparity bound exceeded: " &
          integer'image(to_integer(disp)) severity error;
      end if;
    end loop;
    wait for 20 ns;
    if errors = 0 then
      report "TB_TMDS_ENCODER PASS (12 known vectors, 4 control "
        & "tokens, 4096 round-trip)" severity note;
    else
      report "TB_TMDS_ENCODER FAIL errors=" &
        integer'image(errors) severity failure;
    end if;
    stop;
  end process stim;
end architecture sim;
