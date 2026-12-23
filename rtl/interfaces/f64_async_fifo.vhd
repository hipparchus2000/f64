-- f64_async_fifo: dual-clock FIFO for clock-domain crossing.
--
-- Classic Gray-pointer design (Cummings style): binary pointers
-- stay in their own domain, Gray copies cross through two-flop
-- synchronisers, full is judged in the write domain against the
-- synchronised read pointer and empty in the read domain against
-- the synchronised write pointer.  Both flags are therefore
-- pessimistic by the synchroniser latency, never optimistic.
--
-- Read side is first-word-fall-through: rd_data_o shows the head
-- word whenever rd_empty_o is low, rd_en_i pops it.  That makes
-- the memory read combinational, which on FPGA targets maps to
-- distributed RAM or a registered-read wrapper rather than a
-- plain synchronous BRAM read; acceptable for these interface
-- shims, revisit if a large FIFO needs block RAM.
--
-- rst is synchronous in each domain: hold it for at least two
-- cycles of the slower clock.  DEPTH = 2**ADDR_BITS words.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_async_fifo is
  generic (
    DATA_WIDTH : positive := 8;
    ADDR_BITS  : positive := 4   -- depth = 2**ADDR_BITS
  );
  port (
    wr_clk     : in  std_logic;
    wr_rst     : in  std_logic;
    wr_en_i    : in  std_logic;
    wr_data_i  : in  std_logic_vector(DATA_WIDTH - 1 downto 0);
    wr_full_o  : out std_logic;
    rd_clk     : in  std_logic;
    rd_rst     : in  std_logic;
    rd_en_i    : in  std_logic;
    rd_data_o  : out std_logic_vector(DATA_WIDTH - 1 downto 0);
    rd_empty_o : out std_logic
  );
end entity f64_async_fifo;

architecture rtl of f64_async_fifo is
  constant DEPTH : natural := 2 ** ADDR_BITS;
  type mem_t is array (0 to DEPTH - 1) of
    std_logic_vector(DATA_WIDTH - 1 downto 0);
  signal mem_r : mem_t := (others => (others => '0'));

  signal wr_bin_r, wr_gray_r : unsigned(ADDR_BITS downto 0) :=
    (others => '0');
  signal rd_bin_r, rd_gray_r : unsigned(ADDR_BITS downto 0) :=
    (others => '0');
  -- Synchronised copies (2 flops each).
  signal rd_gray_sync1_r, rd_gray_sync2_r :
    unsigned(ADDR_BITS downto 0) := (others => '0');
  signal wr_gray_sync1_r, wr_gray_sync2_r :
    unsigned(ADDR_BITS downto 0) := (others => '0');

  signal wr_full_r  : std_logic := '0';
  signal rd_empty_r : std_logic := '1';

  function bin2gray(b : unsigned) return unsigned is
  begin
    return b xor ('0' & b(b'high downto 1));
  end function;
begin
  wr_full_o  <= wr_full_r;
  rd_empty_o <= rd_empty_r;
  rd_data_o  <= mem_r(to_integer(rd_bin_r(ADDR_BITS - 1 downto 0)));

  wr_side : process (wr_clk)
    variable bin_next  : unsigned(ADDR_BITS downto 0);
    variable gray_next : unsigned(ADDR_BITS downto 0);
  begin
    if rising_edge(wr_clk) then
      rd_gray_sync1_r <= rd_gray_r;
      rd_gray_sync2_r <= rd_gray_sync1_r;
      if wr_rst = '1' then
        wr_bin_r  <= (others => '0');
        wr_gray_r <= (others => '0');
        wr_full_r <= '0';
      else
        bin_next := wr_bin_r;
        if wr_en_i = '1' and wr_full_r = '0' then
          mem_r(to_integer(wr_bin_r(ADDR_BITS - 1 downto 0))) <=
            wr_data_i;
          bin_next := wr_bin_r + 1;
        end if;
        gray_next := bin2gray(bin_next);
        wr_bin_r  <= bin_next;
        wr_gray_r <= gray_next;
        -- Full when next Gray pointer equals synchronised read
        -- pointer with its two MSBs inverted.
        if gray_next = (not rd_gray_sync2_r(ADDR_BITS downto
                                            ADDR_BITS - 1)) &
                       rd_gray_sync2_r(ADDR_BITS - 2 downto 0) then
          wr_full_r <= '1';
        else
          wr_full_r <= '0';
        end if;
      end if;
    end if;
  end process wr_side;

  rd_side : process (rd_clk)
    variable bin_next  : unsigned(ADDR_BITS downto 0);
    variable gray_next : unsigned(ADDR_BITS downto 0);
  begin
    if rising_edge(rd_clk) then
      wr_gray_sync1_r <= wr_gray_r;
      wr_gray_sync2_r <= wr_gray_sync1_r;
      if rd_rst = '1' then
        rd_bin_r   <= (others => '0');
        rd_gray_r  <= (others => '0');
        rd_empty_r <= '1';
      else
        bin_next := rd_bin_r;
        if rd_en_i = '1' and rd_empty_r = '0' then
          bin_next := rd_bin_r + 1;
        end if;
        gray_next := bin2gray(bin_next);
        rd_bin_r  <= bin_next;
        rd_gray_r <= gray_next;
        if gray_next = wr_gray_sync2_r then
          rd_empty_r <= '1';
        else
          rd_empty_r <= '0';
        end if;
      end if;
    end if;
  end process rd_side;
end architecture rtl;
