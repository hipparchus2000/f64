-- f64_bram_backend: synchronous-read on-chip RAM backend for
-- f64_mem_arbiter.  Fit4 restructure (24 Dec 2026): eight byte-lane
-- RAMs, each with one synchronous read/write port and a byte enable
-- derived from address lane + beat size.  This is the shape Gowin
-- BSRAM implements directly; the previous 64-bit word array needed a
-- read-modify-write mux per byte and, with the 32-byte coherence
-- flush enabled, four write addresses into one array.
--
-- Protocol is unchanged: a beat is accepted in the first
-- be_req_valid cycle (unless stall_i), writes land at that edge,
-- and be_ready pulses the next cycle with registered read data.
-- Write beats return the post-write word (write-first lane RAMs),
-- out-of-range reads return zero and writes are dropped, but the
-- beat still completes.  INCLUDE_FLUSH=false removes the coherence
-- flush write port entirely for single-core fit builds; quad builds
-- keep the default true.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_bram_backend is
  generic (
    RAM_BYTES     : natural := 65_536;  -- multiple of 8
    INCLUDE_FLUSH : boolean := true
  );
  port (
    clk : in std_logic;
    rst : in std_logic;
    stall_i        : in  std_logic := '0';
    be_req_valid_i : in  std_logic;
    be_req_write_i : in  std_logic;
    be_req_addr_i  : in  std_logic_vector(63 downto 0);
    be_req_wdata_i : in  std_logic_vector(63 downto 0);
    be_req_size_i  : in  std_logic_vector(3 downto 0);
    be_ready_o     : out std_logic;
    be_rdata_o     : out std_logic_vector(63 downto 0);
    flush_valid_i  : in  std_logic := '0';
    flush_addr_i   : in  std_logic_vector(63 downto 0)
                       := (others => '0');
    flush_data_i   : in  std_logic_vector(255 downto 0)
                       := (others => '0')
  );
end entity f64_bram_backend;

architecture rtl of f64_bram_backend is
  constant WORDS : natural := RAM_BYTES / 8;

  function clog2(n : natural) return natural is
    variable r : natural := 0;
    variable v : natural := 1;
  begin
    while v < n loop
      v := v * 2;
      r := r + 1;
    end loop;
    return r;
  end function;

  constant AW : natural := clog2(WORDS);

  signal ready_r   : std_logic := '0';
  signal pending_r : std_logic := '0';
  signal lane_r    : unsigned(2 downto 0) := (others => '0');
  signal inrange_r : std_logic := '0';

  signal accept    : std_logic;
  signal flushing  : std_logic;
  signal in_range  : std_logic;
  signal word_idx  : unsigned(AW - 1 downto 0);
  signal flush_idx : unsigned(AW - 1 downto 0);
  signal lane_word : std_logic_vector(63 downto 0);
begin
  assert RAM_BYTES mod 8 = 0 and RAM_BYTES >= 8
    report "f64_bram_backend: RAM_BYTES must be a multiple of 8"
    severity failure;
  assert WORDS = 2 ** AW
    report "f64_bram_backend: RAM_BYTES/8 must be a power of two"
    severity failure;

  flushing <= '1' when INCLUDE_FLUSH and flush_valid_i = '1'
              else '0';
  accept <= '1' when pending_r = '0' and flushing = '0'
            and be_req_valid_i = '1' and stall_i = '0'
            and rst = '0' else '0';
  in_range <= '1' when unsigned(be_req_addr_i) < RAM_BYTES
              else '0';
  word_idx <= unsigned(be_req_addr_i(AW + 2 downto 3));
  flush_idx <= unsigned(flush_addr_i(AW + 2 downto 3));

  be_ready_o <= ready_r;
  be_rdata_o <= (others => '0') when inrange_r = '0' else
                std_logic_vector(shift_right(unsigned(lane_word),
                                             to_integer(lane_r) * 8));

  control : process (clk)
  begin
    if rising_edge(clk) then
      ready_r <= '0';
      if rst = '1' then
        pending_r <= '0';
        inrange_r <= '0';
        lane_r <= (others => '0');
      elsif flushing = '1' then
        null;
      elsif pending_r = '1' then
        if be_req_valid_i = '0' then
          pending_r <= '0';
        end if;
      elsif accept = '1' then
        pending_r <= '1';
        ready_r <= '1';
        inrange_r <= in_range;
        lane_r <= unsigned(be_req_addr_i(2 downto 0));
      end if;
    end if;
  end process;

  gen_lanes : for lane in 0 to 7 generate
    type lane_ram_t is array (0 to WORDS - 1)
      of std_logic_vector(7 downto 0);
    signal ram_r : lane_ram_t := (others => (others => '0'));
    signal q_r   : std_logic_vector(7 downto 0) := (others => '0');
    signal wr_en : std_logic;
    signal wr_byte : std_logic_vector(7 downto 0);
    signal src_lane : integer range -7 to 7;
  begin
    src_lane <= lane - to_integer(unsigned(be_req_addr_i(2 downto 0)));
    wr_byte <= be_req_wdata_i(7 downto 0)   when src_lane = 0 else
               be_req_wdata_i(15 downto 8)  when src_lane = 1 else
               be_req_wdata_i(23 downto 16) when src_lane = 2 else
               be_req_wdata_i(31 downto 24) when src_lane = 3 else
               be_req_wdata_i(39 downto 32) when src_lane = 4 else
               be_req_wdata_i(47 downto 40) when src_lane = 5 else
               be_req_wdata_i(55 downto 48) when src_lane = 6 else
               be_req_wdata_i(63 downto 56);

    wr_en <= '1' when accept = '1' and be_req_write_i = '1'
             and in_range = '1' and src_lane >= 0
             and src_lane < to_integer(unsigned(be_req_size_i))
             else '0';

    -- Fit8: flush/no-flush as separate generates.  With the
    -- 4-address flush write in the same process, GHDL --synth
    -- did not infer RAM for the lane arrays even when
    -- INCLUDE_FLUSH=false (64 KiB became 524k flop bits and
    -- 75% of the whole top's assign_bits); the no-flush
    -- canonical template infers 8 RAMs.  Semantics identical.
    gen_flush : if INCLUDE_FLUSH generate
      lane_proc : process (clk)
      begin
        if rising_edge(clk) then
          if flushing = '1' then
            if unsigned(flush_addr_i) + 32 <= RAM_BYTES then
              for w in 0 to 3 loop
                ram_r(to_integer(flush_idx) + w) <=
                  flush_data_i(w * 64 + lane * 8 + 7
                               downto w * 64 + lane * 8);
              end loop;
            end if;
          elsif accept = '1' then
            if wr_en = '1' then
              ram_r(to_integer(word_idx)) <= wr_byte;
              q_r <= wr_byte;
            else
              q_r <= ram_r(to_integer(word_idx));
            end if;
          end if;
        end if;
      end process;
    end generate;
    gen_noflush : if not INCLUDE_FLUSH generate
      lane_proc : process (clk)
      begin
        if rising_edge(clk) then
          if accept = '1' then
            if wr_en = '1' then
              ram_r(to_integer(word_idx)) <= wr_byte;
              q_r <= wr_byte;
            else
              q_r <= ram_r(to_integer(word_idx));
            end if;
          end if;
        end if;
      end process;
    end generate;

    lane_word(lane * 8 + 7 downto lane * 8) <= q_r;
  end generate;
end architecture rtl;
