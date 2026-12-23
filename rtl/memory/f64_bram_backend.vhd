-- f64_bram_backend: synchronous-read on-chip RAM backend for
-- f64_mem_arbiter.  This is the pre-DDR board memory: a beat is
-- accepted in the first be_req_valid cycle, writes land at that
-- edge with byte enables from be_req_size (contiguous bytes from
-- the address lane), and be_ready pulses the next cycle with
-- registered read data -- exactly the latency a Gowin BSRAM
-- gives, unlike the combinational simulation RAM.  stall_i
-- models DDR refresh / controller backpressure: acceptance is
-- delayed while asserted, the beat is held by the arbiter.
-- Out-of-range reads return zero and writes are dropped, but
-- the beat still completes (the core faults such addresses
-- architecturally before they reach memory; DMA is bounded by
-- software/BSP checks).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_bram_backend is
  generic (
    RAM_BYTES : natural := 65_536   -- multiple of 8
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
    -- Coherence snoop-flush landing: 32-byte dirty line written
    -- in one cycle, priority over beat acceptance (beat held).
    flush_valid_i  : in  std_logic := '0';
    flush_addr_i   : in  std_logic_vector(63 downto 0)
                       := (others => '0');
    flush_data_i   : in  std_logic_vector(255 downto 0)
                       := (others => '0')
  );
end entity f64_bram_backend;

architecture rtl of f64_bram_backend is
  constant WORDS : natural := RAM_BYTES / 8;
  type ram_t is array (0 to WORDS - 1)
    of std_logic_vector(63 downto 0);
  signal ram_r     : ram_t := (others => (others => '0'));
  signal ready_r   : std_logic := '0';
  signal rdata_r   : std_logic_vector(63 downto 0) := (others => '0');
  signal pending_r : std_logic := '0';
begin
  assert RAM_BYTES mod 8 = 0 and RAM_BYTES >= 8
    report "f64_bram_backend: RAM_BYTES must be a multiple of 8"
    severity failure;

  be_ready_o <= ready_r;
  be_rdata_o <= rdata_r;

  main : process (clk)
    variable word_idx : natural;
    variable lane     : natural range 0 to 7;
    variable sz       : natural range 0 to 15;
    variable word_v   : std_logic_vector(63 downto 0);
  begin
    if rising_edge(clk) then
      ready_r <= '0';
      if rst = '1' then
        pending_r <= '0';
        rdata_r <= (others => '0');
      elsif flush_valid_i = '1' then
        if unsigned(flush_addr_i) + 32 <= RAM_BYTES then
          for w in 0 to 3 loop
            ram_r(to_integer(unsigned(flush_addr_i(63 downto 3)))
                  + w)
              <= flush_data_i(w * 64 + 63 downto w * 64);
          end loop;
        end if;
      elsif pending_r = '1' then
        -- Ready was asserted last cycle; wait for valid to drop
        -- (arbiter guarantees a bubble) before accepting again.
        if be_req_valid_i = '0' then
          pending_r <= '0';
        end if;
      elsif be_req_valid_i = '1' and stall_i = '0' then
        pending_r <= '1';
        ready_r <= '1';
        if unsigned(be_req_addr_i) < RAM_BYTES then
          word_idx := to_integer(unsigned(be_req_addr_i(63 downto 3)));
          lane := to_integer(unsigned(be_req_addr_i(2 downto 0)));
          sz := to_integer(unsigned(be_req_size_i));
          word_v := ram_r(word_idx);
          if be_req_write_i = '1' then
            for i in 0 to 7 loop
              if i < sz and lane + i < 8 then
                word_v((lane + i) * 8 + 7 downto (lane + i) * 8)
                  := be_req_wdata_i(i * 8 + 7 downto i * 8);
              end if;
            end loop;
            ram_r(word_idx) <= word_v;
            rdata_r <= word_v;
          else
            -- Return the addressed bytes in the low lanes, as
            -- the legacy combinational RAM mux does.
            rdata_r <= std_logic_vector(
              shift_right(unsigned(word_v), lane * 8));
          end if;
        else
          rdata_r <= (others => '0');
        end if;
      end if;
    end if;
  end process;
end architecture rtl;
