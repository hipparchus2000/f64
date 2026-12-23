-- tang_uart: 8N1 UART for the Tang Mega board top.
--
-- Why this exists: in simulation the UART queue lives in
-- rtl/tb_f64.vhd (DECISIONS #10/#17); f64_soc only receives the
-- RX-ready level as PLIC source 1.  On a board something has to
-- own the serial pins and reproduce the MMIO semantics the core
-- decodes at 0x10000000 (data) / 0x10000008 (status bit0 RX-ready,
-- bit1 TX-ready):
--
--   * store to data  -> wr_en pulse, low byte queued for TX
--   * load from data -> rd_data is the RX FIFO head; rd_en pulse
--                       (the committed load cycle) pops it
--   * status         -> rx_ready / tx_ready levels
--
-- The core's MMIO bus has no wait-state/backpressure handshake
-- (one committed cycle, see rtl/f64_soc.vhd header), so a byte
-- stored while the TX FIFO is full is dropped, and tx_ready
-- deasserts while full so polling software (the boot ROM and the
-- BSP programs poll status bit1) does not lose bytes.  This is a
-- deliberate, documented divergence from the golden model/TB,
-- where TX-ready is always 1 and the queue is unbounded: on
-- hardware TX takes real time.  FIFO depth is the mitigation.
--
-- Baud rate is set by CLKS_PER_BIT = clk_freq / baud, computed by
-- the instantiating top from its generics.  If the board
-- oscillator frequency generic is wrong, the baud rate is wrong
-- by the same ratio -- verify the oscillator first (README.md).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Small shift-register byte FIFO.  Depth is tiny (16), so the
-- shift-on-pop muxes are cheap and the head is always data(0),
-- which keeps the MMIO read combinational like the TB queue.
entity tang_fifo8 is
  generic (
    DEPTH : natural := 16
  );
  port (
    clk   : in  std_logic;
    rst   : in  std_logic;                     -- synchronous, high
    push  : in  std_logic;
    din   : in  std_logic_vector(7 downto 0);
    pop   : in  std_logic;
    head  : out std_logic_vector(7 downto 0);  -- 0 when empty
    empty : out std_logic;
    full  : out std_logic
  );
end entity tang_fifo8;

architecture rtl of tang_fifo8 is
  type mem_t is array (0 to DEPTH - 1) of std_logic_vector(7 downto 0);
  signal mem_r   : mem_t := (others => (others => '0'));
  signal count_r : natural range 0 to DEPTH := 0;
begin
  head  <= mem_r(0) when count_r > 0 else (others => '0');
  empty <= '1' when count_r = 0 else '0';
  full  <= '1' when count_r = DEPTH else '0';

  process (clk)
    variable do_push : boolean;
    variable do_pop  : boolean;
  begin
    if rising_edge(clk) then
      if rst = '1' then
        count_r <= 0;
      else
        do_pop  := (pop = '1') and (count_r > 0);
        -- A push into a full FIFO is accepted only if a pop in
        -- the same cycle frees the slot.
        do_push := (push = '1') and ((count_r < DEPTH) or do_pop);
        if do_pop then
          for i in 0 to DEPTH - 2 loop
            mem_r(i) <= mem_r(i + 1);
          end loop;
        end if;
        if do_push and do_pop then
          mem_r(count_r - 1) <= din;   -- count unchanged
        elsif do_push then
          mem_r(count_r) <= din;
          count_r <= count_r + 1;
        elsif do_pop then
          count_r <= count_r - 1;
        end if;
      end if;
    end if;
  end process;
end architecture rtl;

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tang_uart is
  generic (
    CLKS_PER_BIT : natural := 434;   -- e.g. 50 MHz / 115200
    FIFO_DEPTH   : natural := 16
  );
  port (
    clk      : in  std_logic;
    rst      : in  std_logic;        -- synchronous, active high
    -- MMIO side (see header)
    wr_en    : in  std_logic;
    wr_data  : in  std_logic_vector(7 downto 0);
    tx_ready : out std_logic;        -- TX FIFO not full
    rd_en    : in  std_logic;
    rd_data  : out std_logic_vector(7 downto 0);
    rx_ready : out std_logic;        -- RX FIFO not empty
    -- serial pins (TTL levels; board routing/voltage unverified)
    uart_tx  : out std_logic;
    uart_rx  : in  std_logic
  );
end entity tang_uart;

architecture rtl of tang_uart is
  -- TX FIFO + shifter
  signal tx_head  : std_logic_vector(7 downto 0);
  signal tx_empty : std_logic;
  signal tx_full  : std_logic;
  signal tx_pop   : std_logic := '0';
  type tx_state_t is (TX_IDLE, TX_START, TX_DATA, TX_STOP);
  signal tx_state_r : tx_state_t := TX_IDLE;
  signal tx_shift_r : std_logic_vector(7 downto 0) := (others => '0');
  signal tx_bit_r   : natural range 0 to 7 := 0;
  signal tx_cnt_r   : natural range 0 to CLKS_PER_BIT := 0;
  signal uart_tx_r  : std_logic := '1';

  -- RX synchroniser + sampler + FIFO
  signal rx_sync_r  : std_logic_vector(1 downto 0) := (others => '1');
  type rx_state_t is (RX_IDLE, RX_START, RX_DATA, RX_STOP);
  signal rx_state_r : rx_state_t := RX_IDLE;
  signal rx_shift_r : std_logic_vector(7 downto 0) := (others => '0');
  signal rx_bit_r   : natural range 0 to 7 := 0;
  signal rx_cnt_r   : natural range 0 to CLKS_PER_BIT := 0;
  signal rx_push    : std_logic := '0';
  signal rx_byte    : std_logic_vector(7 downto 0) := (others => '0');
  signal rx_empty   : std_logic;
  signal rx_full    : std_logic;
begin
  uart_tx  <= uart_tx_r;
  tx_ready <= not tx_full;
  rx_ready <= not rx_empty;

  tx_fifo : entity work.tang_fifo8
    generic map (DEPTH => FIFO_DEPTH)
    port map (clk => clk, rst => rst, push => wr_en, din => wr_data,
              pop => tx_pop, head => tx_head,
              empty => tx_empty, full => tx_full);

  rx_fifo : entity work.tang_fifo8
    generic map (DEPTH => FIFO_DEPTH)
    port map (clk => clk, rst => rst, push => rx_push, din => rx_byte,
              pop => rd_en, head => rd_data,
              empty => rx_empty, full => rx_full);
  -- Note: an RX byte arriving while the RX FIFO is full is
  -- dropped by tang_fifo8 (no overrun flag yet -- TODO if the
  -- BSP ever needs one; the MMIO map has no bit allocated).

  tx_engine : process (clk)
  begin
    if rising_edge(clk) then
      tx_pop <= '0';
      if rst = '1' then
        tx_state_r <= TX_IDLE;
        uart_tx_r  <= '1';
        tx_cnt_r   <= 0;
      else
        case tx_state_r is
          when TX_IDLE =>
            uart_tx_r <= '1';
            if tx_empty = '0' then
              tx_shift_r <= tx_head;
              tx_pop     <= '1';
              tx_cnt_r   <= 0;
              tx_state_r <= TX_START;
            end if;
          when TX_START =>
            uart_tx_r <= '0';
            if tx_cnt_r = CLKS_PER_BIT - 1 then
              tx_cnt_r   <= 0;
              tx_bit_r   <= 0;
              tx_state_r <= TX_DATA;
            else
              tx_cnt_r <= tx_cnt_r + 1;
            end if;
          when TX_DATA =>
            uart_tx_r <= tx_shift_r(tx_bit_r);
            if tx_cnt_r = CLKS_PER_BIT - 1 then
              tx_cnt_r <= 0;
              if tx_bit_r = 7 then
                tx_state_r <= TX_STOP;
              else
                tx_bit_r <= tx_bit_r + 1;
              end if;
            else
              tx_cnt_r <= tx_cnt_r + 1;
            end if;
          when TX_STOP =>
            uart_tx_r <= '1';
            if tx_cnt_r = CLKS_PER_BIT - 1 then
              tx_cnt_r   <= 0;
              tx_state_r <= TX_IDLE;
            else
              tx_cnt_r <= tx_cnt_r + 1;
            end if;
        end case;
      end if;
    end if;
  end process;

  rx_engine : process (clk)
  begin
    if rising_edge(clk) then
      rx_sync_r <= rx_sync_r(0) & uart_rx;
      rx_push   <= '0';
      if rst = '1' then
        rx_state_r <= RX_IDLE;
        rx_cnt_r   <= 0;
      else
        case rx_state_r is
          when RX_IDLE =>
            if rx_sync_r(1) = '0' then       -- start-bit edge
              rx_cnt_r   <= 0;
              rx_state_r <= RX_START;
            end if;
          when RX_START =>
            -- Sample at mid-start-bit; reject glitches.
            if rx_cnt_r = CLKS_PER_BIT / 2 - 1 then
              rx_cnt_r <= 0;
              if rx_sync_r(1) = '0' then
                rx_bit_r   <= 0;
                rx_state_r <= RX_DATA;
              else
                rx_state_r <= RX_IDLE;
              end if;
            else
              rx_cnt_r <= rx_cnt_r + 1;
            end if;
          when RX_DATA =>
            if rx_cnt_r = CLKS_PER_BIT - 1 then
              rx_cnt_r <= 0;
              rx_shift_r(rx_bit_r) <= rx_sync_r(1);
              if rx_bit_r = 7 then
                rx_state_r <= RX_STOP;
              else
                rx_bit_r <= rx_bit_r + 1;
              end if;
            else
              rx_cnt_r <= rx_cnt_r + 1;
            end if;
          when RX_STOP =>
            if rx_cnt_r = CLKS_PER_BIT - 1 then
              rx_cnt_r   <= 0;
              rx_state_r <= RX_IDLE;
              if rx_sync_r(1) = '1' then     -- valid stop bit
                rx_byte <= rx_shift_r;
                rx_push <= '1';
              end if;
              -- Framing errors are dropped silently (no MMIO
              -- bit allocated; see FIFO note above).
            else
              rx_cnt_r <= rx_cnt_r + 1;
            end if;
        end case;
      end if;
    end if;
  end process;
end architecture rtl;
