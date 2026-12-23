-- f64_rmii_shim: byte-stream <-> RMII (100BASE-TX) shim.
--
-- System side (sys_clk): whole Ethernet frames as byte streams,
-- valid/ready with a last flag on the final byte.  Frames are
-- given/taken WITHOUT preamble/SFD; FCS is neither generated
-- nor checked (the MAC above owns it, as in the SoC slice).
-- RMII side (ref_clk, nominally 50 MHz from the PHY): 2-bit
-- dibits, LSB first, tx_en_o / crs_dv_i framing.
--
-- TX is store-and-forward: bytes land in an async FIFO and the
-- frame length follows in a second small FIFO; transmission
-- (7 x 0x55 preamble + 0xD5 SFD + frame + interframe gap)
-- starts only once the whole frame is buffered, so a stalling
-- producer can never underrun mid-frame on the wire.  The price
-- is a maximum frame size of 2**FIFO_ADDR_BITS bytes: a longer
-- frame is truncated to that length, the rest discarded, and
-- tx_overflow_o sticks high (sys_clk domain) until reset.
--
-- RX hunts for the SFD in the dibit stream (preamble dibits are
-- all "01", SFD ends "11"), so CRS_DV asserting part-way through
-- the preamble is fine; preamble/SFD are stripped.  One byte is
-- held back so rx_last_o can mark the true final byte when
-- CRS_DV drops.  rx_err_o on the last byte means RX_ER was seen
-- or CRS_DV dropped mid-byte.  If the RX FIFO fills, bytes are
-- dropped and rx_overflow_o sticks high (ref_clk domain).
--
-- Assumptions/limits: 100 Mb/s only (CRS_DV held for the whole
-- frame; the 10 Mb/s CRS_DV toggling behaviour is not handled),
-- no MDIO/management, no autonegotiation, no FCS.  TXD/TX_EN are
-- registered on ref_clk rising edges; whether the board PHY
-- needs a phase-shifted clock or falling-edge launch is a board
-- timing decision, not made here.  rst is synchronous in both
-- domains; hold it for two cycles of the slower clock.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_rmii_shim is
  generic (
    FIFO_ADDR_BITS : positive := 11;  -- 2048-byte frame FIFOs
    IFG_DIBITS     : natural  := 48   -- 96 bit-times
  );
  port (
    sys_clk       : in  std_logic;
    ref_clk       : in  std_logic;
    rst           : in  std_logic;
    -- TX byte stream (sys_clk)
    tx_data_i     : in  std_logic_vector(7 downto 0);
    tx_valid_i    : in  std_logic;
    tx_ready_o    : out std_logic;
    tx_last_i     : in  std_logic;
    tx_overflow_o : out std_logic;   -- sticky, sys_clk domain
    -- RX byte stream (sys_clk)
    rx_data_o     : out std_logic_vector(7 downto 0);
    rx_valid_o    : out std_logic;
    rx_ready_i    : in  std_logic;
    rx_last_o     : out std_logic;
    rx_err_o      : out std_logic;
    rx_overflow_o : out std_logic;   -- sticky, ref_clk domain
    -- RMII pins (ref_clk)
    rmii_txd_o    : out std_logic_vector(1 downto 0);
    rmii_tx_en_o  : out std_logic;
    rmii_rxd_i    : in  std_logic_vector(1 downto 0);
    rmii_crs_dv_i : in  std_logic;
    rmii_rx_er_i  : in  std_logic
  );
end entity f64_rmii_shim;

architecture rtl of f64_rmii_shim is
  constant DEPTH : natural := 2 ** FIFO_ADDR_BITS;

  -- TX data FIFO: sys -> ref, plain bytes.
  signal txd_wr_en, txd_full, txd_rd_en, txd_empty : std_logic;
  signal txd_rd_data : std_logic_vector(7 downto 0);
  -- TX length FIFO: sys -> ref, frame byte counts.
  signal len_wr_en, len_full, len_rd_en, len_empty : std_logic;
  signal len_wr_data, len_rd_data :
    std_logic_vector(FIFO_ADDR_BITS downto 0);
  -- RX FIFO: ref -> sys, err & last & byte.
  signal rx_wr_en_r, rx_full, rx_rd_en, rx_empty : std_logic;
  signal rx_wr_data_r, rx_rd_data : std_logic_vector(9 downto 0);

  -- TX producer state (sys_clk)
  signal tx_count_r    : unsigned(FIFO_ADDR_BITS downto 0) :=
    (others => '0');
  signal tx_dropping_r : std_logic := '0';
  signal tx_overflow_r : std_logic := '0';
  signal tx_ready      : std_logic;
  signal tx_accept     : std_logic;

  -- TX transmitter state (ref_clk)
  type tx_state_t is (TX_IDLE, TX_PREAMBLE, TX_DATA, TX_IFG);
  signal tx_state_r : tx_state_t := TX_IDLE;
  signal tx_byte_r  : std_logic_vector(7 downto 0) :=
    (others => '0');
  signal tx_dibit_r : natural range 0 to 3 := 0;
  signal tx_pre_r   : natural range 0 to 7 := 0;  -- preamble+SFD
  signal tx_left_r  : unsigned(FIFO_ADDR_BITS downto 0) :=
    (others => '0');
  signal tx_ifg_r   : natural := 0;
  signal rmii_txd_r   : std_logic_vector(1 downto 0) := "00";
  signal rmii_tx_en_r : std_logic := '0';

  -- RX state (ref_clk)
  type rx_state_t is (RX_HUNT, RX_DATA);
  signal rx_state_r   : rx_state_t := RX_HUNT;
  signal rx_ones_r    : natural range 0 to 7 := 0;
  signal rx_dibit_r   : natural range 0 to 3 := 0;
  signal rx_shift_r   : std_logic_vector(7 downto 0) :=
    (others => '0');
  signal rx_hold_r    : std_logic_vector(7 downto 0) :=
    (others => '0');
  signal rx_hold_valid_r : std_logic := '0';
  signal rx_frame_err_r  : std_logic := '0';
  signal rx_overflow_r   : std_logic := '0';
begin
  ----------------------------------------------------------------
  -- FIFOs
  ----------------------------------------------------------------
  tx_data_fifo : entity work.f64_async_fifo
    generic map (DATA_WIDTH => 8, ADDR_BITS => FIFO_ADDR_BITS)
    port map (wr_clk => sys_clk, wr_rst => rst,
              wr_en_i => txd_wr_en, wr_data_i => tx_data_i,
              wr_full_o => txd_full,
              rd_clk => ref_clk, rd_rst => rst,
              rd_en_i => txd_rd_en, rd_data_o => txd_rd_data,
              rd_empty_o => txd_empty);

  tx_len_fifo : entity work.f64_async_fifo
    generic map (DATA_WIDTH => FIFO_ADDR_BITS + 1, ADDR_BITS => 4)
    port map (wr_clk => sys_clk, wr_rst => rst,
              wr_en_i => len_wr_en, wr_data_i => len_wr_data,
              wr_full_o => len_full,
              rd_clk => ref_clk, rd_rst => rst,
              rd_en_i => len_rd_en, rd_data_o => len_rd_data,
              rd_empty_o => len_empty);

  rx_fifo : entity work.f64_async_fifo
    generic map (DATA_WIDTH => 10, ADDR_BITS => FIFO_ADDR_BITS)
    port map (wr_clk => ref_clk, wr_rst => rst,
              wr_en_i => rx_wr_en_r, wr_data_i => rx_wr_data_r,
              wr_full_o => rx_full,
              rd_clk => sys_clk, rd_rst => rst,
              rd_en_i => rx_rd_en, rd_data_o => rx_rd_data,
              rd_empty_o => rx_empty);

  ----------------------------------------------------------------
  -- TX producer (sys_clk)
  ----------------------------------------------------------------
  -- Ready unless the data FIFO is full (dropping discards, so
  -- always ready), and never accept a last byte we cannot queue
  -- a length for.
  tx_ready <= '0' when (txd_full = '1' and tx_dropping_r = '0')
                    or (len_full = '1' and tx_dropping_r = '0' and
                        (tx_last_i = '1'
                         or tx_count_r = DEPTH - 1))
              else '1';
  tx_ready_o    <= tx_ready;
  tx_accept     <= tx_valid_i and tx_ready;
  txd_wr_en     <= tx_accept and not tx_dropping_r;
  tx_overflow_o <= tx_overflow_r;

  -- Length is queued on the last accepted byte, or immediately
  -- when the frame hits the FIFO depth (truncation flush).
  len_wr_en <= '1' when tx_accept = '1' and tx_dropping_r = '0'
                    and (tx_last_i = '1'
                         or tx_count_r = DEPTH - 1)
               else '0';
  len_wr_data <= std_logic_vector(tx_count_r + 1);

  tx_producer : process (sys_clk)
  begin
    if rising_edge(sys_clk) then
      if rst = '1' then
        tx_count_r    <= (others => '0');
        tx_dropping_r <= '0';
        tx_overflow_r <= '0';
      elsif tx_accept = '1' then
        if tx_dropping_r = '1' then
          if tx_last_i = '1' then
            tx_dropping_r <= '0';
          end if;
        elsif tx_last_i = '1' then
          tx_count_r <= (others => '0');
        elsif tx_count_r = DEPTH - 1 then
          -- Frame longer than the FIFO: flush what we have as a
          -- truncated frame, discard the remainder.
          tx_count_r    <= (others => '0');
          tx_dropping_r <= '1';
          tx_overflow_r <= '1';
        else
          tx_count_r <= tx_count_r + 1;
        end if;
      end if;
    end if;
  end process tx_producer;

  ----------------------------------------------------------------
  -- TX transmitter (ref_clk)
  ----------------------------------------------------------------
  rmii_txd_o   <= rmii_txd_r;
  rmii_tx_en_o <= rmii_tx_en_r;
  len_rd_en <= '1' when tx_state_r = TX_IDLE and len_empty = '0'
               else '0';
  txd_rd_en <= '1' when tx_state_r = TX_DATA and tx_dibit_r = 2
               else '0';

  tx_fsm : process (ref_clk)
    variable cur_byte : std_logic_vector(7 downto 0);
  begin
    if rising_edge(ref_clk) then
      if rst = '1' then
        tx_state_r   <= TX_IDLE;
        rmii_tx_en_r <= '0';
        rmii_txd_r   <= "00";
        tx_dibit_r   <= 0;
      else
        case tx_state_r is
          when TX_IDLE =>
            rmii_tx_en_r <= '0';
            rmii_txd_r   <= "00";
            if len_empty = '0' then
              tx_left_r    <= unsigned(len_rd_data);
              tx_pre_r     <= 0;
              tx_dibit_r   <= 0;
              tx_state_r   <= TX_PREAMBLE;
              rmii_tx_en_r <= '1';
              rmii_txd_r   <= "01";  -- first preamble dibit
            end if;

          when TX_PREAMBLE =>
            if tx_pre_r < 7 then cur_byte := x"55";
            else cur_byte := x"D5"; end if;
            if tx_dibit_r = 3 then
              tx_dibit_r <= 0;
              if tx_pre_r = 7 then
                tx_state_r <= TX_DATA;
                -- First data byte is the FIFO head (FWFT); its
                -- first dibit goes out next cycle.
                rmii_txd_r <= txd_rd_data(1 downto 0);
                tx_dibit_r <= 0;
                tx_byte_r  <= txd_rd_data;
              else
                tx_pre_r   <= tx_pre_r + 1;
                rmii_txd_r <= "01";  -- 0x55/0xD5 low dibit
              end if;
            else
              tx_dibit_r <= tx_dibit_r + 1;
              rmii_txd_r <= cur_byte(tx_dibit_r * 2 + 3 downto
                                     tx_dibit_r * 2 + 2);
            end if;

          when TX_DATA =>
            -- tx_dibit_r is the dibit currently on the pins.
            -- txd_rd_en pops the FIFO during the dibit-2 cycle
            -- (tx_byte_r already holds the current byte), so the
            -- next byte is the head at the finishing edge.
            if tx_dibit_r < 3 then
              rmii_txd_r <= tx_byte_r(tx_dibit_r * 2 + 3 downto
                                      tx_dibit_r * 2 + 2);
              tx_dibit_r <= tx_dibit_r + 1;
            elsif tx_left_r = 1 then
              tx_state_r   <= TX_IFG;
              tx_ifg_r     <= 0;
              rmii_tx_en_r <= '0';
              rmii_txd_r   <= "00";
            else
              tx_left_r  <= tx_left_r - 1;
              tx_byte_r  <= txd_rd_data;
              rmii_txd_r <= txd_rd_data(1 downto 0);
              tx_dibit_r <= 0;
            end if;

          when TX_IFG =>
            rmii_tx_en_r <= '0';
            rmii_txd_r   <= "00";
            if tx_ifg_r >= IFG_DIBITS then
              tx_state_r <= TX_IDLE;
            else
              tx_ifg_r <= tx_ifg_r + 1;
            end if;
        end case;
      end if;
    end if;
  end process tx_fsm;

  ----------------------------------------------------------------
  -- RX (ref_clk) -> byte stream (sys_clk)
  ----------------------------------------------------------------
  rx_data_o     <= rx_rd_data(7 downto 0);
  rx_last_o     <= rx_rd_data(8);
  rx_err_o      <= rx_rd_data(9);
  rx_valid_o    <= not rx_empty;
  rx_rd_en      <= rx_ready_i and not rx_empty;
  rx_overflow_o <= rx_overflow_r;

  rx_fsm : process (ref_clk)
    variable byte_v : std_logic_vector(7 downto 0);
  begin
    if rising_edge(ref_clk) then
      rx_wr_en_r <= '0';
      if rst = '1' then
        rx_state_r      <= RX_HUNT;
        rx_ones_r       <= 0;
        rx_dibit_r      <= 0;
        rx_hold_valid_r <= '0';
        rx_frame_err_r  <= '0';
        rx_overflow_r   <= '0';
      elsif rmii_crs_dv_i = '0' then
        if rx_state_r = RX_DATA then
          -- End of frame: flush the held byte as last.
          rx_wr_en_r <= '1';
          if rx_hold_valid_r = '1' then
            if rx_dibit_r /= 0 then
              rx_wr_data_r <= '1' & '1' & rx_hold_r;
            else
              rx_wr_data_r <= rx_frame_err_r & '1' & rx_hold_r;
            end if;
          else
            rx_wr_data_r <= '1' & '1' & x"00";  -- empty frame
          end if;
          if rx_full = '1' then
            rx_overflow_r <= '1';
          end if;
        end if;
        rx_state_r      <= RX_HUNT;
        rx_ones_r       <= 0;
        rx_dibit_r      <= 0;
        rx_hold_valid_r <= '0';
        rx_frame_err_r  <= '0';
      elsif rx_state_r = RX_HUNT then
        if rmii_rxd_i = "01" then
          if rx_ones_r < 7 then
            rx_ones_r <= rx_ones_r + 1;
          end if;
        elsif rmii_rxd_i = "11" and rx_ones_r >= 3 then
          rx_state_r      <= RX_DATA;  -- SFD seen
          rx_dibit_r      <= 0;
          rx_hold_valid_r <= '0';
          rx_frame_err_r  <= rmii_rx_er_i;
        else
          rx_ones_r <= 0;
        end if;
      else  -- RX_DATA
        if rmii_rx_er_i = '1' then
          rx_frame_err_r <= '1';
        end if;
        byte_v := rx_shift_r;
        byte_v(rx_dibit_r * 2 + 1 downto rx_dibit_r * 2) :=
          rmii_rxd_i;
        rx_shift_r <= byte_v;
        if rx_dibit_r = 3 then
          rx_dibit_r <= 0;
          if rx_hold_valid_r = '1' then
            rx_wr_en_r   <= '1';
            rx_wr_data_r <= '0' & '0' & rx_hold_r;
            if rx_full = '1' then
              rx_overflow_r <= '1';
            end if;
          end if;
          rx_hold_r       <= byte_v;
          rx_hold_valid_r <= '1';
        else
          rx_dibit_r <= rx_dibit_r + 1;
        end if;
      end if;
    end if;
  end process rx_fsm;
end architecture rtl;
