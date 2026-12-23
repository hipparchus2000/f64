-- f64_eth_mac: standalone Ethernet MAC, DECISIONS #27 contract.
--
-- The SoC simulation implements this contract inside f64_soc
-- with a peer byte stream; this is the same register map and
-- frame semantics as a reusable block whose wire side is a
-- byte stream (frame including FCS, no preamble/SFD) meant to
-- connect to f64_rmii_shim (rtl/interfaces) or a future RGMII
-- shim.  Bus: 13-bit byte offset, 8-byte slots, one-cycle write
-- strobe, combinational reads.  Offsets match the SoC page
-- (base 0x10009000 there):
--   +0x00 CTRL    RW bit0 enable (reset 1), bit1 promiscuous
--   +0x08 STATUS  [0]link [1]tx_busy [2]rx_ready
--                 [3]tx_done W1C [4]error W1C
--   +0x10 IRQ_EN  RW bits rx/tx/error; irq_o is their OR level
--   +0x18/+0x20   MAC_LO/HI RW (byte 0 = LSB of MAC_LO;
--                 reset 02:66:34:00:00:01)
--   +0x28 TX_LEN  RW    +0x30 TX_GO  WO (1 = transmit)
--   +0x38 RX_LEN  RO    +0x40 RX_ACK WO (1 = release RX frame)
--   +0x48 LINK    RO up | full-duplex<<1 | Mb/s<<16 (100)
--   +0x50 CAPS    RO64 (as SoC)
--   +0x58..+0x80  RO32 counters tx_frames, rx_frames,
--                 tx_errors, rx_errors, rx_filtered, rx_overflow
--   +0x800 TX window RW 2048 B, +0x1000 RX window RO 2048 B
-- Buffers hold the frame without FCS (14..1514).  TX zero-pads
-- to 60 and appends FCS (CRC-32/ISO-HDLC, low byte first); any
-- TX failure (disabled, link down, bad length) completes with
-- tx_done+error+tx_errors and no wire frame.  RX wire frames
-- are 64..1518 incl. FCS, verified and stripped; drop order is
-- disabled/link-down/RX-occupied -> rx_overflow+error (buffer
-- untouched), runt/oversize/bad-FCS/rx_err -> rx_errors+error,
-- other-unicast while not promiscuous -> rx_filtered.
-- Broadcast/multicast always accepted.  One frame each way,
-- no DMA, no VLAN/jumbo, no MDIO.
--
-- Board gating: the NEO dock Ethernet PHY, interface type and
-- pins are UNKNOWN (docs/TANG-MEGA-BOARD-RESEARCH.md section 9;
-- the only Sipeed example is RGMII on the Pro dock, and the
-- wiki says 1000 Mb/s, which RMII cannot do).  So the MAC is
-- deliberately PHY-agnostic: byte stream + link_up_i.  The
-- RMII shim loopback in tb_eth_mac proves MAC+shim logic at
-- 100 Mb/s shape; if the NEO PHY turns out RGMII (likely for
-- GbE), an RGMII shim replaces the RMII one and this block is
-- unchanged.  MDIO/autonegotiation and PHY reset/clock are
-- board-stage work once the part is known.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_eth_mac is
  port (
    clk : in std_logic;
    rst : in std_logic;  -- synchronous, active high
    mmio_addr_i  : in  std_logic_vector(12 downto 0);
    mmio_wdata_i : in  std_logic_vector(63 downto 0);
    mmio_we_i    : in  std_logic;
    mmio_rdata_o : out std_logic_vector(63 downto 0);
    irq_o        : out std_logic;
    link_up_i    : in  std_logic;
    -- TX byte stream out (frame incl. FCS, no preamble)
    tx_data_o  : out std_logic_vector(7 downto 0);
    tx_valid_o : out std_logic;
    tx_ready_i : in  std_logic;
    tx_last_o  : out std_logic;
    -- RX byte stream in (frame incl. FCS, no preamble)
    rx_data_i  : in  std_logic_vector(7 downto 0);
    rx_valid_i : in  std_logic;
    rx_ready_o : out std_logic;
    rx_last_i  : in  std_logic;
    rx_err_i   : in  std_logic
  );
end entity f64_eth_mac;

architecture rtl of f64_eth_mac is
  type buf_t is array (0 to 2047) of std_logic_vector(7 downto 0);
  signal tx_buf_r, rx_buf_r : buf_t := (others => (others => '0'));

  signal ctrl_r    : unsigned(31 downto 0) := to_unsigned(1, 32);
  signal irq_en_r  : unsigned(31 downto 0) := (others => '0');
  signal mac_r     : unsigned(47 downto 0) := x"010000346602";
  signal tx_len_r  : unsigned(31 downto 0) := (others => '0');
  signal rx_len_r  : unsigned(31 downto 0) := (others => '0');
  signal rx_ready_r, tx_done_r, error_r : std_logic := '0';
  signal tx_frames_r, rx_frames_r : unsigned(31 downto 0) :=
    (others => '0');
  signal tx_errors_r, rx_errors_r : unsigned(31 downto 0) :=
    (others => '0');
  signal rx_filtered_r, rx_overflow_r : unsigned(31 downto 0) :=
    (others => '0');

  -- TX streamer
  signal tx_busy_r : std_logic := '0';
  signal tx_idx_r  : natural range 0 to 2048 := 0;
  signal tx_wire_r : natural range 0 to 1518 := 0;  -- incl FCS
  signal tx_pad_r  : natural range 0 to 1514 := 0;  -- excl FCS
  signal tx_crc_r  : unsigned(31 downto 0) := (others => '1');

  -- RX receiver
  signal rx_active_r : std_logic := '0';
  signal rx_drop_r   : std_logic := '0';  -- overflow-class drop
  signal rx_count_r  : natural range 0 to 4095 := 0;
  signal rx_crc_r    : unsigned(31 downto 0) := (others => '1');
  signal rx_err_seen_r : std_logic := '0';

  function crc32(crc : unsigned(31 downto 0);
                 byte_v : std_logic_vector(7 downto 0))
    return unsigned is
    variable c : unsigned(31 downto 0) := crc;
  begin
    for i in 0 to 7 loop
      if (c(0) xor byte_v(i)) = '1' then
        c := ('0' & c(31 downto 1)) xor x"EDB88320";
      else
        c := '0' & c(31 downto 1);
      end if;
    end loop;
    return c;
  end function;

  signal tx_byte : std_logic_vector(7 downto 0);
begin
  rx_ready_o <= '1';  -- always consume; drops are counted
  irq_o <= (irq_en_r(0) and rx_ready_r)
           or (irq_en_r(1) and tx_done_r)
           or (irq_en_r(2) and error_r);

  -- TX byte mux: data, zero pad, then FCS low byte first.
  tx_mux : process (tx_idx_r, tx_pad_r, tx_len_r, tx_buf_r,
                    tx_crc_r)
    variable fcs : unsigned(31 downto 0);
  begin
    fcs := not tx_crc_r;
    if tx_idx_r < to_integer(tx_len_r) then
      tx_byte <= tx_buf_r(tx_idx_r);
    elsif tx_idx_r < tx_pad_r then
      tx_byte <= x"00";
    else
      case tx_idx_r - tx_pad_r is
        when 0 => tx_byte <= std_logic_vector(fcs(7 downto 0));
        when 1 => tx_byte <= std_logic_vector(fcs(15 downto 8));
        when 2 => tx_byte <= std_logic_vector(fcs(23 downto 16));
        when others => tx_byte <= std_logic_vector(fcs(31 downto 24));
      end case;
    end if;
  end process tx_mux;
  tx_data_o  <= tx_byte;
  tx_valid_o <= tx_busy_r;
  tx_last_o  <= '1' when tx_busy_r = '1'
                         and tx_idx_r = tx_wire_r - 1 else '0';

  read_mux : process (mmio_addr_i, ctrl_r, link_up_i, tx_busy_r,
                      rx_ready_r, tx_done_r, error_r, irq_en_r,
                      mac_r, tx_len_r, rx_len_r, tx_frames_r,
                      rx_frames_r, tx_errors_r, rx_errors_r,
                      rx_filtered_r, rx_overflow_r,
                      tx_buf_r, rx_buf_r)
    variable off : natural;
    variable v   : std_logic_vector(63 downto 0);
  begin
    off := to_integer(unsigned(mmio_addr_i));
    v := (others => '0');
    if off < 16#88# then
      case off is
        when 16#00# => v(31 downto 0) := std_logic_vector(ctrl_r);
        when 16#08# =>
          v(0) := link_up_i;
          v(1) := tx_busy_r;
          v(2) := rx_ready_r;
          v(3) := tx_done_r;
          v(4) := error_r;
        when 16#10# => v(31 downto 0) :=
                         std_logic_vector(irq_en_r);
        when 16#18# => v(31 downto 0) :=
                         std_logic_vector(mac_r(31 downto 0));
        when 16#20# => v(15 downto 0) :=
                         std_logic_vector(mac_r(47 downto 32));
        when 16#28# => v(31 downto 0) :=
                         std_logic_vector(tx_len_r);
        when 16#38# => v(31 downto 0) :=
                         std_logic_vector(rx_len_r);
        when 16#48# =>
          if link_up_i = '1' then
            v := std_logic_vector(to_unsigned(16#640003#, 64));
          end if;
        when 16#50# => v := x"0001080005EA0001";
        when 16#58# => v(31 downto 0) :=
                         std_logic_vector(tx_frames_r);
        when 16#60# => v(31 downto 0) :=
                         std_logic_vector(rx_frames_r);
        when 16#68# => v(31 downto 0) :=
                         std_logic_vector(tx_errors_r);
        when 16#70# => v(31 downto 0) :=
                         std_logic_vector(rx_errors_r);
        when 16#78# => v(31 downto 0) :=
                         std_logic_vector(rx_filtered_r);
        when 16#80# => v(31 downto 0) :=
                         std_logic_vector(rx_overflow_r);
        when others => null;  -- TX_GO/RX_ACK write-only
      end case;
    elsif off >= 16#800# and off < 16#1000# then
      for i in 0 to 7 loop
        if off - 16#800# + i < 2048 then
          v(i * 8 + 7 downto i * 8) := tx_buf_r(off - 16#800# + i);
        end if;
      end loop;
    elsif off >= 16#1000# and off < 16#1800# then
      for i in 0 to 7 loop
        if off - 16#1000# + i < 2048 then
          v(i * 8 + 7 downto i * 8) := rx_buf_r(off - 16#1000# + i);
        end if;
      end loop;
    end if;
    mmio_rdata_o <= v;
  end process read_mux;

  main : process (clk)
    variable off_v : natural;
    variable crc_next_v : unsigned(31 downto 0);
    variable count_next_v : natural;
    variable dest_ok_v : boolean;
  begin
    if rising_edge(clk) then
      if rst = '1' then
        ctrl_r <= to_unsigned(1, 32);
        irq_en_r <= (others => '0');
        mac_r <= x"010000346602";
        tx_len_r <= (others => '0');
        rx_len_r <= (others => '0');
        rx_ready_r <= '0';
        tx_done_r <= '0';
        error_r <= '0';
        tx_frames_r <= (others => '0');
        rx_frames_r <= (others => '0');
        tx_errors_r <= (others => '0');
        rx_errors_r <= (others => '0');
        rx_filtered_r <= (others => '0');
        rx_overflow_r <= (others => '0');
        tx_busy_r <= '0';
        rx_active_r <= '0';
      else
        ----------------------------------------------------------
        -- MMIO writes
        ----------------------------------------------------------
        if mmio_we_i = '1' then
          off_v := to_integer(unsigned(mmio_addr_i));
          if off_v = 16#00# then
            ctrl_r <= unsigned(mmio_wdata_i(31 downto 0));
            if mmio_wdata_i(0) = '0' then
              rx_ready_r <= '0';  -- disabling drops waiting frame
            end if;
          elsif off_v = 16#08# then
            if mmio_wdata_i(3) = '1' then tx_done_r <= '0'; end if;
            if mmio_wdata_i(4) = '1' then error_r <= '0'; end if;
          elsif off_v = 16#10# then
            irq_en_r <= unsigned(mmio_wdata_i(31 downto 0));
          elsif off_v = 16#18# then
            mac_r(31 downto 0) <=
              unsigned(mmio_wdata_i(31 downto 0));
          elsif off_v = 16#20# then
            mac_r(47 downto 32) <=
              unsigned(mmio_wdata_i(15 downto 0));
          elsif off_v = 16#28# then
            if tx_busy_r = '0' then
              tx_len_r <= unsigned(mmio_wdata_i(31 downto 0));
            end if;
          elsif off_v = 16#30# then  -- TX_GO
            if mmio_wdata_i(0) = '1' and tx_busy_r = '0' then
              if ctrl_r(0) = '1' and link_up_i = '1'
                 and tx_len_r >= 14 and tx_len_r <= 1514 then
                tx_busy_r <= '1';
                tx_idx_r <= 0;
                tx_crc_r <= (others => '1');
                if tx_len_r < 60 then
                  tx_pad_r <= 60;
                  tx_wire_r <= 64;
                else
                  tx_pad_r <= to_integer(tx_len_r);
                  tx_wire_r <= to_integer(tx_len_r) + 4;
                end if;
              else
                tx_done_r <= '1';
                error_r <= '1';
                tx_errors_r <= tx_errors_r + 1;
              end if;
            end if;
          elsif off_v = 16#40# then  -- RX_ACK
            if mmio_wdata_i(0) = '1' then
              rx_ready_r <= '0';
            end if;
          elsif off_v >= 16#800# and off_v < 16#1000# then
            if tx_busy_r = '0' then
              for i in 0 to 7 loop
                if off_v - 16#800# + i < 2048 then
                  tx_buf_r(off_v - 16#800# + i) <=
                    mmio_wdata_i(i * 8 + 7 downto i * 8);
                end if;
              end loop;
            end if;
          end if;
        end if;

        ----------------------------------------------------------
        -- TX streamer
        ----------------------------------------------------------
        if tx_busy_r = '1' and tx_ready_i = '1' then
          if tx_idx_r < tx_pad_r then
            tx_crc_r <= crc32(tx_crc_r, tx_byte);
          end if;
          if tx_idx_r = tx_wire_r - 1 then
            tx_busy_r <= '0';
            tx_done_r <= '1';
            tx_frames_r <= tx_frames_r + 1;
          else
            tx_idx_r <= tx_idx_r + 1;
          end if;
        end if;

        ----------------------------------------------------------
        -- RX receiver (always consumes)
        ----------------------------------------------------------
        if rx_valid_i = '1' then
          if rx_active_r = '0' then
            rx_active_r <= '1';
            rx_count_r <= 1;
            rx_crc_r <= crc32(x"FFFFFFFF", rx_data_i);
            rx_err_seen_r <= rx_err_i;
            if ctrl_r(0) = '0' or link_up_i = '0'
               or rx_ready_r = '1' then
              rx_drop_r <= '1';
            else
              rx_drop_r <= '0';
              rx_buf_r(0) <= rx_data_i;
            end if;
            count_next_v := 1;
            crc_next_v := crc32(x"FFFFFFFF", rx_data_i);
          else
            count_next_v := rx_count_r + 1;
            crc_next_v := crc32(rx_crc_r, rx_data_i);
            rx_count_r <= count_next_v;
            rx_crc_r <= crc_next_v;
            if rx_err_i = '1' then
              rx_err_seen_r <= '1';
            end if;
            if rx_drop_r = '0' and rx_count_r < 2048 then
              rx_buf_r(rx_count_r) <= rx_data_i;
            end if;
          end if;

          if rx_last_i = '1' then
            rx_active_r <= '0';
            if rx_active_r = '0' then
              -- Single-byte frame: drop class decided above.
              if ctrl_r(0) = '0' or link_up_i = '0'
                 or rx_ready_r = '1' then
                rx_overflow_r <= rx_overflow_r + 1;
                error_r <= '1';
              else
                rx_errors_r <= rx_errors_r + 1;  -- runt
                error_r <= '1';
              end if;
            elsif rx_drop_r = '1' then
              rx_overflow_r <= rx_overflow_r + 1;
              error_r <= '1';
            elsif count_next_v < 64 or count_next_v > 1518
                  or rx_err_seen_r = '1' or rx_err_i = '1'
                  or (not crc_next_v) /= x"2144DF1C" then
              rx_errors_r <= rx_errors_r + 1;
              error_r <= '1';
            else
              -- Destination filter on buffered dst MAC.
              dest_ok_v := ctrl_r(1) = '1'
                or rx_buf_r(0)(0) = '1';  -- multicast/broadcast
              if not dest_ok_v then
                dest_ok_v := true;
                for i in 0 to 5 loop
                  if rx_buf_r(i) /=
                     std_logic_vector(mac_r(i * 8 + 7 downto i * 8))
                  then
                    dest_ok_v := false;
                  end if;
                end loop;
              end if;
              if dest_ok_v then
                rx_ready_r <= '1';
                rx_len_r <= to_unsigned(count_next_v - 4, 32);
                rx_frames_r <= rx_frames_r + 1;
              else
                rx_filtered_r <= rx_filtered_r + 1;
              end if;
            end if;
          end if;
        end if;
      end if;
    end if;
  end process main;
end architecture rtl;
