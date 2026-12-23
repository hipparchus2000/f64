-- f64_dma: small MMIO memcpy DMA over the held-beat backend.
--
-- The backend port is the same held-beat protocol as
-- f64_bram_backend / f64_ddr3_ctrl (valid held with addr/write/
-- data/size stable until ready pulses, then valid drops for at
-- least a cycle), so this engine can sit in front of the DDR3
-- controller (tb_dma does exactly that, through refresh
-- stalls) or an arbiter channel.  It is the generic DMA shape
-- the peripherals need (SD buffer <-> RAM, Ethernet frame <->
-- RAM, framebuffer fills) without baking in any one device:
-- one channel, no descriptors/ring (the accel ring pattern in
-- the SoC is the descriptor precedent if that is wanted later).
--
-- MMIO (12-bit byte offset, 8-byte slots, combinational read):
--   +0x00 CTRL   WO: 1 = start (0 = nop)
--   +0x08 STATUS [0]busy [1]done W1C [2]error W1C
--                [15:8]error code (1 = BAD_ALIGN)
--   +0x10 SRC    RW64 byte address
--   +0x18 DST    RW64 byte address
--   +0x20 LEN    RW64 byte count (0 completes immediately)
--   +0x28 IRQ_EN RW bit0; irq_o = IRQ_EN & (done|error)
--   +0x30 DONE_BYTES RO64 progress of current/last transfer
--   +0x38 CAPS   RO64 version 1 | beat 8<<16
-- Writes to SRC/DST/LEN/CTRL while busy are ignored.
-- SRC and DST must share the same lane (addr mod 8): beats are
-- then size/lane partial at head/tail only, full 8-byte beats
-- in between, read beat then write beat.  Mismatched lanes
-- error-complete with BAD_ALIGN and no backend traffic (a
-- byte-shifting datapath is a later slice if a driver needs
-- it).  Overlapping ranges copy forwards beat by beat;
-- dst > src overlap within the range is therefore NOT
-- memmove-safe.  No cache coherence: like scanout/accel DMA in
-- the SoC, software cache-cleans/invalidates around transfers.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_dma is
  port (
    clk : in std_logic;
    rst : in std_logic;  -- synchronous, active high
    mmio_addr_i  : in  std_logic_vector(11 downto 0);
    mmio_wdata_i : in  std_logic_vector(63 downto 0);
    mmio_we_i    : in  std_logic;
    mmio_rdata_o : out std_logic_vector(63 downto 0);
    irq_o        : out std_logic;
    -- Held-beat backend master
    be_req_valid_o : out std_logic;
    be_req_write_o : out std_logic;
    be_req_addr_o  : out std_logic_vector(63 downto 0);
    be_req_wdata_o : out std_logic_vector(63 downto 0);
    be_req_size_o  : out std_logic_vector(3 downto 0);
    be_ready_i     : in  std_logic;
    be_rdata_i     : in  std_logic_vector(63 downto 0)
  );
end entity f64_dma;

architecture rtl of f64_dma is
  type state_t is (S_IDLE, S_READ, S_GAP_RD, S_WRITE, S_GAP_WR);
  signal state_r : state_t := S_IDLE;
  signal src_r, dst_r, len_r : unsigned(63 downto 0) :=
    (others => '0');
  signal irq_en_r : std_logic := '0';
  signal done_r, error_r : std_logic := '0';
  signal err_r : unsigned(7 downto 0) := (others => '0');
  signal done_bytes_r : unsigned(63 downto 0) := (others => '0');

  -- Latched transfer
  signal cur_src_r, cur_dst_r, remaining_r :
    unsigned(63 downto 0) := (others => '0');
  signal beat_size_r : natural range 0 to 8 := 0;
  signal beat_data_r : std_logic_vector(63 downto 0) :=
    (others => '0');

  function beat_size(addr : unsigned(63 downto 0);
                     remaining : unsigned(63 downto 0))
    return natural is
    variable lane : natural;
    variable room : natural;
  begin
    lane := to_integer(addr(2 downto 0));
    room := 8 - lane;
    if remaining < room then
      return to_integer(remaining);
    else
      return room;
    end if;
  end function;
begin
  irq_o <= irq_en_r and (done_r or error_r);
  be_req_valid_o <= '1' when state_r = S_READ
                             or state_r = S_WRITE else '0';
  be_req_write_o <= '1' when state_r = S_WRITE else '0';
  be_req_addr_o <= std_logic_vector(cur_dst_r)
                   when state_r = S_WRITE
                   else std_logic_vector(cur_src_r);
  be_req_wdata_o <= beat_data_r;
  be_req_size_o <= std_logic_vector(to_unsigned(beat_size_r, 4));

  read_mux : process (mmio_addr_i, state_r, done_r, error_r,
                      err_r, src_r, dst_r, len_r, irq_en_r,
                      done_bytes_r)
    variable off : natural;
    variable v   : std_logic_vector(63 downto 0);
  begin
    off := to_integer(unsigned(mmio_addr_i));
    v := (others => '0');
    case off is
      when 16#08# =>
        if state_r /= S_IDLE then v(0) := '1'; end if;
        v(1) := done_r;
        v(2) := error_r;
        v(15 downto 8) := std_logic_vector(err_r);
      when 16#10# => v := std_logic_vector(src_r);
      when 16#18# => v := std_logic_vector(dst_r);
      when 16#20# => v := std_logic_vector(len_r);
      when 16#28# => v(0) := irq_en_r;
      when 16#30# => v := std_logic_vector(done_bytes_r);
      when 16#38# => v := x"0000000000080001";
      when others => null;
    end case;
    mmio_rdata_o <= v;
  end process read_mux;

  main : process (clk)
    variable off_v : natural;
  begin
    if rising_edge(clk) then
      if rst = '1' then
        state_r <= S_IDLE;
        done_r <= '0';
        error_r <= '0';
        err_r <= (others => '0');
        irq_en_r <= '0';
        done_bytes_r <= (others => '0');
      else
        if mmio_we_i = '1' then
          off_v := to_integer(unsigned(mmio_addr_i));
          if off_v = 16#08# then
            if mmio_wdata_i(1) = '1' then done_r <= '0'; end if;
            if mmio_wdata_i(2) = '1' then error_r <= '0'; end if;
          elsif off_v = 16#28# then
            irq_en_r <= mmio_wdata_i(0);
          elsif state_r = S_IDLE then
            case off_v is
              when 16#00# =>
                if mmio_wdata_i(0) = '1' then
                  done_r <= '0';
                  error_r <= '0';
                  err_r <= (others => '0');
                  done_bytes_r <= (others => '0');
                  if src_r(2 downto 0) /= dst_r(2 downto 0) then
                    error_r <= '1';
                    err_r <= to_unsigned(1, 8);  -- BAD_ALIGN
                    done_r <= '1';
                  elsif len_r = 0 then
                    done_r <= '1';
                  else
                    cur_src_r <= src_r;
                    cur_dst_r <= dst_r;
                    remaining_r <= len_r;
                    beat_size_r <= beat_size(src_r, len_r);
                    state_r <= S_READ;
                  end if;
                end if;
              when 16#10# => src_r <= unsigned(mmio_wdata_i);
              when 16#18# => dst_r <= unsigned(mmio_wdata_i);
              when 16#20# => len_r <= unsigned(mmio_wdata_i);
              when others => null;
            end case;
          end if;
        end if;

        case state_r is
          when S_IDLE =>
            null;
          when S_READ =>
            if be_ready_i = '1' then
              beat_data_r <= be_rdata_i;
              state_r <= S_GAP_RD;  -- valid drops a cycle
            end if;
          when S_GAP_RD =>
            state_r <= S_WRITE;
          when S_WRITE =>
            if be_ready_i = '1' then
              cur_src_r <= cur_src_r + beat_size_r;
              cur_dst_r <= cur_dst_r + beat_size_r;
              remaining_r <= remaining_r - beat_size_r;
              done_bytes_r <= done_bytes_r + beat_size_r;
              state_r <= S_GAP_WR;
            end if;
          when S_GAP_WR =>
            if remaining_r = 0 then
              done_r <= '1';
              state_r <= S_IDLE;
            else
              beat_size_r <= beat_size(cur_src_r, remaining_r);
              state_r <= S_READ;
            end if;
        end case;
      end if;
    end if;
  end process main;
end architecture rtl;
