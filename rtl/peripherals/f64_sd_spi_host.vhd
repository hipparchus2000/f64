-- f64_sd_spi_host: standalone SD-over-SPI host controller.
--
-- This is the DECISIONS #19 register contract (the one the SoC
-- simulation implements inside f64_soc) as a reusable block with
-- its own SPI pins, so it can be wired to real pins later
-- without dragging the SoC slice along.  Register offsets match
-- the SoC SD page (base 0x10005000 there); the bus here is a
-- simple 12-bit byte-offset MMIO port, 8-byte slots, writes
-- strobed for one cycle, reads combinational:
--   +0x00 CTRL     WO: 1=INIT 2=READ 3=WRITE (0 = nop)
--   +0x08 STATUS   RO/W1C: [0]BUSY [1]DONE [2]ERROR [3]READY
--                  [4]CCS [15:8]error code [23:16]last R1
--                  [31:24]command echo; write-1 clears DONE/ERROR
--   +0x10 LBA      RW32
--   +0x18 IRQ_EN   RW bit0; irq_o = IRQ_EN & DONE (level)
--   +0x20 CAPACITY RO32 blocks (0 until INIT succeeds)
--   +0x28 CLK_DIV  RW32; SCK period = 2*(div+1) clk cycles
--   +0x200..+0x3FF 512-byte buffer window (8-byte slots)
-- Writes to CTRL/LBA/CLK_DIV/buffer while BUSY are ignored.
-- Error codes as DECISIONS #19: 1 TIMEOUT 2 NOT_INIT 3 BAD_LBA
-- 4 BAD_CMD 5 DATA_TOKEN 6 CRC 7 WRITE_REJECT 8 BUSY_TIMEOUT
-- 9 R1_ERROR.
--
-- Protocol: SPI mode 0, MSB first.  INIT = 80 clocks CS-high,
-- CMD0, CMD8 (0x1AA echo checked), CMD55/ACMD41 (HCS, up to
-- ACMD41_ATTEMPTS), CMD58 (OCR CCS must be 1: SDSC byte
-- addressing is not supported), CMD16=512.  READ=CMD17,
-- WRITE=CMD24, single block, CRC7 on commands, CRC16-CCITT on
-- data both ways, data token / data-response / busy-wait
-- handled.  No multi-block, no DMA, no SDIO native mode.
--
-- Board gating (docs/TANG-MEGA-BOARD-RESEARCH.md section 7):
-- the NEO dock SD slot is proved only as 1-bit SDIO
-- (sdclk V15 / sdcmd Y16 / sddat0 AA15); the SPI-mode signal
-- mapping (which pin is CS/MOSI/MISO) is UNKNOWN and DAT1-3 /
-- card-detect are unknown.  Nothing here invents pins: cs/sck/
-- mosi/miso are plain ports.  If the schematic shows SPI mode
-- is not routable, this block is still the simulation/BSP
-- contract and a 1-bit SDIO host is the board variant.
-- Software owns CLK_DIV (no auto <=400 kHz init clock switch),
-- timeouts are byte counts sized for simulation, not the card
-- spec's millisecond waits.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_sd_spi_host is
  generic (
    CAPACITY_BLOCKS : natural := 1024;
    ACMD41_ATTEMPTS : natural := 100;
    R1_TIMEOUT      : natural := 16;   -- bytes
    TOKEN_TIMEOUT   : natural := 64;   -- bytes
    BUSY_TIMEOUT    : natural := 8192  -- bytes
  );
  port (
    clk : in std_logic;
    rst : in std_logic;  -- synchronous, active high
    -- MMIO (12-bit byte offset, 8-byte slots)
    mmio_addr_i  : in  std_logic_vector(11 downto 0);
    mmio_wdata_i : in  std_logic_vector(63 downto 0);
    mmio_we_i    : in  std_logic;
    mmio_rdata_o : out std_logic_vector(63 downto 0);
    irq_o        : out std_logic;
    -- SPI pins (mode 0)
    sd_cs_n_o : out std_logic;
    sd_sck_o  : out std_logic;
    sd_mosi_o : out std_logic;
    sd_miso_i : in  std_logic
  );
end entity f64_sd_spi_host;

architecture rtl of f64_sd_spi_host is
  type state_t is (
    S_IDLE, S_INIT_CLOCKS, S_CMD_SEND, S_R1_WAIT, S_EXTRA,
    S_EVAL, S_GAP, S_READ_TOKEN, S_READ_DATA, S_READ_CRC,
    S_WRITE_GAP, S_WRITE_TOKEN, S_WRITE_DATA, S_WRITE_CRC,
    S_WRITE_RESP, S_WRITE_BUSY, S_FINISH);
  signal state_r : state_t := S_IDLE;

  type buf_t is array (0 to 511) of std_logic_vector(7 downto 0);
  signal buf_r : buf_t := (others => (others => '0'));

  signal lba_r     : unsigned(31 downto 0) := (others => '0');
  signal lba_snap_r : unsigned(31 downto 0) := (others => '0');
  signal irq_en_r  : std_logic := '0';
  signal clk_div_r : unsigned(31 downto 0) := (others => '0');
  signal ready_r, done_r, error_r : std_logic := '0';
  signal err_r     : unsigned(7 downto 0) := (others => '0');
  signal r1_r      : unsigned(7 downto 0) := (others => '1');
  signal cmd_echo_r : unsigned(7 downto 0) := (others => '0');

  signal op_r      : natural range 0 to 3 := 0;  -- 1/2/3 as CTRL
  signal step_r    : natural range 0 to 7 := 0;
  signal attempt_r : natural := 0;
  signal spi_cmd_r : unsigned(7 downto 0) := (others => '0');
  signal spi_arg_r : unsigned(31 downto 0) := (others => '0');
  signal extra_n_r : natural range 0 to 4 := 0;
  signal extra_val_r : unsigned(31 downto 0) := (others => '0');
  signal idx_r     : natural range 0 to 8192 := 0;
  signal count_r   : natural range 0 to 8192 := 0;
  signal crc_r     : unsigned(15 downto 0) := (others => '0');
  signal crc_rx_r  : unsigned(15 downto 0) := (others => '0');
  signal cs_r      : std_logic := '1';

  -- Byte engine handshake: main sets eng_tx_r + eng_start_r for
  -- one cycle; engine pulses eng_done_r with eng_rx_r valid.
  signal eng_start_r : std_logic := '0';
  signal eng_tx_r    : std_logic_vector(7 downto 0) := x"FF";
  signal eng_rx_r    : std_logic_vector(7 downto 0) := x"FF";
  signal eng_done_r  : std_logic := '0';
  signal eng_busy_r  : std_logic := '0';
  signal eng_bit_r   : natural range 0 to 7 := 7;
  signal eng_phase_r : std_logic := '0';  -- 0 SCK low, 1 SCK high
  signal eng_div_r   : natural := 0;
  signal eng_shift_r : std_logic_vector(7 downto 0) := x"FF";
  signal sck_r, mosi_r : std_logic := '0';

  function crc7(cmd : unsigned(7 downto 0);
                arg : unsigned(31 downto 0))
    return unsigned is
    variable crc : unsigned(6 downto 0) := (others => '0');
    variable msg : unsigned(39 downto 0);
    variable fb  : std_logic;
  begin
    msg := (x"40" or cmd) & arg;
    for i in 39 downto 0 loop
      fb := msg(i) xor crc(6);
      crc := crc(5 downto 0) & '0';
      if fb = '1' then
        crc := crc xor "0001001";  -- x^7+x^3+1
      end if;
    end loop;
    return crc;
  end function;

  function crc16(crc : unsigned(15 downto 0);
                 byte_v : std_logic_vector(7 downto 0))
    return unsigned is
    variable c : unsigned(15 downto 0) := crc;
  begin
    for i in 7 downto 0 loop
      if (c(15) xor byte_v(i)) = '1' then
        c := (c(14 downto 0) & '0') xor x"1021";
      else
        c := c(14 downto 0) & '0';
      end if;
    end loop;
    return c;
  end function;

  function cmd_byte(idx : natural;
                    cmd : unsigned(7 downto 0);
                    arg : unsigned(31 downto 0))
    return std_logic_vector is
  begin
    case idx is
      when 0 => return std_logic_vector(x"40" or cmd);
      when 1 => return std_logic_vector(arg(31 downto 24));
      when 2 => return std_logic_vector(arg(23 downto 16));
      when 3 => return std_logic_vector(arg(15 downto 8));
      when 4 => return std_logic_vector(arg(7 downto 0));
      when others =>
        return std_logic_vector(crc7(cmd, arg)) & '1';
    end case;
  end function;
begin
  sd_cs_n_o <= cs_r;
  sd_sck_o  <= sck_r;
  sd_mosi_o <= mosi_r;
  irq_o <= irq_en_r and done_r;

  -- Combinational MMIO read.
  read_mux : process (mmio_addr_i, state_r, done_r, error_r,
                      ready_r, err_r, r1_r, cmd_echo_r, lba_r,
                      irq_en_r, clk_div_r, buf_r)
    variable off : natural;
    variable v   : std_logic_vector(63 downto 0);
  begin
    off := to_integer(unsigned(mmio_addr_i));
    v := (others => '0');
    if off = 16#08# then
      if state_r /= S_IDLE then v(0) := '1'; end if;
      v(1) := done_r;
      v(2) := error_r;
      v(3) := ready_r;
      v(4) := ready_r;  -- CCS (block-addressed only)
      v(15 downto 8)  := std_logic_vector(err_r);
      v(23 downto 16) := std_logic_vector(r1_r);
      v(31 downto 24) := std_logic_vector(cmd_echo_r);
    elsif off = 16#10# then
      v(31 downto 0) := std_logic_vector(lba_r);
    elsif off = 16#18# then
      v(0) := irq_en_r;
    elsif off = 16#20# then
      if ready_r = '1' then
        v := std_logic_vector(to_unsigned(CAPACITY_BLOCKS, 64));
      end if;
    elsif off = 16#28# then
      v(31 downto 0) := std_logic_vector(clk_div_r);
    elsif off >= 16#200# and off < 16#400# then
      for i in 0 to 7 loop
        if off - 16#200# + i < 512 then
          v(i * 8 + 7 downto i * 8) := buf_r(off - 16#200# + i);
        end if;
      end loop;
    end if;
    mmio_rdata_o <= v;
  end process read_mux;

  -- SPI byte engine, mode 0: MOSI set while SCK low, MISO
  -- sampled on the rising edge, SCK period 2*(clk_div+1).
  engine : process (clk)
  begin
    if rising_edge(clk) then
      eng_done_r <= '0';
      if rst = '1' then
        eng_busy_r <= '0';
        sck_r <= '0';
        mosi_r <= '1';
      elsif eng_busy_r = '0' then
        sck_r <= '0';
        if eng_start_r = '1' then
          eng_busy_r  <= '1';
          eng_shift_r <= eng_tx_r;
          eng_bit_r   <= 7;
          eng_phase_r <= '0';
          eng_div_r   <= 0;
          mosi_r      <= eng_tx_r(7);
        end if;
      elsif eng_div_r < to_integer(clk_div_r) then
        eng_div_r <= eng_div_r + 1;
      else
        eng_div_r <= 0;
        if eng_phase_r = '0' then
          -- Rising edge: sample MISO.
          sck_r <= '1';
          eng_phase_r <= '1';
          eng_rx_r(eng_bit_r) <= sd_miso_i;
        else
          sck_r <= '0';
          eng_phase_r <= '0';
          if eng_bit_r = 0 then
            eng_busy_r <= '0';
            eng_done_r <= '1';
            mosi_r <= '1';
          else
            eng_bit_r <= eng_bit_r - 1;
            mosi_r <= eng_shift_r(eng_bit_r - 1);
          end if;
        end if;
      end if;
    end if;
  end process engine;

  main : process (clk)
    variable off_v : natural;
    procedure start_byte(b : std_logic_vector(7 downto 0)) is
    begin
      eng_tx_r <= b;
      eng_start_r <= '1';
    end procedure;
    procedure fail(code : natural) is
    begin
      error_r <= '1';
      err_r <= to_unsigned(code, 8);
      state_r <= S_FINISH;
      idx_r <= 0;
    end procedure;
    -- Set up the SPI command for the current op/step, CS low.
    procedure dispatch is
    begin
      cs_r <= '0';
      idx_r <= 0;
      extra_n_r <= 0;
      extra_val_r <= (others => '0');
      state_r <= S_CMD_SEND;
      if op_r = 2 then
        spi_cmd_r <= to_unsigned(17, 8);
        spi_arg_r <= lba_snap_r;
      elsif op_r = 3 then
        spi_cmd_r <= to_unsigned(24, 8);
        spi_arg_r <= lba_snap_r;
      else
        case step_r is
          when 0 =>
            spi_cmd_r <= to_unsigned(0, 8);
            spi_arg_r <= (others => '0');
          when 1 =>
            spi_cmd_r <= to_unsigned(8, 8);
            spi_arg_r <= x"000001AA";
            extra_n_r <= 4;
          when 2 =>
            spi_cmd_r <= to_unsigned(55, 8);
            spi_arg_r <= (others => '0');
          when 3 =>
            spi_cmd_r <= to_unsigned(41, 8);
            spi_arg_r <= x"40000000";  -- HCS
          when 4 =>
            spi_cmd_r <= to_unsigned(58, 8);
            spi_arg_r <= (others => '0');
            extra_n_r <= 4;
          when others =>
            spi_cmd_r <= to_unsigned(16, 8);
            spi_arg_r <= to_unsigned(512, 32);
        end case;
      end if;
    end procedure;
  begin
    if rising_edge(clk) then
      eng_start_r <= '0';
      if rst = '1' then
        state_r <= S_IDLE;
        cs_r <= '1';
        ready_r <= '0';
        done_r <= '0';
        error_r <= '0';
        err_r <= (others => '0');
        r1_r <= (others => '1');
        irq_en_r <= '0';
        clk_div_r <= (others => '0');
      else
        -- MMIO writes.  STATUS W1C and IRQ_EN always land;
        -- CTRL/LBA/CLK_DIV/buffer only while idle.
        if mmio_we_i = '1' then
          off_v := to_integer(unsigned(mmio_addr_i));
          if off_v = 16#08# then
            if mmio_wdata_i(1) = '1' then done_r <= '0'; end if;
            if mmio_wdata_i(2) = '1' then error_r <= '0'; end if;
          elsif off_v = 16#18# then
            irq_en_r <= mmio_wdata_i(0);
          elsif state_r = S_IDLE then
            if off_v = 16#00# then
              if mmio_wdata_i(7 downto 0) /= x"00" then
                cmd_echo_r <= unsigned(mmio_wdata_i(7 downto 0));
                done_r <= '0';
                error_r <= '0';
                err_r <= (others => '0');
                r1_r <= (others => '1');
                lba_snap_r <= lba_r;
                step_r <= 0;
                attempt_r <= 0;
                if mmio_wdata_i(7 downto 0) = x"01" then
                  op_r <= 1;
                  ready_r <= '0';
                  cs_r <= '1';
                  count_r <= 0;
                  state_r <= S_INIT_CLOCKS;
                elsif mmio_wdata_i(7 downto 0) = x"02"
                      or mmio_wdata_i(7 downto 0) = x"03" then
                  op_r <= to_integer(
                            unsigned(mmio_wdata_i(1 downto 0)));
                  if ready_r = '0' then
                    error_r <= '1';
                    err_r <= to_unsigned(2, 8);  -- NOT_INIT
                    done_r <= '1';
                  else
                    -- dispatch uses op_r/step_r: set them first
                    -- via variables is not possible here, so go
                    -- through S_GAP with count 0 (no gap byte).
                    count_r <= 0;
                    state_r <= S_GAP;
                  end if;
                else
                  error_r <= '1';
                  err_r <= to_unsigned(4, 8);    -- BAD_CMD
                  done_r <= '1';
                end if;
              end if;
            elsif off_v = 16#10# then
              lba_r <= unsigned(mmio_wdata_i(31 downto 0));
            elsif off_v = 16#28# then
              clk_div_r <= unsigned(mmio_wdata_i(31 downto 0));
            elsif off_v >= 16#200# and off_v < 16#400# then
              for i in 0 to 7 loop
                if off_v - 16#200# + i < 512 then
                  buf_r(off_v - 16#200# + i) <=
                    mmio_wdata_i(i * 8 + 7 downto i * 8);
                end if;
              end loop;
            end if;
          end if;
        end if;

        -- Transfer FSM.  Each state either starts a byte (when
        -- the engine is idle and no byte is in flight) or waits
        -- for eng_done_r.  count_r tracks bytes in the phase;
        -- the "in flight" marker is eng_busy_r/eng_start_r.
        case state_r is
          when S_IDLE =>
            cs_r <= '1';

          when S_INIT_CLOCKS =>
            -- 10 x 0xFF with CS high = 80 clocks.
            if eng_done_r = '1' then
              if count_r = 9 then
                count_r <= 0;
                state_r <= S_GAP;  -- dispatch next (op/step set)
              else
                count_r <= count_r + 1;
              end if;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              start_byte(x"FF");
            end if;

          when S_GAP =>
            -- One 0xFF byte with CS high between commands
            -- (count_r=0 from CTRL means dispatch immediately).
            cs_r <= '1';
            if count_r = 0 then
              dispatch;
            elsif eng_done_r = '1' then
              count_r <= 0;
              dispatch;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              start_byte(x"FF");
            end if;

          when S_CMD_SEND =>
            if eng_done_r = '1' then
              if idx_r = 5 then
                idx_r <= 0;
                count_r <= 0;
                state_r <= S_R1_WAIT;
              else
                idx_r <= idx_r + 1;
              end if;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              start_byte(cmd_byte(idx_r, spi_cmd_r, spi_arg_r));
            end if;

          when S_R1_WAIT =>
            if eng_done_r = '1' then
              if eng_rx_r /= x"FF" then
                r1_r <= unsigned(eng_rx_r);
                idx_r <= 0;
                if extra_n_r > 0 then
                  state_r <= S_EXTRA;
                else
                  state_r <= S_EVAL;
                end if;
              elsif count_r >= R1_TIMEOUT then
                fail(1);  -- TIMEOUT
              else
                count_r <= count_r + 1;
              end if;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              start_byte(x"FF");
            end if;

          when S_EXTRA =>
            if eng_done_r = '1' then
              extra_val_r <= extra_val_r(23 downto 0) &
                             unsigned(eng_rx_r);
              if idx_r = extra_n_r - 1 then
                state_r <= S_EVAL;
              else
                idx_r <= idx_r + 1;
              end if;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              start_byte(x"FF");
            end if;

          when S_EVAL =>
            -- Decide from op/step/R1/extra.  Success paths set
            -- step/op state then S_GAP (1 gap byte) or data phase.
            if op_r = 2 or op_r = 3 then
              if r1_r = 0 then
                count_r <= 0;
                idx_r <= 0;
                crc_r <= (others => '0');
                if op_r = 2 then
                  state_r <= S_READ_TOKEN;
                else
                  state_r <= S_WRITE_GAP;
                end if;
              elsif (r1_r and x"60") /= 0 then
                fail(3);  -- BAD_LBA (address/parameter error)
              else
                fail(9);  -- R1_ERROR
              end if;
            else
              case step_r is
                when 0 =>  -- CMD0 -> idle
                  if r1_r = 1 then
                    step_r <= 1; count_r <= 1; state_r <= S_GAP;
                  else fail(9); end if;
                when 1 =>  -- CMD8 echo
                  if r1_r = 1
                     and extra_val_r(11 downto 0) = x"1AA" then
                    step_r <= 2; count_r <= 1; state_r <= S_GAP;
                  else fail(9); end if;
                when 2 =>  -- CMD55
                  if r1_r = 1 or r1_r = 0 then
                    step_r <= 3; count_r <= 1; state_r <= S_GAP;
                  else fail(9); end if;
                when 3 =>  -- ACMD41
                  if r1_r = 0 then
                    step_r <= 4; count_r <= 1; state_r <= S_GAP;
                  elsif r1_r = 1 then
                    if attempt_r >= ACMD41_ATTEMPTS then
                      fail(1);  -- TIMEOUT
                    else
                      attempt_r <= attempt_r + 1;
                      step_r <= 2; count_r <= 1; state_r <= S_GAP;
                    end if;
                  else fail(9); end if;
                when 4 =>  -- CMD58 OCR CCS
                  if r1_r = 0 and extra_val_r(30) = '1' then
                    step_r <= 5; count_r <= 1; state_r <= S_GAP;
                  else fail(9); end if;
                when others =>  -- CMD16
                  if r1_r = 0 then
                    ready_r <= '1';
                    state_r <= S_FINISH;
                    idx_r <= 0;
                  else fail(9); end if;
              end case;
            end if;

          when S_READ_TOKEN =>
            if eng_done_r = '1' then
              if eng_rx_r = x"FE" then
                idx_r <= 0;
                crc_r <= (others => '0');
                state_r <= S_READ_DATA;
              elsif eng_rx_r = x"FF" then
                if count_r >= TOKEN_TIMEOUT then
                  fail(1);
                else
                  count_r <= count_r + 1;
                end if;
              else
                fail(5);  -- DATA_TOKEN
              end if;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              start_byte(x"FF");
            end if;

          when S_READ_DATA =>
            if eng_done_r = '1' then
              buf_r(idx_r) <= eng_rx_r;
              crc_r <= crc16(crc_r, eng_rx_r);
              if idx_r = 511 then
                idx_r <= 0;
                state_r <= S_READ_CRC;
              else
                idx_r <= idx_r + 1;
              end if;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              start_byte(x"FF");
            end if;

          when S_READ_CRC =>
            if eng_done_r = '1' then
              if idx_r = 0 then
                crc_rx_r(15 downto 8) <= unsigned(eng_rx_r);
                idx_r <= 1;
              else
                crc_rx_r(7 downto 0) <= unsigned(eng_rx_r);
                if crc_r = (crc_rx_r(15 downto 8) &
                            unsigned(eng_rx_r)) then
                  state_r <= S_FINISH;
                  idx_r <= 0;
                else
                  fail(6);  -- CRC
                end if;
              end if;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              start_byte(x"FF");
            end if;

          when S_WRITE_GAP =>
            if eng_done_r = '1' then
              state_r <= S_WRITE_TOKEN;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              start_byte(x"FF");
            end if;

          when S_WRITE_TOKEN =>
            if eng_done_r = '1' then
              idx_r <= 0;
              crc_r <= (others => '0');
              state_r <= S_WRITE_DATA;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              start_byte(x"FE");
            end if;

          when S_WRITE_DATA =>
            if eng_done_r = '1' then
              crc_r <= crc16(crc_r, buf_r(idx_r));
              if idx_r = 511 then
                idx_r <= 0;
                state_r <= S_WRITE_CRC;
              else
                idx_r <= idx_r + 1;
              end if;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              start_byte(buf_r(idx_r));
            end if;

          when S_WRITE_CRC =>
            if eng_done_r = '1' then
              if idx_r = 0 then
                idx_r <= 1;
              else
                count_r <= 0;
                state_r <= S_WRITE_RESP;
              end if;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              if idx_r = 0 then
                start_byte(std_logic_vector(crc_r(15 downto 8)));
              else
                start_byte(std_logic_vector(crc_r(7 downto 0)));
              end if;
            end if;

          when S_WRITE_RESP =>
            if eng_done_r = '1' then
              if eng_rx_r = x"FF" then
                if count_r >= R1_TIMEOUT then
                  fail(1);
                else
                  count_r <= count_r + 1;
                end if;
              elsif (eng_rx_r and x"1F") = x"05" then
                count_r <= 0;
                state_r <= S_WRITE_BUSY;
              elsif (eng_rx_r and x"1F") = x"0B" then
                fail(6);  -- CRC rejected
              else
                fail(7);  -- WRITE_REJECT
              end if;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              start_byte(x"FF");
            end if;

          when S_WRITE_BUSY =>
            if eng_done_r = '1' then
              if eng_rx_r = x"FF" then
                state_r <= S_FINISH;
                idx_r <= 0;
              elsif count_r >= BUSY_TIMEOUT then
                fail(8);  -- BUSY_TIMEOUT
              else
                count_r <= count_r + 1;
              end if;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              start_byte(x"FF");
            end if;

          when S_FINISH =>
            -- CS high + 8 clocks, then DONE.
            cs_r <= '1';
            if eng_done_r = '1' then
              done_r <= '1';
              state_r <= S_IDLE;
            elsif eng_busy_r = '0' and eng_start_r = '0' then
              start_byte(x"FF");
            end if;
        end case;
      end if;
    end if;
  end process main;
end architecture rtl;
