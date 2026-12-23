-- tb_sd_spi_host: f64_sd_spi_host against a behavioural SPI
-- SD card (mode 0, CRC7/CRC16 checked by the card, ACMD41 ready
-- on the second attempt, OCR CCS=1, write busy bytes, R1
-- parameter error past capacity).  Checks:
--   * READ before INIT -> NOT_INIT, no SPI traffic needed;
--     bad CTRL value -> BAD_CMD;
--   * INIT completes, READY/CCS/capacity, IRQ level + W1C;
--   * CMD17 read of pattern block, CMD24 write + readback;
--   * bad LBA -> BAD_LBA with R1 in STATUS;
--   * corrupted read CRC16 -> CRC error;
--   * second host with no card (MISO=1) -> INIT TIMEOUT.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_sd_spi_host is
end entity tb_sd_spi_host;

architecture sim of tb_sd_spi_host is
  signal clk : std_logic := '0';
  signal rst : std_logic := '1';
  signal addr : std_logic_vector(11 downto 0) := (others => '0');
  signal wdata, rdata : std_logic_vector(63 downto 0) :=
    (others => '0');
  signal we, irq : std_logic := '0';
  signal cs_n, sck, mosi, miso : std_logic;
  signal card_miso : std_logic := '1';
  signal corrupt_crc : std_logic := '0';
  signal card_crc7_errors : natural := 0;
  signal errors : natural := 0;

  -- No-card host.
  signal addr2 : std_logic_vector(11 downto 0) := (others => '0');
  signal wdata2, rdata2 : std_logic_vector(63 downto 0) :=
    (others => '0');
  signal we2, irq2 : std_logic := '0';
  signal cs2, sck2, mosi2 : std_logic;

  function crc7(cmd : unsigned(7 downto 0);
                arg : unsigned(31 downto 0)) return unsigned is
    variable crc : unsigned(6 downto 0) := (others => '0');
    variable msg : unsigned(39 downto 0);
    variable fb  : std_logic;
  begin
    msg := cmd & arg;
    for i in 39 downto 0 loop
      fb := msg(i) xor crc(6);
      crc := crc(5 downto 0) & '0';
      if fb = '1' then crc := crc xor "0001001"; end if;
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
begin
  clk <= not clk after 5 ns;
  miso <= card_miso;

  dut : entity work.f64_sd_spi_host
    generic map (CAPACITY_BLOCKS => 8)
    port map (clk => clk, rst => rst,
              mmio_addr_i => addr, mmio_wdata_i => wdata,
              mmio_we_i => we, mmio_rdata_o => rdata,
              irq_o => irq,
              sd_cs_n_o => cs_n, sd_sck_o => sck,
              sd_mosi_o => mosi, sd_miso_i => miso);

  dut_nocard : entity work.f64_sd_spi_host
    generic map (CAPACITY_BLOCKS => 8, R1_TIMEOUT => 8)
    port map (clk => clk, rst => rst,
              mmio_addr_i => addr2, mmio_wdata_i => wdata2,
              mmio_we_i => we2, mmio_rdata_o => rdata2,
              irq_o => irq2,
              sd_cs_n_o => cs2, sd_sck_o => sck2,
              sd_mosi_o => mosi2, sd_miso_i => '1');

  ----------------------------------------------------------------
  -- Behavioural card: 8 blocks x 512, pattern (lba*31+i) mod 256.
  ----------------------------------------------------------------
  card : process
    type mem_t is array (0 to 8 * 512 - 1) of
      std_logic_vector(7 downto 0);
    variable mem : mem_t;
    variable idle : boolean := true;
    variable acmd41_tries : natural := 0;
    variable cmd_b : std_logic_vector(7 downto 0);
    variable arg : unsigned(31 downto 0);
    variable crc_b : std_logic_vector(7 downto 0);
    variable byte_v : std_logic_vector(7 downto 0);
    variable crc : unsigned(15 downto 0);
    variable lba : natural;

    procedure rx_byte(b : out std_logic_vector(7 downto 0)) is
    begin
      for i in 7 downto 0 loop
        wait until rising_edge(sck);
        b(i) := mosi;
        wait until falling_edge(sck);
      end loop;
    end procedure;

    procedure tx_byte(b : std_logic_vector(7 downto 0)) is
    begin
      for i in 7 downto 0 loop
        card_miso <= b(i);
        wait until rising_edge(sck);
        wait until falling_edge(sck);
      end loop;
      card_miso <= '1';
    end procedure;
  begin
    for blk in 0 to 7 loop
      for i in 0 to 511 loop
        mem(blk * 512 + i) :=
          std_logic_vector(to_unsigned((blk * 31 + i) mod 256, 8));
      end loop;
    end loop;
    loop
      card_miso <= '1';
      wait until cs_n = '0';
      rx_byte(cmd_b);
      rx_byte(byte_v); arg(31 downto 24) := unsigned(byte_v);
      rx_byte(byte_v); arg(23 downto 16) := unsigned(byte_v);
      rx_byte(byte_v); arg(15 downto 8)  := unsigned(byte_v);
      rx_byte(byte_v); arg(7 downto 0)   := unsigned(byte_v);
      rx_byte(crc_b);
      if crc_b /= std_logic_vector(crc7(unsigned(cmd_b), arg))
                    & '1' then
        card_crc7_errors <= card_crc7_errors + 1;
        report "card: bad CRC7 on cmd " &
          integer'image(to_integer(unsigned(cmd_b(5 downto 0))))
          severity error;
      end if;
      case to_integer(unsigned(cmd_b(5 downto 0))) is
        when 0 =>
          idle := true; acmd41_tries := 0;
          tx_byte(x"01");
        when 8 =>
          tx_byte(x"01");
          tx_byte(x"00"); tx_byte(x"00");
          tx_byte(x"01"); tx_byte(x"AA");
        when 55 =>
          if idle then tx_byte(x"01"); else tx_byte(x"00"); end if;
        when 41 =>
          acmd41_tries := acmd41_tries + 1;
          if acmd41_tries >= 2 then
            idle := false;
            tx_byte(x"00");
          else
            tx_byte(x"01");
          end if;
        when 58 =>
          tx_byte(x"00");
          tx_byte(x"C0"); tx_byte(x"FF");
          tx_byte(x"80"); tx_byte(x"00");
        when 16 =>
          tx_byte(x"00");
        when 17 =>
          lba := to_integer(arg);
          if lba >= 8 then
            tx_byte(x"40");  -- parameter error
          else
            tx_byte(x"00");
            tx_byte(x"FF"); tx_byte(x"FF");
            tx_byte(x"FE");
            crc := (others => '0');
            for i in 0 to 511 loop
              tx_byte(mem(lba * 512 + i));
              crc := crc16(crc, mem(lba * 512 + i));
            end loop;
            if corrupt_crc = '1' then
              crc := crc xor x"00FF";
            end if;
            tx_byte(std_logic_vector(crc(15 downto 8)));
            tx_byte(std_logic_vector(crc(7 downto 0)));
          end if;
        when 24 =>
          lba := to_integer(arg);
          if lba >= 8 then
            tx_byte(x"40");
          else
            tx_byte(x"00");
            -- Skip gap bytes until the data token.
            loop
              rx_byte(byte_v);
              exit when byte_v = x"FE";
            end loop;
            crc := (others => '0');
            for i in 0 to 511 loop
              rx_byte(byte_v);
              mem(lba * 512 + i) := byte_v;
              crc := crc16(crc, byte_v);
            end loop;
            rx_byte(byte_v);
            if byte_v /= std_logic_vector(crc(15 downto 8)) then
              crc := crc xor x"FFFF";
            end if;
            rx_byte(byte_v);
            if byte_v /= std_logic_vector(crc(7 downto 0)) then
              tx_byte(x"EB");  -- CRC error response
            else
              tx_byte(x"E5");  -- accepted
              tx_byte(x"00"); tx_byte(x"00"); tx_byte(x"00");
              tx_byte(x"FF");
            end if;
          end if;
        when others =>
          tx_byte(x"04");  -- illegal command
      end case;
      if cs_n = '0' then
        wait until cs_n = '1';
      end if;
    end loop;
  end process card;

  stim : process
    procedure check(cond : boolean; msg : string) is
    begin
      if not cond then
        errors <= errors + 1;
        report msg severity error;
      end if;
    end procedure;

    procedure wr(off : natural;
                 val : std_logic_vector(63 downto 0)) is
    begin
      addr <= std_logic_vector(to_unsigned(off, 12));
      wdata <= val;
      we <= '1';
      wait until rising_edge(clk);
      wait for 1 ns;
      we <= '0';
    end procedure;

    procedure rd(off : natural;
                 val : out std_logic_vector(63 downto 0)) is
    begin
      addr <= std_logic_vector(to_unsigned(off, 12));
      wait for 2 ns;
      val := rdata;
    end procedure;

    procedure wait_done(msg : string) is
      variable v : std_logic_vector(63 downto 0);
      variable n : natural := 0;
    begin
      loop
        wait until rising_edge(clk);
        rd(16#08#, v);
        n := n + 1;
        exit when v(1) = '1' or n > 200000;
      end loop;
      check(v(1) = '1', "DONE timeout: " & msg);
      check(v(0) = '0', "BUSY still set at DONE: " & msg);
    end procedure;

    variable v, expect : std_logic_vector(63 downto 0);
  begin
    wait for 23 ns;
    rst <= '0';
    wait until rising_edge(clk);

    -- READ before INIT -> NOT_INIT (2), DONE+ERROR.
    wr(16#10#, x"0000000000000000");
    wr(16#00#, x"0000000000000002");
    rd(16#08#, v);
    check(v(1) = '1' and v(2) = '1'
          and v(15 downto 8) = x"02", "NOT_INIT status");
    -- Bad command -> BAD_CMD (4).
    wr(16#00#, x"0000000000000009");
    rd(16#08#, v);
    check(v(15 downto 8) = x"04", "BAD_CMD status");

    -- INIT with IRQ enabled, clk_div=1.
    wr(16#28#, x"0000000000000001");
    wr(16#18#, x"0000000000000001");
    wr(16#00#, x"0000000000000001");
    rd(16#08#, v);
    check(v(0) = '1', "BUSY during INIT");
    wait_done("INIT");
    rd(16#08#, v);
    check(v(2) = '0' and v(3) = '1' and v(4) = '1',
          "READY/CCS after INIT, status=" &
          integer'image(to_integer(unsigned(v(31 downto 0)))));
    check(irq = '1', "IRQ level after INIT DONE");
    rd(16#20#, v);
    check(v = x"0000000000000008", "CAPACITY after INIT");
    wr(16#08#, x"0000000000000002");  -- W1C DONE
    check(irq = '0', "IRQ cleared by W1C DONE");

    -- READ block 3, check pattern (3*31+i) mod 256.
    wr(16#10#, x"0000000000000003");
    wr(16#00#, x"0000000000000002");
    wait_done("READ blk3");
    rd(16#08#, v);
    check(v(2) = '0', "READ blk3 no error");
    for slot in 0 to 63 loop
      rd(16#200# + slot * 8, v);
      for i in 0 to 7 loop
        expect(i * 8 + 7 downto i * 8) :=
          std_logic_vector(to_unsigned(
            (3 * 31 + slot * 8 + i) mod 256, 8));
      end loop;
      check(v = expect, "READ blk3 buffer slot " &
            integer'image(slot));
    end loop;

    -- WRITE block 5 with a new pattern, read back.
    for slot in 0 to 63 loop
      for i in 0 to 7 loop
        expect(i * 8 + 7 downto i * 8) :=
          std_logic_vector(to_unsigned(
            ((slot * 8 + i) * 3 + 17) mod 256, 8));
      end loop;
      wr(16#200# + slot * 8, expect);
    end loop;
    wr(16#10#, x"0000000000000005");
    wr(16#00#, x"0000000000000003");
    wait_done("WRITE blk5");
    rd(16#08#, v);
    check(v(2) = '0', "WRITE blk5 no error");
    -- Clobber buffer, read back.
    wr(16#200#, x"FFFFFFFFFFFFFFFF");
    wr(16#00#, x"0000000000000002");
    wait_done("READ blk5");
    for slot in 0 to 63 loop
      rd(16#200# + slot * 8, v);
      for i in 0 to 7 loop
        expect(i * 8 + 7 downto i * 8) :=
          std_logic_vector(to_unsigned(
            ((slot * 8 + i) * 3 + 17) mod 256, 8));
      end loop;
      check(v = expect, "WRITE/READ blk5 slot " &
            integer'image(slot));
    end loop;

    -- Bad LBA -> BAD_LBA (3), R1=0x40.
    wr(16#10#, x"0000000000000063");
    wr(16#00#, x"0000000000000002");
    wait_done("READ bad lba");
    rd(16#08#, v);
    check(v(2) = '1' and v(15 downto 8) = x"03"
          and v(23 downto 16) = x"40", "BAD_LBA status");

    -- Corrupted read CRC -> CRC error (6).
    corrupt_crc <= '1';
    wr(16#10#, x"0000000000000001");
    wr(16#00#, x"0000000000000002");
    wait_done("READ bad crc");
    corrupt_crc <= '0';
    rd(16#08#, v);
    check(v(2) = '1' and v(15 downto 8) = x"06", "CRC status");

    check(card_crc7_errors = 0, "card saw bad CRC7");

    -- No-card host: INIT times out (1).
    addr2 <= std_logic_vector(to_unsigned(16#00#, 12));
    wdata2 <= x"0000000000000001";
    we2 <= '1';
    wait until rising_edge(clk);
    wait for 1 ns;
    we2 <= '0';
    addr2 <= std_logic_vector(to_unsigned(16#08#, 12));
    for i in 0 to 20000 loop
      wait until rising_edge(clk);
      exit when rdata2(1) = '1';
    end loop;
    check(rdata2(1) = '1' and rdata2(2) = '1'
          and rdata2(15 downto 8) = x"01",
          "no-card INIT TIMEOUT status");

    if errors = 0 then
      report "TB_SD_SPI_HOST PASS (init/read/write/readback, "
        & "NOT_INIT/BAD_CMD/BAD_LBA/CRC/TIMEOUT, IRQ+W1C)"
        severity note;
    else
      report "TB_SD_SPI_HOST FAIL errors=" &
        integer'image(errors) severity failure;
    end if;
    stop;
  end process stim;
end architecture sim;
