-- Single in-order F64 + HDMI framebuffer, Tang Mega 138K.
-- Fix for quad blow-up (553k logic): main RAM is SYNCHRONOUS,
-- word-wide (4096x64 = 32 KiB), duplicated for fetch/data read
-- ports, both copies written together -> BSRAM inference.
-- No async multiport byte RAM anywhere. Register file stays in
-- FFs (32x64, small). Framebuffer RAM is inside f64_hdmi_fb
-- (sync read/write, dual port).
-- Clocking: clk_in 50 MHz. Core runs at 25 MHz (phase FF);
-- RAM/UART/FB-write actions happen mid core-cycle (phase='1'
-- half), so sync RAM data is stable before the next core edge
-- and each store lands exactly once. HDMI PLL: 250 MHz ser /
-- 25 MHz pix from 50 MHz (as fit10/11 tang_mega_top).
-- MMIO: UART TX 0x10000000, status 0x10000008 (bit1 TX ready,
-- bit0 RX ready), UART RX 0x10000010, FB 0x10020000..+76800
-- byte stores RGB332. Nothing programmed by this file.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_single_inorder_top is
  port (
    clk_in    : in  std_logic;
    rst_n_in  : in  std_logic;
    uart_tx   : out std_logic;
    uart_rx   : in  std_logic;
    led_out   : out std_logic_vector(7 downto 0)
  );
end entity;

architecture rtl of f64_single_inorder_top is

  signal phase_r : std_logic := '0';
  signal clk_core : std_logic;
  signal rst_sync_r : std_logic_vector(1 downto 0) := "00";
  signal rst_cnt_r : natural range 0 to 15 := 0;
  signal rst_sys : std_logic := '1';

  signal imem_addr, dmem_addr, dmem_wdata, dmem_rdata
    : std_logic_vector(63 downto 0);
  signal imem_data : std_logic_vector(31 downto 0);
  signal dmem_we, dmem_re : std_logic;
  signal dmem_size : std_logic_vector(3 downto 0);
  signal core_halted : std_logic;
  signal dbg_pc, dbg_cause, dbg_reg_data : std_logic_vector(63 downto 0);

  -- 32 KiB main RAM, duplicated sync copies
  type ram_t is array (0 to 4095) of std_logic_vector(63 downto 0);
  signal ram_i : ram_t := (others => (others => '0'));
  -- data RAM as 8 single-port byte lanes (4096x8 each):
  -- a 4096x64 byte-enabled RAM infers DPB read-first
  -- (WRITE_MODE 10) which GW5A PnR rejects (PA2122)
  type ram8_t is array (0 to 4095) of std_logic_vector(7 downto 0);
  signal ram_d0, ram_d1, ram_d2, ram_d3,
         ram_d4, ram_d5, ram_d6, ram_d7 : ram8_t
    := (others => (others => '0'));
  signal ram_i_q, ram_d_q : std_logic_vector(63 downto 0)
    := (others => '0');
  signal imem_half_r : std_logic := '0';
  signal dmem_off_r : std_logic_vector(2 downto 0) := "000";
  signal dmem_mmio_r : std_logic_vector(1 downto 0) := "00";

  signal is_ram, is_uart_tx, is_uart_st, is_uart_rx, is_fb : std_logic;
  signal byte_en : std_logic_vector(7 downto 0);
  signal wdata_shift : std_logic_vector(63 downto 0);
  signal uart_wr_en, uart_rd_en, uart_tx_ready, uart_rx_ready : std_logic;
  signal uart_rd_data : std_logic_vector(7 downto 0);
  signal fb_wr_en : std_logic;
  signal hb_r : std_logic := '0';
  signal hb_cnt_r : natural range 0 to 24999999 := 0;
begin
  clk_core <= phase_r;
  led_out <= core_halted & '1' & hb_r & dbg_pc(7 downto 3);

  is_ram <= '1' when unsigned(dmem_addr) < 32768 else '0';
  is_uart_tx <= '1' when dmem_addr = x"0000000010000000" else '0';
  is_uart_st <= '1' when dmem_addr = x"0000000010000008" else '0';
  is_uart_rx <= '1' when dmem_addr = x"0000000010000010" else '0';
  is_fb <= '1' when unsigned(dmem_addr) >= x"0000000010020000"
           and unsigned(dmem_addr) < x"0000000010020000" + 76800
           else '0';

  -- byte enables / write data rotation (aligned accesses only,
  -- core traps misaligned, so a store never crosses a word)
  process(all)
    variable en : std_logic_vector(7 downto 0);
  begin
    case dmem_size is
      when x"1" => en := x"01";
      when x"2" => en := x"03";
      when x"4" => en := x"0F";
      when others => en := x"FF";
    end case;
    byte_en <= std_logic_vector(shift_left(unsigned(en),
                 to_integer(unsigned(dmem_addr(2 downto 0)))));
    wdata_shift <= std_logic_vector(shift_left(unsigned(dmem_wdata),
                 to_integer(unsigned(dmem_addr(2 downto 0))) * 8));
  end process;

  -- one-shot MMIO pulses in the phase='1' half-cycle
  uart_wr_en <= dmem_we and is_uart_tx and phase_r;
  uart_rd_en <= dmem_re and is_uart_rx and phase_r;

  imem_data <= ram_i_q(63 downto 32) when imem_half_r = '1'
               else ram_i_q(31 downto 0);
  dmem_rdata <= x"000000000000000" & "00" & uart_tx_ready & uart_rx_ready
                  when dmem_mmio_r = "01" else
                x"00000000000000" & uart_rd_data
                  when dmem_mmio_r = "10" else
                std_logic_vector(shift_right(unsigned(ram_d_q),
                  to_integer(unsigned(dmem_off_r)) * 8));

  core : entity work.f64_core_inorder
    generic map (RAM_SIZE_BYTES => 32768, RESET_PC => 0, HART_ID => 0)
    port map (
      clk => clk_core, rst => rst_sys,
      imem_addr => imem_addr, imem_data => imem_data,
      dmem_addr => dmem_addr, dmem_wdata => dmem_wdata,
      dmem_rdata => dmem_rdata, dmem_we => dmem_we,
      dmem_re => dmem_re, dmem_size => dmem_size,
      irq_software => '0', irq_timer => '0', irq_external => '0',
      dbg_pc => dbg_pc, dbg_halted => core_halted,
      dbg_cause => dbg_cause, dbg_reg_addr => "00000",
      dbg_reg_data => dbg_reg_data,
      trace_valid => open, trace_pc => open,
      trace_rd => open, trace_val => open,
      mem_ready_i => '1');

  uart : entity work.tang_uart
    generic map (CLKS_PER_BIT => 434, FIFO_DEPTH => 16)
    port map (
      clk => clk_in, rst => rst_sys,
      wr_en => uart_wr_en, wr_data => dmem_wdata(7 downto 0),
      tx_ready => uart_tx_ready,
      rd_en => uart_rd_en, rd_data => uart_rd_data,
      rx_ready => uart_rx_ready,
      uart_tx => uart_tx, uart_rx => uart_rx);



  sys : process(clk_in)
    variable wa : natural range 0 to 4095;
  begin
    if rising_edge(clk_in) then
      phase_r <= not phase_r;
      -- reset sync + hold
      rst_sync_r <= rst_sync_r(0) & rst_n_in;
      if rst_sync_r(1) = '0' then
        rst_cnt_r <= 0; rst_sys <= '1';
      elsif rst_cnt_r < 15 then
        rst_cnt_r <= rst_cnt_r + 1; rst_sys <= '1';
      else
        rst_sys <= '0';
      end if;
      -- heartbeat 1 Hz
      if hb_cnt_r >= 24999999 then
        hb_cnt_r <= 0; hb_r <= not hb_r;
      else
        hb_cnt_r <= hb_cnt_r + 1;
      end if;
      -- mid core-cycle: sync RAM read/write, exactly once
      if phase_r = '1' then
        for i in 0 to 7 loop  -- byte write-first (PnR WRITE_MODE)
          if dmem_we = '1' and is_ram = '1' and byte_en(i) = '1'
             and dmem_addr(14 downto 3) = imem_addr(14 downto 3) then
            ram_i_q(i*8+7 downto i*8) <= wdata_shift(i*8+7 downto i*8);
          else
            ram_i_q(i*8+7 downto i*8) <=
              ram_i(to_integer(unsigned(imem_addr(14 downto 3))))(i*8+7 downto i*8);
          end if;
        end loop;
        imem_half_r <= imem_addr(2);
        dmem_off_r <= dmem_addr(2 downto 0);
        if is_uart_st = '1' then dmem_mmio_r <= "01";
        elsif is_uart_rx = '1' then dmem_mmio_r <= "10";
        else dmem_mmio_r <= "00"; end if;
        if dmem_we = '1' and is_ram = '1' then
          wa := to_integer(unsigned(dmem_addr(14 downto 3)));
          for i in 0 to 7 loop
            if byte_en(i) = '1' then
              ram_i(wa)(i*8+7 downto i*8) <= wdata_shift(i*8+7 downto i*8);
              case i is
                when 0 => ram_d0(wa) <= wdata_shift(7 downto 0);
                when 1 => ram_d1(wa) <= wdata_shift(15 downto 8);
                when 2 => ram_d2(wa) <= wdata_shift(23 downto 16);
                when 3 => ram_d3(wa) <= wdata_shift(31 downto 24);
                when 4 => ram_d4(wa) <= wdata_shift(39 downto 32);
                when 5 => ram_d5(wa) <= wdata_shift(47 downto 40);
                when 6 => ram_d6(wa) <= wdata_shift(55 downto 48);
                when others => ram_d7(wa) <= wdata_shift(63 downto 56);
              end case;
            end if;
          end loop;
        else
          -- single-port lanes: read only when not writing
          ram_d_q(7 downto 0)   <= ram_d0(to_integer(unsigned(dmem_addr(14 downto 3))));
          ram_d_q(15 downto 8)  <= ram_d1(to_integer(unsigned(dmem_addr(14 downto 3))));
          ram_d_q(23 downto 16) <= ram_d2(to_integer(unsigned(dmem_addr(14 downto 3))));
          ram_d_q(31 downto 24) <= ram_d3(to_integer(unsigned(dmem_addr(14 downto 3))));
          ram_d_q(39 downto 32) <= ram_d4(to_integer(unsigned(dmem_addr(14 downto 3))));
          ram_d_q(47 downto 40) <= ram_d5(to_integer(unsigned(dmem_addr(14 downto 3))));
          ram_d_q(55 downto 48) <= ram_d6(to_integer(unsigned(dmem_addr(14 downto 3))));
          ram_d_q(63 downto 56) <= ram_d7(to_integer(unsigned(dmem_addr(14 downto 3))));
        end if;
      end if;
    end if;
  end process;
end architecture;
