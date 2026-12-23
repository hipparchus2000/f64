-- f64_hdmi_tx: HDMI/DVI video timing + TMDS encode + serialise.
--
-- Assembles the three f64_tmds_encoder channels (blue carries
-- HSYNC/VSYNC control tokens, green, red) behind a programmable
-- raster timing generator and a 10:1 LSB-first serialiser, so
-- the whole transmit logic path can be simulated before a
-- board exists.  Video data period + control period only: no
-- HDMI data islands/TERC4, no audio, no scrambling, no DDC/
-- EDID (DDC pins on the NEO dock are UNKNOWN, docs/
-- TANG-MEGA-BOARD-RESEARCH.md section 8), no HPD handling
-- (K13 proved as HPD-related, direction/polarity unknown).
--
-- Pixel source: pix_x_o/pix_y_o/pix_req_o present the active
-- coordinate; rgb_i (R[23:16] G[15:8] B[7:0]) is sampled on
-- that same pixel-clock edge (combinational framebuffer read
-- or a line buffer in a real integration; the SoC display
-- slice's arbitrated DDR scanout is the eventual source).
-- TMDS symbols appear one pixel clock later (encoder latency).
--
-- Serialiser: ser_clk_i is nominally 10x the pixel clock.
-- Phase alignment between ser_clk and pixel clock, the PLL
-- that makes them, and the differential output standard
-- (LVCMOS33D vs LVDS-style drive -- conflicting Sipeed
-- examples) are board/Gowin-stage items; here the serialiser
-- is plain shift registers emitting bit 0 first, clock channel
-- 1111100000 per pixel period.  On the real part this maps to
-- OSERDES-equivalent + PLL, not necessarily these registers.
--
-- MMIO (12-bit byte offset, 8-byte slots, combinational read):
--   +0x00 CTRL   RW bit0 enable, bit1 vsync irq enable
--   +0x08 STATUS [0]active [1]vsync sticky W1C [2]bad timing
--   +0x10 H_ACTIVE +0x18 H_FRONT +0x20 H_SYNC +0x28 H_BACK
--   +0x30 V_ACTIVE +0x38 V_FRONT +0x40 V_SYNC +0x48 V_BACK
--   +0x50 SYNC_POL bit0 hsync active-high, bit1 vsync act-high
--   +0x58 FRAME_COUNT RO64
-- Timing registers are shadowed and latch at frame start (and
-- on enable), so a mode change never tears a frame.  Reset
-- mode is 1280x720p60 timing (1650x750 totals, sync positive;
-- pixel clock 74.25 MHz is the board PLL's problem).  Raster
-- order per line/frame: active, front porch, sync, back porch.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_hdmi_tx is
  port (
    pix_clk : in std_logic;
    ser_clk : in std_logic;  -- nominally 10x pix_clk
    rst     : in std_logic;  -- synchronous to pix_clk, active high
    mmio_addr_i  : in  std_logic_vector(11 downto 0);
    mmio_wdata_i : in  std_logic_vector(63 downto 0);
    mmio_we_i    : in  std_logic;
    mmio_rdata_o : out std_logic_vector(63 downto 0);
    irq_o        : out std_logic;
    -- Pixel source
    pix_x_o   : out std_logic_vector(15 downto 0);
    pix_y_o   : out std_logic_vector(15 downto 0);
    pix_req_o : out std_logic;
    rgb_i     : in  std_logic_vector(23 downto 0);
    -- Raster status (pixel domain)
    de_o    : out std_logic;
    hsync_o : out std_logic;
    vsync_o : out std_logic;
    -- Parallel TMDS symbols (1-cycle encoder latency)
    tmds_ch0_o : out std_logic_vector(9 downto 0);  -- blue+sync
    tmds_ch1_o : out std_logic_vector(9 downto 0);  -- green
    tmds_ch2_o : out std_logic_vector(9 downto 0);  -- red
    tmds_clk_o : out std_logic_vector(9 downto 0);
    -- Serialised bits, LSB first (ser_clk domain)
    ser_ch0_o, ser_ch1_o, ser_ch2_o, ser_clk_o : out std_logic
  );
end entity f64_hdmi_tx;

architecture rtl of f64_hdmi_tx is
  -- Shadow (MMIO) timing, reset = 720p60.
  signal sh_h_act_r   : unsigned(15 downto 0) := to_unsigned(1280, 16);
  signal sh_h_front_r : unsigned(15 downto 0) := to_unsigned(110, 16);
  signal sh_h_sync_r  : unsigned(15 downto 0) := to_unsigned(40, 16);
  signal sh_h_back_r  : unsigned(15 downto 0) := to_unsigned(220, 16);
  signal sh_v_act_r   : unsigned(15 downto 0) := to_unsigned(720, 16);
  signal sh_v_front_r : unsigned(15 downto 0) := to_unsigned(5, 16);
  signal sh_v_sync_r  : unsigned(15 downto 0) := to_unsigned(5, 16);
  signal sh_v_back_r  : unsigned(15 downto 0) := to_unsigned(20, 16);
  signal sh_pol_r     : unsigned(1 downto 0) := "11";
  signal ctrl_r       : unsigned(1 downto 0) := "00";
  signal vsync_sticky_r : std_logic := '0';
  signal frame_count_r  : unsigned(63 downto 0) := (others => '0');

  -- Active (latched) timing.
  signal h_act_r, h_front_r, h_sync_r, h_back_r :
    unsigned(15 downto 0) := (others => '0');
  signal v_act_r, v_front_r, v_sync_r, v_back_r :
    unsigned(15 downto 0) := (others => '0');
  signal pol_r : unsigned(1 downto 0) := "11";
  signal h_r, v_r : unsigned(15 downto 0) := (others => '0');
  signal running_r : std_logic := '0';

  signal h_total, v_total : unsigned(17 downto 0);
  signal de, hsync_act, vsync_act : std_logic;
  signal hsync_lvl, vsync_lvl : std_logic;
  signal timing_bad : std_logic;

  signal tmds0, tmds1, tmds2 : std_logic_vector(9 downto 0);
  -- Clock channel symbol: bits 0..4 = 1, bits 5..9 = 0.
  constant TMDS_CLK_SYM : std_logic_vector(9 downto 0) :=
    "0000011111";

  -- Serialiser (ser_clk domain).
  signal ser_phase_r : natural range 0 to 9 := 0;
  signal shift0_r, shift1_r, shift2_r, shiftc_r :
    std_logic_vector(9 downto 0) := (others => '0');
begin
  h_total <= resize(h_act_r, 18) + resize(h_front_r, 18)
             + resize(h_sync_r, 18) + resize(h_back_r, 18);
  v_total <= resize(v_act_r, 18) + resize(v_front_r, 18)
             + resize(v_sync_r, 18) + resize(v_back_r, 18);
  timing_bad <= '1' when sh_h_act_r = 0 or sh_h_sync_r = 0
                         or sh_v_act_r = 0 or sh_v_sync_r = 0
                else '0';

  de <= '1' when running_r = '1' and h_r < h_act_r
                 and v_r < v_act_r else '0';
  hsync_act <= '1' when running_r = '1'
    and h_r >= h_act_r + h_front_r
    and h_r < h_act_r + h_front_r + h_sync_r else '0';
  vsync_act <= '1' when running_r = '1'
    and v_r >= v_act_r + v_front_r
    and v_r < v_act_r + v_front_r + v_sync_r else '0';
  hsync_lvl <= hsync_act xor not pol_r(0);
  vsync_lvl <= vsync_act xor not pol_r(1);

  de_o <= de;
  hsync_o <= hsync_lvl;
  vsync_o <= vsync_lvl;
  pix_x_o <= std_logic_vector(h_r);
  pix_y_o <= std_logic_vector(v_r);
  pix_req_o <= de;
  irq_o <= ctrl_r(1) and vsync_sticky_r;
  tmds_ch0_o <= tmds0;
  tmds_ch1_o <= tmds1;
  tmds_ch2_o <= tmds2;
  tmds_clk_o <= TMDS_CLK_SYM;

  enc0 : entity work.f64_tmds_encoder
    port map (clk => pix_clk, rst => rst,
              data_i => rgb_i(7 downto 0), de_i => de,
              ctrl_i => vsync_lvl & hsync_lvl,
              tmds_o => tmds0, valid_o => open,
              disparity_o => open);
  enc1 : entity work.f64_tmds_encoder
    port map (clk => pix_clk, rst => rst,
              data_i => rgb_i(15 downto 8), de_i => de,
              ctrl_i => "00",
              tmds_o => tmds1, valid_o => open,
              disparity_o => open);
  enc2 : entity work.f64_tmds_encoder
    port map (clk => pix_clk, rst => rst,
              data_i => rgb_i(23 downto 16), de_i => de,
              ctrl_i => "00",
              tmds_o => tmds2, valid_o => open,
              disparity_o => open);

  read_mux : process (mmio_addr_i, ctrl_r, running_r,
                      vsync_sticky_r, timing_bad,
                      sh_h_act_r, sh_h_front_r, sh_h_sync_r,
                      sh_h_back_r, sh_v_act_r, sh_v_front_r,
                      sh_v_sync_r, sh_v_back_r, sh_pol_r,
                      frame_count_r)
    variable off : natural;
    variable v   : std_logic_vector(63 downto 0);
  begin
    off := to_integer(unsigned(mmio_addr_i));
    v := (others => '0');
    case off is
      when 16#00# => v(1 downto 0) := std_logic_vector(ctrl_r);
      when 16#08# =>
        v(0) := running_r;
        v(1) := vsync_sticky_r;
        v(2) := timing_bad;
      when 16#10# => v(15 downto 0) :=
                       std_logic_vector(sh_h_act_r);
      when 16#18# => v(15 downto 0) :=
                       std_logic_vector(sh_h_front_r);
      when 16#20# => v(15 downto 0) :=
                       std_logic_vector(sh_h_sync_r);
      when 16#28# => v(15 downto 0) :=
                       std_logic_vector(sh_h_back_r);
      when 16#30# => v(15 downto 0) :=
                       std_logic_vector(sh_v_act_r);
      when 16#38# => v(15 downto 0) :=
                       std_logic_vector(sh_v_front_r);
      when 16#40# => v(15 downto 0) :=
                       std_logic_vector(sh_v_sync_r);
      when 16#48# => v(15 downto 0) :=
                       std_logic_vector(sh_v_back_r);
      when 16#50# => v(1 downto 0) := std_logic_vector(sh_pol_r);
      when 16#58# => v := std_logic_vector(frame_count_r);
      when others => null;
    end case;
    mmio_rdata_o <= v;
  end process read_mux;

  raster : process (pix_clk)
    variable off_v : natural;
    procedure latch_timing is
    begin
      h_act_r <= sh_h_act_r;   h_front_r <= sh_h_front_r;
      h_sync_r <= sh_h_sync_r; h_back_r <= sh_h_back_r;
      v_act_r <= sh_v_act_r;   v_front_r <= sh_v_front_r;
      v_sync_r <= sh_v_sync_r; v_back_r <= sh_v_back_r;
      pol_r <= sh_pol_r;
    end procedure;
  begin
    if rising_edge(pix_clk) then
      if rst = '1' then
        ctrl_r <= "00";
        running_r <= '0';
        h_r <= (others => '0');
        v_r <= (others => '0');
        vsync_sticky_r <= '0';
        frame_count_r <= (others => '0');
        sh_h_act_r <= to_unsigned(1280, 16);
        sh_h_front_r <= to_unsigned(110, 16);
        sh_h_sync_r <= to_unsigned(40, 16);
        sh_h_back_r <= to_unsigned(220, 16);
        sh_v_act_r <= to_unsigned(720, 16);
        sh_v_front_r <= to_unsigned(5, 16);
        sh_v_sync_r <= to_unsigned(5, 16);
        sh_v_back_r <= to_unsigned(20, 16);
        sh_pol_r <= "11";
        h_act_r <= to_unsigned(1280, 16);
        h_front_r <= to_unsigned(110, 16);
        h_sync_r <= to_unsigned(40, 16);
        h_back_r <= to_unsigned(220, 16);
        v_act_r <= to_unsigned(720, 16);
        v_front_r <= to_unsigned(5, 16);
        v_sync_r <= to_unsigned(5, 16);
        v_back_r <= to_unsigned(20, 16);
        pol_r <= "11";
      else
        if mmio_we_i = '1' then
          off_v := to_integer(unsigned(mmio_addr_i));
          case off_v is
            when 16#00# =>
              ctrl_r <= unsigned(mmio_wdata_i(1 downto 0));
              if mmio_wdata_i(0) = '1' and running_r = '0'
                 and timing_bad = '0' then
                latch_timing;
                h_r <= (others => '0');
                v_r <= (others => '0');
                running_r <= '1';
              elsif mmio_wdata_i(0) = '0' then
                running_r <= '0';
                h_r <= (others => '0');
                v_r <= (others => '0');
              end if;
            when 16#08# =>
              if mmio_wdata_i(1) = '1' then
                vsync_sticky_r <= '0';
              end if;
            when 16#10# => sh_h_act_r <=
                             unsigned(mmio_wdata_i(15 downto 0));
            when 16#18# => sh_h_front_r <=
                             unsigned(mmio_wdata_i(15 downto 0));
            when 16#20# => sh_h_sync_r <=
                             unsigned(mmio_wdata_i(15 downto 0));
            when 16#28# => sh_h_back_r <=
                             unsigned(mmio_wdata_i(15 downto 0));
            when 16#30# => sh_v_act_r <=
                             unsigned(mmio_wdata_i(15 downto 0));
            when 16#38# => sh_v_front_r <=
                             unsigned(mmio_wdata_i(15 downto 0));
            when 16#40# => sh_v_sync_r <=
                             unsigned(mmio_wdata_i(15 downto 0));
            when 16#48# => sh_v_back_r <=
                             unsigned(mmio_wdata_i(15 downto 0));
            when 16#50# => sh_pol_r <=
                             unsigned(mmio_wdata_i(1 downto 0));
            when others => null;
          end case;
        end if;

        if running_r = '1' then
          -- Vsync start: sticky + frame count, once per frame.
          if h_r = 0 and v_r = v_act_r + v_front_r then
            vsync_sticky_r <= '1';
            frame_count_r <= frame_count_r + 1;
          end if;
          if resize(h_r, 18) = h_total - 1 then
            h_r <= (others => '0');
            if resize(v_r, 18) = v_total - 1 then
              v_r <= (others => '0');
              latch_timing;  -- mode change at frame boundary
            else
              v_r <= v_r + 1;
            end if;
          else
            h_r <= h_r + 1;
          end if;
        end if;
      end if;
    end if;
  end process raster;

  -- 10:1 serialiser, LSB first.  Loads a fresh symbol every
  -- 10 ser clocks; phase alignment vs pix_clk is the PLL's
  -- job on a board (see header).
  serialiser : process (ser_clk)
  begin
    if rising_edge(ser_clk) then
      if ser_phase_r = 0 then
        shift0_r <= tmds0;
        shift1_r <= tmds1;
        shift2_r <= tmds2;
        shiftc_r <= TMDS_CLK_SYM;
        ser_phase_r <= 1;
      else
        shift0_r <= '0' & shift0_r(9 downto 1);
        shift1_r <= '0' & shift1_r(9 downto 1);
        shift2_r <= '0' & shift2_r(9 downto 1);
        shiftc_r <= '0' & shiftc_r(9 downto 1);
        if ser_phase_r = 9 then
          ser_phase_r <= 0;
        else
          ser_phase_r <= ser_phase_r + 1;
        end if;
      end if;
    end if;
  end process serialiser;
  ser_ch0_o <= shift0_r(0);
  ser_ch1_o <= shift1_r(0);
  ser_ch2_o <= shift2_r(0);
  ser_clk_o <= shiftc_r(0);
end architecture rtl;
