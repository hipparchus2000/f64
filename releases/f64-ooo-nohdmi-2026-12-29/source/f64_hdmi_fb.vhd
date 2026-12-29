-- f64_hdmi_fb: HDMI/DVI framebuffer scanout for Tang Mega 138K bring-up.
--
-- 640x480@~60 timing (800x525 total, negative syncs, VESA 640x480@60
-- porches) from a 25 MHz pixel clock (25.175 MHz nominal; 25 MHz gives
-- 59.52 Hz, accepted by essentially all HDMI/DVI sinks).  The picture
-- is a 320x240x8bpp RGB332 framebuffer in block RAM, scaled x2 in both
-- axes.  320*240 = 76800 bytes = 614400 bits, i.e. about 35 x 18 Kbit
-- BSRAM blocks of the GW5AST-138's 340 (before width-packing losses;
-- expect roughly 35-42 blocks from the mapper).
--
-- Serialiser: plain logic only, no Gowin PLL/OSERDES/ODDR primitives,
-- so GHDL --synth -> Verilog works and there is nothing vendor-specific
-- for Yosys synth_gowin (gw5a) + nextpnr-himbaechel/Apicula or Gowin
-- EDA to reject.  BRAM inference for the framebuffer in the parent
-- flow still needs verifying there (see docs/FIT10-HDMI.md).
-- clk_ser is 10x clk_pix (250 MHz) and each TMDS symbol is shifted out
-- LSB-first on rising edges of clk_ser, one bit per edge.  The shift
-- registers are the only logic on clk_ser (load + shift + output), so
-- 250 MHz is a register-to-pin path, not a datapath.  If fabric timing
-- at 250 MHz ever fails, the fallback is a Gowin OSERDES10 / ODDR at
-- 125 MHz (5x, both edges) behind the same sym_*_o outputs -- that
-- variant is NOT plain logic and is not implemented here.
--
-- Clocking contract (parent/integration, not in this block):
--   clk_pix  25 MHz, clk_ser 250 MHz, phase aligned: every rising
--            edge of clk_pix coincides with a rising edge of clk_ser.
--            A single Gowin PLL from the 50 MHz board clock can make
--            both (e.g. VCO 500 MHz, /20 and /2, or x5 then /10).
--   rst      synchronous, active high, held for several cycles of
--            every clock, released synchronously to clk_pix.  The
--            serialiser phase (bit 0 starts on a clk_pix edge, TMDS
--            clock high for bits 0..4, low for bits 5..9) depends on
--            this; data and TMDS clock are generated from the same
--            phase counter, so they cannot drift apart.
--   fb_wr_clk  CPU/write clock, any phase (dual-port BRAM).  A write
--            is one fb_wr_en cycle with addr/data stable.  There is
--            no readback port and no wait state: writes always land
--            in one cycle.  Addr = y*320 + x, x<320, y<240; addresses
--            >= 76800 are ignored.
--
-- Test pattern: on reset (generic PATTERN_UNTIL_WRITE, default true)
-- a colour-bar pattern with a white border is shown instead of the
-- framebuffer, so HDMI proves itself before the CPU writes anything.
-- The first framebuffer write switches the display to the framebuffer
-- (which is zero/black except where written -- fill it before or
-- expect a mostly black screen).  pattern_i forces the pattern at
-- any time.  Set the generic false to show the framebuffer from reset.
--
-- TMDS encoding reuses rtl/interfaces/f64_tmds_encoder.vhd (three
-- instances: blue carries {vsync,hsync} in blanking, green/red ctrl
-- "00").  This is a DVI stream: no audio, no InfoFrames, no HDCP, no
-- DDC/EDID handling.  Channel order: tmds_data_p(0)=blue,
-- (1)=green, (2)=red.  The _n outputs are the logical complement of
-- _p; on the board these are LVCMOS33D differential pairs (see
-- docs/FIT10-HDMI.md for pins and the constraint-file form, where
-- only the _p port is located, with both balls of the pair).
--
-- Debug outputs (de_o/hsync_o/vsync_o/rgb_o/x_o/y_o/frame_o) describe
-- the pixel entering the TMDS encoders; sym_*_o are the encoder
-- outputs, one clk_pix later, and are what the serialiser sends
-- (loaded on the clk_pix edge that ends their cycle).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_hdmi_fb is
  generic (
    PATTERN_UNTIL_WRITE : boolean := true
  );
  port (
    clk_pix : in std_logic;   -- 25 MHz
    clk_ser : in std_logic;   -- 250 MHz, 10x, phase aligned (see header)
    rst     : in std_logic;   -- synchronous, active high

    -- CPU framebuffer write port (addr = y*320 + x, RGB332 data)
    fb_wr_clk  : in std_logic;
    fb_wr_addr : in std_logic_vector(16 downto 0);
    fb_wr_data : in std_logic_vector(7 downto 0);
    fb_wr_en   : in std_logic;

    pattern_i : in std_logic;  -- force test pattern (sync to clk_pix)

    -- TMDS outputs (LVCMOS33D pairs on the board)
    tmds_clk_p  : out std_logic;
    tmds_clk_n  : out std_logic;
    tmds_data_p : out std_logic_vector(2 downto 0);  -- 2=R 1=G 0=B
    tmds_data_n : out std_logic_vector(2 downto 0);

    -- Debug / integration observability
    de_o    : out std_logic;
    hsync_o : out std_logic;
    vsync_o : out std_logic;
    rgb_o   : out std_logic_vector(23 downto 0);
    x_o     : out std_logic_vector(9 downto 0);
    y_o     : out std_logic_vector(9 downto 0);
    frame_o : out std_logic;  -- 1 clk_pix at pixel (0,0)
    sym_b_o : out std_logic_vector(9 downto 0);
    sym_g_o : out std_logic_vector(9 downto 0);
    sym_r_o : out std_logic_vector(9 downto 0)
  );
end entity f64_hdmi_fb;

architecture rtl of f64_hdmi_fb is
  -- 640x480@60: H 640 + 16 front + 96 sync + 48 back = 800
  --             V 480 + 10 front +  2 sync + 33 back = 525, syncs negative
  constant H_TOTAL : natural := 800;
  constant V_TOTAL : natural := 525;
  constant FB_W    : natural := 320;
  constant FB_H    : natural := 240;
  constant FB_SIZE : natural := FB_W * FB_H;  -- 76800

  signal h_r : unsigned(9 downto 0) := (others => '0');
  signal v_r : unsigned(9 downto 0) := (others => '0');

  -- Stage-1 (delayed to match registered BRAM read) pixel coordinates
  signal x_d    : unsigned(9 downto 0) := (others => '0');
  signal y_d    : unsigned(9 downto 0) := (others => '0');
  signal de_d   : std_logic := '0';
  signal hs_d   : std_logic := '1';
  signal vs_d   : std_logic := '1';
  signal fb_q   : std_logic_vector(7 downto 0) := (others => '0');

  type fb_mem_t is array (0 to FB_SIZE - 1) of std_logic_vector(7 downto 0);
  signal fb_mem : fb_mem_t := (others => (others => '0'));

  signal wr_seen_r   : std_logic := '0';  -- fb_wr_clk domain, sticky
  signal wr_seen_s1  : std_logic := '0';  -- clk_pix synchroniser
  signal wr_seen_s2  : std_logic := '0';
  signal show_pattern : std_logic;

  signal pix332 : std_logic_vector(7 downto 0);
  signal rgb24  : std_logic_vector(23 downto 0);

  signal sym_b, sym_g, sym_r : std_logic_vector(9 downto 0);

  -- Serialiser (clk_ser domain)
  signal ser_cnt_r : unsigned(3 downto 0) := (others => '0');
  signal shift_b_r : std_logic_vector(9 downto 0) := (others => '0');
  signal shift_g_r : std_logic_vector(9 downto 0) := (others => '0');
  signal shift_r_r : std_logic_vector(9 downto 0) := (others => '0');
  signal shift_c_r : std_logic_vector(9 downto 0) := (others => '0');

  function expand332(p : std_logic_vector(7 downto 0))
    return std_logic_vector is
  begin
    -- RRR GGG BB -> replicate high bits into the low bits.
    return p(7 downto 5) & p(7 downto 5) & p(7 downto 6) &
           p(4 downto 2) & p(4 downto 2) & p(4 downto 3) &
           p(1 downto 0) & p(1 downto 0) & p(1 downto 0) & p(1 downto 0);
  end function;

  function pattern332(x : unsigned(9 downto 0); y : unsigned(9 downto 0))
    return std_logic_vector is
    variable fx : unsigned(8 downto 0);
    variable fy : unsigned(8 downto 0);
  begin
    fx := x(9 downto 1);
    fy := y(9 downto 1);
    if fx = 0 or fx = FB_W - 1 or fy = 0 or fy = FB_H - 1 then
      return x"FF";                      -- white border
    end if;
    case fx(8 downto 6) is               -- 64-px (128 screen px) bars
      when "000"  => return x"E0";       -- red
      when "001"  => return x"1C";       -- green
      when "010"  => return x"03";       -- blue
      when "011"  => return x"FC";       -- yellow
      when others => return x"FF";       -- white
    end case;
  end function;
begin
  ------------------------------------------------------------------
  -- Timing counters + BRAM read (clk_pix)
  ------------------------------------------------------------------
  timing : process (clk_pix)
    variable fx   : unsigned(8 downto 0);
    variable fy   : unsigned(8 downto 0);
    variable addr : unsigned(16 downto 0);
  begin
    if rising_edge(clk_pix) then
      if rst = '1' then
        h_r <= (others => '0');
        v_r <= (others => '0');
        x_d <= (others => '0');
        y_d <= (others => '0');
        de_d <= '0';
        hs_d <= '1';
        vs_d <= '1';
        wr_seen_s1 <= '0';
        wr_seen_s2 <= '0';
      else
        -- Advance raster.
        if h_r = H_TOTAL - 1 then
          h_r <= (others => '0');
          if v_r = V_TOTAL - 1 then
            v_r <= (others => '0');
          else
            v_r <= v_r + 1;
          end if;
        else
          h_r <= h_r + 1;
        end if;

        -- Register the pixel the counters currently name, together
        -- with its framebuffer byte, so rgb/de/syncs stay aligned.
        x_d <= h_r;
        y_d <= v_r;
        if h_r < 640 and v_r < 480 then
          de_d <= '1';
        else
          de_d <= '0';
        end if;
        if h_r >= 656 and h_r < 752 then  -- 640+16 .. +96
          hs_d <= '0';
        else
          hs_d <= '1';
        end if;
        if v_r >= 490 and v_r < 492 then  -- 480+10 .. +2
          vs_d <= '0';
        else
          vs_d <= '1';
        end if;

        fx := h_r(9 downto 1);
        fy := v_r(9 downto 1);
        if fx > FB_W - 1 then fx := to_unsigned(FB_W - 1, 9); end if;
        if fy > FB_H - 1 then fy := to_unsigned(FB_H - 1, 9); end if;
        addr := resize(fy & "00000000", 17) + resize(fy & "000000", 17)
                + resize(fx, 17);        -- fy*320 + fx
        fb_q <= fb_mem(to_integer(addr));

        wr_seen_s1 <= wr_seen_r;
        wr_seen_s2 <= wr_seen_s1;
      end if;
    end if;
  end process timing;

  ------------------------------------------------------------------
  -- Framebuffer write port (CPU clock)
  ------------------------------------------------------------------
  fb_write : process (fb_wr_clk)
  begin
    if rising_edge(fb_wr_clk) then
      if rst = '1' then
        wr_seen_r <= '0';
      elsif fb_wr_en = '1' then
        if unsigned(fb_wr_addr) < FB_SIZE then
          fb_mem(to_integer(unsigned(fb_wr_addr))) <= fb_wr_data;
        end if;
        wr_seen_r <= '1';
      end if;
    end if;
  end process fb_write;

  show_pattern <= '1' when pattern_i = '1' or
                  (PATTERN_UNTIL_WRITE and wr_seen_s2 = '0') else '0';
  pix332 <= pattern332(x_d, y_d) when show_pattern = '1' else fb_q;
  rgb24  <= expand332(pix332);

  de_o    <= de_d;
  hsync_o <= hs_d;
  vsync_o <= vs_d;
  rgb_o   <= rgb24;
  x_o     <= std_logic_vector(x_d);
  y_o     <= std_logic_vector(y_d);
  frame_o <= '1' when de_d = '1' and x_d = 0 and y_d = 0 else '0';
  sym_b_o <= sym_b;
  sym_g_o <= sym_g;
  sym_r_o <= sym_r;

  ------------------------------------------------------------------
  -- TMDS encoders (existing block; blue carries the syncs)
  ------------------------------------------------------------------
  enc_b : entity work.f64_tmds_encoder
    port map (clk => clk_pix, rst => rst, data_i => rgb24(7 downto 0),
              de_i => de_d, ctrl_i => vs_d & hs_d,
              tmds_o => sym_b, valid_o => open, disparity_o => open);
  enc_g : entity work.f64_tmds_encoder
    port map (clk => clk_pix, rst => rst, data_i => rgb24(15 downto 8),
              de_i => de_d, ctrl_i => "00",
              tmds_o => sym_g, valid_o => open, disparity_o => open);
  enc_r : entity work.f64_tmds_encoder
    port map (clk => clk_pix, rst => rst, data_i => rgb24(23 downto 16),
              de_i => de_d, ctrl_i => "00",
              tmds_o => sym_r, valid_o => open, disparity_o => open);

  ------------------------------------------------------------------
  -- Serialiser (clk_ser = 10x clk_pix, plain shift registers).
  -- ser_cnt counts 0..9 across one pixel period; the load happens on
  -- the edge where ser_cnt wraps 9->0, which is a clk_pix edge, and
  -- samples the symbol that was stable for the whole preceding pixel
  -- period.  Bit 0 is therefore driven for the first clk_ser period
  -- after that edge, alongside TMDS clock high (bits 0..4).
  ------------------------------------------------------------------
  serialiser : process (clk_ser)
  begin
    if rising_edge(clk_ser) then
      if rst = '1' then
        ser_cnt_r <= (others => '0');
        shift_b_r <= (others => '0');
        shift_g_r <= (others => '0');
        shift_r_r <= (others => '0');
        shift_c_r <= (others => '0');
      elsif ser_cnt_r = 9 then
        ser_cnt_r <= (others => '0');
        shift_b_r <= sym_b;
        shift_g_r <= sym_g;
        shift_r_r <= sym_r;
        shift_c_r <= "0000011111";  -- bit0 first: 5 high, then 5 low
      else
        ser_cnt_r <= ser_cnt_r + 1;
        shift_b_r <= '0' & shift_b_r(9 downto 1);
        shift_g_r <= '0' & shift_g_r(9 downto 1);
        shift_r_r <= '0' & shift_r_r(9 downto 1);
        shift_c_r <= '0' & shift_c_r(9 downto 1);
      end if;
    end if;
  end process serialiser;

  tmds_data_p <= shift_r_r(0) & shift_g_r(0) & shift_b_r(0);
  tmds_data_n <= not (shift_r_r(0) & shift_g_r(0) & shift_b_r(0));
  tmds_clk_p  <= shift_c_r(0);
  tmds_clk_n  <= not shift_c_r(0);
end architecture rtl;
