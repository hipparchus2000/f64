-- f64 Stage 6a/6b/6c SoC slice (simulation): timer/RTC, GPIO, PLIC-like
-- external interrupt controller, boot ROM and (6b) an
-- SD-over-SPI controller, alongside the existing UART (whose RX/TX
-- queue stays in the testbench; only its RX-ready level enters here
-- as PLIC source 1).
--
-- Map and semantics are DECISIONS #17/#19/#20, mirrored by the golden
-- model (golden/f64_model.py soc_register/_soc_read/_soc_write) and
-- decoded for trap purposes in rtl/f64_core.vhd
-- (mmio_load_ok/mmio_store_ok):
--
--   0x10001000 timer   mtime/mtime_freq, msip[0..3], mtimecmp[0..3]
--   0x10002000 GPIO    out/oe/in/irq_mask/irq_status/out_set/out_clear
--   0x10003000 PLIC    priority[0..31], pending, 4 contexts at +0x1000
--                      (enable/threshold/claim-complete, stride 0x40;
--                      sources 1 UART RX, 2 GPIO, 3 SD ready)
--   0x10005000 SD      control(WO)/status(W1C)/lba/irq_enable/
--                      capacity/clk_div + 512-byte buffer at +0x200;
--                      INIT (CMD0/8/55/41/58/16), READ (CMD17),
--                      WRITE (CMD24) on SPI pins, asynchronous:
--                      BUSY while the transfer runs, DONE sticky
--                      (PLIC source 3 when irq_enable), ERROR +
--                      code + last R1 in STATUS.  Writes to
--                      control/lba/clk_div/buffer while BUSY are
--                      ignored.  The golden model completes
--                      commands functionally, so BUSY duration is
--                      timing-dependent like mtime (DECISIONS #19).
--   0x10006000 PS/2    keyboard port +0x000, mouse +0x100, each
--                      DATA(pop/TX)/STATUS/COUNT/IRQ_ENABLE/CONTROL,
--                      16-byte RX FIFO, overflow sticky W1C,
--                      PLIC sources 4/5 = irq_enable & RX-ready
--                      (DECISIONS #20; wire protocol FPGA-stage,
--                      simulation injects bytes on rx_valid/data)
--   0x10007000 DDR stub (DECISIONS #24): STATUS/SIZE/RAM_BASE,
--              read-only discovery, init done at reset in sim;
--              SIZE = RAM_SIZE_BYTES generic (configured RAM)
--   0x10008000 display (DECISIONS #25): CTRL/STATUS(W1C)/FB_BASE/
--              WIDTH/HEIGHT/STRIDE/FORMAT/PERIOD shadow-latched at
--              enable + frame boundary, FRAME_COUNT/FRAME_HASH
--              (FNV-1a/32 of visible bytes) /CAPS read-only;
--              reset mode 1280x720 XRGB8888 disabled, PLIC source
--              6 = irq_enable & vsync.  Scanout reads physical RAM
--              1 byte/clock via fb_addr/fb_data (TB multiport; FPGA
--              = arbitrated DDR channel, TMDS is FPGA-stage).
--              Not D-cache coherent: software cache-cleans the FB.
--   0x10009000 Ethernet MAC (DECISIONS #27): PIO packet windows
--              (TX +0x800 RW, RX +0x1000 RO, 2048 B each; span
--              0x1800), CTRL(enable reset 1/promisc)/STATUS(W1C
--              tx_done+error)/IRQ_ENABLE(rx/tx/error)/MAC_LO/HI/
--              TX_LEN/TX_GO(WO)/RX_LEN/RX_ACK(WO)/LINK/CAPS/
--              counters; PLIC source 7.  Buffers hold frame
--              without FCS (14..1514, TX pads to 60, FCS appended/
--              verified+stripped in hardware); peer byte stream
--              eth_rx_*/eth_tx_* (valid+last, 1 byte/clock; RMII/
--              MII pins + PHY are FPGA-stage).  TX streams
--              asynchronously: TX_BUSY duration timing-dependent
--              like SD BUSY, completion state exact.
--   0x1000B000 audio I2S/PCM (DECISIONS #28): standalone PCM
--              controller (not HDMI audio), 2048-byte circular
--              TX buffer window +0x800, COMMIT frame count,
--              TOTAL frames (0=continuous), RATE (48k default)/
--              FORMAT (S16 stereo default, S16/U8 mono/stereo)/
--              WATERMARK latched at CTRL.enable start, 1 frame/
--              clock out aud_* (valid+data+len), silence+underrun
--              counter on empty, done/underrun/error W1C, PLIC
--              source 8 = low|done|underrun|error enabled.
--   0x1000C000 inference accelerator (DECISIONS #35): int8 matmul
--              engine (rtl/inference) as a DMA master; device regs
--              A/B/C/M/K/N/CFG below +0x80, common accel tail at
--              +0x80 (CAPS/RING_BASE/RING_SIZE/RING_HEAD/
--              RING_TAIL doorbell/COMPLETED/ERRORS), 64-byte
--              command-ring descriptors in RAM, PLIC source 9 =
--              irq_enable & (done|error) stickies W1C.
--   0x1000D000 blitter (DECISIONS #35): XRGB8888 fill/copy/alpha
--              engine (rtl/blitter), same tail/ring pattern, PLIC
--              source 10.  Both engines + both ring fetchers share
--              one 32-bit DMA word port (dma_*) through a
--              round-robin arbiter, grant held to ack; DMA is
--              physical RAM, not D-cache coherent (software
--              CACHE-cleans inputs/descriptors, invalidates
--              outputs/completions, as for scanout #25).  Jobs are
--              validated whole before any DMA write; invalid
--              direct starts and descriptors error-complete with
--              a code in STATUS[15:8] / completion word, ring
--              advances.  Golden model completes functionally at
--              the start/doorbell store, so BUSY/head-while-running
--              are timing-dependent (SD contract #19); completion
--              state, counters, writeback and RAM results exact.
--   0x20000000 boot ROM (moved #24; Stage 6f #26): generated image
--              (rtl/f64_bootrom_pkg.vhd, identical bytes to the
--              golden model), reset vector at base, header v2 at
--              +0x08, RAM-size field +0x48 = RAM_SIZE_BYTES generic;
--              loads read the image (zero past its end), stores
--              fault in the core, fetch via rom_fetch_* port
--
-- Registers are 8-byte slots; the core only drives this bus for a
-- committed MMIO access (serialised at commit, never speculative),
-- with bus_we/bus_re asserted for exactly that one cycle.  Reads are
-- combinational (the core captures bus_rdata at the closing edge);
-- writes and the PLIC claim gateway update at that same edge, so a
-- claim load returns the claimed ID and closes the gateway exactly
-- once.  Four harts/contexts are shaped in the map; per-hart irq
-- vectors drive all four harts, legacy pins are hart 0.
--
-- INCLUDE_PERIPH=false is the minimal-SoC fit configuration
-- (fit3, 24 Dec 2026, docs/GOWIN-OOM.md): SD/PS2/display/
-- Ethernet/audio state and buffers are omitted -- their pages
-- read zero (CAPS absent where a CAPS register exists), writes
-- are ignored, PLIC sources 4..8 never pend, and the pins are
-- inactive.  Timer/GPIO/PLIC/DDR-stub/boot-ROM stay.  The one
-- exception is the SD page: the boot ROM does not probe a CAPS
-- register there (SD has none), it issues INIT and waits in WFI
-- for the PLIC source-3 DONE level, so a reads-zero/ignore-
-- writes SD page would hang boot forever.  Minimal SD therefore
-- keeps a 3-bit absent-device stub (irq_enable/done/error): any
-- CONTROL command error-completes immediately (DONE+ERROR,
-- BUSY=0), which is exactly the boot ROM's "no valid image (1)"
-- fallback, and STATUS W1C still clears done/error.
--
-- mtime ticks at MTIME_FREQ_HZ (10 MHz) via a Bresenham
-- prescaler from CLK_FREQ_HZ, matching the reported frequency
-- (not frozen by sstatus.CFREEZE, a core-counter freeze).  In
-- the golden model it ticks per retired instruction, so exact
-- mtime values are timing-dependent and are not compared
-- across model/RTL; expiry and compare registers are.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.f64_bootrom_pkg.all;

entity f64_soc is
  generic (
    SD_BLOCKS : natural := 1024;  -- modelled card capacity (512B blocks);
                                -- CAPACITY reads this after INIT, in
                                -- place of a CSD parse (DECISIONS #19)
    RAM_SIZE_BYTES : natural := 262144; -- configured RAM (#24);
                                -- DDR SIZE / boot-ROM +0x48 report it
    CLK_FREQ_HZ : natural := 100_000_000; -- clk rate; mtime
                                -- prescaled to MTIME_FREQ_HZ
    INCLUDE_ACCEL : boolean := true; -- false: inference/blitter
                                -- engines omitted (board fit trial);
                                -- CAPS=0, jobs error-complete code 6
    INCLUDE_PERIPH : boolean := true -- false: minimal SoC (fit3);
                                -- SD/PS2/display/eth/audio omitted,
                                -- see header; default full SoC
  );
  port (
    clk : in std_logic;
    rst : in std_logic;                      -- synchronous, active high
    -- committed-MMIO bus from the core (via the SoC/testbench mux)
    bus_addr  : in std_logic_vector(63 downto 0);
    bus_wdata : in std_logic_vector(63 downto 0);
    bus_we    : in std_logic;
    bus_re    : in std_logic;
    bus_size  : in std_logic_vector(3 downto 0);   -- 1, 2, 4 or 8 bytes
    bus_rdata : out std_logic_vector(63 downto 0);
    bus_hit   : out std_logic;   -- addr decodes to a register here
    -- interrupt sources/pins
    uart_rx_ready : in std_logic;            -- PLIC source 1 (level)
    irq_software  : out std_logic;           -- msip[0]
    irq_timer     : out std_logic;           -- mtime >= mtimecmp[0]
    irq_external  : out std_logic;           -- PLIC context 0 candidate
    -- per-hart vectors for quad top (hart h = bit h); legacy
    -- pins above remain hart 0 for the single-core TB.
    irq_software_harts : out std_logic_vector(3 downto 0);
    irq_timer_harts    : out std_logic_vector(3 downto 0);
    irq_external_harts : out std_logic_vector(3 downto 0);
    -- GPIO pins
    gpio_in  : in std_logic_vector(31 downto 0);
    gpio_out : out std_logic_vector(31 downto 0);
    gpio_oe  : out std_logic_vector(31 downto 0);
    -- SD SPI pins (mode 0, MSB first; card model is in the TB)
    sd_cs_n : out std_logic;
    sd_sck  : out std_logic;
    sd_mosi : out std_logic;
    sd_miso : in std_logic;
    -- PS/2 byte injection (TB/device model) + host TX capture
    ps2_kbd_rx_data  : in std_logic_vector(7 downto 0);
    ps2_kbd_rx_valid : in std_logic;
    ps2_mouse_rx_data  : in std_logic_vector(7 downto 0);
    ps2_mouse_rx_valid : in std_logic;
    ps2_kbd_tx_data  : out std_logic_vector(7 downto 0);
    ps2_kbd_tx_valid : out std_logic;
    ps2_mouse_tx_data  : out std_logic_vector(7 downto 0);
    ps2_mouse_tx_valid : out std_logic;
    -- display scanout read port (DECISIONS #25)
    fb_addr : out std_logic_vector(63 downto 0);
    fb_data : in  std_logic_vector(7 downto 0);
    -- boot-ROM fetch read port (DECISIONS #26): combinational
    -- 4 little-endian bytes at rom_fetch_addr (TB muxes it into
    -- the core imem path for addresses in the ROM window)
    rom_fetch_addr : in  std_logic_vector(63 downto 0);
    rom_fetch_data : out std_logic_vector(31 downto 0);
    -- Ethernet peer byte stream (DECISIONS #27): RX frame incl.
    -- FCS in, TX frame incl. FCS out, valid+last, 1 byte/clock
    eth_link_up  : in std_logic;
    eth_rx_data  : in std_logic_vector(7 downto 0);
    eth_rx_valid : in std_logic;
    eth_rx_last  : in std_logic;
    eth_tx_data  : out std_logic_vector(7 downto 0);
    eth_tx_valid : out std_logic;
    eth_tx_last  : out std_logic;
    -- Audio PCM frame stream (DECISIONS #28): 1 frame/clock,
    -- low aud_len bytes of aud_data are the frame (I2S pins +
    -- codec are FPGA-stage; TB peer captures exact bytes)
    aud_data  : out std_logic_vector(31 downto 0);
    aud_valid : out std_logic;
    aud_len   : out std_logic_vector(2 downto 0);
    -- Accelerator DMA word port (DECISIONS #35): one granted
    -- 32-bit physical-RAM transfer at a time; dma_rdata is the
    -- combinational word at dma_addr, dma_ack is the registered
    -- dma_req from the RAM side (TB multiport in simulation,
    -- arbitrated DDR channel on FPGA).  Writes land on the ack
    -- edge (and idempotently on any earlier req edge).
    dma_addr  : out std_logic_vector(63 downto 0);
    dma_wdata : out std_logic_vector(31 downto 0);
    dma_we    : out std_logic;
    dma_req   : out std_logic;
    dma_rdata : in  std_logic_vector(31 downto 0);
    dma_ack   : in  std_logic
  );
end entity f64_soc;

architecture rtl of f64_soc is

  subtype u64 is unsigned(63 downto 0);
  subtype u32 is unsigned(31 downto 0);
  type u64_arr4 is array (0 to 3) of u64;
  type u32_arr4 is array (0 to 3) of u32;
  type pri_arr is array (0 to 31) of unsigned(2 downto 0);
  type thr_arr4 is array (0 to 3) of unsigned(2 downto 0);
  type claimed_arr is array (0 to 31) of integer range -1 to 3;
  type cand_arr4 is array (0 to 3) of integer range 0 to 31;

  constant TIMER_BASE   : u64 := x"0000000010001000";
  constant GPIO_BASE    : u64 := x"0000000010002000";
  constant PLIC_BASE    : u64 := x"0000000010003000";
  constant SD_BASE      : u64 := x"0000000010005000";
  constant PS2_BASE     : u64 := x"0000000010006000";
  constant DDR_BASE     : u64 := x"0000000010007000";
  constant DISP_BASE    : u64 := x"0000000010008000";
  constant ETH_BASE     : u64 := x"0000000010009000";
  constant AUDIO_BASE   : u64 := x"000000001000B000";
  constant INF_BASE   : u64 := x"000000001000C000";
  constant BLIT_BASE  : u64 := x"000000001000D000";
  constant BOOTROM_BASE : u64 := x"0000000020000000";
  constant MTIME_FREQ_HZ : u64 := to_unsigned(10_000_000, 64);

  -- Area cut 29 Dec 2026: pre-splice the RAM-size header field
  -- into a local constant image at elaboration time, so the 12
  -- byte lanes (4 fetch + 8 data) are plain constant-ROM lookups
  -- with no per-lane variable barrel shifter (bootrom_byte).
  -- Bit-identical contents to bootrom_byte(off, RAM_SIZE_BYTES).
  function make_rom_image return bootrom_t is
    variable img : bootrom_t := BOOTROM_IMAGE;
    variable rs  : unsigned(63 downto 0) :=
      to_unsigned(RAM_SIZE_BYTES, 64);
  begin
    for i in 0 to 7 loop
      img(16#48# + i) := rs(i * 8 + 7 downto i * 8);
    end loop;
    return img;
  end function;
  constant ROM_IMAGE : bootrom_t := make_rom_image;
  function rom_byte(off : natural) return unsigned is
  begin
    if off < BOOTROM_IMAGE_SIZE then
      return ROM_IMAGE(off);
    else
      return x"00";
    end if;
  end function;

  signal mtime_r    : u64 := (others => '0');
  signal mtime_acc_r : natural := 0;
  signal msip_r     : std_logic_vector(3 downto 0) := (others => '0');
  signal mtimecmp_r : u64_arr4 := (others => (others => '1'));
  signal gpio_out_r : u32 := (others => '0');
  signal gpio_oe_r  : u32 := (others => '0');
  signal gpio_mask_r : u32 := (others => '0');
  signal pri_r      : pri_arr := (others => (others => '0'));
  signal enable_r   : u32_arr4 := (others => (others => '0'));
  signal thr_r      : thr_arr4 := (others => (others => '0'));
  signal claimed_r  : claimed_arr := (others => -1);
  -- Claim candidates computed combinationally; the synchronous
  -- process uses them to close the gateway on a claim load.
  signal cand_r     : cand_arr4 := (others => 0);

  -- Stage 6b SD controller state (DECISIONS #19).  SD_BYTE is the
  -- SPI byte engine (2*(clk_div+1) cycles per bit, MOSI set while
  -- SCK low, MISO sampled at the end of the SCK-high phase); the
  -- other states are the command sequencer, one byte at a time via
  -- sd_ret_r / sd_rx_valid_r.
  type sd_state_t is (SD_IDLE, SD_BYTE, SD_INIT_CLOCKS, SD_DISPATCH,
                      SD_CMD_SEND, SD_CMD_R1, SD_CMD_EXTRA, SD_CMD_EVAL,
                      SD_GAP, SD_READ_TOKEN, SD_READ_DATA, SD_READ_CRC,
                      SD_WRITE_GAP, SD_WRITE_TOKEN, SD_WRITE_DATA,
                      SD_WRITE_CRC, SD_WRITE_RESP, SD_WRITE_BUSY,
                      SD_END, SD_FINISH);
  -- Fit4: buffer depth follows INCLUDE_PERIPH so minimal SoC
  -- cannot elaborate SD/Ethernet/audio RAM at all (fit3 log still
  -- extracted all three despite runtime gating).  Accesses stay
  -- under INCLUDE_PERIPH branches; absent pages read zero.
  function periph_depth(n : natural) return natural is
  begin
    if INCLUDE_PERIPH then return n; else return 1; end if;
  end function;
  type sd_buf_t is array (0 to periph_depth(512) - 1)
    of unsigned(7 downto 0);

  signal sd_state_r    : sd_state_t := SD_IDLE;
  signal sd_ret_r      : sd_state_t := SD_IDLE;
  signal sd_gap_ret_r  : sd_state_t := SD_IDLE;
  signal sd_rx_valid_r : std_logic := '0';
  signal sd_tx_r       : unsigned(7 downto 0) := (others => '1');
  signal sd_rx_r       : unsigned(7 downto 0) := (others => '1');
  signal sd_bit_r      : natural range 0 to 8 := 0;
  signal sd_phase_r    : std_logic := '0';   -- 0 SCK low, 1 SCK high
  signal sd_divcnt_r   : natural := 0;
  signal sd_cs_r       : std_logic := '1';
  signal sd_sck_r      : std_logic := '0';
  signal sd_mosi_r     : std_logic := '1';
  signal sd_cmd_r      : unsigned(7 downto 0) := (others => '0');
  signal sd_step_r     : natural range 0 to 7 := 0;
  signal sd_attempt_r  : natural range 0 to 127 := 0;
  signal sd_spi_cmd_r  : unsigned(7 downto 0) := (others => '0');
  signal sd_spi_arg_r  : u32 := (others => '0');
  signal sd_extra_n_r  : natural range 0 to 4 := 0;
  signal sd_extra_val_r : u32 := (others => '0');
  signal sd_idx_r      : natural range 0 to 8192 := 0;
  signal sd_count_r    : natural range 0 to 8192 := 0;
  signal sd_crc_r      : unsigned(15 downto 0) := (others => '0');
  signal sd_crc_rx_r   : unsigned(15 downto 0) := (others => '0');
  signal sd_lba_r      : u32 := (others => '0');
  signal sd_lba_snap_r : u32 := (others => '0');
  signal sd_irq_en_r   : u32 := (others => '0');
  signal sd_clk_div_r  : u32 := (others => '0');
  signal sd_ready_r    : std_logic := '0';
  signal sd_done_r     : std_logic := '0';
  signal sd_error_r    : std_logic := '0';
  signal sd_err_r      : unsigned(7 downto 0) := (others => '0');
  signal sd_r1_r       : unsigned(7 downto 0) := (others => '1');
  signal sd_last_cmd_r : unsigned(7 downto 0) := (others => '0');
  signal sd_buf_r      : sd_buf_t := (others => (others => '0'));
  -- Stage 6c PS/2 FIFOs (DECISIONS #20): 2 ports x 16 bytes.
  type ps2_fifo_t is array (0 to 1, 0 to 15) of unsigned(7 downto 0);
  type ps2_cnt_t is array (0 to 1) of natural range 0 to 16;
  signal ps2_fifo_r : ps2_fifo_t := (others => (others => (others => '0')));
  signal ps2_head_r : ps2_cnt_t := (others => 0);
  signal ps2_tail_r : ps2_cnt_t := (others => 0);
  signal ps2_cnt_r  : ps2_cnt_t := (others => 0);
  signal ps2_ovf_r  : std_logic_vector(1 downto 0) := (others => '0');
  signal ps2_irq_en_r : std_logic_vector(1 downto 0) := (others => '0');
  signal ps2_en_r   : std_logic_vector(1 downto 0) := (others => '1');
  signal ps2_tx_data_r : ps2_fifo_t := (others => (others => (others => '0')));
  signal ps2_tx_valid_r : std_logic_vector(1 downto 0) := (others => '0');
  -- Stage 6e display (DECISIONS #25): shadow config + latched
  -- scanout state.  Reset mode 1280x720 XRGB8888, FB at 16 MiB.
  signal disp_ctrl_r   : u32 := (others => '0');
  signal disp_fb_r     : u64 := x"0000000001000000";
  signal disp_width_r  : u32 := to_unsigned(1280, 32);
  signal disp_height_r : u32 := to_unsigned(720, 32);
  signal disp_stride_r : u32 := to_unsigned(5120, 32);
  signal disp_format_r : u32 := (others => '0');
  signal disp_period_r : u32 := (others => '0');  -- 0 = auto
  signal disp_count_r  : u64 := (others => '0');
  signal disp_hash_r   : u32 := (others => '0');
  signal disp_vsync_r  : std_logic := '0';
  signal disp_error_r  : std_logic := '0';
  signal disp_active_r : std_logic := '0';
  signal disp_lat_fb_r     : u64 := (others => '0');
  signal disp_lat_row_r    : u32 := (others => '0');
  signal disp_lat_stride_r : u32 := (others => '0');
  signal disp_lat_vis_r    : u32 := (others => '0');
  signal disp_lat_period_r : u32 := (others => '0');
  signal disp_tick_r   : u32 := (others => '0');
  signal disp_scan_r   : u32 := (others => '0');
  signal disp_row_r    : u32 := (others => '0');
  signal disp_col_r    : u32 := (others => '0');
  signal disp_hash_work_r : u32 := x"811C9DC5";  -- FNV-1a offset
  -- Stage 6g Ethernet MAC (DECISIONS #27): PIO windows + streamer.
  type eth_buf_t is array (0 to periph_depth(2048) - 1)
    of unsigned(7 downto 0);
  signal eth_ctrl_r    : u32 := to_unsigned(1, 32);  -- enable
  signal eth_irq_en_r  : u32 := (others => '0');
  signal eth_mac_r     : unsigned(47 downto 0) := x"010000346602";
  signal eth_tx_len_r  : u32 := (others => '0');
  signal eth_rx_len_r  : u32 := (others => '0');
  signal eth_rx_ready_r : std_logic := '0';
  signal eth_tx_done_r : std_logic := '0';
  signal eth_error_r   : std_logic := '0';
  signal eth_tx_buf_r  : eth_buf_t := (others => (others => '0'));
  signal eth_rx_buf_r  : eth_buf_t := (others => (others => '0'));
  signal eth_tx_frames_r, eth_rx_frames_r : u32 := (others => '0');
  signal eth_tx_errors_r, eth_rx_errors_r : u32 := (others => '0');
  signal eth_rx_filtered_r, eth_rx_overflow_r : u32 := (others => '0');
  -- TX streamer: idx over padded frame then 4 FCS bytes.
  signal eth_tx_busy_r : std_logic := '0';
  signal eth_tx_idx_r  : natural range 0 to 2048 := 0;
  signal eth_tx_wire_r : natural range 0 to 1514 := 0;  -- padded len
  signal eth_tx_crc_r  : u32 := (others => '1');
  signal eth_tx_data_r : unsigned(7 downto 0) := (others => '0');
  signal eth_tx_valid_r, eth_tx_last_r : std_logic := '0';
  -- RX accumulator: drop latched at frame start (occupied/
  -- disabled/link-down), buffer untouched for dropped frames.
  signal eth_rx_active_r, eth_rx_drop_r : std_logic := '0';
  signal eth_rx_count_r : natural range 0 to 4095 := 0;
  signal eth_rx_crc_r   : u32 := (others => '1');
  -- Destination MAC captured as the first six bytes arrive, so
  -- the accept/filter check does not need six fixed reads from
  -- eth_rx_buf_r. Those reads stopped Gowin extracting the RX
  -- buffer as RAM (16,384 DFF, 24 Dec 2026); semantics identical
  -- for every frame that can pass the >=64-byte length check.
  signal eth_rx_dst_r   : unsigned(47 downto 0) := (others => '0');
  -- Stage 6h audio (DECISIONS #28): circular PCM FIFO in window.
  type aud_buf_t is array (0 to periph_depth(2048) - 1)
    of unsigned(7 downto 0);
  signal aud_irq_en_r  : u32 := (others => '0');
  signal aud_rate_r    : u32 := to_unsigned(48000, 32);
  signal aud_format_r  : u32 := (others => '0');  -- S16 stereo
  signal aud_total_r   : u32 := (others => '0');  -- 0 = continuous
  signal aud_wm_r      : u32 := to_unsigned(64, 32);
  signal aud_buf_r     : aud_buf_t := (others => (others => '0'));
  signal aud_level_r   : natural range 0 to 2048 := 0;
  signal aud_head_r    : natural range 0 to 2047 := 0;
  signal aud_tail_r    : natural range 0 to 2047 := 0;
  signal aud_running_r : std_logic := '0';
  signal aud_done_r, aud_underrun_r, aud_error_r : std_logic := '0';
  signal aud_played_r, aud_underruns_r, aud_errors_r : u32
    := (others => '0');
  signal aud_lat_format_r : u32 := (others => '0');
  signal aud_lat_total_r  : u32 := (others => '0');
  signal aud_lat_wm_r     : u32 := to_unsigned(64, 32);
  signal aud_remain_r     : u32 := (others => '0');
  signal aud_data_r  : unsigned(31 downto 0) := (others => '0');
  signal aud_valid_r : std_logic := '0';
  signal aud_len_r   : unsigned(2 downto 0) := (others => '0');

  -- Stage 8a/8b accelerators (DECISIONS #35): device 0 = inference,
  -- 1 = blitter.  Shadow MMIO registers here; the standalone engine
  -- entities are loaded from staging registers per job (direct regs
  -- or a fetched ring descriptor), so one sequencer shape serves
  -- both and the engines stay shared with rtl/quad unchanged.
  type acc_state_t is (ACC_IDLE, ACC_FETCH, ACC_DECODE, ACC_LOAD,
                       ACC_START, ACC_RUN, ACC_COMPLETE);
  type acc_state_arr is array (0 to 1) of acc_state_t;
  type u64_arr2 is array (0 to 1) of u64;
  type u32_arr2 is array (0 to 1) of u32;
  type u8_arr2 is array (0 to 1) of unsigned(7 downto 0);
  type nat_arr2 is array (0 to 1) of natural;
  function accel_depth(n : natural) return natural is
  begin
    if INCLUDE_ACCEL then return n; else return 1; end if;
  end function;
  type acc_regs_t is array (0 to 1, 0 to accel_depth(16) - 1)
    of u64;
  type acc_desc_t is array (0 to 1, 0 to accel_depth(8) - 1)
    of u64;
  signal acc_state_r : acc_state_arr := (others => ACC_IDLE);
  signal acc_ctrl_r  : u32_arr2 := (others => (others => '0'));
  signal acc_done_r  : std_logic_vector(1 downto 0) := "00";
  signal acc_error_r : std_logic_vector(1 downto 0) := "00";
  signal acc_err_r   : u8_arr2 := (others => (others => '0'));
  signal acc_regs_r  : acc_regs_t := (others => (others => (others => '0')));
  signal acc_stage_r : acc_regs_t := (others => (others => (others => '0')));
  signal acc_desc_r  : acc_desc_t := (others => (others => (others => '0')));
  signal acc_ring_base_r : u64_arr2 := (others => (others => '0'));
  signal acc_ring_size_r : u32_arr2 := (others => (others => '0'));
  signal acc_head_r  : u32_arr2 := (others => (others => '0'));
  signal acc_tail_r  : u32_arr2 := (others => (others => '0'));
  signal acc_completed_r : u64_arr2 := (others => (others => '0'));
  signal acc_errors_r    : u64_arr2 := (others => (others => '0'));
  signal acc_kick_r  : std_logic_vector(1 downto 0) := "00";
  signal acc_job_ring_r : std_logic_vector(1 downto 0) := "00";
  signal acc_job_err_r  : u8_arr2 := (others => (others => '0'));
  signal acc_idx_r   : nat_arr2 := (others => 0);
  -- Engine register buses + DMA client signals (client i = engine i,
  -- client 2+i = ring fetcher/completion writer of device i).
  signal eng_reg_addr_r  : u32_arr2 := (others => (others => '0'));
  signal eng_reg_wdata_r : u64_arr2 := (others => (others => '0'));
  signal eng_reg_we_r    : std_logic_vector(1 downto 0) := "00";
  signal eng_reg_rdata   : u64_arr2;
  signal eng_mem_addr    : u32_arr2;
  signal eng_mem_wdata   : u32_arr2;
  signal eng_mem_req     : std_logic_vector(1 downto 0);
  signal eng_mem_we      : std_logic_vector(1 downto 0);
  signal eng_irq         : std_logic_vector(1 downto 0);
  signal eng_busy        : std_logic_vector(1 downto 0);
  signal eng_done        : std_logic_vector(1 downto 0);
  signal ring_req_r      : std_logic_vector(1 downto 0) := "00";
  signal ring_we_r       : std_logic_vector(1 downto 0) := "00";
  signal ring_addr_r     : u64_arr2 := (others => (others => '0'));
  signal ring_wdata_r    : u32_arr2 := (others => (others => '0'));
  -- DMA arbiter: round-robin over 4 clients, grant held to ack.
  signal dma_grant_r : integer range -1 to 3 := -1;
  signal dma_last_r  : integer range 0 to 3 := 3;
  signal dma_client_req : std_logic_vector(3 downto 0);
  signal eng_mem_ack    : std_logic_vector(1 downto 0);
  signal ring_ack       : std_logic_vector(1 downto 0);

  -- Whole-job validation (DECISIONS #35), mirrored in the golden
  -- model _accel_validate: 0 ok, 1 dims/mode/shift, 2 addr range/
  -- align, 5 stride.  (3 = bad descriptor op, 4 = ring config,
  -- decided by the sequencer.)
  function inf_err(a, b, c : u64; m, k, n, shift : natural;
                   ram : natural) return natural is
  begin
    if m = 0 or k = 0 or n = 0 or shift > 31 then return 1; end if;
    if c(1 downto 0) /= "00"
       or a + resize(to_unsigned(m, 64) * to_unsigned(k, 64), 64)
            > to_unsigned(ram, 64)
       or b + resize(to_unsigned(k, 64) * to_unsigned(n, 64), 64)
            > to_unsigned(ram, 64)
       or c + resize(to_unsigned(m, 64) * to_unsigned(n, 64) * 4, 64)
            > to_unsigned(ram, 64) then
      return 2;
    end if;
    return 0;
  end function;
  function blit_err(src, dst : u64; sstride, dstride, w, h, mode
                    : natural; ram : natural) return natural is
    variable dst_len, src_len : u64;
  begin
    if mode > 2 or w = 0 or h = 0 then return 1; end if;
    if dstride < w or (mode /= 0 and sstride < w) then
      return 5;
    end if;
    dst_len := resize((to_unsigned(h - 1, 64)
                       * to_unsigned(dstride, 64)
                       + to_unsigned(w, 64)) * 4, 64);
    if dst(1 downto 0) /= "00"
       or dst + dst_len > to_unsigned(ram, 64) then
      return 2;
    end if;
    if mode /= 0 then
      src_len := resize((to_unsigned(h - 1, 64)
                         * to_unsigned(sstride, 64)
                         + to_unsigned(w, 64)) * 4, 64);
      if src(1 downto 0) /= "00"
         or src + src_len > to_unsigned(ram, 64) then
        return 2;
      end if;
    end if;
    return 0;
  end function;
  function ring_cfg_ok(base : u64; size : u32; ram : natural)
    return boolean is
  begin
    return (size = 2 or size = 4 or size = 8 or size = 16
            or size = 32 or size = 64 or size = 128 or size = 256)
       and base(5 downto 0) = "000000"
       and base + resize(size * 64, 64) <= to_unsigned(ram, 64);
  end function;

  -- SD command CRC7 (poly x^7+x^3+1) over the 5 command bytes.
  function sd_crc7(cmd : unsigned(7 downto 0); arg : u32)
    return unsigned is
    variable data : unsigned(39 downto 0);
    variable crc  : unsigned(6 downto 0) := (others => '0');
    variable inv  : std_logic;
  begin
    data := (x"40" or cmd) & arg;
    for i in 39 downto 0 loop
      inv := data(i) xor crc(6);
      crc := crc(5 downto 0) & '0';
      if inv = '1' then
        crc := crc xor "0001001";
      end if;
    end loop;
    return crc;
  end function;

  -- SD data CRC16-CCITT (poly 0x1021, init 0), one byte at a time.
  function sd_crc16(crc : unsigned(15 downto 0);
                    byte_v : unsigned(7 downto 0))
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

  -- Ethernet FCS CRC-32/ISO-HDLC, one byte (reflected poly
  -- 0xEDB88320, init/xorout all-ones; FCS sent low byte first;
  -- residue over frame+FCS after xorout is 0x2144DF1C).
  function eth_crc32(crc : u32; byte_v : unsigned(7 downto 0))
    return u32 is
    variable c : u32 := crc xor resize(byte_v, 32);
  begin
    for i in 0 to 7 loop
      if c(0) = '1' then
        c := shift_right(c, 1) xor x"EDB88320";
      else
        c := shift_right(c, 1);
      end if;
    end loop;
    return c;
  end function;

  -- Display mode validity (DECISIONS #25), mirroring the golden
  -- model _disp_mode_valid: format 0 XRGB8888 / 1 RGB565, size and
  -- stride bounds, 8-aligned FB wholly inside configured RAM.
  function disp_valid(fb : u64; w, h, stride, fmt : u32;
                      ram : natural) return boolean is
    variable bpp : natural;
    variable row : natural;
    variable end_v : u64;
  begin
    if fmt > 1 or w < 16 or w > 1920 or h < 16 or h > 1200 then
      return false;
    end if;
    if fmt = 0 then bpp := 4; else bpp := 2; end if;
    row := to_integer(w) * bpp;
    if stride < to_unsigned(row, 32) or stride > 16384 then
      return false;
    end if;
    if fb(2 downto 0) /= "000" then return false; end if;
    end_v := fb + resize(stride * (h - 1), 64)
             + to_unsigned(row, 64);
    return end_v <= to_unsigned(ram, 64);
  end function;

  -- Audio format frame bytes / validity (DECISIONS #28), mirroring
  -- the golden model: formats 0..3 = 4/2/2/1 bytes, rate in set,
  -- watermark within capacity.
  function aud_frame_bytes(fmt : u32) return natural is
  begin
    case to_integer(fmt) is
      when 0 => return 4;
      when 1 | 2 => return 2;
      when 3 => return 1;
      when others => return 4;
    end case;
  end function;

  function aud_cfg_valid(rate, fmt, wm : u32) return boolean is
  begin
    if fmt > 3 then return false; end if;
    if wm > to_unsigned(2048 / aud_frame_bytes(fmt), 32) then
      return false;
    end if;
    return rate = 8000 or rate = 11025 or rate = 16000
        or rate = 22050 or rate = 32000 or rate = 44100
        or rate = 48000 or rate = 88200 or rate = 96000;
  end function;

  function reg_slot(addr : u64; base : u64; lo : natural; hi : natural)
    return boolean is
    variable off : u64;
  begin
    if addr < base then return false; end if;
    off := addr - base;
    return off >= to_unsigned(lo, 64) and off <= to_unsigned(hi, 64)
       and off(2 downto 0) = "000";
  end function;

  -- Byte-merge a store of `size` bytes into a 64/32-bit register.
  function merge64(old_v : u64; wdata : u64; size : natural) return u64 is
    variable r : u64 := old_v;
  begin
    for i in 0 to 7 loop
      if i < size then
        r(i * 8 + 7 downto i * 8) := wdata(i * 8 + 7 downto i * 8);
      end if;
    end loop;
    return r;
  end function;

  function merge32(old_v : u32; wdata : u64; size : natural) return u32 is
    variable r : u32 := old_v;
  begin
    for i in 0 to 3 loop
      if i < size then
        r(i * 8 + 7 downto i * 8) := wdata(i * 8 + 7 downto i * 8);
      end if;
    end loop;
    return r;
  end function;

  function masked64(wdata : u64; size : natural) return u64 is
    variable r : u64 := (others => '0');
  begin
    for i in 0 to 7 loop
      if i < size then
        r(i * 8 + 7 downto i * 8) := wdata(i * 8 + 7 downto i * 8);
      end if;
    end loop;
    return r;
  end function;

begin

  gpio_out <= std_logic_vector(gpio_out_r);
  gpio_oe  <= std_logic_vector(gpio_oe_r);
  -- Peripheral pins inactive in the minimal SoC, so synthesis
  -- has no reason to keep the omitted state alive.
  sd_cs_n <= sd_cs_r when INCLUDE_PERIPH else '1';
  sd_sck  <= sd_sck_r when INCLUDE_PERIPH else '0';
  sd_mosi <= sd_mosi_r when INCLUDE_PERIPH else '1';
  ps2_kbd_tx_data <= std_logic_vector(ps2_tx_data_r(0, 0))
                     when INCLUDE_PERIPH else (others => '0');
  ps2_mouse_tx_data <= std_logic_vector(ps2_tx_data_r(1, 0))
                       when INCLUDE_PERIPH else (others => '0');
  ps2_kbd_tx_valid <= ps2_tx_valid_r(0) when INCLUDE_PERIPH else '0';
  ps2_mouse_tx_valid <= ps2_tx_valid_r(1)
                        when INCLUDE_PERIPH else '0';
  eth_tx_data <= std_logic_vector(eth_tx_data_r)
                 when INCLUDE_PERIPH else (others => '0');
  eth_tx_valid <= eth_tx_valid_r when INCLUDE_PERIPH else '0';
  eth_tx_last <= eth_tx_last_r when INCLUDE_PERIPH else '0';
  aud_data <= std_logic_vector(aud_data_r)
              when INCLUDE_PERIPH else (others => '0');
  aud_valid <= aud_valid_r when INCLUDE_PERIPH else '0';
  aud_len <= std_logic_vector(aud_len_r)
             when INCLUDE_PERIPH else (others => '0');
  fb_addr <= std_logic_vector(disp_lat_fb_r
             + resize(disp_row_r * disp_lat_stride_r, 64)
             + resize(disp_col_r, 64))
             when INCLUDE_PERIPH else (others => '0');
  irq_software <= msip_r(0);
  irq_timer <= '1' when mtime_r >= mtimecmp_r(0) else '0';
  irq_software_harts <= msip_r;
  gen_timer_harts : for h in 0 to 3 generate
    irq_timer_harts(h) <= '1' when mtime_r >= mtimecmp_r(h)
                          else '0';
  end generate;

  -- Accelerator engines (DECISIONS #35): standalone entities,
  -- register-loaded per job by the sequencer below; their DMA word
  -- ports are clients 0/1 of the shared arbiter, ring fetchers 2/3.
  gen_accel : if INCLUDE_ACCEL generate
  inf_engine : entity work.f64_inference
    port map (
      clk => clk, rst => rst,
      reg_addr => eng_reg_addr_r(0)(5 downto 0),
      reg_wdata => eng_reg_wdata_r(0), reg_we => eng_reg_we_r(0),
      reg_rdata => eng_reg_rdata(0),
      mem_addr => eng_mem_addr(0), mem_req => eng_mem_req(0),
      mem_we => eng_mem_we(0), mem_wdata => eng_mem_wdata(0),
      mem_rdata => unsigned(dma_rdata), mem_ack => eng_mem_ack(0),
      irq => eng_irq(0), busy_o => eng_busy(0), done_o => eng_done(0));
  blit_engine : entity work.f64_blitter
    port map (
      clk => clk, rst => rst,
      reg_addr => eng_reg_addr_r(1)(5 downto 0),
      reg_wdata => eng_reg_wdata_r(1), reg_we => eng_reg_we_r(1),
      reg_rdata => eng_reg_rdata(1),
      mem_addr => eng_mem_addr(1), mem_req => eng_mem_req(1),
      mem_we => eng_mem_we(1), mem_wdata => eng_mem_wdata(1),
      mem_rdata => unsigned(dma_rdata), mem_ack => eng_mem_ack(1),
      irq => eng_irq(1), busy_o => eng_busy(1), done_o => eng_done(1));
  else generate
    eng_reg_rdata <= (others => (others => '0'));
    eng_mem_addr  <= (others => (others => '0'));
    eng_mem_wdata <= (others => (others => '0'));
    eng_mem_req   <= "00";
    eng_mem_we    <= "00";
    eng_irq       <= "00";
    eng_busy      <= "00";
    eng_done      <= "00";
  end generate;

  dma_client_req <= ring_req_r(1) & ring_req_r(0)
                    & eng_mem_req(1) & eng_mem_req(0);
  eng_mem_ack(0) <= dma_ack when dma_grant_r = 0 else '0';
  eng_mem_ack(1) <= dma_ack when dma_grant_r = 1 else '0';
  ring_ack(0) <= dma_ack when dma_grant_r = 2 else '0';
  ring_ack(1) <= dma_ack when dma_grant_r = 3 else '0';
  dma_mux : process(all)
  begin
    dma_req <= '0'; dma_we <= '0';
    dma_addr <= (others => '0'); dma_wdata <= (others => '0');
    case dma_grant_r is
      when 0 | 1 =>
        dma_req <= eng_mem_req(dma_grant_r);
        dma_we <= eng_mem_we(dma_grant_r);
        dma_addr <= std_logic_vector(
          resize(eng_mem_addr(dma_grant_r), 64));
        dma_wdata <= std_logic_vector(eng_mem_wdata(dma_grant_r));
      when 2 | 3 =>
        dma_req <= ring_req_r(dma_grant_r - 2);
        dma_we <= ring_we_r(dma_grant_r - 2);
        dma_addr <= std_logic_vector(ring_addr_r(dma_grant_r - 2));
        dma_wdata <= std_logic_vector(ring_wdata_r(dma_grant_r - 2));
      when others => null;
    end case;
  end process dma_mux;

  -- Boot-ROM fetch port (#26): 4 bytes at the fetch address.
  rom_fetch : process(all)
    variable off : integer;
  begin
    rom_fetch_data <= (others => '0');
    -- Narrow decode: window is 0x20000000..0x2000FFFF exactly.
    if rom_fetch_addr(63 downto 16) = x"000000002000" then
      off := to_integer(unsigned(rom_fetch_addr(15 downto 0)));
      for i in 0 to 3 loop
        rom_fetch_data(i * 8 + 7 downto i * 8) <=
          std_logic_vector(rom_byte(off + i));
      end loop;
    end if;
  end process;

  -- Combinational read decode + PLIC pending/candidate/irq_external.
  comb : process(all)
    variable addr    : u64;
    variable pins_v  : u32;
    variable status_v : u32;
    variable pending_v : u32;
    variable cand_v  : cand_arr4;
    variable best_pri : integer;
    variable rdata_v : u64;
    variable hit_v   : boolean;
    variable ctx_v   : integer;
    variable disp_status_v : u32;
    variable eth_status_v : u32;
    variable aud_status_v : u32;
    variable acc_dev_v : integer;
    variable acc_off_v : integer;
    variable acc_st_v  : u32;
  begin
    addr := unsigned(bus_addr);
    pins_v := (gpio_out_r and gpio_oe_r)
              or (unsigned(gpio_in) and not gpio_oe_r);
    status_v := pins_v and gpio_mask_r;

    -- Level sources: 1 = UART RX-ready, 2 = GPIO IRQ, 3 = SD ready
    -- (irq_enable & DONE, DECISIONS #19); 4..31 reserved.
    pending_v := (others => '0');
    if uart_rx_ready = '1' and claimed_r(1) = -1 then
      pending_v(1) := '1';
    end if;
    if status_v /= 0 and claimed_r(2) = -1 then
      pending_v(2) := '1';
    end if;
    if sd_irq_en_r(0) = '1' and sd_done_r = '1'
       and claimed_r(3) = -1 then
      pending_v(3) := '1';
    end if;
    if INCLUDE_PERIPH and ps2_irq_en_r(0) = '1' and ps2_cnt_r(0) > 0
       and claimed_r(4) = -1 then
      pending_v(4) := '1';
    end if;
    if INCLUDE_PERIPH and ps2_irq_en_r(1) = '1' and ps2_cnt_r(1) > 0
       and claimed_r(5) = -1 then
      pending_v(5) := '1';
    end if;
    if INCLUDE_PERIPH and disp_ctrl_r(1) = '1' and disp_vsync_r = '1'
       and claimed_r(6) = -1 then
      pending_v(6) := '1';
    end if;
    if INCLUDE_PERIPH
       and ((eth_irq_en_r(0) = '1' and eth_rx_ready_r = '1')
        or (eth_irq_en_r(1) = '1' and eth_tx_done_r = '1')
        or (eth_irq_en_r(2) = '1' and eth_error_r = '1'))
       and claimed_r(7) = -1 then
      pending_v(7) := '1';
    end if;
    if INCLUDE_PERIPH
       and ((aud_irq_en_r(0) = '1' and aud_running_r = '1'
         and aud_level_r <= to_integer(aud_lat_wm_r))
        or (aud_irq_en_r(1) = '1' and aud_done_r = '1')
        or (aud_irq_en_r(2) = '1' and aud_underrun_r = '1')
        or (aud_irq_en_r(3) = '1' and aud_error_r = '1'))
       and claimed_r(8) = -1 then
      pending_v(8) := '1';
    end if;
    if acc_ctrl_r(0)(0) = '1'
       and (acc_done_r(0) = '1' or acc_error_r(0) = '1')
       and claimed_r(9) = -1 then
      pending_v(9) := '1';               -- inference (#35)
    end if;
    if acc_ctrl_r(1)(0) = '1'
       and (acc_done_r(1) = '1' or acc_error_r(1) = '1')
       and claimed_r(10) = -1 then
      pending_v(10) := '1';              -- blitter (#35)
    end if;

    -- Claim candidate per context: highest priority above threshold
    -- among pending+enabled, ties to the lowest ID, priority 0 never.
    for c in 0 to 3 loop
      cand_v(c) := 0;
      best_pri := to_integer(thr_r(c));
      for src in 1 to 31 loop
        if pending_v(src) = '1' and enable_r(c)(src) = '1'
           and to_integer(pri_r(src)) > best_pri then
          cand_v(c) := src;
          best_pri := to_integer(pri_r(src));
        end if;
      end loop;
    end loop;
    cand_r <= cand_v;
    if cand_v(0) /= 0 then irq_external <= '1';
    else irq_external <= '0'; end if;
    for c in 0 to 3 loop
      if cand_v(c) /= 0 then irq_external_harts(c) <= '1';
      else irq_external_harts(c) <= '0'; end if;
    end loop;

    rdata_v := (others => '0');
    hit_v := true;
    if addr(63 downto 16) = x"000000002000" then
      -- Boot ROM (#26): 8 image bytes at addr, zero past the
      -- image, RAM-size header field pre-spliced (ROM_IMAGE).
      for i in 0 to 7 loop
        rdata_v(i * 8 + 7 downto i * 8) := rom_byte(
          to_integer(addr(15 downto 0)) + i);
      end loop;
    elsif reg_slot(addr, DDR_BASE, 16#00#, 16#10#) then
      case to_integer(addr - DDR_BASE) is
        when 16#00# => rdata_v := to_unsigned(16#103#, 64);  -- status
        when 16#08# => rdata_v := to_unsigned(RAM_SIZE_BYTES, 64);
        when others => rdata_v := (others => '0');      -- RAM base
      end case;
    elsif addr = TIMER_BASE then
      rdata_v := mtime_r;
    elsif addr = TIMER_BASE + 8 then
      rdata_v := MTIME_FREQ_HZ;
    elsif reg_slot(addr, TIMER_BASE, 16#10#, 16#28#) then
      if msip_r(to_integer(addr - TIMER_BASE - 16#10#) / 8) = '1' then
        rdata_v := to_unsigned(1, 64);
      end if;
    elsif reg_slot(addr, TIMER_BASE, 16#40#, 16#58#) then
      rdata_v := mtimecmp_r(to_integer(addr - TIMER_BASE - 16#40#) / 8);
    elsif addr = GPIO_BASE then
      rdata_v := resize(gpio_out_r, 64);
    elsif addr = GPIO_BASE + 8 then
      rdata_v := resize(gpio_oe_r, 64);
    elsif addr = GPIO_BASE + 16#10# then
      rdata_v := resize(pins_v, 64);
    elsif addr = GPIO_BASE + 16#18# then
      rdata_v := resize(gpio_mask_r, 64);
    elsif addr = GPIO_BASE + 16#20# then
      rdata_v := resize(status_v, 64);
    elsif addr = GPIO_BASE + 16#28# or addr = GPIO_BASE + 16#30# then
      rdata_v := (others => '0');        -- write-only; loads fault in core
    elsif reg_slot(addr, PLIC_BASE, 0, 16#F8#) then
      rdata_v := resize(pri_r(to_integer(addr - PLIC_BASE) / 8), 64);
    elsif addr = PLIC_BASE + 16#100# then
      rdata_v := resize(pending_v, 64);
    elsif reg_slot(addr, PLIC_BASE + 16#1000#, 0, 16#F0#) then
      ctx_v := to_integer(addr - PLIC_BASE - 16#1000#) / 16#40#;
      case addr(5 downto 0) is
        when "000000" => rdata_v := resize(enable_r(ctx_v), 64);
        when "001000" => rdata_v := resize(thr_r(ctx_v), 64);
        when "010000" => rdata_v := to_unsigned(cand_v(ctx_v), 64);
        when others   => hit_v := false;
      end case;
    elsif INCLUDE_PERIPH and addr = SD_BASE then
      rdata_v := (others => '0');        -- write-only; loads fault
    elsif addr = SD_BASE + 16#08# then   -- STATUS
      rdata_v := (others => '0');
      if sd_state_r /= SD_IDLE then rdata_v(0) := '1'; end if;  -- BUSY
      rdata_v(1) := sd_done_r;
      rdata_v(2) := sd_error_r;
      rdata_v(3) := sd_ready_r;
      rdata_v(4) := sd_ready_r;          -- CCS (block-addressed)
      rdata_v(15 downto 8) := sd_err_r;
      rdata_v(23 downto 16) := sd_r1_r;
      rdata_v(31 downto 24) := sd_last_cmd_r;
    elsif INCLUDE_PERIPH and addr = SD_BASE + 16#10# then
      rdata_v := resize(sd_lba_r, 64);
    elsif addr = SD_BASE + 16#18# then   -- kept: absent-SD stub
      rdata_v := resize(sd_irq_en_r, 64);
    elsif INCLUDE_PERIPH and addr = SD_BASE + 16#20# then
      -- CAPACITY (0 until INIT; 0 = no card in minimal SoC)
      if sd_ready_r = '1' then
        rdata_v := to_unsigned(SD_BLOCKS, 64);
      end if;
    elsif INCLUDE_PERIPH and addr = SD_BASE + 16#28# then
      rdata_v := resize(sd_clk_div_r, 64);
    elsif INCLUDE_PERIPH and addr >= SD_BASE + 16#200#
          and addr < SD_BASE + 16#400# then
      ctx_v := to_integer(addr - SD_BASE - 16#200#);
      for i in 0 to 7 loop
        if ctx_v + i < 512 then
          rdata_v(i * 8 + 7 downto i * 8) := sd_buf_r(ctx_v + i);
        end if;
      end loop;
    elsif INCLUDE_PERIPH
          and (addr = PS2_BASE or addr = PS2_BASE + 16#100#) then
      ctx_v := 0; if addr = PS2_BASE + 16#100# then ctx_v := 1; end if;
      if ps2_cnt_r(ctx_v) > 0 then
        rdata_v := resize(ps2_fifo_r(ctx_v, ps2_head_r(ctx_v) mod 16), 64);
      end if;
    elsif INCLUDE_PERIPH
          and (addr = PS2_BASE + 8 or addr = PS2_BASE + 16#108#) then
      ctx_v := 0; if addr = PS2_BASE + 16#108# then ctx_v := 1; end if;
      rdata_v := to_unsigned(2, 64);
      if ps2_cnt_r(ctx_v) > 0 then rdata_v(0) := '1'; end if;
      rdata_v(2) := ps2_ovf_r(ctx_v);
    elsif INCLUDE_PERIPH and (addr = PS2_BASE + 16#10#
          or addr = PS2_BASE + 16#110#) then
      ctx_v := 0; if addr = PS2_BASE + 16#110# then ctx_v := 1; end if;
      rdata_v := to_unsigned(ps2_cnt_r(ctx_v), 64);
    elsif INCLUDE_PERIPH and (addr = PS2_BASE + 16#18#
          or addr = PS2_BASE + 16#118#) then
      ctx_v := 0; if addr = PS2_BASE + 16#118# then ctx_v := 1; end if;
      if ps2_irq_en_r(ctx_v) = '1' then rdata_v := to_unsigned(1, 64); end if;
    elsif INCLUDE_PERIPH and (addr = PS2_BASE + 16#20#
          or addr = PS2_BASE + 16#120#) then
      ctx_v := 0; if addr = PS2_BASE + 16#120# then ctx_v := 1; end if;
      if ps2_en_r(ctx_v) = '1' then rdata_v := to_unsigned(1, 64); end if;
    elsif INCLUDE_PERIPH and reg_slot(addr, DISP_BASE, 16#00#, 16#50#) then
      disp_status_v := (others => '0');
      disp_status_v(0) := disp_active_r;
      disp_status_v(1) := disp_vsync_r;
      if disp_valid(disp_fb_r, disp_width_r, disp_height_r,
                    disp_stride_r, disp_format_r, RAM_SIZE_BYTES) then
        disp_status_v(2) := '1';
      end if;
      disp_status_v(3) := disp_error_r;
      case to_integer(addr - DISP_BASE) is
        when 16#00# => rdata_v := resize(disp_ctrl_r, 64);
        when 16#08# => rdata_v := resize(disp_status_v, 64);
        when 16#10# => rdata_v := disp_fb_r;
        when 16#18# => rdata_v := resize(disp_width_r, 64);
        when 16#20# => rdata_v := resize(disp_height_r, 64);
        when 16#28# => rdata_v := resize(disp_stride_r, 64);
        when 16#30# => rdata_v := resize(disp_format_r, 64);
        when 16#38# => rdata_v := resize(disp_period_r, 64);
        when 16#40# => rdata_v := disp_count_r;
        when 16#48# => rdata_v := resize(disp_hash_r, 64);
        when others => rdata_v := x"000304B007800001";  -- CAPS
      end case;
    elsif INCLUDE_PERIPH and reg_slot(addr, ETH_BASE, 16#00#, 16#80#) then
      eth_status_v := (others => '0');
      eth_status_v(0) := eth_link_up;
      eth_status_v(1) := eth_tx_busy_r;
      eth_status_v(2) := eth_rx_ready_r;
      eth_status_v(3) := eth_tx_done_r;
      eth_status_v(4) := eth_error_r;
      case to_integer(addr - ETH_BASE) is
        when 16#00# => rdata_v := resize(eth_ctrl_r, 64);
        when 16#08# => rdata_v := resize(eth_status_v, 64);
        when 16#10# => rdata_v := resize(eth_irq_en_r, 64);
        when 16#18# => rdata_v := resize(eth_mac_r(31 downto 0), 64);
        when 16#20# => rdata_v := resize(eth_mac_r(47 downto 32), 64);
        when 16#28# => rdata_v := resize(eth_tx_len_r, 64);
        when 16#38# => rdata_v := resize(eth_rx_len_r, 64);
        when 16#48# =>                       -- LINK
          if eth_link_up = '1' then
            rdata_v := to_unsigned(16#640003#, 64);
          end if;
        when 16#50# => rdata_v := x"0001080005EA0001";  -- CAPS
        when 16#58# => rdata_v := resize(eth_tx_frames_r, 64);
        when 16#60# => rdata_v := resize(eth_rx_frames_r, 64);
        when 16#68# => rdata_v := resize(eth_tx_errors_r, 64);
        when 16#70# => rdata_v := resize(eth_rx_errors_r, 64);
        when 16#78# => rdata_v := resize(eth_rx_filtered_r, 64);
        when 16#80# => rdata_v := resize(eth_rx_overflow_r, 64);
        when others => rdata_v := (others => '0');  -- TX_GO/RX_ACK WO
      end case;
    elsif INCLUDE_PERIPH and addr >= ETH_BASE + 16#800#
          and addr < ETH_BASE + 16#1000# then
      ctx_v := to_integer(addr - ETH_BASE - 16#800#);
      for i in 0 to 7 loop
        if ctx_v + i < 2048 then
          rdata_v(i * 8 + 7 downto i * 8) := eth_tx_buf_r(ctx_v + i);
        end if;
      end loop;
    elsif INCLUDE_PERIPH and addr >= ETH_BASE + 16#1000#
          and addr < ETH_BASE + 16#1800# then
      ctx_v := to_integer(addr - ETH_BASE - 16#1000#);
      for i in 0 to 7 loop
        if ctx_v + i < 2048 then
          rdata_v(i * 8 + 7 downto i * 8) := eth_rx_buf_r(ctx_v + i);
        end if;
      end loop;
    elsif INCLUDE_PERIPH
          and reg_slot(addr, AUDIO_BASE, 16#00#, 16#70#) then
      aud_status_v := (others => '0');
      aud_status_v(0) := aud_running_r;
      if aud_running_r = '1'
         and aud_level_r <= to_integer(aud_lat_wm_r) then
        aud_status_v(1) := '1';                    -- low
      end if;
      aud_status_v(2) := aud_done_r;
      aud_status_v(3) := aud_underrun_r;
      aud_status_v(4) := aud_error_r;
      if aud_cfg_valid(aud_rate_r, aud_format_r, aud_wm_r) then
        aud_status_v(5) := '1';
      end if;
      case to_integer(addr - AUDIO_BASE) is
        when 16#00# =>
          if aud_running_r = '1' then
            rdata_v := to_unsigned(1, 64);
          end if;
        when 16#08# => rdata_v := resize(aud_status_v, 64);
        when 16#10# => rdata_v := resize(aud_irq_en_r, 64);
        when 16#18# => rdata_v := resize(aud_rate_r, 64);
        when 16#20# => rdata_v := resize(aud_format_r, 64);
        when 16#28# => rdata_v := resize(aud_total_r, 64);
        when 16#38# => rdata_v := to_unsigned(aud_level_r, 64);
        when 16#40# => rdata_v := resize(aud_wm_r, 64);
        when 16#48# => rdata_v := x"0001000F08000001";  -- CAPS
        when 16#50# => rdata_v := resize(aud_played_r, 64);
        when 16#58# => rdata_v := resize(aud_underruns_r, 64);
        when 16#60# => rdata_v := resize(aud_errors_r, 64);
        when 16#68# => rdata_v := to_unsigned(aud_head_r, 64);
        when 16#70# => rdata_v := to_unsigned(aud_tail_r, 64);
        when others => rdata_v := (others => '0');  -- COMMIT WO
      end case;
    elsif INCLUDE_PERIPH and addr >= AUDIO_BASE + 16#800#
          and addr < AUDIO_BASE + 16#1000# then
      ctx_v := to_integer(addr - AUDIO_BASE - 16#800#);
      for i in 0 to 7 loop
        if ctx_v + i < 2048 then
          rdata_v(i * 8 + 7 downto i * 8) := aud_buf_r(ctx_v + i);
        end if;
      end loop;
    elsif (reg_slot(addr, INF_BASE, 0, 16#40#)
           or reg_slot(addr, INF_BASE + 16#80#, 0, 16#30#)
           or reg_slot(addr, BLIT_BASE, 0, 16#48#)
           or reg_slot(addr, BLIT_BASE + 16#80#, 0, 16#30#)) then
      -- Accelerators (#35): device regs + common tail.
      if addr >= BLIT_BASE then
        acc_dev_v := 1; acc_off_v := to_integer(addr - BLIT_BASE);
      else
        acc_dev_v := 0; acc_off_v := to_integer(addr - INF_BASE);
      end if;
      acc_st_v := (others => '0');
      acc_st_v(0) := acc_done_r(acc_dev_v);
      if acc_state_r(acc_dev_v) /= ACC_IDLE then
        acc_st_v(1) := '1';              -- busy
      end if;
      acc_st_v(2) := acc_error_r(acc_dev_v);
      if acc_head_r(acc_dev_v) /= acc_tail_r(acc_dev_v) then
        acc_st_v(3) := '1';              -- ring nonempty
      end if;
      acc_st_v(15 downto 8) := acc_err_r(acc_dev_v);
      case acc_off_v is
        when 16#00# => rdata_v := resize(acc_ctrl_r(acc_dev_v), 64);
        when 16#08# => rdata_v := resize(acc_st_v, 64);
        when 16#80# =>
          if INCLUDE_ACCEL then
            rdata_v := x"0100004000010001";  -- CAPS
          else
            rdata_v := (others => '0');     -- absent
          end if;
        when 16#88# => rdata_v := acc_ring_base_r(acc_dev_v);
        when 16#90# => rdata_v := resize(acc_ring_size_r(acc_dev_v), 64);
        when 16#98# => rdata_v := resize(acc_head_r(acc_dev_v), 64);
        when 16#A0# => rdata_v := resize(acc_tail_r(acc_dev_v), 64);
        when 16#A8# => rdata_v := acc_completed_r(acc_dev_v);
        when 16#B0# => rdata_v := acc_errors_r(acc_dev_v);
        when others =>
          if INCLUDE_ACCEL then
            rdata_v := acc_regs_r(acc_dev_v, acc_off_v / 8);
          else
            rdata_v := (others => '0');  -- absent device
          end if;
      end case;
    else
      hit_v := false;
    end if;

    bus_rdata <= std_logic_vector(rdata_v);
    if hit_v then bus_hit <= '1'; else bus_hit <= '0'; end if;
  end process comb;

  -- Accelerator sequencer + DMA arbiter (DECISIONS #35).  Owns the
  -- accel shadow registers/ring state (the main seq process never
  -- drives them); bus writes apply first, then FSM completion, so
  -- a same-cycle W1C loses to a finishing job.  Config/ring-config
  -- writes while a job runs are ignored (golden model is never
  -- busy; software waits for done/head, SD contract #19).
  gen_acc_seq : if INCLUDE_ACCEL generate
  acc_seq : process(clk)
    variable addr    : u64;
    variable wdata   : u64;
    variable size    : natural;
    variable dev_v   : integer;
    variable off_v   : integer;
    variable err_v   : natural;
    variable new_ctrl_v : u32;
    variable tail_v  : u32;
    variable started_v : std_logic_vector(1 downto 0);
    variable kick_set_v : std_logic_vector(1 downto 0);
    variable last_v  : natural;
  begin
    if rising_edge(clk) then
      if rst = '1' then
        acc_state_r <= (others => ACC_IDLE);
        acc_ctrl_r <= (others => (others => '0'));
        acc_done_r <= "00"; acc_error_r <= "00";
        acc_err_r <= (others => (others => '0'));
        acc_regs_r <= (others => (others => (others => '0')));
        acc_ring_base_r <= (others => (others => '0'));
        acc_ring_size_r <= (others => (others => '0'));
        acc_head_r <= (others => (others => '0'));
        acc_tail_r <= (others => (others => '0'));
        acc_completed_r <= (others => (others => '0'));
        acc_errors_r <= (others => (others => '0'));
        acc_kick_r <= "00"; acc_job_ring_r <= "00";
        acc_job_err_r <= (others => (others => '0'));
        acc_idx_r <= (others => 0);
        eng_reg_we_r <= "00";
        ring_req_r <= "00"; ring_we_r <= "00";
        dma_grant_r <= -1; dma_last_r <= 3;
      else
        -- DMA arbiter: round-robin, grant held until ack (or the
        -- client withdraws req, e.g. engine req still asserted in
        -- its DONE cycle after the final ack -- holding the grant
        -- then would deadlock: dma_req low, ack never comes).
        if dma_grant_r /= -1 then
          if dma_ack = '1'
             or dma_client_req(dma_grant_r) = '0' then
            dma_last_r <= dma_grant_r;
            dma_grant_r <= -1;
          end if;
        else
          for d in 1 to 4 loop
            if dma_client_req((dma_last_r + d) mod 4) = '1' then
              dma_grant_r <= (dma_last_r + d) mod 4;
              exit;
            end if;
          end loop;
        end if;
        eng_reg_we_r <= "00";
        started_v := "00";
        kick_set_v := "00";

        -- Bus writes to the accelerator pages.  Guarded by
        -- INCLUDE_ACCEL (fit slice, 24 Dec 2026): with the engines
        -- absent (CAPS reads 0) the shadow/ring state below would
        -- otherwise still synthesise ~5,120 DFFs of acc_regs/
        -- acc_stage/acc_desc.  Absent-device pages now ignore
        -- writes and read back zero; DMA arbiter above is kept.
        addr := unsigned(bus_addr);
        wdata := unsigned(bus_wdata);
        size := to_integer(unsigned(bus_size));
        if INCLUDE_ACCEL and bus_we = '1'
           and ((addr >= INF_BASE and addr < INF_BASE + 16#1000#)
                or (addr >= BLIT_BASE
                    and addr < BLIT_BASE + 16#1000#)) then
          if addr >= BLIT_BASE then
            dev_v := 1; off_v := to_integer(addr - BLIT_BASE);
          else
            dev_v := 0; off_v := to_integer(addr - INF_BASE);
          end if;
          case off_v is
            when 16#00# =>              -- CTRL
              new_ctrl_v := merge32(acc_ctrl_r(dev_v), wdata, size)
                            and x"00000005";  -- irq_en | ring_en
              if acc_state_r(dev_v) /= ACC_IDLE then
                new_ctrl_v(2) := acc_ctrl_r(dev_v)(2);
              end if;
              acc_ctrl_r(dev_v) <= new_ctrl_v;
              if acc_state_r(dev_v) = ACC_IDLE then
                if acc_ctrl_r(dev_v)(2) = '1'
                   and new_ctrl_v(2) = '0' then
                  acc_head_r(dev_v) <= (others => '0');
                  acc_tail_r(dev_v) <= (others => '0');
                  acc_kick_r(dev_v) <= '0';
                elsif acc_ctrl_r(dev_v)(2) = '0'
                      and new_ctrl_v(2) = '1' then
                  acc_kick_r(dev_v) <= '1';
                  kick_set_v(dev_v) := '1';
                end if;
                if masked64(wdata, size)(1) = '1' then  -- start
                  if dev_v = 0 then
                    err_v := inf_err(
                      acc_regs_r(0, 2), acc_regs_r(0, 3),
                      acc_regs_r(0, 4),
                      to_integer(acc_regs_r(0, 5)(15 downto 0)),
                      to_integer(acc_regs_r(0, 6)(15 downto 0)),
                      to_integer(acc_regs_r(0, 7)(15 downto 0)),
                      to_integer(acc_regs_r(0, 8)(7 downto 0)),
                      RAM_SIZE_BYTES);
                  else
                    err_v := blit_err(
                      acc_regs_r(1, 2), acc_regs_r(1, 3),
                      to_integer(acc_regs_r(1, 4)(15 downto 0)),
                      to_integer(acc_regs_r(1, 5)(15 downto 0)),
                      to_integer(acc_regs_r(1, 6)(15 downto 0)),
                      to_integer(acc_regs_r(1, 7)(15 downto 0)),
                      to_integer(acc_regs_r(1, 8)(1 downto 0)),
                      RAM_SIZE_BYTES);
                  end if;
                  if not INCLUDE_ACCEL then err_v := 6; end if;
                  if err_v /= 0 then
                    acc_done_r(dev_v) <= '1';
                    acc_error_r(dev_v) <= '1';
                    acc_err_r(dev_v) <= to_unsigned(err_v, 8);
                    acc_completed_r(dev_v)
                      <= acc_completed_r(dev_v) + 1;
                    acc_errors_r(dev_v) <= acc_errors_r(dev_v) + 1;
                  else
                    for i in 2 to 9 loop
                      acc_stage_r(dev_v, i)
                        <= acc_regs_r(dev_v, i);
                    end loop;
                    acc_job_ring_r(dev_v) <= '0';
                    acc_idx_r(dev_v) <= 2;
                    acc_state_r(dev_v) <= ACC_LOAD;
                    started_v(dev_v) := '1';
                  end if;
                end if;
              end if;
            when 16#08# =>              -- STATUS W1C
              if masked64(wdata, size)(0) = '1' then
                acc_done_r(dev_v) <= '0';
              end if;
              if masked64(wdata, size)(2) = '1' then
                acc_error_r(dev_v) <= '0';
                acc_err_r(dev_v) <= (others => '0');
              end if;
            when 16#88# =>              -- RING_BASE
              if acc_state_r(dev_v) = ACC_IDLE then
                acc_ring_base_r(dev_v)
                  <= merge64(acc_ring_base_r(dev_v), wdata, size);
              end if;
            when 16#90# =>              -- RING_SIZE
              if acc_state_r(dev_v) = ACC_IDLE then
                acc_ring_size_r(dev_v)
                  <= merge32(acc_ring_size_r(dev_v), wdata, size);
              end if;
            when 16#A0# =>              -- RING_TAIL (doorbell)
              tail_v := merge32(acc_tail_r(dev_v), wdata, size);
              if acc_ring_size_r(dev_v) /= 0
                 and tail_v >= acc_ring_size_r(dev_v) then
                acc_done_r(dev_v) <= '1';
                acc_error_r(dev_v) <= '1';
                acc_err_r(dev_v) <= to_unsigned(4, 8);
                acc_errors_r(dev_v) <= acc_errors_r(dev_v) + 1;
              else
                acc_tail_r(dev_v) <= tail_v;
                acc_kick_r(dev_v) <= '1';
                kick_set_v(dev_v) := '1';
              end if;
            when 16#10# | 16#18# | 16#20# | 16#28# | 16#30#
               | 16#38# | 16#40# | 16#48# =>
              -- Device register (0x48 blitter colour only; the
              -- core faults it on inference, so it never lands).
              if acc_state_r(dev_v) = ACC_IDLE
                 and (dev_v = 1 or off_v /= 16#48#) then
                if (dev_v = 0 and (off_v = 16#28#
                                   or off_v = 16#30#
                                   or off_v = 16#38#))
                   or (dev_v = 1 and (off_v = 16#20#
                                      or off_v = 16#28#
                                      or off_v = 16#30#
                                      or off_v = 16#38#)) then
                  acc_regs_r(dev_v, off_v / 8)
                    <= merge64(acc_regs_r(dev_v, off_v / 8),
                               wdata, size)
                       and x"000000000000FFFF";
                else
                  acc_regs_r(dev_v, off_v / 8)
                    <= merge64(acc_regs_r(dev_v, off_v / 8),
                               wdata, size)
                       and x"00000000FFFFFFFF";
                end if;
              end if;
            when others => null;
          end case;
        end if;

        -- Per-device sequencer (omitted when accel absent, above).
        if INCLUDE_ACCEL then
        for dev in 0 to 1 loop
          case acc_state_r(dev) is
            when ACC_IDLE =>
              ring_req_r(dev) <= '0';
              ring_we_r(dev) <= '0';
              if started_v(dev) = '0'
                 and acc_kick_r(dev) = '1'
                 and acc_ctrl_r(dev)(2) = '1'
                 and acc_head_r(dev) /= acc_tail_r(dev) then
                if not INCLUDE_ACCEL then
                  acc_done_r(dev) <= '1';
                  acc_error_r(dev) <= '1';
                  acc_err_r(dev) <= to_unsigned(6, 8);
                  acc_errors_r(dev) <= acc_errors_r(dev) + 1;
                  acc_kick_r(dev) <= '0';
                elsif not ring_cfg_ok(acc_ring_base_r(dev),
                                   acc_ring_size_r(dev),
                                   RAM_SIZE_BYTES) then
                  acc_done_r(dev) <= '1';
                  acc_error_r(dev) <= '1';
                  acc_err_r(dev) <= to_unsigned(4, 8);
                  acc_errors_r(dev) <= acc_errors_r(dev) + 1;
                  acc_kick_r(dev) <= '0';
                else
                  acc_job_ring_r(dev) <= '1';
                  acc_idx_r(dev) <= 0;
                  ring_addr_r(dev) <= acc_ring_base_r(dev)
                    + resize(acc_head_r(dev) * 64, 64);
                  ring_we_r(dev) <= '0';
                  ring_req_r(dev) <= '1';
                  acc_state_r(dev) <= ACC_FETCH;
                end if;
              elsif acc_head_r(dev) = acc_tail_r(dev)
                    and kick_set_v(dev) = '0' then
                -- (A doorbell/enable kick latched by a bus write
                -- this same cycle sees old head=tail here; clearing
                -- would clobber it and the ring would never drain.)
                acc_kick_r(dev) <= '0';
              end if;

            when ACC_FETCH =>
              if ring_ack(dev) = '1' then
                if acc_idx_r(dev) mod 2 = 0 then
                  acc_desc_r(dev, acc_idx_r(dev) / 2)(31 downto 0)
                    <= unsigned(dma_rdata);
                else
                  acc_desc_r(dev, acc_idx_r(dev) / 2)(63 downto 32)
                    <= unsigned(dma_rdata);
                end if;
                if acc_idx_r(dev) = 15 then
                  ring_req_r(dev) <= '0';
                  acc_state_r(dev) <= ACC_DECODE;
                else
                  acc_idx_r(dev) <= acc_idx_r(dev) + 1;
                  ring_addr_r(dev) <= acc_ring_base_r(dev)
                    + resize(acc_head_r(dev) * 64, 64)
                    + to_unsigned((acc_idx_r(dev) + 1) * 4, 64);
                  ring_req_r(dev) <= '1';
                end if;
              end if;

            when ACC_DECODE =>
              err_v := 0;
              if acc_desc_r(dev, 0)(7 downto 0) /= 1 then
                err_v := 3;             -- bad op
              elsif dev = 0 then
                if acc_desc_r(0, 1)(63 downto 32) /= 0
                   or acc_desc_r(0, 2)(63 downto 32) /= 0
                   or acc_desc_r(0, 3)(63 downto 32) /= 0 then
                  err_v := 2;
                else
                  err_v := inf_err(
                    acc_desc_r(0, 1), acc_desc_r(0, 2),
                    acc_desc_r(0, 3),
                    to_integer(acc_desc_r(0, 4)(15 downto 0)),
                    to_integer(acc_desc_r(0, 4)(31 downto 16)),
                    to_integer(acc_desc_r(0, 4)(47 downto 32)),
                    to_integer(acc_desc_r(0, 4)(55 downto 48)),
                    RAM_SIZE_BYTES);
                end if;
                acc_stage_r(0, 2) <= acc_desc_r(0, 1);
                acc_stage_r(0, 3) <= acc_desc_r(0, 2);
                acc_stage_r(0, 4) <= acc_desc_r(0, 3);
                acc_stage_r(0, 5) <= resize(
                  acc_desc_r(0, 4)(15 downto 0), 64);
                acc_stage_r(0, 6) <= resize(
                  acc_desc_r(0, 4)(31 downto 16), 64);
                acc_stage_r(0, 7) <= resize(
                  acc_desc_r(0, 4)(47 downto 32), 64);
                acc_stage_r(0, 8) <= resize(
                  acc_desc_r(0, 4)(55 downto 48), 64)
                  or (resize(acc_desc_r(0, 4)(56 downto 56), 64)
                      sll 8);
              else
                if acc_desc_r(1, 1)(63 downto 32) /= 0
                   or acc_desc_r(1, 2)(63 downto 32) /= 0 then
                  err_v := 2;
                else
                  err_v := blit_err(
                    acc_desc_r(1, 1), acc_desc_r(1, 2),
                    to_integer(acc_desc_r(1, 3)(15 downto 0)),
                    to_integer(acc_desc_r(1, 3)(31 downto 16)),
                    to_integer(acc_desc_r(1, 3)(47 downto 32)),
                    to_integer(acc_desc_r(1, 3)(63 downto 48)),
                    to_integer(acc_desc_r(1, 4)(7 downto 0)),
                    RAM_SIZE_BYTES);
                end if;
                acc_stage_r(1, 2) <= acc_desc_r(1, 1);
                acc_stage_r(1, 3) <= acc_desc_r(1, 2);
                acc_stage_r(1, 4) <= resize(
                  acc_desc_r(1, 3)(15 downto 0), 64);
                acc_stage_r(1, 5) <= resize(
                  acc_desc_r(1, 3)(31 downto 16), 64);
                acc_stage_r(1, 6) <= resize(
                  acc_desc_r(1, 3)(47 downto 32), 64);
                acc_stage_r(1, 7) <= resize(
                  acc_desc_r(1, 3)(63 downto 48), 64);
                acc_stage_r(1, 8) <= resize(
                  acc_desc_r(1, 4)(15 downto 0), 64);
                acc_stage_r(1, 9) <= resize(
                  acc_desc_r(1, 4)(63 downto 32), 64);
              end if;
              acc_job_err_r(dev) <= to_unsigned(err_v, 8);
              if err_v /= 0 then
                acc_idx_r(dev) <= 0;
                ring_addr_r(dev) <= acc_ring_base_r(dev)
                  + resize(acc_head_r(dev) * 64, 64) + 48;
                ring_wdata_r(dev)
                  <= to_unsigned(1 + err_v * 256, 32);
                ring_we_r(dev) <= '1';
                ring_req_r(dev) <= '1';
                acc_state_r(dev) <= ACC_COMPLETE;
              else
                acc_idx_r(dev) <= 2;
                acc_state_r(dev) <= ACC_LOAD;
              end if;

            when ACC_LOAD =>
              eng_reg_addr_r(dev)
                <= to_unsigned(acc_idx_r(dev), 32);
              eng_reg_wdata_r(dev)
                <= acc_stage_r(dev, acc_idx_r(dev));
              eng_reg_we_r(dev) <= '1';
              if dev = 0 then last_v := 8; else last_v := 9; end if;
              if acc_idx_r(dev) = last_v then
                acc_state_r(dev) <= ACC_START;
              else
                acc_idx_r(dev) <= acc_idx_r(dev) + 1;
              end if;

            when ACC_START =>
              eng_reg_addr_r(dev) <= (others => '0');
              eng_reg_wdata_r(dev) <= to_unsigned(3, 64);
              eng_reg_we_r(dev) <= '1';
              acc_state_r(dev) <= ACC_RUN;

            when ACC_RUN =>
              if eng_done(dev) = '1' then
                if acc_job_ring_r(dev) = '1' then
                  acc_job_err_r(dev) <= (others => '0');
                  acc_idx_r(dev) <= 0;
                  ring_addr_r(dev) <= acc_ring_base_r(dev)
                    + resize(acc_head_r(dev) * 64, 64) + 48;
                  ring_wdata_r(dev) <= to_unsigned(1, 32);
                  ring_we_r(dev) <= '1';
                  ring_req_r(dev) <= '1';
                  acc_state_r(dev) <= ACC_COMPLETE;
                else
                  acc_done_r(dev) <= '1';
                  acc_completed_r(dev)
                    <= acc_completed_r(dev) + 1;
                  acc_state_r(dev) <= ACC_IDLE;
                end if;
              end if;

            when ACC_COMPLETE =>
              if ring_ack(dev) = '1' then
                if acc_idx_r(dev) = 0 then
                  acc_idx_r(dev) <= 1;
                  ring_addr_r(dev) <= acc_ring_base_r(dev)
                    + resize(acc_head_r(dev) * 64, 64) + 52;
                  ring_wdata_r(dev)
                    <= acc_desc_r(dev, 0)(63 downto 32);
                  ring_we_r(dev) <= '1';
                  ring_req_r(dev) <= '1';
                else
                  ring_req_r(dev) <= '0';
                  ring_we_r(dev) <= '0';
                  acc_done_r(dev) <= '1';
                  acc_completed_r(dev)
                    <= acc_completed_r(dev) + 1;
                  if acc_job_err_r(dev) /= 0 then
                    acc_error_r(dev) <= '1';
                    acc_err_r(dev) <= acc_job_err_r(dev);
                    acc_errors_r(dev) <= acc_errors_r(dev) + 1;
                  end if;
                  if acc_head_r(dev) + 1
                       >= acc_ring_size_r(dev) then
                    acc_head_r(dev) <= (others => '0');
                  else
                    acc_head_r(dev) <= acc_head_r(dev) + 1;
                  end if;
                  acc_state_r(dev) <= ACC_IDLE;
                end if;
              end if;
          end case;
        end loop;
        end if;
      end if;
    end if;
  end process acc_seq;
  else generate
    -- Fit4: accelerator sequencer/shadow state generate-omitted;
    -- only the DMA arbiter (display/audio clients) remains.
    dma_seq : process(clk)
    begin
      if rising_edge(clk) then
        if rst = '1' then
          dma_grant_r <= -1; dma_last_r <= 3;
          eng_reg_we_r <= "00";
          ring_req_r <= "00"; ring_we_r <= "00";
        else
          if dma_grant_r /= -1 then
            if dma_ack = '1'
               or dma_client_req(dma_grant_r) = '0' then
              dma_last_r <= dma_grant_r;
              dma_grant_r <= -1;
            end if;
          else
            for d in 1 to 4 loop
              if dma_client_req((dma_last_r + d) mod 4) = '1' then
                dma_grant_r <= (dma_last_r + d) mod 4;
                exit;
              end if;
            end loop;
          end if;
          eng_reg_we_r <= "00";
          ring_req_r <= "00"; ring_we_r <= "00";
        end if;
      end if;
    end process dma_seq;
  end generate gen_acc_seq;

  -- Synchronous state: mtime tick, register writes, claim gateway,
  -- SD command sequencer + SPI byte engine.
  seq : process(clk)
    variable addr  : u64;
    variable wdata : u64;
    variable size  : natural;
    variable ctx_v : integer;
    variable id_v  : u64;
    variable cmd_v : unsigned(7 downto 0);
    variable issue_v      : boolean;
    variable issue_byte_v : unsigned(7 downto 0);
    variable issue_ret_v  : sd_state_t;
    variable fail_v       : boolean;
    variable fail_err_v   : natural range 0 to 15;
    variable succ_v       : boolean;
    variable disp_hash_v  : u32;
    variable disp_scanned_v : u32;
    variable disp_new_ctrl_v : u32;
    variable disp_bpp_v   : natural;
    variable eth_byte_v   : unsigned(7 downto 0);
    variable eth_crc_v    : u32;
    variable eth_len_v    : natural;
    variable eth_drop_v   : boolean;
    variable eth_dst_ok_v : boolean;
    variable disp_row_v   : natural;
    variable aud_run_v    : boolean;
    variable aud_level_v  : natural range 0 to 2048;
    variable aud_head_v   : natural range 0 to 2047;
    variable aud_tail_v   : natural range 0 to 2047;
    variable aud_done_v, aud_under_v, aud_err_v : std_logic;
    variable aud_played_v, aud_underruns_v, aud_errors_v : u32;
    variable aud_lat_fmt_v, aud_lat_total_v, aud_lat_wm_v : u32;
    variable aud_remain_v : u32;
    variable aud_fb_v     : natural range 1 to 4;
    variable aud_cap_v    : natural range 512 to 2048;
    variable aud_n_v      : u32;
    variable aud_new_v    : u32;
  begin
    if rising_edge(clk) then
      if rst = '1' then
        mtime_r <= (others => '0');
        mtime_acc_r <= 0;
        msip_r <= (others => '0');
        mtimecmp_r <= (others => (others => '1'));
        gpio_out_r <= (others => '0');
        gpio_oe_r <= (others => '0');
        gpio_mask_r <= (others => '0');
        pri_r <= (others => (others => '0'));
        enable_r <= (others => (others => '0'));
        thr_r <= (others => (others => '0'));
        claimed_r <= (others => -1);
        sd_state_r <= SD_IDLE;
        sd_rx_valid_r <= '0';
        sd_cs_r <= '1';
        sd_sck_r <= '0';
        sd_mosi_r <= '1';
        sd_lba_r <= (others => '0');
        sd_irq_en_r <= (others => '0');
        sd_clk_div_r <= (others => '0');
        sd_ready_r <= '0';
        sd_done_r <= '0';
        sd_error_r <= '0';
        sd_err_r <= (others => '0');
        sd_r1_r <= (others => '1');
        sd_last_cmd_r <= (others => '0');
        sd_buf_r <= (others => (others => '0'));
        ps2_head_r <= (others => 0); ps2_tail_r <= (others => 0);
        ps2_cnt_r <= (others => 0); ps2_ovf_r <= (others => '0');
        ps2_irq_en_r <= (others => '0'); ps2_en_r <= (others => '1');
        ps2_tx_valid_r <= (others => '0');
        disp_ctrl_r <= (others => '0');
        disp_fb_r <= x"0000000001000000";
        disp_width_r <= to_unsigned(1280, 32);
        disp_height_r <= to_unsigned(720, 32);
        disp_stride_r <= to_unsigned(5120, 32);
        disp_format_r <= (others => '0');
        disp_period_r <= (others => '0');
        disp_count_r <= (others => '0');
        disp_hash_r <= (others => '0');
        disp_vsync_r <= '0'; disp_error_r <= '0';
        disp_active_r <= '0';
        disp_tick_r <= (others => '0');
        disp_scan_r <= (others => '0');
        disp_row_r <= (others => '0');
        disp_col_r <= (others => '0');
        disp_hash_work_r <= x"811C9DC5";
        eth_ctrl_r <= to_unsigned(1, 32);
        eth_irq_en_r <= (others => '0');
        eth_mac_r <= x"010000346602";
        eth_tx_len_r <= (others => '0');
        eth_rx_len_r <= (others => '0');
        eth_rx_ready_r <= '0'; eth_tx_done_r <= '0';
        eth_error_r <= '0';
        eth_tx_frames_r <= (others => '0');
        eth_rx_frames_r <= (others => '0');
        eth_tx_errors_r <= (others => '0');
        eth_rx_errors_r <= (others => '0');
        eth_rx_filtered_r <= (others => '0');
        eth_rx_overflow_r <= (others => '0');
        eth_tx_busy_r <= '0'; eth_tx_valid_r <= '0';
        eth_tx_last_r <= '0'; eth_rx_active_r <= '0';
        eth_rx_dst_r <= (others => '0');
        aud_irq_en_r <= (others => '0');
        aud_rate_r <= to_unsigned(48000, 32);
        aud_format_r <= (others => '0');
        aud_total_r <= (others => '0');
        aud_wm_r <= to_unsigned(64, 32);
        aud_level_r <= 0; aud_head_r <= 0; aud_tail_r <= 0;
        aud_running_r <= '0';
        aud_done_r <= '0'; aud_underrun_r <= '0'; aud_error_r <= '0';
        aud_played_r <= (others => '0');
        aud_underruns_r <= (others => '0');
        aud_errors_r <= (others => '0');
        aud_lat_format_r <= (others => '0');
        aud_lat_total_r <= (others => '0');
        aud_lat_wm_r <= to_unsigned(64, 32);
        aud_remain_r <= (others => '0');
        aud_valid_r <= '0'; aud_len_r <= (others => '0');
      else
        -- Bresenham prescaler: average tick rate exactly
        -- MTIME_FREQ_HZ for any CLK_FREQ_HZ >= MTIME_FREQ_HZ.
        if mtime_acc_r + 10_000_000 >= CLK_FREQ_HZ then
          mtime_r <= mtime_r + 1;        -- write below overrides
          mtime_acc_r <= mtime_acc_r + 10_000_000 - CLK_FREQ_HZ;
        else
          mtime_acc_r <= mtime_acc_r + 10_000_000;
        end if;
        addr := unsigned(bus_addr);
        wdata := unsigned(bus_wdata);
        size := to_integer(unsigned(bus_size));
        ps2_tx_valid_r <= (others => '0');
        -- PS/2 RX injection (device/TB): drop+overflow when full
        -- or disabled, mirroring the golden model.  Omitted in
        -- the minimal SoC (fit3): bytes are dropped, no state.
        if INCLUDE_PERIPH and ps2_kbd_rx_valid = '1'
           and ps2_en_r(0) = '1' then
          if ps2_cnt_r(0) = 16 then ps2_ovf_r(0) <= '1';
          else
            ps2_fifo_r(0, ps2_tail_r(0) mod 16)
              <= unsigned(ps2_kbd_rx_data);
            ps2_tail_r(0) <= (ps2_tail_r(0) + 1) mod 16;
            ps2_cnt_r(0) <= ps2_cnt_r(0) + 1;
          end if;
        end if;
        if INCLUDE_PERIPH and ps2_mouse_rx_valid = '1'
           and ps2_en_r(1) = '1' then
          if ps2_cnt_r(1) = 16 then ps2_ovf_r(1) <= '1';
          else
            ps2_fifo_r(1, ps2_tail_r(1) mod 16)
              <= unsigned(ps2_mouse_rx_data);
            ps2_tail_r(1) <= (ps2_tail_r(1) + 1) mod 16;
            ps2_cnt_r(1) <= ps2_cnt_r(1) + 1;
          end if;
        end if;
        -- PS/2 DATA load committing: pop FIFO head.
        if INCLUDE_PERIPH and bus_re = '1' and (addr = PS2_BASE
                             or addr = PS2_BASE + 16#100#) then
          ctx_v := 0;
          if addr = PS2_BASE + 16#100# then ctx_v := 1; end if;
          if ps2_cnt_r(ctx_v) > 0 then
            ps2_head_r(ctx_v) <= (ps2_head_r(ctx_v) + 1) mod 16;
            -- RX injection same cycle to same port nets out.
            if not ((ctx_v = 0 and ps2_kbd_rx_valid = '1'
                     and ps2_en_r(0) = '1' and ps2_cnt_r(0) < 16)
                    or (ctx_v = 1 and ps2_mouse_rx_valid = '1'
                        and ps2_en_r(1) = '1' and ps2_cnt_r(1) < 16)) then
              ps2_cnt_r(ctx_v) <= ps2_cnt_r(ctx_v) - 1;
            end if;
          end if;
        end if;

        -- Display scanout tick (DECISIONS #25): one visible byte
        -- hashed per clock; at period expiry frame_count/vsync,
        -- hash latched if the scan completed (else underrun
        -- ERROR), shadow config re-latched for the next frame.
        -- Bus writes below override same-cycle active/ctrl/W1C.
        if INCLUDE_PERIPH and disp_active_r = '1' then
          disp_hash_v := resize(
            (disp_hash_work_r xor resize(unsigned(fb_data), 32))
            * to_unsigned(16777619, 32), 32);
          disp_scanned_v := disp_scan_r;
          if disp_scan_r < disp_lat_vis_r then
            disp_hash_work_r <= disp_hash_v;
            disp_scan_r <= disp_scan_r + 1;
            disp_scanned_v := disp_scan_r + 1;
            if disp_col_r + 1 >= disp_lat_row_r then
              disp_col_r <= (others => '0');
              disp_row_r <= disp_row_r + 1;
            else
              disp_col_r <= disp_col_r + 1;
            end if;
          end if;
          if disp_tick_r + 1 >= disp_lat_period_r then
            disp_count_r <= disp_count_r + 1;
            disp_vsync_r <= '1';
            if disp_scanned_v >= disp_lat_vis_r then
              if disp_scan_r < disp_lat_vis_r then
                disp_hash_r <= disp_hash_v;
              else
                disp_hash_r <= disp_hash_work_r;
              end if;
            else
              disp_error_r <= '1';       -- underrun, hash stale
            end if;
            disp_tick_r <= (others => '0');
            disp_scan_r <= (others => '0');
            disp_row_r <= (others => '0');
            disp_col_r <= (others => '0');
            disp_hash_work_r <= x"811C9DC5";
            if disp_ctrl_r(0) = '1' then
              if disp_valid(disp_fb_r, disp_width_r, disp_height_r,
                            disp_stride_r, disp_format_r,
                            RAM_SIZE_BYTES) then
                if disp_format_r = 0 then disp_bpp_v := 4;
                else disp_bpp_v := 2; end if;
                disp_row_v := to_integer(disp_width_r) * disp_bpp_v;
                disp_lat_fb_r <= disp_fb_r;
                disp_lat_row_r <= to_unsigned(disp_row_v, 32);
                disp_lat_stride_r <= disp_stride_r;
                disp_lat_vis_r <= resize(
                  to_unsigned(disp_row_v, 32) * disp_height_r, 32);
                if disp_period_r = 0 then
                  disp_lat_period_r <= resize(
                    to_unsigned(disp_row_v, 32) * disp_height_r, 32);
                else
                  disp_lat_period_r <= disp_period_r;
                end if;
                disp_active_r <= '1';
              else
                disp_active_r <= '0';
                disp_error_r <= '1';
              end if;
            else
              disp_active_r <= '0';
            end if;
          else
            disp_tick_r <= disp_tick_r + 1;
          end if;
        end if;

        if bus_re = '1'
           and reg_slot(addr, PLIC_BASE + 16#1000#, 0, 16#F0#)
           and addr(5 downto 0) = "010000" then
          -- Claim load committing at this edge: close the gateway.
          ctx_v := to_integer(addr - PLIC_BASE - 16#1000#) / 16#40#;
          if cand_r(ctx_v) /= 0 then
            claimed_r(cand_r(ctx_v)) <= ctx_v;
          end if;
        end if;

        if bus_we = '1' then
          if addr = TIMER_BASE then
            mtime_r <= merge64(mtime_r, wdata, size);
          elsif reg_slot(addr, TIMER_BASE, 16#10#, 16#28#) then
            msip_r(to_integer(addr - TIMER_BASE - 16#10#) / 8)
              <= wdata(0);
          elsif reg_slot(addr, TIMER_BASE, 16#40#, 16#58#) then
            ctx_v := to_integer(addr - TIMER_BASE - 16#40#) / 8;
            mtimecmp_r(ctx_v) <= merge64(mtimecmp_r(ctx_v), wdata, size);
          elsif addr = GPIO_BASE then
            gpio_out_r <= merge32(gpio_out_r, wdata, size);
          elsif addr = GPIO_BASE + 8 then
            gpio_oe_r <= merge32(gpio_oe_r, wdata, size);
          elsif addr = GPIO_BASE + 16#18# then
            gpio_mask_r <= merge32(gpio_mask_r, wdata, size);
          elsif addr = GPIO_BASE + 16#28# then
            gpio_out_r <= gpio_out_r
              or resize(masked64(wdata, size), 32);
          elsif addr = GPIO_BASE + 16#30# then
            gpio_out_r <= gpio_out_r
              and not resize(masked64(wdata, size), 32);
          elsif reg_slot(addr, PLIC_BASE, 16#008#, 16#F8#) then
            pri_r(to_integer(addr - PLIC_BASE) / 8) <= wdata(2 downto 0);
          elsif reg_slot(addr, PLIC_BASE + 16#1000#, 0, 16#F0#) then
            ctx_v := to_integer(addr - PLIC_BASE - 16#1000#) / 16#40#;
            case addr(5 downto 0) is
              when "000000" =>
                enable_r(ctx_v) <= merge32(enable_r(ctx_v), wdata, size)
                                   and x"FFFFFFFE";
              when "001000" =>
                thr_r(ctx_v) <= wdata(2 downto 0);
              when "010000" =>
                -- Complete: only the holding context releases; other
                -- IDs/contexts are ignored (no fault).
                id_v := masked64(wdata, size);
                if id_v >= 1 and id_v < 32
                   and claimed_r(to_integer(id_v)) = ctx_v then
                  claimed_r(to_integer(id_v)) <= -1;
                end if;
              when others =>
                null;
            end case;
          elsif addr = SD_BASE then
            -- CONTROL (write-only): start a command unless BUSY.
            -- NOT_INIT / BAD_CMD complete immediately (DONE+ERROR);
            -- INIT/READ/WRITE run on the SPI pins asynchronously.
            -- Minimal SoC (fit3): absent-device stub -- any command
            -- error-completes at once so the boot ROM's WFI wait
            -- wakes and takes its no-image fallback (see header).
            if not INCLUDE_PERIPH then
              if masked64(wdata, size)(7 downto 0) /= 0 then
                sd_done_r <= '1';
                sd_error_r <= '1';
              end if;
            elsif sd_state_r = SD_IDLE then
              cmd_v := masked64(wdata, size)(7 downto 0);
              if cmd_v /= 0 then
                sd_last_cmd_r <= cmd_v;
                sd_cmd_r <= cmd_v;
                sd_done_r <= '0';
                sd_error_r <= '0';
                sd_err_r <= (others => '0');
                sd_r1_r <= (others => '1');
                sd_lba_snap_r <= sd_lba_r;
                sd_step_r <= 0;
                sd_attempt_r <= 0;
                sd_rx_valid_r <= '0';
                if cmd_v = 1 then            -- INIT
                  sd_ready_r <= '0';
                  sd_cs_r <= '1';
                  sd_count_r <= 0;
                  sd_state_r <= SD_INIT_CLOCKS;
                elsif cmd_v = 2 or cmd_v = 3 then
                  if sd_ready_r = '0' then
                    sd_error_r <= '1';
                    sd_err_r <= to_unsigned(2, 8);   -- NOT_INIT
                    sd_done_r <= '1';
                  else
                    sd_state_r <= SD_DISPATCH;
                  end if;
                else
                  sd_error_r <= '1';
                  sd_err_r <= to_unsigned(4, 8);     -- BAD_CMD
                  sd_done_r <= '1';
                end if;
              end if;
            end if;
          elsif addr = SD_BASE + 16#08# then
            -- STATUS write-1-to-clear DONE/ERROR (+ error code).
            if masked64(wdata, size)(1) = '1' then
              sd_done_r <= '0';
            end if;
            if masked64(wdata, size)(2) = '1' then
              sd_error_r <= '0';
              sd_err_r <= (others => '0');
            end if;
          elsif INCLUDE_PERIPH and addr = SD_BASE + 16#10# then
            if sd_state_r = SD_IDLE then     -- ignored while BUSY
              sd_lba_r <= merge32(sd_lba_r, wdata, size);
            end if;
          elsif addr = SD_BASE + 16#18# then
            sd_irq_en_r <= merge32(sd_irq_en_r, wdata, size)
                           and x"00000001";
          elsif INCLUDE_PERIPH and addr = SD_BASE + 16#28# then
            if sd_state_r = SD_IDLE then     -- ignored while BUSY
              sd_clk_div_r <= merge32(sd_clk_div_r, wdata, size);
            end if;
          elsif INCLUDE_PERIPH and (addr = PS2_BASE
                or addr = PS2_BASE + 16#100#) then
            ctx_v := 0;
            if addr = PS2_BASE + 16#100# then ctx_v := 1; end if;
            ps2_tx_data_r(ctx_v, 0) <= masked64(wdata, size)(7 downto 0);
            ps2_tx_valid_r(ctx_v) <= '1';
          elsif INCLUDE_PERIPH and (addr = PS2_BASE + 8
                or addr = PS2_BASE + 16#108#) then
            ctx_v := 0;
            if addr = PS2_BASE + 16#108# then ctx_v := 1; end if;
            if masked64(wdata, size)(2) = '1' then
              ps2_ovf_r(ctx_v) <= '0';
            end if;
          elsif INCLUDE_PERIPH and (addr = PS2_BASE + 16#18#
                or addr = PS2_BASE + 16#118#) then
            ctx_v := 0;
            if addr = PS2_BASE + 16#118# then ctx_v := 1; end if;
            ps2_irq_en_r(ctx_v) <= wdata(0);
          elsif INCLUDE_PERIPH and (addr = PS2_BASE + 16#20#
                or addr = PS2_BASE + 16#120#) then
            ctx_v := 0;
            if addr = PS2_BASE + 16#120# then ctx_v := 1; end if;
            ps2_en_r(ctx_v) <= wdata(0);
            if wdata(1) = '1' or wdata(0) = '0' then
              ps2_head_r(ctx_v) <= 0; ps2_tail_r(ctx_v) <= 0;
              ps2_cnt_r(ctx_v) <= 0; ps2_ovf_r(ctx_v) <= '0';
            end if;
          elsif INCLUDE_PERIPH and addr = DISP_BASE then
            disp_new_ctrl_v := merge32(disp_ctrl_r, wdata, size)
                               and x"00000003";
            disp_ctrl_r <= disp_new_ctrl_v;
            if disp_new_ctrl_v(0) = '1' and disp_ctrl_r(0) = '0' then
              -- Enable transition: latch shadow config now.
              if disp_valid(disp_fb_r, disp_width_r, disp_height_r,
                            disp_stride_r, disp_format_r,
                            RAM_SIZE_BYTES) then
                if disp_format_r = 0 then disp_bpp_v := 4;
                else disp_bpp_v := 2; end if;
                disp_row_v := to_integer(disp_width_r) * disp_bpp_v;
                disp_lat_fb_r <= disp_fb_r;
                disp_lat_row_r <= to_unsigned(disp_row_v, 32);
                disp_lat_stride_r <= disp_stride_r;
                disp_lat_vis_r <= resize(
                  to_unsigned(disp_row_v, 32) * disp_height_r, 32);
                if disp_period_r = 0 then
                  disp_lat_period_r <= resize(
                    to_unsigned(disp_row_v, 32) * disp_height_r, 32);
                else
                  disp_lat_period_r <= disp_period_r;
                end if;
                disp_tick_r <= (others => '0');
                disp_scan_r <= (others => '0');
                disp_row_r <= (others => '0');
                disp_col_r <= (others => '0');
                disp_hash_work_r <= x"811C9DC5";
                disp_active_r <= '1';
              else
                disp_active_r <= '0';
                disp_error_r <= '1';
              end if;
            elsif disp_new_ctrl_v(0) = '0' then
              disp_active_r <= '0';
            end if;
          elsif INCLUDE_PERIPH and addr = DISP_BASE + 16#08# then
            if masked64(wdata, size)(1) = '1' then
              disp_vsync_r <= '0';
            end if;
            if masked64(wdata, size)(3) = '1' then
              disp_error_r <= '0';
            end if;
          elsif INCLUDE_PERIPH and addr = DISP_BASE + 16#10# then
            disp_fb_r <= merge64(disp_fb_r, wdata, size);
          elsif INCLUDE_PERIPH and addr = DISP_BASE + 16#18# then
            disp_width_r <= merge32(disp_width_r, wdata, size);
          elsif INCLUDE_PERIPH and addr = DISP_BASE + 16#20# then
            disp_height_r <= merge32(disp_height_r, wdata, size);
          elsif INCLUDE_PERIPH and addr = DISP_BASE + 16#28# then
            disp_stride_r <= merge32(disp_stride_r, wdata, size);
          elsif INCLUDE_PERIPH and addr = DISP_BASE + 16#30# then
            disp_format_r <= merge32(disp_format_r, wdata, size);
          elsif INCLUDE_PERIPH and addr = DISP_BASE + 16#38# then
            disp_period_r <= merge32(disp_period_r, wdata, size);
          elsif INCLUDE_PERIPH and addr = ETH_BASE then
            eth_ctrl_r <= merge32(eth_ctrl_r, wdata, size)
                          and x"00000003";
            if merge32(eth_ctrl_r, wdata, size)(0) = '0' then
              eth_rx_ready_r <= '0';
              eth_rx_len_r <= (others => '0');
            end if;
          elsif INCLUDE_PERIPH and addr = ETH_BASE + 16#08# then
            if masked64(wdata, size)(3) = '1' then
              eth_tx_done_r <= '0';
            end if;
            if masked64(wdata, size)(4) = '1' then
              eth_error_r <= '0';
            end if;
          elsif INCLUDE_PERIPH and addr = ETH_BASE + 16#10# then
            eth_irq_en_r <= merge32(eth_irq_en_r, wdata, size)
                            and x"00000007";
          elsif INCLUDE_PERIPH and addr = ETH_BASE + 16#18# then
            eth_mac_r(31 downto 0)
              <= merge32(eth_mac_r(31 downto 0), wdata, size);
          elsif INCLUDE_PERIPH and addr = ETH_BASE + 16#20# then
            eth_mac_r(47 downto 32) <= merge32(
              resize(eth_mac_r(47 downto 32), 32), wdata, size)
              (15 downto 0);
          elsif INCLUDE_PERIPH and addr = ETH_BASE + 16#28# then
            if eth_tx_busy_r = '0' then
              eth_tx_len_r <= merge32(eth_tx_len_r, wdata, size);
            end if;
          elsif INCLUDE_PERIPH and addr = ETH_BASE + 16#30# then -- TX_GO
            if wdata(0) = '1' and eth_tx_busy_r = '0' then
              if eth_ctrl_r(0) = '0' or eth_link_up = '0'
                 or eth_tx_len_r < 14 or eth_tx_len_r > 1514 then
                eth_tx_done_r <= '1';
                eth_error_r <= '1';
                eth_tx_errors_r <= eth_tx_errors_r + 1;
              else
                eth_tx_busy_r <= '1';
                eth_tx_idx_r <= 0;
                if eth_tx_len_r < 60 then
                  eth_tx_wire_r <= 60;
                else
                  eth_tx_wire_r <= to_integer(eth_tx_len_r);
                end if;
                eth_tx_crc_r <= (others => '1');
              end if;
            end if;
          elsif INCLUDE_PERIPH and addr = ETH_BASE + 16#40# then -- RX_ACK
            if wdata(0) = '1' then
              eth_rx_ready_r <= '0';
              eth_rx_len_r <= (others => '0');
            end if;
          elsif INCLUDE_PERIPH and addr >= ETH_BASE + 16#800#
                and addr < ETH_BASE + 16#1000# then
            if eth_tx_busy_r = '0' then   -- ignored while busy
              ctx_v := to_integer(addr - ETH_BASE - 16#800#);
              for i in 0 to 7 loop
                if i < size and ctx_v + i < 2048 then
                  eth_tx_buf_r(ctx_v + i)
                    <= wdata(i * 8 + 7 downto i * 8);
                end if;
              end loop;
            end if;
          elsif INCLUDE_PERIPH and addr = AUDIO_BASE + 16#10# then
            aud_irq_en_r <= merge32(aud_irq_en_r, wdata, size)
                            and x"0000000F";
          elsif INCLUDE_PERIPH and addr = AUDIO_BASE + 16#18# then
            if aud_running_r = '0' then
              aud_rate_r <= merge32(aud_rate_r, wdata, size);
            end if;                 -- running: error in streamer
          elsif INCLUDE_PERIPH and addr = AUDIO_BASE + 16#20# then
            if aud_running_r = '0' then
              aud_format_r <= merge32(aud_format_r, wdata, size);
              if merge32(aud_format_r, wdata, size) /= aud_format_r then
                aud_level_r <= 0; aud_head_r <= 0; aud_tail_r <= 0;
              end if;
            end if;
          elsif INCLUDE_PERIPH and addr = AUDIO_BASE + 16#28# then
            if aud_running_r = '0' then
              aud_total_r <= merge32(aud_total_r, wdata, size);
            end if;
          elsif INCLUDE_PERIPH and addr = AUDIO_BASE + 16#40# then
            if aud_running_r = '0' then
              aud_wm_r <= merge32(aud_wm_r, wdata, size);
            end if;
          elsif INCLUDE_PERIPH and addr >= AUDIO_BASE + 16#800#
                and addr < AUDIO_BASE + 16#1000# then
            -- Refill ahead of TAIL while running is the contract;
            -- writing at/behind HEAD races the streamer.
            ctx_v := to_integer(addr - AUDIO_BASE - 16#800#);
            for i in 0 to 7 loop
              if i < size and ctx_v + i < 2048 then
                aud_buf_r(ctx_v + i)
                  <= wdata(i * 8 + 7 downto i * 8);
              end if;
            end loop;
          elsif INCLUDE_PERIPH and addr >= SD_BASE + 16#200#
                and addr < SD_BASE + 16#400# then
            if sd_state_r = SD_IDLE then     -- ignored while BUSY
              ctx_v := to_integer(addr - SD_BASE - 16#200#);
              for i in 0 to 7 loop
                if i < size and ctx_v + i < 512 then
                  sd_buf_r(ctx_v + i)
                    <= wdata(i * 8 + 7 downto i * 8);
                end if;
              end loop;
            end if;
          end if;
        end if;

        if INCLUDE_PERIPH then  -- audio streamer omitted in minimal SoC (fit3)
        ------------------------------------------------------------
        -- Audio streamer (DECISIONS #28): same-cycle bus write to
        -- CTRL/STATUS/COMMIT/config applies first, then one frame
        -- ticks -- the golden model's write-then-tick order, so
        -- start/stop/commit/W1C races land identically.  Buffer
        -- window writes are in the bus section above (old bytes
        -- stream if HEAD is written the same cycle: race, above).
        ------------------------------------------------------------
        aud_valid_r <= '0';
        aud_run_v := aud_running_r = '1';
        aud_level_v := aud_level_r;
        aud_head_v := aud_head_r;
        aud_tail_v := aud_tail_r;
        aud_done_v := aud_done_r;
        aud_under_v := aud_underrun_r;
        aud_err_v := aud_error_r;
        aud_played_v := aud_played_r;
        aud_underruns_v := aud_underruns_r;
        aud_errors_v := aud_errors_r;
        aud_lat_fmt_v := aud_lat_format_r;
        aud_lat_total_v := aud_lat_total_r;
        aud_lat_wm_v := aud_lat_wm_r;
        aud_remain_v := aud_remain_r;
        if aud_run_v then
          aud_fb_v := aud_frame_bytes(aud_lat_fmt_v);
        else
          aud_fb_v := aud_frame_bytes(aud_format_r);
        end if;
        aud_cap_v := 2048 / aud_fb_v;
        if bus_we = '1' then
          if addr = AUDIO_BASE then              -- CTRL
            if masked64(wdata, size)(1) = '1' then   -- flush
              aud_level_v := 0; aud_head_v := 0; aud_tail_v := 0;
            end if;
            if masked64(wdata, size)(0) = '1' then
              if not aud_run_v then              -- start attempt
                aud_done_v := '0'; aud_under_v := '0';
                aud_err_v := '0';
                if aud_cfg_valid(aud_rate_r, aud_format_r, aud_wm_r) then
                  aud_lat_fmt_v := aud_format_r;
                  aud_lat_total_v := aud_total_r;
                  aud_lat_wm_v := aud_wm_r;
                  aud_remain_v := aud_total_r;
                  aud_fb_v := aud_frame_bytes(aud_format_r);
                  aud_cap_v := 2048 / aud_fb_v;
                  aud_run_v := true;
                else
                  aud_done_v := '1'; aud_err_v := '1';
                  aud_errors_v := aud_errors_v + 1;
                end if;
              end if;
            else
              aud_run_v := false;                -- stop
            end if;
          elsif addr = AUDIO_BASE + 16#08# then  -- STATUS W1C
            if masked64(wdata, size)(2) = '1' then
              aud_done_v := '0';
            end if;
            if masked64(wdata, size)(3) = '1' then
              aud_under_v := '0';
            end if;
            if masked64(wdata, size)(4) = '1' then
              aud_err_v := '0';
            end if;
          elsif addr = AUDIO_BASE + 16#30# then  -- COMMIT (WO)
            aud_n_v := masked64(wdata, size)(31 downto 0);
            if aud_n_v /= 0 then
              if aud_n_v > to_unsigned(aud_cap_v - aud_level_v, 32) then
                aud_err_v := '1';                -- rejected whole
                aud_errors_v := aud_errors_v + 1;
              else
                aud_tail_v := (aud_tail_v + to_integer(aud_n_v))
                              mod aud_cap_v;
                aud_level_v := aud_level_v + to_integer(aud_n_v);
              end if;
            end if;
          elsif addr = AUDIO_BASE + 16#20# and not aud_run_v then
            -- FORMAT change while stopped flushes (bus section set
            -- the register; FIFO state is owned here).
            aud_new_v := merge32(aud_format_r, wdata, size);
            if aud_new_v /= aud_format_r then
              aud_level_v := 0; aud_head_v := 0; aud_tail_v := 0;
            end if;
          elsif (addr = AUDIO_BASE + 16#18#
                 or addr = AUDIO_BASE + 16#20#
                 or addr = AUDIO_BASE + 16#28#
                 or addr = AUDIO_BASE + 16#40#)
                and aud_run_v then
            aud_err_v := '1';      -- config latched; write ignored
            aud_errors_v := aud_errors_v + 1;
          end if;
        end if;
        if aud_run_v then
          aud_valid_r <= '1';
          aud_len_r <= to_unsigned(aud_fb_v, 3);
          aud_data_r <= (others => '0');
          if aud_level_v > 0 then
            for i in 0 to 3 loop
              if i < aud_fb_v then
                aud_data_r(i * 8 + 7 downto i * 8)
                  <= aud_buf_r(aud_head_v * aud_fb_v + i);
              end if;
            end loop;
            aud_head_v := (aud_head_v + 1) mod aud_cap_v;
            aud_level_v := aud_level_v - 1;
            aud_played_v := aud_played_v + 1;
          else
            aud_under_v := '1';                  -- silence frame
            aud_underruns_v := aud_underruns_v + 1;
          end if;
          if aud_lat_total_v /= 0 then
            aud_remain_v := aud_remain_v - 1;
            if aud_remain_v = 0 then
              aud_run_v := false;
              aud_done_v := '1';
            end if;
          end if;
        end if;
        if aud_run_v then aud_running_r <= '1';
        else aud_running_r <= '0'; end if;
        aud_level_r <= aud_level_v;
        aud_head_r <= aud_head_v;
        aud_tail_r <= aud_tail_v;
        aud_done_r <= aud_done_v;
        aud_underrun_r <= aud_under_v;
        aud_error_r <= aud_err_v;
        aud_played_r <= aud_played_v;
        aud_underruns_r <= aud_underruns_v;
        aud_errors_r <= aud_errors_v;
        aud_lat_format_r <= aud_lat_fmt_v;
        aud_lat_total_r <= aud_lat_total_v;
        aud_lat_wm_r <= aud_lat_wm_v;
        aud_remain_r <= aud_remain_v;

        end if;
        if INCLUDE_PERIPH then  -- eth streamer/RX omitted in minimal SoC (fit3)
        ------------------------------------------------------------
        -- Ethernet TX streamer + RX accumulator (DECISIONS #27).
        -- After the bus-write section so a completing frame wins
        -- over a same-cycle W1C/RX_ACK; a TX_GO started this cycle
        -- streams from the next (busy still reads 0 here).
        ------------------------------------------------------------
        eth_tx_valid_r <= '0';
        eth_tx_last_r <= '0';
        if eth_tx_busy_r = '1' then
          eth_tx_valid_r <= '1';
          if eth_tx_idx_r < eth_tx_wire_r then
            if eth_tx_idx_r < to_integer(eth_tx_len_r) then
              eth_byte_v := eth_tx_buf_r(eth_tx_idx_r);
            else
              eth_byte_v := (others => '0');        -- pad to 60
            end if;
            eth_tx_data_r <= eth_byte_v;
            eth_tx_crc_r <= eth_crc32(eth_tx_crc_r, eth_byte_v);
          else
            -- FCS bytes, low first, from final CRC xorout.
            eth_crc_v := eth_tx_crc_r xor x"FFFFFFFF";
            case eth_tx_idx_r - eth_tx_wire_r is
              when 0 => eth_tx_data_r <= eth_crc_v(7 downto 0);
              when 1 => eth_tx_data_r <= eth_crc_v(15 downto 8);
              when 2 => eth_tx_data_r <= eth_crc_v(23 downto 16);
              when others => eth_tx_data_r <= eth_crc_v(31 downto 24);
            end case;
            if eth_tx_idx_r = eth_tx_wire_r + 3 then
              eth_tx_last_r <= '1';
              eth_tx_busy_r <= '0';
              eth_tx_done_r <= '1';
              eth_tx_frames_r <= eth_tx_frames_r + 1;
            end if;
          end if;
          eth_tx_idx_r <= eth_tx_idx_r + 1;
        end if;
        if eth_rx_valid = '1' then
          eth_byte_v := unsigned(eth_rx_data);
          if eth_rx_active_r = '0' then
            eth_drop_v := eth_ctrl_r(0) = '0' or eth_link_up = '0'
                          or eth_rx_ready_r = '1';
            eth_len_v := 1;
            eth_crc_v := eth_crc32(x"FFFFFFFF", eth_byte_v);
            if eth_drop_v then eth_rx_drop_r <= '1';
            else eth_rx_drop_r <= '0'; end if;
          else
            eth_drop_v := eth_rx_drop_r = '1';
            if eth_rx_count_r < 4095 then
              eth_len_v := eth_rx_count_r + 1;
            else
              eth_len_v := 4095;
            end if;
            eth_crc_v := eth_crc32(eth_rx_crc_r, eth_byte_v);
          end if;
          eth_rx_crc_r <= eth_crc_v;
          eth_rx_count_r <= eth_len_v;
          if not eth_drop_v and eth_len_v <= 2048 then
            eth_rx_buf_r(eth_len_v - 1) <= eth_byte_v;
          end if;
          if not eth_drop_v then
            case eth_len_v is
              when 1 => eth_rx_dst_r(7 downto 0)   <= eth_byte_v;
              when 2 => eth_rx_dst_r(15 downto 8)  <= eth_byte_v;
              when 3 => eth_rx_dst_r(23 downto 16) <= eth_byte_v;
              when 4 => eth_rx_dst_r(31 downto 24) <= eth_byte_v;
              when 5 => eth_rx_dst_r(39 downto 32) <= eth_byte_v;
              when 6 => eth_rx_dst_r(47 downto 40) <= eth_byte_v;
              when others => null;
            end case;
          end if;
          if eth_rx_last = '1' then
            eth_rx_active_r <= '0';
            if eth_drop_v then
              eth_rx_overflow_r <= eth_rx_overflow_r + 1;
              eth_error_r <= '1';
            elsif eth_len_v < 64 or eth_len_v > 1518
                  or (eth_crc_v xor x"FFFFFFFF") /= x"2144DF1C" then
              eth_rx_errors_r <= eth_rx_errors_r + 1;
              eth_error_r <= '1';
            else
              eth_dst_ok_v := eth_ctrl_r(1) = '1'
                or eth_rx_dst_r(0) = '1'         -- bcast/mcast
                or eth_rx_dst_r = eth_mac_r;
              if eth_dst_ok_v then
                eth_rx_len_r <= to_unsigned(eth_len_v - 4, 32);
                eth_rx_ready_r <= '1';
                eth_rx_frames_r <= eth_rx_frames_r + 1;
              else
                eth_rx_filtered_r <= eth_rx_filtered_r + 1;
              end if;
            end if;
          else
            eth_rx_active_r <= '1';
          end if;
        end if;

        end if;
        if INCLUDE_PERIPH then  -- SD sequencer omitted in minimal SoC (fit3)
        ------------------------------------------------------------
        -- SD sequencer + SPI byte engine (DECISIONS #19).  Runs
        -- after the bus-write section so a finishing transfer's
        -- DONE wins over a same-cycle W1C; a command started by
        -- the bus section this cycle steps from the next cycle
        -- (sd_state_r still reads SD_IDLE here).
        ------------------------------------------------------------
        issue_v := false;
        issue_byte_v := (others => '1');
        issue_ret_v := SD_IDLE;
        fail_v := false;
        fail_err_v := 0;
        succ_v := false;
        case sd_state_r is
          when SD_IDLE =>
            null;

          when SD_BYTE =>
            -- One bit per 2*(clk_div+1) cycles, SPI mode 0.
            if sd_divcnt_r < to_integer(sd_clk_div_r) then
              sd_divcnt_r <= sd_divcnt_r + 1;
            else
              sd_divcnt_r <= 0;
              if sd_phase_r = '0' then
                sd_sck_r <= '1';
                sd_phase_r <= '1';
              else
                sd_sck_r <= '0';
                sd_phase_r <= '0';
                sd_rx_r <= sd_rx_r(6 downto 0) & sd_miso;
                sd_tx_r <= sd_tx_r(6 downto 0) & '1';
                sd_mosi_r <= sd_tx_r(6);
                if sd_bit_r = 7 then
                  sd_bit_r <= 0;
                  sd_state_r <= sd_ret_r;
                else
                  sd_bit_r <= sd_bit_r + 1;
                end if;
              end if;
            end if;

          when SD_INIT_CLOCKS =>
            -- 80 clocks with CS high, MOSI high (SD SPI entry).
            if sd_rx_valid_r = '0' then
              issue_v := true;
              issue_ret_v := SD_INIT_CLOCKS;
              sd_rx_valid_r <= '1';
            else
              sd_rx_valid_r <= '0';
              if sd_count_r = 9 then
                sd_step_r <= 0;
                sd_state_r <= SD_DISPATCH;
              else
                sd_count_r <= sd_count_r + 1;
              end if;
            end if;

          when SD_DISPATCH =>
            -- Set up the next SPI command for cmd/step, CS low.
            sd_cs_r <= '0';
            sd_idx_r <= 0;
            sd_extra_n_r <= 0;
            sd_state_r <= SD_CMD_SEND;
            if sd_cmd_r = 2 then                 -- READ = CMD17
              sd_spi_cmd_r <= to_unsigned(17, 8);
              sd_spi_arg_r <= sd_lba_snap_r;
            elsif sd_cmd_r = 3 then              -- WRITE = CMD24
              sd_spi_cmd_r <= to_unsigned(24, 8);
              sd_spi_arg_r <= sd_lba_snap_r;
            else                                 -- INIT sequence
              case sd_step_r is
                when 0 =>
                  sd_spi_cmd_r <= to_unsigned(0, 8);
                  sd_spi_arg_r <= (others => '0');
                when 1 =>
                  sd_spi_cmd_r <= to_unsigned(8, 8);
                  sd_spi_arg_r <= x"000001AA";
                  sd_extra_n_r <= 4;
                when 2 =>
                  sd_spi_cmd_r <= to_unsigned(55, 8);
                  sd_spi_arg_r <= (others => '0');
                when 3 =>
                  sd_spi_cmd_r <= to_unsigned(41, 8);
                  sd_spi_arg_r <= x"40000000";   -- HCS
                when 4 =>
                  sd_spi_cmd_r <= to_unsigned(58, 8);
                  sd_spi_arg_r <= (others => '0');
                  sd_extra_n_r <= 4;
                when others =>
                  sd_spi_cmd_r <= to_unsigned(16, 8);
                  sd_spi_arg_r <= to_unsigned(512, 32);
              end case;
            end if;

          when SD_CMD_SEND =>
            if sd_idx_r < 6 then
              issue_v := true;
              issue_ret_v := SD_CMD_SEND;
              case sd_idx_r is
                when 0 =>
                  issue_byte_v := x"40" or sd_spi_cmd_r;
                when 1 =>
                  issue_byte_v := sd_spi_arg_r(31 downto 24);
                when 2 =>
                  issue_byte_v := sd_spi_arg_r(23 downto 16);
                when 3 =>
                  issue_byte_v := sd_spi_arg_r(15 downto 8);
                when 4 =>
                  issue_byte_v := sd_spi_arg_r(7 downto 0);
                when others =>
                  issue_byte_v := sd_crc7(sd_spi_cmd_r, sd_spi_arg_r)
                                  & '1';
              end case;
              sd_idx_r <= sd_idx_r + 1;
            else
              sd_count_r <= 0;
              sd_rx_valid_r <= '0';
              sd_state_r <= SD_CMD_R1;
            end if;

          when SD_CMD_R1 =>
            if sd_rx_valid_r = '0' then
              issue_v := true;
              issue_ret_v := SD_CMD_R1;
              sd_rx_valid_r <= '1';
            else
              sd_rx_valid_r <= '0';
              if sd_rx_r(7) = '0' then
                sd_r1_r <= sd_rx_r;
                sd_idx_r <= 0;
                sd_extra_val_r <= (others => '0');
                if sd_extra_n_r > 0 then
                  sd_state_r <= SD_CMD_EXTRA;
                else
                  sd_state_r <= SD_CMD_EVAL;
                end if;
              elsif sd_count_r = 15 then
                sd_r1_r <= (others => '1');
                fail_v := true;
                fail_err_v := 1;                 -- TIMEOUT
              else
                sd_count_r <= sd_count_r + 1;
              end if;
            end if;

          when SD_CMD_EXTRA =>
            if sd_rx_valid_r = '0' then
              issue_v := true;
              issue_ret_v := SD_CMD_EXTRA;
              sd_rx_valid_r <= '1';
            else
              sd_rx_valid_r <= '0';
              sd_extra_val_r <= sd_extra_val_r(23 downto 0) & sd_rx_r;
              if sd_idx_r + 1 >= sd_extra_n_r then
                sd_state_r <= SD_CMD_EVAL;
              else
                sd_idx_r <= sd_idx_r + 1;
              end if;
            end if;

          when SD_CMD_EVAL =>
            if sd_cmd_r = 2 or sd_cmd_r = 3 then
              if sd_r1_r = 0 then
                sd_count_r <= 0;
                sd_idx_r <= 0;
                sd_crc_r <= (others => '0');
                sd_rx_valid_r <= '0';
                if sd_cmd_r = 2 then
                  sd_state_r <= SD_READ_TOKEN;
                else
                  sd_state_r <= SD_WRITE_GAP;
                end if;
              elsif (sd_r1_r and x"60") /= 0 then
                fail_v := true;
                fail_err_v := 3;                 -- BAD_LBA
              else
                fail_v := true;
                fail_err_v := 9;                 -- R1_ERROR
              end if;
            else
              -- INIT steps; each sub-command ends with CS high +
              -- 8 clocks (SD_GAP) before the next dispatch.
              case sd_step_r is
                when 0 =>                        -- CMD0 -> idle
                  if sd_r1_r = 1 then
                    sd_step_r <= 1;
                    sd_cs_r <= '1';
                    sd_gap_ret_r <= SD_DISPATCH;
                    sd_state_r <= SD_GAP;
                  else
                    fail_v := true; fail_err_v := 9;
                  end if;
                when 1 =>                        -- CMD8 echo check
                  if sd_r1_r = 1
                     and sd_extra_val_r(11 downto 0) = x"1AA" then
                    sd_step_r <= 2;
                    sd_cs_r <= '1';
                    sd_gap_ret_r <= SD_DISPATCH;
                    sd_state_r <= SD_GAP;
                  else
                    fail_v := true; fail_err_v := 9;
                  end if;
                when 2 =>                        -- CMD55
                  if sd_r1_r = 0 or sd_r1_r = 1 then
                    sd_step_r <= 3;
                    sd_cs_r <= '1';
                    sd_gap_ret_r <= SD_DISPATCH;
                    sd_state_r <= SD_GAP;
                  else
                    fail_v := true; fail_err_v := 9;
                  end if;
                when 3 =>                        -- ACMD41
                  if sd_r1_r = 0 then
                    sd_step_r <= 4;
                    sd_cs_r <= '1';
                    sd_gap_ret_r <= SD_DISPATCH;
                    sd_state_r <= SD_GAP;
                  elsif sd_r1_r = 1
                        and sd_attempt_r < 100 then
                    sd_attempt_r <= sd_attempt_r + 1;
                    sd_step_r <= 2;
                    sd_cs_r <= '1';
                    sd_gap_ret_r <= SD_DISPATCH;
                    sd_state_r <= SD_GAP;
                  elsif sd_r1_r = 1 then
                    fail_v := true; fail_err_v := 1;   -- TIMEOUT
                  else
                    fail_v := true; fail_err_v := 9;
                  end if;
                when 4 =>                        -- CMD58 OCR/CCS
                  if sd_r1_r = 0
                     and sd_extra_val_r(30) = '1' then
                    sd_step_r <= 5;
                    sd_cs_r <= '1';
                    sd_gap_ret_r <= SD_DISPATCH;
                    sd_state_r <= SD_GAP;
                  else
                    -- SDSC (CCS=0) byte addressing is not in
                    -- this slice (DECISIONS #19, flagged).
                    fail_v := true; fail_err_v := 9;
                  end if;
                when others =>                   -- CMD16 = 512
                  if sd_r1_r = 0 then
                    sd_ready_r <= '1';
                    succ_v := true;
                  else
                    fail_v := true; fail_err_v := 9;
                  end if;
              end case;
            end if;

          when SD_GAP =>
            issue_v := true;
            issue_ret_v := sd_gap_ret_r;

          when SD_READ_TOKEN =>
            if sd_rx_valid_r = '0' then
              issue_v := true;
              issue_ret_v := SD_READ_TOKEN;
              sd_rx_valid_r <= '1';
            else
              sd_rx_valid_r <= '0';
              if sd_rx_r = x"FE" then
                sd_idx_r <= 0;
                sd_crc_r <= (others => '0');
                sd_state_r <= SD_READ_DATA;
              elsif sd_rx_r < 16 then
                fail_v := true;
                fail_err_v := 5;                 -- DATA_TOKEN
              elsif sd_count_r = 63 then
                fail_v := true;
                fail_err_v := 5;                 -- DATA_TOKEN
              else
                sd_count_r <= sd_count_r + 1;
              end if;
            end if;

          when SD_READ_DATA =>
            if sd_rx_valid_r = '0' then
              issue_v := true;
              issue_ret_v := SD_READ_DATA;
              sd_rx_valid_r <= '1';
            else
              sd_rx_valid_r <= '0';
              sd_buf_r(sd_idx_r) <= sd_rx_r;
              sd_crc_r <= sd_crc16(sd_crc_r, sd_rx_r);
              if sd_idx_r = 511 then
                sd_idx_r <= 0;
                sd_crc_rx_r <= (others => '0');
                sd_state_r <= SD_READ_CRC;
              else
                sd_idx_r <= sd_idx_r + 1;
              end if;
            end if;

          when SD_READ_CRC =>
            if sd_rx_valid_r = '0' then
              issue_v := true;
              issue_ret_v := SD_READ_CRC;
              sd_rx_valid_r <= '1';
            else
              sd_rx_valid_r <= '0';
              sd_crc_rx_r <= sd_crc_rx_r(7 downto 0) & sd_rx_r;
              if sd_idx_r = 1 then
                if (sd_crc_rx_r(7 downto 0) & sd_rx_r)
                     = sd_crc_r then
                  succ_v := true;
                else
                  fail_v := true;
                  fail_err_v := 6;               -- CRC
                end if;
              else
                sd_idx_r <= sd_idx_r + 1;
              end if;
            end if;

          when SD_WRITE_GAP =>
            if sd_rx_valid_r = '0' then
              issue_v := true;
              issue_ret_v := SD_WRITE_GAP;
              sd_rx_valid_r <= '1';
            else
              sd_rx_valid_r <= '0';
              sd_state_r <= SD_WRITE_TOKEN;
            end if;

          when SD_WRITE_TOKEN =>
            if sd_rx_valid_r = '0' then
              issue_v := true;
              issue_byte_v := x"FE";
              issue_ret_v := SD_WRITE_TOKEN;
              sd_rx_valid_r <= '1';
            else
              sd_rx_valid_r <= '0';
              sd_idx_r <= 0;
              sd_crc_r <= (others => '0');
              sd_state_r <= SD_WRITE_DATA;
            end if;

          when SD_WRITE_DATA =>
            if sd_rx_valid_r = '0' then
              issue_v := true;
              issue_byte_v := sd_buf_r(sd_idx_r);
              issue_ret_v := SD_WRITE_DATA;
              sd_rx_valid_r <= '1';
            else
              sd_rx_valid_r <= '0';
              sd_crc_r <= sd_crc16(sd_crc_r, sd_buf_r(sd_idx_r));
              if sd_idx_r = 511 then
                sd_idx_r <= 0;
                sd_state_r <= SD_WRITE_CRC;
              else
                sd_idx_r <= sd_idx_r + 1;
              end if;
            end if;

          when SD_WRITE_CRC =>
            if sd_rx_valid_r = '0' then
              issue_v := true;
              if sd_idx_r = 0 then
                issue_byte_v := sd_crc_r(15 downto 8);
              else
                issue_byte_v := sd_crc_r(7 downto 0);
              end if;
              issue_ret_v := SD_WRITE_CRC;
              sd_rx_valid_r <= '1';
            else
              sd_rx_valid_r <= '0';
              if sd_idx_r = 1 then
                sd_count_r <= 0;
                sd_state_r <= SD_WRITE_RESP;
              else
                sd_idx_r <= sd_idx_r + 1;
              end if;
            end if;

          when SD_WRITE_RESP =>
            if sd_rx_valid_r = '0' then
              issue_v := true;
              issue_ret_v := SD_WRITE_RESP;
              sd_rx_valid_r <= '1';
            else
              sd_rx_valid_r <= '0';
              if sd_rx_r /= x"FF" then
                if (sd_rx_r and x"1F") = x"05" then
                  sd_count_r <= 0;
                  sd_state_r <= SD_WRITE_BUSY;
                else
                  fail_v := true;
                  fail_err_v := 7;               -- WRITE_REJECT
                end if;
              elsif sd_count_r = 15 then
                fail_v := true;
                fail_err_v := 1;                 -- TIMEOUT
              else
                sd_count_r <= sd_count_r + 1;
              end if;
            end if;

          when SD_WRITE_BUSY =>
            if sd_rx_valid_r = '0' then
              issue_v := true;
              issue_ret_v := SD_WRITE_BUSY;
              sd_rx_valid_r <= '1';
            else
              sd_rx_valid_r <= '0';
              if sd_rx_r = x"FF" then
                succ_v := true;
              elsif sd_count_r = 8191 then
                fail_v := true;
                fail_err_v := 8;                 -- BUSY_TIMEOUT
              else
                sd_count_r <= sd_count_r + 1;
              end if;
            end if;

          when SD_END =>
            sd_cs_r <= '1';
            issue_v := true;
            issue_ret_v := SD_FINISH;

          when SD_FINISH =>
            sd_cs_r <= '1';
            sd_sck_r <= '0';
            sd_mosi_r <= '1';
            sd_done_r <= '1';
            sd_state_r <= SD_IDLE;
        end case;

        if fail_v then
          sd_error_r <= '1';
          sd_err_r <= to_unsigned(fail_err_v, 8);
          if sd_cmd_r = 1 then
            sd_ready_r <= '0';
          end if;
          sd_cs_r <= '1';
          sd_gap_ret_r <= SD_END;
          sd_state_r <= SD_GAP;
          issue_v := false;
        elsif succ_v then
          sd_cs_r <= '1';
          sd_gap_ret_r <= SD_END;
          sd_state_r <= SD_GAP;
          issue_v := false;
        end if;

        if issue_v then
          sd_tx_r <= issue_byte_v;
          sd_mosi_r <= issue_byte_v(7);
          sd_bit_r <= 0;
          sd_phase_r <= '0';
          sd_divcnt_r <= 0;
          sd_sck_r <= '0';
          sd_ret_r <= issue_ret_v;
          sd_state_r <= SD_BYTE;
        end if;
        end if;
      end if;
    end if;
  end process seq;

end architecture rtl;
