-- f64 Stage 6a SoC slice (simulation): timer/RTC, GPIO, PLIC-like
-- external interrupt controller and boot-ROM header stub, alongside
-- the existing UART (whose RX/TX queue stays in the testbench; only
-- its RX-ready level enters here as PLIC source 1).
--
-- Map and semantics are DECISIONS #17, mirrored by the golden model
-- (golden/f64_model.py soc_register/_soc_read/_soc_write) and decoded
-- for trap purposes in rtl/f64_core.vhd (mmio_load_ok/mmio_store_ok):
--
--   0x10001000 timer   mtime/mtime_freq, msip[0..3], mtimecmp[0..3]
--   0x10002000 GPIO    out/oe/in/irq_mask/irq_status/out_set/out_clear
--   0x10003000 PLIC    priority[0..31], pending, 4 contexts at +0x1000
--                      (enable/threshold/claim-complete, stride 0x40)
--   0x0F000000 boot ROM header stub (read-only, fetch faults in core)
--
-- Registers are 8-byte slots; the core only drives this bus for a
-- committed MMIO access (serialised at commit, never speculative),
-- with bus_we/bus_re asserted for exactly that one cycle.  Reads are
-- combinational (the core captures bus_rdata at the closing edge);
-- writes and the PLIC claim gateway update at that same edge, so a
-- claim load returns the claimed ID and closes the gateway exactly
-- once.  Four harts/contexts are shaped in the map; only hart 0's
-- msip/mtimecmp and PLIC context 0 drive interrupt pins.
--
-- mtime ticks every clock (not frozen by sstatus.CFREEZE, which is a
-- core-counter freeze).  In the golden model it ticks per retired
-- instruction, so exact mtime values are timing-dependent and are
-- not compared across model/RTL; expiry and compare registers are.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_soc is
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
    -- GPIO pins
    gpio_in  : in std_logic_vector(31 downto 0);
    gpio_out : out std_logic_vector(31 downto 0);
    gpio_oe  : out std_logic_vector(31 downto 0)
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
  constant BOOTROM_BASE : u64 := x"000000000F000000";
  constant MTIME_FREQ_HZ : u64 := to_unsigned(10_000_000, 64);

  signal mtime_r    : u64 := (others => '0');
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
  irq_software <= msip_r(0);
  irq_timer <= '1' when mtime_r >= mtimecmp_r(0) else '0';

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
  begin
    addr := unsigned(bus_addr);
    pins_v := (gpio_out_r and gpio_oe_r)
              or (unsigned(gpio_in) and not gpio_oe_r);
    status_v := pins_v and gpio_mask_r;

    -- Level sources: 1 = UART RX-ready, 2 = GPIO IRQ; 3..31 reserved.
    pending_v := (others => '0');
    if uart_rx_ready = '1' and claimed_r(1) = -1 then
      pending_v(1) := '1';
    end if;
    if status_v /= 0 and claimed_r(2) = -1 then
      pending_v(2) := '1';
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

    rdata_v := (others => '0');
    hit_v := true;
    if reg_slot(addr, BOOTROM_BASE, 16#00#, 16#38#) then
      case to_integer(addr - BOOTROM_BASE) is
        when 16#00# => rdata_v := x"31544F4F42343646";  -- "F64BOOT1" LE
        when 16#08# => rdata_v := to_unsigned(1, 64);   -- header version
        when 16#10# => rdata_v := BOOTROM_BASE;
        when 16#18# => rdata_v := to_unsigned(16#10000#, 64);
        when 16#20# => rdata_v := (others => '0');     -- RAM base
        when 16#28# => rdata_v := x"0000000010000000";  -- SoC base
        when 16#30# => rdata_v := to_unsigned(1, 64);   -- harts wired
        when others => rdata_v := to_unsigned(4, 64);   -- harts shaped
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
    else
      hit_v := false;
    end if;

    bus_rdata <= std_logic_vector(rdata_v);
    if hit_v then bus_hit <= '1'; else bus_hit <= '0'; end if;
  end process comb;

  -- Synchronous state: mtime tick, register writes, claim gateway.
  seq : process(clk)
    variable addr  : u64;
    variable wdata : u64;
    variable size  : natural;
    variable ctx_v : integer;
    variable id_v  : u64;
  begin
    if rising_edge(clk) then
      if rst = '1' then
        mtime_r <= (others => '0');
        msip_r <= (others => '0');
        mtimecmp_r <= (others => (others => '1'));
        gpio_out_r <= (others => '0');
        gpio_oe_r <= (others => '0');
        gpio_mask_r <= (others => '0');
        pri_r <= (others => (others => '0'));
        enable_r <= (others => (others => '0'));
        thr_r <= (others => (others => '0'));
        claimed_r <= (others => -1);
      else
        mtime_r <= mtime_r + 1;          -- write below overrides
        addr := unsigned(bus_addr);
        wdata := unsigned(bus_wdata);
        size := to_integer(unsigned(bus_size));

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
          end if;
        end if;
      end if;
    end if;
  end process seq;

end architecture rtl;
