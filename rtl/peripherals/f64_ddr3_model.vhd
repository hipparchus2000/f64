-- f64_ddr3_model: BEHAVIOURAL DDR3 device model, simulation only.
--
-- Purpose: give f64_ddr3_ctrl (rtl/interfaces) something with
-- memory and protocol rules to be tested against, instead of a
-- testbench that hand-feeds read data.  It models, at command
-- granularity (one command per clk, as the controller issues):
--   * power-up discipline: commands before RESET_N release /
--     CKE high / the MRS2,MRS3,MRS1,MRS0,ZQCL sequence are
--     protocol violations;
--   * per-bank open-row state: ACT to an open bank, READ/WRITE
--     to a closed bank, REF with any bank open, PRE timing
--     (tRAS from ACT, tWR from WRITE), ACT spacing tRRD and
--     READ/WRITE spacing after ACT (tRCD) are checked;
--   * storage: 64-bit words with DM byte masking on WRITE,
--     read data driven READ_LATENCY cycles after the READ
--     command cycle (the controller's capture contract);
--   * refresh deadline: once initialised, more than
--     REFRESH_DEADLINE cycles without a REF is a violation
--     (0 disables the check; real tREFI postponement rules are
--     a datasheet matter, not modelled).
-- Violations are sticky: violation_o goes high, violation_count_o
-- counts them, and a report (severity error) names each one.
-- Data behaviour continues after a violation where it can, so a
-- testbench sees all of them in one run.
--
-- Storage window: the low ROW_WINDOW_BITS of the row address,
-- all bank bits and all column bits index the array, i.e.
-- 2**(ROW_WINDOW_BITS+BANK_BITS+COL_BITS) words.  Addresses
-- outside the window alias into it; testbenches must keep rows
-- inside the window (asserted on ACT).
--
-- This is NOT a PHY and NOT a datasheet model: no DQS, no burst
-- ordering, no DLL/ODT/impedance, no write levelling or read
-- training, no electrical behaviour, timing generics are the
-- same placeholder cycle counts the controller is given.  It
-- proves controller *logic* against command rules; it says
-- nothing about a real device on the Tang Mega SOM (part number
-- still unknown, docs/TANG-MEGA-BOARD-RESEARCH.md section 10),
-- where the Gowin DDR3 IP + its calibration is the expected
-- path and this controller would need a PHY adapter.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_ddr3_model is
  generic (
    ROW_BITS        : positive := 14;
    COL_BITS        : positive := 10;
    BANK_BITS       : positive := 3;
    ROW_WINDOW_BITS : positive := 4;
    READ_LATENCY    : natural  := 8;
    T_RCD           : natural  := 6;
    T_RAS           : natural  := 16;
    T_WR            : natural  := 6;
    T_RRD           : natural  := 4;
    REFRESH_DEADLINE : natural := 0  -- 0 = no deadline check
  );
  port (
    clk           : in  std_logic;
    rst           : in  std_logic;
    ddr_reset_n_i : in  std_logic;
    ddr_cke_i     : in  std_logic;
    ddr_cs_n_i    : in  std_logic;
    ddr_ras_n_i   : in  std_logic;
    ddr_cas_n_i   : in  std_logic;
    ddr_we_n_i    : in  std_logic;
    ddr_ba_i      : in  std_logic_vector(BANK_BITS - 1 downto 0);
    ddr_addr_i    : in  std_logic_vector(ROW_BITS - 1 downto 0);
    ddr_dq_i      : in  std_logic_vector(63 downto 0);
    ddr_dm_i      : in  std_logic_vector(7 downto 0);
    ddr_dq_o      : out std_logic_vector(63 downto 0);
    init_done_o   : out std_logic;
    violation_o   : out std_logic;
    violation_count_o : out natural;
    refresh_count_o   : out natural
  );
end entity f64_ddr3_model;

architecture sim of f64_ddr3_model is
  constant N_BANKS : natural := 2 ** BANK_BITS;
  constant MEM_WORDS : natural :=
    2 ** (ROW_WINDOW_BITS + BANK_BITS + COL_BITS);
  type mem_t is array (0 to MEM_WORDS - 1) of
    std_logic_vector(63 downto 0);
  type row_arr_t is array (0 to N_BANKS - 1) of
    std_logic_vector(ROW_BITS - 1 downto 0);
  type age_arr_t is array (0 to N_BANKS - 1) of natural;

  signal open_r       : std_logic_vector(N_BANKS - 1 downto 0) :=
    (others => '0');
  signal open_row_r   : row_arr_t := (others => (others => '0'));
  signal since_act_r  : age_arr_t := (others => 0);
  signal since_wr_r   : age_arr_t := (others => 0);
  signal since_any_act_r : natural := 0;
  -- Init sequence progress: 0..3 expect MRS ba 2,3,1,0; 4 ZQ; 5 done
  signal init_step_r  : natural range 0 to 5 := 0;
  signal since_ref_r  : natural := 0;
  signal refresh_count_r : natural := 0;
  signal violation_r  : std_logic := '0';
  signal violation_count_r : natural := 0;

  -- Read data pipeline: stage 0 is driven on ddr_dq_o.
  type pipe_t is array (0 to 63) of std_logic_vector(63 downto 0);
  signal pipe_r : pipe_t := (others => (others => '0'));

  function mem_index(row : std_logic_vector(ROW_BITS - 1 downto 0);
                     bank : natural;
                     col : std_logic_vector(ROW_BITS - 1 downto 0))
    return natural is
    variable idx : unsigned(ROW_WINDOW_BITS + BANK_BITS +
                            COL_BITS - 1 downto 0);
  begin
    idx := unsigned(row(ROW_WINDOW_BITS - 1 downto 0)) &
           to_unsigned(bank, BANK_BITS) &
           unsigned(col(COL_BITS - 1 downto 0));
    return to_integer(idx);
  end function;

  function expected_mrs_ba(step : natural) return natural is
  begin
    case step is
      when 0 => return 2;
      when 1 => return 3;
      when 2 => return 1;
      when others => return 0;
    end case;
  end function;
begin
  assert READ_LATENCY >= 1 and READ_LATENCY <= 64
    report "f64_ddr3_model: READ_LATENCY out of pipe range"
    severity failure;
  assert ROW_BITS >= 11 and COL_BITS <= 10
    report "f64_ddr3_model: A10 needs ROW_BITS>=11, COL_BITS<=10"
    severity failure;

  ddr_dq_o <= pipe_r(0);
  init_done_o <= '1' when init_step_r = 5 else '0';
  violation_o <= violation_r;
  violation_count_o <= violation_count_r;
  refresh_count_o <= refresh_count_r;

  main : process (clk)
    -- Storage as a process variable, not a signal: a 128Kx64
    -- signal array exhausts GHDL memory, a variable is 1 MiB.
    variable mem_v : mem_t := (others => (others => '0'));
    variable bank_v : natural range 0 to N_BANKS - 1;
    variable idx_v  : natural;
    variable word_v : std_logic_vector(63 downto 0);
    -- Command decode from RAS/CAS/WE (CS high = deselect/NOP).
    variable cmd_v  : std_logic_vector(2 downto 0);
    procedure violate(msg : string) is
    begin
      violation_r <= '1';
      violation_count_r <= violation_count_r + 1;
      report "DDR3 MODEL VIOLATION: " & msg severity error;
    end procedure;
  begin
    if rising_edge(clk) then
      -- Read pipe always shifts; a READ inserts below.
      for i in 0 to 62 loop
        pipe_r(i) <= pipe_r(i + 1);
      end loop;
      pipe_r(63) <= (others => '0');

      for b in 0 to N_BANKS - 1 loop
        if since_act_r(b) < 1000000 then
          since_act_r(b) <= since_act_r(b) + 1;
        end if;
        if since_wr_r(b) < 1000000 then
          since_wr_r(b) <= since_wr_r(b) + 1;
        end if;
      end loop;
      if since_any_act_r < 1000000 then
        since_any_act_r <= since_any_act_r + 1;
      end if;

      if rst = '1' then
        open_r <= (others => '0');
        init_step_r <= 0;
        since_ref_r <= 0;
        refresh_count_r <= 0;
        violation_r <= '0';
        violation_count_r <= 0;
      else
        bank_v := to_integer(unsigned(ddr_ba_i));
        -- Decode: 0 NOP 1 ACT 2 READ 3 WRITE 4 PRE 5 REF 6 MRS 7 ZQ
        if ddr_cs_n_i = '1' then
          cmd_v := "000";
        elsif ddr_ras_n_i = '0' and ddr_cas_n_i = '1'
              and ddr_we_n_i = '1' then
          cmd_v := "001";
        elsif ddr_ras_n_i = '1' and ddr_cas_n_i = '0'
              and ddr_we_n_i = '1' then
          cmd_v := "010";
        elsif ddr_ras_n_i = '1' and ddr_cas_n_i = '0'
              and ddr_we_n_i = '0' then
          cmd_v := "011";
        elsif ddr_ras_n_i = '0' and ddr_cas_n_i = '1'
              and ddr_we_n_i = '0' then
          cmd_v := "100";
        elsif ddr_ras_n_i = '0' and ddr_cas_n_i = '0'
              and ddr_we_n_i = '1' then
          cmd_v := "101";
        elsif ddr_ras_n_i = '0' and ddr_cas_n_i = '0'
              and ddr_we_n_i = '0' then
          cmd_v := "110";
        else
          cmd_v := "111";  -- RAS/CAS high, WE low: ZQ
        end if;

        -- Refresh deadline (only once initialised).
        if init_step_r = 5 and REFRESH_DEADLINE > 0 then
          if cmd_v = "101" then
            since_ref_r <= 0;
          elsif since_ref_r > REFRESH_DEADLINE then
            violate("refresh deadline missed");
            since_ref_r <= 0;  -- report once per deadline window
          else
            since_ref_r <= since_ref_r + 1;
          end if;
        end if;

        if cmd_v /= "000" then
          if ddr_reset_n_i = '0' then
            violate("command while RESET_N low");
          end if;
          if ddr_cke_i = '0' then
            violate("command while CKE low");
          end if;
        end if;

        case cmd_v is
          when "110" =>  -- MRS
            if init_step_r > 3 then
              violate("MRS after init sequence");
            elsif bank_v /= expected_mrs_ba(init_step_r) then
              violate("MRS order: expected BA " &
                      integer'image(expected_mrs_ba(init_step_r)) &
                      " got " & integer'image(bank_v));
              init_step_r <= init_step_r + 1;
            else
              init_step_r <= init_step_r + 1;
            end if;
          when "111" =>  -- ZQ
            if init_step_r /= 4 then
              violate("ZQ out of sequence");
            else
              if ddr_addr_i(10) /= '1' then
                violate("ZQ without A10 (not ZQCL)");
              end if;
              init_step_r <= 5;
              since_ref_r <= 0;
            end if;
          when "001" =>  -- ACT
            if init_step_r /= 5 then
              violate("ACT before init complete");
            end if;
            if open_r(bank_v) = '1' then
              violate("ACT to open bank " & integer'image(bank_v));
            end if;
            if since_any_act_r < T_RRD then
              violate("tRRD violated");
            end if;
            assert unsigned(ddr_addr_i(ROW_BITS - 1 downto
                                        ROW_WINDOW_BITS)) = 0
              report "f64_ddr3_model: row outside storage window"
              severity failure;
            open_r(bank_v) <= '1';
            open_row_r(bank_v) <= ddr_addr_i;
            since_act_r(bank_v) <= 0;
            since_any_act_r <= 0;
          when "010" | "011" =>  -- READ / WRITE
            if init_step_r /= 5 then
              violate("READ/WRITE before init complete");
            end if;
            if open_r(bank_v) = '0' then
              violate("READ/WRITE to closed bank " &
                      integer'image(bank_v));
            end if;
            if since_act_r(bank_v) < T_RCD then
              violate("tRCD violated");
            end if;
            if ddr_addr_i(10) = '1' then
              violate("auto-precharge (A10) not modelled");
            end if;
            idx_v := mem_index(open_row_r(bank_v), bank_v,
                               ddr_addr_i);
            if cmd_v = "011" then
              word_v := mem_v(idx_v);
              for i in 0 to 7 loop
                if ddr_dm_i(i) = '0' then
                  word_v(i * 8 + 7 downto i * 8) :=
                    ddr_dq_i(i * 8 + 7 downto i * 8);
                end if;
              end loop;
              mem_v(idx_v) := word_v;
              since_wr_r(bank_v) <= 0;
            else
              -- Drive so the controller captures it
              -- READ_LATENCY cycles after the READ cycle:
              -- sampled here at the edge ending the READ cycle,
              -- data must be on dq during the cycle that ends
              -- READ_LATENCY edges later.
              pipe_r(READ_LATENCY - 1) <= mem_v(idx_v);
            end if;
          when "100" =>  -- PRE
            for b in 0 to N_BANKS - 1 loop
              if open_r(b) = '1'
                 and (ddr_addr_i(10) = '1' or b = bank_v) then
                if since_act_r(b) < T_RAS then
                  violate("tRAS violated on PRE bank " &
                          integer'image(b));
                end if;
                if since_wr_r(b) < T_WR then
                  violate("tWR violated on PRE bank " &
                          integer'image(b));
                end if;
              end if;
            end loop;
            if ddr_addr_i(10) = '1' then
              open_r <= (others => '0');
            else
              open_r(bank_v) <= '0';
            end if;
          when "101" =>  -- REF
            if init_step_r /= 5 then
              violate("REF before init complete");
            end if;
            if open_r /= (open_r'range => '0') then
              violate("REF with a bank open");
            end if;
            refresh_count_r <= refresh_count_r + 1;
          when others =>
            null;  -- NOP
        end case;
      end if;
    end if;
  end process main;
end architecture sim;
