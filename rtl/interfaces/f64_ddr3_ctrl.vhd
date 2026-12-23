-- f64_ddr3_ctrl: DDR3 controller SKELETON (pre-board).
--
-- Backend: the same held-beat protocol as f64_bram_backend --
-- be_req_valid_i is held with address/write/data/size stable
-- until be_ready_o pulses for one cycle, then valid drops for
-- at least a cycle before the next beat.  Beats are 64-bit;
-- be_req_size_i is a byte count from the address lane, writes
-- turn it into DM mask bits.  During init and refresh the beat
-- is simply not accepted (ready stays low), which is the stall
-- mechanism; there is no separate stall input.
--
-- DDR side: command outputs only (CS/RAS/CAS/WE, BA, A, CKE,
-- RESET_N, ODT tied low) plus a plain dq_o/dm_o write-data
-- window and dq_i read-data input.  There is NO PHY: no DQS
-- generation/capture, no write levelling, no read calibration,
-- no DLL/impedance control beyond issuing a ZQCL command, and
-- no claim that any real device would train or meet timing.
-- READ_LATENCY folds CAS latency + PHY capture into one number:
-- dq_i must carry the read beat during the cycle READ_LATENCY
-- cycles after the READ command cycle.  dq_o/dm_o are held from
-- the WRITE command cycle through the write-recovery wait.
--
-- Behaviour modelled: power-up sequence shape (RESET_N, CKE,
-- MRS2, MRS3, MRS1, MRS0, ZQCL, waits), one open row tracked
-- PER BANK (hit / miss with single-bank PRE+ACT / closed with
-- ACT, so beats to different banks do not close each other's
-- rows), tRCD/tRP/tRAS/tWR waits per bank, tRRD between ACTs,
-- periodic refresh (precharge-all then REF, serviced between
-- beats, so postponement is bounded by one beat).  No command
-- reordering, no bank-group/tFAW modelling, no auto-precharge
-- (A10 low on READ/WRITE; needs COL_BITS <= 10 and
-- ROW_BITS >= 11 so A10 exists).  Verified against the
-- behavioural device model in rtl/peripherals/f64_ddr3_model.vhd
-- (tb_ddr3_system) as well as tb_ddr3_ctrl here.
-- Address map: {row, bank, column, byte lane[2:0]}.
--
-- Every timing generic and MRS value is a PLACEHOLDER in clk
-- cycles: the real numbers come from the chosen device's
-- datasheet and the actual controller clock, neither of which
-- is decided.  Burst length / device width are assumed to make
-- one column access cover a 64-bit beat; that too is undecided.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity f64_ddr3_ctrl is
  generic (
    ROW_BITS  : positive := 14;
    COL_BITS  : positive := 10;
    BANK_BITS : positive := 3;
    -- Placeholder cycle counts (see header).
    INIT_RESET_CYCLES : natural := 100;
    INIT_CKE_CYCLES   : natural := 100;
    INIT_MRS_GAP      : natural := 8;
    INIT_ZQ_CYCLES    : natural := 64;
    T_RCD             : natural := 6;
    T_RP              : natural := 6;
    T_RAS             : natural := 16;
    T_WR              : natural := 6;
    T_RRD             : natural := 4;
    T_RFC             : natural := 64;
    READ_LATENCY      : natural := 8;
    REFRESH_INTERVAL  : natural := 1024;
    -- Placeholder mode-register values (CL etc. undecided).
    MRS0_VALUE : natural := 0;
    MRS1_VALUE : natural := 0;
    MRS2_VALUE : natural := 0;
    MRS3_VALUE : natural := 0
  );
  port (
    clk : in std_logic;
    rst : in std_logic;  -- synchronous, active high
    -- Held-beat backend (as f64_bram_backend)
    be_req_valid_i : in  std_logic;
    be_req_write_i : in  std_logic;
    be_req_addr_i  : in  std_logic_vector(63 downto 0);
    be_req_wdata_i : in  std_logic_vector(63 downto 0);
    be_req_size_i  : in  std_logic_vector(3 downto 0);
    be_ready_o     : out std_logic;
    be_rdata_o     : out std_logic_vector(63 downto 0);
    init_done_o    : out std_logic;
    busy_o         : out std_logic;
    refresh_o      : out std_logic;
    -- DDR3 command/data pins (no PHY, see header)
    ddr_reset_n_o : out std_logic;
    ddr_cke_o     : out std_logic;
    ddr_cs_n_o    : out std_logic;
    ddr_ras_n_o   : out std_logic;
    ddr_cas_n_o   : out std_logic;
    ddr_we_n_o    : out std_logic;
    ddr_ba_o      : out std_logic_vector(BANK_BITS - 1 downto 0);
    ddr_addr_o    : out std_logic_vector(ROW_BITS - 1 downto 0);
    ddr_odt_o     : out std_logic;
    ddr_dq_o      : out std_logic_vector(63 downto 0);
    ddr_dm_o      : out std_logic_vector(7 downto 0);
    ddr_dq_i      : in  std_logic_vector(63 downto 0);
    -- Encoded command for test/debug: 0 NOP 1 ACT 2 READ
    -- 3 WRITE 4 PRE 5 REF 6 MRS 7 ZQ
    ddr_cmd_o     : out std_logic_vector(2 downto 0)
  );
end entity f64_ddr3_ctrl;

architecture rtl of f64_ddr3_ctrl is
  type state_t is (
    S_INIT_RESET, S_INIT_CKE_WAIT, S_INIT_CKE, S_INIT_MRS,
    S_INIT_MRS_GAP, S_INIT_ZQ, S_INIT_ZQ_WAIT,
    S_IDLE, S_PRE_HOLD, S_PRE, S_PRE_WAIT, S_ACT_HOLD, S_ACT,
    S_RCD_WAIT,
    S_RDWR, S_RD_WAIT, S_WR_WAIT, S_REF, S_REF_WAIT,
    S_DONE);
  signal state_r : state_t := S_INIT_RESET;
  signal timer_r : natural := 0;
  signal mrs_idx_r : natural range 0 to 3 := 0;

  signal init_done_r : std_logic := '0';
  signal ready_r     : std_logic := '0';
  signal rdata_r     : std_logic_vector(63 downto 0) :=
    (others => '0');

  -- Latched beat
  signal beat_write_r : std_logic := '0';
  signal beat_row_r   : std_logic_vector(ROW_BITS - 1 downto 0) :=
    (others => '0');
  signal beat_bank_r  : std_logic_vector(BANK_BITS - 1 downto 0) :=
    (others => '0');
  signal beat_col_r   : std_logic_vector(COL_BITS - 1 downto 0) :=
    (others => '0');
  signal beat_wdata_r : std_logic_vector(63 downto 0) :=
    (others => '0');
  signal beat_dm_r    : std_logic_vector(7 downto 0) :=
    (others => '1');

  -- Open-row tracking, one row per bank.
  constant N_BANKS : natural := 2 ** BANK_BITS;
  type row_arr_t is array (0 to N_BANKS - 1) of
    std_logic_vector(ROW_BITS - 1 downto 0);
  type age_arr_t is array (0 to N_BANKS - 1) of natural;
  signal open_valid_r : std_logic_vector(N_BANKS - 1 downto 0) :=
    (others => '0');
  signal open_row_r   : row_arr_t := (others => (others => '0'));
  signal since_act_r  : age_arr_t := (others => 0);  -- saturating
  signal since_wr_r   : age_arr_t := (others => 0);  -- saturating
  signal since_any_act_r : natural := 0;  -- for tRRD, saturating
  signal pre_for_ref_r : std_logic := '0';
  signal pre_all_r     : std_logic := '0';
  signal pre_bank_r    : natural range 0 to N_BANKS - 1 := 0;

  signal refresh_timer_r   : natural := 0;
  signal refresh_pending_r : std_logic := '0';

  signal cmd_r   : std_logic_vector(2 downto 0) := "000";
  signal ba_r    : std_logic_vector(BANK_BITS - 1 downto 0) :=
    (others => '0');
  signal addr_r  : std_logic_vector(ROW_BITS - 1 downto 0) :=
    (others => '0');
  signal cke_r   : std_logic := '0';
  signal reset_n_r : std_logic := '0';

  function mrs_value(idx : natural) return natural is
  begin
    case idx is
      when 0 => return MRS2_VALUE;  -- order: MRS2,3,1,0
      when 1 => return MRS3_VALUE;
      when 2 => return MRS1_VALUE;
      when others => return MRS0_VALUE;
    end case;
  end function;
  function mrs_bank(idx : natural) return natural is
  begin
    case idx is
      when 0 => return 2;
      when 1 => return 3;
      when 2 => return 1;
      when others => return 0;
    end case;
  end function;
begin
  be_ready_o    <= ready_r;
  be_rdata_o    <= rdata_r;
  init_done_o   <= init_done_r;
  busy_o        <= '0' when state_r = S_IDLE else '1';
  refresh_o     <= '1' when state_r = S_REF
                         or state_r = S_REF_WAIT
                         or (state_r = S_PRE_HOLD
                             and pre_for_ref_r = '1')
                         or (state_r = S_PRE
                             and pre_for_ref_r = '1')
                         or (state_r = S_PRE_WAIT
                             and pre_for_ref_r = '1')
                   else '0';
  ddr_reset_n_o <= reset_n_r;
  ddr_cke_o     <= cke_r;
  ddr_ba_o      <= ba_r;
  ddr_addr_o    <= addr_r;
  ddr_odt_o     <= '0';
  ddr_cmd_o     <= cmd_r;
  ddr_dq_o      <= beat_wdata_r;
  ddr_dm_o      <= beat_dm_r;
  -- RAS/CAS/WE encoding per DDR3 command table.
  ddr_cs_n_o  <= '1' when cmd_r = "000" else '0';
  ddr_ras_n_o <= '0' when cmd_r = "001" or cmd_r = "100"
                       or cmd_r = "101" or cmd_r = "110"
                 else '1';
  ddr_cas_n_o <= '0' when cmd_r = "010" or cmd_r = "011"
                       or cmd_r = "101" or cmd_r = "110"
                 else '1';
  ddr_we_n_o  <= '0' when cmd_r = "011" or cmd_r = "100"
                       or cmd_r = "110" or cmd_r = "111"
                 else '1';

  main : process (clk)
    variable lane_v : natural range 0 to 7;
    variable size_v : natural range 0 to 15;
    variable dm_v   : std_logic_vector(7 downto 0);
    variable bank_v : natural range 0 to N_BANKS - 1;
    variable pre_ok_v : boolean;
  begin
    if rising_edge(clk) then
      cmd_r   <= "000";  -- NOP unless a state issues a command
      ready_r <= '0';
      -- Saturating age counters for tRAS / tWR (per bank) / tRRD.
      for b in 0 to N_BANKS - 1 loop
        if since_act_r(b) < T_RAS + 1 then
          since_act_r(b) <= since_act_r(b) + 1;
        end if;
        if since_wr_r(b) < T_WR + 1 then
          since_wr_r(b) <= since_wr_r(b) + 1;
        end if;
      end loop;
      if since_any_act_r < T_RRD + 1 then
        since_any_act_r <= since_any_act_r + 1;
      end if;
      -- Refresh timer runs once initialised.
      if init_done_r = '1' and rst = '0' then
        if refresh_timer_r = 0 then
          refresh_pending_r <= '1';
          refresh_timer_r   <= REFRESH_INTERVAL;
        else
          refresh_timer_r <= refresh_timer_r - 1;
        end if;
      end if;

      if rst = '1' then
        state_r           <= S_INIT_RESET;
        timer_r           <= INIT_RESET_CYCLES;
        init_done_r       <= '0';
        open_valid_r      <= (others => '0');
        refresh_pending_r <= '0';
        refresh_timer_r   <= REFRESH_INTERVAL;
        cke_r             <= '0';
        reset_n_r         <= '0';
        mrs_idx_r         <= 0;
      else
        case state_r is
          ------------------------------------------------------
          when S_INIT_RESET =>
            reset_n_r <= '0';
            cke_r     <= '0';
            if timer_r = 0 then
              state_r <= S_INIT_CKE_WAIT;
              timer_r <= INIT_CKE_CYCLES;
            else
              timer_r <= timer_r - 1;
            end if;
          when S_INIT_CKE_WAIT =>
            reset_n_r <= '1';
            cke_r     <= '0';
            if timer_r = 0 then
              state_r <= S_INIT_CKE;
              timer_r <= INIT_CKE_CYCLES;
            else
              timer_r <= timer_r - 1;
            end if;
          when S_INIT_CKE =>
            cke_r <= '1';
            if timer_r = 0 then
              state_r   <= S_INIT_MRS;
              mrs_idx_r <= 0;
            else
              timer_r <= timer_r - 1;
            end if;
          when S_INIT_MRS =>
            cmd_r  <= "110";
            ba_r   <= std_logic_vector(
                        to_unsigned(mrs_bank(mrs_idx_r),
                                    BANK_BITS));
            addr_r <= std_logic_vector(
                        to_unsigned(mrs_value(mrs_idx_r),
                                    ROW_BITS));
            state_r <= S_INIT_MRS_GAP;
            timer_r <= INIT_MRS_GAP;
          when S_INIT_MRS_GAP =>
            if timer_r = 0 then
              if mrs_idx_r = 3 then
                state_r <= S_INIT_ZQ;
              else
                mrs_idx_r <= mrs_idx_r + 1;
                state_r   <= S_INIT_MRS;
              end if;
            else
              timer_r <= timer_r - 1;
            end if;
          when S_INIT_ZQ =>
            cmd_r   <= "111";
            addr_r  <= (others => '1');  -- A10=1: ZQCL
            state_r <= S_INIT_ZQ_WAIT;
            timer_r <= INIT_ZQ_CYCLES;
          when S_INIT_ZQ_WAIT =>
            if timer_r = 0 then
              init_done_r <= '1';
              state_r     <= S_IDLE;
            else
              timer_r <= timer_r - 1;
            end if;

          ------------------------------------------------------
          when S_IDLE =>
            if refresh_pending_r = '1' then
              refresh_pending_r <= '0';
              pre_for_ref_r     <= '1';
              pre_all_r         <= '1';
              if open_valid_r /= (open_valid_r'range => '0') then
                state_r <= S_PRE_HOLD;
              else
                state_r <= S_REF;
              end if;
            elsif be_req_valid_i = '1' then
              beat_write_r <= be_req_write_i;
              beat_wdata_r <= be_req_wdata_i;
              beat_col_r   <= be_req_addr_i(COL_BITS + 2 downto 3);
              beat_bank_r  <= be_req_addr_i(
                                COL_BITS + BANK_BITS + 2 downto
                                COL_BITS + 3);
              beat_row_r   <= be_req_addr_i(
                                COL_BITS + BANK_BITS + ROW_BITS + 2
                                downto COL_BITS + BANK_BITS + 3);
              lane_v := to_integer(
                          unsigned(be_req_addr_i(2 downto 0)));
              size_v := to_integer(unsigned(be_req_size_i));
              dm_v := (others => '1');
              for i in 0 to 7 loop
                if i >= lane_v and i < lane_v + size_v then
                  dm_v(i) := '0';
                end if;
              end loop;
              beat_dm_r     <= dm_v;
              pre_for_ref_r <= '0';
              pre_all_r     <= '0';
              bank_v := to_integer(unsigned(be_req_addr_i(
                          COL_BITS + BANK_BITS + 2 downto
                          COL_BITS + 3)));
              pre_bank_r <= bank_v;
              if open_valid_r(bank_v) = '1'
                 and open_row_r(bank_v) = be_req_addr_i(
                       COL_BITS + BANK_BITS + ROW_BITS + 2 downto
                       COL_BITS + BANK_BITS + 3) then
                state_r <= S_RDWR;             -- row hit
              elsif open_valid_r(bank_v) = '1' then
                state_r <= S_PRE_HOLD;         -- row miss, this bank
              else
                state_r <= S_ACT_HOLD;         -- closed bank
              end if;
            end if;

          when S_PRE_HOLD =>
            -- Wait out tRAS (from ACT) and tWR (from WRITE) for
            -- the bank being precharged, or every open bank for
            -- precharge-all before refresh.
            pre_ok_v := true;
            for b in 0 to N_BANKS - 1 loop
              if open_valid_r(b) = '1'
                 and (pre_all_r = '1' or b = pre_bank_r)
                 and (since_act_r(b) < T_RAS
                      or since_wr_r(b) < T_WR) then
                pre_ok_v := false;
              end if;
            end loop;
            if pre_ok_v then
              state_r <= S_PRE;
            end if;
          when S_PRE =>
            cmd_r <= "100";
            ba_r  <= std_logic_vector(
                       to_unsigned(pre_bank_r, BANK_BITS));
            if pre_all_r = '1' then
              addr_r       <= (10 => '1', others => '0');
              open_valid_r <= (others => '0');
            else
              addr_r <= (others => '0');  -- A10=0: single bank
              open_valid_r(pre_bank_r) <= '0';
            end if;
            state_r <= S_PRE_WAIT;
            timer_r <= T_RP;
          when S_PRE_WAIT =>
            if timer_r = 0 then
              if pre_for_ref_r = '1' then
                state_r <= S_REF;
              else
                state_r <= S_ACT_HOLD;
              end if;
            else
              timer_r <= timer_r - 1;
            end if;
          when S_ACT_HOLD =>
            if since_any_act_r >= T_RRD then
              state_r <= S_ACT;
            end if;
          when S_ACT =>
            cmd_r        <= "001";
            ba_r         <= beat_bank_r;
            addr_r       <= beat_row_r;
            bank_v       := to_integer(unsigned(beat_bank_r));
            open_valid_r(bank_v) <= '1';
            open_row_r(bank_v)   <= beat_row_r;
            since_act_r(bank_v)  <= 0;
            since_any_act_r      <= 0;
            state_r      <= S_RCD_WAIT;
            timer_r      <= T_RCD;
          when S_RCD_WAIT =>
            if timer_r = 0 then
              state_r <= S_RDWR;
            else
              timer_r <= timer_r - 1;
            end if;
          when S_RDWR =>
            ba_r   <= beat_bank_r;
            addr_r <= (others => '0');
            addr_r(COL_BITS - 1 downto 0) <= beat_col_r;
            if beat_write_r = '1' then
              cmd_r      <= "011";
              since_wr_r(to_integer(unsigned(beat_bank_r))) <= 0;
              state_r    <= S_WR_WAIT;
              timer_r    <= T_WR;
            else
              cmd_r   <= "010";
              state_r <= S_RD_WAIT;
              timer_r <= READ_LATENCY;
            end if;
          when S_RD_WAIT =>
            if timer_r = 0 then
              rdata_r <= ddr_dq_i;
              ready_r <= '1';
              state_r <= S_DONE;
            else
              timer_r <= timer_r - 1;
            end if;
          when S_WR_WAIT =>
            if timer_r = 0 then
              ready_r <= '1';
              state_r <= S_DONE;
            else
              timer_r <= timer_r - 1;
            end if;
          when S_REF =>
            cmd_r   <= "101";
            state_r <= S_REF_WAIT;
            timer_r <= T_RFC;
          when S_REF_WAIT =>
            if timer_r = 0 then
              state_r <= S_IDLE;
            else
              timer_r <= timer_r - 1;
            end if;
          when S_DONE =>
            if be_req_valid_i = '0' then
              state_r <= S_IDLE;
            end if;
        end case;
      end if;
    end if;
  end process main;
end architecture rtl;
