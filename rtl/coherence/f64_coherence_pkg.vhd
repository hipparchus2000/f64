-- f64 coherence slice C1 -- shared types (docs/COHERENCE-SLICE.md)
--
-- SIMULATION-GRADE. No LUT/Fmax claim. This package defines the memory
-- port contract that a future core integration (slice C2) must speak;
-- nothing here is wired into f64_core yet, and the single-core gate is
-- untouched by this slice.
--
-- Contract summary (per hart, one outstanding transaction at a time;
-- the requester holds req.valid until it sees rsp.valid):
--   PrRd miss        -> TXN_BUS_RD    grant S (shared) or E (exclusive)
--   PrWr miss        -> TXN_BUS_RDX   grant M, all other copies invalidated
--   PrWr hit in S    -> TXN_BUS_UPGR  grant M, other S copies invalidated
--   PrWr hit in E    -> no transaction, silent E->M in the L1
--   evict M          -> TXN_WRITEBACK line data returned to L2, grant I
--   evict S/E        -> TXN_EVICT     present bit dropped, grant I
--   AMO              -> TXN_AMO       executed serially at the L2
--                                     coherence point, old value returned,
--                                     grant I (line not cached by requester;
--                                     requester must not hold a copy, i.e.
--                                     self-evict first -- see directory)
--   LR               -> TXN_BUS_RD + L1 records a reservation
--   SC               -> TXN_BUS_UPGR/RDX if the reservation survived,
--                       no transaction (fail) if it was cleared
--
-- Snoops (directory -> L1s): the directory asserts snoop_valid for the
-- targeted harts and holds it until every target has acked with
-- snoop_rsp.valid. SNP_SHARE = downgrade M/E to S and flush if dirty;
-- SNP_INVALIDATE = drop the copy, flush if dirty. An L1 must ack snoops
-- even while its own request is outstanding (only AMO requesters are
-- exempt by the self-evict rule above; they can still be snooped for
-- other lines in a future pipelined design, so ack-always is the rule).
--
-- Reservation hook: on any invalidate-class transaction the directory
-- pulses resv_clear for every non-requesting hart with the line address;
-- an L1 whose reservation matches must drop it (SC then fails).
--
-- Payload width: DATA_W=64 models one 64-bit word slot per line for C1
-- transaction testing. Widening to a full 64-byte line is a parameter
-- change at integration time, not a protocol change.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package f64_coherence_pkg is

  constant COH_ADDR_W : natural := 64;
  constant COH_DATA_W : natural := 64;
  constant COH_ID_W   : natural := 4;   -- transaction id, echoed in rsp

  -- MESI states held in L1 D-cache tags (2 bits/line at integration).
  -- I-cache is S/I only and takes SNP_INVALIDATE; it never owns.
  type mesi_t is (MESI_I, MESI_S, MESI_E, MESI_M);

  type coh_txn_t is (
    TXN_NONE,
    TXN_BUS_RD,     -- read miss: share or exclusive-clean grant
    TXN_BUS_RDX,    -- read-for-ownership: exclusive dirty grant, invalidate others
    TXN_BUS_UPGR,   -- S -> M upgrade: invalidate other sharers
    TXN_WRITEBACK,  -- evict dirty line: data -> L2
    TXN_EVICT,      -- evict clean line: drop present bit
    TXN_AMO         -- atomic op executed at L2, old value returned
  );

  type amo_op_t is (AMO_ADD, AMO_SWAP, AMO_AND, AMO_OR, AMO_XOR);

  type snoop_kind_t is (SNP_NONE, SNP_SHARE, SNP_INVALIDATE);

  -- Hart -> directory request. wdata carries writeback line data or the
  -- AMO operand; it is ignored for BusRd/BusRdX/BusUpgr/Evict (a writing
  -- hart writes its local M copy after the grant, MESI-style).
  type coh_req_t is record
    valid  : std_logic;
    txn    : coh_txn_t;
    addr   : std_logic_vector(COH_ADDR_W - 1 downto 0);
    wdata  : std_logic_vector(COH_DATA_W - 1 downto 0);
    amo_op : amo_op_t;
    id     : std_logic_vector(COH_ID_W - 1 downto 0);
  end record;

  -- Directory -> hart response, valid for exactly one cycle.
  -- data = line data on BusRd/BusRdX/BusUpgr grants, old value on AMO.
  type coh_rsp_t is record
    valid       : std_logic;
    grant_state : mesi_t;
    data        : std_logic_vector(COH_DATA_W - 1 downto 0);
    id          : std_logic_vector(COH_ID_W - 1 downto 0);
  end record;

  type coh_snoop_req_t is record
    valid : std_logic;
    kind  : snoop_kind_t;
    addr  : std_logic_vector(COH_ADDR_W - 1 downto 0);
  end record;

  -- L1 -> directory snoop acknowledgement (one-cycle pulse).
  -- dirty='1' with data = flushed line data when giving up an M copy.
  type coh_snoop_rsp_t is record
    valid : std_logic;
    dirty : std_logic;
    data  : std_logic_vector(COH_DATA_W - 1 downto 0);
  end record;

  -- Unconstrained arrays; entities constrain them with N_HARTS (2..8).
  type coh_req_array_t       is array (natural range <>) of coh_req_t;
  type coh_rsp_array_t       is array (natural range <>) of coh_rsp_t;
  type coh_snoop_req_array_t is array (natural range <>) of coh_snoop_req_t;
  type coh_snoop_rsp_array_t is array (natural range <>) of coh_snoop_rsp_t;

  constant COH_REQ_IDLE : coh_req_t :=
    (valid => '0', txn => TXN_NONE, addr => (others => '0'),
     wdata => (others => '0'), amo_op => AMO_ADD, id => (others => '0'));
  constant COH_RSP_IDLE : coh_rsp_t :=
    (valid => '0', grant_state => MESI_I,
     data => (others => '0'), id => (others => '0'));
  constant COH_SNP_REQ_IDLE : coh_snoop_req_t :=
    (valid => '0', kind => SNP_NONE, addr => (others => '0'));
  constant COH_SNP_RSP_IDLE : coh_snoop_rsp_t :=
    (valid => '0', dirty => '0', data => (others => '0'));

  -- 2-bit tag encoding for the eventual L1 tag store.
  function mesi_encode(s : mesi_t) return std_logic_vector;
  function mesi_decode(v : std_logic_vector(1 downto 0)) return mesi_t;
  function amo_apply(op : amo_op_t;
                     old_v : std_logic_vector(COH_DATA_W - 1 downto 0);
                     operand : std_logic_vector(COH_DATA_W - 1 downto 0))
    return std_logic_vector;

end package f64_coherence_pkg;

package body f64_coherence_pkg is

  function mesi_encode(s : mesi_t) return std_logic_vector is
  begin
    case s is
      when MESI_I => return "00";
      when MESI_S => return "01";
      when MESI_E => return "10";
      when MESI_M => return "11";
    end case;
  end function;

  function mesi_decode(v : std_logic_vector(1 downto 0)) return mesi_t is
  begin
    case v is
      when "01"   => return MESI_S;
      when "10"   => return MESI_E;
      when "11"   => return MESI_M;
      when others => return MESI_I;
    end case;
  end function;

  function amo_apply(op : amo_op_t;
                     old_v : std_logic_vector(COH_DATA_W - 1 downto 0);
                     operand : std_logic_vector(COH_DATA_W - 1 downto 0))
    return std_logic_vector is
  begin
    case op is
      when AMO_ADD  => return std_logic_vector(unsigned(old_v) + unsigned(operand));
      when AMO_SWAP => return operand;
      when AMO_AND  => return old_v and operand;
      when AMO_OR   => return old_v or operand;
      when AMO_XOR  => return old_v xor operand;
    end case;
  end function;

end package body f64_coherence_pkg;
