/*
Tenstorrent CONFIDENTIAL
__________________
 Tenstorrent Inc.
 All Rights Reserved.

NOTICE:  All information contained herein is, and remains
the property of Tenstorrent Inc.  The intellectual
and technical concepts contained
herein are proprietary to Tenstorrent Inc.
and may be covered by U.S., Canadian and Foreign Patents,
patents in process, and are protected by trade secret or copyright law.
Dissemination of this information or reproduction of this material
is strictly forbidden unless prior written permission is obtained
from Tenstorrent Inc.
*/

package boom.v4.vec.generated.lsu

import chisel3._
import chisel3.util._
import chisel3.layer

import org.chipsalliance.cde.config.Parameters

import boom.v4.common._
import boom.v4.exu.BrUpdateInfo
import boom.v4.lsu.{VecLsuCoreIO, GetRealLSQIdx, IsOlderLSU, EntryValidFromAge}
import boom.v4.util.{GetNewBrMask, IsKilledByBranch, UpdateBrMask}
import boom.v4.vec.generated.{VecElemAccess, VecMemAccess, VecRangeEntry, VecException, IntWbSnoop, VecRobFlags, VecGroupDone, VecTrace}
import boom.v4.vec.formal.{BoomSvaLayer, VecLsuChecks}
import freechips.rocketchip.util.PlusArg

// GENERATED from src/main/nlhdl/vec/lsu/VecLsu.nlhdl.scala. Do not
// hand-edit; regenerate via the nlhdl gen-rtl flow instead.

class VecLsuVlWb(implicit p: Parameters) extends BoomBundle
{
  val pvl = UInt(vlPregSz.W)
  val vl  = UInt(vecVLSz.W)
}

class VecLsuVrfWrite(implicit p: Parameters) extends BoomBundle
{
  val addr = UInt(vecPregSz.W)
  val data = UInt(vecVLen.W)
  val mask = UInt((vecVLen / 8).W)
}

class VecLsuIO(implicit p: Parameters) extends BoomBundle
{
  val dis_uops = Input(Vec(coreWidth, Valid(new MicroOp())))
  val dis_fire = Input(Vec(coreWidth, Bool()))
  val dis_ok   = Output(Vec(coreWidth, Bool()))

  val iss_ld = Input(Valid(new MicroOp()))
  val iss_st = Input(Valid(new MicroOp()))

  //@req-spec-lsu.k2b
  // WHICH STQ ENTRIES HAVE HAD THEIR AGEN CAPTURE. `stDgenBaseVld`, exported so
  // the issue seam can order the DGEN grant behind the AGEN pass's operand read.
  // VecStoreDgenPath previously gated `dgen_request` on `!fu_agen` alone, which
  // orders the two GRANTS but not the grant against `stOpPulse` -- the DGEN then
  // reads `stDgenBaseTbl`/`stDgenVlTbl` before either was written, which is a wild
  // store with a garbage length, and the assertion at the capture site says so.
  val st_dgen_base_vld = Output(UInt(numStqEntries.W))

  //@req-spec-lsu.k2b
  // CAN VecDgen ACCEPT A DGEN GRANT THIS CYCLE. `VecDgen.io.req.ready` is
  // `!req_valid` -- it holds ONE op at a time -- while the store issue grant is
  // fire-and-forget with no ready back, so a DGEN granted into a busy VecDgen is
  // DROPPED ON THE FLOOR and that store's data half never enqueues. The store then
  // reaches its post-commit write pass with an empty data queue and parks the drain
  // pointer forever, which stalls every younger store behind it and finally the ROB.
  val st_dgen_ready = Output(Bool())

  val brupdate       = Input(new BrUpdateInfo)
  val rob_flush      = Input(Bool())
  val rob_flush_kill = Input(Bool())
  val commit_valids  = Input(Vec(coreWidth, Bool()))
  val commit_uops    = Input(Vec(coreWidth, new MicroOp()))
  val rob_head_idx   = Input(UInt(robAddrSz.W))
  val rob_pnr_idx    = Input(UInt(robAddrSz.W))

  val int_rf_read_req = Vec(4, Decoupled(UInt(ipregSz.W)))
  val int_rf_read_rsp = Input(Vec(4, UInt(xLen.W)))
  val int_wb_snoop    = Input(Vec(numIrfWritePorts, Valid(new IntWbSnoop)))

  val vl_read_addr = Output(Vec(2, UInt(vlPregSz.W)))
  val vl_read_data = Input(Vec(2, UInt(vecVLSz.W)))
  val vl_wb        = Output(Valid(new VecLsuVlWb))

  val vrf_r0_req  = Output(Valid(UInt(vecPregSz.W)))
  val vrf_r0_resp = Input(Valid(UInt(vecVLen.W)))
  val vrf_r1_req  = Output(Valid(UInt(vecPregSz.W)))
  val vrf_r1_resp = Input(UInt(vecVLen.W))
  val vrf_r2_req  = Output(Valid(UInt(vecPregSz.W)))
  val vrf_r2_resp = Input(UInt(vecVLen.W))
  val vrf_r3_req  = Output(Valid(UInt(vecPregSz.W)))
  val vrf_r3_gnt  = Input(Bool())
  val vrf_r3_resp = Input(Valid(UInt(vecVLen.W)))
  val vrf_r4_req  = Output(Valid(UInt(vecPregSz.W)))
  val vrf_r4_resp = Input(UInt(vecVLen.W))
  val vrf_w0      = Output(Valid(new VecLsuVrfWrite))
  val vrf_w1      = if (lsuWidth == 2) Some(Output(Valid(new VecLsuVrfWrite))) else None

  val lsu_vec = Flipped(new VecLsuCoreIO)

  val vec_clr_bsy        = Output(Vec(2, Valid(UInt(robAddrSz.W))))
  val vec_group_done     = Output(Vec(2, Valid(new VecGroupDone)))
  val vec_rob_flags      = Output(Vec(2, Valid(new VecRobFlags)))
  val vec_clr_unsafe     = Output(Valid(UInt(robAddrSz.W)))
  val vec_xcpt           = Output(Valid(new VecException))
  val lsu_fencei_rdy_vec = Output(Bool())
}

class VecLsu(
  // Cycles a load lane may be refused by the D$ arbiter with a beat pending
  // before that counts as a deadlock; 0 disables (no register emitted).
  val ldAcceptWatchdog: Int = 4096
)(implicit p: Parameters) extends BoomModule
{
  require(usingRVV, "VecLsu: elaborates only under usingRVV")

  val io = IO(new VecLsuIO)

  //@req-spec-lsu.a13
  require((dcacheArbiterMode == "single" && lsuWidth == 1) || (dcacheArbiterMode == "dual-dynamic" && lsuWidth == 2),
    s"VecLsu: dcacheArbiterMode ($dcacheArbiterMode) must agree with lsuWidth ($lsuWidth)")

  val queuePorts = lsuWidth
  val addrWidth    = (new VecElemAccess).getWidth
  val rangeWidth   = (new VecRangeEntry).getWidth
  // VecDgen enqueues the FULL VecDgenSsiPayload/VecDgenUsPayload struct (data plus
  // byte_en/rob_idx/stq_idx/last), not a bare eLen/vLen data field -- sizing the
  // queue at eLen/vLen would truncate every enqueue and silently corrupt store data.
  val ssiDataWidth = (new VecDgenSsiPayload).getWidth
  val usDataWidth  = (new VecDgenUsPayload).getWidth
  val nKillClients = 6

  // =========================================================================
  // ---- 26 children ----
  // =========================================================================

  val resv = Module(new VecQueueReservation)

  val ld_opnd = Module(new VecScalarOperandRead(isStore = false))
  val st_opnd = Module(new VecScalarOperandRead(isStore = true))

  val ld_msk = Module(new VecMaskStream(isStore = false))
  val st_msk = Module(new VecMaskStream(isStore = true))

  val ld_elem_agen  = Module(new VecElemAgen(isStore = false))
  val st_elem_agen  = Module(new VecElemAgen(isStore = true))
  val ld_range_agen = Module(new VecRangeAgen(isStore = false))
  val st_range_agen = Module(new VecRangeAgen(isStore = true))

  val ld_SSI_ADDR_Q = Module(new VecElemQueue("ld_SSI_ADDR_Q", ssiQueueEntries, addrWidth,    isStore = false, hasXlatePass = false, reserved = true, ports = queuePorts))
  val st_SSI_ADDR_Q = Module(new VecElemQueue("st_SSI_ADDR_Q", ssiQueueEntries, addrWidth,    isStore = true,  hasXlatePass = true,  reserved = true, ports = queuePorts))
  val st_SSI_DATA_Q = Module(new VecElemQueue("st_SSI_DATA_Q", ssiQueueEntries, ssiDataWidth, isStore = true,  hasXlatePass = false, reserved = true, ports = queuePorts))
  val ld_US_ADDR_Q  = Module(new VecElemQueue("ld_US_ADDR_Q",  usQueueEntries,  rangeWidth,   isStore = false, hasXlatePass = false, reserved = true, ports = queuePorts))
  val st_US_ADDR_Q  = Module(new VecElemQueue("st_US_ADDR_Q",  usQueueEntries,  rangeWidth,   isStore = true,  hasXlatePass = true,  reserved = true, ports = queuePorts))
  val st_US_DATA_Q  = Module(new VecElemQueue("st_US_DATA_Q",  usQueueEntries,  usDataWidth,  isStore = true,  hasXlatePass = false, reserved = true, ports = queuePorts))

  val ld_beat = Module(new VecBeatExpander(isStore = false, nLanes = lsuWidth, dmemBeatBytes = coreDataBytes))
  val st_beat = Module(new VecBeatExpander(isStore = true,  nLanes = lsuWidth, dmemBeatBytes = coreDataBytes))
  val st_p1_beat = Module(new VecBeatExpander(isStore = true, nLanes = 1, dmemBeatBytes = coreDataBytes))

  val dgen  = Module(new VecDgen)
  val lcb   = Module(new VecLoadCoalescingBuffer)
  // gcopyEntries at the depth its spec prescribes -- "numVecPhysRegisters - 32
  // rounded up to a power of two" -- instead of the 128 literal that specialized
  // that formula to the default VRF size and fails the module's own require once
  // numVecPhysRegisters grows.
  val gcopy = Module(new VecGroupCopy(1 << log2Ceil(numVecPhysRegs - 32)))

  val arb = Module(new VecDcacheArbiter)

  val snoop  = Module(new VecCrossLsuSnoop(searchPorts = lsuWidth))
  //@req-spec-memord.b16
  val vecBeatForwardEnable = false
  val fwd    = Module(new VecStoreForward(enableVecStoreForward = vecScalarSnoopEnable, enableVecBeatForward = vecBeatForwardEnable))
  val hold   = Module(new VecOrderHold(enableOrderHold = true, forwardingEnabled = vecBeatForwardEnable))
  val squash = Module(new VecSquashUnit(nQueues = 6, nKillClients = nKillClients))

  //@req-spec-core.c10
  //@req-spec-agen.a1
  //@req-spec-agen.a2
  // io.iss_ld/io.iss_st are the only inputs from the issue side, and vec_fire/
  // lcam (below, via arb/snoop) the only outputs toward memory: this stage
  // sits strictly between IQ_V_LOAD/IQ_V_STORE and the Unified LSU, and an
  // OP.v is the single uop dispatch/issue ever see -- its expansion into nOP.v
  // happens only inside the children this file instantiates.
  val vec = io.lsu_vec

  // =========================================================================
  // ---- 4. Reservation and the six queues ----
  // =========================================================================

  resv.io.dis_uops := io.dis_uops
  resv.io.dis_fire := io.dis_fire
  io.dis_ok        := resv.io.dis_ok
  //@req-spec-lsu.b14
  //@req-spec-lsu.b16
  // THE AGE WINDOW THE RESERVATION SWEEPS IS [retirePtr, tail) -- NOT
  // [ldq_head, tail). `IsOlderLSU(a, b, base)` orders two indices only inside the
  // window that STARTS at `base`; an index BEFORE `base` reads as the youngest
  // thing in the ring, because "distance from base" is all the comparison has.
  // The LSQ head runs AHEAD of `ldRetirePtr`: the head advances by however many
  // loads commit in a cycle (up to retireWidth on a wide tier), while the retire
  // walk below steps ONE row per cycle by construction. Every row in that gap has
  // committed -- it is not speculative and cannot be branch-killed -- yet handed
  // `ldq_head` as the base the rollback sweep judges it NOT older than any pivot
  // and clears it. Its region is then never retired, so `occ` keeps counting
  // entries no `region_free` will ever return, the queue's head parks below the
  // tail forever, and the NEXT retire -- a perfectly correct row -- trips
  // "retiring row's base is not its queue's head".
  // Measured on `spmv_small` (MegaBoom): ldq_head=61 with the walk at full_idx=59,
  // rows 27/28 (full_idx 59, 60; ld_US_ADDR_Q bases 2 and 3) both swept with
  // `older=0` in the same cycle row 27 retired, against a new tail of 12.
  // Feeding the walk pointer instead makes the pending-retire rows the OLDEST in
  // the window, which is what they are, and it repairs the tail selection for
  // free: `selectYoungestOlder` may now land on a pending region's end rather than
  // falling back to `headOf`, which would have rewound the tail past regions `occ`
  // still holds and double-freed them at the retire that followed.
  // FORWARD-DECLARED: `ldRetirePtr` is a RegInit several hundred lines below, and
  // referencing it here reads a Scala null at elaboration (same trap as
  // `stRangeLookupEarly`).
  val ldResvAgeBase = Wire(UInt((1 + ldqAddrSz).W))
  val stResvAgeBase = Wire(UInt((1 + stqAddrSz).W))
  resv.io.ldq_head := ldResvAgeBase
  resv.io.stq_head := stResvAgeBase

  val queueSeq = Seq(ld_SSI_ADDR_Q, st_SSI_ADDR_Q, st_SSI_DATA_Q, ld_US_ADDR_Q, st_US_ADDR_Q, st_US_DATA_Q)

  for (q <- 0 until 6) {
    val claimTerms = for (w <- 0 until coreWidth; k <- 0 until 2) yield {
      val slot = resv.io.resv_out(w)(k)
      (slot.valid && slot.bits.queue === q.U, slot.bits.entries)
    }
    queueSeq(q).io.resv.claim.valid := claimTerms.map(_._1).reduce(_ || _)
    queueSeq(q).io.resv.claim.bits  := claimTerms.map { case (v, e) => Mux(v, e, 0.U) }.reduce(_ +& _)

    // Spec defect (see report): VecQueueReservation exposes no live per-queue
    // tail for the surplus trim, only rollback_tail (squash-only). release_tail
    // is tied off here; the queue's own tail then only moves on claim/free/
    // squash, staying conservatively larger than resv's view until the whole
    // entry retires and its region is freed below.
    queueSeq(q).io.resv.release_tail.valid := resv.io.release_tail_valid(q)
    queueSeq(q).io.resv.release_tail.bits  := resv.io.release_tail(q)

    queueSeq(q).io.resv.free.valid        := resv.io.region_free(q).valid
    queueSeq(q).io.resv.free.bits.base    := resv.io.region_free(q).bits.base
    queueSeq(q).io.resv.free.bits.entries := resv.io.region_free(q).bits.count

    queueSeq(q).io.squash := squash.io.q_squash(q)
  }

  //@req-spec-lsu.b2
  //@req-spec-lsu.c5
  // DISPATCH SHADOW OF EACH RANGE LOAD'S `ld_US_ADDR_Q` BASE. Load admission
  // (`ldPresent`, below) has to be ordered against the drain, and the drain is
  // keyed on a QUEUE SLOT, not on an op identity -- so admission needs the
  // winner's reserved base, and the reservation table cannot supply it there.
  // Its four `resv_lookup` lanes are PERMANENTLY assigned to the four AGENs (its
  // own spec refuses a fifth), and the echo returns ZERO -- a legal-looking index
  // at the bottom of the queue -- outside a lane's valid window, so borrowing a
  // lane is a wrong answer, not a stall. `resv_out` is the one cycle the value is
  // presented, and it is presented already qualified by `dis_fire`.
  //
  // SHADOWING IS SOUND HERE ONLY BECAUSE THE VALUE IS IMMUTABLE FOR THE OP: a
  // squash rolls `allocTail` back but never renumbers a reservation that
  // SURVIVES, and an LDQ index whose op is killed is rewritten here the next time
  // it is dispatched into. There is no second source of truth to drift from.
  val ldUsQIdxDis  = queueSeq.indexOf(ld_US_ADDR_Q)
  val ldUsBaseTbl  = Reg(Vec(numLdqEntries, UInt(ld_US_ADDR_Q.ptrW.W)))
  for (w <- 0 until coreWidth; k <- 0 until 2) {
    val slot = resv.io.resv_out(w)(k)
    when (slot.valid && slot.bits.queue === ldUsQIdxDis.U) {
      ldUsBaseTbl(GetRealLSQIdx(slot.bits.ldq_idx)) := slot.bits.base(ld_US_ADDR_Q.ptrW - 1, 0)
    }
  }

  // ---- resv_lookup / release: the four fixed lanes (0 ld_elem_agen, 1
  // st_elem_agen, 2 ld_range_agen, 3 st_range_agen) ----
  resv.io.resv_lookup(0).valid         := ld_elem_agen.io.resv_lookup.valid
  resv.io.resv_lookup(0).bits.is_store := ld_elem_agen.io.resv_lookup.bits.is_store
  resv.io.resv_lookup(0).bits.q_idx    := ld_elem_agen.io.resv_lookup.bits.q_idx
  ld_elem_agen.io.resv_resp(0) := resv.io.resv_resp(0)(0)
  ld_elem_agen.io.resv_resp(1) := resv.io.resv_resp(0)(1)
  resv.io.release(0).valid             := ld_elem_agen.io.release.valid
  resv.io.release(0).bits.is_store     := ld_elem_agen.io.release.bits.is_store
  resv.io.release(0).bits.q_idx        := ld_elem_agen.io.release.bits.q_idx
  resv.io.release(0).bits.used_count   := ld_elem_agen.io.release.bits.used_count
  ld_elem_agen.io.release_ok := resv.io.release_ok(0)

  resv.io.resv_lookup(1).valid         := st_elem_agen.io.resv_lookup.valid
  resv.io.resv_lookup(1).bits.is_store := st_elem_agen.io.resv_lookup.bits.is_store
  resv.io.resv_lookup(1).bits.q_idx    := st_elem_agen.io.resv_lookup.bits.q_idx
  st_elem_agen.io.resv_resp(0) := resv.io.resv_resp(1)(0)
  st_elem_agen.io.resv_resp(1) := resv.io.resv_resp(1)(1)
  resv.io.release(1).valid             := st_elem_agen.io.release.valid
  resv.io.release(1).bits.is_store     := st_elem_agen.io.release.bits.is_store
  resv.io.release(1).bits.q_idx        := st_elem_agen.io.release.bits.q_idx
  resv.io.release(1).bits.used_count   := st_elem_agen.io.release.bits.used_count
  st_elem_agen.io.release_ok := resv.io.release_ok(1)

  resv.io.resv_lookup(2).valid         := ld_range_agen.io.resv_lookup.valid
  resv.io.resv_lookup(2).bits.is_store := ld_range_agen.io.resv_lookup.bits.is_store
  resv.io.resv_lookup(2).bits.q_idx    := ld_range_agen.io.resv_lookup.bits.q_idx
  ld_range_agen.io.resv_resp := resv.io.resv_resp(2)
  resv.io.release(2).valid             := ld_range_agen.io.release.valid
  resv.io.release(2).bits.is_store     := ld_range_agen.io.release.bits.is_store
  resv.io.release(2).bits.q_idx        := ld_range_agen.io.release.bits.q_idx
  resv.io.release(2).bits.used_count   := ld_range_agen.io.release.bits.used_count
  ld_range_agen.io.release_ok := resv.io.release_ok(2)

  //@req-spec-lsu.k2b
  // A RESERVATION LOOKUP LANE'S `valid` IS A READ ENABLE OWNED BY THIS
  // CONTAINER, NOT PART OF THE AGEN'S REQUEST HANDSHAKE. VecLsu samples lane 3's
  // echo at `stOpPulse` to capture `data_base`, but VecRangeAgen only raises its
  // own lookup on `stMaskFire` -- one cycle LATER for a masked op -- and
  // `resv_resp` returns ZERO from a dead lane. So enable the read where the read
  // happens. The capture stays at stOpPulse for BOTH classes; do NOT defer it to
  // stMaskFire (see the capture site).
  //
  // Safe, and both halves were checked rather than assumed:
  //  - `slots(k).base` is written at DISPATCH ONLY (VecQueueReservation :286,
  //    :290, :302) -- never by `release`, which touches `count` alone
  //    (:369-372), and never by retire. The row is live for tens of cycles
  //    before stOpPulse; measured 6-38 clocks in ms5p1. The base was always
  //    correct -- only the lane's VALID was low, which is why the echo read 0.
  //  - forcing the lane cannot disturb VecRangeAgen: it consumes `resv_resp`
  //    only into `io.range.bits.us_data_base` (:140), and `io.range.valid` is
  //    gated by its own `io.req.valid`, which is low in exactly the cycles we
  //    force. `resv_lookup` is a pure read enable with no side effects
  //    (referenced at VecQueueReservation:318 and nowhere else).
  // The agen's own lookup always wins when live, so its read is never perturbed.
  // FORWARD-DECLARED Wire, connected beside stIsRangeClass several hundred lines
  // below. `stOpPulse` (:479) and `stIsRangeClass` (:486) are both declared AFTER
  // this point, so referencing them here reads a Scala NULL and dies at
  // elaboration, not at compile time -- the same trap the LCB-credit note records
  // for `lcbWalkActive`. `st_opnd` and `st_range_agen` are Modules instantiated
  // above (:129, :137), so their `io` is safe to reference here.
  val stRangeLookupEarly = Wire(Bool())
  resv.io.resv_lookup(3).valid         := st_range_agen.io.resv_lookup.valid || stRangeLookupEarly
  resv.io.resv_lookup(3).bits.is_store := Mux(stRangeLookupEarly, true.B,
                                              st_range_agen.io.resv_lookup.bits.is_store)
  resv.io.resv_lookup(3).bits.q_idx    := Mux(stRangeLookupEarly,
                                              GetRealLSQIdx(st_opnd.io.out.bits.uop.stq_idx),
                                              st_range_agen.io.resv_lookup.bits.q_idx)
  st_range_agen.io.resv_resp := resv.io.resv_resp(3)
  resv.io.release(3).valid             := st_range_agen.io.release.valid
  resv.io.release(3).bits.is_store     := st_range_agen.io.release.bits.is_store
  resv.io.release(3).bits.q_idx        := st_range_agen.io.release.bits.q_idx
  resv.io.release(3).bits.used_count   := st_range_agen.io.release.bits.used_count
  st_range_agen.io.release_ok := resv.io.release_ok(3)

  // ---- head-side reclamation ----
  // Assumption: ldq_head/stq_head each advance by at most one entry per cycle
  // (resv.io.retire itself is a single-slot port, so this is a pre-existing
  // constraint of that interface, not one this container introduces). Walked
  // with an explicit pointer rather than an edge-delta so a multi-cycle
  // catch-up never silently skips an entry if that assumption is ever wrong.
  val ldRetirePtr = RegInit(0.U((1 + ldqAddrSz).W))
  val stRetirePtr = RegInit(0.U((1 + stqAddrSz).W))
  // AN EXCEPTION TELEPORTS ldq_head TO 0 (lsu.scala, on io.core.exception =
  // RegNext(rob flush)); stq_head is untouched. Chasing the head would walk the
  // whole ring from the old head and retire the FRESH post-flush rows at 0, 1, ...
  // before they issue -- their US regions are freed, ldUsDrainPtr parks on a
  // handed-back slot and the LCB watchdog fires (relu-vector, Mega Wide). So at
  // RegNext(rob_flush), while vec.ldq_head still shows the OLD head, latch it as
  // the walk's end, finish the committed rows in [walk, old head), then jump to 0.
  val ldFlushPend = RegInit(false.B)
  val ldFlushEnd  = Reg(UInt((1 + ldqAddrSz).W))
  val ldLsuXcpt   = RegNext(io.rob_flush, false.B)
  when (ldLsuXcpt && !ldFlushPend) {
    ldFlushPend := true.B
    ldFlushEnd  := vec.ldq_head
  }
  val ldRetireEnd  = Mux(ldFlushPend, ldFlushEnd, vec.ldq_head)
  val ldRetireWant = ldRetireEnd =/= ldRetirePtr
  val stRetireWant = vec.stq_head =/= stRetirePtr
  val ldRetireNow = ldRetireWant
  val stRetireNow = stRetireWant && !ldRetireWant

  resv.io.retire.bits.is_store := stRetireNow
  resv.io.retire.bits.q_idx    := Mux(ldRetireNow, ldRetirePtr, stRetirePtr)
  // The LSQ is shared with scalar memory: the walk must step past an entry that
  // reserved nothing without retiring against its empty row.
  resv.io.retire.valid         := (ldRetireNow || stRetireNow) && resv.io.retire_row_valid
  when (ldRetireNow) { ldRetirePtr := ldRetirePtr + 1.U }
  when (stRetireNow) { stRetirePtr := stRetirePtr + 1.U }
  when (ldFlushPend && !ldRetireWant) {
    ldRetirePtr := 0.U
    ldFlushPend := false.B
    VecTrace.traceStruct("VecLsu", "ld_retire_flush_jump", Seq(("old_end", ldFlushEnd)))
  }

  // The age base the rollback sweep uses (forward-declared at the top of the
  // reservation hookup): the OLDEST row this module still owns, which is the row
  // the walk has yet to retire -- not the LSQ head, which has already moved past
  // it. See the note there.
  ldResvAgeBase := ldRetirePtr
  stResvAgeBase := stRetirePtr

  // =========================================================================
  // ---- 9. Squash ----
  // =========================================================================

  squash.io.brupdate       := io.brupdate
  squash.io.rob_flush      := io.rob_flush
  squash.io.rob_flush_kill := io.rob_flush_kill
  squash.io.ldq_head        := vec.ldq_head
  squash.io.ldq_tail        := vec.ldq_tail
  squash.io.stq_commit_head := vec.stq_commit_head
  squash.io.stq_tail        := vec.stq_tail
  squash.io.resv_rollback_tail := resv.io.rollback_tail
  resv.io.rollback := squash.io.resv_rollback

  lcb.io.kill_ldq := squash.io.kill_ldq

  // =========================================================================
  // ---- 3b. Pending descriptor table + per-direction fill-side pulse ----
  // =========================================================================

  class PendRow(val idxW: Int) extends BoomBundle {
    val valid   = Bool()
    val fullIdx = UInt(idxW.W)
    val uop     = new MicroOp
  }

  // ---- LOAD direction ----
  val ldRows = RegInit(VecInit(Seq.fill(numLdqEntries)(0.U.asTypeOf(new PendRow(1 + ldqAddrSz)))))
  //@req-spec-lsu.i6
  // THE GRANT CYCLE IS A KILL CYCLE TOO -- the same defect class VecScalarOperandRead
  // documents at its own capture. `brupdate.b1` is a ONE-CYCLE pulse and IQ_V_LOAD is
  // not past-PNR gated, so a grant can land in the very cycle its branch resolves.
  // Capturing `iss_ld.bits` raw parked a row whose `br_mask` still had the RESOLVED
  // branch set: b1 was gone the next cycle, so the per-row kill below could never fire
  // again and the row was admitted later as a zombie. Apply the same-cycle mask update
  // on capture and refuse a grant this branch kills.
  val issLdKilled = IsKilledByBranch(io.brupdate, io.rob_flush, io.iss_ld.bits)
  val issLdFire   = io.iss_ld.valid && !issLdKilled
  when (issLdFire) {
    val idx = GetRealLSQIdx(io.iss_ld.bits.ldq_idx)
    assert(!ldRows(idx).valid, "VecLsu: iss_ld granted into an already-valid pending row")
    ldRows(idx).valid   := true.B
    ldRows(idx).fullIdx := io.iss_ld.bits.ldq_idx
    ldRows(idx).uop     := UpdateBrMask(io.brupdate, io.iss_ld.bits)
    //@req-spec-issue.d3
    // THE BYPASS HINTS ARE KEPT, AND CLEARED BY OBSERVATION -- see the snoop below.
    // `iw_p*_bypass_hint` means "the producer's regfile write is still in flight AS
    // OF THIS CYCLE". It is a wakeup-cycle pulse in VecIssueSlot, so a hint replayed
    // out of a row that has been parked for tens of cycles makes
    // VecScalarOperandRead wait for a write that already landed -- a wait nothing
    // ever clears (measured on conv1d-vector: ld_opnd's wbWaitWatchdog, with the
    // whole vector pipe stalled behind it).
    // ⚠ BUT STRIPPING THE HINT AT PARK TIME IS ALSO WRONG, AND THAT WAS MEASURED
    // TOO: a row can be presented within a cycle or two of being parked, while its
    // producer's write is genuinely still in flight, and the op then reads a STALE
    // base from the register file. That is `lateWritebackObserved` firing in
    // VecScalarOperandRead -- it regressed relu-vector, which had been passing.
    // Neither "always keep" nor "always strip" is right because the question is not
    // about the row, it is about the PRODUCER: has that write landed yet?
    // So keep the hint and CLEAR IT WHEN THE WRITE IS SEEN, below.
  }
  for (i <- 0 until numLdqEntries) {
    when (ldRows(i).valid && !(issLdFire && GetRealLSQIdx(io.iss_ld.bits.ldq_idx) === i.U)) {
      ldRows(i).uop.br_mask := GetNewBrMask(io.brupdate, ldRows(i).uop)
      when (IsKilledByBranch(io.brupdate, io.rob_flush, ldRows(i).uop)) {
        ldRows(i).valid := false.B
      }
    }
  }

  //@req-spec-issue.d3
  // THE PARKED-HINT SNOOP. A hint is a statement about a producer's write being in
  // flight, so it stays true exactly until that write is OBSERVED. Watch every
  // int-writeback port against each parked row's `prs1`/`prs2` and clear that
  // lane's hint on a match: a row presented afterwards reads a register file that
  // already holds the value (no wait armed, correctly), and a row presented before
  // the write still carries its hint, so VecScalarOperandRead waits (correctly).
  // This replaces both of the wrong absolutes -- "always keep" (a permanent wait,
  // conv1d-vector) and "always strip" (a stale base read, relu-vector).
  // COST, stated because it is not small: numLdqEntries x numIrfWritePorts address
  // compares per direction. It can be narrowed later to rows whose hint is actually
  // set (a handful at any time) -- the mask is already here -- but do that with a
  // measurement, not on sight.
  def snoopHit(prn: UInt): Bool =
    io.int_wb_snoop.map(w => w.valid && w.bits.addr === prn(ipregSz - 1, 0)).reduce(_ || _)

  for (i <- 0 until numLdqEntries) {
    when (ldRows(i).valid) {
      when (snoopHit(ldRows(i).uop.prs1)) { ldRows(i).uop.iw_p1_bypass_hint := false.B }
      when (snoopHit(ldRows(i).uop.prs2)) { ldRows(i).uop.iw_p2_bypass_hint := false.B }
    }
  }

  val ldCandValid   = Wire(Vec(numLdqEntries + 1, Bool()))
  val ldCandFullIdx = Wire(Vec(numLdqEntries + 1, UInt((1 + ldqAddrSz).W)))
  for (i <- 0 until numLdqEntries) {
    ldCandValid(i)   := ldRows(i).valid
    ldCandFullIdx(i) := ldRows(i).fullIdx
  }
  ldCandValid(numLdqEntries)   := issLdFire
  ldCandFullIdx(numLdqEntries) := io.iss_ld.bits.ldq_idx

  val ldFound   = Wire(Vec(numLdqEntries + 1, Bool()))
  val ldBestIdx = Wire(Vec(numLdqEntries + 1, UInt(log2Ceil(numLdqEntries + 1).W)))
  ldFound(0)   := ldCandValid(0)
  ldBestIdx(0) := 0.U
  for (i <- 1 until numLdqEntries + 1) {
    val curBestFull = ldCandFullIdx(ldBestIdx(i - 1))
    val newer = !ldFound(i - 1) || IsOlderLSU(ldCandFullIdx(i.U(log2Ceil(numLdqEntries + 1).W)), curBestFull, vec.ldq_head)
    val take  = ldCandValid(i) && newer
    ldFound(i)   := ldFound(i - 1) || ldCandValid(i)
    ldBestIdx(i) := Mux(take, i.U, ldBestIdx(i - 1))
  }
  val ldWinnerValid   = ldFound(numLdqEntries)
  val ldWinnerSlot    = ldBestIdx(numLdqEntries)
  val ldWinnerFresh   = ldWinnerSlot === numLdqEntries.U
  val ldWinnerFullIdx = ldCandFullIdx(ldWinnerSlot)
  val ldWinnerUop     = Mux(ldWinnerFresh, io.iss_ld.bits, ldRows(ldWinnerSlot).uop)

  val ldStreamerBusy = RegInit(false.B)
  // Forward declaration. `lcbWalkActive` is defined beside the allocation walk
  // several hundred lines below, and Scala would read a null here -- the same
  // trap the LCB-credit note in the spec calls out. Declare the Wire and connect
  // it there.
  val lcbWalkBusy = Wire(Bool())
  // The LCB allocation walk holds ONE op at a time (see the assert beside it),
  // and the walk stalls whenever the LCB has no free entry, so admitting the next
  // load while a walk is live would begin a second one and lose the first's
  // remaining members. Back-pressure HERE, at admission, and nowhere later: the
  // op simply stays valid in `ldRows` because only `ldPresent` clears it.
  //
  // It specifically must NOT be done by gating `ldMaskFire`. For a unit-stride
  // op VecMaskStream retires the instant its latch loads
  // (`done_unit_stride = fresh_this_cycle && us_now`), so `us_mask.valid` is a
  // ONE-CYCLE PULSE -- that is what "the launch cycle must be able to fire" below
  // is protecting, and deferring it would silently drop the op rather than stall
  // it.
  //@req-spec-lsu.c5
  //@req-spec-lsu.e6
  // ===> ADMISSION MUST RESPECT THE DRAIN ORDER, NOT MERELY THE AGE OF WHAT HAS
  // ARRIVED. Three facts collide otherwise. (a) `VecQueueReservation` hands each
  // range load its `ld_US_ADDR_Q` slot AT DISPATCH, in program order. (b) the
  // drain is `ldUsDrainPtr`, a plain `+1` counter, so ranges are served strictly
  // in slot order. (c) `IQ_V_LOAD` issues OUT OF ORDER, so a younger load can be
  // the only candidate in `ldRows` and win the oldest-first select above purely
  // because the older one has not been issued yet.
  //
  // Admitting that younger load starts its LCB walk, and at the shipping
  // `lcbEntries == maxVecMembers` ONE LMUL=8 group owns the whole buffer. Its own
  // beats can never fire -- the drain is parked on the OLDER op's slot -- and the
  // older op, once it finally issues, walks into `alloc.ready = 0` and stalls
  // forever. `lcbRdyFor`'s escape in VecBeatExpander cannot break this: it covers
  // a LATER op's stalled walk gating an EARLIER op's beats, and here the stalled
  // walk belongs to the very op the drain is waiting for, so `rob === walk_rob`.
  // What fires is `lcbStallWatchdog` on the YOUNGER op's entry 0, pointing at the
  // op that is a victim rather than the cause.
  //
  // Measured on `axpy-vector` (MegaBoom, pipelined VPU): rob 21 reserved slot 6
  // and rob 6 slot 5; rob 21 issued first, took all 8 LCB entries, and the drain
  // sat on slot 5 forever. The pipelined VPU did not introduce this -- it retires
  // arithmetic fast enough to put two unit-stride loads in `IQ_V_LOAD` at once,
  // which is the only thing the deadlock ever needed.
  //
  // ⚠ DO NOT "FIX" THIS BY DEEPENING `lcbEntries`. That only moves the depth at
  // which the same inversion deadlocks; the invariant, not the capacity, is what
  // is wrong.
  //
  // The gate is per CLASS: it constrains range-class loads against the range
  // drain and leaves SSI loads alone. Cross-class hogging is not a deadlock -- an
  // SSI load holding the LCB is itself drainable (its own base pointer is on it),
  // so it completes and frees. Only an op that is NOT drain-next can hold the
  // buffer against the op that is. The SSI mirror of this gate would be
  // `ldSsiBase`, and it is deliberately absent: SSI element regions drain over
  // many cycles and gating admission on the base would serialise strided loads
  // end to end for a hazard that cannot occur within one class of one op.
  //
  // `ldUsDrainPtr` is defined with the drain side several hundred lines below, so
  // take it through a Wire -- referencing the register directly reads a Scala
  // null and fails at FIRRTL time, not at compile time.
  val ldUsDrainPtrFwd = Wire(UInt(ld_US_ADDR_Q.ptrW.W))
  val ldWinnerIsRange = ldWinnerUop.v_is_unit_stride.get || ldWinnerUop.v_is_whole_reg.get ||
    ldWinnerUop.v_is_mask.get
  // MEASUREMENT ESCAPE HATCH, defaults to ON. `+vec_no_drain_gate=1` removes the
  // ordering term so the gate's cycle cost can be attributed against the same
  // build. Running with it set REINTRODUCES the deadlock this gate exists to
  // prevent -- it is for profiling only, never for a passing run.
  val ldDrainGateOn = !PlusArg("vec_no_drain_gate", 0,
    "Disable the vector-load drain-order admission gate (PROFILING ONLY -- deadlocks)",
    width = 1).orR
  // ===> ADMISSION MUST ALSO RESPECT THE DRAIN ORDER: THE ONE-AHEAD ARM. Strict
  // equality against `ldUsDrainPtr` stalls a range that is one slot ahead of a
  // drain slot that has ALREADY PUSHED ITS RANGE -- past the streamer and past
  // the walk, owing the LCB nothing -- so admitting drainPtr+1 there cannot
  // create the circular wait the gate exists to prevent. `ldUsTwoHeads` is the
  // same kind of measurement escape hatch as `ldDrainGateOn`, defaulting ON.
  val ldUsTwoHeads = !PlusArg("vec_one_drain_head", 0,
    "Restrict vector-load drain admission to a single head (disables the one-ahead arm)",
    width = 1).orR
  val ldUsPrefixFilled = ld_US_ADDR_Q.io.filled_vec(ld_US_ADDR_Q.phys(ldUsDrainPtrFwd))
  val ldUsDrainPtrFwdNext = (ldUsDrainPtrFwd + 1.U)(ld_US_ADDR_Q.ptrW - 1, 0)
  val ldWinnerDrainNext = !ldWinnerIsRange || !ldDrainGateOn ||
    (ldUsBaseTbl(GetRealLSQIdx(ldWinnerFullIdx)) === ldUsDrainPtrFwd) ||
    (ldUsTwoHeads && ldUsBaseTbl(GetRealLSQIdx(ldWinnerFullIdx)) === ldUsDrainPtrFwdNext &&
      ldUsPrefixFilled)
  //@req-spec-lsu.b4
  // An SSI walk may end short and owe the drain a slack record, and the agen has
  // no way to refuse one (its `op.valid` is a one-cycle pulse). Reserve the row
  // HERE, where the op can still wait in `ldRows`. Forward declaration: the
  // table lives beside the drain it feeds, several hundred lines below.
  val ldSsiSlackRoomFwd = Wire(Bool())
  //@req-spec-lsu.i6
  // A winner this cycle's branch kills must NOT be admitted. `brupdate.b1` is a
  // one-cycle pulse, so admitting it would set `ldStreamerBusy` for an op that is
  // already dead -- and `ld_opnd` suppresses `out.valid` on its own `killedNow`,
  // so the op would never pulse and never retire the flag (see the leak note at
  // the clear below).
  val ldWinnerKilled = IsKilledByBranch(io.brupdate, io.rob_flush, ldWinnerUop)
  //@req-spec-memord.e14
  // The ordering gate also applies at ADMISSION: an admitted load owns LCB entries from the allocation walk on, so a load
  // parked behind an unpresented older store would hold them against the older load the store's commit waits for.
  val ldWinnerOrdGate = (0 until numStqEntries).map { i =>
    vec.stq_vec_valid(i) && !snoop.io.t1_presented(i) &&
      EntryValidFromAge(vec.stq_head, vec.ldq_next_stq_idx(GetRealLSQIdx(ldWinnerFullIdx)), i.U((stqAddrSz + 1).W))
  }.reduce(_ || _)
  val ldPresent = ldWinnerValid && !ldWinnerKilled && !ldStreamerBusy && !lcbWalkBusy && !ldWinnerOrdGate &&
    ldWinnerDrainNext && (ldWinnerIsRange || ldSsiSlackRoomFwd)
  when (ldWinnerValid && !ldWinnerKilled && !ldStreamerBusy && !lcbWalkBusy && !ldWinnerDrainNext) {
    VecTrace.traceId("VecLsu", "ld_admit_out_of_drain_order", ldWinnerUop.rob_idx, Seq(
      ("resv_base", ldUsBaseTbl(GetRealLSQIdx(ldWinnerFullIdx))), ("drain_ptr", ldUsDrainPtrFwd)))
  }
  //@req-spec-lsu.i6
  // ===> `ld_msk.io.done` IS NOT THE ONLY WAY AN ADMITTED OP LEAVES. A branch can
  // kill it anywhere between admission and completion, and on EVERY such path the
  // mask streamer's `done` never fires:
  //   - killed while held in `ld_opnd`: `killedNow` gates `out.valid`, so
  //     `ldOpPulse` never happens and `ld_msk.io.op.valid` is never asserted;
  //   - killed mid-walk: `VecMaskStream` treats `io.kill` as a state CLEAR
  //     (`clear = io.kill || done_now`) and deliberately does not raise `done`.
  // Clearing only on `done` therefore LATCHES `ldStreamerBusy` forever, and since
  // it is an admission term no further vector load is ever admitted -- the machine
  // wedges with `Pipeline has hung` and no LSU signature at all. Measured on
  // `canneal_bare` (MegaBoom Wide): rob 72 was admitted, killed in `ld_opnd` by the
  // next branch, and the six loads behind it never reached `ld_opnd` again.
  // `squash.io.kill(0)` is exactly the right predicate -- its `valid` IS
  // `ldStreamerBusy` and its uop IS the one `ld_opnd` holds -- and the `when`
  // arm above wins on an admission cycle, so it cannot misfire against the
  // previous tenant of `rr_uop`.
  val ldStreamerKill = squash.io.kill(0)
  when (ldPresent) {
    ldRows(GetRealLSQIdx(ldWinnerFullIdx)).valid := false.B
    ldStreamerBusy := true.B
  } .elsewhen (ld_msk.io.done || ldStreamerKill) {
    ldStreamerBusy := false.B
  }
  when (ldStreamerKill) {
    VecTrace.traceId("VecLsu", "ld_streamer_kill", ld_opnd.io.out.bits.uop.rob_idx)
  }

  val ldAwaitingPulse = RegInit(false.B)
  when (ldPresent) { ldAwaitingPulse := true.B }
  val ldOpPulse = ldAwaitingPulse && ld_opnd.io.out.valid
  when (ldOpPulse) { ldAwaitingPulse := false.B }
  //@req-spec-lsu.i6
  // The pulse bookkeeping is part of the same admission handshake, so it must be
  // released on the kill path too or a stale `1` outlives the dead op.
  when (ldStreamerKill && !ldPresent) { ldAwaitingPulse := false.B }

  val ldMaskAwaiting = RegInit(false.B)
  // An unmasked OP.v elides the mask read, so us_mask is valid in the very cycle
  // ldOpPulse launches the streamer -- the launch cycle must be able to fire.
  val ldMaskFire = (ldMaskAwaiting || ldOpPulse) && ld_msk.io.us_mask.valid
  when (ldOpPulse) { ldMaskAwaiting := true.B }
  when (ldMaskFire) { ldMaskAwaiting := false.B }
  //@req-spec-lsu.i6
  when (ldStreamerKill) { ldMaskAwaiting := false.B }
  val ldIsRangeClass = ld_opnd.io.out.bits.uop.v_is_unit_stride.get || ld_opnd.io.out.bits.uop.v_is_whole_reg.get ||
    ld_opnd.io.out.bits.uop.v_is_mask.get

  //@req-spec-agen.a6
  // ld_opnd + ld_elem_agen + ld_range_agen are ld_vAGEN_1; the store mirror
  // below (st_opnd/st_elem_agen/st_range_agen) is st_vagen_1; dgen is
  // st_vdgen, granted on its own pulse alongside the store vAGEN.
  ld_opnd.io.iss.valid := ldPresent
  ld_opnd.io.iss.bits  := ldWinnerUop
  ld_opnd.io.brupdate  := io.brupdate
  ld_opnd.io.rob_flush := io.rob_flush

  // ---- STORE direction (mirrors the load direction above) ----
  val stRows = RegInit(VecInit(Seq.fill(numStqEntries)(0.U.asTypeOf(new PendRow(1 + stqAddrSz)))))
  // A store issues TWICE -- VecStoreDgenPath offers the AGEN pass then the DGEN
  // pass, and the two are exclusive on fu_code. This container drives dgen off
  // the AGEN pulse, so the DGEN grant is not a new op and must not restart one.
  //@req-spec-lsu.i6
  // Store mirror of the load's grant-cycle kill (see the ldRows capture above).
  val issStKilled = IsKilledByBranch(io.brupdate, io.rob_flush, io.iss_st.bits)
  val issStAgen = io.iss_st.valid && io.iss_st.bits.fu_code(FC_AGEN) && !issStKilled
  when (issStAgen) {
    val idx = GetRealLSQIdx(io.iss_st.bits.stq_idx)
    assert(!stRows(idx).valid, "VecLsu: iss_st granted into an already-valid pending row")
    stRows(idx).valid   := true.B
    stRows(idx).fullIdx := io.iss_st.bits.stq_idx
    stRows(idx).uop     := UpdateBrMask(io.brupdate, io.iss_st.bits)
    //@req-spec-issue.d3
    // Same contract as the load row above: hints are kept here and cleared by the
    // int_wb_snoop watch below.
  }
  for (i <- 0 until numStqEntries) {
    when (stRows(i).valid && !(issStAgen && GetRealLSQIdx(io.iss_st.bits.stq_idx) === i.U)) {
      stRows(i).uop.br_mask := GetNewBrMask(io.brupdate, stRows(i).uop)
      when (IsKilledByBranch(io.brupdate, io.rob_flush, stRows(i).uop)) {
        stRows(i).valid := false.B
      }
    }
  }

  val stCandValid   = Wire(Vec(numStqEntries + 1, Bool()))
  for (i <- 0 until numStqEntries) {
    when (stRows(i).valid) {
      when (snoopHit(stRows(i).uop.prs1)) { stRows(i).uop.iw_p1_bypass_hint := false.B }
      when (snoopHit(stRows(i).uop.prs2)) { stRows(i).uop.iw_p2_bypass_hint := false.B }
    }
  }

  val stCandFullIdx = Wire(Vec(numStqEntries + 1, UInt((1 + stqAddrSz).W)))
  for (i <- 0 until numStqEntries) {
    stCandValid(i)   := stRows(i).valid
    stCandFullIdx(i) := stRows(i).fullIdx
  }
  stCandValid(numStqEntries)   := issStAgen
  stCandFullIdx(numStqEntries) := io.iss_st.bits.stq_idx

  val stFound   = Wire(Vec(numStqEntries + 1, Bool()))
  val stBestIdx = Wire(Vec(numStqEntries + 1, UInt(log2Ceil(numStqEntries + 1).W)))
  stFound(0)   := stCandValid(0)
  stBestIdx(0) := 0.U
  for (i <- 1 until numStqEntries + 1) {
    val curBestFull = stCandFullIdx(stBestIdx(i - 1))
    val newer = !stFound(i - 1) || IsOlderLSU(stCandFullIdx(i.U(log2Ceil(numStqEntries + 1).W)), curBestFull, vec.stq_head)
    val take  = stCandValid(i) && newer
    stFound(i)   := stFound(i - 1) || stCandValid(i)
    stBestIdx(i) := Mux(take, i.U, stBestIdx(i - 1))
  }
  val stWinnerValid   = stFound(numStqEntries)
  val stWinnerSlot    = stBestIdx(numStqEntries)
  val stWinnerFresh   = stWinnerSlot === numStqEntries.U
  val stWinnerFullIdx = stCandFullIdx(stWinnerSlot)
  val stWinnerUop     = Mux(stWinnerFresh, io.iss_st.bits, stRows(stWinnerSlot).uop)

  val stStreamerBusy = RegInit(false.B)
  // dgen.io.req.ready is included so a second store cannot be granted into
  // st_opnd while dgen is still draining the first one's SSI/US data -- dgen's
  // own completion lags st_msk.io.done whenever the R3 refill stalls (see the
  // DGEN skid-buffer note below), so streamer-busy alone is not enough here.
  //@req-spec-lsu.b4
  // Store mirror of the load's SSI slack-row reservation -- same argument, same
  // forward declaration. See the load admission point above.
  val stSsiSlackRoomFwd = Wire(Bool())
  val stWinnerIsRange = stWinnerUop.v_is_unit_stride.get || stWinnerUop.v_is_whole_reg.get ||
    stWinnerUop.v_is_mask.get
  //@req-spec-lsu.i6
  // Store mirror of the load admission gate + streamer-busy kill release. Same
  // argument in full; see the load side above.
  val stWinnerKilled = IsKilledByBranch(io.brupdate, io.rob_flush, stWinnerUop)
  val stPresent = stWinnerValid && !stWinnerKilled && !stStreamerBusy && dgen.io.req.ready &&
    (stWinnerIsRange || stSsiSlackRoomFwd)
  val stStreamerKill = squash.io.kill(1)
  when (stPresent) {
    stRows(GetRealLSQIdx(stWinnerFullIdx)).valid := false.B
    stStreamerBusy := true.B
  } .elsewhen (st_msk.io.done || stStreamerKill) {
    stStreamerBusy := false.B
  }
  when (stStreamerKill) {
    VecTrace.traceId("VecLsu", "st_streamer_kill", st_opnd.io.out.bits.uop.rob_idx)
  }

  val stAwaitingPulse = RegInit(false.B)
  when (stPresent) { stAwaitingPulse := true.B }
  val stOpPulse = stAwaitingPulse && st_opnd.io.out.valid
  when (stOpPulse) { stAwaitingPulse := false.B }
  //@req-spec-lsu.i6
  when (stStreamerKill && !stPresent) { stAwaitingPulse := false.B }

  val stMaskAwaiting = RegInit(false.B)
  val stMaskFire = (stMaskAwaiting || stOpPulse) && st_msk.io.us_mask.valid
  when (stOpPulse) { stMaskAwaiting := true.B }
  when (stMaskFire) { stMaskAwaiting := false.B }
  //@req-spec-lsu.i6
  when (stStreamerKill) { stMaskAwaiting := false.B }
  val stIsRangeClass = st_opnd.io.out.bits.uop.v_is_unit_stride.get || st_opnd.io.out.bits.uop.v_is_whole_reg.get ||
    st_opnd.io.out.bits.uop.v_is_mask.get

  //@req-spec-lsu.k2b
  // Connection of the forward-declared Wire at the resv_lookup(3) wiring, which
  // needs these two and is written several hundred lines above them.
  stRangeLookupEarly := stOpPulse && stIsRangeClass && !st_range_agen.io.resv_lookup.valid

  st_opnd.io.iss.valid := stPresent
  st_opnd.io.iss.bits  := stWinnerUop
  st_opnd.io.brupdate  := io.brupdate
  st_opnd.io.rob_flush := io.rob_flush

  // =========================================================================
  // ---- 3. Mask streamers + fill-side agens ----
  // =========================================================================

  ld_msk.io.op        := DontCare
  ld_msk.io.op.valid   := ldOpPulse
  ld_msk.io.op.bits    := ld_opnd.io.out.bits.uop
  ld_msk.io.op_masked := ld_opnd.io.out.bits.uop.v_is_masked.get
  ld_msk.io.op_vl      := ld_opnd.io.out.bits.vl
  ld_msk.io.kill        := squash.io.kill(0)
  ld_msk.io.step        := ld_elem_agen.io.msk_step
  ld_msk.io.skip        := ld_elem_agen.io.msk_skip
  io.vrf_r1_req.valid   := ld_msk.io.mask_rd_req.valid
  io.vrf_r1_req.bits    := ld_msk.io.mask_rd_req.addr
  ld_msk.io.mask_rd_data := io.vrf_r1_resp

  st_msk.io.op         := DontCare
  st_msk.io.op.valid    := stOpPulse
  st_msk.io.op.bits     := st_opnd.io.out.bits.uop
  st_msk.io.op_masked  := st_opnd.io.out.bits.uop.v_is_masked.get
  st_msk.io.op_vl       := st_opnd.io.out.bits.vl
  st_msk.io.kill         := squash.io.kill(1)
  st_msk.io.step         := st_elem_agen.io.msk_step
  st_msk.io.skip         := st_elem_agen.io.msk_skip

  //@req-spec-agen.a3
  //@req-spec-agen.b1
  //@req-spec-agen.b2
  //@req-spec-agen.b3
  //@req-spec-agen.b4
  // Stage 1 (strided/indexed/segmented, absorbed into VecElemAgen) and the
  // range agen (unit-stride/whole-reg/mask) both observe the SAME broadcast
  // pulse and self-select on class -- no routing mux here decides between
  // them (VecRangeAgen is the one exception forced by its own as-built
  // interface; see report). Cracking-by-EMUL's member/byte-offset fields
  // (v_split_dst_prn/v_split_dst_byte_off) are stamped inside the agen and
  // read back verbatim wherever this container reconstructs a beat's uop.
  ld_elem_agen.io.op.valid := ldOpPulse
  ld_elem_agen.io.op.bits.uop        := ld_opnd.io.out.bits.uop
  ld_elem_agen.io.op.bits.base       := ld_opnd.io.out.bits.base
  ld_elem_agen.io.op.bits.stride     := ld_opnd.io.out.bits.stride
  ld_elem_agen.io.op.bits.scalar_data := ld_opnd.io.out.bits.scalar_data
  ld_elem_agen.io.op.bits.vl         := ld_opnd.io.out.bits.vl
  ld_elem_agen.io.op.bits.vl_zero    := ld_opnd.io.out.bits.vl_zero
  ld_elem_agen.io.msk_staged      := ld_msk.io.staged
  ld_elem_agen.io.msk_ahead       := ld_msk.io.ahead
  ld_elem_agen.io.msk_skip_log2   := ld_msk.io.skip_log2
  ld_elem_agen.io.msk_skip_valid  := ld_msk.io.skip_valid
  ld_elem_agen.io.msk_all_inactive := ld_msk.io.all_inactive
  ld_elem_agen.io.brupdate := io.brupdate
  ld_elem_agen.io.rob_flush := io.rob_flush
  io.vrf_r0_req.valid          := ld_elem_agen.io.vrf_read_req.valid
  io.vrf_r0_req.bits           := ld_elem_agen.io.vrf_read_req.bits
  ld_elem_agen.io.vrf_read_gnt := true.B
  ld_elem_agen.io.vrf_read_rsp := io.vrf_r0_resp

  st_elem_agen.io.op.valid := stOpPulse
  st_elem_agen.io.op.bits.uop        := st_opnd.io.out.bits.uop
  st_elem_agen.io.op.bits.base       := st_opnd.io.out.bits.base
  st_elem_agen.io.op.bits.stride     := st_opnd.io.out.bits.stride
  st_elem_agen.io.op.bits.scalar_data := st_opnd.io.out.bits.scalar_data
  st_elem_agen.io.op.bits.vl         := st_opnd.io.out.bits.vl
  st_elem_agen.io.op.bits.vl_zero    := st_opnd.io.out.bits.vl_zero
  st_elem_agen.io.msk_staged      := st_msk.io.staged
  st_elem_agen.io.msk_ahead       := st_msk.io.ahead
  st_elem_agen.io.msk_skip_log2   := st_msk.io.skip_log2
  st_elem_agen.io.msk_skip_valid  := st_msk.io.skip_valid
  st_elem_agen.io.msk_all_inactive := st_msk.io.all_inactive
  st_elem_agen.io.brupdate := io.brupdate
  st_elem_agen.io.rob_flush := io.rob_flush

  //@req-spec-agen.c17 (R4 mux: mask reader has static priority; index waits)
  val r4MaskReq = st_msk.io.mask_rd_req
  io.vrf_r4_req.valid := r4MaskReq.valid || st_elem_agen.io.vrf_read_req.valid
  io.vrf_r4_req.bits  := Mux(r4MaskReq.valid, r4MaskReq.addr, st_elem_agen.io.vrf_read_req.bits)
  st_msk.io.mask_rd_data       := io.vrf_r4_resp
  st_elem_agen.io.vrf_read_gnt := !st_msk.io.owns_port
  val r4IdxGrantedPrev = RegNext(st_elem_agen.io.vrf_read_req.valid && st_elem_agen.io.vrf_read_gnt, false.B)
  st_elem_agen.io.vrf_read_rsp.valid := r4IdxGrantedPrev
  st_elem_agen.io.vrf_read_rsp.bits  := io.vrf_r4_resp

  // ---- range agens: VecRangeAgen is stateless/one-shot and asserts its mask
  // is already valid the SAME cycle io.req fires, so (unlike VecElemAgen, which
  // accepts immediately and stalls its own walk internally) its accept must be
  // deferred to the cycle the streamer's us_mask actually becomes valid. ----
  ld_range_agen.io.req.valid    := ldMaskFire && ldIsRangeClass
  ld_range_agen.io.req.bits     := ld_opnd.io.out.bits.uop
  ld_range_agen.io.scalar.valid := ldMaskFire && ldIsRangeClass
  ld_range_agen.io.scalar.bits  := ld_opnd.io.out.bits
  ld_range_agen.io.mask.valid   := ld_msk.io.us_mask.valid
  ld_range_agen.io.mask.bits    := ld_msk.io.us_mask.bits
  ld_range_agen.io.mask.rob_idx := ld_msk.io.us_mask.rob_idx
  ld_range_agen.io.brupdate     := io.brupdate
  ld_range_agen.io.rob_flush    := io.rob_flush

  st_range_agen.io.req.valid    := stMaskFire && stIsRangeClass
  st_range_agen.io.req.bits     := st_opnd.io.out.bits.uop
  st_range_agen.io.scalar.valid := stMaskFire && stIsRangeClass
  st_range_agen.io.scalar.bits  := st_opnd.io.out.bits
  st_range_agen.io.mask.valid   := st_msk.io.us_mask.valid
  st_range_agen.io.mask.bits    := st_msk.io.us_mask.bits
  st_range_agen.io.mask.rob_idx := st_msk.io.us_mask.rob_idx
  st_range_agen.io.brupdate     := io.brupdate
  st_range_agen.io.rob_flush    := io.rob_flush
  st_range_agen.io.st_data.foreach(_.ready := true.B)

  // =========================================================================
  // ---- INT RF (4 lanes) / VL RF (2 read lanes + 1 write) ----
  // =========================================================================

  io.int_rf_read_req(0) <> ld_opnd.io.int_rf_read_req(0)
  io.int_rf_read_req(1) <> ld_opnd.io.int_rf_read_req(1)
  io.int_rf_read_req(2) <> st_opnd.io.int_rf_read_req(0)
  io.int_rf_read_req(3) <> st_opnd.io.int_rf_read_req(1)
  ld_opnd.io.int_rf_read_rsp(0) := io.int_rf_read_rsp(0)
  ld_opnd.io.int_rf_read_rsp(1) := io.int_rf_read_rsp(1)
  st_opnd.io.int_rf_read_rsp(0) := io.int_rf_read_rsp(2)
  st_opnd.io.int_rf_read_rsp(1) := io.int_rf_read_rsp(3)
  ld_opnd.io.int_wb_snoop := io.int_wb_snoop
  st_opnd.io.int_wb_snoop := io.int_wb_snoop

  io.vl_read_addr(0) := ld_opnd.io.vl_read_addr
  io.vl_read_addr(1) := st_opnd.io.vl_read_addr
  ld_opnd.io.vl_read_data := io.vl_read_data(0)
  st_opnd.io.vl_read_data := io.vl_read_data(1)

  io.vl_wb.valid    := lcb.io.vl_wb.valid
  io.vl_wb.bits.pvl := lcb.io.vl_wb.bits.pvl
  io.vl_wb.bits.vl  := lcb.io.vl_wb.bits.vl

  // =========================================================================
  // ---- 4 (cont). Fill side into the six queues ----
  // =========================================================================

  ld_SSI_ADDR_Q.io.enq(0).valid := ld_elem_agen.io.addr_enq.valid
  ld_SSI_ADDR_Q.io.enq(0).bits.idx  := ld_elem_agen.io.addr_enq.bits.idx
  ld_SSI_ADDR_Q.io.enq(0).bits.data := ld_elem_agen.io.addr_enq.bits.data.asUInt
  ld_elem_agen.io.addr_enq.ready := ld_SSI_ADDR_Q.io.enq(0).ready
  for (i <- 1 until queuePorts) { ld_SSI_ADDR_Q.io.enq(i).valid := false.B; ld_SSI_ADDR_Q.io.enq(i).bits := DontCare }

  // .valid/.ready for this port are driven below, alongside the DGEN skid buffer.
  st_SSI_ADDR_Q.io.enq(0).bits.idx  := st_elem_agen.io.addr_enq.bits.idx
  st_SSI_ADDR_Q.io.enq(0).bits.data := st_elem_agen.io.addr_enq.bits.data.asUInt
  for (i <- 1 until queuePorts) { st_SSI_ADDR_Q.io.enq(i).valid := false.B; st_SSI_ADDR_Q.io.enq(i).bits := DontCare }

  ld_US_ADDR_Q.io.enq(0).valid := ld_range_agen.io.range.valid
  ld_US_ADDR_Q.io.enq(0).bits.idx  := resv.io.resv_resp(2)(0).base
  ld_US_ADDR_Q.io.enq(0).bits.data := ld_range_agen.io.range.bits.asUInt
  ld_range_agen.io.range.ready := ld_US_ADDR_Q.io.enq(0).ready
  for (i <- 1 until queuePorts) { ld_US_ADDR_Q.io.enq(i).valid := false.B; ld_US_ADDR_Q.io.enq(i).bits := DontCare }

  st_US_ADDR_Q.io.enq(0).valid := st_range_agen.io.range.valid
  st_US_ADDR_Q.io.enq(0).bits.idx  := resv.io.resv_resp(3)(0).base
  st_US_ADDR_Q.io.enq(0).bits.data := st_range_agen.io.range.bits.asUInt
  st_range_agen.io.range.ready := st_US_ADDR_Q.io.enq(0).ready
  for (i <- 1 until queuePorts) { st_US_ADDR_Q.io.enq(i).valid := false.B; st_US_ADDR_Q.io.enq(i).bits := DontCare }

  // ---- 8/DGEN: the SSI address->data cursor hand-off. VecElemAgen.elem_pub is
  // an un-back-pressured Valid; VecDgen.cursor is a real Decoupled that can
  // stall for several cycles on an R3 refill miss. Wiring them directly is a
  // combinational loop (cursor.valid would depend on pushFire which depends on
  // addr_enq.ready which would depend on cursor.ready). Resolved with a small
  // skid buffer: it absorbs the refill latency, and its own (registered)
  // occupancy -- not dgen's ready -- gates the SSI store's address enqueue, so
  // a beat is never presented to the address queue unless the buffer already
  // has guaranteed room for the matching elem_pub. See report. ----
  class ElemPubQEntry extends BoomBundle {
    val q_idx    = UInt(resvPtrSz.W)
    val elem_idx = UInt(vecVLSz.W)
    val seg_idx  = UInt(3.W)
    val last     = Bool()
  }
  val dgenSkidDepth = 4
  val dgenSkid = Module(new Queue(new ElemPubQEntry, dgenSkidDepth))
  val dgenSkidRoom = dgenSkid.io.count <= (dgenSkidDepth - 1).U

  st_elem_agen.io.addr_enq.ready := st_SSI_ADDR_Q.io.enq(0).ready && dgenSkidRoom
  st_SSI_ADDR_Q.io.enq(0).valid  := st_elem_agen.io.addr_enq.valid && dgenSkidRoom

  dgenSkid.io.enq.valid       := st_elem_agen.io.elem_pub.get.valid
  dgenSkid.io.enq.bits.q_idx    := st_elem_agen.io.elem_pub.get.bits.q_idx
  dgenSkid.io.enq.bits.elem_idx := st_elem_agen.io.elem_pub.get.bits.elem_idx
  dgenSkid.io.enq.bits.seg_idx  := st_elem_agen.io.elem_pub.get.bits.seg_idx
  dgenSkid.io.enq.bits.last     := st_elem_agen.io.elem_pub.get.bits.last

  dgen.io.cursor.valid       := dgenSkid.io.deq.valid
  dgen.io.cursor.bits.elem_idx := dgenSkid.io.deq.bits.elem_idx
  dgen.io.cursor.bits.seg_idx  := dgenSkid.io.deq.bits.seg_idx
  dgen.io.cursor.bits.eew      := st_opnd.io.out.bits.uop.v_eew.get
  dgen.io.cursor.bits.ordinal  := dgenSkid.io.deq.bits.q_idx
  dgen.io.cursor.bits.last     := dgenSkid.io.deq.bits.last
  dgenSkid.io.deq.ready      := dgen.io.cursor.ready

  dgen.io.brupdate := io.brupdate
  dgen.io.rob_flush := io.rob_flush
  io.vrf_r3_req := dgen.io.vrf_r3.req
  dgen.io.vrf_r3.gnt  := io.vrf_r3_gnt
  dgen.io.vrf_r3.resp := io.vrf_r3_resp

  //@req-spec-issue.d2
  //@req-spec-issue.d4
  // dgen.io.req.ready gates stPresent below, so by the time a store reaches
  // this pulse dgen is guaranteed free -- no separate FC_DGEN grant is visible
  // on this container's interface (see report on the six-step chain).
  //@req-spec-lsu.l1
  //@req-spec-lsu.l7
  //@req-spec-lsu.l8
  //@req-spec-lsu.l9
  // A segmented (is_shared) access hands off through pvtmp: dgen_operand
  // (Mux(is_shared, pvtmp, pvs3)) is VecDgen's own logic, fed here by the
  // uop this container passes through unmodified; a segmented load's pvtmp
  // placement group is likewise stamped by the agens and only read back here
  // (e.g. the LCB allocation walk's prn selection below).
  // The DGEN grant, not the AGEN pulse: VecStoreDgenPath offers it only once
  // dgen_operand_ready holds, so starting dgen on the AGEN pulse reads pvs3
  // before the producer has written it. data_base is still SAMPLED at the AGEN
  // pulse, where its resv lookup is live, and held for the later grant.
  // Held PER STORE, not in one register: a younger store's AGEN pulse can land
  // before an older store's DGEN grant, and a single register hands the older
  // store the younger one's vl and base.
  val stDgenVlTbl   = Reg(Vec(numStqEntries, UInt(vecVLSz.W)))
  //@req-spec-lsu.k2b
  // WIDTH: resvPtrSz, not log2Ceil(ssiQueueEntries). `resv_resp.base` is
  // resvPtrSz because it carries a WRAP BIT, and VecDgen's `data_base` is
  // ALREADY resvPtrSz -- so this table was the single narrow link in an
  // otherwise correctly-sized path, dropping the wrap bit in the middle of a
  // chain whose two ends are both right. An SSI store loses it once the tail
  // passes 512.
  val stDgenBaseTbl = Reg(Vec(numStqEntries, UInt(resvPtrSz.W)))
  val stDgenBaseVld = RegInit(VecInit(Seq.fill(numStqEntries)(false.B)))

  //@req-spec-lsu.k2b
  // ONE capture, at stOpPulse, for BOTH classes -- bit-identical to pre-class-C
  // on the common path. Lane 3's echo is live here because VecLsu enables that
  // read itself (see the resv_lookup(3) wiring); the fix is the READ ENABLE, not
  // the capture time.
  //
  // ⚠ DO NOT DEFER THIS CAPTURE TO stMaskFire. That was tried and is UNSAFE:
  // `dgen.io.req.valid` (:757) comes from the ISSUE UNIT via VecStoreDgenPath,
  // which gates `dgen_request` only on `!fu_agen` -- nothing orders the DGEN
  // grant against stOpPulse, let alone stMaskFire. Deferring widened the
  // DGEN-reads-before-AGEN-writes window by a cycle and broke ms11a4_vse_mask,
  // the one masked store that passed. The safety argument offered for it cited
  // `stStreamerBusy`, which is TRUE and about the WRONG PAIR: it orders AGEN
  // pulses against each other, not the DGEN grant against the mask fire.
  //@req-spec-lsu.j19
  // The per-row DGEN base is held from the AGEN pulse to the DGEN grant. A store killed in between never clears it, and the
  // NEXT store allocated to that STQ row would see a stale valid, take the dead store's base and enqueue its data outside
  // its own region. Re-allocating the row drops the stale capture (the new store's AGEN pulse is always later).
  for (w <- 0 until coreWidth) {
    when (vec.st_alloc(w).valid) { stDgenBaseVld(GetRealLSQIdx(vec.st_alloc(w).bits)) := false.B }
  }
  when (stOpPulse) {
    val agenIdx = GetRealLSQIdx(st_opnd.io.out.bits.uop.stq_idx)
    stDgenVlTbl(agenIdx)   := st_opnd.io.out.bits.vl
    stDgenBaseTbl(agenIdx) := Mux(stIsRangeClass, resv.io.resv_resp(3)(1).base, resv.io.resv_resp(1)(1).base)
    stDgenBaseVld(agenIdx) := true.B
  }

  //@req-spec-lsu.k2b
  // The lane whose echo we read must actually be live -- the general guard
  // against re-introducing this class. The lane-3 form is the symmetric partner
  // of the read enable above: if that enable is ever removed, this fires.
  assert(!(stOpPulse && !stIsRangeClass) || resv.io.resv_lookup(1).valid,
    "VecLsu: SSI data_base captured from resv lane 1 while that lane was dead -- resv_resp returns 0, not the held value")
  assert(!(stOpPulse && stIsRangeClass) || resv.io.resv_lookup(3).valid,
    "VecLsu: US range data_base captured from resv lane 3 while that lane was dead -- resv_resp returns 0, not the held value")
  //@req-spec-lsu.d7
  // uop, vl and data_base all name the store the issue unit granted. Taking the
  // uop from st_opnd instead sources bits and valid from different instructions.
  val stDgenIdx = GetRealLSQIdx(io.iss_st.bits.stq_idx)
  dgen.io.req.valid          := io.iss_st.valid && io.iss_st.bits.fu_code(FC_DGEN)
  dgen.io.req.bits.uop       := io.iss_st.bits
  dgen.io.req.bits.vl        := stDgenVlTbl(stDgenIdx)
  dgen.io.req.bits.data_base := stDgenBaseTbl(stDgenIdx)
  when (dgen.io.req.fire) { stDgenBaseVld(stDgenIdx) := false.B }

  io.st_dgen_base_vld := stDgenBaseVld.asUInt
  io.st_dgen_ready    := dgen.io.req.ready

  //@req-spec-lsu.k2b
  // vec_lsu_dgen_base_captured_before_grant. INDEPENDENT OF CLASS C, and it is
  // EXPECTED TO STILL FIRE -- the read-enable rework makes it less likely (the
  // capture lands a cycle earlier than the deferred version) but cannot remove
  // it: nothing orders the DGEN grant against `st_opnd.out`. When it fires,
  // triage it as its own item; do NOT fold it back into class C.
  //
  // The stakes are higher than "a wrong base". If the DGEN grant lands before
  // `stPresent`, `dgen.io.req.fire` drops `req.ready`, which BLOCKS `stPresent`
  // outright (:444) -- the store then stalls behind a dgen streaming from
  // uninitialised `stDgenVlTbl` AND `stDgenBaseTbl`, i.e. a wild store with a
  // garbage length. Measured pre-capture garbage: base 141 / -149, vl 219 / 21.
  //
  // ⚠ ASSERTION INPUT, NOT A GRANT GATE. Do not add this to dgen.io.req.valid:
  // it would stall the common path to guard a case that is a bug anyway.
  // The real fix is on the ISSUE side -- VecStoreDgenPath:98 should gate
  // `dgen_request` on the AGEN pass having reached its operand read, not merely
  // `!fu_agen`. That belongs to the issue-seam owner.
  assert(!(dgen.io.req.fire && !stDgenBaseVld(stDgenIdx)),
    "VecLsu: a DGEN grant read stDgenBaseTbl before any AGEN pulse captured it -- data_base AND vl are uninitialised registers, so this is a wild store with a garbage length, not merely a wrong base")

  // =========================================================================
  // ---- 5. Drain side: per-queue drain pointers and the beat expanders ----
  // =========================================================================
  // None of the six queues expose a "next entry to drain" pointer (head only
  // moves at retire, via resv's free); each direction/class therefore carries
  // its own drain-position register here, adjacent to the queues in spirit.

  val ldUsElemIdxSz = log2Ceil(vecVLen + 1)

  // ---- load, unit-stride ----
  val ldUsDrainPtr = RegInit(0.U(ld_US_ADDR_Q.ptrW.W))
  val ldUsCursor   = RegInit(0.U(ldUsElemIdxSz.W))
  ld_US_ADDR_Q.io.rd(0).req.valid := true.B
  ld_US_ADDR_Q.io.rd(0).req.bits  := ldUsDrainPtr
  // Connects the forward declaration at the load-admission point above.
  ldUsDrainPtrFwd := ldUsDrainPtr
  val ldUsDrainPtrPrev = RegNext(ldUsDrainPtr)
  // ===> THE ONE-AHEAD ARM IS WORTHLESS WITHOUT A BUBBLE-FREE HANDOFF AT THE
  // DRAIN. `rd(0)` has one cycle of read latency, so the cycle after a retire
  // the staged head is invalid even when the next range has long been sitting
  // in the queue. Prefetch the successor on the spare read port every cycle and
  // hand it over exactly on the retire cycle -- `ldUsAdvanced` tests a step of
  // EXACTLY ONE (a retire), not a squash rewind, where `rd(1)`'s response
  // belongs to the wrong slot and the Mux falls back to the old `rd(0)` bubble.
  val ldUsDrainPtrNext = (ldUsDrainPtr + 1.U)(ld_US_ADDR_Q.ptrW - 1, 0)
  ld_US_ADDR_Q.io.rd(1).req.valid := true.B
  ld_US_ADDR_Q.io.rd(1).req.bits  := ldUsDrainPtrNext
  val ldUsAdvanced    = (ldUsDrainPtrPrev + 1.U)(ld_US_ADDR_Q.ptrW - 1, 0) === ldUsDrainPtr
  val ldUsStagedValid = Mux(ldUsAdvanced, ld_US_ADDR_Q.io.rd(1).resp.filled,
    ld_US_ADDR_Q.io.rd(0).resp.filled && (ldUsDrainPtrPrev === ldUsDrainPtr))
  val ldUsStagedBits  = Mux(ldUsAdvanced, ld_US_ADDR_Q.io.rd(1).resp.data, ld_US_ADDR_Q.io.rd(0).resp.data)
    .asTypeOf(new VecRangeEntry)

  // Forward declaration. `ldRangeFaulted` is defined beside the exception shadow
  // several hundred lines below, and Scala would read a null here -- the same
  // trap the LCB-credit note in the spec calls out. Declare the Wire and connect
  // it there.
  val ldBeatStop = Wire(Bool())
  // A trimmed vleff retires its range entry HERE, because ld_beat cannot: us_pop
  // needs usAnyAdvance, which needs usGate, which needs !stop -- so a stopped
  // entry never pops itself. That is right for a trap (the flush retires it) and
  // wrong for a trim, which raises no trap: the instruction is architecturally
  // complete at the trimmed VL and its entry has no further beats to give.
  val ldUsTrimRetire = Wire(Bool())

  ld_beat.io.us_head.valid := ldUsStagedValid
  ld_beat.io.us_head.bits  := ldUsStagedBits
  ld_beat.io.us_cursor     := ldUsCursor
  ld_beat.io.stop          := ldBeatStop
  ld_beat.io.kill          := squash.io.kill(2)
  val ldUsRetire = ld_beat.io.us_pop || ldUsTrimRetire

  //@req-spec-lsu.j3
  // THE LOAD RANGE'S LCAM DUTY. One bit and one tag: ldUsDrainPtr serializes
  // ranges, so two can never be in pass 1 together. ARMED BY IDENTITY -- the
  // staged ldq_idx changing -- and never by a single retire EVENT, because a
  // trimmed vleff retires without a us_pop and an event-keyed arm would leave
  // the next range stranded with a CLEAR latch, silently reintroducing the
  // lane-0 defect for every range after the first. Reset value is OWED.
  // WIRE, not a register -- see the store mirror below for why an edge-detect
  // on identity lags the staged entry by a cycle and loses the duty.
  val ldLcamDoneVld = RegInit(false.B)
  val ldLcamDoneTag = Reg(UInt((1 + ldqAddrSz).W))
  val ldUsLcamOwed  = !(ldLcamDoneVld && ldLcamDoneTag === ldUsStagedBits.ldq_idx)
  when (io.rob_flush || squash.io.kill(2)) { ldLcamDoneVld := false.B }
  //@req-spec-lsu.j19
  // Same identity hazard as the store latch: a re-allocated LDQ index must not inherit a squashed load's discharged duty.
  when (vec.ld_alloc.map(a => a.valid && a.bits === ldLcamDoneTag).reduce(_ || _)) { ldLcamDoneVld := false.B }
  ld_beat.io.us_lcam_owed := ldUsLcamOwed

  when (ld_beat.io.us_cursor_wr.valid) { ldUsCursor := ld_beat.io.us_cursor_wr.bits }
  when (ldUsRetire) { ldUsCursor := 0.U; ldUsDrainPtr := ldUsDrainPtr + 1.U }
  //@req-spec-lsu.i3
  // ABANDONED is not COMPLETED. `ldUsRetire` is a completion event, so a killed or
  // flushed range never reaches it and the NEXT range resumed at the dead one's
  // cursor -- measured on ms4p6_vle32_2, where member 0 was never fetched. Last in
  // program order here so a kill beats a same-cycle advance.
  when (io.rob_flush || squash.io.kill(2)) { ldUsCursor := 0.U }
  //@req-spec-lsu.b4
  //@req-spec-lsu.j6
  // ==========================================================================
  // ---- SSI RESERVATION SLACK: the drain has to STEP OVER what was never
  //      filled ----
  // ==========================================================================
  // An SSI region is claimed at DISPATCH at its worst-case size, because neither
  // VL nor the mask is known yet. `VecElemAgen` then fills only `emit_ctr`
  // slots, leaving one contiguous hole at the end of the region.
  //
  // The design's answer to that was the surplus trim (`VecQueueReservation`
  // §7), whose own comment reasons that a refused trim "costs only capacity --
  // the full reservation is freed at retire instead". It does NOT: the three
  // SSI drain pointers below (`ldSsiBase`, `stSsiPass1Base`, `stSsiPass2Base`)
  // are plain `+1` counters over FILLED slots, so a hole parks them forever and
  // every later SSI access on that queue is dead. And the trim is granted only
  // while the region is still the queue's tail, which inside a loop it never is
  // -- the NEXT op claims its region at dispatch, long before this one reaches
  // its agen accept. Measured on `spmv_bare` (MegaBoom Wide): rob 73 with vl=3
  // reserved 4 slots at base 0, filled 0..2, drain stuck at 3; rob 113's
  // elements at 4..7 never issued and its LCB entry starved until
  // `lcbStallWatchdog` fired -- pointing, as ever, at the victim.
  //
  // ===> So do not try to reclaim the slack; STEP OVER it. The agen publishes
  // `(used_end, region_end)` when a walk ends short, and a drain that comes to
  // rest on `used_end` jumps to `region_end`.
  //
  // A MATCH TABLE, NOT A FIFO. Records are produced in agen-accept order but
  // consumed in region order, and the two differ: the SSI class deliberately has
  // no mirror of the range class's drain-order admission gate, so a younger SSI
  // op can be admitted (and walked) before an older one. A FIFO head would then
  // name a region the drain has not reached and the whole queue would wedge on a
  // record it holds itself. Matching on the pointer is order-independent.
  //
  // BACK-PRESSURE AT ADMISSION, not at the agen: `*_elem_agen.io.op.valid` is a
  // ONE-CYCLE pulse (`ldOpPulse`/`stOpPulse`), so an agen that refused an op
  // would drop it, not stall it. `ldPresent`/`stPresent` therefore hold the op
  // in its pending row until this table has room. That cannot deadlock: with
  // admission stopped the drain still runs, every jump frees an entry, and the
  // only thing that ever blocks the drain is the hole this table removes.
  val ssiSlackEntries = 8

  class SsiSlackTable(val name: String, val ptrW: Int) {
    val valid = RegInit(VecInit(Seq.fill(ssiSlackEntries)(false.B)))
    val from  = Reg(Vec(ssiSlackEntries, UInt(ptrW.W)))
    val to    = Reg(Vec(ssiSlackEntries, UInt(ptrW.W)))

    def room: Bool = valid.map(!_).reduce(_ || _)

    // hit / target / one-hot, for a drain pointer at rest.
    def lookup(ptr: UInt): (Bool, UInt, UInt) = {
      val hits = VecInit((0 until ssiSlackEntries).map(i => valid(i) && (from(i) === ptr))).asUInt
      (hits.orR, Mux1H(hits, to), hits)
    }
    def free(hitOH: UInt): Unit =
      for (i <- 0 until ssiSlackEntries) { when (hitOH(i)) { valid(i) := false.B } }

    // An entry freed THIS cycle is still `valid` in `freeOH`, so it is not
    // re-used until next cycle -- harmless, and it keeps alloc/free disjoint.
    def alloc(rec: Valid[VecSsiSlack]): Unit = {
      val freeOH = PriorityEncoderOH(VecInit(valid.map(!_)).asUInt)
      when (rec.valid) {
        assert(room, s"$name: a slack record arrived with the table full -- the admission gate that reserves a row for every walked SSI op was bypassed")
        for (i <- 0 until ssiSlackEntries) {
          when (freeOH(i)) {
            valid(i) := true.B
            from(i)  := rec.bits.used_end
            to(i)    := rec.bits.region_end
          }
        }
      }
    }

    // A squash rolls the queue's tail back; any record describing a region at or
    // beyond the new tail names slots that no longer exist, and leaving it armed
    // would make a LATER op's region get jumped over. Same distance-from-tail
    // total order the range rewind below uses, against the PRE-squash tail both
    // quantities were formed against. LAST, so it wins a same-cycle alloc.
    def squash(fire: Bool, newTail: UInt, qTail: UInt): Unit = {
      def distFromTail(x: UInt): UInt = (qTail - x)(ptrW - 1, 0)
      for (i <- 0 until ssiSlackEntries) {
        when (fire && valid(i) && (distFromTail(from(i)) <= distFromTail(newTail))) {
          valid(i) := false.B
        }
      }
    }
  }

  val ldSsiQIdx = queueSeq.indexOf(ld_SSI_ADDR_Q)
  val stSsiQIdx = queueSeq.indexOf(st_SSI_ADDR_Q)
  val ldSsiSlack = new SsiSlackTable("ld_SSI slack", ld_SSI_ADDR_Q.ptrW)
  val stSsiSlack = new SsiSlackTable("st_SSI slack", st_SSI_ADDR_Q.ptrW)
  // Connects the forward declarations beside the two admission points above.
  ldSsiSlackRoomFwd := ldSsiSlack.room
  stSsiSlackRoomFwd := stSsiSlack.room

  //@req-spec-lsu.i3
  // The drain pointer must follow the SAME rewind the queue's tail takes, or the two
  // walk apart and every later range stages at an index that is never filled.
  // LAST in program order: a squash can coincide with the retire increment above and
  // the rewind must win -- reordering these two `when`s reintroduces the defect.
  val ldUsQIdx = ldUsQIdxDis
  // ⚠ CONDITIONAL: the rewind must never move the pointer FORWARD -- q_squash.bits
  // is the surviving-allocation tail, ahead of a staged range that survives.
  //
  // THE CONDITION IS AN ORDER COMPARISON, NOT `!staged`. An earlier revision
  // guarded this with `!ldUsStagedValid || kill`, reading "nothing is staged right
  // now" as "the drain pointer is already past the surviving region". Those are
  // different statements: a range that SURVIVES the squash is un-staged whenever
  // its slot has not been filled yet -- the reservation is claimed at dispatch but
  // the entry is written when the range AGEN gets to it, which is any number of
  // cycles later, and a branch resolving in that window is ordinary. The rewind
  // then jumped the pointer FORWARD over every surviving unconsumed range, none of
  // which is ever drained again: no beat is issued, the LCB entries already
  // allocated for those ops sit short forever, and it surfaces as lcbStallWatchdog
  // on an unrelated entry thousands of cycles later. Measured on conv1d-vector
  // (MegaBoom): ranges at slots 10 (rob 28) and 11 (rob 32) both survived a branch
  // at ldq 37 -- the reservation correctly rolled the tail back to 12, ABOVE both
  // -- and the drain pointer was set to 12, skipping both. Zero beats followed.
  //
  // Compare in queue order, which is `head <= drainPtr <= tail` and
  // `head <= newTail <= tail` in modular arithmetic. Distance-from-the-tail is
  // therefore a total order over both, and it uses the queue's PRE-squash `tail`
  // register (io.resv.tail), which is what both quantities were formed against.
  // Rewind only when the pointer is at or beyond the new tail, i.e. only ever
  // BACKWARD. A full flush rolls the tail back to the head, where every pointer is
  // at-or-beyond and the rewind still fires, so the flush case is unchanged; a
  // killed staged range is younger than the branch and therefore sits at or above
  // the new tail, so it too still rewinds without a separate `kill` term.
  val ldUsNewTail = squash.io.q_squash(ldUsQIdx).bits(ld_US_ADDR_Q.ptrW - 1, 0)
  val ldUsQTail   = ld_US_ADDR_Q.io.resv.tail
  def ldUsDistFromTail(x: UInt): UInt = (ldUsQTail - x)(ld_US_ADDR_Q.ptrW - 1, 0)
  val ldUsSquashRewind = squash.io.q_squash(ldUsQIdx).valid &&
    (ldUsDistFromTail(ldUsDrainPtr) <= ldUsDistFromTail(ldUsNewTail))
  when (ldUsSquashRewind) {
    ldUsDrainPtr := ldUsNewTail
    //@req-spec-lsu.i3
    // The queue squash lands one cycle AFTER the kill pulse that clears the cursor, and the doomed range can still fire a
    // beat in between: its advance is then written over the kill's zero and the NEXT range staged at the rewound pointer
    // starts mid-range (member bytes never fetched, the LCB entry short forever). Rewinding the pointer rewinds the cursor.
    ldUsCursor := 0.U
  }
  ld_US_ADDR_Q.io.consume(0).valid := ldUsRetire
  ld_US_ADDR_Q.io.consume(0).bits  := ldUsDrainPtr
  for (i <- 1 until queuePorts) { ld_US_ADDR_Q.io.consume(i).valid := false.B; ld_US_ADDR_Q.io.consume(i).bits := 0.U }
  // rd(0) is the live drain lane and rd(1) is the one-ahead prefetch handoff
  // above; the remaining read lanes are unused here and tied off.
  for (i <- 2 to queuePorts) { ld_US_ADDR_Q.io.rd(i).req.valid := false.B; ld_US_ADDR_Q.io.rd(i).req.bits := 0.U }

  // ---- load, SSI: one shared base index, lane i always reads base+i ----
  val ldSsiBase = RegInit(0.U(ld_SSI_ADDR_Q.ptrW.W))
  val ldSsiBasePrev = RegNext(ldSsiBase)
  for (i <- 0 until lsuWidth) {
    val idxNow  = ldSsiBase + i.U
    val idxPrev = ldSsiBasePrev + i.U
    ld_SSI_ADDR_Q.io.rd(i).req.valid := true.B
    ld_SSI_ADDR_Q.io.rd(i).req.bits  := idxNow
    val stagedValid = ld_SSI_ADDR_Q.io.rd(i).resp.filled && (idxPrev === idxNow)
    ld_beat.io.ssi_head(i).valid := stagedValid
    ld_beat.io.ssi_head(i).bits  := ld_SSI_ADDR_Q.io.rd(i).resp.data.asTypeOf(new VecElemAccess)
    ld_SSI_ADDR_Q.io.consume(i).valid := ld_beat.io.ssi_pop(i)
    ld_SSI_ADDR_Q.io.consume(i).bits  := idxNow
  }
  //@req-spec-lsu.b4
  // The jump is qualified on ZERO pops so it can only fire with the pointer at
  // rest. `ldSsiBase` sitting on `used_end` means lane 0 has nothing filled to
  // present, so a pop is impossible then anyway -- the qualifier is there to
  // keep the two writers of this register provably exclusive, not because the
  // case is reachable.
  val ldSsiPops = PopCount(ld_beat.io.ssi_pop)
  val (ldSlackHit, ldSlackTo, ldSlackOH) = ldSsiSlack.lookup(ldSsiBase)
  val ldSlackJump = ldSlackHit && (ldSsiPops === 0.U)
  assert(PopCount(ldSlackOH) <= 1.U,
    "VecLsu: two live load-SSI slack records name the same used_end -- regions are disjoint, so this means a stale record survived a squash")
  when (ldSlackJump) {
    ldSsiBase := ldSlackTo
    ldSsiSlack.free(ldSlackOH)
    VecTrace.traceStruct("VecLsu", "ld_ssi_slack_skip", Seq(
      ("from", ldSsiBase), ("to", ldSlackTo)))
  } .otherwise {
    ldSsiBase := ldSsiBase + ldSsiPops
  }
  ldSsiSlack.alloc(ld_elem_agen.io.slack)
  ldSsiSlack.squash(squash.io.q_squash(ldSsiQIdx).valid,
                    squash.io.q_squash(ldSsiQIdx).bits(ld_SSI_ADDR_Q.ptrW - 1, 0),
                    ld_SSI_ADDR_Q.io.resv.tail)
  // The shared extra read port (beyond the lsuWidth drain lanes) has no
  // reader on the load address side -- forwarding/snoop only read data queues.
  ld_SSI_ADDR_Q.io.rd(queuePorts).req.valid := false.B
  ld_SSI_ADDR_Q.io.rd(queuePorts).req.bits  := 0.U

  // Driven below, beside the LCB allocation walk whose state it reads.

  // ---- store, unit-stride: two passes over the same retained entry ----
  //@req-spec-lsu.j7
  //@req-spec-lsu.j8
  //@req-spec-lsu.j12
  //@req-spec-lsu.j13
  //@req-spec-lsu.j14
  //@req-spec-lsu.j15
  //@req-spec-lsu.j16
  val stUsP2Ptr    = RegInit(0.U(st_US_ADDR_Q.ptrW.W))
  val stUsP1Ptr    = RegInit(0.U(st_US_ADDR_Q.ptrW.W))
  val stUsAhead    = RegInit(0.U((st_US_ADDR_Q.ptrW + 1).W))
  val stUsP1Cursor = RegInit(0.U(ldUsElemIdxSz.W))
  val stUsP2Cursor = RegInit(0.U(ldUsElemIdxSz.W))
  st_US_ADDR_Q.io.rd(0).req.valid := true.B
  st_US_ADDR_Q.io.rd(0).req.bits  := stUsP2Ptr
  val stUsP2PtrPrev = RegNext(stUsP2Ptr)
  val stUsP2Raw = st_US_ADDR_Q.io.rd(0).resp.filled && (stUsP2PtrPrev === stUsP2Ptr)
  val stUsP2Bits = st_US_ADDR_Q.io.rd(0).resp.data.asTypeOf(new VecRangeEntry)
  val stUsCommitted = EntryValidFromAge(vec.stq_head, vec.stq_commit_head, stUsP2Bits.stq_idx)
  val stUsP2Valid = stUsP2Raw && (stUsAhead =/= 0.U) && stUsCommitted

  st_US_ADDR_Q.io.rd(1).req.valid := true.B
  st_US_ADDR_Q.io.rd(1).req.bits  := stUsP1Ptr
  val stUsP1PtrPrev = RegNext(stUsP1Ptr)
  val stUsP1Valid = st_US_ADDR_Q.io.rd(1).resp.filled && (stUsP1PtrPrev === stUsP1Ptr) &&
    (stUsP1Ptr =/= st_US_ADDR_Q.io.resv.tail)
  val stUsP1Bits = st_US_ADDR_Q.io.rd(1).resp.data.asTypeOf(new VecRangeEntry)

  st_beat.io.us_head.valid   := stUsP2Valid
  st_beat.io.us_head.bits    := stUsP2Bits
  st_beat.io.us_cursor       := stUsP2Cursor
  st_beat.io.stop            := false.B
  st_beat.io.kill            := squash.io.kill(3)

  st_p1_beat.io.us_head.valid   := stUsP1Valid
  st_p1_beat.io.us_head.bits    := stUsP1Bits
  st_p1_beat.io.us_cursor       := stUsP1Cursor
  st_p1_beat.io.is_write_pass.get := false.B
  st_p1_beat.io.ssi_head(0).valid := false.B
  st_p1_beat.io.ssi_head(0).bits  := 0.U.asTypeOf(new VecElemAccess)
  st_p1_beat.io.st_us_data.get.valid := false.B
  st_p1_beat.io.st_us_data.get.bits  := 0.U
  st_p1_beat.io.st_ssi_data.get(0).valid := false.B
  st_p1_beat.io.st_ssi_data.get(0).bits  := 0.U
  st_p1_beat.io.stop            := false.B
  st_p1_beat.io.kill            := squash.io.kill(5)

  val stUsP1TotalElems = stUsP1Bits.len >> stUsP1Bits.eew
  // Spec defect (see report): VecRangeAgen's `len` for a segmented
  // unit-stride access is not multiplied by nf, so this pass-1-complete
  // detection (and VecBeatExpander's own completion) undercounts nf>1.
  val stUsP1Done = stUsP1Valid && st_p1_beat.io.us_cursor_wr.valid &&
    (st_p1_beat.io.us_cursor_wr.bits >= stUsP1TotalElems)
  when (st_p1_beat.io.us_cursor_wr.valid) {
    stUsP1Cursor := st_p1_beat.io.us_cursor_wr.bits
    when (stUsP1Done) { stUsP1Cursor := 0.U }
  }
  when (st_beat.io.us_cursor_wr.valid) { stUsP2Cursor := st_beat.io.us_cursor_wr.bits }
  when (st_beat.io.us_pop) { stUsP2Cursor := 0.U }
  //@req-spec-lsu.i3
  when (io.rob_flush || squash.io.kill(5)) { stUsP1Cursor := 0.U }

  val stUsQIdx       = queueSeq.indexOf(st_US_ADDR_Q)
  //@req-spec-lsu.i3
  // Same one-cycle skew as the load cursor: the queue squash lands after the kill pulse that cleared the cursors, and a
  // doomed range can still advance its cursor in between. A cursor belongs to a pointer; when the squash rewinds the pointer
  // (the pointer is at or beyond the new tail) the cursor restarts, or the next range staged there resumes mid-range.
  val stUsNewTail = squash.io.q_squash(stUsQIdx).bits(st_US_ADDR_Q.ptrW - 1, 0)
  val stUsQTailNow = st_US_ADDR_Q.io.resv.tail
  def stUsDistFromTail(x: UInt): UInt = (stUsQTailNow - x)(st_US_ADDR_Q.ptrW - 1, 0)
  val stUsP1Rewind = squash.io.q_squash(stUsQIdx).valid && (stUsDistFromTail(stUsP1Ptr) <= stUsDistFromTail(stUsNewTail))
  val stUsP2Rewind = squash.io.q_squash(stUsQIdx).valid && (stUsDistFromTail(stUsP2Ptr) <= stUsDistFromTail(stUsNewTail))
  when (stUsP1Rewind) { stUsP1Cursor := 0.U }
  when (stUsP2Rewind) { stUsP2Cursor := 0.U }
  val stUsP2PtrNext  = Mux(st_beat.io.us_pop, st_US_ADDR_Q.wrapAdd(stUsP2Ptr, 1.U), stUsP2Ptr)
  val stUsEffTail    = Mux(squash.io.q_squash(stUsQIdx).valid,
    squash.io.q_squash(stUsQIdx).bits(st_US_ADDR_Q.ptrW - 1, 0), st_US_ADDR_Q.io.resv.tail)
  val stUsCountNext  = st_US_ADDR_Q.wrapSub(stUsEffTail, stUsP2PtrNext)
  val stUsAheadRaw   = stUsAhead + stUsP1Done.asUInt - st_beat.io.us_pop.asUInt
  val stUsAheadNext  = Mux(stUsAheadRaw > stUsCountNext, stUsCountNext, stUsAheadRaw)
  stUsP2Ptr := stUsP2PtrNext
  stUsAhead := stUsAheadNext
  stUsP1Ptr := st_US_ADDR_Q.wrapAdd(stUsP2PtrNext, stUsAheadNext(st_US_ADDR_Q.ptrW - 1, 0))

  assert(stUsAhead <= st_US_ADDR_Q.wrapSub(st_US_ADDR_Q.io.resv.tail, stUsP2Ptr),
    "VecLsu: stUsAhead exceeds the store US reservation count -- a squashed pass-1-complete range survived the clamp")
  assert(!(st_p1_beat.io.req(0).valid && st_p1_beat.io.req(0).bits.uses_dcache),
    "VecLsu: the pass-1 expander requested the D$ -- only pass 2 may write")
  assert(stUsP1Ptr === st_US_ADDR_Q.wrapAdd(stUsP2Ptr, stUsAhead(st_US_ADDR_Q.ptrW - 1, 0)),
    "VecLsu: stUsP1Ptr diverged from stUsP2Ptr + stUsAhead")
  assert(!st_beat.io.us_head.valid || stUsAhead =/= 0.U,
    "VecLsu: a pass-2 US head is valid while no range has completed pass 1 -- pass 2 would read a base that was never rewritten")

  //@req-spec-lsu.j3
  // THE STORE RANGE'S LCAM DUTY -- a pure SELECTOR, blocking nothing. One bit
  // and one tag: stUsDrainPtr advances only at us_pop and a store's us_pop
  // requires is_write_pass, so pass 1 of range N strictly precedes staging of
  // N+1 and two ranges can never be in pass 1 together. ARMED BY IDENTITY, so
  // it is self-correcting whichever path retired the previous range. Pass 1 and
  // pass 2 share a stq_idx, so the tag does not re-arm between passes -- correct,
  // since uses_lcam is !writePass-gated anyway.
  // ⚠ `owed` IS A WIRE, NOT A REGISTER, AND THAT IS THE WHOLE POINT.
  // An earlier revision made it a RegInit armed by `when (staged.stq_idx =/=
  // tag) { owed := true }`. That is an EDGE-DETECT on identity, not a function
  // OF identity, and it LAGS the staged entry by one cycle: in the cycle a new
  // range first stages, `owed` still holds the PREVIOUS range's value -- normally
  // false, just cleared by the previous store's presentation. A pass-1 beat
  // firing in that cycle then took no duty, and a presentation landing there
  // compared against a stale tag. One defect, two symptoms, and it is invisible
  // with a SINGLE store because the lag falls in the reset window where `owed`
  // is already true (ms11a2_vse passed; ten multi-store rows did not).
  // Deriving it from an identity COMPARISON instead makes it true in the same
  // cycle the new range stages, with no edge and nothing to lag.
  val stLcamDoneVld = RegInit(false.B)
  val stLcamDoneTag = RegInit(0.U((1 + stqAddrSz).W))
  val stUsLcamOwed  = !(stLcamDoneVld && stLcamDoneTag === stUsP1Bits.stq_idx)
  //@req-spec-lsu.j18
  // A COMMITTED store survives a pipeline flush (an order-fail refetch of a younger load): its pass 1
  // already presented, so the done latch must survive too or the duty is owed forever and the drain stalls.
  val stUsP1Committed = EntryValidFromAge(vec.stq_head, vec.stq_commit_head, stUsP1Bits.stq_idx)
  // ...but only if the latch still names THIS store: a wrong-path store presented after it leaves its own tag behind, and the
  // committed survivor then owes a duty that nothing will ever discharge (drain wedged with lcam_owed=1).
  when ((io.rob_flush || squash.io.kill(5)) && !(stUsP1Committed && stLcamDoneTag === stUsP1Bits.stq_idx)) { stLcamDoneVld := false.B }
  //@req-spec-lsu.j19
  // The duty latch is ARMED BY IDENTITY, so a squashed store's stale tag must not survive the re-allocation of its
  // STQ index to a new store (squash rolls the tail back and the SAME index is handed out again): the new store would
  // see its duty as already discharged, never present its range, and its rob_unsafe bit would never clear.
  when (vec.st_alloc.map(a => a.valid && a.bits === stLcamDoneTag).reduce(_ || _)) { stLcamDoneVld := false.B }
  //@req-spec-lsu.j17
  // Pass 2 (the write pass) never carries the LCAM duty: pass 1 owns it and runs ahead, so by the time pass 2
  // drains an entry the owed latch describes a LATER entry and would wedge the drain.
  st_beat.io.us_lcam_owed := false.B
  st_p1_beat.io.us_lcam_owed := stUsLcamOwed

  // TEMP PROBE -- the store US drain FSM, every cycle it is staged but not
  // advancing. The relaxed CII gate wedges with a store that has both its address
  // range and its data enqueued and never fires, and no existing trace names which
  // of the four terms of `stUsStagedValid` is low or whether the write pass is
  // waiting on commit. Printed unconditionally while staged so the transition into
  // the wedge is visible, not just the steady state.
  {
    val stUsProbeStuck = RegInit(0.U(16.W))
    when (st_beat.io.us_pop) { stUsProbeStuck := 0.U } .otherwise { stUsProbeStuck := stUsProbeStuck + 1.U }
    when (stUsProbeStuck > 64.U && stUsProbeStuck(5, 0) === 0.U) {
      VecTrace.traceStruct("VecLsu", "st_drain_stuck", Seq(
        ("drain_ptr",   stUsP2Ptr),
        ("cursor",      stUsP2Cursor),
        ("p1_ptr",      stUsP1Ptr),
        ("ahead",       stUsAhead),
        ("staged_raw",  stUsP2Raw.asUInt),
        ("filled",      st_US_ADDR_Q.io.rd(0).resp.filled.asUInt),
        ("committed",   stUsCommitted.asUInt),
        ("stq_idx",     stUsP2Bits.stq_idx),
        ("stq_head",    vec.stq_head),
        ("stq_cmt_hd",  vec.stq_commit_head),
        ("rob_idx",     stUsP2Bits.rob_idx),
        ("lcam_owed",   stUsLcamOwed.asUInt),
        ("req0_valid",  st_beat.io.req(0).valid.asUInt),
        ("req0_ready",  st_beat.io.req(0).ready.asUInt),
        ("stuck",       stUsProbeStuck)))
    }
  }

  for (i <- 0 until queuePorts) { st_US_ADDR_Q.io.consume(i).valid := false.B; st_US_ADDR_Q.io.consume(i).bits := 0.U }
  for (i <- 2 to queuePorts) { st_US_ADDR_Q.io.rd(i).req.valid := false.B; st_US_ADDR_Q.io.rd(i).req.bits := 0.U }

  val stP1Lane = lsuWidth - 1
  val stUsXlateFire = st_p1_beat.io.req(0).fire && st_p1_beat.io.req(0).bits.uses_tlb
  // ONLY the range's FIRST beat may rewrite base: every beat translates, and each
  // later paddr is base+offset, so an unqualified write-back leaves the entry
  // pointing at whichever beat translated last and the write pass starts there.
  val stUsXlateStagePrev = RegNext(stUsXlateFire && st_p1_beat.io.req(0).bits.first, false.B)
  val stUsXlateIdxPrev   = RegNext(stUsP1Ptr)
  st_US_ADDR_Q.io.update.get(0).valid      := stUsXlateStagePrev && vec.xlate_resp(stP1Lane).valid
  st_US_ADDR_Q.io.update.get(0).bits.idx   := stUsXlateIdxPrev
  st_US_ADDR_Q.io.update.get(0).bits.data  := {
    val u = WireDefault(stUsP1Bits)
    u.base := vec.xlate_resp(stP1Lane).bits.paddr
    u.asUInt
  }
  for (i <- 1 until queuePorts) { st_US_ADDR_Q.io.update.get(i).valid := false.B; st_US_ADDR_Q.io.update.get(i).bits := DontCare }

  // The US store's data queue holds one entry PER GROUP MEMBER at
  // us_data_base + member, independent of the address queue's own index.
  val stUsDataMemberPtr = RegInit(0.U(log2Ceil(maxVecMembers).W))
  when (st_beat.io.us_pop) { stUsDataMemberPtr := 0.U }
    .elsewhen (st_beat.io.st_us_data_pop.get) { stUsDataMemberPtr := stUsDataMemberPtr + 1.U }
  val stUsDataIdx = stUsP2Bits.us_data_base + stUsDataMemberPtr
  st_US_DATA_Q.io.rd(0).req.valid := stUsP2Raw && (stUsAhead =/= 0.U)
  st_US_DATA_Q.io.rd(0).req.bits  := stUsDataIdx
  val stUsDataIdxPrev = RegNext(stUsDataIdx)
  val stUsDataValid = st_US_DATA_Q.io.rd(0).resp.filled && (stUsDataIdxPrev === stUsDataIdx)
  st_beat.io.st_us_data.get.valid := stUsDataValid
  st_beat.io.st_us_data.get.bits  := st_US_DATA_Q.io.rd(0).resp.data.asTypeOf(new VecDgenUsPayload).data
  for (i <- 1 until queuePorts) { st_US_DATA_Q.io.rd(i).req.valid := false.B; st_US_DATA_Q.io.rd(i).req.bits := 0.U }
  for (i <- 0 until queuePorts) { st_US_DATA_Q.io.consume(i).valid := false.B; st_US_DATA_Q.io.consume(i).bits := 0.U }

  // ---- store, SSI: pass 1 (translate, opportunistic) and pass 2 (write,
  // committed-gated) share the drain read ports, one pass active per cycle.
  // Simplification (see report): pass 2 for the whole SSI store queue does not
  // start until pass 1 has drained everything claimed so far -- always safe,
  // not maximally concurrent. ----
  val stSsiPass1Base = RegInit(0.U(st_SSI_ADDR_Q.ptrW.W))
  val stSsiPass2Base = RegInit(0.U(st_SSI_ADDR_Q.ptrW.W))
  val stSsiDoPass2 = stSsiPass1Base === st_SSI_ADDR_Q.io.resv.tail
  val stSsiActiveBase = Mux(stSsiDoPass2, stSsiPass2Base, stSsiPass1Base)
  val stSsiActiveBasePrev = RegNext(stSsiActiveBase)
  val stSsiDoPass2Prev = RegNext(stSsiDoPass2, false.B)

  for (i <- 0 until lsuWidth) {
    val idxNow  = stSsiActiveBase + i.U
    val idxPrev = stSsiActiveBasePrev + i.U
    st_SSI_ADDR_Q.io.rd(i).req.valid := true.B
    st_SSI_ADDR_Q.io.rd(i).req.bits  := idxNow
    val entry = st_SSI_ADDR_Q.io.rd(i).resp.data.asTypeOf(new VecElemAccess)
    val committed = EntryValidFromAge(vec.stq_head, vec.stq_commit_head, entry.uop.stq_idx)
    val readOk = (idxPrev === idxNow) && (stSsiDoPass2Prev === stSsiDoPass2)
    val stagedValid = st_SSI_ADDR_Q.io.rd(i).resp.filled && readOk && (!stSsiDoPass2Prev || committed)
    st_beat.io.ssi_head(i).valid := stagedValid
    st_beat.io.ssi_head(i).bits  := entry

    //@req-spec-lsu.d5 (dgen pairs the SSI address/data halves by absolute index)
    st_SSI_DATA_Q.io.rd(i).req.valid := true.B
    st_SSI_DATA_Q.io.rd(i).req.bits  := idxNow
    val dataStagedValid = st_SSI_DATA_Q.io.rd(i).resp.filled && readOk
    st_beat.io.st_ssi_data.get(i).valid := dataStagedValid
    st_beat.io.st_ssi_data.get(i).bits  := st_SSI_DATA_Q.io.rd(i).resp.data.asTypeOf(new VecDgenSsiPayload).data
  }
  // ONE PORT, TWO PASS STATES: the US head and the SSI heads share
  // is_write_pass, so it must follow whichever class the expander is servicing.
  // A bare SSI assignment here last-connect-wins and strands every US store in
  // its translate pass -- it never pops, never drains, and the fence hangs.
  st_beat.io.is_write_pass.get := Mux(stUsP2Valid, true.B, stSsiDoPass2Prev)
  val stSsiAdvance = PopCount(st_beat.io.ssi_pop)
  //@req-spec-lsu.b4
  // BOTH passes have to step over the hole, and the record must survive until
  // the TRAILING one has. Pass 2 never overtakes pass 1 (`stSsiDoPass2` only
  // lets it run once pass 1 has reached the tail), so freeing on the pass-2 jump
  // frees it exactly once, after both are past.
  val (stP1Hit, stP1To, _)      = stSsiSlack.lookup(stSsiPass1Base)
  val (stP2Hit, stP2To, stP2OH) = stSsiSlack.lookup(stSsiPass2Base)
  val stP1Jump = !stSsiDoPass2Prev && stP1Hit && (stSsiAdvance === 0.U)
  val stP2Jump =  stSsiDoPass2Prev && stP2Hit && (stSsiAdvance === 0.U)
  assert(PopCount(stP2OH) <= 1.U,
    "VecLsu: two live store-SSI slack records name the same used_end -- regions are disjoint, so this means a stale record survived a squash")
  when (stP1Jump)                  { stSsiPass1Base := stP1To }
    .elsewhen (!stSsiDoPass2Prev)  { stSsiPass1Base := stSsiPass1Base + stSsiAdvance }
  when (stP2Jump)                  { stSsiPass2Base := stP2To }
    .elsewhen (stSsiDoPass2Prev)   { stSsiPass2Base := stSsiPass2Base + stSsiAdvance }
  when (stP2Jump) {
    stSsiSlack.free(stP2OH)
    VecTrace.traceStruct("VecLsu", "st_ssi_slack_skip", Seq(
      ("from", stSsiPass2Base), ("to", stP2To)))
  }
  stSsiSlack.alloc(st_elem_agen.io.slack)
  stSsiSlack.squash(squash.io.q_squash(stSsiQIdx).valid,
                    squash.io.q_squash(stSsiQIdx).bits(st_SSI_ADDR_Q.ptrW - 1, 0),
                    st_SSI_ADDR_Q.io.resv.tail)
  // A store's filled bit is never cleared by consume (VecElemQueue: consume_mask
  // is forced to 0 for isStore); the region frees only at retire, already wired.
  for (i <- 0 until lsuWidth) { st_SSI_ADDR_Q.io.consume(i).valid := false.B; st_SSI_ADDR_Q.io.consume(i).bits := 0.U }
  for (i <- 0 until lsuWidth) { st_SSI_DATA_Q.io.consume(i).valid := false.B; st_SSI_DATA_Q.io.consume(i).bits := 0.U }
  st_SSI_ADDR_Q.io.rd(queuePorts).req.valid := false.B
  st_SSI_ADDR_Q.io.rd(queuePorts).req.bits  := 0.U

  val stSsiXlateStageValid = RegInit(VecInit(Seq.fill(lsuWidth)(false.B)))
  val stSsiXlateStageIdx   = Reg(Vec(lsuWidth, UInt(st_SSI_ADDR_Q.ptrW.W)))
  val stSsiXlateStageEntry = Reg(Vec(lsuWidth, new VecElemAccess))
  for (i <- 0 until lsuWidth) {
    val fires = st_beat.io.req(i).fire && st_beat.io.req(i).bits.uses_tlb && !stSsiDoPass2Prev
    stSsiXlateStageValid(i) := fires
    stSsiXlateStageIdx(i)   := stSsiActiveBase + i.U
    stSsiXlateStageEntry(i).uop     := st_beat.io.req(i).bits.uop
    stSsiXlateStageEntry(i).vaddr   := st_beat.io.req(i).bits.vaddr
    stSsiXlateStageEntry(i).eew     := st_beat.io.req(i).bits.eew
    stSsiXlateStageEntry(i).byte_en := st_beat.io.req(i).bits.byte_en
    stSsiXlateStageEntry(i).first   := st_beat.io.req(i).bits.first
    stSsiXlateStageEntry(i).last    := st_beat.io.req(i).bits.last

    st_SSI_ADDR_Q.io.update.get(i).valid    := stSsiXlateStageValid(i) && vec.xlate_resp(i).valid
    st_SSI_ADDR_Q.io.update.get(i).bits.idx := stSsiXlateStageIdx(i)
    st_SSI_ADDR_Q.io.update.get(i).bits.data := {
      val u = WireDefault(stSsiXlateStageEntry(i))
      u.vaddr := vec.xlate_resp(i).bits.paddr
      u.asUInt
    }
  }

  // ---- DGEN's two data enqueues, into the two data queues named at the
  // absolute indices it derived from resv (SSI) / its own us_data_base (US) ----
  st_SSI_DATA_Q.io.enq(0).valid      := dgen.io.ssi_data_enq.valid
  st_SSI_DATA_Q.io.enq(0).bits.idx   := dgen.io.ssi_data_enq.bits.idx
  st_SSI_DATA_Q.io.enq(0).bits.data  := dgen.io.ssi_data_enq.bits.data.asUInt
  dgen.io.ssi_data_enq.ready         := st_SSI_DATA_Q.io.enq(0).ready
  for (i <- 1 until queuePorts) { st_SSI_DATA_Q.io.enq(i).valid := false.B; st_SSI_DATA_Q.io.enq(i).bits := DontCare }

  st_US_DATA_Q.io.enq(0).valid      := dgen.io.us_data_enq.valid
  st_US_DATA_Q.io.enq(0).bits.idx   := dgen.io.us_data_enq.bits.idx
  st_US_DATA_Q.io.enq(0).bits.data  := dgen.io.us_data_enq.bits.data.asUInt
  dgen.io.us_data_enq.ready         := st_US_DATA_Q.io.enq(0).ready
  for (i <- 1 until queuePorts) { st_US_DATA_Q.io.enq(i).valid := false.B; st_US_DATA_Q.io.enq(i).bits := DontCare }

  //@req-spec-memord.b6 (fwd's forwarding read of the store data queues -- the
  // shared port beyond the drain lanes; snoop needs no data-queue read of its
  // own under the data_filled approximation below, so no arbitration is built)
  st_SSI_DATA_Q.io.rd(queuePorts).req.valid := fwd.io.st_ssi_rd.req.valid
  st_SSI_DATA_Q.io.rd(queuePorts).req.bits  := fwd.io.st_ssi_rd.req.bits
  fwd.io.st_ssi_rd.req.ready := true.B
  fwd.io.st_ssi_rd.resp.data   := st_SSI_DATA_Q.io.rd(queuePorts).resp.data.asTypeOf(new VecDgenSsiPayload).data
  fwd.io.st_ssi_rd.resp.filled := st_SSI_DATA_Q.io.rd(queuePorts).resp.filled

  st_US_DATA_Q.io.rd(queuePorts).req.valid := fwd.io.st_us_rd.req.valid
  st_US_DATA_Q.io.rd(queuePorts).req.bits  := fwd.io.st_us_rd.req.bits
  fwd.io.st_us_rd.req.ready := true.B
  fwd.io.st_us_rd.resp.data   := st_US_DATA_Q.io.rd(queuePorts).resp.data.asTypeOf(new VecDgenUsPayload).data
  fwd.io.st_us_rd.resp.filled := st_US_DATA_Q.io.rd(queuePorts).resp.filled

  // =========================================================================
  // ---- 7. VecGroupCopy's launch, and the R2/W0 mux ----
  // =========================================================================

  //@req-spec-lsu.m13
  //@req-spec-lsu.m14
  val ldLcbTrigger = ldMaskFire && (ld_opnd.io.out.bits.uop.v_is_whole_reg.get ||
    !(ld_opnd.io.out.bits.vl_zero || ld_msk.io.all_inactive))
  // Exact complement of ldLcbTrigger: gcopy completes the group ONLY for the ops
  // that generate no memory access, or it races the load that does.
  gcopy.io.launch.valid            := ldMaskFire && !ld_opnd.io.out.bits.uop.v_is_whole_reg.get &&
    (ld_opnd.io.out.bits.vl_zero || ld_msk.io.all_inactive)
  gcopy.io.launch.bits.uop         := ld_opnd.io.out.bits.uop
  gcopy.io.launch.bits.vl_zero     := ld_opnd.io.out.bits.vl_zero
  gcopy.io.launch.bits.all_inactive := ld_msk.io.all_inactive
  gcopy.io.kill   := squash.io.kill(4)
  gcopy.io.squash.valid := squash.io.resv_rollback.valid
  gcopy.io.squash.bits  := squash.io.resv_rollback.bits.ldq_idx
  gcopy.io.flush  := io.rob_flush_kill

  gcopy.io.lcb_r2_req := lcb.io.stale_req
  lcb.io.stale_resp    := gcopy.io.lcb_r2_data
  gcopy.io.lcb_w0.valid     := lcb.io.vrf_write(0).valid
  gcopy.io.lcb_w0.bits.addr := lcb.io.vrf_write(0).bits.addr
  gcopy.io.lcb_w0.bits.data := lcb.io.vrf_write(0).bits.data
  gcopy.io.lcb_w0.bits.mask := lcb.io.vrf_write(0).bits.mask

  io.vrf_r2_req        := gcopy.io.vrf_r2_req
  gcopy.io.vrf_r2_data := io.vrf_r2_resp

  io.vrf_w0.valid     := gcopy.io.vrf_w0.valid
  io.vrf_w0.bits.addr := gcopy.io.vrf_w0.bits.addr
  io.vrf_w0.bits.data := gcopy.io.vrf_w0.bits.data
  io.vrf_w0.bits.mask := gcopy.io.vrf_w0.bits.mask

  io.vrf_w1.foreach { w1 =>
    w1.valid     := lcb.io.vrf_write(1).valid
    w1.bits.addr := lcb.io.vrf_write(1).bits.addr
    w1.bits.data := lcb.io.vrf_write(1).bits.data
    w1.bits.mask := lcb.io.vrf_write(1).bits.mask
  }

  // =========================================================================
  // ---- LCB: allocation walk (one member per cycle), responses, completion ----
  // =========================================================================

  val lcbWalkActive  = RegInit(false.B)
  val lcbWalkUop     = Reg(new MicroOp)
  val lcbWalkMembers = Reg(UInt(log2Ceil(maxVecMembers + 1).W))
  val lcbWalkIdx     = Reg(UInt(log2Ceil(maxVecMembers).W))
  val lcbWalkVl      = Reg(UInt(vecVLSz.W))
  val lcbWalkMask    = Reg(UInt(vecVLen.W))

  when (ldLcbTrigger) {
    lcbWalkActive  := true.B
    lcbWalkUop     := ld_opnd.io.out.bits.uop
    lcbWalkMembers := ld_opnd.io.out.bits.uop.v_emul.get
    lcbWalkIdx     := 0.U
    lcbWalkVl      := ld_opnd.io.out.bits.vl
    lcbWalkMask    := ld_msk.io.us_mask.bits
  }
  when (lcbWalkActive && lcb.io.alloc.ready) {
    // `+&`: at EMUL = maxVecMembers the truncating `+` wraps the narrower walk index
    // to 0, the test never holds, and the walk deadlocks the drain at free_count = 0.
    val done = (lcbWalkIdx +& 1.U) === lcbWalkMembers
    lcbWalkIdx := lcbWalkIdx + 1.U
    when (done) { lcbWalkActive := false.B }
  }
  // Connects the forward declaration at the load-admission point above, which is
  // what now ENFORCES the assert below rather than merely checking it.
  lcbWalkBusy := lcbWalkActive

  // A walk that fails to terminate has no downstream signature but a hang, and it
  // cannot be caught by bounding the index: the wrap it comes from is what hides it.
  assert(!(ldLcbTrigger && lcbWalkActive),
    "VecLsu: a load's LCB allocation walk began while the previous walk was still allocating")

  lcb.io.alloc.valid := lcbWalkActive
  lcb.io.alloc.bits.prn := Mux(lcbWalkUop.is_shared.get, lcbWalkUop.pvtmp.get(lcbWalkIdx), lcbWalkUop.pvdest.get(lcbWalkIdx))
  lcb.io.alloc.bits.ldq_idx        := lcbWalkUop.ldq_idx
  lcb.io.alloc.bits.rob_idx        := lcbWalkUop.rob_idx
  lcb.io.alloc.bits.member_idx     := lcbWalkIdx
  lcb.io.alloc.bits.members_target := lcbWalkMembers

  //@req-spec-lsu.e8
  //@req-spec-lsu.e21
  //@req-spec-lsu.e22
  //@req-spec-lsu.e23
  // active_bytes is the COMPLETION CONTRACT: the LCB holds the entry until every
  // active byte is covered, so a byte no beat will ever deliver hangs the group.
  val lcbVLenBytes = vecVLen / 8
  val lcbAllBytes  = ((BigInt(1) << lcbVLenBytes) - 1).U(lcbVLenBytes.W)

  val lcbActiveByEew = (0 until 4).map { e =>
    val epr    = lcbVLenBytes >> e
    val eprW   = log2Ceil(epr + 1)
    val first  = (lcbWalkIdx << log2Ceil(epr)).asUInt
    val rel    = (lcbWalkMask >> first)(epr - 1, 0)
    val relVl  = Mux(lcbWalkVl > first, lcbWalkVl - first, 0.U)
    // Clamped to eprW bits before the shift: the unclamped operand is vecVLSz wide
    // and would infer a shifter hundreds of bits wider than the epr+1 it can reach.
    val relVlC = Mux(relVl > epr.U, epr.U(eprW.W), relVl(eprW - 1, 0))
    val below  = ((1.U((epr + 1).W) << relVlC) - 1.U)(epr - 1, 0)
    FillInterleaved(1 << e, rel & below)
  }

  // A mask op's EVL is ceil(vl/8) BYTES in member 0; its vtype elements do not
  // describe the transfer, so the per-EEW form above does not apply to it.
  val lcbMaskBytes  = (lcbWalkVl +& 7.U) >> 3
  val lcbMaskBytesW = log2Ceil(lcbVLenBytes + 1)
  val lcbMaskBytesC = Mux(lcbMaskBytes > lcbVLenBytes.U,
    lcbVLenBytes.U(lcbMaskBytesW.W), lcbMaskBytes(lcbMaskBytesW - 1, 0))
  val lcbMaskActive = Mux(lcbWalkIdx === 0.U,
    ((1.U((lcbVLenBytes + 1).W) << lcbMaskBytesC) - 1.U)(lcbVLenBytes - 1, 0), 0.U)

  val lcbActive = Mux(lcbWalkUop.v_is_whole_reg.get, lcbAllBytes,
    Mux(lcbWalkUop.v_is_mask.get, lcbMaskActive,
      Mux1H(UIntToOH(lcbWalkUop.v_eew.get, 4), lcbActiveByEew)))

  lcb.io.alloc.bits.active_bytes   := lcbActive
  lcb.io.alloc.bits.inactive_bytes := (~lcbActive).asUInt & lcbAllBytes
  lcb.io.alloc.bits.undisturbed    := Mux(lcbWalkUop.v_is_masked.get,
    lcbWalkUop.v_mask_undist.get || lcbWalkUop.v_tail_undist.get,
    lcbWalkUop.v_tail_undist.get)
  lcb.io.alloc.bits.stale_prn      := lcbWalkUop.stale_pvdest.get(lcbWalkIdx)
  lcb.io.alloc.bits.is_ff          := lcbWalkUop.v_is_ff.get
  lcb.io.alloc.bits.pvl            := lcbWalkUop.pvl.get
  lcb.io.alloc.bits.vl_final       := lcbWalkVl

  // Hand the beat expander the three RAW terms, not a reduced ready bit. A free
  // entry is needed only while the walk is still ALLOCATING; once it has
  // finished, that op's entries exist and its beats need no new one -- gating
  // them on free_count alone deadlocks at EMUL = lcbEntries, where one op owns
  // every entry. The third term is the op identity, and it must be compared
  // against the head the BEAT belongs to. Only the expander knows that: its
  // unit-stride path reads `us_head` while each SSI lane reads its own
  // `ssi_head(i)`, and those are different in-flight ops. Reducing here would
  // force one of them onto both paths -- which is exactly how the strided
  // (`vlse`/SSI) path kept starving after the unit-stride path was fixed.
  //
  // Observed on `axpy-vector` (LMUL=8, e64, lcbEntries = 2*maxVecMembers): two
  // groups owned all 16 entries, a third op's walk stalled, and the second
  // group's cursor froze mid-stream at element 25 of 32 -- members 6 and 7 never
  // filled, so its group_done never fired and rename deadlocked on an empty
  // vector free list, tens of thousands of cycles later and three modules away.
  ld_beat.io.lcb_free_nonzero.get := lcb.io.free_count =/= 0.U
  ld_beat.io.lcb_walk_active.get  := lcbWalkActive
  ld_beat.io.lcb_walk_rob.get     := lcbWalkUop.rob_idx

  //@req-spec-lsu.g7 (vleff's element-i>0 trim -> LCB {member, keep_bytes})
  ld_range_agen.io.ff_trim.foreach { trim =>
    val trimElem   = trim.bits
    val eew        = ldUsStagedBits.eew
    val bytePos    = trimElem << eew
    val member     = bytePos(log2Ceil(vecVLen / 8) + log2Ceil(maxVecMembers) - 1, log2Ceil(vecVLen / 8))
    val byteOff    = bytePos(log2Ceil(vecVLen / 8) - 1, 0)
    val keepBytes  = (((1.U << byteOff) - 1.U) | (0.U((vecVLen / 8).W)))((vecVLen / 8) - 1, 0)
    lcb.io.trim.valid        := trim.valid
    lcb.io.trim.bits.ldq_idx := ldUsStagedBits.ldq_idx
    lcb.io.trim.bits.vl_final := trimElem
    lcb.io.trim.bits.member   := member
    lcb.io.trim.bits.keep_bytes := keepBytes
  }
  if (ld_range_agen.io.ff_trim.isEmpty) {
    lcb.io.trim.valid := false.B
    lcb.io.trim.bits  := DontCare
  }
  // ld_range_agen.io.fault is driven below, beside the exception shadow it
  // depends on.
  ld_elem_agen.io.fault.valid := false.B
  ld_elem_agen.io.fault.bits  := 0.U
  st_elem_agen.io.fault.valid := false.B
  st_elem_agen.io.fault.bits  := 0.U

  // ---- LCB responses: the destination (prn, byte_off) comes off the response's
  // OWN uop, which the D$ carries back unchanged. src_off/nbytes/nelem are the
  // request's alignment, which the response does not carry, so each in-flight
  // beat reserves a tag and parks its alignment in a tag-keyed table. Keyed by
  // tag and not by lane because ll_resp (the miss return) always arrives on lane
  // lsuWidth-1 regardless of which lane issued the request; per-lane replay in
  // request order therefore aligns a miss against the wrong request as soon as
  // lsuWidth > 1, and tolerates no nack. ----
  // The whole request is parked, not just the alignment: a nacked beat is replayed
  // from here, so the table is both the alignment record and the replay source.
  val nLdTags     = ldRespTags
  val ldTagBusy   = RegInit(0.U(nLdTags.W))
  val ldTagReplay = RegInit(0.U(nLdTags.W))
  val ldTagTable  = Reg(Vec(nLdTags, new VecMemAccess))

  // Every lane's tag is picked from the busy REGISTER alone, never from another
  // lane's fire this cycle: the arbiter's round-robin makes lane 0's grant depend
  // on lane 1's request, so a valid gated on a same-cycle allocation is a loop.
  val ldTagAvail = PopCount((~ldTagBusy).asUInt) >= lsuWidth.U
  val ldLaneTag  = Wire(Vec(lsuWidth, UInt(ldRespTagSz.W)))
  var ldFreeMask: UInt = (~ldTagBusy).asUInt
  for (w <- 0 until lsuWidth) {
    ldLaneTag(w) := PriorityEncoder(ldFreeMask)
    ldFreeMask = ldFreeMask & (~UIntToOH(ldLaneTag(w), nLdTags)).asUInt
  }

  // Replay candidates also come from the register alone, for the same loop reason.
  val ldRpyPick  = Wire(Vec(lsuWidth, UInt(ldRespTagSz.W)))
  val ldRpyValid = Wire(Vec(lsuWidth, Bool()))
  //@req-spec-memord.e13
  // A replay whose load is HELD (order hold / forwarding wait) must not occupy the replay pick: the pick is
  // lowest-tag-first, so a held younger load's parked beats would sit ahead of an OLDER load's replayed beat
  // forever -- the older load can never finish, the store it precedes never commits, the hold never releases.
  //@req-spec-memord.e14
  // ORDERING GATE (precedes any order-fail recovery). A vector load must not reach the D$ while an OLDER vector store in
  // the STQ has not yet presented its range: that store's later search cannot see a load that already read the line, and
  // the refetch recovery cannot repair a committed vector store whose data half is still in flight (its DGEN is flushed
  // with the pipeline). Once the store has presented, tier 1 sees it and the order hold covers the overlap. Age is by the
  // load's own next_stq_idx, so only OLDER stores gate.
  val vecLdStGate = Wire(Vec(numLdqEntries, Bool()))
  for (j <- 0 until numLdqEntries) {
    vecLdStGate(j) := (0 until numStqEntries).map { i =>
      vec.stq_vec_valid(i) && !snoop.io.t1_presented(i) &&
        EntryValidFromAge(vec.stq_head, vec.ldq_next_stq_idx(j), i.U((stqAddrSz + 1).W))
    }.reduce(_ || _)
  }
  val vecHoldLdq = hold.io.hold_ldq | vecLdStGate.asUInt
  val ldTagHeld = VecInit((0 until nLdTags).map(t => vecHoldLdq(GetRealLSQIdx(ldTagTable(t).uop.ldq_idx)))).asUInt
  //@req-spec-lsu.j21
  // A beat killed at s1 (ordering match against an older unexecuted load / scalar store) backs off before replaying: both
  // lanes' D$ banks collide when a vector replay and a scalar load retry re-arrive in lockstep, and the lane-1 loser is
  // nacked by the data-bank conflict every period, so an older scalar load at the ROB head never completes.
  val ldRpyWait = RegInit(VecInit(Seq.fill(nLdTags)(0.U(3.W))))
  val ldRpyReady = VecInit(ldRpyWait.map(_ === 0.U)).asUInt
  var ldRpyMask: UInt = ldTagReplay & (~ldTagHeld).asUInt & ldRpyReady
  for (w <- 0 until lsuWidth) {
    ldRpyValid(w) := ldRpyMask.orR
    ldRpyPick(w)  := PriorityEncoder(ldRpyMask)
    ldRpyMask = ldRpyMask & (~UIntToOH(ldRpyPick(w), nLdTags)).asUInt
  }

  val ldFiredOH = Wire(Vec(lsuWidth, UInt(nLdTags.W)))
  val ldTagSet = Wire(Vec(lsuWidth, UInt(nLdTags.W)))
  val ldTagClr = Wire(Vec(lsuWidth, UInt(nLdTags.W)))
  val ldRpySet = Wire(Vec(lsuWidth, UInt(nLdTags.W)))
  val ldRpyClr = Wire(Vec(lsuWidth, UInt(nLdTags.W)))
  for (w <- 0 until lsuWidth) {
    val isLdFire = arb.io.vec_fire(w).valid && !arb.io.vec_fire(w).bits.uop.uses_stq
    // A replayed beat already owns its tag and its table row; only a fresh beat allocates.
    val isFreshFire = isLdFire && !ldRpyValid(w)
    ldTagSet(w) := Mux(isFreshFire, UIntToOH(ldLaneTag(w), nLdTags), 0.U)
    when (isFreshFire) {
      ldTagTable(ldLaneTag(w)) := arb.io.vec_fire(w).bits
    }
    ldRpyClr(w) := Mux(isLdFire && ldRpyValid(w), UIntToOH(ldRpyPick(w), nLdTags), 0.U)
    ldFiredOH(w) := Mux(isLdFire,
      UIntToOH(arb.io.vec_fire(w).bits.uop.v_mem_tag.get, nLdTags), 0.U)
    when (vec.s1_kill(w) && RegNext(ldFiredOH(w), 0.U(nLdTags.W)).orR) {
      VecTrace.traceId("VecLsu", "ld_s1_kill", RegNext(arb.io.vec_fire(w).bits.uop.rob_idx),
        Seq(("lane", w.U), ("tag", RegNext(arb.io.vec_fire(w).bits.uop.v_mem_tag.get))))
    }

    // A nack does NOT free the tag -- it marks the beat for replay and keeps the tag
    // (and its parked request) alive. Freeing here instead would drop the beat: the
    // beat expander has already advanced its cursor past it and will never re-emit it.
    val respIsLd = vec.resp(w).valid && !vec.resp(w).bits.uop.uses_stq
    val nackIsLd = vec.nack(w).valid && !vec.nack(w).bits.uop.uses_stq
    ldTagClr(w) := Mux(respIsLd, UIntToOH(vec.resp(w).bits.uop.v_mem_tag.get, nLdTags), 0.U)
    ldRpySet(w) := Mux(nackIsLd, UIntToOH(vec.nack(w).bits.uop.v_mem_tag.get, nLdTags), 0.U)

    when (respIsLd) {
      VecTrace.traceId("VecLsu", "ld_resp", vec.resp(w).bits.uop.rob_idx,
        Seq(("lane", w.U), ("tag", vec.resp(w).bits.uop.v_mem_tag.get)))
    }
    when (nackIsLd) {
      VecTrace.traceId("VecLsu", "ld_nack", vec.nack(w).bits.uop.rob_idx,
        Seq(("lane", w.U), ("tag", vec.nack(w).bits.uop.v_mem_tag.get)))
    }
    when (vec.nack(w).valid && vec.nack(w).bits.uop.uses_stq) {
      VecTrace.traceId("VecLsu", "st_nack", vec.nack(w).bits.uop.rob_idx, Seq(("lane", w.U),
        ("tag", vec.nack(w).bits.uop.v_mem_tag.get), ("is_vec", vec.nack(w).bits.uop.is_vec.get.asUInt)))
    }
    when (vec.store_ack(w).valid) {
      VecTrace.traceId("VecLsu", "st_ack", vec.store_ack(w).bits.uop.rob_idx, Seq(("lane", w.U),
        ("tag", vec.store_ack(w).bits.uop.v_mem_tag.get), ("is_vec", vec.store_ack(w).bits.uop.is_vec.get.asUInt)))
    }

    val shadow = ldTagTable(vec.resp(w).bits.uop.v_mem_tag.get)
    assert(!(respIsLd && !ldTagBusy(vec.resp(w).bits.uop.v_mem_tag.get)),
      "VecLsu: load response with an unallocated tag -- alignment would be stale")

    lcb.io.resp(w).valid        := vec.resp(w).valid
    lcb.io.resp(w).bits.data     := vec.resp(w).bits.data
    lcb.io.resp(w).bits.prn      := vec.resp(w).bits.uop.v_split_dst_prn.get
    lcb.io.resp(w).bits.ldq_idx  := vec.resp(w).bits.uop.ldq_idx
    lcb.io.resp(w).bits.dst_byte := vec.resp(w).bits.uop.v_split_dst_byte_off.get
    // src_off is the parked byte_en's FIRST SET BYTE, never the parked vaddr's low
    // bits: the load path of the beat expander word-aligns the address it requests
    // and carries the in-word offset in byte_en alone, so vaddr(2,0) is zero for
    // every non-corner beat. Reading it there placed a misaligned beat's bytes from
    // offset 0 of the response word -- wrong bytes, right length, right destination,
    // invisible to every completion check. Measured on conv1d-vector (MegaBoom,
    // vl2re32.v with x30 = 0x800032c8): the single non-8B-aligned beat of a 64-byte
    // transfer wrote element 0's bytes at dst_byte = 4.
    // PriorityEncoder(byte_en) is correct on both beat shapes -- 0 for a `corner`
    // beat, whose bytes the D$ LoadGen has already right-aligned to bit 0, and the
    // lane offset for a full-beat access, whose word comes back unshifted.
    lcb.io.resp(w).bits.src_off  := PriorityEncoder(shadow.byte_en)
    lcb.io.resp(w).bits.nbytes   := PopCount(shadow.byte_en)
    lcb.io.resp(w).bits.nelem    := PopCount(shadow.byte_en) >> shadow.eew
  }
  // A beat killed at the D$'s s1 returns NEITHER resp nor nack -- dcache.scala gates
  // s2_valid on !io.lsu.s1_kill(w), so the beat leaves no trace at s2 and none of the
  // three ports above ever names it. The scalar path raises s1_kill on its OWN
  // searcher and re-arms it through `ldq_executed := false`, but `do_ld_search(w)` is
  // also true for a VECTOR lcam presentation, and then the victim is whatever beat
  // occupied lane w's dmem_req last cycle -- a beat with no ldq_executed bit of its
  // own. Replay it here or its tag stays busy forever and the LCB entry it owed bytes
  // to never fills; the failure then surfaces four thousand cycles later, in another
  // module, as lcbStallWatchdog on an entry that is short by exactly one beat.
  // s1_kill is an s1 signal, so the victim is the beat that fired LAST cycle.
  val ldKillSet = (0 until lsuWidth).map(w =>
    Mux(vec.s1_kill(w), RegNext(ldFiredOH(w), 0.U(nLdTags.W)), 0.U(nLdTags.W))).reduce(_ | _)

  ldTagBusy   := (ldTagBusy | ldTagSet.reduce(_ | _)) & (~ldTagClr.reduce(_ | _)).asUInt
  for (t <- 0 until nLdTags) {
    when (ldKillSet(t)) { ldRpyWait(t) := 6.U }
    .elsewhen (ldRpyWait(t) =/= 0.U) { ldRpyWait(t) := ldRpyWait(t) - 1.U }
  }
  // ldKillSet is OR-ed AFTER the clears, for the same reason stKillSet is: a killed
  // beat that was itself a replay has its bit in ldRpyClr from firing, and the kill
  // must win or the beat is lost.
  ldTagReplay := ((ldTagReplay | ldRpySet.reduce(_ | _)) &
                 (~(ldRpyClr.reduce(_ | _) | ldTagClr.reduce(_ | _))).asUInt) | ldKillSet

  // A killed beat cannot also have responded: a resp arrives at s2, which the kill
  // suppressed.
  assert((ldKillSet & ldTagClr.reduce(_ | _)) === 0.U,
    "VecLsu: a load beat responded and was killed at s1 in the same cycle")

  // ---- RESPONSE-TAG LEAK WATCHDOG. Every mechanism that can drop a beat silently
  // (s1_kill above, s2_store_failed on the store side) shows up first as a tag that
  // never retires, and only much later as a short LCB entry. Assert on the tag, where
  // the fault is, not on the entry, where it is merely visible. A miss can hold a tag
  // for hundreds of cycles legitimately, so the bound is the same generous one the
  // arbiter watchdog uses; anything that trips this is a leak, not a slow miss.
  if (ldAcceptWatchdog > 0) {
    val busy_cnt = RegInit(0.U(log2Ceil(ldAcceptWatchdog + 2).W))
    when (ldTagBusy =/= RegNext(ldTagBusy, 0.U(nLdTags.W))) {
      busy_cnt := 0.U
    } .elsewhen (ldTagBusy.orR) {
      busy_cnt := busy_cnt + 1.U
    }
    assert(busy_cnt <= ldAcceptWatchdog.U,
      "VecLsu: a load response tag has been busy for ldAcceptWatchdog cycles with no " +
      "resp, no nack and no replay -- its beat was dropped by the D$ without an " +
      "outcome, so the LCB entry it owed bytes to can never fill. Check the s1_kill " +
      "and store_failed replay paths.")
  }

  //@req-spec-rob.d16
  io.vec_group_done(0) := lcb.io.group_done
  io.vec_group_done(1) := gcopy.io.group_done
  io.vec_clr_bsy(0).valid := lcb.io.group_done.valid
  io.vec_clr_bsy(0).bits  := lcb.io.group_done.bits.rob_idx
  io.vec_clr_bsy(1).valid := gcopy.io.group_done.valid
  io.vec_clr_bsy(1).bits  := gcopy.io.group_done.bits.rob_idx
  io.vec_rob_flags(0).valid := false.B
  io.vec_rob_flags(0).bits  := DontCare
  io.vec_rob_flags(1).valid := false.B
  io.vec_rob_flags(1).bits  := DontCare

  //@req-spec-lsu.a8
  vec.ld_group_done := lcb.io.group_done_ldq

  // =========================================================================
  // ---- 4 (cont). Arbiter ----
  // =========================================================================

  //@req-spec-lsu.k10
  //@req-spec-rob.d13
  //@req-spec-rob.d17
  //@req-spec-lsu.j5
  // Both drains present to arb, which reuses the scalar cache port (one
  // dmem.req lane per lsuWidth) rather than a VLEN-wide interface; the load
  // path's dispatch/eligibility/fire/writeback are otherwise the scalar
  // structures unchanged -- this file adds only the vector queues, the LCB,
  // and the element cursor already threaded through the beat expanders.
  // A load beat may not fire without a free tag to record its response alignment
  // under; firing without one would leave the response unable to find its request.
  // A replay outranks a fresh beat on its lane: it is older, its tag is already
  // spent, and the group it belongs to cannot complete until it lands.
  //@req-spec-memord.e16
  // A unit-stride load's range is presented to the LCAM by ONE beat (the duty beat). No OTHER beat of that load may reach
  // the D$ before that presentation: if the duty beat is refused by the arbiter while a sibling is granted, the sibling reads
  // the line unchecked and returns data from before an older store's drain (the order hold only covers beats fired later).
  val ldDutyDone = RegInit(VecInit(Seq.fill(numLdqEntries)(false.B)))
  for (w <- 0 until lsuWidth) {
    when (snoop.io.cand(w).fire && !snoop.io.cand(w).bits.is_store) {
      ldDutyDone(GetRealLSQIdx(snoop.io.cand(w).bits.uop.ldq_idx)) := true.B
    }
  }
  for (w <- 0 until coreWidth) {
    when (vec.ld_alloc(w).valid) { ldDutyDone(GetRealLSQIdx(vec.ld_alloc(w).bits)) := false.B }
  }
  for (w <- 0 until lsuWidth) {
    val freshBeatOk = ld_beat.io.req(w).bits.uses_lcam ||
      ldDutyDone(GetRealLSQIdx(ld_beat.io.req(w).bits.uop.ldq_idx))
    arb.io.ld_req(w).valid := Mux(ldRpyValid(w), true.B,
      ld_beat.io.req(w).valid && ldTagAvail && freshBeatOk)
    arb.io.ld_req(w).bits  := Mux(ldRpyValid(w), ldTagTable(ldRpyPick(w)),
      ld_beat.io.req(w).bits)
    when (!ldRpyValid(w)) {
      arb.io.ld_req(w).bits.uop.v_mem_tag.get := ldLaneTag(w)
    }
    ld_beat.io.req(w).ready := !ldRpyValid(w) && arb.io.ld_req(w).ready && ldTagAvail && freshBeatOk

    when (arb.io.vec_fire(w).valid && !arb.io.vec_fire(w).bits.uop.uses_stq) {
      VecTrace.traceId("VecLsu", "ld_fire", arb.io.vec_fire(w).bits.uop.rob_idx, Seq(("lane", w.U),
        ("tag", arb.io.vec_fire(w).bits.uop.v_mem_tag.get), ("rpy", ldRpyValid(w).asUInt),
        ("busy", ldTagBusy), ("rpy_mask", ldTagReplay)))
    }
    val ldBlocked = (ld_beat.io.req(w).valid || ldRpyValid(w)) && !arb.io.ld_req(w).ready
    when (ldBlocked) {
      VecTrace.traceId("VecLsu", "ld_blocked", ld_beat.io.req(w).bits.uop.rob_idx, Seq(("lane", w.U),
        ("beat_v", ld_beat.io.req(w).valid.asUInt), ("avail", ldTagAvail.asUInt),
        ("rpy", ldRpyValid(w).asUInt), ("busy", ldTagBusy), ("rpy_mask", ldTagReplay)))
    }

    //@req-spec-lsu.a12
    // D$-ACCEPTANCE WATCHDOG. A lane holding a beat the arbiter will not take is
    // normal for a few cycles -- the scalar side wins, or an MSHR is filling.
    // Permanently refused is a different thing: the beats behind it are the ones
    // a destination group is still waiting on, so the group never completes and
    // the deadlock surfaces two modules away, in rename, as an empty free list.
    //
    // This is the assertion that names the ACTUAL stall point. On `axpy-vector`
    // the lane sat here with `beat_v=1 avail=1` -- a beat ready to go and a tag
    // free to carry it -- while the arbiter refused it forever. Both of those
    // being high is what rules out the vector side and puts the fault at the
    // cache interface, so keep them in the message.
    if (ldAcceptWatchdog > 0) {
      val blocked_cnt = RegInit(0.U(log2Ceil(ldAcceptWatchdog + 2).W))
      when (ldBlocked) {
        blocked_cnt := blocked_cnt + 1.U
      } .otherwise {
        blocked_cnt := 0.U
      }
      assert(blocked_cnt <= ldAcceptWatchdog.U,
        s"VecLsu: load lane $w has been refused by the D\\$$ arbiter for ldAcceptWatchdog " +
        "cycles with a beat pending -- the destination group can never fill, so its " +
        "group_done will never fire and rename will deadlock on an empty free list. " +
        "Check the arbiter's grant policy and whether an MSHR is stuck.")
    }
  }
  // ---- Store beats get the same tag pool and replay path. A store returns no data,
  // so its tag exists only to name a nacked beat for replay, and is freed by
  // store_ack. Only a WRITE-pass beat reaches the D$ and can be nacked, so the
  // translate pass allocates nothing. ----
  val stTagBusy   = RegInit(0.U(nLdTags.W))
  val stTagReplay = RegInit(0.U(nLdTags.W))
  val stTagTable  = Reg(Vec(nLdTags, new VecMemAccess))

  val stTagAvail = PopCount((~stTagBusy).asUInt) >= lsuWidth.U
  val stLaneTag  = Wire(Vec(lsuWidth, UInt(ldRespTagSz.W)))
  var stFreeMask: UInt = (~stTagBusy).asUInt
  for (w <- 0 until lsuWidth) {
    stLaneTag(w) := PriorityEncoder(stFreeMask)
    stFreeMask = stFreeMask & (~UIntToOH(stLaneTag(w), nLdTags)).asUInt
  }
  // A WRITE-pass beat may only fire on lane 0. dcache.scala reports
  // io.lsu.store_ack ONLY for w == 0 (`&& (w == 0).B`), so a successful beat on any
  // other lane is never acknowledged and its tag leaks until the pool starves.
  val stRpyPick  = Wire(Vec(lsuWidth, UInt(ldRespTagSz.W)))
  val stRpyValid = Wire(Vec(lsuWidth, Bool()))
  var stRpyMask: UInt = stTagReplay
  for (w <- 0 until lsuWidth) {
    if (w == 0) {
      stRpyValid(w) := stRpyMask.orR
      stRpyPick(w)  := PriorityEncoder(stRpyMask)
      stRpyMask = stRpyMask & (~UIntToOH(stRpyPick(w), nLdTags)).asUInt
    } else {
      stRpyValid(w) := false.B
      stRpyPick(w)  := 0.U
    }
  }

  val stTagSet = Wire(Vec(lsuWidth, UInt(nLdTags.W)))
  val stTagClr = Wire(Vec(lsuWidth, UInt(nLdTags.W)))
  val stRpySet = Wire(Vec(lsuWidth, UInt(nLdTags.W)))
  val stRpyClr = Wire(Vec(lsuWidth, UInt(nLdTags.W)))
  val stFiredOH = Wire(Vec(lsuWidth, UInt(nLdTags.W)))
  for (w <- 0 until lsuWidth) {
    val isStFire  = arb.io.vec_fire(w).valid && arb.io.vec_fire(w).bits.uop.uses_stq &&
      arb.io.vec_fire(w).bits.uses_dcache
    val isFreshSt = isStFire && !stRpyValid(w)
    stTagSet(w) := Mux(isFreshSt, UIntToOH(stLaneTag(w), nLdTags), 0.U)
    when (isFreshSt) { stTagTable(stLaneTag(w)) := arb.io.vec_fire(w).bits }
    stRpyClr(w) := Mux(isStFire && stRpyValid(w), UIntToOH(stRpyPick(w), nLdTags), 0.U)

    stFiredOH(w) := Mux(isStFire,
      UIntToOH(Mux(stRpyValid(w), stRpyPick(w), stLaneTag(w)), nLdTags), 0.U)

    val ackIsSt  = vec.store_ack(w).valid && vec.store_ack(w).bits.uop.uses_stq
    val nackIsSt = vec.nack(w).valid && vec.nack(w).bits.uop.uses_stq
    stTagClr(w) := Mux(ackIsSt, UIntToOH(vec.store_ack(w).bits.uop.v_mem_tag.get, nLdTags), 0.U)
    stRpySet(w) := Mux(nackIsSt, UIntToOH(vec.nack(w).bits.uop.v_mem_tag.get, nLdTags), 0.U)
  }

  // A nacked store makes the D$ squash the beats in its s0 and s1 too, with neither
  // store_ack nor nack (dcache.scala's s2_store_failed feeds s1_valid and s2_valid).
  // vec_fire drives dmem_req combinationally, so those two are the beat firing this
  // cycle and the beat that fired last cycle. Without replaying them their tags stay
  // busy forever and their bytes never reach memory.
  val stFiredThisOH = stFiredOH.reduce(_ | _)
  val stFiredPrevOH = RegNext(stFiredThisOH, 0.U(nLdTags.W))
  // s1_kill kills a store beat exactly as it kills a load beat, and the store-side
  // ordering checks share the very same `when` bodies. Mirror the load path: an
  // assertion or a recovery written for one direction of a mirrored pair is half of
  // one.
  val stKillS1 = (0 until lsuWidth).map(w =>
    Mux(vec.s1_kill(w), RegNext(stFiredOH(w), 0.U(nLdTags.W)), 0.U(nLdTags.W))).reduce(_ | _)
  val stKillSet = Mux(vec.store_failed, stFiredThisOH | stFiredPrevOH, 0.U(nLdTags.W)) | stKillS1

  stTagBusy   := (stTagBusy | stTagSet.reduce(_ | _)) & (~stTagClr.reduce(_ | _)).asUInt
  // stKillSet is OR-ed AFTER the clears: a squashed beat that was itself a replay has
  // its bit in stRpyClr from firing, and the squash must win or the beat is lost.
  stTagReplay := ((stTagReplay | stRpySet.reduce(_ | _)) &
                 (~(stRpyClr.reduce(_ | _) | stTagClr.reduce(_ | _))).asUInt) | stKillSet

  // A squashed beat cannot also be acked this cycle: an ack arrives at s2, two cycles
  // after its fire, and both victims are younger than that.
  assert((stKillSet & stTagClr.reduce(_ | _)) === 0.U,
    "VecLsu: a store beat was acked and squashed in the same cycle")

  for (w <- 0 until lsuWidth) {
    // Lanes above 0 carry translate-pass beats only; the expander leaves the cursor
    // where it is when a lane does not fire, so the write pass degrades to one
    // beat per cycle instead of deadlocking.
    val stP1Here = w == stP1Lane
    val stP1Wins = if (!stP1Here) false.B
      else if (lsuWidth >= 2) st_p1_beat.io.req(0).valid
      else st_p1_beat.io.req(0).valid && !st_beat.io.req(0).valid
    val stLaneValid = Mux(stP1Wins, st_p1_beat.io.req(0).valid, st_beat.io.req(w).valid)
    val stLaneBits  = Mux(stP1Wins, st_p1_beat.io.req(0).bits, st_beat.io.req(w).bits)
    val stLaneOk = if (w == 0) true.B else !stLaneBits.uses_dcache
    arb.io.st_req(w).valid := Mux(stRpyValid(w), true.B,
      stLaneValid && stTagAvail && stLaneOk)
    arb.io.st_req(w).bits  := Mux(stRpyValid(w), stTagTable(stRpyPick(w)),
      stLaneBits)
    when (!stRpyValid(w)) {
      arb.io.st_req(w).bits.uop.v_mem_tag.get := stLaneTag(w)
    }
    st_beat.io.req(w).ready := !stP1Wins && !stRpyValid(w) && arb.io.st_req(w).ready && stTagAvail && stLaneOk
    if (stP1Here) {
      st_p1_beat.io.req(0).ready := stP1Wins && !stRpyValid(w) && arb.io.st_req(w).ready && stTagAvail && stLaneOk
    }

    when (arb.io.vec_fire(w).valid && arb.io.vec_fire(w).bits.uop.uses_stq &&
          arb.io.vec_fire(w).bits.uses_dcache) {
      VecTrace.traceId("VecLsu", "st_fire", arb.io.vec_fire(w).bits.uop.rob_idx, Seq(("lane", w.U),
        ("tag", arb.io.vec_fire(w).bits.uop.v_mem_tag.get), ("rpy", stRpyValid(w).asUInt),
        ("busy", stTagBusy), ("rpy_mask", stTagReplay)))
    }
    when (stLaneValid && !arb.io.st_req(w).ready) {
      VecTrace.traceId("VecLsu", "st_blocked", stLaneBits.uop.rob_idx, Seq(("lane", w.U),
        ("avail", stTagAvail.asUInt), ("rpy", stRpyValid(w).asUInt),
        ("busy", stTagBusy), ("rpy_mask", stTagReplay)))
    }
  }
  for (w <- 0 until lsuWidth) {
    arb.io.scalar_demand(w) := vec.scalar_demand(w).claim
    //@req-spec-lsu.h4
    // The agen deadline, kept OUT of the claim triple on purpose -- see the port's
    // comment in VecDcacheArbiter: it suppresses ELEVATION, it does not participate
    // in ordinary resource arbitration.
    arb.io.scalar_agen_incoming(w) := vec.scalar_demand(w).agen_incoming
    arb.io.scalar_lcam_s1_busy(w)  := vec.scalar_demand(w).lcam_s1_busy
    arb.io.scalar_avail(w)  := vec.scalar_avail(w)
    arb.io.dmem_req_ready(w) := vec.dmem_req_ready(w)
  }
  arb.io.lcb_free_count := lcb.io.free_count
  arb.io.hold_ldq        := vecHoldLdq

  vec.vec_claim := arb.io.vec_claim
  vec.vec_fire  := arb.io.vec_fire

  // =========================================================================
  // ---- 10. Memory ordering: snoop / forward / hold ----
  // =========================================================================

  //@req-spec-agen.e13
  // Item (a): VecRangeEntry.mask is element-granular; VecSnoopCandidate's
  // active_mask is byte-granular. Expand explicitly rather than reuse the two
  // fields verbatim -- they coincide in width at the defaults, which is why
  // skipping this conversion would be invisible until measured.
  def expandElemMaskToBytes(elemMask: UInt, eew: UInt): UInt = {
    val outW = maxVecMembers * vecVLen / 8
    val variants = (0 until 4).map { e =>
      val perElem = 1 << e
      val nElems  = math.min(elemMask.getWidth, outW / perElem)
      val bits    = (0 until nElems).flatMap(k => Seq.fill(perElem)(elemMask(k)))
      val padded  = bits ++ Seq.fill(outW - bits.length)(false.B)
      e.U -> VecInit(padded).asUInt
    }
    MuxLookup(eew, 0.U(outW.W))(variants)
  }

  //@req-spec-memord.a15
  //@req-spec-memord.a26 (the item-(a) mask-granularity conversion)
  // Candidates are built from the arbiter's OWN grants (one per lsuWidth
  // lane): every granted beat with uses_lcam set needs an LCAM presentation,
  // and lcam_range_len distinguishes the US range beat (nonzero, first beat
  // only, whose active_mask is the RETAINED range entry's element mask
  // expanded to bytes) from an SSI per-element beat (whose active_mask is
  // just that element's own byte_en, zero-extended).
  for (w <- 0 until lsuWidth) {
    val fired    = arb.io.vec_fire(w)
    val isStoreWinner = arb.io.st_req(w).fire
    val isUs     = fired.bits.lcam_range_len =/= 0.U
    val ldCandIsStaged = ldUsStagedValid &&
      fired.bits.uop.ldq_idx === ldUsStagedBits.ldq_idx
    val stCandIsStaged = stUsP1Valid &&
      fired.bits.uop.stq_idx === stUsP1Bits.stq_idx
    //@req-spec-memord.e7
    // A REPLAYED load beat (nacked / s1-killed) still carries the range duty after the staged range
    // was popped: it must present again (from its own vaddr, whole range, all bytes), or the replay
    // reaches the D$ with no ordering check at all and returns stale data past an undrained store.
    snoop.io.cand(w).valid          := fired.valid && fired.bits.uses_lcam &&
      (!isUs || Mux(isStoreWinner, stCandIsStaged, true.B))
    snoop.io.cand(w).bits.is_store       := isStoreWinner
    snoop.io.cand(w).bits.is_unit_stride := isUs
    //@req-spec-lsu.j3
    // THE PRESENTATION'S ADDRESS IS A PROPERTY OF THE RANGE, NEVER OF THE BEAT
    // CARRYING IT. A US candidate describes the whole range, and the beat's own
    // vaddr equals the range base ONLY when the duty rides element 0 -- which is
    // no longer guaranteed now that a skipped element 0 hands the duty to a later
    // beat. Left as the beat's vaddr, dwordBounds(paddr, len) would describe a
    // window shifted forward by the elements already consumed: MISSING loads to
    // the low part of the range and FALSELY MATCHING past its end. That is worse
    // than losing the presentation -- a lost one is silent absence, this is a
    // confident wrong answer.
    snoop.io.cand(w).bits.paddr          :=
      Mux(isUs, Mux(isStoreWinner, stUsP1Bits.base, Mux(ldCandIsStaged, ldUsStagedBits.base, fired.bits.vaddr)),
                fired.bits.vaddr)
    snoop.io.cand(w).bits.len            := Mux(isUs, fired.bits.lcam_range_len, 1.U << fired.bits.eew)
    snoop.io.cand(w).bits.eew            := fired.bits.eew
    snoop.io.cand(w).bits.active_mask    :=
      Mux(isUs, expandElemMaskToBytes(Mux(isStoreWinner, stUsP1Bits.mask, Mux(ldCandIsStaged, ldUsStagedBits.mask, ~0.U(ldUsStagedBits.mask.getWidth.W))), fired.bits.eew),
                fired.bits.byte_en.pad(maxVecMembers * vecVLen / 8))
    snoop.io.cand(w).bits.uop            := fired.bits.uop
    snoop.io.cand(w).bits.queue_idx      := Mux(isStoreWinner, stSsiActiveBase, ldSsiBase) + w.U
    snoop.io.cand(w).bits.ordinal        := Mux(isStoreWinner, stSsiActiveBase, ldSsiBase) + w.U
    snoop.io.cand(w).bits.q_base         := Mux(isStoreWinner, stSsiPass1Base, 0.U)
    snoop.io.cand(w).bits.members        := Mux(isStoreWinner, stUsP1Bits.members, ldUsStagedBits.members)
    snoop.io.cand(w).bits.us_data_base   := Mux(isStoreWinner, stUsP1Bits.us_data_base, 0.U)
    //@req-spec-memord.a22
    // Answered from the data queues' OWN filled bits. This was previously
    // approximated as a constant true on the argument that resv claims the
    // address and data regions together, so data is always written first. It is
    // not: with the scalar forward enabled, `ms4p5_vle64_2` trips
    // VecStoreForward's own "SSI forward read an unfilled data-queue entry"
    // assertion, because the constant defeats the snoop's `c.ready` data gate
    // and lets a store address reach the LCAM ahead of its bytes. Forwarding
    // then reads an unwritten entry, which is silent corruption everywhere the
    // assertion is compiled out.
    //
    // A US candidate describes ONE range whose data is `members` entries, and a
    // future load may want any of them, so every member must be filled; an SSI
    // candidate is one element at the same ordinal as its address entry.
    val stUsDataFilled = {
      val f    = st_US_DATA_Q.io.filled_vec
      val base = stUsP1Bits.us_data_base
      (0 until usQueueEntries).map { k =>
        !(k.U < stUsP1Bits.members) || f((base + k.U)(st_US_DATA_Q.idxW - 1, 0))
      }.reduce(_ && _)
    }
    val stSsiDataFilled =
      st_SSI_DATA_Q.io.filled_vec((stSsiActiveBase + w.U)(st_SSI_DATA_Q.idxW - 1, 0))
    snoop.io.cand(w).bits.data_filled    :=
      Mux(!isStoreWinner, true.B, Mux(isUs, stUsDataFilled, stSsiDataFilled))
  }
  //@req-spec-lsu.j3
  // Clear the duty only when the candidate for a US range ACTUALLY FIRES. OR
  // reduce over lanes per lane-discipline clause (a): the question is "did any
  // lane present", a flag, never a selection.
  val stLcamPresented = (0 until lsuWidth).map { w =>
    snoop.io.cand(w).fire && snoop.io.cand(w).bits.is_store && snoop.io.cand(w).bits.is_unit_stride
  }.reduce(_ || _)
  //@req-spec-memord.e8
  // Only a presentation by the STAGED load discharges the duty; a REPLAYED beat of an already
  // popped load presents again for ordering only.
  def ldStagedCand(w: Int): Bool =
    ldUsStagedValid && ldUsStagedBits.ldq_idx === snoop.io.cand(w).bits.uop.ldq_idx
  val ldLcamPresented = (0 until lsuWidth).map { w =>
    snoop.io.cand(w).fire && !snoop.io.cand(w).bits.is_store && snoop.io.cand(w).bits.is_unit_stride && ldStagedCand(w)
  }.reduce(_ || _)
  when (stLcamPresented) { stLcamDoneVld := true.B }
  when (ldLcamPresented) { ldLcamDoneVld := true.B }
  for (w <- 0 until lsuWidth) {
    when (snoop.io.cand(w).fire && snoop.io.cand(w).bits.is_unit_stride) {
      when (snoop.io.cand(w).bits.is_store) { stLcamDoneTag := snoop.io.cand(w).bits.uop.stq_idx }
        .elsewhen (ldStagedCand(w))         { ldLcamDoneTag := snoop.io.cand(w).bits.uop.ldq_idx }
    }
  }

  // The presentation must belong to the range currently staged. Compared against
  // LIVE staged state, not a registered tag -- a register here could itself lag
  // and was the defect this assertion was meant to catch.
  for (w <- 0 until lsuWidth) {
    assert(!(snoop.io.cand(w).fire && snoop.io.cand(w).bits.is_store &&
             snoop.io.cand(w).bits.is_unit_stride) ||
           stUsP1Bits.stq_idx === snoop.io.cand(w).bits.uop.stq_idx,
      "VecLsu: an LCAM presentation named a DIFFERENT store than the one currently staged -- the duty and the staged range have diverged")
    // (load side: a replayed beat of a popped load legitimately presents again, see the candidate)
  }

  // Pass 1 must not end still owing, unless nothing was active. An all-skip
  // range fires no beat, so it never presents -- and owes nothing, because it
  // touches no memory.
  val stUsP1DonePrev     = RegNext(stUsP1Done, false.B)
  val stUsP1DoneBitsPrev = RegNext(stUsP1Bits)
  val stUsP1AbandonPrev  = RegNext(io.rob_flush || squash.io.kill(5), false.B)
  assert(!(stUsP1DonePrev && !stUsP1AbandonPrev &&
           !(stLcamDoneVld && stLcamDoneTag === stUsP1DoneBitsPrev.stq_idx)) ||
         stUsP1DoneBitsPrev.mask === 0.U,
    "VecLsu: pass 1 completed without presenting the range to the LCAM, and it had active elements -- no younger scalar load can be ordered against this store")

  snoop.io.st_us_filled  := st_US_DATA_Q.io.filled_vec
  snoop.io.st_ssi_filled := st_SSI_DATA_Q.io.filled_vec
  snoop.io.ld_search     := vec.ld_search
  snoop.io.stq_vec_valid := vec.stq_vec_valid
  snoop.io.stq_alloc     := vec.st_alloc
  snoop.io.brupdate      := io.brupdate
  snoop.io.rob_flush     := io.rob_flush
  vec.lcam      := snoop.io.lcam
  vec.vst_match := snoop.io.vst_addr_match

  fwd.io.ld_search  := vec.ld_search
  fwd.io.snoop_cand := snoop.io.snoop_cand
  fwd.io.stq_addr_matches    := vec.stq_addr_matches
  fwd.io.stq_forward_matches := vec.stq_forward_matches
  fwd.io.brupdate := io.brupdate
  fwd.io.rob_flush := io.rob_flush
  vec.fwd_resp := fwd.io.fwd_resp
  vec.replay   := fwd.io.replay

  //@req-spec-memord.b19
  // st_drained is a LEVEL, keyed on the post-commit write-pass cursor, never
  // the translate cursor. Retirement of a vector STQ entry (which clears
  // stq_vec_valid) is itself gated on this container's own st_drain_done
  // (below), which only fires once the write pass has completed, so "not a
  // live vector store" already implies "write pass complete" here.
  val stDrained = VecInit((0 until numStqEntries).map(i => !vec.stq_vec_valid(i)))

  //@req-spec-memord.b16
  hold.io.ld_ctx := DontCare
  for (w <- 0 until lsuWidth) {
    val ls = vec.ld_search(w)
    hold.io.ld_ctx(w).valid                := ls.valid
    hold.io.ld_ctx(w).bits.ldq_idx          := ls.bits.ldq_idx
    hold.io.ld_ctx(w).bits.rob_idx          := ls.bits.uop.rob_idx
    hold.io.ld_ctx(w).bits.is_vec           := ls.bits.is_vec
    hold.io.ld_ctx(w).bits.is_unit_stride   := ls.bits.is_unit_stride
  }
  hold.io.known_overlap := fwd.io.known_overlap
  // A tier-1 summary match whose store has no tier-2 row yet (its data is not filled at the search) is still an
  // overlap the load must wait out: without it only the presenting beat is killed and the load's other beats read
  // the D$ ahead of the store. Offer it as a predicted overlap on the youngest matching older vector store.
  hold.io.pred_overlap  := vec.pred_overlap
  for (w <- 0 until lsuWidth) {
    // Only a tier-1 row with NO tier-2 candidate: a tier-2 hit is forwarded/held by VecStoreForward's own path.
    val t1m   = snoop.io.vst_addr_match(w) & ~VecInit(snoop.io.snoop_cand(w).map(_.valid)).asUInt
    val headReal = GetRealLSQIdx(vec.stq_head)
    val headWrap = vec.stq_head(stqAddrSz)
    var bestDist: UInt = 0.U((stqAddrSz + 1).W)
    var bestIdx:  UInt = 0.U((stqAddrSz + 1).W)
    var bestV:    Bool = false.B
    for (r <- 0 until numStqEntries) {
      val dist = (r.U(stqAddrSz.W) -& headReal)(stqAddrSz - 1, 0)  // modular distance from the head
      val full = Cat(headWrap ^ (r.U(stqAddrSz.W) < headReal), r.U(stqAddrSz.W))
      val take = t1m(r) && (!bestV || dist > bestDist)
      bestDist = Mux(take, dist, bestDist)
      bestIdx  = Mux(take, full, bestIdx)
      bestV    = bestV || t1m(r)
    }
    when (!vec.pred_overlap(w).valid && bestV && vec.ld_search(w).valid && vec.ld_search(w).bits.is_vec) {
      hold.io.pred_overlap(w).valid                := true.B
      hold.io.pred_overlap(w).bits.stq_idx         := bestIdx
      // Not forwardable (no tier-2 row): present as a non-US pair so the hold admits it.
      hold.io.pred_overlap(w).bits.is_unit_stride  := false.B
    }
  }
  hold.io.st_drained    := stDrained
  hold.io.ldq_valid     := vec.ldq_valid
  hold.io.ldq_alloc     := vec.ld_alloc
  hold.io.stq_head        := vec.stq_head
  hold.io.ldq_next_stq_idx := vec.ldq_next_stq_idx

  // =========================================================================
  // ---- squash: kill_uop roster (fixed order: 0 ld_msk, 1 st_msk, 2 ld_beat,
  // 3 st_beat, 4 gcopy, 5 st_p1_beat) ----
  // =========================================================================
  //@req-spec-lsu.i6
  squash.io.kill_uop(0).valid := ldStreamerBusy
  squash.io.kill_uop(0).bits  := ld_opnd.io.out.bits.uop
  squash.io.kill_uop(1).valid := stStreamerBusy
  squash.io.kill_uop(1).bits  := st_opnd.io.out.bits.uop

  // Spec-adjacent gap (see report): VecRangeEntry carries no br_mask, so the
  // drain-side beat expanders cannot be selectively branch-killed -- only a
  // whole-machine rob_flush reaches them (IsKilledByBranch degrades to that
  // when br_mask is zero). SSI drain lanes are additionally covered by the
  // underlying queue's own squash_mask, which does carry real per-entry state.
  val ldBeatKillUop = WireDefault(0.U.asTypeOf(new MicroOp))
  ldBeatKillUop.rob_idx := ldUsStagedBits.rob_idx
  squash.io.kill_uop(2).valid := ldUsStagedValid || (0 until lsuWidth).map(i => ld_beat.io.ssi_head(i).valid).reduce(_ || _)
  squash.io.kill_uop(2).bits  := ldBeatKillUop

  val stBeatKillUop = WireDefault(0.U.asTypeOf(new MicroOp))
  stBeatKillUop.rob_idx := stUsP2Bits.rob_idx
  squash.io.kill_uop(3).valid := stUsP2Valid || (0 until lsuWidth).map(i => st_beat.io.ssi_head(i).valid).reduce(_ || _)
  squash.io.kill_uop(3).bits  := stBeatKillUop

  squash.io.kill_uop(4).valid := gcopy.io.launch.valid
  squash.io.kill_uop(4).bits  := gcopy.io.launch.bits.uop

  val stP1KillUop = WireDefault(0.U.asTypeOf(new MicroOp))
  stP1KillUop.rob_idx := stUsP1Bits.rob_idx
  squash.io.kill_uop(5).valid := stUsP1Valid
  squash.io.kill_uop(5).bits  := stP1KillUop

  // =========================================================================
  // ---- 6. Completion: store group-safe / busy-clear, and the exception tap ----
  // =========================================================================

  //@req-spec-rob.e5
  //@req-spec-rob.c6
  //@req-spec-rob.c7
  //@req-spec-rob.c9
  // A store's group-safe (translate-pass complete) and, for a non-shared
  // store, its busy-clear fire together on the SAME event; a shared store's
  // busy-clear instead waits for dgen's last SSI push (decision c9).
  val stUsPass1CompleteThisCycle = stUsP1Done
  val stSsiPass1CompleteThisCycle = Wire(Vec(lsuWidth, Bool()))
  for (i <- 0 until lsuWidth) {
    val entry = st_SSI_ADDR_Q.io.rd(i).resp.data.asTypeOf(new VecElemAccess)
    stSsiPass1CompleteThisCycle(i) := !stSsiDoPass2Prev && st_beat.io.ssi_pop(i) && entry.last
  }
  val dgenLastSsiPush = dgen.io.ssi_data_enq.fire && dgen.io.ssi_data_enq.bits.data.last

  val stGroupSafeUs  = stUsPass1CompleteThisCycle
  val stGroupSafeSsi = stSsiPass1CompleteThisCycle.reduce(_ || _)
  val ssiPass1RobIdx   = PriorityMux(stSsiPass1CompleteThisCycle,
    (0 until lsuWidth).map(i => st_SSI_ADDR_Q.io.rd(i).resp.data.asTypeOf(new VecElemAccess).uop.rob_idx))
  val ssiPass1StqIdx   = PriorityMux(stSsiPass1CompleteThisCycle,
    (0 until lsuWidth).map(i => st_SSI_ADDR_Q.io.rd(i).resp.data.asTypeOf(new VecElemAccess).uop.stq_idx))
  val ssiPass1IsShared = PriorityMux(stSsiPass1CompleteThisCycle,
    (0 until lsuWidth).map(i => st_SSI_ADDR_Q.io.rd(i).resp.data.asTypeOf(new VecElemAccess).uop.is_shared.get))

  //@req-spec-rob.e1
  //@req-spec-rob.e2
  //@req-spec-rob.e3
  // A load's group-safe: the LCAM pass's cursor reached its active element
  // count (the last SSI beat granted, or the one US range query granted).
  val ldGroupSafeHits = (0 until lsuWidth).map { w =>
    val r = arb.io.ld_req(w)
    val isUsFirst = r.bits.lcam_range_len =/= 0.U
    r.fire && r.bits.uses_lcam && (isUsFirst || r.bits.last)
  }
  val ldGroupSafeAny    = ldGroupSafeHits.reduce(_ || _)
  val ldGroupSafeRobIdx = PriorityMux(ldGroupSafeHits, (0 until lsuWidth).map(w => arb.io.ld_req(w).bits.uop.rob_idx))
  val ldGroupSafeLdqIdx = PriorityMux(ldGroupSafeHits, (0 until lsuWidth).map(w => arb.io.ld_req(w).bits.uop.ldq_idx))

  // Known limitation (see report): vec_clr_unsafe/group_safe are single-event
  // ports; a same-cycle collision between a load's and a store's group-safe
  // is resolved with load priority, and the losing event is dropped rather
  // than queued.
  io.vec_clr_unsafe.valid := ldGroupSafeAny || stGroupSafeUs || stGroupSafeSsi
  io.vec_clr_unsafe.bits  := Mux(ldGroupSafeAny, ldGroupSafeRobIdx, Mux(stGroupSafeUs, stUsP1Bits.rob_idx, ssiPass1RobIdx))

  // SIZE THE DROPPED EVENT. The port above is single and the priority is fixed, so
  // a store whose group-safe collides with a load's is simply LOST -- there is no
  // queue behind it. A lost store group-safe is not a correctness bug, because the
  // store's `rob_unsafe` still clears through `lsu_clr_bsy`, but that path is the
  // STQ round-robin walker in `lsu.scala` (`clr_idx` advances one index per lane per
  // cycle, then two more cycles of `clr_valid` -> `clr_valid_1` delay), so the clear
  // lands up to ~10 cycles later than the group-safe would have. PNR cannot pass the
  // store until then, and every CII op behind it waits -- which is exactly the
  // structure that shows up as the ~9 operand-ready CII ops stuck behind the
  // past-PNR term. Count the collisions before building a second port for them.
  val stGroupSafeAny  = stGroupSafeUs || stGroupSafeSsi
  val clrUnsafeDrop   = ldGroupSafeAny && stGroupSafeAny
  when (clrUnsafeDrop) {
    VecTrace.traceId("VecLsu", "clr_unsafe_drop",
      Mux(stGroupSafeUs, stUsP1Bits.rob_idx, ssiPass1RobIdx),
      Seq(("ld_rob", ldGroupSafeRobIdx), ("is_us", stGroupSafeUs.asUInt)))
  }
  when (ldGroupSafeAny || stGroupSafeAny) {
    VecTrace.traceId("VecLsu", "group_safe", io.vec_clr_unsafe.bits,
      Seq(("is_load", ldGroupSafeAny.asUInt), ("st_also", stGroupSafeAny.asUInt)))
  }

  //@req-spec-lsu.a9
  vec.group_safe.valid        := io.vec_clr_unsafe.valid
  vec.group_safe.bits.is_load := ldGroupSafeAny
  vec.group_safe.bits.idx     := Mux(ldGroupSafeAny, ldGroupSafeLdqIdx, Mux(stGroupSafeUs, stUsP1Bits.stq_idx, ssiPass1StqIdx))

  // Assumption (see report): a unit-stride store is never is_shared -- segment
  // count only pairs with indexed/strided addressing in this design, and
  // VecRangeEntry has no is_shared bit to check even if that assumption fails.
  val dgenReqIsShared = st_opnd.io.out.bits.uop.is_shared.get
  val stPassDoneUs  = stGroupSafeUs
  val stPassDoneSsi = stGroupSafeSsi && !ssiPass1IsShared
  val stPassDoneShared = dgenLastSsiPush && dgenReqIsShared
  vec.st_pass_done.valid := stPassDoneUs || stPassDoneSsi || stPassDoneShared
  //@req-spec-lsu.j20
  vec.st_data_done := dgen.io.done
  vec.st_pass_done.bits := Mux(stPassDoneShared, dgen.io.ssi_data_enq.bits.data.stq_idx,
    Mux(stPassDoneUs, stUsP1Bits.stq_idx, ssiPass1StqIdx))

  //@req-spec-lsu.j11
  val stUsPass2Done = stUsP2Valid && st_beat.io.us_pop
  val stSsiPass2Done = Wire(Vec(lsuWidth, Bool()))
  for (i <- 0 until lsuWidth) {
    val entry = st_SSI_ADDR_Q.io.rd(i).resp.data.asTypeOf(new VecElemAccess)
    stSsiPass2Done(i) := stSsiDoPass2Prev && st_beat.io.ssi_pop(i) && entry.last
  }
  //@req-spec-lsu.j22
  // The write pass is DONE when its last beat is FIRED, but the store is not drained until every one of its beats has been
  // acknowledged: a nacked or killed beat is replayed from its tag, and until then the line still holds the OLD data. Freeing
  // the STQ row (and releasing an order hold on it) at the last fire let a younger load read the stale line. Remember the
  // row and complete it only once no store tag of that row is busy.
  val stDrainPend = RegInit(VecInit(Seq.fill(numStqEntries)(false.B)))
  val stPassPopValid = stUsPass2Done || stSsiPass2Done.reduce(_ || _)
  val stPassPopIdx   = Mux(stUsPass2Done, stUsP2Bits.stq_idx,
    PriorityMux(stSsiPass2Done, (0 until lsuWidth).map(i => st_SSI_ADDR_Q.io.rd(i).resp.data.asTypeOf(new VecElemAccess).uop.stq_idx)))
  val stRowBusy = VecInit((0 until numStqEntries).map { r =>
    (0 until nLdTags).map(t => stTagBusy(t) && GetRealLSQIdx(stTagTable(t).uop.stq_idx) === r.U).reduce(_ || _)
  })
  val stRowReady = VecInit((0 until numStqEntries).map(r => stDrainPend(r) && !stRowBusy(r)))
  val stRowDoneIdx = PriorityEncoder(stRowReady)
  vec.st_drain_done.valid := stRowReady.asUInt.orR
  vec.st_drain_done.bits  := stRowDoneIdx
  when (stRowReady.asUInt.orR) { stDrainPend(stRowDoneIdx) := false.B }
  when (stPassPopValid) { stDrainPend(GetRealLSQIdx(stPassPopIdx)) := true.B }

  // ---- exception, from the translate responses ----
  class XcptShadow extends BoomBundle {
    val valid = Bool()
    val uop   = new MicroOp
    val vaddr = UInt(coreMaxAddrBits.W)
  }
  val xcptShadow = RegInit(VecInit(Seq.fill(lsuWidth)(0.U.asTypeOf(new XcptShadow))))
  for (w <- 0 until lsuWidth) {
    xcptShadow(w).valid := arb.io.vec_fire(w).valid && arb.io.vec_fire(w).bits.uses_tlb
    xcptShadow(w).uop   := arb.io.vec_fire(w).bits.uop
    xcptShadow(w).vaddr := arb.io.vec_fire(w).bits.vaddr
  }
  val xcptHit = (0 until lsuWidth).map(w => xcptShadow(w).valid && vec.xlate_resp(w).valid && vec.xlate_resp(w).bits.xcpt_valid)

  // The fault report is formed HERE, from the exception shadow above, restricted
  // to the load side and the unit-stride path and qualified against the walking
  // rob_idx so a fault for a squashed op cannot classify against a live one.
  val ldRangeFaultCand = (0 until lsuWidth).map { w =>
    xcptHit(w) && xcptShadow(w).uop.uses_ldq && xcptShadow(w).uop.v_is_unit_stride.get
  }
  val ldRangeFaultMatch = (0 until lsuWidth).map { w =>
    ldRangeFaultCand(w) && ldUsStagedValid && (xcptShadow(w).uop.rob_idx === ldUsStagedBits.rob_idx)
  }
  val ldRangeFaultDrop  = (0 until lsuWidth).map { w => ldRangeFaultCand(w) && !ldRangeFaultMatch(w) }
  val ldRangeFaultAny   = ldRangeFaultMatch.reduce(_ || _)
  val ldRangeFaultVaddr = PriorityMux(ldRangeFaultMatch, xcptShadow.map(_.vaddr))
  // Both addresses are virtual on the load side (ld_US_ADDR_Q has no translate
  // pass), so the subtraction stays exact across a page boundary.
  val ldRangeFaultElemIdx = ((ldRangeFaultVaddr - ldUsStagedBits.base) >> ldUsStagedBits.eew)(vecVLSz - 1, 0)

  ld_range_agen.io.fault.foreach { f =>
    f.valid         := ldRangeFaultAny
    f.bits.elem_idx  := ldRangeFaultElemIdx
    f.bits.is_ff     := ldUsStagedBits.is_ff
    f.bits.rob_idx   := ldUsStagedBits.rob_idx
    f.bits.ldq_idx   := ldUsStagedBits.ldq_idx
  }

  // stop is a level while the fault hit above is a one-cycle pulse. One entry
  // is sufficient: io.stop gates usGate alone, which serves the single retained
  // unit-stride head.
  class LdRangeFaulted extends BoomBundle {
    val valid   = Bool()
    val rob_idx = UInt(robAddrSz.W)
  }
  val ldRangeFaulted = RegInit(0.U.asTypeOf(new LdRangeFaulted))
  // Retire outranks set: a trim raises ff_trim in the SAME cycle as the fault, so
  // an elsewhen'd clear would leave the latch holding a retired op's rob_idx.
  when (ldUsRetire || squash.io.kill(2)) {
    ldRangeFaulted.valid := false.B
  } .elsewhen (ldRangeFaultAny) {
    ldRangeFaulted.valid   := true.B
    ldRangeFaulted.rob_idx := ldUsStagedBits.rob_idx
  }
  // Combinational on the hit as well as on the latch: the latch asserts a cycle
  // later, and that cycle is one more beat past the fault.
  ldBeatStop := ldRangeFaultAny ||
    (ldRangeFaulted.valid && (ldRangeFaulted.rob_idx === ldUsStagedBits.rob_idx))
  ldUsTrimRetire := ld_range_agen.io.ff_trim.get.valid

  when (ldRangeFaultAny) {
    VecTrace.traceId("VecLsu", "vleff_fault_report", ldUsStagedBits.rob_idx,
      Seq(("ldq_idx", ldUsStagedBits.ldq_idx), ("elem_idx", ldRangeFaultElemIdx),
          ("is_ff", ldUsStagedBits.is_ff.asUInt), ("vaddr", ldRangeFaultVaddr),
          ("base", ldUsStagedBits.base), ("eew", ldUsStagedBits.eew)))
  }
  for (w <- 0 until lsuWidth) {
    when (ldRangeFaultDrop(w)) {
      VecTrace.traceId("VecLsu", "vleff_fault_dropped", xcptShadow(w).uop.rob_idx)
    }
  }
  when (ld_range_agen.io.fault_trap.get) {
    VecTrace.traceId("VecLsu", "vleff_fault_trap", ldUsStagedBits.rob_idx)
  }
  when (ld_range_agen.io.ff_trim.get.valid) {
    VecTrace.traceId("VecLsu", "vleff_trim", ldUsStagedBits.rob_idx,
      Seq(("elem_idx", ld_range_agen.io.ff_trim.get.bits)))
  }

  // ldUsStagedBits is raw read data and is meaningful ONLY under ldUsStagedValid;
  // unqualified, this fires on an empty queue where the fields are undefined.
  assert(!(ldUsStagedValid && ldUsStagedBits.is_ff) || ldUsStagedBits.is_unit_stride,
    "VecLsu: is_ff asserted on a retained range entry without is_unit_stride")
  assert(!(ld_range_agen.io.fault_trap.get && ld_range_agen.io.ff_trim.get.valid),
    "VecLsu: ld_range_agen fault_trap and ff_trim valid in the same cycle")
  assert(!ldRangeFaultAny || (ldRangeFaultElemIdx < (ldUsStagedBits.len >> ldUsStagedBits.eew)),
    "VecLsu: vleff elem_idx not below the retained range entry's element count")
  assert(!ld_range_agen.io.ff_trim.get.valid || ldBeatStop,
    "VecLsu: ff_trim valid without ld_beat.io.stop in the same cycle")

  // vec_xcpt.valid is QUALIFIED by fault_trap on the unit-stride load path, not
  // merely accompanied by it -- an element-i>0 vleff fault must trim, not trap.
  // Every other path keeps the generic derivation off xlate_resp unchanged.
  val xcptHitQualified = (0 until lsuWidth).map { w =>
    xcptHit(w) && (!ldRangeFaultMatch(w) || ld_range_agen.io.fault_trap.get)
  }
  val xcptAny = xcptHitQualified.reduce(_ || _)
  val xcptWinUop    = PriorityMux(xcptHitQualified, xcptShadow.map(_.uop))
  val xcptWinVaddr  = PriorityMux(xcptHitQualified, xcptShadow.map(_.vaddr))
  val xcptWinCause  = PriorityMux(xcptHitQualified, vec.xlate_resp.map(_.bits.xcpt_cause))
  io.vec_xcpt.valid         := xcptAny
  io.vec_xcpt.bits.uop      := xcptWinUop
  io.vec_xcpt.bits.cause    := xcptWinCause
  io.vec_xcpt.bits.badvaddr := xcptWinVaddr

  // =========================================================================
  // ---- 11. vec_lsu_empty ----
  // =========================================================================

  val vecLsuEmpty = queueSeq.map(_.io.empty).reduce(_ && _) && lcb.io.empty
  io.lsu_fencei_rdy_vec := vecLsuEmpty

  //@formal-anchor VecLsuChecks
  layer.block(BoomSvaLayer) {
    VecLsuChecks(
      stUsWritePass     = stUsP2Valid,
      stSsiPass2Prev    = stSsiDoPass2Prev,
      stUsP1Done        = stUsP1Done,
      stUsSquashNow     = io.rob_flush || squash.io.q_squash(stUsQIdx).valid,
      stUsAhead         = stUsAhead,
      stUsP2Ptr         = stUsP2Ptr,
      stUsUpdateIdx     = st_US_ADDR_Q.io.update.get(0).bits.idx,
      stUsUpdateValid   = st_US_ADDR_Q.io.update.get(0).valid,
      stBeatReqValid    = st_beat.io.req(0).valid,
      stBeatUsHead      = st_beat.io.us_head.valid,
      stBeatSsiHead     = st_beat.io.ssi_head(0).valid,
      stBeatWritePass   = st_beat.io.is_write_pass.get,
      stUsDataValid     = st_beat.io.st_us_data.get.valid,
      stUsDataPop       = st_beat.io.st_us_data_pop.get,
      stSsiDataValid    = st_beat.io.st_ssi_data.get(0).valid,
      dgenReqValid      = dgen.io.req.valid,
      dgenReqRobIdx     = dgen.io.req.bits.uop.rob_idx,
      issStRobIdx       = io.iss_st.bits.rob_idx,
      issStAgen         = issStAgen,
      stRowTargetValid  = stRows(GetRealLSQIdx(io.iss_st.bits.stq_idx)).valid,
      gcopyLaunchValid  = gcopy.io.launch.valid,
      ldLcbTrigger      = ldLcbTrigger
    )
  }
}
