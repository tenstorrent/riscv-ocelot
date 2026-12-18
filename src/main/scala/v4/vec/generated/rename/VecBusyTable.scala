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

package boom.v4.vec.generated.rename

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config.Parameters

import boom.v4.common.{BoomBundle, BoomModule, MicroOp}
import boom.v4.vec.generated.{VecGroupDone, VecTrace}

// GENERATED from src/main/nlhdl/vec/rename/VecBusyTable.nlhdl.scala. Do not
// hand-edit; regenerate via the nlhdl gen-rtl flow instead.
class VecBusyResp(val vectorInstance: Boolean)(implicit p: Parameters) extends BoomBundle
{
  //@req-spec-rename.g21
  val pvs1_busy  = if (vectorInstance) Some(Bool()) else None
  //@req-spec-rename.g21
  val pvs2_busy  = if (vectorInstance) Some(Bool()) else None
  //@req-spec-rename.g21
  val pvs3_busy  = if (vectorInstance) Some(Bool()) else None
  //@req-spec-rename.g21
  val pvm_busy   = if (vectorInstance) Some(Bool()) else None
  //@req-spec-rename.g21
  val pvtmp_busy = if (vectorInstance) Some(Bool()) else None
  //@req-spec-rename.h12
  //@req-spec-rename.h13
  //@req-spec-rename.h14
  //@req-spec-rename.g12
  //@req-spec-rename.g26
  val pvl_busy   = if (!vectorInstance) Some(Bool()) else None
}

class VecMemberBusyResp(val maxGroupSize: Int)(implicit p: Parameters) extends BoomBundle
{
  //@req-spec-rename.g11
  val pvs1_busy  = Vec(maxGroupSize, Bool())
  //@req-spec-rename.g11
  val pvs2_busy  = Vec(maxGroupSize, Bool())
  //@req-spec-rename.g11
  val pvs3_busy  = Vec(maxGroupSize, Bool())
  //@req-spec-rename.g11
  val pvtmp_busy = Vec(maxGroupSize, Bool())
  //@req-spec-vrf.d6
  val pvold_busy = Vec(maxGroupSize, Bool())
  //@req-spec-rename.g11
  val pvm_busy   = Bool()
}

class VecBusyTableIO(
  val plWidth:         Int,
  val numPregs:        Int,
  val maxGroupSize:    Int,
  val numWbPorts:      Int,
  val wakeupKind:      String,
  val exportMemberRdy: Boolean)
  (implicit p: Parameters) extends BoomBundle
{
  private val pregSz          = log2Ceil(numPregs)
  private val vectorInstance  = wakeupKind == "group_done"

  //@req-spec-rename.g22
  val ren_uops = Input(Vec(plWidth, new MicroOp))

  //@req-spec-rename.g23
  val rebusy_reqs = Input(Vec(plWidth, Bool()))

  //@req-spec-rename.h15
  // BORN READY IS A WRITE, NOT AN OMISSION. A VL destination whose value is known
  // at DISPATCH -- the front-end-only `vsetivli` with `rd == x0`, which issues
  // nowhere -- must be marked NOT BUSY here. Merely declining to set it (the
  // `rebusy_reqs` gate in VecRenameSpace) leaves whatever the PREVIOUS tenant of
  // that PRN left behind, and a squashed producer leaves its bit SET: nothing
  // clears a busy bit on a branch kill, only a wakeup does, and a killed vset
  // never writes back. The free list returns that PRN through the branch snapshot
  // with the bit still standing. For an ordinary tenant that is harmless -- the
  // next allocation sets the bit anyway and its own wakeup clears it -- but a
  // born-ready tenant neither sets nor wakes, so it INHERITS the stale bit, and
  // every consumer of that VL waits on a wakeup that can never be broadcast.
  // Measured on `spmv_small` (MegaBoom): `vsetivli zero,1` took VL PRN 1 at
  // rob 80, `vmv.v.i v27,0` at rob 81 read `pvl_busy=1` in the same dispatch
  // group, and the machine idled until the free list starved 115k cycles later.
  val unbusy_reqs = Input(Vec(plWidth, Bool()))

  //@req-spec-hxi2.c14
  val vs2_single = if (usingHxi2 && vectorInstance) Some(Input(Vec(plWidth, Bool()))) else None

  //@req-spec-rename.g21
  val busy_resps = Output(Vec(plWidth, new VecBusyResp(vectorInstance)))

  //@req-spec-rename.g11
  val member_busy_resps =
    if (exportMemberRdy) Some(Output(Vec(plWidth, new VecMemberBusyResp(maxGroupSize)))) else None

  //@req-spec-rename.g24
  //@req-spec-rename.g25
  val wakeups = Input(Vec(numWbPorts, Valid(
    (if (vectorInstance) new VecGroupDone else UInt(pregSz.W)): Data
  )))

  // THE LIVE TABLE, this cycle's clears applied -- the same `busy_table_clr` view
  // the rename read ports use. Broadcast to the issue slots so a source operand's
  // readiness can be RE-DERIVED at any time instead of depending on catching a
  // one-cycle `group_done` pulse. A pulse missed while the consumer was mid
  // collapse-shift (or otherwise not comparing that cycle) is otherwise
  // unrecoverable: the producer never pulses again, and the consumer waits forever.
  val live_busytable = Output(Bits(numPregs.W))

  val debug = new Bundle { val busytable = Output(Bits(numPregs.W)) }
}

class VecBusyTable(
  val plWidth:         Int,
  val numPregs:        Int,
  val maxGroupSize:    Int,
  val numWbPorts:      Int,
  val wakeupKind:      String,
  val exportMemberRdy: Boolean = false)
  (implicit p: Parameters) extends BoomModule
{
  require(usingRVV, "VecBusyTable: elaborated only under usingRVV (never rocket's usingVector)")
  require(wakeupKind == "group_done" || wakeupKind == "ready_bit",
    s"""VecBusyTable: wakeupKind ("$wakeupKind") must be "group_done" or "ready_bit"""")
  require(!exportMemberRdy || maxGroupSize > 1,
    "VecBusyTable: exportMemberRdy requires maxGroupSize > 1 -- a one-member group's " +
    "per-member vector carries nothing the aggregate does not")

  val vectorInstance = wakeupKind == "group_done"
  val pregSz         = log2Ceil(numPregs)

  if (vectorInstance) {
    require(numPregs >= 32 + maxGroupSize,
      s"VecBusyTable: numPregs ($numPregs) must be >= 32 + maxGroupSize ($maxGroupSize) " +
      "on the vector instance, or no full group can ever be renamed")
  }

  val io = IO(new VecBusyTableIO(plWidth, numPregs, maxGroupSize, numWbPorts, wakeupKind, exportMemberRdy))

  // ===========================================================================
  // ---- Wakeup-port extraction (shared by clear-mask and the assertion) ----
  // ===========================================================================

  private def wakeupMemberPrns(w: Int): Seq[UInt] =
    if (vectorInstance) io.wakeups(w).bits.asInstanceOf[VecGroupDone].pvdest
    else Seq(io.wakeups(w).bits.asInstanceOf[UInt])

  private def wakeupMemberCount(w: Int): UInt =
    if (vectorInstance) io.wakeups(w).bits.asInstanceOf[VecGroupDone].members
    else 1.U

  // =========================================================================
  // ---- 1. State ----
  // =========================================================================

  //@req-spec-rename.g1
  //@req-spec-rename.g6
  //@req-spec-rename.g7
  val busy_table = RegInit(0.U(numPregs.W))

  // =========================================================================
  // ---- 2. Set-busy on allocation ----
  // =========================================================================

  //@req-spec-rename.g8
  //@req-spec-rename.g9
  //@req-spec-rename.g10
  //@req-spec-core.h3
  //@req-spec-rename.e7
  //@req-spec-rename.e12
  //@req-spec-vrf.d6
  private def setMaskFor(i: Int): UInt = {
    val uop  = io.ren_uops(i)
    val emul = uop.v_emul.get
    val destMask = (0 until maxGroupSize).map { j =>
      UIntToOH(uop.pvdest.get(j), numPregs) & Fill(numPregs, io.rebusy_reqs(i) && (j.U < emul))
    }.reduce(_ | _)
    val tmpMask = (0 until maxGroupSize).map { j =>
      UIntToOH(uop.pvtmp.get(j), numPregs) &
        Fill(numPregs, io.rebusy_reqs(i) && uop.is_shared.get && (j.U < emul))
    }.reduce(_ | _)
    destMask | tmpMask
  }
  val setMasks  = (0 until plWidth).map(setMaskFor)
  val setMaskOR = setMasks.reduce(_ | _)

  //@req-spec-rename.g11
  // INTRA-GROUP RAW: a lane's source may be renamed by an OLDER LANE IN THIS SAME
  // rename group, whose busy set has not reached `busy_table` yet. The map table
  // already bypasses the older lane's `pvdest` into this lane's `pvs*`, so the PRN
  // is correct -- but reading the table alone answers "not busy" for a register
  // nothing has written, and the consumer issues against a STALE register with no
  // assertion anywhere. BOOM's scalar RenameBusyTable carries exactly this bypass
  // (`prs1_was_bypassed`); the vector table was missing it.
  // Measured on conv1d-vector (MegaBoom): `vl2re32.v v14` (rob 20) and its consumer
  // `vmacc.vv v10,v14,v12` (rob 22) renamed in the same group -- the vmacc's read
  // reported `pvs1_busy=0` in the very cycle rob 20's set was forming, issued ~350
  // cycles before the load's `group_done`, and multiplied a stale v14. Its OTHER
  // source (v12, renamed in an EARLIER group) was correctly seen busy, which is why
  // exactly one operand came back stale.
  // Physical-PRN compare, not an architectural one: `setMasks(j)` is already the
  // exact set of PRNs lane j is marking busy, group members and `pvtmp` included.
  // OLDER LANES ONLY -- a lane must not see its own set, or every op would read its
  // own freshly-allocated destination as a busy source.
  val setMaskOlder = (0 until plWidth).map { i =>
    if (i == 0) 0.U(numPregs.W) else (0 until i).map(setMasks).reduce(_ | _)
  }

  // =========================================================================
  // ---- 3. Clear-busy on group-done ----
  // =========================================================================

  //@req-spec-rename.g15
  //@req-spec-rename.g18
  //@req-spec-rename.g16
  //@req-spec-rename.g17
  private def clearMaskFor(w: Int): UInt = {
    val prns  = wakeupMemberPrns(w)
    val cnt   = wakeupMemberCount(w)
    val valid = io.wakeups(w).valid
    prns.zipWithIndex.map { case (prn, j) =>
      UIntToOH(prn, numPregs) & Fill(numPregs, valid && (j.U < cnt))
    }.reduce(_ | _)
  }
  val wakeupClearMaskOR = (0 until numWbPorts).map(clearMaskFor).reduce(_ | _)

  //@req-spec-rename.h15
  // Member 0 only, and no `v_emul` fan-out: a VL destination is a single PRN, and
  // VecRenameSpace already forces `v_emul` to 1 on the bundle it hands this table.
  // Folded into the CLEAR term rather than added as a third case, so the read
  // bypass below sees it for free and the existing set-beats-clear precedence
  // still holds -- a PRN cannot be born ready in one lane and allocated busy in
  // another in the same cycle, since it is one allocation.
  val unbusyMaskOR = (0 until plWidth).map { i =>
    UIntToOH(io.ren_uops(i).pvdest.get(0), numPregs) & Fill(numPregs, io.unbusy_reqs(i))
  }.reduce(_ | _)

  val clearMaskOR = wakeupClearMaskOR | unbusyMaskOR

  // =========================================================================
  // ---- 4. Next state, and set beats clear ----
  // =========================================================================

  val busy_table_clr  = busy_table & ~clearMaskOR
  val busy_table_next = busy_table_clr | setMaskOR
  busy_table := busy_table_next

  io.debug.busytable := busy_table
  // THE REGISTERED TABLE, NOT `busy_table_clr`, AND THE DIFFERENCE IS CORRECTNESS.
  // `busy_table_clr` is combinational on THIS cycle's clears, so a slot reading it
  // can grant in the same cycle the producer's `group_done` fires -- one cycle
  // EARLIER than the `member_hit` path, whose `member_rdy` is a register. That
  // advance is not free: measured on axpy_bare, `vfmacc.vf v24,f10,v25` then read
  // its sources before the write landed and wrote four garbage lanes (DUT
  // d2c85aa5.. against an architectural 40141460aa64c2f9).
  // `busy_table` is `busy_table_clr` one cycle later, so the level is exactly as
  // late as the pulse it backs up -- never earlier, never lost.
  io.live_busytable  := busy_table

  // =========================================================================
  // ---- 5 / 5b. Source reads, per-operand aggregation, and the per-member
  //              export (D6 / seam review A2) ----
  // =========================================================================

  //@req-spec-rename.h12
  //@req-spec-rename.h13
  //@req-spec-rename.h14
  //@req-spec-rename.g12
  //@req-spec-rename.g26
  for (i <- 0 until plWidth) {
    val uop  = io.ren_uops(i)
    val resp = io.busy_resps(i)

    // This lane's view of the table: this cycle's clears applied, this cycle's
    // OLDER-LANE sets folded in. Same set-beats-clear precedence as
    // `busy_table_next`, so a PRN both woken and re-allocated in one cycle reads
    // BUSY -- it belongs to the new tenant.
    val busyView = busy_table_clr | setMaskOlder(i)

    if (vectorInstance) {
      val emul = uop.v_emul.get

      //@req-spec-rename.g11
      def memberBits(vec: Seq[UInt]): Seq[Bool] =
        (0 until maxGroupSize).map(j => busyView(vec(j)) && (j.U < emul))

      val pvs1Bits  = memberBits(uop.pvs1.get)
      //@req-spec-hxi2.c14
      val pvs2Bits  = if (usingHxi2) {
        memberBits(uop.pvs2.get).zipWithIndex.map { case (bit, j) => if (j == 0) bit else bit && !io.vs2_single.get(i) }
      } else memberBits(uop.pvs2.get)
      val pvs3Bits  = memberBits(uop.pvs3.get)
      //@req-spec-core.h3
      //@req-spec-rename.e7
      //@req-spec-rename.e12
      //@req-spec-vrf.d6
      val pvtmpBits = memberBits(uop.pvtmp.get)
      val pvmBit    = busyView(uop.pvm.get)

      //@req-spec-rename.g11
      resp.pvs1_busy.get  := pvs1Bits.reduce(_ || _)
      resp.pvs2_busy.get  := pvs2Bits.reduce(_ || _)
      resp.pvs3_busy.get  := pvs3Bits.reduce(_ || _)
      resp.pvtmp_busy.get := pvtmpBits.reduce(_ || _)
      resp.pvm_busy.get   := pvmBit

      if (exportMemberRdy) {
        //@req-spec-vrf.d6
        val pvoldBits = memberBits(uop.stale_pvdest.get)
        val mresp = io.member_busy_resps.get(i)
        for (j <- 0 until maxGroupSize) {
          //@req-spec-rename.g11
          mresp.pvs1_busy(j)  := pvs1Bits(j)
          mresp.pvs2_busy(j)  := pvs2Bits(j)
          mresp.pvs3_busy(j)  := pvs3Bits(j)
          mresp.pvtmp_busy(j) := pvtmpBits(j)
          //@req-spec-vrf.d6
          mresp.pvold_busy(j) := pvoldBits(j)
        }
        //@req-spec-rename.g11
        mresp.pvm_busy := pvmBit
      }

      //@req-spec-rename.g11
      VecTrace.trace("VecBusyTable", "read", uop, Seq(
        ("pvs1_busy",  resp.pvs1_busy.get),
        ("pvs2_busy",  resp.pvs2_busy.get),
        ("pvs3_busy",  resp.pvs3_busy.get),
        ("pvtmp_busy", resp.pvtmp_busy.get),
        ("pvm_busy",   resp.pvm_busy.get)))
    } else {
      //@req-spec-rename.h12
      //@req-spec-rename.h13
      //@req-spec-rename.h14
      //@req-spec-rename.g12
      //@req-spec-rename.g26
      resp.pvl_busy.get := busyView(uop.pvl_src.get)

      VecTrace.trace("VecBusyTable", "read", uop, Seq(("pvl_busy", resp.pvl_busy.get)))
    }
  }

  for (i <- 0 until plWidth) {
    when (io.rebusy_reqs(i)) {
      VecTrace.tracePrn("VecBusyTable", "set", io.ren_uops(i))
    }
  }

  for (w <- 0 until numWbPorts) {
    when (io.wakeups(w).valid) {
      if (vectorInstance) {
        val gd = io.wakeups(w).bits.asInstanceOf[VecGroupDone]
        VecTrace.traceId("VecBusyTable", "clr", gd.rob_idx,
          Seq(("pvdest", gd.pvdest.head), ("nmem", gd.members)))
      } else {
        VecTrace.traceStruct("VecBusyTable", "clr",
          Seq(("prn", io.wakeups(w).bits.asInstanceOf[UInt])))
      }
    }
  }

  // =========================================================================
  // ---- 9. Assertions ----
  // =========================================================================

  if (vectorInstance) {
    for (w <- 0 until numWbPorts) {
      val prns = wakeupMemberPrns(w)
      val cnt  = wakeupMemberCount(w)
      for (j <- 0 until maxGroupSize) {
        when (io.wakeups(w).valid && j.U < cnt) {
          assert(busy_table(prns(j)),
            "VecBusyTable: group-done cleared an already-clear bit (double completion)")
        }
      }
    }
  }

  for (i <- 0 until plWidth) {
    assert(!(io.rebusy_reqs(i) && io.ren_uops(i).v_emul.get === 0.U),
      "VecBusyTable: rebusy_reqs asserted with v_emul == 0")
    //@req-spec-rename.h15
    // The two are the SAME allocation seen two ways -- busy or born ready -- so a
    // lane that asserts both is a driver bug, and the clear would silently win.
    assert(!(io.rebusy_reqs(i) && io.unbusy_reqs(i)),
      "VecBusyTable: a lane asserted rebusy_reqs and unbusy_reqs together")
    if (vectorInstance) {
      assert(!io.unbusy_reqs(i),
        "VecBusyTable: unbusy_reqs asserted on the vector instance -- born-ready is a VL-only path")
    }
  }
}
