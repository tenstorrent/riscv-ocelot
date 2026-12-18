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

import boom.v4.common.{BoomBundle, BoomModule}
import boom.v4.exu.BrUpdateInfo
import boom.v4.vec.generated.VecTrace

// GENERATED from src/main/nlhdl/vec/rename/VecMapTable.nlhdl.scala. Do not
// hand-edit; regenerate via the nlhdl gen-rtl flow instead.
//
// SPEC DEFECT (reported, not resolved): VecMapReq/VecMapResp/VecRemapReq
// declared locally, not in VecBundles per spec.

class VecMapReq(val emulSz: Int, val reuse: Boolean = false)(implicit p: Parameters) extends BoomBundle
{
  val lvd   = UInt(lregSz.W)
  val lvs1  = UInt(lregSz.W)
  val lvs2  = UInt(lregSz.W)
  val lvs3  = UInt(lregSz.W)
  val lvm   = UInt(lregSz.W)
  val emul  = UInt(emulSz.W)
  val valid = Bool()
  val hintable = if (reuse) Some(Bool()) else None
  val claim    = if (reuse) Some(Bool()) else None
  val clr_all  = if (reuse) Some(Bool()) else None
  val uses_vs1 = if (reuse) Some(Bool()) else None
  val uses_vs2 = if (reuse) Some(Bool()) else None
  val uses_vs3 = if (reuse) Some(Bool()) else None
  val src1_emul = if (reuse) Some(UInt(emulSz.W)) else None
  val src2_emul = if (reuse) Some(UInt(emulSz.W)) else None
  val dbg_inst       = if (reuse) Some(UInt(32.W)) else None
  val dbg_vlmul_sign = if (reuse) Some(Bool()) else None
  val dbg_vlmul_mag  = if (reuse) Some(UInt(2.W)) else None
  //@req-spec-hxi2.c6
  val vs2_single = if (usingHxi2) Some(Bool()) else None
}

class VecMapResp(val pregSz: Int, val maxGroupSize: Int, val emulSz: Int, val reuse: Boolean = false)(implicit p: Parameters) extends BoomBundle
{
  val pvs1         = Vec(maxGroupSize, UInt(pregSz.W))
  val pvs2         = Vec(maxGroupSize, UInt(pregSz.W))
  val pvs3         = Vec(maxGroupSize, UInt(pregSz.W))
  val stale_pvdest = Vec(maxGroupSize, UInt(pregSz.W))
  val pvm          = UInt(pregSz.W)
  val v_emul       = UInt(emulSz.W)
  val src_reuse_hint = if (reuse) Some(UInt(ciiNumSrcSlots.W)) else None
}

class VecRemapReq(val pregSz: Int, val maxGroupSize: Int, val emulSz: Int, val reuse: Boolean = false)(implicit p: Parameters) extends BoomBundle
{
  val lvd    = UInt(lregSz.W)
  val pvdest = Vec(maxGroupSize, UInt(pregSz.W))
  val emul   = UInt(emulSz.W)
  val valid  = Bool()
  val is_prod = if (reuse) Some(Bool()) else None
}

class VecMapTable(
  val plWidth:        Int,
  val numArchRegs:    Int,
  val maxGroupSize:   Int,
  val numPhysRegs:    Int,
  val bypass:         Boolean = true,
  val exportComStale: Boolean = false,
  val reuse:          Boolean = false)
  (implicit p: Parameters) extends BoomModule
{
  private def isPow2(x: Int): Boolean = x > 0 && (x & (x - 1)) == 0
  require(isPow2(numArchRegs), s"numArchRegs ($numArchRegs) must be a power of two")
  require(isPow2(maxGroupSize), s"maxGroupSize ($maxGroupSize) must be a power of two")
  require(maxGroupSize <= numArchRegs,
    s"maxGroupSize ($maxGroupSize) must be <= numArchRegs ($numArchRegs)")
  require(!reuse || maxGroupSize > 1,
    s"VecMapTable: reuse requires maxGroupSize ($maxGroupSize) > 1")

  // ---- Derived widths ----
  val pregSz  = log2Ceil(numPhysRegs)
  val lvregSz = math.max(log2Ceil(numArchRegs), 1)
  val emulSz  = log2Ceil(maxGroupSize) + 1

  val io = IO(new BoomBundle()(p) {
    val map_reqs       = Input(Vec(plWidth, new VecMapReq(emulSz, reuse)))
    val map_resps       = Output(Vec(plWidth, new VecMapResp(pregSz, maxGroupSize, emulSz, reuse)))

    val remap_reqs      = Input(Vec(plWidth, new VecRemapReq(pregSz, maxGroupSize, emulSz, reuse)))
    val com_remap_reqs  = Input(Vec(plWidth, new VecRemapReq(pregSz, maxGroupSize, emulSz)))
    val com_stale_resps = if (exportComStale) Some(Output(Vec(plWidth, Vec(maxGroupSize, UInt(pregSz.W))))) else None

    val ren_br_tags = Input(Vec(plWidth + 1, Valid(UInt(brTagSz.W))))
    val brupdate    = Input(new BrUpdateInfo)
    val rollback    = Input(Bool())
    val cop_clear   = if (reuse) Some(Input(Bool())) else None
  })

  // =========================================================================
  // ---- State ----
  // =========================================================================

  //@req-spec-rename.d7
  //@req-spec-rename.h7
  //@req-spec-rename.h19
  val map_table     = RegInit(VecInit((0 until numArchRegs).map(i => i.U(pregSz.W))))
  val com_map_table = RegInit(VecInit((0 until numArchRegs).map(i => i.U(pregSz.W))))
  val br_snapshots  = Reg(Vec(maxBrCount, Vec(numArchRegs, UInt(pregSz.W))))

  //@req-spec-srcreuse.b1
  //@req-spec-srcreuse.b2
  //@req-spec-srcreuse.b3
  //@req-spec-srcreuse.b4
  val cop_table      = if (reuse) Some(RegInit(VecInit(Seq.fill(numArchRegs)(false.B)))) else None
  val used_table     = if (reuse) Some(RegInit(VecInit(Seq.fill(numArchRegs)(false.B)))) else None
  //@req-spec-srcreuse.b5
  val cop_snapshots  = if (reuse) Some(Reg(Vec(maxBrCount, Vec(numArchRegs, Bool())))) else None
  val used_snapshots = if (reuse) Some(Reg(Vec(maxBrCount, Vec(numArchRegs, Bool())))) else None

  class ReuseState extends Bundle {
    val cop  = Vec(numArchRegs, Bool())
    val used = Vec(numArchRegs, Bool())
  }
  val reuse_table_o = if (reuse) Some(Wire(Vec(plWidth + 1, new ReuseState))) else None
  val hint_wo       = if (reuse) Some(Wire(Vec(plWidth, Vec(3, Bool())))) else None
  def reuse_table = reuse_table_o.get
  def hint_w      = hint_wo.get

  //@req-spec-core.h4
  //@req-spec-rename.e10

  // =========================================================================
  // ---- Per-lane destination-group bounds ----
  // =========================================================================

  private def loOf(lvd: UInt): UInt = lvd(lvregSz - 1, 0)
  private def hiOf(lo: UInt, emul: UInt): UInt = lo +& emul

  val remap_lo = io.remap_reqs.map(r => loOf(r.lvd))
  val remap_hi = (remap_lo zip io.remap_reqs).map { case (lo, r) => hiOf(lo, r.emul) }

  val com_remap_lo = io.com_remap_reqs.map(r => loOf(r.lvd))
  val com_remap_hi = (com_remap_lo zip io.com_remap_reqs).map { case (lo, r) => hiOf(lo, r.emul) }

  // =========================================================================
  // ---- The EMUL-wide group read, with the in-bundle prefix bypass ----
  // =========================================================================

  private def groupRow(specBase: UInt, m: Int): UInt =
    loOf(specBase) | m.U(lvregSz.W)

  private def bypassFold(i: Int, row: UInt): UInt = {
    val raw = map_table(row)
    if (!bypass) raw else {
      (0 until i).foldLeft(raw) { case (prev, k) =>
        val inGroup = io.remap_reqs(k).valid && row >= remap_lo(k) && row < remap_hi(k)
        Mux(inGroup, io.remap_reqs(k).pvdest(row - remap_lo(k)), prev)
      }
    }
  }

  //@req-spec-rename.d8
  //@req-spec-rename.d9
  private def groupReadBypassed(i: Int, specBase: UInt): Vec[UInt] =
    VecInit((0 until maxGroupSize).map(m => bypassFold(i, groupRow(specBase, m))))

  private def singleReadBypassed(i: Int, specBase: UInt): UInt =
    bypassFold(i, loOf(specBase))

  for (i <- 0 until plWidth) {
    //@req-spec-rename.a10
    io.map_resps(i).pvs1 := groupReadBypassed(i, io.map_reqs(i).lvs1)
    io.map_resps(i).pvs2 := groupReadBypassed(i, io.map_reqs(i).lvs2)
    if (usingHxi2) {
      //@req-spec-hxi2.c7
      //@req-spec-hxi2.c9
      //@req-spec-hxi2.c11
      when (io.map_reqs(i).vs2_single.get) {
        for (m <- 1 until maxGroupSize) {
          io.map_resps(i).pvs2(m) := singleReadBypassed(i, io.map_reqs(i).lvs2)
        }
      }
    }
    //@req-spec-vrf.j7
    io.map_resps(i).pvs3 := groupReadBypassed(i, io.map_reqs(i).lvs3)
    io.map_resps(i).pvm  := singleReadBypassed(i, io.map_reqs(i).lvm)

    //@req-spec-rename.d3
    //@req-spec-rename.d4
    //@req-spec-rename.d6
    //@req-spec-vrf.i1
    //@req-spec-vrf.i2
    //@req-spec-vrf.i3
    //@req-spec-vrf.j8
    io.map_resps(i).stale_pvdest := groupReadBypassed(i, io.map_reqs(i).lvd)

    //@req-spec-rename.d14
    io.map_resps(i).v_emul := io.map_reqs(i).emul

    if (reuse) {
      val rq  = io.map_reqs(i)
      val st  = reuse_table(i)
      def elig(row: UInt): Bool = st.cop(row) && !st.used(row)
      //@req-spec-hxi2.c12
      val src2_emul_eff = if (usingHxi2) Mux(rq.vs2_single.get, 1.U(emulSz.W), rq.src2_emul.get) else rq.src2_emul.get
      def qualified(base: UInt, n: UInt): Bool =
        (0 until maxGroupSize).map(m => (m.U >= n) || elig(groupRow(base, m))).reduce(_ && _)
      //@req-spec-srcreuse.b12
      //@req-spec-srcreuse.a6
      //@req-spec-srcreuse.a8
      //@req-spec-srcreuse.a9
      hint_w(i)(0) := rq.hintable.get && rq.uses_vs1.get && qualified(rq.lvs1, rq.src1_emul.get)
      hint_w(i)(1) := rq.hintable.get && rq.uses_vs2.get && qualified(rq.lvs2, src2_emul_eff)
      //@req-spec-srcreuse.h10
      hint_w(i)(2) := rq.hintable.get && rq.uses_vs3.get && qualified(rq.lvd,  rq.emul)
      //@req-spec-srcreuse.a4
      io.map_resps(i).src_reuse_hint.get := Cat(0.U(1.W), hint_w(i)(2), hint_w(i)(1), hint_w(i)(0))
      when (rq.claim.get || rq.clr_all.get || io.remap_reqs(i).valid) {
        VecTrace.traceStruct("VecMapTable", "reuse", Seq(
          ("lane",       i.U),
          ("inst",       rq.dbg_inst.get),
          ("vlmul_sign", rq.dbg_vlmul_sign.get),
          ("vlmul_mag",  rq.dbg_vlmul_mag.get),
          ("vemul",      rq.emul),
          ("src1emul",   rq.src1_emul.get),
          ("src2emul",   rq.src2_emul.get),
          ("uses1",      rq.uses_vs1.get),
          ("uses2",      rq.uses_vs2.get),
          ("uses3",      rq.uses_vs3.get),
          ("lvd",        rq.lvd),
          ("lvs1",       rq.lvs1),
          ("lvs2",       rq.lvs2),
          ("hintable",   rq.hintable.get),
          ("claim",      rq.claim.get),
          ("clr_all",    rq.clr_all.get),
          ("isprod",     io.remap_reqs(i).is_prod.get),
          ("remap",      io.remap_reqs(i).valid),
          ("hint",       io.map_resps(i).src_reuse_hint.get),
          ("cop",        st.cop.asUInt),
          ("used",       st.used.asUInt)))
      }
    }
    when (io.map_reqs(i).valid) {
      VecTrace.traceStruct("VecMapTable", "stale_capture", Seq(
        ("lane",         i.U),
        ("lvd",          io.map_reqs(i).lvd),
        ("stale_pvdest", io.map_resps(i).stale_pvdest(0)),
        ("nmem",         io.map_reqs(i).emul)))
    }
  }

  // =========================================================================
  // ---- The group write ----
  // =========================================================================

  //@req-spec-rename.d2
  //@req-spec-rename.i15
  val remap_table     = Wire(Vec(plWidth + 1, Vec(numArchRegs, UInt(pregSz.W))))
  val com_remap_table = Wire(Vec(plWidth + 1, Vec(numArchRegs, UInt(pregSz.W))))

  for (i <- 0 until numArchRegs) {
    val row = i.U(lvregSz.W)

    val remappedRow = (0 until plWidth).scanLeft(map_table(i)) { (pdst, k) =>
      val inGroup = io.remap_reqs(k).valid && row >= remap_lo(k) && row < remap_hi(k)
      Mux(inGroup, io.remap_reqs(k).pvdest(row - remap_lo(k)), pdst)
    }
    val comRemappedRow = (0 until plWidth).scanLeft(com_map_table(i)) { (pdst, k) =>
      val inGroup = io.com_remap_reqs(k).valid && row >= com_remap_lo(k) && row < com_remap_hi(k)
      Mux(inGroup, io.com_remap_reqs(k).pvdest(row - com_remap_lo(k)), pdst)
    }

    for (j <- 0 until plWidth + 1) {
      remap_table(j)(i)     := remappedRow(j)
      com_remap_table(j)(i) := comRemappedRow(j)
    }
  }

  if (reuse) {
    //@req-spec-srcreuse.b16
    for (i <- 0 until numArchRegs) {
      reuse_table(0).cop(i)  := cop_table.get(i)
      reuse_table(0).used(i) := used_table.get(i)
    }
    for (k <- 0 until plWidth) {
      val rq   = io.map_reqs(k)
      val st   = reuse_table(k)
      val lvs1lo = loOf(rq.lvs1); val lvs2lo = loOf(rq.lvs2); val lvdlo = loOf(rq.lvd)
      for (i <- 0 until numArchRegs) {
        val row = i.U(lvregSz.W)
        val inS1 = row >= lvs1lo && row < hiOf(lvs1lo, rq.src1_emul.get)
        //@req-spec-hxi2.c12
        val src2_emul_eff = if (usingHxi2) Mux(rq.vs2_single.get, 1.U(emulSz.W), rq.src2_emul.get) else rq.src2_emul.get
        val inS2 = row >= lvs2lo && row < hiOf(lvs2lo, src2_emul_eff)
        val inS3 = row >= lvdlo  && row < hiOf(lvdlo,  rq.emul)
        //@req-spec-srcreuse.b13
        //@req-spec-srcreuse.h12
        val claimRow = rq.claim.get && ((hint_w(k)(0) && inS1) || (hint_w(k)(1) && inS2) || (hint_w(k)(2) && inS3))
        val used1 = st.used(i) || claimRow
        //@req-spec-srcreuse.b14
        val cop2  = st.cop(i) && !rq.clr_all.get
        //@req-spec-srcreuse.b15
        //@req-spec-srcreuse.b9
        //@req-spec-srcreuse.b10
        //@req-spec-srcreuse.b11
        val inDest = io.remap_reqs(k).valid && row >= remap_lo(k) && row < remap_hi(k)
        reuse_table(k + 1).cop(i)  := Mux(inDest, io.remap_reqs(k).is_prod.get, cop2)
        reuse_table(k + 1).used(i) := Mux(inDest, false.B, used1)
      }
    }
  }

  //@req-spec-rename.h20
  if (exportComStale) {
    for (k <- 0 until plWidth) {
      io.com_stale_resps.get(k) := VecInit((0 until maxGroupSize).map { m =>
        com_remap_table(k)(com_remap_lo(k) | m.U(lvregSz.W))
      })
    }
  }

  // =========================================================================
  // ---- Snapshots and recovery ----
  // =========================================================================

  //@req-spec-rename.i9
  //@req-spec-rename.i10
  //@req-spec-rename.i6
  if (enableSuperscalarSnapshots) {
    for (i <- 0 until plWidth + 1) {
      when (io.ren_br_tags(i).valid) {
        br_snapshots(io.ren_br_tags(i).bits) := remap_table(i)
        if (reuse) {
          cop_snapshots.get(io.ren_br_tags(i).bits)  := reuse_table(i).cop
          used_snapshots.get(io.ren_br_tags(i).bits) := reuse_table(i).used
          VecTrace.traceStruct("VecMapTable", "reuse_snap", Seq(
            ("tag",  io.ren_br_tags(i).bits),
            ("cop",  reuse_table(i).cop.asUInt),
            ("used", reuse_table(i).used.asUInt)))
        }
      }
    }
  } else {
    assert(PopCount(io.ren_br_tags.map(_.valid)) <= 1.U,
      "VecMapTable: more than one ren_br_tags entry valid in the same cycle")
    val do_br_snapshot   = io.ren_br_tags.map(_.valid).reduce(_ || _)
    val br_snapshot_tag  = Mux1H(io.ren_br_tags.map(_.valid), io.ren_br_tags.map(_.bits))
    val br_snapshot_table = Mux1H(io.ren_br_tags.map(_.valid), remap_table)
    when (do_br_snapshot) {
      br_snapshots(br_snapshot_tag) := br_snapshot_table
      if (reuse) {
        cop_snapshots.get(br_snapshot_tag)  := Mux1H(io.ren_br_tags.map(_.valid), reuse_table.map(_.cop))
        used_snapshots.get(br_snapshot_tag) := Mux1H(io.ren_br_tags.map(_.valid), reuse_table.map(_.used))
        VecTrace.traceStruct("VecMapTable", "reuse_snap", Seq(
          ("tag",  br_snapshot_tag),
          ("cop",  Mux1H(io.ren_br_tags.map(_.valid), reuse_table.map(_.cop.asUInt))),
          ("used", Mux1H(io.ren_br_tags.map(_.valid), reuse_table.map(_.used.asUInt)))))
      }
    }
  }
  //@req-spec-rename.i11

  //@req-spec-rename.i5
  //@req-spec-rename.i7
  //@req-spec-rename.h8
  when (io.brupdate.b2.mispredict) {
    VecTrace.traceTag("VecMapTable", "recover_mispredict", io.brupdate.b2.uop, io.brupdate.b2.uop.br_tag)
    map_table := br_snapshots(io.brupdate.b2.uop.br_tag)
  } .elsewhen (io.rollback) {
    map_table := com_map_table
  } .otherwise {
    map_table := remap_table(plWidth)
  }
  com_map_table := com_remap_table(plWidth)

  if (reuse) {
    //@req-spec-srcreuse.b6
    //@req-spec-srcreuse.b7
    //@req-spec-srcreuse.b8
    //@req-spec-srcreuse.b22
    when (io.brupdate.b2.mispredict) {
      cop_table.get  := cop_snapshots.get(io.brupdate.b2.uop.br_tag)
      used_table.get := used_snapshots.get(io.brupdate.b2.uop.br_tag)
      VecTrace.traceStruct("VecMapTable", "reuse_restore", Seq(
        ("kind", 0.U),
        ("tag",  io.brupdate.b2.uop.br_tag)))
    } .elsewhen (io.rollback) {
      cop_table.get  := VecInit(Seq.fill(numArchRegs)(false.B))
      used_table.get := VecInit(Seq.fill(numArchRegs)(false.B))
      VecTrace.traceStruct("VecMapTable", "reuse_restore", Seq(("kind", 1.U), ("tag", 0.U)))
    } .otherwise {
      cop_table.get  := reuse_table(plWidth).cop
      used_table.get := reuse_table(plWidth).used
    }
    when (io.cop_clear.get) {
      cop_table.get := VecInit(Seq.fill(numArchRegs)(false.B))
      VecTrace.traceStruct("VecMapTable", "reuse_restore", Seq(("kind", 2.U), ("tag", 0.U)))
    }
  }

  //@req-spec-rename.d10
  //@req-spec-rename.d11
  //@req-spec-rename.d12
  //@req-spec-rename.d13

  // =========================================================================
  // ---- Assertions ----
  // =========================================================================
  for (k <- 0 until plWidth) {
    when (io.remap_reqs(k).valid) {
      VecTrace.traceStruct("VecMapTable", "remap", Seq(
        ("lane",   k.U),
        ("lvd",    io.remap_reqs(k).lvd),
        ("pvdest", io.remap_reqs(k).pvdest(0)),
        ("nmem",   io.remap_reqs(k).emul)))
    }

    for (m <- 0 until maxGroupSize) {
      val memberValid = io.remap_reqs(k).valid && m.U < io.remap_reqs(k).emul
      assert(!memberValid || !map_table.contains(io.remap_reqs(k).pvdest(m)),
        "VecMapTable: trying to write a duplicate mapping.")
    }
    assert(!io.remap_reqs(k).valid ||
      (io.remap_reqs(k).emul >= 1.U && io.remap_reqs(k).emul <= maxGroupSize.U),
      "VecMapTable: emul out of legal range (1..maxGroupSize) on a valid remap request.")
    assert(!io.remap_reqs(k).valid || remap_hi(k) <= numArchRegs.U,
      "VecMapTable: remap request's destination group overflows numArchRegs.")
  }
}
