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

/*
  VCryptoDecode — the port-1 (crypto HXI) opcode recognizer: one combinational lane per
  decode lane that recognizes the Zvk/Zvkb instruction set and writes the vector fields of ONE MicroOp.
*/

package boom.v4.vec.generated.decode

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.rocket.VType

import boom.v4.common._
import boom.v4.vec.generated.{VtypeTable, VecTrace}

class VCryptoDecodeIO(implicit p: Parameters) extends BoomBundle
{
  val inst      = Input(Vec(coreWidth, UInt(32.W)))
  val valid     = Input(Vec(coreWidth, Bool()))
  val uop_in    = Input(Vec(coreWidth, new MicroOp()))
  val vtype_in  = Input(Vec(coreWidth, new VType()))

  val uop_out   = Output(Vec(coreWidth, new MicroOp()))
  val is_crypto = Output(Vec(coreWidth, Bool()))
  val illegal   = Output(Vec(coreWidth, Bool()))
}

//@req-spec-hxi2.b1
class VCryptoDecode(implicit p: Parameters) extends BoomModule
{
  val io = IO(new VCryptoDecodeIO())
  private val OPIVV = 0.U(3.W)
  private val OPMVV = 2.U(3.W)
  private val OPIVI = 3.U(3.W)
  private val OPIVX = 4.U(3.W)

  private val lmulCases: Seq[(Int, Int)] =
    Seq((0, 1), (1, 2), (2, 4), (3, 8)).map { case (v, m) => (v, vecVLen * m) } ++
    Seq((7, vecVLen / 2), (6, vecVLen / 4), (5, vecVLen / 8))

  private def lmulCovers(vlmul: UInt, egw: Int): Bool =
    lmulCases.map { case (v, bits) => (vlmul === v.U) && (bits >= egw).B }.reduce(_ || _)

  private def overlap(a: UInt, an: UInt, b: UInt, bn: UInt): Bool =
    (a +& 0.U(4.W) < b +& bn) && (b +& 0.U(4.W) < a +& an)

  for (w <- 0 until coreWidth) {

    val inst   = io.inst(w)
    val funct6 = inst(31, 26)
    val funct3 = inst(14, 12)
    val vm     = inst(25)
    val vs1f   = inst(19, 15)
    val vs2f   = inst(24, 20)
    val rd     = inst(11, 7)
    val vt     = io.vtype_in(w)

    // ---- 1. Recognition ----
    val is_0x77 = inst(6, 0) === 0x77.U
    val is_0x57 = inst(6, 0) === 0x57.U

    //@req-spec-hxi2.b2
    val is_mvv  = funct3 === OPMVV
    val vs1_00  = vs1f === 0.U
    val vs1_01  = vs1f === 1.U
    val vs1_02  = vs1f === 2.U
    val vs1_03  = vs1f === 3.U
    val vs1_aes = vs1_00 || vs1_01 || vs1_02 || vs1_03

    val is_aes_vv   = is_0x77 && is_mvv && funct6 === "b101000".U && vs1_aes
    val is_sm4r_vv  = is_0x77 && is_mvv && funct6 === "b101000".U && vs1f === "b10000".U
    val is_gmul_vv  = is_0x77 && is_mvv && funct6 === "b101000".U && vs1f === "b10001".U
    val is_aes_vs   = is_0x77 && is_mvv && funct6 === "b101001".U && vs1_aes
    val is_aesz_vs  = is_0x77 && is_mvv && funct6 === "b101001".U && vs1f === "b00111".U
    val is_sm4r_vs  = is_0x77 && is_mvv && funct6 === "b101001".U && vs1f === "b10000".U
    val is_aeskf1   = is_0x77 && is_mvv && funct6 === "b100010".U
    val is_aeskf2   = is_0x77 && is_mvv && funct6 === "b101010".U
    val is_ghsh     = is_0x77 && is_mvv && funct6 === "b101100".U
    val is_sha2ms   = is_0x77 && is_mvv && funct6 === "b101101".U
    val is_sha2ch   = is_0x77 && is_mvv && funct6 === "b101110".U
    val is_sha2cl   = is_0x77 && is_mvv && funct6 === "b101111".U
    val is_sm3me    = is_0x77 && is_mvv && funct6 === "b100000".U
    val is_sm3c     = is_0x77 && is_mvv && funct6 === "b101011".U
    val is_sm4k     = is_0x77 && is_mvv && funct6 === "b100001".U

    val is_sha2     = is_sha2ms || is_sha2ch || is_sha2cl
    val is_vs_form  = is_aes_vs || is_aesz_vs || is_sm4r_vs
    val zvk_in_table = is_aes_vv || is_sm4r_vv || is_gmul_vv || is_vs_form || is_aeskf1 || is_aeskf2 ||
      is_ghsh || is_sha2 || is_sm3me || is_sm3c || is_sm4k

    //@req-spec-hxi2.b3
    //@req-spec-hxi2.b23
    val is_vandn    = is_0x57 && funct6 === "b000001".U && (funct3 === OPIVV || funct3 === OPIVX)
    val is_vrol     = is_0x57 && funct6 === "b010101".U && (funct3 === OPIVV || funct3 === OPIVX)
    val is_vror_vx  = is_0x57 && funct6 === "b010100".U && (funct3 === OPIVV || funct3 === OPIVX)
    val is_vror_vi  = is_0x57 && funct6(5, 1) === "b01010".U && funct3 === OPIVI
    val is_vbrev8   = is_0x57 && funct6 === "b010010".U && is_mvv && vs1f === "b01000".U
    val is_vrev8    = is_0x57 && funct6 === "b010010".U && is_mvv && vs1f === "b01001".U
    val is_zvkb     = is_vandn || is_vrol || is_vror_vx || is_vror_vi || is_vbrev8 || is_vrev8
    val zvkb_vv     = (is_vandn || is_vrol || is_vror_vx) && funct3 === OPIVV
    val zvkb_vx     = (is_vandn || is_vrol || is_vror_vx) && funct3 === OPIVX

    //@req-spec-hxi2.b4
    val is_crypto_w = is_0x77 || is_zvkb
    io.is_crypto(w) := is_crypto_w

    // ---- 2/3. Fields and legality ----
    val v_uses_vs1_w = is_ghsh || is_sha2 || is_sm3me || zvkb_vv

    val vtypeInfo = VtypeTable.decode(vt.asUInt)
    val v_emul_w  = VtypeTable.emul(vtypeInfo, vt.vsew)
    val emul_mask = v_emul_w - 1.U

    val sew_is32   = vt.vsew === 2.U
    val sew_is3264 = vt.vsew === 2.U || vt.vsew === 3.U
    val sew_ok     = Mux(is_zvkb, true.B, Mux(is_sha2, sew_is3264, sew_is32))

    val need256 = is_sm3me || is_sm3c || (is_sha2 && vt.vsew === 3.U)
    val lmul_ok = is_zvkb || Mux(need256, lmulCovers(vt.vlmul, 256), lmulCovers(vt.vlmul, 128))

    val vd_aligned  = (rd & emul_mask) === 0.U
    val vs2_aligned = is_vs_form || ((vs2f & emul_mask) === 0.U)
    val vs1_aligned = !v_uses_vs1_w || ((vs1f & emul_mask) === 0.U)
    val align_ok    = vd_aligned && vs2_aligned && vs1_aligned

    val vs2_n = Mux(is_vs_form, 1.U, v_emul_w)
    val ov_vs2 = overlap(rd, v_emul_w, vs2f, vs2_n)
    val ov_vs1 = overlap(rd, v_emul_w, vs1f, v_emul_w)
    val same_or_disjoint = is_aes_vv || is_sm4r_vv || is_gmul_vv || is_aeskf1 || is_aeskf2 || is_sm4k
    val disjoint_vs2     = is_vs_form || is_sm3c
    val disjoint_both    = is_ghsh || is_sha2 || is_sm3me
    //@req-spec-hxi2.b20
    val overlap_bad =
      (same_or_disjoint && ov_vs2 && rd =/= vs2f) ||
      (disjoint_vs2 && ov_vs2) ||
      (disjoint_both && (ov_vs2 || ov_vs1))

    val unknown_op   = is_0x77 && !zvk_in_table
    val zvkb_off     = is_zvkb && !hxi1Zvkb.B
    val vm_bad       = !vm

    //@req-spec-hxi2.c1
    //@req-spec-hxi2.c2
    //@req-spec-hxi2.c3
    //@req-spec-hxi2.c5
    //@req-spec-hxi2.h9
    //@req-spec-hxi2.b24
    //@req-spec-hxi2.b15
    //@req-spec-hxi2.b16
    //@req-spec-hxi2.b17
    //@req-spec-hxi2.b18
    //@req-spec-hxi2.b19
    val illegal_raw = is_crypto_w && (unknown_op || zvkb_off || vm_bad || vt.vill ||
      !sew_ok || !lmul_ok || !align_ok || overlap_bad)
    io.illegal(w) := io.valid(w) && illegal_raw

    val is_legal = is_crypto_w && !illegal_raw

    //@req-spec-hxi2.b9
    val uopOut = WireDefault(io.uop_in(w))

    when (is_legal) {
      //@req-spec-hxi2.b7
      uopOut.is_vec.get         := true.B
      uopOut.dst_rtype          := RT_VEC
      uopOut.iq_type(IQ_V_ALU)  := true.B
      uopOut.hxi_id.get         := true.B
      uopOut.fu_code(FC_HXI1)   := true.B

      uopOut.lvd.get      := rd
      uopOut.lvs2.get     := vs2f
      uopOut.lvm.get      := 0.U
      uopOut.lvs3.get     := rd
      uopOut.v_eew.get    := vt.vsew

      //@req-spec-hxi2.b10
      uopOut.v_uses_vs2.get := true.B

      //@req-spec-hxi2.b11
      uopOut.v_uses_vs1.get := v_uses_vs1_w
      when (v_uses_vs1_w) {
        uopOut.lvs1.get := vs1f
      }

      //@req-spec-hxi2.b12
      uopOut.v_uses_vs3.get := true.B

      //@req-spec-hxi2.b27
      //@req-spec-hxi2.d11
      uopOut.v_is_whole_reg.get := false.B

      //@req-spec-hxi2.b13
      when (zvkb_vx) {
        uopOut.lrs1       := vs1f
        uopOut.lrs1_rtype := Mux(vs1f === 0.U, RT_ZERO, RT_FIX)
      } .otherwise {
        uopOut.lrs1_rtype := RT_X
      }

      //@req-spec-hxi2.b14
      uopOut.v_is_masked.get := false.B

      uopOut.v_emul.get := v_emul_w

      //@req-spec-hxi2.c6
      uopOut.v_vs2_single.get := is_vs_form
    }

    io.uop_out(w) := uopOut

    when (io.valid(w) && is_legal) {
      VecTrace.traceDecode(
        "VCryptoDecode", "crypt", io.uop_in(w).ftq_idx, io.uop_in(w).pc_lob,
        Seq(
          ("v_emul",    uopOut.v_emul.get),
          ("lvd",       uopOut.lvd.get),
          ("uses_vs1",  uopOut.v_uses_vs1.get)))
    }
  }
}
