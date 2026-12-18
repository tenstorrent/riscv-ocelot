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

hierarchy.yaml: kind: module, mode: new,
output src/main/scala/v4/vec/generated/decode/VCryptoDecode.scala,
package boom.v4.vec.generated.decode. group vec_decode.
depends_on MicroOp, VecTrace, VtypeTable, VectorParams. Instantiated as `crypt`, with
count `numHxi - 1`, by VecDecode alongside VDecode (`arith`), VLSDecode (`ls`),
VsetDecode (`vset`) and VConfigUnit (`vcfg`). Instantiates nothing.

//@req-spec-hxi2.b1
This node exists only when `usingHxi2`. With `numHxi = 1` it is absent and 0x77 stays
illegal, exactly as today. It is a sibling of VDecode and obeys the same discipline:
purely combinational, no register, one uOP per instruction, no cracking, and it sets
only the fields enumerated below and does not clear any other bit (VecDecode makes the
single `iq_type`/`fu_code` clear for a recognized RVV lane before the children compose).

===> IT IS NOT A FULL ZVK DECODER. The raw 32-bit word rides the CII issue packet and the
     crypto coprocessor decodes the operation itself (docs_caracal/src/crypto-hxi.rst). This
     node decodes what the HOST needs: that the instruction is a port-1 instruction, which
     architectural registers are read and written, the group sizes, the scalar source, and
     the statically knowable illegal cases.

Governing spec anchors: hxi2.rst `hxi2-steer`, `hxi2-egs`, `hxi2-emul`; the P0 audit
docs_caracal/p0/A0.2-A0.4-decode-hazards.md (opcode table in Part 1, steering predicate in Part 3).

<|begin_module|>

  <|begin_parameters|>
  `usingRVV` and `usingHxi2` — Scala `Boolean`s. The module is elaborated only when
  `usingHxi2`. `hxi1Zvkb` — Scala `Boolean` from `VectorParams`: whether the Zvkb subset
  is enabled on port 1. `vLen` from `VectorParams` (256) for the LMUL*VLEN legality check.
  <|end_parameters|>

  <|begin_ports|>
  Clock and reset are the implicit Chisel signals and are unused: no register, no memory.
  Every port is a `Vec(coreWidth, ...)`, lane-indexed identically.

  Inputs: `inst` (`UInt(32.W)`), `valid` (`Bool`, qualifies trace and illegal only),
  `uop_in` (`new MicroOp()`, as VecDecode composed it so far), `vtype_in`
  (`freechips.rocketchip.rocket.VType`, resolved per lane by VConfigUnit).

  Outputs:
  - `uop_out`   — `new MicroOp()`, `uop_in` with the fields below overridden.
  - `is_crypto` — `Bool`, the lane holds a port-1 candidate: opcode 0x77, or a Zvkb OP-V
                  encoding. The parent folds it into `rvv_recognized`.
  - `illegal`   — `Bool`, the lane must raise illegal-instruction. Raising the trap is the
                  parent's job (`dec_vec_illegal`); this output only supplies the term.
  <|end_ports|>

  <|begin_logic|>
  ---- 1. Recognition ----

  //@req-spec-hxi2.b2
  A lane is a Zvk crypto-vector instruction when `inst(6,0) === 0x77` and `inst(14,12) === 0b010`
  (OPMVV). The decode table is, by `funct6 = inst(31,26)` and `vs1 = inst(19,15)`:

    funct6 101000 (vector-vector): vs1 00000 vaesdm.vv, 00001 vaesdf.vv, 00010 vaesem.vv,
                   00011 vaesef.vv, 10000 vsm4r.vv, 10001 vgmul.vv
    funct6 101001 (vector-scalar, `.vs`): vs1 00000 vaesdm.vs, 00001 vaesdf.vs, 00010 vaesem.vs,
                   00011 vaesef.vs, 00111 vaesz.vs, 10000 vsm4r.vs
    funct6 100010 vaeskf1.vi   funct6 101010 vaeskf2.vi
    funct6 101100 vghsh.vv     funct6 101101 vsha2ms.vv  funct6 101110 vsha2ch.vv
    funct6 101111 vsha2cl.vv   funct6 100000 vsm3me.vv   funct6 101011 vsm3c.vi
    funct6 100001 vsm4k.vi

  //@req-spec-hxi2.b3
  //@req-spec-hxi2.b23
  A lane is a Zvkb instruction when `inst(6,0) === 0x57` and it is vandn (`funct6 000001`),
  vrol (`010101`) or vror (`010100`) with funct3 OPIVV (`000`) or OPIVX (`100`); vror.vi
  (funct3 OPIVI `011`, `funct6(5,1) === 0b01010`, `inst(26)` = uimm[5]); vbrev8.v (OPMVV,
  `funct6 010010`, `vs1 01000`) or vrev8.v (same funct6, `vs1 01001`). Zvkb is recognized as a
  FUNCTIONING port-1 instruction only when `hxi1Zvkb` is true.

  //@req-spec-hxi2.b24
  When `hxi1Zvkb` is false the Zvkb encodings above are still matched, `is_crypto` is true and
  `illegal` is true: they are decoded illegal and never execute, neither on port 1 nor on the
  VPU. (VDecode excludes them under `usingHxi2`, so no recognizer claims them as VPU arithmetic.)

  //@req-spec-hxi2.b4
  Every 0x77 encoding that is not in the table above (wrong funct3, unknown funct6, an unknown
  `vs1` selector within a known funct6) sets `is_crypto` and `illegal`.

  ---- 2. The fields this module writes ----

  For a lane that is a legal port-1 instruction:

  //@req-spec-hxi2.b7
  `is_vec := true.B`, `dst_rtype := RT_VEC`, `iq_type(IQ_V_ALU) := true.B` (NOT any other queue
  bit), `hxi_id := true.B`, and `fu_code(FC_HXI1) := true.B` with `fu_code(FC_ALU)` left clear.

  //@req-spec-hxi2.b9
  Every uOP this module does not recognize keeps `hxi_id = 0`; the field is defaulted false by
  `DecodeUnit` and this module is the only writer of a true value.

  `lvd := inst(11,7)`, `lvs2 := inst(24,20)`, `lvm := 0.U`, `lvs3 := inst(11,7)` (so `pvs3` and
  `stale_pvdest` coincide, as for port 0), `v_eew := vtype_in.vsew`.

  //@req-spec-hxi2.b10
  `v_uses_vs2 := true.B` for every port-1 op.

  //@req-spec-hxi2.b11
  `v_uses_vs1` is true only for vghsh.vv, vsha2ms/ch/cl.vv, vsm3me.vv and the Zvkb `.vv` forms
  (vandn, vrol, vror with funct3 OPIVV). It is false wherever the `vs1` field is a sub-opcode
  selector or a uimm: vaes*, vgmul, vsm4r, vaeskf1/2, vsm4k, vsm3c, vbrev8, vrev8, vror.vi, and
  every `.vx`. `lvs1 := inst(19,15)` when true.

  //@req-spec-hxi2.b12
  `v_uses_vs3 := true.B` for every port-1 op: the coprocessor always merges elements that this
  instruction does not write (below `vstart`, past the last processed element group, whole tail
  members) from the old destination.

  //@req-spec-hxi2.b27
  //@req-spec-hxi2.d11
  `v_is_whole_reg := false.B`. This is what makes `VecIssueSlot` arm `rdy_vold` for the uOP, so no
  slot change is needed for the old-destination dependency.

  //@req-spec-hxi2.b13
  The scalar source: only Zvkb `.vx` (funct3 OPIVX) reads a scalar. For it
  `lrs1 := inst(19,15)` and `lrs1_rtype := Mux(rs1 === 0.U, RT_ZERO, RT_FIX)`, the x0 conversion
  of VDecode section 3, mandatory for the same rename assertion. Every 0x77 op and every other
  Zvkb form has `lrs1_rtype := RT_X`.

  //@req-spec-hxi2.b14
  `v_is_masked := false.B`, and `inst(25)` (vm) must be 1: a port-1 encoding with `vm = 0` is
  illegal. This holds for every port-1 op including Zvkb; masked Zvkb is an owner-confirmed
  limitation (hxi2.rst E3).

  `v_emul` is `VtypeTable.emul(VtypeTable.decode(vtype_in(i)), dest_eew)` with `dest_eew = vsew`;
  port 1 has no widening or narrowing, and a fractional LMUL yields `v_emul = 1`. The same
  VtypeTable path as VDecode; no second derivation.

  //@req-spec-hxi2.c6
  `v_vs2_single := true.B` exactly for the `.vs` forms (funct6 101001: vaesdm/df/em/ef.vs,
  vaesz.vs, vsm4r.vs), false otherwise. For these `vs2` is one register, not LMUL-aligned.

  ---- 3. Statically knowable illegal-instruction terms ----

  //@req-spec-hxi2.b15
  `illegal` is true for any of the following, all decidable from `inst` and `vtype_in`. The
  terms are OR-ed and `valid` qualifies the output only.

  //@req-spec-hxi2.b16
  - funct3 other than 010 on opcode 0x77; a reserved funct6 or `vs1` selector.
  - `vm = 0` (part 2).
  //@req-spec-hxi2.b17
  - `vtype_in.vill`; `vtype_in.vsew` other than 32 for every Zvk op except vsha2ms/ch/cl, which
    accept 32 or 64; Zvkb accepts any SEW.
  //@req-spec-hxi2.b18
  - `LMUL * VLEN` below the element-group width. At `vLen = 256` the width is 128 for AES, GCM,
    SM4 and vsha2 at SEW 32, so LMUL 1/2 or larger is legal; and 256 for vsha2 at SEW 64, vsm3me
    and vsm3c, so any fractional LMUL is illegal. Zvkb has no such term.
  //@req-spec-hxi2.b19
  - Register operands not aligned to the group size: `vd` and `vs2` (except `.vs` forms) not a
    multiple of `v_emul`; `vs1` not a multiple of `v_emul` when `v_uses_vs1`.
  //@req-spec-hxi2.b20
  - The register-group overlap rules of the ratified Zvk/Zvkb specifications between `vd`, `vs2`
    and `vs1`, and for `.vs` forms between `vd` and the single `vs2` register. They are
    transcribed per instruction by the RTL designer from the ratified specification; the nlhdl does not
    restate them (A0.2 Part 1, "Marian spec deviations", item 2).
  - Zvkb encodings when `hxi1Zvkb` is false (part 1).

  `vill_trap`-style poisoning: the parent's `dec_uses_vtype` includes this lane's `is_crypto`, so a
  poisoned `vtype` traps on a port-1 instruction (VecDecode delta).

  ---- 4. Element-group alignment is NOT checked here ----

  //@req-spec-hxi2.c1
  `vl` is a renamed physical register and `vstart` a CSR; neither is visible at decode and the CII has
  no exception channel. A port-1 Zvk crypto op whose `vl` or `vstart` is not a multiple of its element
  group size (4, or 8 for vsm3me and vsm3c) is architecturally undefined for the coprocessor. This node
  adds no term for it.

  //@req-spec-hxi2.c2
  //@req-spec-hxi2.c3
  The coprocessor contract (hxi2.rst `hxi2-egs`): it processes `floor(vl / EGS)` element groups starting
  at group `floor(vstart / EGS)`, ignores the remaining tail elements and never hangs.

  //@req-spec-hxi2.c5
  Zvkb ops have an element-group size of 1 and no `vl`/`vstart` constraint.

  ---- 5. Port-1 ops never reach the host as undecodable ----

  //@req-spec-hxi2.h9
  An encoding that sets `illegal` traps at decode and never reaches rename, a queue or the CII issue
  path, so the coprocessor's unknown-op path is unreachable from the host.
  <|end_logic|>

<|end_module|>

<|begin_perf|>
Single-cycle combinational, `coreWidth` independent copies, in the DECODE stage critical path. No register,
no memory, no multiplier. The deepest term is the same VtypeTable evaluation as VDecode; the legality terms
are small comparators and must not lengthen the path to `v_emul`.
<|end_perf|>

<|begin_dependencies|>
MicroOp — `hxi_id` and `v_vs2_single` (the HXI2 delta's gated fields) plus every field VDecode writes.
VtypeTable — `decode` and `emul`, the only EMUL derivation path. VectorParams — `vLen`, `hxi1Zvkb`,
`usingHxi2`. VecTrace — guarded trace helpers. `trait ScalarOpConstants` by name: `RT_VEC`, `RT_FIX`,
`RT_ZERO`, `RT_X`, `IQ_V_ALU`, `FC_HXI1`, `FC_ALU`.

Instantiates nothing. Parent: VecDecode.
<|end_dependencies|>
