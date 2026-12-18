Crypto HXI Coprocessor (Marian Zvk wrapper)
===========================================

.. |caracal| replace:: Caracal
.. |unit| replace:: ``crypto_unit``

.. _crypto-scope:

Scope and fixed decisions
-------------------------

This chapter specifies ``tt_crypto_cii_wrapper_top``, the hand-written SystemVerilog coprocessor that
puts the Marian vector-crypto functional unit (|unit|, Ara-derived) behind a TT-CII port, so that it can
serve as HXI coprocessor #1 (:doc:`cii` for the protocol and the host side). The wrapper replaces what the
Ara sequencer, lane sequencer, operand requester and VRF did for the unit. The vendored unit RTL stays
textually unmodified except for one documented patch (:ref:`crypto-vendor`).

Marian's |unit| executes exactly the ops of Zvkned, Zvknha/b, Zvksh, Zvksed and Zvkg. The Zvkb bit-manip
ops (``vandn``, ``vrol``, ``vror``, ``vbrev8``, ``vrev8``) are **not** in |unit| (Marian runs them in the Ara
lane ALU). They are specified as a separate optional milestone **M2** (:ref:`crypto-m2`); everything else in
this chapter is **M1**.

.. list-table::
   :header-rows: 1
   :widths: 6 94

   * - Id
     - Decision
   * - D1
     - Trimmed packages are vendored into ``src/main/sv/v4/crypto/``. One ``crypto_pkg`` replaces
       ``ara_pkg``, ``rvv_pkg`` and ``riscv_pkg`` (A0.1). ``common_cells`` is already in ``crypto/cells/``.
   * - D2
     - The |caracal| VRF is natural layout. The wrapper converts natural <-> Ara lane layout per 32 B beat,
       so the vendored RTL is unmodified (:ref:`crypto-lanes`).
   * - D3
     - The LMUL=8 byte-counter overflow is fixed by widening six counters (four declaration lines) by one bit, in a separate patch
       file applied over the vendored copy.
   * - D4
     - At most **4** crypto ops are in flight (the |unit| PE FIFO depth, ``CryptoInsnQueueDepth``). The unit's
       request push is edge-triggered and silently drops when full, so the wrapper never pushes without a
       free credit (:ref:`crypto-exec`).
   * - D5
     - The wrapper tracks the final VRF write itself; ``vinsn_done`` (which can pulse before the last grant)
       is used only by an assertion. ``final_gnt_i`` and ``pe_vinsn_running_i`` are tied off.
   * - D6
     - ``vl`` or ``vstart`` that is not a multiple of EGS is architecturally undefined. The wrapper floors
       both to a multiple of EGS and never hangs (:ref:`crypto-decode`).

Two facts about the CII drive the whole design and are easy to miss:

* **The Writeback beat has no byte enables.** A beat carries 256 b and one ``wb_wr_en``. Because the host
  renames ``vd`` to a fresh physical group, every member of the destination group must be written
  with fully formed data, or the unwritten bytes are garbage. The wrapper therefore writes **all** ``EMUL`` members of
  ``vd``, merging the old ``vd`` (the ``STALE_VD`` slot) under the unit's byte strobes
  (:ref:`crypto-wb`).
* **The unit reads ``vd`` as a source** for most ops. ``vd`` is renamed, so ``vd == vs2`` or ``vd == vs1``
  is harmless: each source slot names its own physical group.

.. _crypto-hier:

Module hierarchy and file list
------------------------------

.. code-block:: text

   tt_crypto_cii_wrapper_top                      (src/main/sv/v4/crypto/)
   |- u_iss_fifo, u_dat_fifo   tt_cii_fifo        (tt-cii/src, depth CII_N_ISS/DAT_CREDITS = 16)
   |- u_dec                    tt_crypto_decode   (comb: insn + vtype/vl/vstart -> cry_ctl_t)
   |- u_req                    tt_crypto_req_seq  (S_REQ: request program, ordering FIFO, credits)
   |- u_steer                  tt_crypto_steer    (S_DRAIN: dat beat register, lane perm, delivery)
   |- u_push                   tt_crypto_pe_push  (S_EX: pe_req pulse generator, in-flight credit)
   |- u_unit                   crypto_unit        (vendored Marian, NrLanes=4)
   |    |- operand_collector, execution_units, write_back
   |    '- aes, gcm, sha, sm3, sm4  (+ ip/ leaf cores, cells/)
   |- u_ring                   tt_crypto_oldvd_ring (old-vd member FIFO, depth 4 x 256 b)
   |- u_rbuf                   tt_crypto_rbuf     (result beat capture + lane->natural)
   '- u_wb                     tt_crypto_wb_seq   (S_WB: member walk, merge, wb output register)
   M2 only:  u_zvkb           tt_crypto_zvkb_alu (:ref:`crypto-m2`)

Files, all under ``generators/boom/src/main/sv/v4/crypto/`` (the plan's ``vpu/tt_crypto_cii_wrapper_top.sv``
path is superseded by this directory so the vendored tree and the wrapper stay together):

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - File
     - Content
   * - ``pkg/crypto_pkg.sv``
     - Trimmed package (A0.1 section 2): ELEN=64, VLEN=256, ``NrVInsn=4`` (not 8), ``CryptoInsnQueueDepth=4``,
       ``NR_LANES`` constant 4, ``vew_e``, ``vtype_t``, ``ara_op_e`` (21 crypto ops, order fixed),
       ``pe_req_t`` {id, vfu, op, vs1, vs2, vd, scalar_op, vl, vstart, vtype}, ``pe_resp_t``,
       ``pe_crypto_req_t``, ``operand_buff_t``, byte-count types, ``shuffle_index`` for NrLanes=4,
       ``vaddr``. Also the wrapper-only types ``cry_ctl_t``, ``cry_ord_t``.
   * - ``crypto_unit.sv`` ``operand_collector.sv`` ``execution_units.sv`` ``write_back.sv``
     - Vendored; ``import ara_pkg::*``/``rvv_pkg::`` replaced by ``crypto_pkg`` (one-line sed edits), unused
       ``cf_math_pkg`` import removed.
   * - ``aes.sv gcm.sv sha.sv sm3.sv sm4.sv`` and ``ip/{aes,gcm,sha2,sm3,sm4}/``
     - Vendored verbatim apart from the package import.
   * - ``cells/{fifo_v3,fall_through_register,fifo_v2}.sv``
     - Already present (``cells/SOURCE.txt``).
   * - ``patches/0001-widen-byte-counters.patch``
     - D3. Applied by the file list, not hand-edited into the vendored copy.
   * - ``tt_crypto_cii_wrapper_top.sv``
     - Top; owns the op table, the slot allocator and the stage registers.
   * - ``tt_crypto_decode.sv`` ``tt_crypto_req_seq.sv`` ``tt_crypto_steer.sv`` ``tt_crypto_pe_push.sv``
       ``tt_crypto_oldvd_ring.sv`` ``tt_crypto_rbuf.sv`` ``tt_crypto_wb_seq.sv``
     - M1 wrapper sub-blocks.
   * - ``tt_crypto_lane_perm.svh``
     - ``nat2lane`` / ``lane2nat`` functions (:ref:`crypto-lanes`), shared by steer and rbuf.
   * - ``tt_crypto_zvkb_alu.sv``
     - M2 only.
   * - ``lint_crypto_cii.sh``
     - Sibling of ``vpu/lint_vpu_cii.sh``.

.. _crypto-ports:

Ports of ``tt_crypto_cii_wrapper_top``
--------------------------------------

The port list is identical to ``tt_vpu_cii_wrapper_top``. The coprocessor is reached through its own
flattening shim, the distinct SV node ``tt_cii_host_wrap_crypto`` (:ref:`crypto-shim`), **not** through a
generate inside ``tt_cii_host_wrap``. The CII contract is ``tt_cii_caracal_pkg.svh`` (:ref:`cii-interface`).

.. code-block:: systemverilog

   module tt_crypto_cii_wrapper_top
     import tt_cii_caracal_pkg::*;
   #(
     parameter VLEN       = 256,        // elaboration error unless == CII_VLEN
     parameter bit ENABLE_ZVKB = 1'b0,  // M2; driven by hxi1Zvkb. 0 => a Zvkb op is an error (copy of old vd)
     parameter int RING_DEPTH  = 4      // old-vd ring; >= 2 for full rate, >= 1 for liveness
   ) (
     input  logic clk,
     input  logic reset_n,              // async active low, as the VPU wrapper
     tt_cii_interface.coprocessor cii_intf,
     output logic              debug_wb_vec_valid,   // = a VEC writeback beat with wb_wr_en
     output logic [VLEN*8-1:0] debug_wb_vec_wdata,   // {0, wb_data} (member in the low 256 b)
     output logic [7:0]        debug_wb_vec_wmask    // 8'h01, same convention as the VPU wrapper
   );

The CII channel use is (``cii_intf`` keeps the package's four-lane types, only three lanes are live): Issue ``iss_data[0]`` (``NUM_INST_ISSUE=1``), Src-Request ``req_data[2:0]`` (**three**
lanes, the width of port 1: R9-R11; ``req_data[3]`` is driven ``CII_SRC_NONE`` and the shim ties it off), Src-Data
``dat_data[2:0]`` (lane ``i`` answers request lane ``i``; ``dat_data[3]`` is ignored), Writeback ``wb_data[0]`` (``NUM_DST_WB=1``). ``dst_kind`` is
always ``CII_DST_VEC``; ``vxsat`` and ``fflags`` are always 0; ``instr_src_valid`` (reuse hint) is ignored.

.. _crypto-shim:

Host shim ``tt_cii_host_wrap_crypto``
-------------------------------------

As in :doc:`hxi2`, port 1 is a **separate** flattening wrapper, a sibling of ``tt_cii_host_wrap``, which is left
textually unchanged. It binds the same flat host channel bundle, instantiates the ``tt_cii`` credit relay and
``tt_crypto_cii_wrapper_top`` (``ENABLE_ZVKB`` taken from the BlackBox parameter, which Chisel drives from
``hxi1Zvkb``), drives Src-Request lane 3 to zero, and takes ``core_reset`` (active high, un-inverted) exactly as
port 0. Its source is the nlhdl node ``tt_cii_host_wrap_crypto`` (owned by hxi2); this chapter owns only the
wrapper behind it. The build file list for the second BlackBox repeats the shared ``tt-cii/src`` files by path;
the resource list is shared with port 0 through one helper so Chisel emits each file once.

.. _crypto-pipe:

Pipeline: stages, state and handshakes
--------------------------------------

The six-stage shape of ``tt_vpu_cii_wrapper_pipelined_top`` is kept (same stage names, same
``<PROD>_<CONS>_valid`` / ``<CONS>_<PROD>_ready`` convention), because the crypto datapath is the same
shape: pull operands, stage them, execute, drain results. There is **no second decoder instance** and no
replay: |unit| has no instruction replay, so S_DEC is a pure combinational decode registered into a ``d_*``
register and nothing downstream looks at a decoder output again.

.. list-table::
   :header-rows: 1
   :widths: 12 22 66

   * - Stage
     - Registers
     - Work
   * - **S_FETCH**
     - ``f_valid, f_op{tag,instr}``
     - Pop one issue beat from ``u_iss_fifo`` whenever ``f`` is free or being consumed (1 op/cycle). Return
       one issue credit per pop (``iss_credit = fetch_iss_pop``).
   * - **S_DEC**
     - ``d_valid, d_ctl``
     - ``tt_crypto_decode`` (:ref:`crypto-decode`): op class, ``pe_req`` fields, member range, request-program
       parameters. Fires into S_REQ only when a **slot** is free (``inflight < 4``); on fire it allocates
       slot ``s = alloc_ptr++`` (2 bit, circular) and writes the **op table** entry ``otab[s]``.
   * - **S_REQ**
     - ``q_valid, q_slot, q_phase, q_j``
     - Walks the request program (:ref:`crypto-pull`), one Src-Request beat per cycle while
       ``req_credit_cnt != 0`` and ``outstanding < 16``. At the cycle S_REQ accepts the op, it also enqueues
       the slot on the push queue (non-bypass ops only).
   * - **S_DRAIN**
     - ``dq_valid, dq_data[4], dq_pend[4], dq_meta``
     - Pops one Src-Data beat per cycle in request order, pairs it with the head of the ordering FIFO and
       delivers each lane to the unit operand port and/or the old-vd ring (:ref:`crypto-steer`).
   * - **S_EX**
     - ``u_push``, ``u_unit``
     - Pulses ``pe_req`` once per op (:ref:`crypto-exec`); the unit collects, executes and forms write beats.
   * - **S_WB**
     - ``rb_*``, ring, ``wbo_*``
     - Captures unit write beats, merges with old vd, emits Writeback beats in member order
       (:ref:`crypto-wb`).

**Op table.** Four entries, indexed by slot, written at S_DEC fire, read by S_REQ, S_DRAIN, S_WB, freed when the
slot's ``last`` Writeback beat is emitted. Fields: ``tag, kind, op, vd, vsew, vs_form, uses_vd_src, EM, M0, M1,
bypass, unk, done``. The slot number doubles as the unit's instruction ``id`` (``NrVInsn=4``), so ``id < 4``
is structural.

**Why this is simpler than the VPU wrapper.** The VPU wrapper stages whole operand sets because ``tt_vec``
reads them combinationally at iterate addresses. |unit| instead consumes operands as a **beat stream with
its own one-entry input register per lane and operand** (``fall_through_register``), so the wrapper needs no
operand staging buffers: S_DRAIN delivers straight into the unit's input registers.

.. _crypto-decode:

Decode: instruction to ``pe_req_t``
-----------------------------------

All fields come from the Issue packet: ``insn``, ``vtype{vsew,vlmul,...}``, ``vl``, ``vstart`` (``CII_VL_W=9``
bits each). The host has already trapped illegal encodings (``VCryptoDecode``); the wrapper re-decodes anyway
and degrades safely.

**Recognition.** A crypto op is recognised iff ``insn[6:0]==7'h77``, ``insn[14:12]==3'b010`` and
``insn[25]==1`` (``vm``). Fields: ``vd=insn[11:7]``, ``vs2=insn[24:20]``, ``vs1=insn[19:15]`` (a real
register, a selector, or a 5-bit uimm), ``funct6=insn[31:26]``.

.. list-table::
   :header-rows: 1
   :widths: 17 11 11 14 8 10 29

   * - Insn
     - funct6
     - vs1 field
     - ``ara_op_e``
     - EGS
     - SEW
     - Notes
   * - vaesdm.vv / vaesdf.vv
     - 101000
     - 00000 / 00001
     - VAESDM_VV / VAESDF_VV
     - 4
     - 32
     -
   * - vaesem.vv / vaesef.vv
     - 101000
     - 00010 / 00011
     - VAESEM_VV / VAESEF_VV
     - 4
     - 32
     -
   * - vaesdm.vs / vaesdf.vs
     - 101001
     - 00000 / 00001
     - VAESDM_VS / VAESDF_VS
     - 4
     - 32
     - ``.vs``: vs2 is one register, EG 0 reused
   * - vaesem.vs / vaesef.vs
     - 101001
     - 00010 / 00011
     - VAESEM_VS / VAESEF_VS
     - 4
     - 32
     - ``.vs``
   * - vaesz.vs
     - 101001
     - 00111
     - VAESZ_VS
     - 4
     - 32
     - ``.vs``
   * - vgmul.vv
     - 101000
     - 10001
     - VGMUL
     - 4
     - 32
     -
   * - vaeskf1.vi
     - 100010
     - uimm
     - VAESK1
     - 4
     - 32
     - no vd source
   * - vaeskf2.vi
     - 101010
     - uimm
     - VAESK2
     - 4
     - 32
     - vd + vs2
   * - vghsh.vv
     - 101100
     - vs1 reg
     - VGHSH
     - 4
     - 32
     - vs2, vd, vs1
   * - vsha2ms/ch/cl.vv
     - 101101 / 101110 / 101111
     - vs1 reg
     - VSHA2MS / VSHA2CH / VSHA2CL
     - 4
     - 32 or 64
     - vs2, vd, vs1; EG = 16 B at SEW32, 32 B at SEW64
   * - vsm3me.vv
     - 100000
     - vs1 reg
     - VSM3ME
     - 8
     - 32
     - vs2 + vs1, no vd source
   * - vsm3c.vi
     - 101011
     - uimm
     - VSM3C
     - 8
     - 32
     - vs2 + vd
   * - vsm4k.vi
     - 100001
     - uimm
     - VSM4K
     - 4
     - 32
     - vs2 only
   * - vsm4r.vv
     - 101000
     - 10000
     - VSM4R_VV
     - 4
     - 32
     - vs2 + vd
   * - vsm4r.vs
     - 101001
     - 10000
     - VSM4R_VS
     - 4
     - 32
     - ``.vs``

Any ``(funct6, vs1)`` not in the table, ``funct3!=010`` or ``vm==0`` is **unrecognized** (``unk``).

**``pe_req_t`` field map** (the unit reads only these; everything else in ``ara_pkg::pe_req_t`` is dropped
from ``crypto_pkg::pe_req_t``):

.. list-table::
   :header-rows: 1
   :widths: 16 84

   * - Field
     - Value
   * - ``vfu``
     - Constant ``VFU_CryptoUnit`` (the unit's push filter; kept so the unit is unmodified).
   * - ``id``
     - The slot number (2 bit).
   * - ``op``
     - Table above. The enum **order** is fixed (A0.1): ``VAESK1, VAESK2, VAESDF_VV, VAESDM_VV, VAESEF_VV,
       VAESEM_VV, VAESDF_VS, VAESDM_VS, VAESEF_VS, VAESEM_VS, VAESZ_VS, VGMUL, VGHSH, VSHA2CH, VSHA2CL,
       VSHA2MS, VSM4K, VSM4R_VV, VSM4R_VS, VSM3ME, VSM3C``; the unit's range tests (``[VAESK1:VSM4R_VS]``
       etc.) depend on it.
   * - ``vd, vs2, vs1``
     - ``insn[11:7], insn[24:20], insn[19:15]`` (5 b). The unit uses them only through ``vaddr(vd)``.
   * - ``scalar_op``
     - ``{3'b0, insn[19:15]}`` zero-extended (low 8 b are read: AES round number, SM4 round-key group, SM3
       round pair). No X-register is read.
   * - ``vtype``
     - ``{vill=0, vma=0, vta=0, vsew, vlmul}`` from the Issue packet. Only ``vsew`` is read by the unit.
   * - ``vstart``
     - ``vstart_f = vstart & ~(EGS-1)`` (floor).
   * - ``vl``
     - **The remaining count** ``nelem = vl_f - vstart_f`` with ``vl_f = vl & ~(EGS-1)``; **not** ``vl``.
       Marian derives ``eg_len = vl >> 2`` (``>> 3`` for SM3) and never subtracts ``vstart``, so passing the
       architectural ``vl`` with ``vstart != 0`` would make the unit run ``vstart/EGS`` element groups past
       ``vl``. The unit's write address does use ``vstart``, so both fields are passed.

**Derived quantities** (decode, one cycle): ``argB = EGS << vsew`` bytes per element group (16 B or 32 B);
``eg_len = nelem / EGS``; ``EM = vlmul[2] ? 1 : 1 << vlmul[1:0]`` (fractional LMUL is one register);
``b0 = vstart_f << vsew``; if ``eg_len != 0``: ``M0 = b0 >> 5``, ``M1 = (b0 + eg_len*argB - 1) >> 5``,
``nb = M1 - M0 + 1`` (beats per streamed operand; 32 B = one register = one member at VLEN=256).

**Degenerate cases (all deterministic, none hang).**

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Condition
     - Behaviour
   * - ``eg_len == 0`` (``vl < EGS``, ``vl <= vstart``, ``vl == 0``, ``vl``/``vstart`` not a multiple of EGS
       and floored to nothing)
     - **Bypass**: not pushed to the unit. Every member of ``vd`` is written with the old ``vd`` (pure copy).
   * - ``vsew`` illegal for the op (not 32; SHA-2 accepts 32 or 64), or ``argB == 32`` with fractional LMUL,
       or ``M1 >= EM`` (``vl`` larger than the group)
     - Same as bypass (copy of old ``vd``).
   * - Unrecognized (``unk``), including a Zvkb op with ``ENABLE_ZVKB=0``
     - Same as bypass: the full member set of ``vd`` is written with old-``vd`` data and ``last`` on the final
       beat, which is the host contract for any completion (:doc:`hxi2`). Unreachable from a correct host (illegal
       encodings trap at decode); a simulation ``$error`` fires when it happens, so it is never silent.
   * - ``vl``/``vstart`` not multiple of EGS
     - Floored as above; the elements in the dropped partial group keep their old values (tail/prefix undisturbed).

.. _crypto-pull:

Operand pull plan
-----------------

The coprocessor decides what to pull (:ref:`cii-operands`). Sources are named by slot and member
(``op_offset``); member ``k`` of a group is register ``reg+k`` and holds elements ``k*(32>>vsew)`` upward in
natural layout.

**Which streams each op needs.**

.. list-table::
   :header-rows: 1
   :widths: 40 15 15 15 15

   * - Op
     - VS2 (op_id 2)
     - VS1 (op_id 1)
     - old vd (op_id 6, ``STALE_VD``)
     - vd to unit?
   * - VAES{DF,DM,EF,EM}_VV, VGMUL, VSM4R_VV, VAESK2, VSM3C
     - nb beats
     - no
     - members 0..EM-1
     - yes
   * - VAES*_VS, VAESZ_VS, VSM4R_VS
     - **1 beat**, member 0
     - no
     - members 0..EM-1
     - yes
   * - VGHSH, VSHA2CH/CL/MS
     - nb beats
     - nb beats
     - members 0..EM-1
     - yes
   * - VSM3ME
     - nb beats
     - nb beats
     - members 0..EM-1
     - **no** (merge only)
   * - VAESK1, VSM4K
     - nb beats
     - no
     - members 0..EM-1
     - **no** (merge only)

``STALE_VD`` is used for ``vd`` (not ``VS3``): the old destination for merging is architecturally the stale
group, and ``VS3`` equals it only for ops that encode a third source. It is always pulled for **every**
member ``0..EM-1`` of the group, because every member is written back (:ref:`crypto-wb`). For ops that read
``vd`` as a source, the **same pulled beat** feeds the unit's ``vd`` operand (members ``M0..M1``) and the
ring (all members); nothing is pulled twice.

**Request program.** One Src-Request beat per cycle. Port 1 has **three** request lanes (the host serves any slot on any of them; unused lanes and lane 3 carry
``CII_SRC_NONE``). Per op, three phases in ascending member order:

#. **Phase A, leading copy members** ``0..M0-1``: only ``STALE_VD`` pulls, **three members per beat**, lane
   ``i`` = member ``base+i`` (ascending lane order, ``i`` = 0..2). Empty for ``vstart < 8`` elements at SEW32.
#. **Phase B, touched members** ``j = 0..nb-1``: one beat per ``j`` with lane 0 = ``VS2`` member ``M0+j``
   (``.vs``: only ``j==0``, member 0; ``NONE`` after), lane 1 = ``STALE_VD`` member ``M0+j``, lane 2 = ``VS1``
   member ``M0+j`` (``NONE`` if the op has no ``vs1``). Phase B therefore uses exactly the three lanes of port 1.
#. **Phase C, trailing copy members** ``M1+1..EM-1``: as phase A.

Bypass ops are phase A over ``0..EM-1``. Request ``tag`` is always the op's tag.

**Ordering FIFO.** The host answers in request order, one Src-Data beat per Src-Request beat with lane ``i`` (0..2)
answering request lane ``i`` (``NONE`` lanes carry don't-care data), the contract the VPU wrapper already
relies on. For every request beat sent, S_REQ pushes one ``cry_ord_t`` (depth 16): ``slot`` (2 b) and,
per lane (3 lanes), ``kind`` in {NONE, VS2, VS1, VDM} and ``to_unit`` (1 b; set only on phase-B VDM lanes of ops with
``uses_vd_src``).

**Outstanding bound.** S_REQ stalls while ``outstanding == 16``, where ``outstanding`` counts request beats
sent whose Src-Data beat has not been fully delivered by S_DRAIN. This guarantees the Src-Data FIFO (16)
cannot fill, so the host never waits on a data credit, and bounds the ordering FIFO.

**Liveness invariant I1.** The request order is a topological order of consumption: every consumer (unit
collector, ring, write-back walk) needs only data from request beats at or before the one it consumes.
Therefore delivering data in request order, with per-lane independent delivery inside a beat, can never
deadlock: the head beat is always deliverable once its own predecessors (all older, all already consumed
or consumable) have drained. Checked for: (1) the three unit streams, whose collector advances beat ``j`` of
every stream using only beats ``<= j``; (2) the ring, whose entry ``m`` is popped by write-back of member ``m``,
which needs the unit result for ``m`` (beats ``<= m``) and ring entry ``m``; (3) ``.vs``, whose single VS2
beat is first; (4) cross-op, since op ``N+1``'s beats follow all of op ``N``'s in request order.

.. _crypto-lanes:

Lane slicing and reassembly
---------------------------

|unit| wants 4 lanes x 64 b per 32 B beat in the Ara layout with SLEN=64 (``shuffle_index``, NrLanes=4). With
VLEN=256 a 32 B beat is exactly one register, so the conversion is a **fixed per-SEW wire permutation**:

.. list-table::
   :header-rows: 1
   :widths: 14 86

   * - SEW
     - ``nat2lane`` (natural 256 b ``n`` -> ``lane[l]``, l=0..3); ``lane2nat`` is the inverse
   * - 32
     - ``lane[l] = { n[32*(l+4) +: 32], n[32*l +: 32] }`` (element ``l`` low, element ``l+4`` high)
   * - 64
     - ``lane[l] = n[64*l +: 64]`` (identity)

(Verified against the 4-lane SEW32 table in ``ara_pkg.sv``: natural bytes 0-3 -> shuffled 0-3, 4-7 -> 8-11,
8-11 -> 16-19, 12-15 -> 24-27, 16-19 -> 4-7, 20-23 -> 12-15, 24-27 -> 20-23, 28-31 -> 28-31.) No other SEW
reaches the unit (decode guarantees it). The SEW used is that of the **beat's own op** (``otab[slot].vsew``),
which is also the SEW the collector and write-back use when that op is current, so staging a younger op's beat
while an older op executes is safe.

**Element-group alignment.** An EG never straddles a beat: 16 B EGs (SEW32, EGS4) are the low/high half of a
beat; 32 B EGs (SHA-2 SEW64, SM3) are a whole beat. ``vstart_f`` is a multiple of EGS, so the first beat's
offset is 0 or 16 B; the collector skips to it itself (``vstart_byte``), so the wrapper only chooses the first
member (``M0``) and always delivers whole beats. The write-back similarly forms its strobes from ``vstart``.

**``.vs`` operand.** The collector reads the single EG of ``vs2`` at byte ``vstart_byte`` of the one beat,
which is wrong for ``vstart_f == 4`` (byte 16: it would read EG 1). The wrapper therefore delivers, for
``.vs`` ops only, the beat ``{EG0, EG0}`` (low 128 b copied into the high half) before ``nat2lane``. For
``vstart_f`` 0 or 4 both halves equal EG 0, so the unit reads EG 0 as RVV requires.

**Result direction.** The unit emits ``wdata`` lane-shuffled with a per-lane byte strobe. ``tt_crypto_rbuf``
applies ``lane2nat`` to ``wdata`` and to ``be`` (same permutation on 32 strobe bits). Member index =
``crypto_result_addr - vd`` where the address is ``vaddr(vd) + member`` (one address unit is one register at
VLEN=256; ``vaddr_t`` is 6 bits so ``vd + member`` does not wrap).

.. _crypto-steer:

S_DRAIN: delivering Src-Data
----------------------------

``u_dat_fifo`` pop data is registered (valid the cycle after ``pop``). S_DRAIN:

#. Pops a Src-Data beat when ``dq`` is free (or finishing this cycle) and the ordering FIFO is non-empty;
   pops the matching ``cry_ord_t`` in the same cycle; loads ``dq_data[3]``, ``dq_pend[i] = (kind[i] != NONE)``,
   ``dq_meta``. Returns one ``dat_credit`` per pop.
#. Delivers lanes **independently**, at most one lane per target per cycle, clearing ``dq_pend[i]``:

   * ``VS2`` lane: onto unit operand 0 (vs2) when ``crypto_operand_ready_o[0][0]`` (all four lanes' ready
     are identical, the registers fill together).
   * ``VS1`` lane: unit operand 2 (vs1).
   * ``VDM`` lane: **atomically** into the ring (needs a free ring entry) and, when ``to_unit``, onto unit
     operand 1 (vd). Delivered only when every target is ready.

   Delivery to a unit operand presents ``crypto_operand_valid_i[l][k]=1`` on all four lanes with
   ``crypto_operand_i[l][k] = nat2lane(vsew, data)[l]`` and holds it until ready. (Beats are consumed whole by
   the collector; the unit's ``ready`` rises when it has taken the beat.)
#. ``outstanding`` decrements when ``dq_pend`` clears.

The three unit operands are independent one-entry registers, so a VS2 beat of the next member never waits for
VS1 of the current one; the per-beat lane order of the request program together with I1 is what keeps this
free of cross-stream deadlock.

.. _crypto-exec:

S_EX: pushing ops into the unit and in-flight limit
---------------------------------------------------

**Credit.** ``inflight`` (0..4) increments when S_DEC allocates a slot and decrements when the slot's ``last``
Writeback beat is emitted (so on the real completion, not on ``vinsn_done``). S_DEC stalls at 4. Since the PE
FIFO pops no later than completion, occupancy is always ``<= inflight - 1`` at a push, hence ``pe_req_ready_o``
is high at every push (asserted in simulation).

**Push protocol.** The unit pushes on a rising edge of ``pe_req_valid_i`` (or an ``id`` change while valid
stays high), only if ``vfu == VFU_CryptoUnit``. ``tt_crypto_pe_push`` keeps a push queue of slots
(non-bypass ops, in slot order) and drives ``pe_req_valid_i`` **high for exactly one cycle and then low for at
least one cycle** per op, so the rise detector always sees a 0->1 edge and no two ops ever share a high period.
Maximum push rate is therefore one per two cycles, well above the unit's op rate. ``pe_req_i`` is the
``pe_req_t`` of :ref:`crypto-decode` read from ``otab``.

**Tie-offs.** ``pe_vinsn_running_i = '0``, ``crypto_result_final_gnt_i = '0``.

**Completion.** An op is complete when its ``last`` Writeback beat leaves; this is strictly after the unit's
final ``result_req`` was granted (the beat is built from it). ``vinsn_done`` is only checked: when it pulses
for slot ``s``, ``otab[s]`` must be live (assertion).

**Unit operand ready/valid.** The collector only consumes operands of the *current* op's active streams and
ignores the others, so a younger op's beat sitting in an operand register is inert until its op is current.

.. _crypto-wb:

S_WB: writeback beat formation
------------------------------

**Result capture (``tt_crypto_rbuf``).** One entry. ``crypto_result_gnt_i[*] = !rb_valid`` (all lanes). On
``crypto_result_req_o[0] && gnt`` it captures ``{nat_data = lane2nat(wdata), nat_be = lane2nat(be),
slot = result_id, member = addr - vd}`` and sets ``rb_valid``. The unit holds ``req`` until granted, so
nothing is lost while ``rb`` is full.

**Old-vd ring (``tt_crypto_oldvd_ring``).** ``RING_DEPTH`` natural 256 b entries in request order, one entry per
member ``0..EM-1`` of every non-unk op, written by S_DRAIN (``VDM`` lanes), read by S_WB. Liveness only needs
depth 1; depth 4 lets the next member's old-vd arrive while the current result forms.

**Walk (``tt_crypto_wb_seq``).** It processes ops strictly in slot order. For the head op it walks member
``m = 0..EM-1``:

* ``m`` in ``[M0, M1]`` and not bypass: wait for ``rb_valid`` (assert ``rb.slot == head`` and
  ``rb.member == m``) **and** ring head valid; ``wb_data[b] = rb.be[b] ? rb.data[b] : ring.data[b]`` per byte.
  Pop both.
* otherwise (leading/trailing member, or any member of a bypass op): wait for ring head valid;
  ``wb_data = ring.data`` (copy). Pop it.

Every member beat is ``{inst_tag = tag, wb_dst_offset = m, wb_wr_en = 1, wb_status = {last = (m == EM-1),
dst_kind = VEC, vxsat = 0, fflags = 0}}``; the host places member ``m`` into ``pvdest_grp(m)`` and completes
the ROB on ``last``. The beat is loaded into an output register ``wbo`` (so ``wb_valid`` and ``wb_data``
are flop outputs) only when ``wb_credit_cnt != 0``; the counter follows the template (reset to full,
``-1`` per beat, ``+1`` per ``wb_credit``, capped). The ``unk`` op is a bypass copy, see
:ref:`crypto-decode`.

**Tail/prefix semantics.** Bytes the unit did not write (first beat below ``vstart``, last beat above ``vl``,
all members outside ``[M0,M1]``) keep their old values via the ring. This implements tail- and
prefix-undisturbed for any ``vta`` (agnostic permits undisturbed), so no ``vta``/``vma`` logic exists.
``wb_status`` flags are zero.

.. _crypto-credits:

Credit sizing for the four channels
-----------------------------------

.. list-table::
   :header-rows: 1
   :widths: 14 14 72

   * - Channel
     - Size
     - Sizing and rule
   * - Issue
     - 16
     - ``u_iss_fifo`` depth ``CII_N_ISS_CREDITS``; the host cannot exceed 16 tags. Of those, up to 4 sit in
       slots and 2 in ``f``/``d``; the rest wait in the FIFO. One credit returned per pop.
   * - Src-Request
     - 16
     - ``req_credit_cnt`` resets to 16, ``-1`` per request beat (the three lanes are one beat), ``+1`` per
       ``req_credit``, capped (the template's logic). Sustained 1 beat/cycle needs only
       ``credits >= round-trip`` cycles (about 4).
   * - Src-Data
     - 16
     - ``u_dat_fifo`` depth 16. The outstanding bound (16) makes overflow impossible; one ``dat_credit`` per pop.
   * - Writeback
     - 16
     - ``wb_credit_cnt`` as above. Max burst for one op is ``EM <= 8`` beats, so an op never needs more than
       half the credits; a stall only back-pressures S_WB, and the host pops Writeback unconditionally
       (:ref:`cii-writeback`), so credits always return.

.. _crypto-kill:

Reset, kill and flush
---------------------

* **Reset.** ``reset_n`` is asynchronous active low. All FIFOs, ``inflight``, ``alloc_ptr``, the op table valids,
  ``outstanding``, ``rb_valid``, the ring, ``wbo`` and ``dq`` clear; ``req_credit_cnt`` and ``wb_credit_cnt``
  reset to **full** (16) (a reset to 0 would silently deadlock). ``crypto_unit`` gets ``rst_ni = reset_n``. The
  host resets all four channels together with the core, so no in-flight state survives.
* **Flush / branch kill.** The wrapper has **no kill input** (the CII has no kill line). It follows the
  drain-and-discard contract (:ref:`cii-kill-contract`): a killed tag is an ordinary tag to the wrapper.

  * Every Src-Request is still answered by the host (dummy data for a killed tag). The wrapper therefore
    pulls, delivers, executes and writes back a killed op exactly like a live one, including the ``last``
    beat. The host pops the beats and suppresses all four effects.
  * Nothing in |unit| or the wrapper has data-dependent control flow (verified by inspection of the
    collector, execution units and write-back: sequencing depends only on op, ``vl``, ``vstart`` and
    handshakes), so don't-care data cannot hang, deadlock or change timing. X on a killed op's dummy data is
    not read by any control path.
  * A flush may leave up to four junk ops draining; the 4-op credit means later ops stall behind them for
    at most the drain time of those ops (bounded, no hang).
  * The wrapper never drops a request, a data beat or a ``last`` beat, which is what the host's tag lifetime
    rule requires.

.. _crypto-vendor:

Vendoring and the counter patch
-------------------------------

``crypto_pkg`` is the only package. ``NrVInsn = 4`` (id width 2) replaces Ara's 8, and ``MAXVL = VLEN = 256``.

**Patch 0001 (D3).** The byte counters are ``logic [$clog2(MAXVL)-1:0]`` (8 bit at VLEN=256), but the maximum
total at LMUL=8 is ``VLEN`` bytes = 256, which wraps to 0 (the request completes with nothing done or never
completes). The patch widens to ``$clog2(MAXVL)+1`` exactly these four declaration lines (six signals):

* ``operand_collector.sv``: ``operand_bytes_total_s``; ``operand_bytes_read_d`` and ``operand_bytes_read_q``
  (per operand, in the generate block).
* ``write_back.sv``: ``result_bytes_total_s``; ``result_bytes_written_d`` and ``result_bytes_written_q``.

(The ``_d``/``_q`` pairs share a line.) ``eg_len_t`` is already wide
enough. The patch is a unified diff against the vendored files, applied by the build file list; it is the
only functional edit. The ``$fatal`` SVA blocks in ``operand_collector`` and ``execution_units`` are kept
and wrapped in a ``CRYPTO_ASSERTS`` define (on in the TB, off in the core build).

.. _crypto-perf:

Performance expectations
------------------------

Estimates for planning, to be replaced by measurement in the standalone TB.

* **Steady state.** About 2 cycles per element group in the unit (collector fill, execute, write buffer).
  At SEW32 EGS4 a 32 B register is 2 EGs, so about 4-5 cycles per register of work; GCM ``vghsh``/``vgmul``
  complete in one execute cycle (the multiplier is combinational), so they behave like the others.
* **Latency of one LMUL=1 op** (issue to ``last``): about 20 cycles, dominated by the host: relay FIFO,
  VRF read, relay back (about 6-8), plus 3 cycles S_FETCH..S_REQ, 1-2 delivery, 4-5 execute, 2-3 result
  capture and ``wbo``.
* **Dependent chains** (AES rounds: ``vaesem`` round ``k`` reads ``vd`` from round ``k-1``): each round pays the
  full issue -> pull -> compute -> Writeback -> wakeup loop, so about 25-30 cycles per round at LMUL=1. There
  is no source reuse on this port.
* **Throughput limit** is 4 ops in flight and the 1 Writeback beat/cycle port. Independent ops pipeline:
  request pulls of op ``N+1`` overlap execution of op ``N``.
* **Overhead of merging.** One extra ``STALE_VD`` member pull per member for ops without a vd source
  (``vaeskf1``, ``vsm3me``, ``vsm4k``) and for non-touched members. An optional later optimisation skips the pull
  for members fully overwritten, off by default (the host already waits on the stale group for these ops,
  so the cost is only read bandwidth).

.. _crypto-m2:

Milestone M2: Zvkb bit-manip in the wrapper
-------------------------------------------

Out of scope for M1. Parameter ``ENABLE_ZVKB`` is driven from the host parameter ``hxi1Zvkb`` (default false,
:doc:`hxi2`), and the two must agree (the shim asserts it at elaboration). With ``hxi1Zvkb`` false the host
makes every Zvkb encoding **illegal at decode**, so the op never reaches this port. If one does reach a wrapper
with ``ENABLE_ZVKB=0`` anyway, the wrapper never executes it as garbage: it takes the ``unk`` path (copy of old
``vd``, :ref:`crypto-decode`) and a simulation ``$error`` fires. Masked (``vm=0``) Zvkb forms stay illegal
(an owner-signed limitation recorded in the ISA string and the test plan).

**Ops** (OP-V ``insn[6:0]==7'h57``; ``vm==1`` required):

.. list-table::
   :header-rows: 1
   :widths: 22 18 18 42

   * - Insn
     - funct3 / funct6
     - vs1 field
     - Per element (SEW in 8/16/32/64, ``i`` in [vstart, vl))
   * - vandn.vv / .vx
     - 000 / 100, 000001
     - reg / x
     - ``vs2[i] & ~op1[i]``
   * - vrol.vv / .vx
     - 000 / 100, 010101
     - reg / x
     - ``vs2[i]`` rotated left by ``op1[i] mod SEW``
   * - vror.vv / .vx
     - 000 / 100, 010100
     - reg / x
     - rotated right by ``op1[i] mod SEW``
   * - vror.vi
     - 011, ``01010x``
     - uimm
     - rotate amount ``{insn[26], insn[19:15]} mod SEW``
   * - vbrev8.v
     - 010, 010010
     - 01000
     - bits reversed inside each byte
   * - vrev8.v
     - 010, 010010
     - 01001
     - bytes reversed inside each element

**Scalar operand.** ``.vx`` pulls ``SCALAR`` (op_id 5, member 0) once, on lane 2 of the first phase-B beat (``.vx`` has no ``vs1`` pull, so lane 2 is free there; beat 0 may be a phase-A copy beat that uses lane 2); the value
is the low XLEN bits, truncated/extended to SEW and splatted. ``.vi`` needs no pull.

**Datapath** ``tt_crypto_zvkb_alu``: purely combinational on a 256 b natural-layout member, 4 x 64 b with
SEW sub-word modes, **no** lane permutation and no ``crypto_unit``. Per member: ``out = op(vs2_m, op1_m)``, then
byte-merge with the old-vd ring entry using a byte mask built from ``[vstart, vl)`` and the member's element
range (``wb_data[b] = active[b] ? out[b] : old[b]``). One member per cycle, registered between the ALU and
``wbo``. Streams: ``VS2`` and ``VS1`` are delivered to wrapper-private one-entry registers instead of unit
operand ports; the request program is phase A/B/C exactly as :ref:`crypto-pull` with the touched range
``[vstart, vl)`` and no EGS rounding (any ``vl``/``vstart`` is legal). In-order delivery and I1 give the same
deadlock freedom. In flight limit, op table, WB walk, credits and kill behaviour are unchanged; the ``rb``
stage is bypassed (the ALU result feeds the merge directly). The unit and the ALU are never active for the
same op.

.. _crypto-tests:

Test plan hooks (standalone testbench)
--------------------------------------

The TB is ``tt_cii_host`` model + relay + wrapper (+ Marian golden models from ``crypto_unit_tb_pkg``). It must
model the host faithfully: answer Src-Requests in order with ``(cycle,lane)`` lane alignment, own the Writeback
pop/credit, and place beats by ``wb_dst_offset`` into a model VRF holding the renamed destination (initialised
with a poison pattern so unwritten bytes are caught). Directed cases:

.. list-table::
   :header-rows: 1
   :widths: 8 92

   * - Id
     - Case
   * - T1
     - One op per class, LMUL=1, SEW32, vl=8 (vl=4 for one-EG): vaesz.vs, vaesem.vv/.vs, vaesef/df/dm both
       forms, vaeskf1, vaeskf2, vgmul, vghsh, vsha2ms/ch/cl SEW32, vsm4k, vsm4r.vv/.vs, vsm3me, vsm3c, bit-exact
       vs the Marian golden.
   * - T2
     - SEW64 vsha2ms/ch/cl, vl=4 and 8 (m2).
   * - T3
     - LMUL 2, 4, 8 groups (including the LMUL=8 byte-counter case, which fails without patch 0001), vd group
       aligned and ``.vs`` with vs2 not LMUL aligned.
   * - T4
     - ``vstart`` 4 (mid-beat), 8 (skips a whole member) and 16 at m4, with ``vl`` beyond: checks first member
       ``M0``, strobes, prefix-undisturbed and the ``vl - vstart`` count compensation.
   * - T5
     - ``vl`` shorter than the group: tail members copied from old vd; ``vl < EGS``, ``vl == 0``,
       ``vl <= vstart``: bypass copy, no unit activity.
   * - T6
     - ``vl``/``vstart`` not a multiple of EGS: floored, no hang; partial group keeps old values.
   * - T7
     - ``vd == vs2``, ``vd == vs1``, ``vd`` overlapping within a group.
   * - T8
     - Ops without a vd source (vaeskf1, vsm4k, vsm3me) with partial beats: merge uses ``STALE_VD`` pull.
   * - T9
     - Back-to-back dependent ops (round chain) and 8+ independent ops, checking the 4-in-flight cap: no push
       when full (``pe_req_ready_o`` high at every push) and no dropped request.
   * - T10
     - Mixed-stream back-pressure: three-lane host model with lane 3 tied off, delay Src-Data, withhold Src-Request credits (down to 1), withhold Writeback
       credits, random host latency; checks I1 liveness and that outstanding never exceeds 16.
   * - T11
     - Kill: host marks tags killed mid-flight (during pull, during execute, during Writeback) and returns
       dummy/junk (including X) data; every tag still receives its full beat set with ``last``, no hang, and a
       following live op is correct.
   * - T12
     - Unrecognized encodings, Zvkb with ``ENABLE_ZVKB=0``, and bad SEW (vaesem at SEW64, fractional LMUL with
       EGW256): full old-vd member copy with ``last`` on the final beat and a logged ``$error`` for unk; tag
       always freed.
   * - T13
     - Reset mid-operation: all credits return to full, next op correct.
   * - T14
     - ``vinsn_done`` early-pulse check: delay ``gnt`` (full ``rb``) and confirm completion still follows the
       last beat.
   * - T15
     - Performance probes: cycles per EG, op latency, round-chain latency, against :ref:`crypto-perf`.
   * - T16 (M2)
     - Each Zvkb op at SEW 8/16/32/64, ``.vv/.vx/.vi``, ``vl``/``vstart`` arbitrary, m1..m8.

.. _crypto-open:

Open items and escalations
--------------------------

.. list-table::
   :header-rows: 1
   :widths: 6 94

   * - Id
     - Item
   * - E1
     - RESOLVED by hxi2: ``hxi1Zvkb`` (default false) makes Zvkb illegal at host decode; ``ENABLE_ZVKB`` follows it.
   * - E2
     - Because Writeback has no byte enables, **every** crypto op depends on a valid ``STALE_VD`` group and
       writes all ``EMUL`` members. P3 host decode must keep ``stale_pvdest`` valid for these ops (the A0.4
       old-dest path does), and the per-source EMUL fix for ``.vs`` sources (A0.4 caveat C2) is required.
   * - E3
     - ``debug_wb_vec_*`` follows the VPU wrapper convention (member 0 in the low 256 b, mask 8'h01); cosim
       does not compare port-1 destination writes this milestone (hxi2 D13), so the form is informational only;
       a member-indexed form is deferred to the port-1 cosim policy in the test plan.
   * - E4
     - RESOLVED by the G-P1 review: ``VecCiiOperandServer`` serves any ``op_id`` on any lane; three ``STALE_VD``
       requests in one beat are legal. Port 1's server is three lanes wide (``require(numSrcLanes == 4)`` is
       relaxed by hxi2).
   * - E5
     - The Marian unit's ``eg_len = vl >> 2`` ignores ``vstart``; the wrapper compensates by passing
       ``vl - vstart``. Worth an upstream note; T4 is the guard.
