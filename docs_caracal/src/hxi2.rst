Dual-HXI: a Second Coprocessor Port
===================================

.. _hxi2:

|caracal| today has one HXI: ``IQ_V_ALU`` feeds one ``VecCiiHost`` bound to the TT VPU (:doc:`cii`). This chapter adds a **second, independent HXI port** (port 1) bound to a crypto coprocessor (Marian ``crypto_unit`` behind a CII adapter) that executes the Zvk crypto-vector instructions and the Zvkb subset. Port 0 is the existing VPU path and its behaviour does not change. This chapter is the spec for the parameter, decode, issue, per-port host, VRF, completion and liveness changes; the coprocessor-internal microarchitecture is out of scope (``crypto-hxi.rst``).

.. note::

   Terminology. "Port 0" is instance ``cii`` (VPU, ``hxi_id = 0``). "Port 1" is instance ``cii1`` (crypto, ``hxi_id = 1``). ``hxi_id`` is a gated 1-bit MicroOp field (:ref:`hxi2-steer`).

.. _hxi2-scope:

Scope and fixed decisions
-------------------------

The following decisions are fixed by the owner and are the premises of every section below.

#. ``numHxi`` is 1 or 2, default 1, and ``numHxi = 1`` elaborates bit-identical to the pre-feature design (:ref:`hxi2-identity`).
#. Port 1 shares the existing ``IQ_V_ALU`` issue queue with port 0 (the P0 audit's Option A), steered by a 1-bit ``hxi_id`` and a separate ``fu_code`` bit (:ref:`hxi2-iq`).
#. Port 1 has its own VRF read ports, its own VRF write port and its own group-done / ``clr_bsy`` lane (:ref:`hxi2-vrf`, :ref:`hxi2-complete`).
#. Each port has its own ``VecCiiHost`` instance, tag table, credits and kill/flush (:ref:`hxi2-port`).
#. The BOOM VRF keeps its natural register layout; the crypto adapter does any lane shuffling it needs.
#. Crypto ops whose ``vl`` or ``vstart`` is not a multiple of the element-group size are architecturally undefined for the coprocessor (:ref:`hxi2-egs`).
#. Port-1 ops have a per-source EMUL (:ref:`hxi2-emul`).

.. _hxi2-params:

Configuration and parameters
----------------------------

``VectorParams`` gains three fields. ``numHxi`` is an ``Int`` that must be 1 or 2, default 1. ``hxi1Kind`` is a ``String``, default ``"crypto"``, the only legal value, naming the coprocessor behind port 1. ``hxi1Zvkb`` is a ``Boolean``, default false, enabling the Zvkb subset on port 1; it drives the ``ENABLE_ZVKB`` parameter of the port-1 BlackBox.

Two values are derived and never set directly. ``usingHxi2`` is ``numHxi == 2``. ``numVecWbPorts`` and ``numVecClrPorts`` are each ``3 + (numHxi - 1)``; they cease to be case-class fields and become derived values, equal to today's 3 at ``numHxi = 1``.

Elaboration requires ``numHxi`` to be 1 or 2 and requires ``usingRVV`` when ``usingHxi2``. ``vecIssueGrantWidth`` of ``iq_v_alu`` must remain exactly 1 (one grant per cycle serves both ports).

.. _hxi2-identity:

The ``numHxi = 1`` identity argument
------------------------------------

With ``numHxi = 1`` the elaborated design must be netlist-identical to the pre-feature design under the existing gate (f) normalizations. The argument has three clauses, and every node change in :ref:`hxi2-nodes` falls in exactly one.

#. **Gated by instance existence or a Scala Boolean.** Every new structure (``cii1``, ``VCryptoDecode``, ``hxi_id`` and ``v_vs2_single`` and their consumers, VRF ports R9-R11 and W3, group-done and clear lane 3, the per-port grant gating and the ``hxi_id == k`` acceptance and credit-decrement terms in ``VecCiiIssue``) is elaborated only when ``usingHxi2``, as a Scala ``Boolean`` condition, so port 0's generated text is unchanged at ``numHxi = 1``. With ``numHxi = 1`` it is absent, not tied off.
#. **Derived values equal today's values.** ``numVecWbPorts``, ``numVecClrPorts`` and the VRF read/write port counts are Scala ``Int`` expressions that evaluate to 3, 3, 9 and ``1 + lsuWidth``, so no consumer sees a different number. The ``VecCiiOperandServer`` lane-count check becomes "4 for port 0, 3 for port 1"; port 0's value is the constant 4 it is today.
#. **No ungated constant changes.** ``IQ_SZ`` stays 7 and ``FC_SZ`` stays 10. The crypto functional-unit bit ``FC_HXI1`` is an alias of the existing ``FC_FDV`` (7), a code no vector uop sets, so nothing widens. The dispatch lane groups, ``VlRegFile`` ports, INT read lanes and ``IssueParams`` are unchanged.

With ``numHxi = 1`` the opcode 0x77 stays illegal and the Zvkb OP-V encodings stay claimed by ``VDecode`` exactly as today, so decode behaviour is unchanged.

.. _hxi2-steer:

Steering and decode
-------------------

A new decode lane ``VCryptoDecode``, a sibling of the arith, vset and load/store recognizers inside ``VecDecode``, recognizes the port-1 instruction set and is elaborated only when ``usingHxi2``. A port-1 instruction is recognized if and only if one of the following holds.

* ``inst[6:0] == 0x77`` and ``inst[14:12] == 3'b010`` (Zvk crypto-vector: Zvkned, Zvknha/b, Zvksh, Zvksed, Zvkg).
* ``inst[6:0] == 0x57`` and the encoding is vandn, vrol or vror in ``.vv`` or ``.vx`` form, vror ``.vi``, vbrev8 or vrev8 (Zvkb), only when ``hxi1Zvkb`` is true.

Every other 0x77 encoding is illegal. The opcode 0x77 is added to the positive match in ``DecodeUnit.v_opcode`` only when ``usingHxi2``.

``VDecode`` must not recognise the Zvkb OP-V encodings when ``usingHxi2``, whatever ``hxi1Zvkb`` is; the existing at-most-one-recognizer assertion in ``VecDecode`` enforces the partition. When ``usingHxi2`` and ``hxi1Zvkb`` is false, the Zvkb encodings are decoded illegal by ``VCryptoDecode`` and never execute, neither on the VPU nor on port 1. With ``numHxi = 1`` the Zvkb encodings stay claimed by ``VDecode`` as today.

A recognized port-1 uop sets ``is_vec``, ``dst_rtype = RT_VEC``, ``iq_type(IQ_V_ALU)``, ``hxi_id = 1`` and ``fu_code(FC_HXI1)`` with ``fu_code(FC_ALU)`` clear. Every other vector uop has ``hxi_id = 0``. ``hxi_id`` is a 1-bit MicroOp field next to ``is_vec``, elaborated only when ``usingRVV && usingHxi2``. ``FC_HXI1`` is an alias of ``FC_FDV``; ``FC_SZ`` does not change.

Per-op operand roles follow the decode table of the P0 audit. ``v_uses_vs2`` is 1 for every port-1 op. ``v_uses_vs1`` is 1 only for vghsh, vsha2ms/ch/cl, vsm3me and the Zvkb ``.vv`` forms, and 0 where ``vs1`` is a sub-opcode selector or a uimm. ``v_uses_vs3`` is 1 for every port-1 op, because the coprocessor merges tail and below-vstart elements from the old destination (:ref:`hxi2-contract`). ``lvm`` is 0 and ``v_is_masked`` is 0, and ``v_is_whole_reg`` is 0, which is what makes the issue slot wait for the old-destination group. The scalar source ``lrs1`` is read only for Zvkb ``.vx`` (when ``hxi1Zvkb``), with the x0 rule of ``VDecode``; every 0x77 op has ``lrs1_rtype = RT_X``.

Masked encodings (``vm = 0``) are illegal for every port-1 op. Marian does not check ``vm`` for the 0x77 ops; Caracal does. Masked Zvkb is outside the port-1 scope; this is an owner-confirmed limitation, to be stated in the ISA string and the test plan (Escalation E3).

Decode raises illegal-instruction for the following, all statically knowable: ``funct3`` other than 010 on 0x77; reserved ``funct6`` or ``vs1`` selector; ``vm = 0``; ``vtype.vill``; ``vsew`` other than 32 (32 or 64 for SHA-2, any SEW for Zvkb); ``LMUL * VLEN`` below the element-group width (so fractional LMUL is illegal for the 256-bit element-group ops vsha2 SEW64, vsm3me and vsm3c); ``vd``, ``vs2`` (``.vv`` forms) and ``vs1`` not aligned to the group size; the register-group overlap rules between ``vd`` and ``vs2``/``vs1`` and, for ``.vs`` forms, between ``vd`` and ``vs2``. ``dec_uses_vtype`` includes the port-1 lane so a poisoned vtype traps.

.. _hxi2-egs:

Element-group alignment of ``vl`` and ``vstart``
------------------------------------------------

``vl`` is a renamed physical register and ``vstart`` a CSR, so neither is visible at decode, and the CII has no exception channel. A port-1 Zvk crypto op whose ``vl`` or ``vstart`` is not a multiple of its element-group size (4; 8 for SM3) is therefore architecturally undefined for the coprocessor. The coprocessor must process ``floor(vl / EGS)`` element groups starting at group ``floor(vstart / EGS)``, must ignore the remaining tail elements, and must never hang. Zvkb ops have an element-group size of 1 and no such constraint. The host does not check ``vl`` or ``vstart`` at issue. Software conformance tests must not depend on the undefined case (Escalation E2).

.. _hxi2-emul:

Per-source EMUL
---------------

The vector mapper and the dispatch readiness logic read every source as a group of ``v_emul`` registers (non-reuse path) or of an EMUL derived from the instruction bits (reuse path). A port-1 ``.vs`` form (vaesdm, vaesdf, vaesem, vaesef, vaesz, vsm4r with ``.vs``) reads ``vs2`` as a single register that need not be LMUL-aligned. A new MicroOp bit ``v_vs2_single``, elaborated only when ``usingHxi2`` and set by ``VCryptoDecode`` for these forms, marks them. Every other source of every port-1 op uses ``v_emul``.

When ``v_vs2_single`` is set, all of the following read exactly one ``vs2`` member:

* the mapper group read in ``VecMapTable`` (the non-reuse path), and on the reuse path ``src2_emul`` is forced to 1;
* the three readiness terms in ``VecRenameSpace``: the same-cycle bypass hit over ``m < emul``, the ``pvs2_busy`` summary and the per-member ``vs2_rdy(m)`` (members ``m > 0`` read as ready);
* the ``pvs2_busy`` read in ``VecBusyTable``;
* the ``iq_v_alu`` slots, which pass ``members = Mux(v_vs2_single, 1, v_emul)`` to their ``VecGroupReady``, so ``VecGroupReady`` itself is unchanged.

For any uop with ``hxi_id = 1`` the ``src1_emul`` and ``src2_emul`` terms resolve to ``v_emul`` (``src2_emul`` to 1 when ``v_vs2_single``) and never to the funct6/funct3 EMUL table, which decodes OP-V semantics and is not valid for the 0x77 encodings. The coprocessor requests ``vs2`` at ``op_offset`` 0 only for the ``.vs`` forms. ``v_vs2_single`` is never set on a port-0 uop, so the existing behaviour for widening and narrowing ops is unchanged; with ``numHxi = 1`` it does not exist.

.. _hxi2-iq:

Port steering in the shared issue queue
---------------------------------------

Port 1 has no queue of its own. Port-1 uops are dispatched to ``IQ_V_ALU`` with the port-0 uops, and ``hxi_id`` selects the port at grant. Dispatch, ``IQ_SZ``, the ``dis_vec_*`` lane groups, ``IssueParams``, ``VlRegFile`` and the INT read lanes are unchanged.

``iq_v_alu.fu_types(0)`` is the concatenation of two per-port advertisements: the ``FC_ALU`` bit is ``cii.fu_types`` and the ``FC_HXI1`` bit is ``cii1.fu_types``. Each is asserted only when that port has both an issue credit and a free tag, from a registered gate exact to the beat. The existing ``fu_code_match`` therefore grants a port-0 entry only when port 0 can accept it and a port-1 entry only when port 1 can accept it, and a credit-starved port never over-advertises. Port 0's credit never advertises ``FC_HXI1`` and the converse.

The grant (``iss_uops(0)``, grant width 1) is fanned to both hosts, and host ``k`` accepts it only when ``hxi_id == k``. Exactly one host accepts any grant.

The scalar read lane (INT lane 4), the FP read lane, the ``vlrf.R_exe(2)`` ``pvl`` read and the CSR reads (``vstart``, ``vxrm``, ``frm``) are shared. One grant per cycle means at most one requester, so the request is the OR (a mux) of the two hosts' requests and the response is broadcast; each host consumes it only through its own registered stage valid. The Zvkb ``.vx`` scalar therefore needs no extra INT read lane. The delayed ALU wakeups and the capture rules are those of port 0.

Port-1 uops are branch-non-speculative. The existing eligibility terms of an ``IQ_V_ALU`` slot are, for the default ``srcReuse`` true, ``request`` and not killed with no gate at all, and, for ``srcReuse`` false, ``brResolved`` (``br_mask == 0`` and not killed), with the ``+vec_strict_pnr`` plusarg adding the past-PNR term; and the measurement-only ``+vec_no_pnr_gate`` plusarg removes the gate. For an entry with ``hxi_id = 1`` and ``usingHxi2``, eligibility is ``request && brResolved`` in every mode including ``srcReuse``. ``+vec_no_pnr_gate`` is forced off for ``hxi_id = 1``, and ``+vec_strict_pnr`` may only tighten the term. A granted port-1 uop therefore has ``br_mask == 0`` and cannot be killed by a branch mispredict; only an older exception or ROB-head flush kills it, which the kill contract covers. Entries still waiting are killed by branch resolution as for any entry. Port-0 terms are unchanged.

An ``IQ_V_ALU`` slot already waits for its old-destination group (``rdy_vold``) for every op with ``v_is_whole_reg`` clear, and every port-1 op has it clear, so no slot change is needed; every port-1 op merges old-``vd`` elements. A slot waits on ``pvl`` busy.

The source-reuse hint is never generated for a port-1 uop: ``is_hxi`` in ``VecRenameSpace`` is ``is_vec && iq_type(IQ_V_ALU) && !hxi_id`` when ``usingHxi2``, so a port-1 uop clears ``cop`` on its destination and is never hinted. The issue packet carries ``src_reuse_hint = 0`` on port 1.

Head-of-line blocking and ordering
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Primary path: ``srcReuse`` true is the default for dual-HXI builds. With it the queue is strictly in-order, because the VPU's cached register file needs program-order issue. That rule exists for port 0 only. The ``older_pending`` term is made per-port: an entry is blocked only by older unissued entries with the same ``hxi_id``, and only port-0 entries are subject to it. Port-1 entries are not in-order constrained and are not blocked by older port-0 entries, and port-0 entries are not blocked by older port-1 entries. A port-1 credit stall therefore cannot wedge port 0, and the converse. Without this change the global in-order rule would let an older port-1 entry waiting for credit block every younger port-0 op.

Secondary path. With ``srcReuse`` false ``IQ_V_ALU`` is not a FIFO: the oldest eligible entry issues, and an entry is eligible for grant only if its port advertises. A credit-starved port-1 entry cannot block a port-0 entry, and the converse.

Residual coupling, performance and not liveness: the 16 slots and the single grant per cycle are shared, so a long run of crypto ops waiting for operands or credit can fill the queue and stall dispatch of younger vector arithmetic, and the two ports compete for one grant per cycle.

.. _hxi2-iq-tradeoff:

Why a dedicated queue was rejected
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

A dedicated in-order ``iq_v_crypto`` was specified first and then rejected by the owner in favour of the shared queue. It would have isolated slot capacity and let both ports issue in one cycle, at the cost of an ungated ``IQ_SZ`` 7 to 8 widening (breaking literal ``numHxi = 1`` identity), a fourth dispatch lane group, an ``IssueParams`` entry and ``core.scala`` wiring, a fourth ``VlRegFile`` read port, and a second INT read lane with a no-denial guarantee for Zvkb ``.vx``. The shared queue pays instead with the capacity and grant coupling above, one stolen ``FC`` code, and the per-port ``older_pending`` term.

.. _hxi2-port:

Per-port host: tags, credits, kill
----------------------------------

``VecCiiHost`` becomes parameterized by ``hxiId`` (0 or 1), ``numSrcLanes`` (4 for port 0, 3 for port 1; the hard ``require(numSrcLanes == 4)`` in ``VecCiiOperandServer`` is relaxed to this per-port value), ``speculative`` (``srcReuse`` for port 0, false for port 1) and ``coprocKind``. With the port-0 values it is the current module. ``VecPipeline`` instantiates ``cii`` for port 0 and, only when ``usingHxi2``, ``cii1`` for port 1, as two named instances and not as a ``Vec``, so that the port-0 instance and signal names are unchanged. ``VecCiiIssue`` takes the functional-unit bit it advertises as a parameter (``FC_ALU`` for port 0, ``FC_HXI1`` for port 1).

Every port owns its own ``VecCiiTagTable`` (16 tags), issue credit counter, Src-Data credit counter, ``VecCiiFlush``, flat BlackBox and CII relay. No tag, credit or kill state is shared between ports.

Each port's issue credit counter resets to the full complement of 16, and its ``fu_types`` advertisement never exceeds that port's own credit and free-tag state. 
Both ports receive the same ``rob_flush`` and ``rob_flush_kill`` and each independently sets ``killed`` on every live tag of its own table, then drains and discards per the kill contract (:ref:`cii-kill-contract`): a killed Src-Request is popped, credited, and answered with a don't-care Src-Data beat with no VRF read; a killed Writeback is popped and credited with the VRF write, ``clr_rob``, group-done and flag accrual suppressed; a killed tag is freed on its ``last`` beat.

Port 1 is branch-non-speculative (:ref:`hxi2-iq`). Its tag table does not elaborate the branch-mask kill, the same-cycle branch kill, the ``cop`` clear or any source-reuse state, and its issue packet carries ``src_reuse_hint = 0``. A grant in the cycle of a ROB flush is killed exactly as on port 0.

The port-1 BlackBox is a distinct SV flattening wrapper ``tt_cii_host_wrap_crypto`` that binds the same flat channel bundle and instantiates the crypto coprocessor top, ``tt_crypto_cii_wrapper_top``. The existing ``tt_cii_host_wrap`` text and the build file list are unchanged with ``numHxi = 1``. The port-1 coprocessor uses three Src-Request lanes (lanes 0-2, VRF ports R9-R11, which also carry any ``SCALAR`` request); the wrapper drives Src-Request lane 3 to zero. The second BlackBox class declares its own resource list; the shared ``tt-cii`` files are added by one shared helper, so a file is not added twice. The reset port is ``core_reset``, active-high and un-inverted, as for port 0.

.. _hxi2-vrf:

VRF ports and operand delivery
------------------------------

Port 1 has dedicated, statically partitioned VRF ports. There is no arbitration between the ports and none is needed.

* Read ports ``R9``-``R11`` serve Src-Request lanes 0-2 of port 1. ``numReadPorts`` is ``9 + 3 * (numHxi - 1)``, fixed by this formula and no longer a hard ``require(numReadPorts == 9)``.
* Write port ``W3``, at index ``lsuWidth + 1``, serves port 1's single Writeback lane. ``numWritePorts`` is ``1 + lsuWidth + (numHxi - 1)``, compacted in canonical order ``W0``, ``W1`` (only at ``lsuWidth = 2``), ``W2``, ``W3``.
* Port 1 serves ``VS1``, ``VS2``, ``VS3`` and ``STALE_VD`` only. It never receives ``VM`` or ``SCALAR`` requests from a conforming coprocessor, except ``SCALAR`` for Zvkb ``.vx``, which is served from the side table with no VRF read.

Port 1's ``VecCiiOperandServer`` (three lanes) and its ordering FIFO operate exactly as port 0's, with a one-cycle registered read, and answer Src-Requests in global ``(cycle, lane)`` order. The host never stalls on a VRF port, because no other client uses ``R9``-``R11`` or ``W3``.

Port 1's ``R9``-``R11`` reads are driven valid every cycle, the same convention as ``R5``-``R8``.

Sharing ``W2`` and ``R5``-``R8`` between the ports is rejected: ``tt_cii_host_wrap`` pops Writeback and Src-Request unconditionally, so arbitration would need either SV pop-gating or large skid FIFOs.

.. _hxi2-complete:

Completion: group-done, ROB clear, flags
----------------------------------------

The vector group-done network widens to ``numVecWbPorts`` lanes with lane order fixed: lane 0 the LCB, lane 1 ``cii`` (port 0), lane 2 ``VecGroupCopy``, lane 3 ``cii1`` (port 1). Lanes 0-2 are unchanged so that ``numHxi = 1`` is unaffected. Every consumer asserts that its matcher width equals the connected length.

The ROB clear is one lane per producer in the same order, ``numVecClrPorts`` lanes, never arbitrated. Lane 3 is the union of ``cii1.group_done``'s ``rob_idx`` and ``cii1.clr_rob``, with the implication ``group_done.valid -> clr_rob.valid`` and the same ``rob_idx`` in the same cycle, never an equality. Port 1's clear lane is derived from its group-done exactly as for lane 1.

On a port-1 ``last`` Writeback beat for a tag that is not killed, ``cii1`` emits one group-done, one ROB clear and frees the tag in the same cycle. A killed tag is freed on its ``last`` beat with all four effects suppressed.

Port 1 produces no flags: ``vec_rob_flags`` lane 3 is tied to zero, and an assertion fires if a port-1 Writeback beat carries a non-zero ``wb_status``. Port 1 produces no scalar result: ``cii1`` has no INT or FP write path, and the decode rules keep the port-1 destination type ``RT_VEC``.

.. _hxi2-contract:

The port-1 coprocessor contract
-------------------------------

The host-visible obligations on the crypto coprocessor are these; its internal design is in ``crypto-hxi.rst``.

#. For every issued tag it must emit exactly one Writeback beat for each destination member ``0 .. v_emul - 1``, in any order, each carrying a full 256-bit value, the last beat having ``last`` set, and no beat after ``last``.
#. Members or bytes the instruction does not write (below ``vstart``, at or above the last processed element group, or entirely in the tail) must carry the old destination value, pulled with ``STALE_VD``. Tails are always undisturbed, which is a legal implementation of tail-agnostic. This is why ``rdy_vold`` is required for every port-1 op and the old-destination dependency is not a false dependency.
#. A result with zero processed element groups (``floor(vl / EGS) = 0``) or an op that finds itself unexecutable inside the coprocessor must still emit the full member set with old-``vd`` data and ``last`` set, so the tag and the ROB entry never leak.
#. Every Src-Request it issues must be answered by the host with exactly one Src-Data beat, in request order, including for a killed tag. It must consume every Src-Data beat it requested.
#. It must pop the Issue channel only when it can accept the instruction, which back-pressures the host through the issue credit. It must never drop a pushed instruction.
#. It executes ops of a port in order; two ports are independent.
#. Encodings that decode rejects (including Zvkb when ``hxi1Zvkb`` is false) never reach the host issue path, so the coprocessor's unknown-op path is unreachable from the host.
#. ``wb_status`` is zero and ``src_reuse_hint`` is ignored.

.. _hxi2-order:

Ordering with memory and across ports
-------------------------------------

Port 1 has no memory side effects, no D$ port, no TLB port and no LSQ port. Its ordering relative to loads and stores is the rename RAW and WAW ordering through the VRF and the ROB, as for port 0 (:ref:`cii-mem-order`). A crypto destination consumed by a vector store, or produced by a vector load, works through the group-done wakeup network lanes.

Cross-port dependencies use the same mechanism: a port-1 op reading a register written by a port-0 op waits for the port-0 group-done on lane 1 and the converse. Completion may be out of order across ports. The ROB busy bit per entry and the per-lane clears make that safe. WAW and WAR across ports are covered by renaming, and ``stale_pvdest`` is freed at commit of the writer.

``csr_vs_dirty`` is commit-sourced and covers port-1 uops because they have ``is_vec`` set.

Cosim does not compare port-1 destination writes in this milestone; the policy for port-1 cosim is owned by the test plan.

.. _hxi2-live:

Deadlock and liveness analysis
------------------------------

The claim is that no port can prevent another from making progress, and that each port eventually makes progress for any older-complete program prefix.

#. **VRF ports.** Both ports use statically partitioned read and write ports, so no VRF port is a resource one port waits for on the other. No cycle through the VRF exists.
#. **Credits and tags.** Each port advertises its own ``FC`` bit from its own credit and tag state only. Exhausting tags or credits on port 1 makes port-1 entries ineligible and nothing else. A tag returns on a ``last`` beat, which the coprocessor must emit per :ref:`hxi2-contract`.
#. **Head of line.** With ``srcReuse`` (the default) the in-order term is per-port, so an ineligible port-1 entry is skipped. Without ``srcReuse`` the oldest eligible entry issues, so it is skipped there too. Neither port can wedge the other through the queue order.
#. **Fairness.** Among eligible entries the oldest wins the single grant. A younger port-0 op never starves an older eligible port-1 op, and the converse, so each eligible entry issues within a bounded number of grants.
#. **Shared grant read path.** One grant per cycle means the shared scalar, ``pvl`` and CSR reads have a single requester and cannot be contended between the ports.
#. **Src-Data and kill.** Port 1 answers every Src-Request, killed or live, so a squash cannot strand the adapter.
#. **Dispatch and capacity.** Slot capacity is shared, so port-1 entries waiting for operands can fill the queue and stall dispatch. Every entry in the queue is older than the stalled dispatch, and its producers are all older, so it waits only on ops that can drain; port-1 entries drain as the adapter returns credits, which depends only on already-issued older work. This is a throughput coupling, not a cycle.
#. **PNR.** The PNR advances past a crypto op when older unsafe ops clear; it does not wait on the crypto op's busy bit, and port-1 entries require ``br_mask == 0`` so they cannot issue speculatively.
#. **ROB clear lane.** Lane 3 is never arbitrated, and the tag is freed in the completion cycle, so a clear cannot be lost.
#. **Flush.** Both ports are killed by the same ROB-head flush, drain independently, and free tags only on ``last``. A flush while a tag drains leaves ``killed`` set, with no re-initialization.
#. **``pvl``.** A crypto slot waits on ``pvl`` busy, produced by an older ``vset``, which does not depend on port 1.

The residual performance risks are: dependent crypto chains pay issue, pull, compute, write and wake latency per round because there is no source reuse on port 1; and crypto entries occupy shared slots (:ref:`hxi2-iq`).

.. _hxi2-blast:

Ungated blast radius
--------------------

No ungated constant changes: ``IQ_SZ`` and ``FC_SZ`` are unchanged. The derived counts ``numVecWbPorts`` and ``numVecClrPorts`` go from 3 to 4 and are consumed by name. The nodes with a textual reference that must change are exactly those in the node list below: ``VecPipeline`` (group-done and clear lane order), ``Rob`` (two references), ``VecBusyTable``, ``VecRenameSpace``, ``VecIssueSlot``, ``VecIssueUnit``, ``VecRegFile`` and ``VecRegFileBank``. ``VecGroupReady``, ``VecGroupCopy``, ``VecLsu`` and ``VecStoreDgenPath`` take the counts from their constructors and need no text change, so they are not regenerated. ``MicroOp`` gains two gated bits, so every node that carries a ``MicroOp`` is reached only when ``usingHxi2``.

.. _hxi2-nodes:

Node-change list and regeneration order
---------------------------------------

Children regenerate before their parents. A node never regenerates in the same wave as a node it instantiates or depends on; the wave column lists the node's own wave, and the Change column names the children that must already be done. ``hierarchy.yaml`` is first so that every later generation can resolve its node.

.. list-table::
   :header-rows: 1
   :widths: 6 22 72

   * - Wave
     - Node
     - Change
   * - W0
     - ``hierarchy.yaml`` and the ``spec-hxi2`` requirement lists
     - Conditional ``cii1`` instance and ``VCryptoDecode`` and ``tt_cii_host_wrap_crypto`` entries with ``depends_on``, interface widths (``vec_clr_bsy``, ``vec_rob_flags``, CII lanes), requirement lists per node. First, so every later gen-rtl can resolve its node.
   * - W0
     - ``ScalarOpConstants``
     - Add ``FC_HXI1 = FC_FDV`` (alias; ``FC_SZ`` and ``IQ_SZ`` unchanged).
   * - W0
     - ``VectorParams``
     - Add ``numHxi``, ``hxi1Kind``, ``hxi1Zvkb``; derive ``usingHxi2``, ``numVecWbPorts``, ``numVecClrPorts``; add the requires.
   * - W1
     - ``MicroOp``
     - Add ``hxi_id`` and ``v_vs2_single`` (``usingRVV && usingHxi2``).
   * - W1
     - ``BoomCoreParams``
     - Re-export the derived values and ``hxi1Zvkb``.
   * - W1
     - ``BoomConfigMixins``
     - Add ``WithHxi2`` (sets ``numHxi = 2``); configs ``MegaBoomV4VectorWideHxi2Config`` and a Medium smoke config in ``BoomConfigs.scala``.
   * - W3
     - ``tt_cii_host_wrap_crypto``
     - New SV node, sibling of ``tt_cii_host_wrap``, instantiating ``tt_crypto_cii_wrapper_top`` with ``ENABLE_ZVKB``; Src-Request lane 3 tied off. ``tt_cii_host_wrap`` unchanged.
   * - W3
     - ``VCryptoDecode``
     - New node under ``vec/decode``: steering predicate, ``hxi_id``, ``FC_HXI1``, ``v_is_whole_reg = 0``, ``v_vs2_single``, Zvkb gate, legality terms (:ref:`hxi2-steer`).
   * - W3
     - ``VDecode``
     - Exclude the Zvkb encodings from arith recognition when ``usingHxi2``.
   * - W3
     - ``VecMapTable``
     - Source-2 group read uses one member when ``v_vs2_single``; reuse-path ``src2_emul`` forced to 1 (``usingHxi2`` only).
   * - W3
     - ``VecBusyTable``
     - ``pvs2_busy`` reads one member when ``v_vs2_single``; ``numWbPorts`` is 4.
   * - W3
     - ``VecRegFileBank``
     - Port counts follow ``numReadPorts`` and ``numWritePorts``.
   * - W3
     - ``VecIssueSlot``
     - Pass ``members = Mux(v_vs2_single, 1, v_emul)`` for ``vs2``; expose ``hxi_id``; port-1 eligibility ``request && brResolved`` in every mode, forced-off ``+vec_no_pnr_gate`` for ``hxi_id = 1``. ``VecGroupReady`` is unchanged.
   * - W3
     - ``VecCiiTagTable``
     - ``speculative`` parameter: omit branch-mask kill state when false.
   * - W3
     - ``VecCiiOperandServer``
     - ``numSrcLanes`` parameter; relax ``require(numSrcLanes == 4)`` to 4 for port 0 and 3 for port 1.
   * - W3
     - ``VecCiiWriteback``, ``VecCiiComplete``
     - Per-port parameterization; port 1 has no scalar-dest or flag path.
   * - W3
     - ``VecCiiFlush``
     - ``speculative`` parameter; branch-kill window omitted when false.
   * - W3
     - ``VecCiiIssue``
     - ``hxiId`` and advertised ``FC`` bit parameters; accept a grant and decrement credit and tag only when ``hxi_id`` matches (Scala-gated); ``src_reuse_hint = 0`` on port 1.
   * - W3
     - ``Rob``
     - Clear and flag lane counts follow ``numVecClrPorts``.
   * - W4
     - ``VecRenameSpace``
     - ``is_hxi`` gains ``&& !hxi_id``; the three ``vs2`` readiness terms and the reuse-path EMUL honour ``v_vs2_single``; ``hxi_id = 1`` never evaluates the funct EMUL table. Parent of ``VecMapTable`` and ``VecBusyTable``.
   * - W4
     - ``VecRegFile``
     - ``numReadPorts = 9 + 3 * (numHxi - 1)``; ``numWritePorts = 1 + lsuWidth + (numHxi - 1)``; remove ``require(numReadPorts == 9)``; roles R9-R11, W3. Parent of ``VecRegFileBank``.
   * - W4
     - ``VecIssueUnit``
     - Per-port ``older_pending`` (same ``hxi_id`` only, port 0 only); ``fu_types`` carries the ``FC_HXI1`` bit. Parent of ``VecIssueSlot``.
   * - W4
     - ``VecDecode``
     - Fourth recognizer, fifth ``dec_vec_illegal`` OR term, ``dec_uses_vtype``, ``rvv_recognized`` merge. Parent of ``VCryptoDecode`` and ``VDecode``.
   * - W4
     - ``VecCiiHost``
     - Parameters ``hxiId``, ``numSrcLanes``, ``speculative``, ``coprocKind``; ``VecCiiHostIO`` takes a Src-Request lane count parameter ``numSrcLanes`` (default 4); BlackBox selection; port-0 values reproduce today's module. Parent of the ``VecCii*`` children.
   * - W5
     - ``DecodeUnit``
     - ``v_opcode`` includes 0x77 when ``usingHxi2``. Parent of ``VecDecode``.
   * - W5
     - ``VecPipeline``
     - Instance ``cii1``; ``fu_types`` concatenation; grant fan-out; shared scalar/``pvl``/CSR read request mux and response broadcast; lane 3 of group-done and clear; VRF R9-R11 and W3.
   * - W6
     - ``BoomCore``
     - ``Rob`` lane count only; no dispatch, INT lane or ``IssueParams`` change.

``FpPipeline``, ``ALUExeUnit``, ``ALUUnit``, ``LSU``, ``VecLsu`` internals, ``VlRegFile``, ``VecGroupReady`` and the ``tt_cii_caracal_pkg`` contract are not changed.

.. _hxi2-escal:

Escalations
-----------

* **E1.** ``FC_HXI1`` aliases ``FC_FDV`` to avoid widening ``FC_SZ``. Verified safe by the G-P1 review: only ``cii`` drives ``iq_v_alu.fu_types``, and no vector uop sets ``FC_FDV`` provided ``VCryptoDecode`` clears ``FC_ALU``.
* **E2.** CONFIRMED by the owner: the undefined ``vl`` / ``vstart`` EGS behaviour is floor-truncation.
* **E3.** CONFIRMED by the owner: masked Zvkb ops are illegal on port 1 and tails are always undisturbed.
* **E4.** CONFIRMED by the owner and the srcreuse-family owner; ``srcReuse`` true is the default for dual-HXI builds. Under ``srcReuse`` the in-order rule is made per-port and port-1 entries require ``br_mask == 0`` in every mode. This edits the issue rule in ``VecIssueUnit`` and ``VecIssueSlot``; the srcreuse-family owner confirms.
