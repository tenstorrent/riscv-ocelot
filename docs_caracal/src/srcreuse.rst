HXI Source Reuse
================

.. Custom attributes — set once, reuse via |name|
.. |caracal| replace:: Caracal
.. |boom| replace:: BOOM

.. _srcreuse:

HXI is the published name of the coprocessor interface that the rest of this specification and the RTL
call the CII. This chapter specifies **source reuse**: the host marks a source operand of an
HXI instruction as already held inside the vector unit (VPU), the VPU supplies that operand
from its own register state, and a chain of dependent HXI instructions issues back to back without
each one waiting for the previous result to be written back to the host register file.

This chapter replaces three earlier positions of this specification: ``IQ_V_ALU`` is **in-order**
and **speculative** (it is not age-ordered and not past-PNR gated), the ``src_reuse`` hint is
**honoured** (it is not driven to zero and ignored), and branch mispredicts **do** reach the HXI.

.. _srcreuse-hint:

The reuse hint
--------------

The Issue packet carries a per-source hint, ``src_reuse_hint``, one bit per hintable source slot,
``CII_NUM_SRC_SLOTS`` = 4 bits wide, ordered ``{VM, VS3/STALE_VD, VS2, VS1}`` so that bit *n* applies to
Src-Request lane *n*.

A set hint bit means the VPU already holds the operand in its cached register file and **must not**
request it from the host. The VPU **must never** send a Src-Request for a slot whose hint bit is set.

**The VM bit is always zero.** The mask operand is never reused or forwarded inside the VPU; ``v0`` as
the mask is always pulled from the host. A ``v0`` named as an ordinary ``vs1``, ``vs2`` or ``vd`` operand
is an ordinary source and may be hinted.

The hint applies to a whole register group. A slot is hinted only if every register of its group
qualifies.

**A hint is valid for one use.** After a result is written to a cached architectural register, that
cached value may be consumed by exactly one hinted source. A later consumer of the same value
receives no hint and pulls the operand from the host.

Two source slots of one instruction that name the same architectural register count as one use and are
both hinted. The scalar operand slot is never hinted.

The once-only rule is a host generation rule: the host never hints a second consumer of the same cached
value. The VPU read of a hinted operand does not destroy or invalidate the cached value.

.. _srcreuse-slotgroup:

Source slot groups
------------------

The group of a source slot is the set of registers the instruction reads through that slot.

The group is determined per slot, so two slots of one instruction may have groups of different size.

In this section *N* is the register count of the vector register group multiplier in force, counting a fractional multiplier as one register.

A slot that the instruction reads as one register has a group of one register, whatever the multiplier. These slots are the first-element source ``vs1`` of a reduction including a widening reduction, the ``vs2`` of ``vmv.x.s``, ``vfmv.f.s``, ``vcpop`` and ``vfirst``, the ``vs2`` of ``vmsbf``, ``vmsof``, ``vmsif`` and ``viota``, both sources of a mask-logical instruction, and the mask source ``vs1`` of ``vcompress``.

The ``vs2`` slot of a narrowing instruction spans twice *N* registers, capped at eight. The narrowing instructions are ``vnsrl``, ``vnsra``, ``vnclipu``, ``vnclip`` and the ``vfncvt`` family.

The ``vs2`` slot of a widening instruction whose ``vs2`` operand is wide, the ``.wv`` and ``.wx`` forms, spans twice *N* registers, capped at eight.

The index slot ``vs1`` of ``vrgatherei16`` spans twice *N* registers, capped at eight.

The ``vs1`` and ``vs2`` slots of any other widening instruction span *N* registers.

The ``vs2`` slot of a whole-register move spans the number of registers encoded in its instruction word, whatever the multiplier.

The group of the old-destination slot is the destination group of the instruction.

The group of any other source slot is the larger of the destination group and *N*.

A hinted slot sets ``used`` only on the registers of its own group.

.. _srcreuse-rename:

Hint generation in vector rename
--------------------------------

The hint is generated at rename, in program order, by the vector map table (``VecMapTable``). The
map table keeps, per architectural vector register, two bits beside the physical register mapping:
``cop``, set when the most recent producer of the register is an HXI uop with a vector destination, and
``used``, set when a hinted consumer has claimed the cached copy.

The ``cop`` and ``used`` bits are held in arrays separate from the physical register map, so the
physical register read path is unchanged.

The ``cop`` and ``used`` bits are snapshotted on every branch snapshot, and are restored with the map
table on a branch mispredict.

The committed map table does not hold ``cop`` or ``used``. On a ROB-head flush every ``cop`` bit is cleared.

A renamed HXI uop with a vector destination sets ``cop`` and clears ``used`` on every register of its
destination group. Any other vector writer of a register clears its ``cop`` bit.

A consumer slot is hinted when the consumer is an HXI uop and every register of the slot's group has
``cop`` set and ``used`` clear. Hinting a slot sets ``used`` on every register of the slot's group.

The claim of ``used`` and the update of ``cop`` take effect only for a lane that dispatches in that cycle.
A lane that does not dispatch leaves both bits unchanged.

A younger lane in a rename bundle observes the ``cop`` and ``used`` updates of the older lanes of the same bundle.

A non-HXI consumer, such as a vector load or store, is never hinted and never sets ``used``.

An HXI uop with a scalar destination consumes sources but does not set ``cop``.

On a branch mispredict of a branch under which an HXI uop was issued, the host clears every ``cop`` bit after
the map restore.

A shared HXI uop, the coprocessor half of a segmented store, is never hinted and never claims ``used``. It
clears every ``cop`` bit, because the VPU writes the result of that instruction to the cached register file
under its own ``vd`` field and not under an architectural destination of the host.

The hint is carried in a ``src_reuse_hint`` field of the micro-op to the Issue packet.

.. _srcreuse-preready:

Pre-readying
------------

A source operand whose most recent producer is an HXI uop, as identified by its hint bit, is marked
ready when the consuming uop is allocated into ``IQ_V_ALU``. Such a source is called **pre-readied**.

Pre-readying overrides both the busy-table result and the in-bundle dependence bypass for that source.

The VM source is never pre-readied.

An unhinted source follows the normal rule: it is ready only when its physical register has been written back to the host.

Pre-readying is performed in ``VecRenameSpace``, and ``IQ_V_ALU`` still issues an instruction only when all of its sources are ready.

All members of a pre-readied source group are marked ready.

A set hint bit for the third source slot pre-readies both the third source and the old destination of the uop, because both name the destination register group.

Pre-readying is enabled by configuration. When it is disabled every source follows the normal rule.

.. _srcreuse-issue:

``IQ_V_ALU``: in-order and speculative
--------------------------------------

``IQ_V_ALU`` must grant strictly in program order, presenting only its oldest entry.

``IQ_V_ALU`` must not gate eligibility on the point of no return. Its entries issue speculatively.

In-order issue is required because a pre-readied consumer can be allocated before its producer
has issued, so the producer must reach the VPU first.

The VPU consumes Issue packets in the order the host issued them.

.. _srcreuse-kill:

Speculation and kill
--------------------

The VPU has no kill input and executes every instruction it accepts. The host must discard the effects
of killed instructions.

Every side-table entry carries the instruction's branch mask, updated like any other branch mask.

The host tracks, for each unresolved branch, whether an HXI uop has been issued while that branch was
unresolved. A branch resolves when its resolution is broadcast, and its tracking bit clears then.

On a branch mispredict the host must mark killed every live HXI tag whose branch mask matches the mispredicted branch.

A killed tag follows the existing kill contract: its Src-Requests are drained with don't-care Src-Data, and its
Writeback is dropped with no register file write, no ROB clear, no group-done and no flag accrual.

A killed tag is freed on its dropped last Writeback beat.

The host must drop the late Writeback of a killed instruction by tag, because the destination physical
register of a killed instruction may already have been reallocated.

.. _srcreuse-vpu:

The VPU cached register file and forwarding
--------------------------------------------

The VPU must contain a cached vector register file of 32 registers, each ``VLEN`` wide, indexed by architectural register number.

The cached register file must be written from the VPU result ports at the cycle a result emerges, and must not
wait for host Writeback credit.

The cached register file must have one write port for each result port, so that results emerging in the same cycle are all written.

A result whose destination kind is not a vector register must not write the cached register file.

The VPU must supply each hinted operand from the cached register file at the operand read, and must not stage it.

The VPU must forward a result emerging in a cycle to a hinted operand read of the same architectural register in that same cycle.

A write of a vec_single_reg merge beat must update the cached register file row it writes.

The data of a vec_single_reg merge beat whose old-destination slot is hinted must come from the cached register file.

An instruction with no unhinted source slot must be accepted into execution without sending any Src-Request.

For a whole-register move and for an instruction that carries its second addend on the third read port, the VS2 hint governs the third read port.

Result forwarding is enabled by configuration. When it is disabled, a hinted operand is read from the cached register file only, and an instruction whose hinted source result emerges in its accept cycle is accepted one cycle later.

With source reuse disabled the VPU must behave as a VPU without a cached register file and must add no stall.

.. _srcreuse-hazards:

VPU register hazards
--------------------

The VPU must keep one pending bit per architectural register, set when a writer is accepted into execution and
cleared when that register's result is written to the cached register file.

The VPU must not accept into execution an instruction whose hinted source registers are pending, unless the result for that register emerges in that cycle.

The VPU must not accept into execution an instruction whose destination registers are pending, unless result forwarding is enabled and the result for that register emerges in that cycle.

The pending check of a hinted source must cover every register of the source group.

The pending check of a hinted source must cover the registers of that source's group and no others.

A cached register file row outside the group of a hinted source must not delay the acceptance of the instruction and must not change its result.

A whole-register move must read and write the number of registers encoded in its instruction word, regardless of the vector register group multiplier in force.

The pending check and the pending bits of a whole-register move must cover only the registers that the move reads and writes.

A pending bit must be set only for a register that the accepted instruction writes.

When a writer is accepted in the same cycle that the result of an earlier writer of the same register emerges, the register must remain pending for the new writer.

A destination register of a vec_single_reg instruction must stay pending until its merge beat is written to the cached register file.

A write-after-read hazard on the cached register file cannot occur, because instructions are accepted in order.
