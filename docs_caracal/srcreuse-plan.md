# HXI source reuse — implementation plan

Branch `ading/Caracal/srcreuse`. HXI = published name of the CII (RTL/docs still say CII).
Status: PLAN, nothing implemented.

## 1. Goal and what changes

Today `IQ_V_ALU` is age-ordered, per-entry past-PNR gated (non-speculative), and an entry
issues only after every source PRN has been written back to the host VRF. A dependent chain
therefore pays VPU latency + WB + host wakeup + grant + Issue FIFO + Src-Request round trip per link.

New model:

| | Today | Target |
|---|---|---|
| IQ_V_ALU order | age-ordered, OOO among ready | **in-order** (head only) |
| Speculation | past-PNR gate, non-speculative | **speculative**, no PNR gate |
| Source ready rule | PRN written back at host | PRN written back **or pre-readied** (hint set at allocation) |
| `src_reuse_hint` | driven 0, ignored | generated at allocation, honoured by VPU; hinted source is **pre-readied** |
| VPU | no register state | 32 x VLEN **cached VRF**, ARN-indexed, written when a result emerges, plus same-cycle result forwarding to operands |

The VPU stays **speculation-unaware**: it executes everything it is given. The host drops
results of killed ops (existing kill contract, `cii.rst` `cii-kill-contract`, extended to branch kills).

Why in-order: a pre-readied consumer can be allocated before its producer issues, so the producer must
issue first; the VPU consumes in FIFO (= issue) order. Sections 3-5 depend on issue order == program order.

## 2. Hint semantics

- One hint bit per source slot, `instr_src_valid[3:0]` = `{VM, VS3/STALE_VD, VS2, VS1}`, matching
  Src-Request lanes 3..0 (`tt_vpu_cii_wrapper_pipelined_top.sv` req_data[0..3]). SV width is 4
  (`CII_NUM_SRC_SLOTS`). **Bit 3 (VM) is always 0: the mask operand is never reused or forwarded in the VPU; `v0` as the mask is always
  pulled from the host.** (`v0` named as an ordinary `vs1`/`vs2`/`vd` operand, e.g. `vmand.mm v1, v0, v2`, is still an ordinary
  hintable source.) `cii.rst`/`spec-cii.yaml` say 3 and need fixing; `VecBundles` already says 4.
- Hint = "this slot's data is in your cached VRF, read it there, do not take it from Src-Data."
- Group granularity: a slot is hinted only if **all** members of its group (`ARN + 0..n-1`) qualify.
- `SCALAR` lane is never hinted.
- **One read per cached value.** After a VPU result writes ARN `a`, the cached copy of `a` may be hint-read
  by exactly one consuming instruction. Another consumer gets no hint and must pull from the host
  (which requires the PRN to be written back there). Enforcement is host-side (3, `used` bit); the VPU never
  destroys the copy on read (so a killed reader cannot strand it).
- Two slots of the same instruction naming the same ARN (`vadd v1,v2,v2`) count as one use; both hinted.

## 3. Host: hint generation and pre-readying (allocation time)

**Pre-readied source.** A source whose most recent producer is a coprocessor (HXI) uop is marked
ready when the consumer is allocated into `IQ_V_ALU`, regardless of whether the producer has issued or
written back. The hint bit for that slot is set at the same time and rides in the IQ entry to the Issue
packet unchanged. The scheduler rule is therefore unchanged: **issue when all sources are ready**; a
reuse operand is ready *by definition* because the VPU supplies it internally.

**Hint generation lives in `VecMapTable`; pre-readying lives in `VecRenameSpace`.** Both are in the vector instance
(`vec_rename`) only, same cycle, same lockstep (`ren2_uops` registered + `dis_fire`). `vl_rename` is untouched.

`VecMapTable` (`rename/VecMapTable.nlhdl.scala`) already has the per-lane combinational reads, the in-bundle prefix
bypass, `br_snapshots` and `rollback`, so the new state gets mispredict recovery and same-bundle handling for free.

State: **two separate per-ARN bit arrays, not extra bits in `map_table`.** The spec says (`rename.d7`) the PRN map is "ONE PRN PER
ARCHITECTURAL VREG and nothing else", and the PRN read path is the design's principal timing risk (perf section), so the PRN
path stays untouched and the new state sits beside it:

- `cop_table`: `Reg(Vec(numArchRegs, Bool))`. The most recent producer of ARN `a` is an HXI uop with a vector dest.
- `used_table`: `Reg(Vec(numArchRegs, Bool))`. The cached copy has already been claimed by a hinted consumer.
- `cop_snapshots`/`used_snapshots`: `maxBrCount x 32` bits each, written on the same `ren_br_tags` event as `br_snapshots`
  (honouring `enableSuperscalarSnapshots` both ways). That is +64 bits per snapshot against 224 for the PRN map (7-bit PRNs),
  about +29% on the term the file says dominates area.
- No committed copy (`com_map_table` side): after `rollback` every `cop` is simply cleared.
- Amend `rename.d7` / `midcore.rst rmt` to scope "nothing else" to the PRN map.

Per-lane state is the existing `scanLeft`: the `remap_table(0..plWidth)` intermediate states already give each lane the table as
older lanes left it, so the new bits get a parallel `reuse_table(0..plWidth)` scan with the same shape, no second prefix fold.
Lane `i`'s hint reads state `i`; lane `i`'s update produces state `i+1`.
`VecMapTable` ports (present only when `srcReuse`; false elaborates bit-identical RTL; `srcReuse` implies the vector
instance, like `exportMemberRdy`):

- `VecMapReq`, `VecMapResp`, `VecRemapReq` are declared **locally in `VecMapTable`** (generated `VecMapTable.scala:35`, `VecMapReq(val emulSz)`),
  not in `VecBundles`: `VecPipeline` part 13 rules they stay local to their producer. `VecMapTable`'s own header/dependencies
  text ("declared in VecBundles") is stale and gets fixed in the same edit. **`VecBundles` needs no change** (it is a dependency
  of effectively every vector node, so staying out of it avoids a tree-wide regeneration).
- `map_reqs` (`VecMapReq`) gains per lane `is_hxi` (consumer-side: `ren2_uops(w).iq_type(IQ_V_ALU)`) and `is_prod` (`is_hxi && dst_rtype === RT_VEC`).
  A non-HXI consumer (vector store, `IQ_V_STORE`/`IQ_V_LOAD`) never gets a hint and never claims; scalar-dest HXI ops
  (`vmv.x.s`, `vcpop.m`) consume but do not produce.
- `VecMapReq` also gains `claim` = `dis_fire(w) && is_hxi`. **Claims and producer updates are applied only on `dis_fire`,
  not on `map_reqs.valid`:** `map_reqs.valid` is `ren2_mask && is_vec` (read side, fire-independent), and BOOM's `dis_stalls` is a
  prefix scan, so a lane can fail to dispatch and retry. Applying `used` before the fire would burn the claim on a lane that has
  to re-rename.
- `remap_reqs` (`VecRemapReq`) gains `is_prod`: the remap installs `cop := is_prod, used := 0` on the group's rows. A non-HXI writer
  therefore clears `cop` with no extra path (it is a remap with `is_prod = 0`).
- `map_resps` (`VecMapResp`) gains `src_reuse_hint[4]` per lane, `{0, lvd group (VS3/STALE_VD), VS2, VS1}` (VM bit constant 0, no VM claim of `used`).
- `cop_clear` (new, Bool): clears every `cop` (section 6).

Rename-order behaviour, per lane through the existing prefix bypass (so a younger lane sees older lanes' `cop`/`used`):

- Producer (`is_prod`, group `lvd..lvd+emul-1`): rides `remap_reqs`, so it is fire-qualified for free: `cop=1, used=0` on every member.
- Any other vector writer (vector load etc.): the same remap with `is_prod=0` writes `cop=0` (the VPU cache is not updated by them, so it is stale).
- Consumer slot, per group: `hint[slot] = is_hxi && qualify[slot] && AND over members (cop && !used)`, where `qualify` is
  `v_uses_vs1` / `v_uses_vs2` (these MicroOp bits already exist, D11) for VS1/VS2, and for lane 2 the
  ARN is always `lvd` (the VPU pulls `VS3_VD` when `rf_rden2` else `STALE_VD`, and both name the `lvd` group). On a hinted
  slot set `used` on those members (`claim`-qualified).
- Hint evaluation reuses the read structure: the member count is a mux over the legal counts 1/2/4/8 and groups are
  EMUL-aligned (RVV), so precompute `elig[i] = cop[i] && !used[i]` on state `i`, AND-reduce aligned chunks of 2/4/8, mux by `emul`.
  No per-member dynamic add.
- Group members use `v_emul` rows for every slot (the map table's existing convention). A source with fewer members than
  `v_emul` (e.g. non-widened `vs1` of a widening op) needs extra rows qualified too: conservative, never wrong.
- Lane 2 may be hinted when the VPU does not pull it (no old-dest need): that burns a claim, never correctness. Tighten later
  if it shows in the numbers.
- Two slots of one instruction naming the same ARN count as one use; both hinted.
- `SCALAR` is never hinted. `pvl` and scalar `.vx/.vf` operands follow the normal ready rule.

**Pre-ready is in `VecRenameSpace`, not `VecIssueSlot`.** That file already qualifies source readiness per slot with the D11
mechanism: `pvs<s>_busy := v_uses_vs<s> && busy` and `vs<s>_rdy` forced ALL-READY for an unencoded source (parts 3, 5, 6).
Pre-ready is the same shape, with one more term, applied after both the busy-table read **and** the in-bundle readiness bypass
(a producer in the same bundle is the common case and must be overridden too):

- `pvs1_busy`/`pvs2_busy` (and `pvs3_busy`): `... && !hint[slot]`. `pvm_busy` and `vm_rdy` are **not** overridden: a masked op still
  waits for the host write-back of its `v0` producer.
- `member_rdy(w).vs1_rdy`/`vs2_rdy`: forced all-ready when `hint[VS1]`/`hint[VS2]`;
  `vs3_rdy` **and** `vold_rdy` when `hint[lvd group]`.
- Controlled by a second knob `srcReusePreReady` (default false) so phase 3 (hints on, readiness unchanged) and phase 5 are separable.
- `VecIssueSlot`/`VecGroupReady` need **no** change for pre-ready: `VecGroupReady` loads its per-member state from `in_member_rdy`,
  so a forced-ready vector means the slot never waits on a group-done for that slot. Late group-dones for the producer
  are harmless.
- The 4 hint bits ride the MicroOp (new 4-bit field `src_reuse_hint`, width `numSrcSlots` from VectorParams, `if (usingRVV) Some(..)`
  and plain/ungated like the other `v_*` fields, so no new gate re-baseline; MicroOp has the widest blast radius in the tree, so
  this forces a regeneration of every dependent and is done once, in phase 2) into the
  IQ entry and out to `VecCiiIssue`, which sends them as `instr_src_valid` (replaces the hard zero at
  `VecCiiIssue.nlhdl.scala:364`).

**Timing:** the file calls this stage the design's #1 timing risk. New depth = state read -> chunk AND-reduce + mux -> readiness
override, in parallel with the busy-table read. The real new path is the serial claim chain: lane `i+1`'s hint needs lane `i`'s
`used` update, which needs lane `i`'s hint, i.e. `plWidth` x (AND-reduce + mux + row-range set). The existing fold is also
`O(plWidth)` with a range compare per member, so the orders match, but **add a rename timing spike (map table + busy table +
reuse bits) before phase 3**, as the file's perf section already requires for rename integration. Short at `coreWidth` 3-4. Fallback if it fails: hint only the first claimant per ARN per
bundle, and/or register `cop`/`used` reads a cycle earlier.

Why a later change of state cannot invalidate an already-allocated hinted consumer C of producer P:
issue is in order, so everything between P and C and everything after C issues in program order. Any younger
writer of `a` reaches the VPU after C's read (WAR free). Anything older than C that squashes also squashes C.

Recovery (see 6): `rollback` from `br_snapshots` restores `cop`/`used` exactly, including un-claiming a wrong-path
consumer's `used`, **except** that a squashed HXI producer may already have overwritten the VPU cache copy.

## 4. Host: IQ_V_ALU in-order + speculative (`VecIssueSlot`/`VecIssueUnit`)

- Remove `pnrGate` for `iq_v_alu`; present only the oldest entry, grant in order.
- **In-order is what makes pre-readying safe:** a pre-readied consumer may sit in the IQ before its producer has
  issued. Program-order issue guarantees the producer is sent first, so the VPU always sees producer before
  consumer. An OOO queue could issue the consumer first and deadlock/forward garbage.
- A producer at the head with unready sources blocks the pre-readied consumers behind it. No deadlock, since the
  producer eventually becomes ready by the normal rule.
- Host busy-table still wakes non-HXI consumers (vector stores/LSU, scalar moves) only on WB, unchanged.
- The segmented-store coprocessor half no longer blocks the head: with no PNR gate it is granted when its own operands are ready
  and writes `pvtmp` early (the LSU half's DGEN waits for the `pvtmp` group-done), so the old head-of-line cost does not apply.
- Spec updated (done): `issue.rst`, `cii.rst`, `execution.rst`, `overview.rst`, `glossary.rst` now state in-order/speculative issue and
  branch kill, and point at the new chapter `docs_caracal/src/srcreuse.rst`.

## 5. VPU: cached VRF, result forwarding and interlocks (hand SV, `src/main/sv/v4/vpu/tt_vpu_cii_wrapper_pipelined_top.sv`)

Scope: only the pipelined wrapper changes. The serial `tt_vpu_cii_wrapper_top.sv` defines the same module name and is the alternative
`addPath` in `VecCiiHost.scala:166-168`; it is not supported with `srcReuse` (assert in the Scala). `tt_vec_top` and `tt_id` are
untouched: hinted data is supplied through the existing `i_vrf_p0/p1/p2_rddata` inputs.

Existing structure (verified): FETCH -> DEC -> REQ -> pq(8) -> slot ring (`NSLOT`=4, `s_p0/s_p1/s_p2/s_vm`) -> EX (`ex_p*` copy on
`drain_fire`) -> WB. `tt_vec_top` reads its operands combinationally in stage 0a (`src*_0a = i_vrf_p*_rddata`), at the iterate
address the wrapper already decodes (`id_vpu_uop_packet.rf_addrp0/1/2`); results leave on four ports (`1c` at stage 1a, `2c` at 2a,
`3c` at 3a, and `div`) each with an `lqid`, already fully merged (tail/mask applied), so the data equals what goes to the host.

**Hinted operands are read at the EX operand read, not staged.** Hinted lanes are never requested (5.2) and never staged; the
operand mux feeding `tt_vec_top` takes them from the cached VRF, or from a same-cycle result port (5.3). That removes any
staging-time fill engine and any need to know a producer has finished before the consumer's slot is filled.

### 5.1 Plumb the hint
- `op_iss_s` gains `hint[3:0]` (bit 3 always 0); `f_op` copies `iss_fifo_data[0].instr_src_valid` (today only `tag`/`instr` are
  copied, so the hint is dropped at fetch). `op_dec_s` gains the derived fields below; `pq_ent_s`, `s_*` slots and `x_*` carry them.
- `op_dec_s` splits the member walk: `max_src_beats` (members to **stage**, unchanged meaning) and new `max_req_beats` (member beats
  to **request**) = max over enabled, **non-hinted** lanes. Zero is legal.
- Tt_vec read ports map to hint lanes as: port p0 = VS1 = `hint[0]`; port p1 = VS2 = `hint[1]`; port p2 = `(p2_is_rs2 || vs3_from_vs2) ? hint[1] : hint[2]`
  (p2 reads the VS2 set for the whole vfadd family and, through `stg_p2 := lane 1`, for `vmv<nr>r.v`; the lane-2 `vd` group otherwise).
  The wrapper must apply the same `p2_is_rs2`/`vs3_from_vs2` mux it already uses for `rd_mem_p2`. Section 11 gives the cache row address.

### 5.2 Request path: a hinted lane is never requested
- `src_en_vs1/vs2/vs3` and lanes 0-2 of `req_data[N].rsp_src_id` gain `&& !hint[N]`; the lane is `NONE`. Lane 3 (VM) is unchanged.
  `req_send` and `REQ_DRAIN_valid` use `max_req_beats`, so an op with no non-hinted lane sends no Src-Request and `req_valid` is never
  raised for it (the existing `q_sent >= max` form already passes a zero-beat op through S_REQ).
- `s_popped`/`pop_found` count against `max_req_beats`; `DRAIN_EX_valid` uses `n_rcvd >= max_req_beats`, plus the hinted-RAW gate (5.4).
- The `dat_beat` staging write gets a per-lane enable `!hint[N]`: today it writes every lane's array on every beat.
- Scalar lane 0 (`scalar_src`) never has a hint.

### 5.3 Cached VRF and same-cycle result forwarding
- **Array:** 32 x 256b. **Reads** (at the 0a operand mux): 3 ports, indexed directly by the ARN `tt_id` already produces
  (`id_vpu_uop_packet.rf_addrp0`, `rf_addrp1`, and the `reg_p2` mux), no member bookkeeping. **Writes:** straight from the four
  tt_vec result ports, **not** from `wb_fire`, so the cache is updated the cycle a result emerges and never waits on host WB credits
  or the result queue `rq`. Row = `darn_by_lqid[lqid]` (new table filled at `drain_fire`, `insn[11:7] + m`, beside `dstoff_by_lqid`);
  write only when `dstkind_by_lqid[lqid] == VEC`. Up to 4 results can emerge in one cycle (1c/2c/3c/div from different in-flight ops),
  so **4 write ports**; WAW gating (5.4) guarantees no two write the same row. INT/FP-dest results do not write it.
- **Forwarding:** for each tt_vec read port, a bypass term `fwd_hit = OR over result ports (lqvld_N && row(lqid_N) == read_ARN)`;
  `vrf_pN_rddata = hint_N ? (fwd_hit ? result_data : cache[read_ARN]) : staged`. A result emerging this cycle reaches the consumer's
  operand in the same cycle, so a producer and its immediate consumer need not go through the cache at all; the cache covers every
  later read (write at result cycle, readable the next).
- **Merge beats (`vec_single_reg`, upper members 1..NM-1):** the data is the undisturbed old dest. If lane 2 is hinted, the merge
  beat's data is `cache[vd + wbx_member]` read at merge time (one read per merge beat, no 8-member snapshot at accept), not
  `wb_olddest`. If not hinted, `wb_olddest` as today. Every merge beat writes its cache row (section 11.6).
- Same-cycle forwarding is a combinational path from the result ports (`1c` result is `dstwr_bitmask_1a & prermw_wrdata_1a ...`, i.e.
  end of the 1a datapath) through a row compare and mux into the next op's 0a. **Timing is the risk.** Knob `srcReuseFwd`; when off the
  bypass term is dropped and the consumer is accepted one cycle later (5.4), reading the cache. Fallback ladder: forward all four
  ports -> forward only the registered `3c`/`div` data -> cache only.

### 5.4 Interlocks (all row-level, no tags)
- **`ex_wr_pend[32]`:** set at `drain_fire` for every dest row of a vector-dest op (`vd .. vd + dst_nm - 1`), cleared when that row's result
  is written to the cache (result emergence; for `vec_single_reg` upper members, the merge beat).
- **Hinted RAW gate (EX accept):** `DRAIN_EX_valid` also requires, for each hinted port, that every source row of that operand group has
  `ex_wr_pend == 0` **or** is emerging this cycle (the same `row(lqid_N)` compare as the bypass; term dropped when `srcReuseFwd` is
  off). In-order accept means every older writer has already been accepted by then, so `ex_wr_pend` sees all of them.
  Group rows are EMUL-aligned, so the check is a masked slice of `ex_wr_pend`, not a per-member walk.
  Cost: the consumer waits until the producer's **last** member row has emerged (conservative for member-aligned chains; a per-op
  "member-aligned" refinement is a later optimisation). For a 1-cycle producer this is already zero-bubble: the consumer cannot be
  accepted before the producer's iteration ends, which is exactly when its last row emerges.
- **WAW:** `DRAIN_EX_valid` also requires no dest row of the new op to be `ex_wr_pend`. The VPU has multi-latency units, so a younger
  same-ARN writer can otherwise finish first and the older write would then clobber the row a later consumer reads.
- **WAR:** free. Accept is in order, so a younger writer's first result emerges after the older reader's iteration; a single op that
  reads and writes the same ARN writes each row after reading it (latency >= 1), same as the original combinational `tt_vec_regfile`.
- **Divides** (variable latency): handled for free, since the gate waits on the actual result event rather than a predicted latency.
- The VPU never clears or invalidates the cache on read; the one-use rule is host-side.
- `$display` under `+verbose` beside the existing lines at the end of the file: hint bits, forwarded/cached read per port, cache write
  row/port, gate cause.

## 6. Speculation handling

- **Per-tag `br_mask`** in the side-table (`VecCiiTagTable`), updated with `UpdateBrMask`; on `brupdate` mispredict
  mark matching tags `killed` (reuse the existing `killed` bit and drain contract).
- **Killed tag behaviour (existing contract, now also for branches):** Src-Request pop + credit + **mandatory
  don't-care Src-Data beat**; Writeback pop + credit, suppress VRF/INT/FP write, `clr_rob`, `VecGroupDone`,
  `fflags`/`vxsat`. The tag is freed on its dropped `last` beat, never earlier.
- DONE: the `rob.io.flush`-only trigger in `cii.rst` `cii-kill-contract` is now scoped to the broadcast kill (`spec-cii.e28`/`e29`; e5/e6/e7 retired).
  Branch kill is per tag by mask, never `kill_all`. `VecCiiTagTable` ORs the same-cycle branch term into the lookup `killed`, so
  `opnd`/`wb`/`done` need no logic change.
- **Cache pollution:** a killed producer's WB still writes the VPU cache, so the restored `cop` bit of an older
  correct-path producer may point at a clobbered copy. A tag can complete and free before its branch resolves, so "any live HXI tag"
  would miss it. `VecCiiTagTable` keeps `br_dirty[maxBrCount]`: bit set at every HXI alloc for each unresolved branch in `alloc_br_mask`,
  cleared by `br_resolve_mask`. `cop_clear = RegNext((br_dirty|alloc set) & br_mispredict_mask != 0)` is high in the `b2.mispredict` cycle and
  clears every `cop` after the restore (`spec-srcreuse.b22`, `e8`, `e9`). Refinement later: clear only ARNs whose mapping changed since the snapshot.
- **Shared (segmented-store) HXI uop:** never hinted, never claims, and clears every `cop` (the VPU writes its result into the cached row
  of its `vd` field). Also keeps the pre-ready override from reaching the store half, which shares the lane's `member_rdy`.
- **`VecMapTable` recovery arms for the bit arrays** (same priority as the PRN map): `mispredict` ->
  `cop := cop_snapshots(br_tag) & ~cop_clear`, `used := used_snapshots(br_tag)`; else `rollback` -> `cop := 0, used := 0`
  (the committed table has no bits); else normal advance via `reuse_table(plWidth)`. Snapshot on `ren_br_tags(i).valid`
  stores `reuse_table(i)`, which includes claims by older lanes in the same bundle. Wrong-path claims vanish with the restore.
- **PRN lifetime:** a killed op's dest PRN is freed and may be reallocated while the VPU is still running it, so
  its late WB is dropped by tag at the host, never written.
- Hinted source reads of killed ops are harmless (they read the VPU cache, not host state).
- fflags/vxsat accumulate at commit in ROB order: killed ops contribute nothing.

## 7. Phasing and gates

0. **Baseline + rename timing spike:** run the current Medium and Mega configs on the vecbench/regression set (cycles, vecIPC, ciirate), and
   prototype the `reuse_table` scan next to the map and busy tables to check the rename critical path.
   Add `useSrcReuse` (Boolean, default false) to `VectorParams`; with it false the elaborated design and cycles
   must match baseline.
1. **Spec/docs:** update `cii.rst`, `issue.rst`, `spec-cii.yaml` (reqs that tag src_reuse = 0, k11/d9/d10, flush-only
   trigger, pnr gating), the `src_reuse_hint[3]` rows in `cii.rst`/`spec-cii.yaml` -> 4 (`VecBundles` `CiiIssueReq` already derives it from
   `CII_NUM_SRC_SLOTS` = 4, so the BlackBox `iss_hint` port is already 4 bits; no packet change). Regenerate reqs (spec-to-reqs).
2. **VPU plumbing, hint still driven 0:** hint carried through the pipeline, cache written at WB, hinted-lane
   path and zero-beat ops implemented but unexercised. Behaviour identical.
3. **`VecMapTable` bits + hint generation, `srcReusePreReady` false:** `cop`/`used`/`src_reuse_hint` in `VecMapTable` (+ `VecRenameSpace` wiring, MicroOp field), hints sent, VPU reads the cache
   for hinted lanes and never requests them. Issue still waits for host WB (hinted source still not pre-readied) so
   the cache is always already written; this validates table, cache write, zero-beat flow and read-once in isolation (forwarding off).
4. **VPU interlocks and forwarding:** `ex_wr_pend` RAW/WAW gate with `srcReuseFwd` off first (consumer reads the cache), then forwarding on; directed tests above.
5. **Enable pre-readying + in-order speculative IQ_V_ALU + branch kill:** the gate that changes timing.
6. **Perf:** compare against phase-0 numbers.
7. Optimisations: (a) multi-use hints, (b) per-ARN instead of clear-all `cop` invalidate on mispredict.

nlhdl: host nodes are `.nlhdl` specs regenerated with `gen-rtl` (per CLAUDE.md: gen-rtl comment policy, gen-rtl on Sonnet,
never regenerate a node in parallel with its dependency). Touched nodes: `VecCiiIssue`, `VecCiiTagTable`, `VecCiiFlush`,
`VecCiiWriteback`, `VecIssueSlot`/`VecIssueUnit` (in-order, no `pnrGate`), `VectorParams`, `VecMapTable` (cop/used bits, hint output), `VecRenameSpace` (`is_hxi`/`is_prod`/`claim` wiring, pre-ready override, `cop_clear` port), `MicroOp` (`nlhdl/pkg/MicroOp.nlhdl.scala`, new `src_reuse_hint`), `hierarchy.yaml`. `VecBundles` and `VecMemberRdy` unchanged.
VPU SV is hand-written. All builds via bsub (`bsub -M 512G`). Cosim: `USE_IMAGE_WHISPER=1`, `run-binary-debug-hex`, one run at a time.

## 8. Test plan (directed, then regression)

- Forwarding: 1c producer -> immediate consumer (same-cycle bypass), 2c/3c producers (accept gap), divide producer, result emerging while the consumer reads a different row (no false hit), two results in one cycle (4 write ports).
- Zero-beat op (every enabled lane hinted), mixed hinted/non-hinted lanes, hinted `vmv<nr>r.v` (p2 from VS2), LMUL=8 hinted operand.
- Back-to-back dependent chain `vadd v1; vadd v2,v1; vadd v3,v2` (hint hit, interlock holds consumer until WB write).
- Reuse-once: P writes v1, C1 and C2 both read v1 -> C2 gets no hint and pulls after host WB.
- WAW: slow op (`vdiv`/`vfdiv`) then fast op, same vd; value after both must be the younger op's.
- WAR: reader of v1 followed by writer of v1 while reader waits on its own producer.
- Branch mispredict with a wrong-path HXI op: results dropped, no VRF/ROB effect, tag freed, table invalidated, correct-path
  consumer falls back to a pull and gets the right value.
- ROB-head flush with ops in flight and hinted slots.
- LMUL=2/4/8 groups, widening (vs2 2x members), `vmv<nr>r.v`, masked op (mask always pulled from the host, even right after a `v0` producer), `STALE_VD` hint on `vta=0`,
  `vec_single_reg` merge beats (reduction, `vmv.s.x`), scalar-dest ops not entering the table, `vstart!=0`.
- Assertions: `VecMapTable`: hint only when `is_hxi` and every member `cop && !used`; claim only on `dis_fire`; `cop` set only via
  `is_prod` remaps. VPU: hinted read only after `done[prod_tag]`; no Src-Request for a hinted slot (host side checks too).
  VecTrace lines for hint, claim and `cop_clear`.
- Full regression + vecbench perf vs phase 0 on Medium and Mega.

## 9. Open questions

1. (Resolved) "Read once" is a host generation rule; the VPU read is non-destructive (`spec-srcreuse.a10`).
2. (Resolved) No head-of-line block from the segmented-store coprocessor half, since there is no PNR gate.
3. v1 clears all `cop` bits on any mispredict of a branch under which an HXI uop issued (loses hints after such mispredicts).
4. Same-cycle forwarding is a combinational path from the tt_vec result ports into the next op's 0a (row compare + mux). Accept it with a
   `srcReuseFwd` knob and the fallback ladder in 5.3, pending a timing spike on the wrapper + `tt_vec_top`.
5. RAW gate waits for the producer's last member row (conservative for member-aligned chains). Member-aligned early accept is a later
   optimisation.

## 10. Implementation order and requirement mapping

Spec: `docs_caracal/src/srcreuse.rst` (new chapter, wired into `index.rst`; `make html` builds). Requirements: `src/main/nlhdl/reqs/spec-srcreuse.yaml`
(family `srcreuse`, 62 reqs, groups a-g; `validate` clean for it). Superseded reqs retired with tombstones: `spec-cii` d2 d3 d4 e3 e4 h12 h13 i5 i7 i13 k11 and
`spec-issue` d5 d6 d7 d15 d16 d17 d18 e12 e13 e14 g21. The `//@req-` tags still on those IDs (`VecIssueUnit`, `VecCiiFlush`, `VecCiiIssue`, `Rob`)
are the retag worklist, cleared as each node is regenerated below.

Each step regenerates nodes with `/nlhdl gen-nlhdl` then `/nlhdl gen-rtl` (sequentially, gen-rtl on Sonnet, never a node in parallel with its
dependency), all knobs default off so the build with `srcReuse*` false must match the pre-change baseline. No comments in Chisel/RTL except
`//@req-` tags. Builds only through `bsub`.

| Step | Feature | Reqs | Nodes / files |
|---|---|---|---|
| F0 | Knobs `srcReuse`, `srcReusePreReady`, `srcReuseFwd` in `VectorParams`; MicroOp `src_reuse_hint` (numSrcSlots wide) | b21 | `VectorParams`, `MicroOp` (one regeneration of dependents) |
| F1 | **`IQ_V_ALU` in-order, no PNR gate** | d1 d2 d3 d4 | `VecIssueSlot` (drop `pnrGate`), `VecIssueUnit` (head-only grant for `iq_v_alu`, drop `rob_pnr_idx`/`rob_head_idx`) |
| F2 | **Branch kill of HXI tags**: per-tag `br_mask`, killed on mispredict, drain + late-WB drop by tag, `cop_clear` raised | e1 e2 e3 e4 e5 e6 e7 b20 | `VecCiiTagTable`, `VecCiiFlush`, `VecCiiOperandServer`, `VecCiiWriteback`, `VecCiiComplete` |
| F3 | **Hint generation**: `cop`/`used` arrays + snapshots + rollback + claim on dispatch fire + `src_reuse_hint` | a6 a8 a9 b1-b19 | `VecMapTable`, `VecRenameSpace` (ports `is_hxi`/`is_prod`/`claim`/`cop_clear`) |
| F4 | Hint into the Issue packet (hint bit 3 = 0); stop driving zero | a1 a2 a4 b21 | `VecCiiIssue` |
| F5 | **VPU**: hint plumbing, request-path skip, zero-beat ops | a3 a5 | `tt_vpu_cii_wrapper_pipelined_top.sv` (hand SV) |
| F6 | **VPU**: cached VRF (3R, 4W), writes from result ports, `darn_by_lqid`, merge beats | f1 f2 f3 f4 f5 f6 f7 f9 | same SV |
| F7 | **VPU**: `ex_wr_pend` RAW/WAW gate (forwarding off) | g1-g6 | same SV |
| F8 | **Pre-ready** (`srcReusePreReady`) | c1-c6 | `VecRenameSpace` |
| F9 | **VPU result forwarding** (`srcReuseFwd`) | f8, g4 | same SV |
| F10 | Perf measurement vs phase-0 baseline; per-ARN `cop_clear` refinement etc. | - | - |

Order rationale: F1-F2 make `IQ_V_ALU` safe to run speculatively before any hint exists; F3-F4 add hints with pre-ready still off; F5-F7 make the VPU
honour them (issue still waits for host write-back, so the cache is always already written); F8 then F9 change timing. F3 can land before F2 only
if mispredicts are not exercised, so keep F2 first.

Viewer: `python3 tools/req-viewer/serve.py --port 8766` (8765 was already held by an older instance with a stale index).

## 11. Stage S3/S4 design note (VPU F5-F7, F9 and pre-ready F8)

Binding spec: `srcreuse.rst` (`srcreuse-preready`, `srcreuse-vpu`, `srcreuse-hazards`), reqs `spec-srcreuse.c1-c9, a3, a5, a10, f1-f14, g1-g8`.
This note supersedes section 5 wherever they differ (section 5 is corrected in place for the two known differences). The read of a cached
row is **non-destructive**; once-only is purely the host's generation rule (`a10`).

### 11.1 Configuration knobs reach the SV
`TTCii` is a `BlackBox`, so the knobs travel as module parameters, not Scala:
- `tt_vpu_cii_wrapper_top` (pipelined file) gains `parameter bit SRC_REUSE = 0` and `parameter bit SRC_REUSE_FWD = 0`; `tt_cii_host_wrap.sv` gains the
  same two and forwards them; `TTCii` is constructed with `Map("SRC_REUSE" -> IntParam(srcReuse), "SRC_REUSE_FWD" -> IntParam(srcReuseFwd))`
  in `VecCiiHost.scala`. The serial wrapper (same module name) declares and ignores them and the Scala asserts `!srcReuse` when it is the
  selected `addPath` (already planned).
- Everything new below sits in `if (SRC_REUSE)` generate blocks. With `SRC_REUSE=0` no cache, no pending bits, no gate and no hint copy
  is elaborated: the netlist is the existing one (`f14`). The pending/WAW gate in particular must NOT exist when 0, since it would
  stall back-to-back same-ARN writers such as accumulator chains.
- `SRC_REUSE_FWD=0` drops the bypass compare and the "emerging this cycle" term of the RAW gate (`f13`).

### 11.2 Hint plumbing (F5)
- `op_iss_s` gets `logic [3:0] hint`; `f_op.hint = iss_fifo_data[0].instr_src_valid` (the field the relay already carries, driven from
  `iss_pkt.src_reuse_hint` by `VecCiiHost.scala:336`). Bit 3 is ignored in the VPU even if set (`a5`).
- `op_dec_s` gets `hint[2:0]` copied from `d_op.hint` plus: `max_req_beats` and the per-lane `req_vs1/vs2/vs3 = en && !hint[n]`.
  `scalar_src` lane 0 is never hinted by the host; the wrapper additionally masks `hint[0]` when `scalar_src` so a mis-hinted scalar is
  still pulled (defence, no spec change).
- `max_req_beats` = max over `req_vs*` lanes of their `*_beats`, and 1 if `en_vm`. It may be 0 (`f11`). `max_src_beats` stays for debug only
  once all users move to `max_req_beats`; every existing use (`REQ_DRAIN_valid`, `req_send`, `s_popped` compare, `DRAIN_EX_valid`
  `n_rcvd >=`) switches to `max_req_beats`. A zero-beat op passes S_REQ in one cycle (`q_sent >= 0` already true), enters the pq and
  slot ring, never matches `pop_found`, and is offerable at EX as soon as ordering and the hazard gate allow.
- `src_en_vs1/2/3` and `req_data.rsp_src_id` lanes 0-2 get `&& !hint[n]` (lane NONE, never requested: `a3`). Lane 3 is unchanged.
- `dat_beat` staging write gets per-lane enables `!hint[n]` (hinted staging arrays hold garbage that is never read).
- Debug `$display` adds the hint and `max_req_beats`.

### 11.3 Cached register file (F6)
- `logic [VLEN-1:0] cvrf [0:31]`, no reset required (rows are only read after a writer set `cop`, which the host guarantees follows a result write).
- **Write ports:** one per tt_vec result port (1c, 2c, 3c, div) plus a 5th for the merge beat (`wbx_active && wb_fire`). Row of a result =
  `darn_by_lqid[lqid]` where `darn_by_lqid[(ldqid + m) % LQ_DEPTH] <= insn[11:7] + m` at `drain_fire`, filled beside `dstoff_by_lqid` for all
  `m < dst_nm`. A port writes only when its valid is high and `dstkind_by_lqid[lqid] == CII_DST_VEC` (`f5`). The write happens in the
  result's emergence cycle and does not look at `rq`, `wb_credit_cnt` or `wb_fire` (`f2`, `f3`). Merge-beat row =
  `insn[11:7] + wbx_member` (use `wbx_row_base` latched at accept); data = the beat's `wb_data` (`f9`). Rows written in one cycle are
  distinct because the pending bit blocks a second writer (`g5`).
- **Read ports (4):** `p0/p1/p2` for tt_vec and `pm` for the merge beat. `cvrf` rows are addressed directly by architectural row number:
  - p0 row = `id_vpu_uop_packet.rf_addrp0`; p1 row = `rf_addrp1`.
  - p2 row = `p2_is_rs2 ? rf_addrp1 : vs3_from_vs2 ? (rd_mem_p2 + cur_insn[24:20]) : rf_addrp2`. (`rd_mem_p2` is the member index and the
    VS2 base is `cur_insn[24:20]`.)
  - pm row = `n_insn_vd + wbx_member` when the executing merge op's lane 2 was hinted (`f10`).
- **Operand mux** (replaces the three assigns at the current `vrf_p*_rddata`): `hintp0 = hint_sel[0]`, `hintp1 = hint_sel[1]`,
  `hintp2 = (p2_is_rs2 || vs3_from_vs2) ? hint_sel[1] : hint_sel[2]` (`f12`), where `hint_sel = ex_offer ? n_ctl.hint : x_ctl.hint`
  (same select as the existing staged read). Then `vrf_pN_rddata = hintpN ? (fwd_hitN ? fwd_dataN : cvrf[rowN]) : <existing staged read>`.
  A hinted read never touches `stg_*`/`ex_*` (`f6`, `f7`). `ex_p*` still receives `stg_*` at accept as today for unhinted lanes.
- **Vec single-reg merge:** unchanged FSM, but `wb_olddest` is captured from `stg_p2` only when lane 2 was NOT hinted; when hinted, the merge beat data
  `= cvrf[pm_row]` (`f10`). `wbx_hint2` latches the lane-2 hint at accept.

### 11.4 Same-cycle forwarding (F9, `SRC_REUSE_FWD`)
- Only the accept cycle needs it: the RAW gate (11.5) guarantees every row of every hinted source group is non-pending, or emerging this
  cycle, at accept; in every later iteration the rows are already in `cvrf`. So `fwd_hitN` is evaluated only while `ex_offer`
  (`fwd_hitN = ex_offer && OR_k(lqvld_k && vec_dst(k) && darn_by_lqid[lqid_k] == rowN)`), and `fwd_dataN` is the matching port's `lqdata`.
  `ex_offer` is a registered-state function so the compare/mux depth is: row compare (5b x4) -> 4:1 data mux -> 2:1 vs `cvrf` read -> existing
  `vrf_pN` fan-in to `tt_vec` stage 0a. That is the path to time; the fallback ladder is: all four ports -> only `3c`/`div` (registered data)
  -> `SRC_REUSE_FWD=0` (consumer accepted one cycle later and reads `cvrf`; `f13`).
- Priority: if two result ports hit the same row (impossible, WAW gate), assert.

### 11.5 Pending bits and the accept gate (F7)
- `ex_wr_pend[32]`: **set** at `drain_fire` for `rows = vd .. vd+wr_nm-1` when `dst_kind == CII_DST_VEC` (`g2`, `g11`), where `wr_nm` is the number of
  rows the op really writes (11.9); **cleared** at a result port write of that
  row (`g3`), except for rows `vd+1..vd+NM-1` of a `vec_single_reg` op, which clear on their merge-beat write (`g8`). With `SRC_REUSE_FWD` a set and a
  clear of the same row can land in the same cycle (11.9); the set must win (`g13`).
- `DRAIN_EX_valid` gains, only when `SRC_REUSE`:
  - `raw_ok`: for each hinted lane with its source group `[rowbase, rowbase+nm)` (EMUL-aligned, group size from `max(vs?_beats)`), every row has
    `!ex_wr_pend[r] || (SRC_REUSE_FWD && emerging(r))` (`g4`, `g7`); `emerging(r)` is the same row compare as 11.4. For the lane-2 old-destination
    group the rows are `vd..vd+dst_nm-1`; for the p2-is-rs2 and whole-register-move cases the VS2 group.
  - `waw_ok`: no row of `[vd, vd+wr_nm)` is `ex_wr_pend`, except under `SRC_REUSE_FWD` a row whose result emerges this cycle (`g12`); vector-dest ops only.
  - Both terms sit on the VALID side with the existing `lq_space_ok`/`merge_block` terms (tt_id accepts on rts&rtr alone).
- Accept is in program order (slot ring, `g6`), so every older writer has already set its pending bits when a younger op is checked. WAR cannot
  happen (the older op finishes iterating before the younger is accepted: `ex_offer` is held off while `id_replay`).
- Hinted RAW gate vs divides and multi-latency units: waits on the actual emergence event, so no latency prediction.
- Killed ops: the VPU does not know about kills; they write `cvrf` and clear their pending bits like any op. The host's `cop_clear` (b22) covers
  the polluted rows.

### 11.6 Merge-beat details
`merge_block` already serialises one multi-member `vec_single_reg` merge at a time. Member 0 writes `cvrf` from its result port as any result. Rows
`1..NM-1` are written by the merge beat through the 5th port at `wb_fire`, after the existing credit wait; their pending bits therefore also
wait for host WB credit, which is conservative but keeps `pm` and the host data consistent. If lane 2 was hinted the merge beat rewrites the
row with its own value (idempotent).

### 11.7 F8 pre-ready (host, nlhdl `VecRenameSpace`)
Specified in the `VecRenameSpace` nlhdl (`preReady = reuse && srcReusePreReady`): the hint bits clear `pvs1/2/3_busy` and force `vs1_rdy/vs2_rdy/vs3_rdy`
and `vold_rdy` (bit 2 -> both `vs3_rdy` and `vold_rdy`) ready for every member, after the busy-table and in-bundle bypass terms. `vm`/`vtmp` untouched.
Why it is safe: `IQ_V_ALU` is in-order, so an older HXI producer always reaches the VPU first; the VPU gate in 11.5 then holds the consumer until the
producer's result is in (or emerging into) `cvrf`.

### 11.8 Risks
1. Forwarding path timing (11.4): worst new path. Ladder above.
2. `cvrf` is 32x256 flops with 4 reads and 5 writes: area, and the 4 write-data muxes per row.
3. The `ex_wr_pend` conservatism: a consumer waits for the producer's last row, not the member it reads. Member-aligned chains lose ~NM-1 cycles at LMUL>1.
4. `p2` special cases (`p2_is_rs2`, `vs3_from_vs2`): a wrong row mapping silently reads a stale row; cosim covers it only if a kernel hits it (`vfadd` chain, `vmv<nr>r`). Add directed tests.
5. Host/VPU contract: a hint on a row the VPU never wrote (host bug or killed-then-rolled-back chain) reads garbage; the host clears `cop` on mispredict/flush (b22/b16) to prevent it. Add a VPU debug assertion that a hinted row was written at least once since reset (sim only).
6. The `srcReuse=false` identity depends on every new item being inside `SRC_REUSE` generate blocks (including the whole-register-move `dst_nm` decode in 11.9).
7. 11.9 `g13`: the WAW pass is only correct while the set-after-clear order holds and no older writer can emerge a row twice; the single-pending-writer-per-row invariant is what guarantees the second.

### 11.9 Row accounting for whole-register moves, and the same-cycle WAW pass (g9-g13)
**Whole-register moves (the `sr3_lmul` hang).** `vmv<nr>r.v` ignores the group multiplier in `vtype`; it reads and writes `nr = insn[17:15] + 1`
rows (the `vs1` field encodes `nr-1`). `dec_ctl.dst_nm`, `vs2_beats` and `vs3_beats` come from `vtype` LMUL (`lmul_beats`), so at `vlmul=4` a `vmv2r`
set `ex_wr_pend` for 4 rows while the VPU emitted 2 results; rows `vd+2`, `vd+3` stayed pending and the next op hung in the gate. Rule for the RTL
(`g9`, `g10`, `g11`):
- In the decode, when `whole_reg_move`, and under `SRC_REUSE` only (the `SRC_REUSE=0` netlist is unchanged, `f14`): `dst_nm = vs2_beats = vs3_beats = nr`.
  Everything that already keys on `dst_nm` (the per-lqid tables, `darn_by_lqid`, pending set, `last_by_lqid`) then follows without a second term.
- `raw_m1` (the `p2` VS2 group of a whole-register move) and `waw_ok` use `nr` rows; `raw_m2` is zero for a whole-register move (no VS3 pull).
- Pending is set for exactly the rows the op writes and each is cleared by that op's own result write, so no pending bit can outlive its op.
- Verification should run `sr3_lmul` on the `srcReuse=false` simv: the same `dst_nm`/`last_by_lqid` mismatch may already be latent there; if so it is a
  pre-existing bug to report separately, not part of this change.

**Same-cycle WAW pass (`g12`, `g13`).** The wrapper accepts at `drain_fire` (EX entry); a result emerges on a `1c/2c/3c/div` port at least one cycle
after accept, so the new op's first write to any row lands at cycle `>= t+1`. An older writer whose result emerges at cycle `t` writes `cvrf` at the end of `t`.
Writes to a row are therefore ordered older-then-newer, and the older result is not clobbered. Checked against the RTL:
- The clear (`res_v`) and the set (`drain_fire`) share one `always_ff`; the set is the later assignment, so it wins. `g13` makes that an obligation:
  keep the set after the clear, or the new writer's pending bit is lost and a reader sees the row clean while the new result is in flight.
- Merge rows are safe: `emerg_mask` is built from result ports only, and a `vec_single_reg` op's rows `1..NM-1` are cleared by `merge_wr`, never by a
  result port, so they are never "emerging" and still stall a younger writer until the merge beat lands (`g8`).
- `darn_by_lqid` is overwritten at the accept edge while the emerging result reads it combinationally in cycle `t`: the older value is seen. lqids in
  flight are distinct, so no aliasing.
- With `SRC_REUSE_FWD=0` there is no pass: a pending row whose result emerges this cycle still blocks (`g12`), because the consumer reads the cache only.
RTL change: `waw_ok = (dst_kind != VEC) || ((grp_mask(vd, wr_nm) & ex_wr_pend & ~(SRC_REUSE_FWD ? emerg_mask : 0)) == 0)`, i.e. use `pend_raw` (already
masked this way) instead of `ex_wr_pend`. Replace the sim-only assertion "writer accepted onto an emerging row" (tag `g5`): with `SRC_REUSE_FWD` it must be
removed, and with `SRC_REUSE_FWD=0` it stays as an assertion that cannot fire. Retag both `g5` sites in the SV to `g12` (the SV is outside the validator's scan, so
a stale `g5` tag will not be flagged).
Effect: an accumulator chain (`vfmacc v8` after `vfmacc v8`, hinted old dest) no longer waits an extra cycle behind its producer: RAW passes by forwarding
and WAW passes by this rule. Timing: `emerg_mask` already feeds `raw_ok`; it now also feeds `waw_ok`, same endpoint (`DRAIN_EX_valid`), no new path class.

### 11.10 Per-slot source groups (h1-h12, g14, g15)

**Why.** One `src_emul` (`max(v_emul, LMUL count)`, doubled for narrowing and
`vrgatherei16`) was applied to both `vs1` and `vs2`. A one-register source (`vredsum`
`vs1`, `vmv.x.s` `vs2`) was treated as an LMUL-register group, so a neighbouring row that
is not `cop` or is already `used` cost the hint, and every hinted claim burned `used` on
rows nobody reads. `conv1d` loses about 10 cycles per group to the two unhinted ops.

**Host.** `VecRenameSpace` derives `src1_emul` and `src2_emul` per slot (the table is in
`VecRenameSpace.nlhdl.scala`; first matching row wins, `N` = LMUL register count, 1 when
fractional, `W` = `min(2N, 8)`, `D` = `max(v_emul, N)`):

| Op class (from `funct6`/`funct3`/`vs1sel`) | `vs1` | `vs2` |
|---|---|---|
| reduction (`f6[5:3]==0` OPMVV; `f6` 0x01,0x03,0x05,0x07,0x31,0x33 OPFVV; `f6` 0x30,0x31 OPIVV) | 1 | D (= N) |
| mask-logical (`f6[5:3]==3`, OPMVV) | 1 | 1 |
| `vcompress` (`f6` 0x17, OPMVV) | 1 | D |
| `vmv.x.s`/`vfmv.f.s`/`vcpop`/`vfirst` (`f6` 0x10, OPMVV/OPFVV) | unused | 1 |
| `vmsbf`/`vmsof`/`vmsif`/`viota` (`f6` 0x14, OPMVV, `vs1sel` 00001/00010/00011/10000) | unused | 1 |
| whole-register move (`f6` 0x27, OPIVI) | unused | `v_emul` (= nr) |
| narrowing (`f6` 0x2c..0x2f OPIVV/OPIVI/OPIVX; `f6` 0x12 OPFVV `vs1sel[4]`) | N | W |
| wide-`vs2` widening (`f6` 0x34..0x37 OPMVV/OPMVX; 0x34, 0x36 OPFVV/OPFVF) | N | W |
| `vrgatherei16` (`f6` 0x0e, OPIVV) | W | N |
| other widening (`f6[5:4]==3` OPMVV/OPMVX/OPFVV/OPFVF; `vfwcvt`) | N | N |
| anything else (default) | D | D |

The old-destination slot keeps `emul` (the destination group). `VecMapTable` takes the two
fields in `VecMapReq`, qualifies each group with its own count, and `used` is claimed on
exactly the registers of the hinted slot's group (`inS1`/`inS2` use `src1_emul`/`src2_emul`).
`VecBundles` is still unchanged.

**VPU.** The pending check (`raw_m0`/`raw_m1`/`raw_m2` in the wrapper) must cover the same
per-slot group and no more: today `raw_m0` uses `vs1_beats` and `raw_m1` uses `vs2_beats`,
which are LMUL-based (`vs2_wide` doubles). Under `SRC_REUSE`, use the row count of the table
above for each hinted slot: 1 for the one-register classes, `W` for narrowing, the
wide-`vs2` forms and the `vrgatherei16` index, `N` otherwise, `nr` for whole-register moves.
This is a subset of today's rows, so it cannot add a stall or a deadlock. Rows of a hinted
slot beyond its group may be read from the cached file by the beat loop; the data is
don't-care (tt_vec consumes one element or one mask register for those classes), and those
rows must neither delay acceptance nor change the result (g15). `SRC_REUSE=0` is unchanged.

**Risks.**
1. The `funct6`/`funct3` decode in the rename lane must agree with `VDecode` and with the
   VPU decode. The host `VDecode` classifies `f6` 0x30/0x31/0x33 with OPMVV/OPFVV as
   "widening reduction", which are `vwaddu.vv`/`vwadd.vv`/`vwsub.vv` in RVV 1.0 (the real
   widening reductions are OPIVV/OPFVV). The table above uses the RVV encodings; if `VDecode`
   is wrong, the destination group of those three widening adds is already wrong, outside
   this change. The RTL agent must not copy `VDecode`'s `is_widening_reduction` into the
   rename lane.
2. An unrecognised class falls to `D`, which is the previous behaviour: a lost hint, never
   an unsound one. `vzext`/`vsext` and `vfunary1` ride the default.
3. Slots in the one-register classes whose source register is also written by an in-flight
   group op of larger EMUL (e.g. `v11` part of an LMUL2 write) are now hinted from `v10`
   alone; the `cop`/`used` state of `v11` stays untouched, which is the intended effect.
4. Directed test: `vredsum`/`vmv.x.s` chains at LMUL2/4/8 (hint expected on the one-register
   slot), a narrowing op after a wide producer, `vmv1r` at LMUL4 with a hinted `vs2`, and
   `vcompress` with a hinted mask `vs1`. Golden model `hint_golden.py` must use the same
   table.
