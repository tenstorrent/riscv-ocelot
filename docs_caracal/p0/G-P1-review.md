# G-P1 cross-review: hxi2 vs crypto-hxi vs RTL

Reviewer: second Architect. Read-only. Paths relative to `generators/boom`. `hxi2.rst` = `docs_caracal/src/hxi2.rst`, `crypto.rst` = `docs_caracal/src/crypto-hxi.rst`. Generated Scala = `src/main/scala/v4/...`.

Verdict: **FAIL (6 blocking defects, 6 non-blocking).** The shared-IQ design is sound and its RTL premises hold (items 1, 2, 4). The two specs disagree on lane count and Zvkb gating, the generated-RTL behaviour of the PNR gate and of per-source EMUL is described wrongly, and the wave order has parent/child collisions.

## Per-item verdicts

| # | Item | Verdict |
|---|------|---------|
| 1 | FC_FDV unused by vector ops; only `cii` drives `iq_v_alu.fu_types` | PASS |
| 2 | `VecCiiOperandServer` serves any `op_id` on any lane (crypto E4) | PASS |
| 3 | Cross-spec agreement | FAIL (D1, D2, D3, D10) |
| 4 | `numHxi=1` identity argument | PASS with two gaps (D9, D12) |
| 5 | Liveness | PASS on the cycles examined, FAIL on the PNR/gate description (D4) |
| 6 | Ownership and regeneration order | FAIL (D5, D6, D7, D8) |

### 1. FC_FDV alias: PASS
- `FC_FDV = 7` (`src/main/scala/v4/common/consts.scala:142`). Its only consumers are scalar: `exu/decode.scala:284-287,531` (FP div/sqrt, `IQ_FP`) and `exu/execution-units/execution-unit.scala:649-669` (FP exe unit). Nothing under `v4/vec/generated` references it.
- `iq_v_alu.io.fu_types(0)` is driven only by `cii.io.fu_types` (`v4/vec/generated/VecPipeline.scala:171`). That signal is `UIntToOH(FC_ALU)` gated by `advertise` (`cii/VecCiiIssue.scala:111`).
- `iq_v_load` and `iq_v_store` get a compile-time constant AGEN/DGEN (`VecPipeline.scala:545-550`). No other driver exists.
- Vector decode only sets `FC_ALU`, `FC_AGEN` or `FC_DGEN`. `VecDecode.nlhdl.scala:188` zeroes the scalar-derived bits on a recognized lane. `decode.scala:530-531` derives `iq_type(IQ_FP)` from the scalar `cs.fu_code` before the vector merge, so a post-merge `FC_FDV` bit cannot leak into `IQ_FP`.
- Caveat: `VecIssueUnit.scala:399` matches `fu_code` bit-for-bit against `fu_types`. The alias is therefore safe only because `VCryptoDecode` clears `FC_ALU` (hxi2 b7 states this) and `v_is_whole_reg` stays 0 (see D11).

### 2. OperandServer lane/op_id freedom: PASS (E4 discharged)
- `cii/VecCiiOperandServer.scala:84-96`: every lane has its own `src_lookup` with `req.tag`, `req.op_id` and `req.op_offset`.
- `cii/VecCiiTagTable.scala:225-296`: per-lane `switch(req.op_id)` over ids 0-6. Id 1 is VS1, 2 VS2, 3 VS3, 4 VM, 5 SCALAR, 6 STALE_VD. These match `crypto.rst` (VS2=2, VS1=1, STALE_VD=6, SCALAR=5).
- Four STALE_VD requests in one beat are legal: lookup is per lane and the unused-source assertion (`TagTable.scala:302-305`) is per id.
- The VRF read is registered once (`VecRegFile.scala:165-168` is a `RegNext`). Banks are width-sliced with no per-port arbitration (`:158-160`), so the "static partition, no arbitration" claim holds.
- Hard-coded limit: `VecCiiOperandServer.scala:55-56` has `require(numSrcLanes == 4)`. W7 must delete it (hxi2 W7 says "numSrcLanes parameter" but not the require).

### 3. Cross-spec agreement
| Topic | hxi2 | crypto | Verdict |
|---|---|---|---|
| Host wrapper / selection | New SV node `tt_cii_host_wrap_crypto`; `tt_cii_host_wrap` text unchanged (`hxi2.rst:138,263`) | `tt_cii_host_wrap` selects the coprocessor with one generate `COPROC_KIND` (`crypto.rst:122`; yaml c1) | CONFLICT (D3) |
| Src-Request lanes on port 1 | 3 lanes (R9-R11); lane 3 tied to zero (`hxi2.rst:129,147,151,302`) | Uses all 4 lanes (`crypto.rst:141-142`): phase A/C pull 4 STALE_VD per beat (`:444`); M2 SCALAR on lane 3 (`:740`) | CONFLICT (D1) |
| Zvkb gating until M2 | `VCryptoDecode` recognizes Zvkb unconditionally; no `hxi1Zvkb` anywhere (`hxi2.rst:59`; grep of both yamls is empty) | E1: P3 must gate Zvkb behind `hxi1Zvkb`, default off (`crypto.rst:826-827`, `:703`); `ENABLE_ZVKB=0` makes Zvkb unrecognized | CONFLICT (D2) |
| Unrecognized or illegal-at-execute op | Contract h1/h3: full member set with old-vd data, `last` on the final beat (`hxi2.rst:177-179`) | `unk` emits ONE `wr_en=0` beat (`crypto.rst:383-385`); bad-SEW or `eg_len=0` copies old vd | Minor (D10) |
| `hxi_id`, port and lane numbering | Port 0 is `cii`, port 1 is `cii1`; group-done lane 3 | Does not mention `hxi_id`; none needed | OK |
| Credits | 16 per channel; tag table 16 tags | Issue FIFO 16, `req_credit_cnt` 16, Src-Data FIFO 16, `wb_credit_cnt` 16 (`crypto.rst:605-628`) | OK (`CII_N_*_CREDITS = 16`, `CII_TAG_W = 4`, `tt_cii_caracal_pkg.nlhdl.sv:200,234`; neither spec states the tag width) |
| vd-as-source / STALE_VD | `v_uses_vs3 = 1` for every op, which makes `STALE_VD` `read_vrf` true (`TagTable.scala:291-292`) | Always pulls STALE_VD for members `0..EM-1` | OK |
| Writeback of all EMUL members | One beat per member, `last` on the final beat | Walks members ascending, `last = (m == EM-1)` | OK ("any order" in hxi2 is looser than the wrapper) |
| `op_id` / `op_offset` | VS1/VS2/VS3/STALE_VD, per-slot member | Same ids, `op_offset` = member | OK |
| Flush and kill, wrapper behaviour | Port 1 non-speculative; only a ROB-head flush kills; killed tags drain with dummy Src-Data (`SEL_DONTCARE`, data 0) and suppressed effects | No kill input; drains killed ops like live ones; X is never read by control | OK |

Notes on the OK rows:
- Host dummy data is 0, not X (`OperandServer.scala:150-152`), which is stronger than what crypto assumes.
- The wrapper does nothing on a host flush. Both specs agree.
- The junk-drain bound in `crypto.rst:649-650` ("up to four junk ops") is correct.

### 4. `numHxi=1` identity: PASS, two gaps
- Clause 1 (instance existence or a Scala Boolean) holds. `FC_HXI1` as an alias adds no constant. `IQ_SZ` and `FC_SZ` are untouched.
- Clause 2 holds. Today's read and write counts are 9 and `1 + lsuWidth` (`VecRegFile.scala:107,113`). `numVecWbPorts` and `numVecClrPorts` are read only by name (`VecPipeline.scala:63,100-114,160,562`; `rob.scala` 2 refs).
- Gaps (D9, D12): the identity argument does not say that the `hxi_id == k` grant acceptance in `VecCiiIssue` (W7) is a Scala-Boolean-gated term. It also does not say that `require(numSrcLanes == 4)` becomes a port-0-only constant.

### 5. Liveness (cycles I tried to construct)
1. **VRF.** Static partition, no shared port (`VecRegFile.scala:142-160`). No cycle.
2. **Credit and tag starvation across ports.** Each port advertises from its own registered gate. `VecIssueUnit.scala:395-420` skips a non-matching entry and grants a younger matching one. No HOL block without `srcReuse`.
3. **`srcReuse` HOL.** `VecIssueUnit.scala:348-355` makes `older_pending` global (`inOrder = isAluQueue && srcReuse`). The per-port split in E4 is necessary and sufficient. Without it an older port-1 entry waiting on a credit blocks every younger port-0 op.
4. **Port-1 op older than a vector load or store.** The old-dest group (`rdy_vold`, `VecIssueSlot.scala:372-382`) and VS3 are produced only by older ops. Crypto holds no LSU, LCB or D$ resource, so the vd-source stall has no cycle with loads or stores.
5. **LCB / ROB head wedge from non-speculative port-1 ops waiting on older branches.** An older branch can depend on a vector-to-scalar op (vmv.x.s or vcpop on port 0). That op is older than the crypto op, so it is already dispatched and in the queue ahead of it. Dispatch is in order, so no cycle. PNR and `br_mask` wait only on older ops.
6. **Shared grant read path** (INT lane 4, `pvl`, CSR): one grant per cycle gives one requester, so no contention.
7. **Flush while tags drain:** the wrapper never drops `last` (`crypto.rst:651-652`). Host side is as port 0.
8. **Two-ports-same-cycle grant misaccounting:** safe only if `VecCiiIssue` qualifies its credit and tag decrement with `hxi_id == k`. hxi2 W7 and d5 say "accept a grant only when hxi_id matches". Keep the wording but see D9.
9. **Plusarg hole (D4):** `vec_no_pnr_gate` would let port 1 issue speculatively. A branch-killed port-1 uop has no kill state in its tag table, so it hangs or corrupts.

No deadlock found. The remaining coupling is the throughput one hxi2 already admits (16 shared slots, one grant per cycle).

### 6. Ownership and regeneration
- Owners: every hxi2 yaml req has an owner node that appears in the node list (VectorParams, ScalarOpConstants, VCryptoDecode, DecodeUnit, VDecode, MicroOp, VecMapTable, VecRenameSpace, VecIssueSlot, VecIssueUnit, VecCii*, `tt_cii_host_wrap_crypto`, VecRegFile, Rob, VecPipeline, BoomConfigMixins).
- Gap: nodes in the change list with NO requirement owner: VecGroupReady, VecBusyTable, VecBundles, BoomCoreParams, BoomCore, hierarchy.yaml.
- Crypto yaml owners (`wrapper`, `decode`, `req_seq`, `steer`, `rbuf`, `ring`, `wb_seq`, `pe_push`, `lane_perm`, `zvkb`, `vendor`, `tb`) are sub-blocks. None is a node in `hierarchy.yaml`, and crypto-hxi has no node list or wave order. Acceptable for hand-written SV, but state it.
- Wave order has defects D5-D8 below.

## Concrete spec defects and proposed fixes

**Blocking**

- **D1. Lane-count conflict (hxi2 3 lanes vs crypto 4 lanes).** hxi2 gives port 1 three Src-Request lanes and ties lane 3 to zero. crypto-hxi pulls four STALE_VD members per beat in phases A/C and puts the Zvkb `.vx` SCALAR on lane 3. As written, lane-3 requests are dropped and the wrapper hangs or corrupts. Fix (recommended): rewrite crypto-hxi `crypto-pull` to 3 lanes (phase A/C pull 3 members per beat, phase B uses lanes 0-2, `.vx` SCALAR rides lane 2 of beat 0 because `.vx` has no VS1; `ord` FIFO `kind[3]`, `crypto-steer` lane loops, yaml f4/f5/h3/o3 and E4). Alternative: give port 1 a fourth read port (R12) and `numSrcLanes = 4`. Owner must decide; the 3-lane edit costs only copy-phase bandwidth.
- **D2. Zvkb gating missing in hxi2.** With `ENABLE_ZVKB = 0` the wrapper turns any Zvkb op into a single `wr_en=0` beat, so `vd` is garbage for a legal instruction. Fix: add `hxi1Zvkb: Boolean = false` to `VectorParams`. Gate the Zvkb terms in `VCryptoDecode` and in the `VDecode` exclusion. When `usingHxi2 && !hxi1Zvkb`, Zvkb encodings must be illegal at decode, not claimed by `VDecode` (today they would execute on the VPU as garbage). Drive the BlackBox `ENABLE_ZVKB` parameter from it. Add a requirement and an owner in both yamls.
- **D3. Wrapper-selection conflict.** hxi2: distinct SV `tt_cii_host_wrap_crypto`, existing wrap untouched. crypto-hxi: one generate `COPROC_KIND` in `tt_cii_host_wrap`. Pick one and fix `crypto.rst:121-122` and yaml c1, or fix hxi2 e14/e15/W2. Recommendation: keep hxi2's separate wrapper (it preserves the `numHxi = 1` filelist and wrap text identity). Also state who owns the SV resource list: the second BlackBox class needs its own `addResource` set, so the shared `tt-cii` files are added twice. State that Chisel dedups by path, or share one resource helper.
- **D4. PNR gate text does not match the RTL.** hxi2 says port 1 is "past-PNR gated in every configuration" and that port 0 loses "the past-PNR gate" under `srcReuse`. Actual: `VecIssueSlot.scala:560,577-587` uses `brResolved` (`br_mask == 0 && !killed`), not past-PNR, when `!srcReuse`. Past-PNR applies only under the `+vec_strict_pnr` plusarg. Under `srcReuse`, `eligible := request` has no gate at all for any entry. `+vec_no_pnr_gate` (`:580-582`, "measurement only") removes the gate entirely. Fix: specify the port-1 term explicitly:
  - `!srcReuse`: `brResolved`.
  - `srcReuse`: `pastPnr && brResolved`.
  - The two plusargs must be forced off for `hxi_id = 1`, or removed when `usingHxi2`.
  - Reword "non-speculative" to "branch-non-speculative": a granted port-1 uop can still be killed by an older exception flush, which the kill contract already covers.
- **D5. Per-source EMUL for `.vs` is under-specified.** hxi2 describes only "the non-reuse mapper". Under `srcReuse` the mapper uses `src2_emul` computed from the instruction bits (`VecRenameSpace.scala:224-298`) for every vector uop, port 1 included. The dispatch readiness logic also uses `v_emul` for vs2 in three places that W3 does not list: `bypassHit` over `m < emul` (`:462-466`), `pvs2_busy_n`, and `vs2_rdy(m)` per member (`:499-505`). Without a fix, `.vs` with vs2 near v31 or at LMUL=8 waits on non-existent members. Fix: for `v_vs2_single`, force `src2_emul = 1` on the reuse path, force `emul = 1` in the vs2 `bypassHit` and `vs2_rdy_n` (members `m > 0` read as ready), and make `VecBusyTable.pvs2_busy` read one member. Add VecBusyTable and the VecRenameSpace readiness terms to W3 and add requirements. The W4 `VecGroupReady` change is probably unnecessary, because the slot already supplies `members` (`VecIssueSlot.scala:305`, `members := v_emul`); make `VecIssueSlot` pass `Mux(v_vs2_single, 1, v_emul)` instead.
- **D6/D7/D8. Wave order and node list.**
  - D6: `VecRenameSpace` (W3) instantiates `VecMapTable` and `VecBusyTable` (also W3). `VecRegFile` (W3) instantiates `VecRegFileBank` (W3). `hierarchy.yaml` lines for these `instantiates`. This violates hxi2's own rule that a node never regenerates in the same wave as a node it depends on. Fix: `VecMapTable`, `VecBusyTable` and `VecRegFileBank` to W2 or earlier, `VecRenameSpace` and `VecRegFile` to W3/W4.
  - D7: `hierarchy.yaml` is last (W10), but gen-rtl for `VCryptoDecode`, `tt_cii_host_wrap_crypto` and `cii1` needs their hierarchy entries and `depends_on`. Move it to W0, together with the reqs yaml entries.
  - D8: the blast-radius section names `VecGroupCopy`, `VecLsu`, `VecStoreDgenPath`, `VecBusyTable` and `VecRenameSpace` as regenerate-required, but the generated Scala for the first three has no textual reference to `numVecWbPorts`/`numVecClrPorts` (only nlhdl comments). Either drop them from the blast radius and say no textual change, or add them to the node list. Rob has 2 generated references, not nine.

**Non-blocking**

- **D9.** hxi2 W7 for `VecCiiIssue` should say the `hxi_id == k` grant-accept term and the `FC` bit parameter are Scala-Boolean-gated so port 0 stays text-identical at `numHxi = 1`. `VecCiiOperandServer`'s `require(numSrcLanes == 4)` (`:55-56`) must become "4 for port 0, 3 (or the D1 outcome) for port 1".
- **D10.** Align the contract with the `unk` path: either hxi2 h1/h3 excludes decode-impossible `unk` ops, or crypto-hxi `unk` emits the full member set with `wr_en=0`. After D2 the path is unreachable at the host; make crypto-hxi say so.
- **D11.** hxi2 d11 ("slot waits `rdy_vold` for every port-1 op") is already true for ALU slots because `used = !v_is_whole_reg` (`VecIssueSlot.scala:386-387`). State instead that `VCryptoDecode` must set `v_is_whole_reg = 0`, and drop d11 as a slot change.
- **D12.** Port-1 uops reaching `VecMapTable`/rename must not be mis-decoded by the funct6/funct3 EMUL table: verify and state that for `hxi_id = 1` the `src1_emul`/`src2_emul` terms resolve to `v_emul` (the funct3 = 010 encodings of vsha2/vsm3/Zvkb do not currently collide with the widening cases, but that is accidental).
- **D13.** Cosim and Whisper: crypto E3 (member-indexed `debug_wb_vec_*`) is still open, and A0.5 says Whisper has not yet executed Zvk ops. hxi2 should say whether `+verbose` cosim is expected to compare port-1 writes.
- **D14.** Masked Zvkb (E3) is architecturally legal and the spec makes it a trap. Keep as an explicit owner-signed limitation in the ISA string and the test plan.

## Owner decisions needed
1. D1: 3-lane crypto request program (recommended) or a fourth read port.
2. D3: separate wrapper vs `COPROC_KIND` generate (recommended: separate wrapper).
3. D2: confirm `hxi1Zvkb` default-off and that Zvkb is illegal in M1.
4. D4: confirm the port-1 gate terms and that the two PNR plusargs are disabled for port 1.
5. E1 (FC alias): verified safe by the checks above. E4 (per-port `older_pending`): confirmed necessary; the srcreuse-family owner must approve.
6. E2 and E3 as in hxi2: floor-truncation for non-multiple `vl` and `vstart`, and the masked-Zvkb limitation.

---

# Round 2 (re-review of the fixed specs)

Files re-read: `hxi2.rst` (343 lines), `crypto-hxi.rst` (861), `spec-hxi2.yaml` (130 reqs), `spec-crypto-hxi.yaml` (73 reqs), against the same RTL.

**Verdict: PASS with 4 minor items (N1-N4), none blocking.** D1-D8 and D10-D12 closed; D9 closed in hxi2 text; D13 and D14 are recorded and owner-signed.

## D1-D14 status
| Def | Status | Evidence |
|---|---|---|
| D1 lanes | CLOSED, one new edge case (N1) | `hxi2.rst:139,147`; `crypto-hxi.rst:142-143,457-464`: 3 lanes, phase A/C three per beat, phase B uses lanes 0-2, lane 3 `CII_SRC_NONE`=0 (`tt_cii_caracal_pkg.nlhdl.sv:324`). yaml e18, c3, f4, f5, o3 updated. |
| D2 Zvkb | CLOSED | `hxi1Zvkb` in `hxi2.rst:30` (VectorParams), `:61-65`, drives `ENABLE_ZVKB`; yaml a14, b23-b26, crypto o1; shim asserts equality (crypto c5). `VDecode` excludes Zvkb when `usingHxi2`. |
| D3 wrapper | CLOSED | crypto `:122-123,149-157` and yaml c1/c4/c5 now use the separate `tt_cii_host_wrap_crypto`; shared resource helper stated. |
| D4 PNR gate | CLOSED | `hxi2.rst:102`: port 1 = `request && brResolved` in every mode; `+vec_no_pnr_gate` forced off; matches `VecIssueSlot.scala:560-587`. yaml d7, d10. |
| D5 `.vs` EMUL | CLOSED | `hxi2.rst` per-source EMUL section lists mapper, reuse-path `src2_emul=1`, the three `VecRenameSpace` terms, `VecBusyTable`, slot `members = Mux(single,1,v_emul)`. Node list matches. |
| D6 same-wave parents | CLOSED | `VecRenameSpace`/`VecRegFile`/`VecIssueUnit`/`VecDecode`/`VecCiiHost` are W4 over children at W3; `VecPipeline` W5 over W4 children; `DecodeUnit` W5; `BoomCore` W6. I walked every `instantiates`/`depends_on` edge in `hierarchy.yaml`: no node shares a wave with a child or dependency. |
| D7 hierarchy first | CLOSED in text | W0, yaml a16. NOTE: `src/main/nlhdl/hierarchy.yaml` itself has no `cii1`/`VCryptoDecode`/`tt_cii_host_wrap_crypto` entries yet (grep empty); this is the W0 work, not a spec defect. |
| D8 blast vs node list | CLOSED | Blast section now says GroupReady/GroupCopy/VecLsu/StoreDgenPath need no text change; node list agrees (VecIssueSlot/Unit stay listed, which is conservative and harmless). |
| D9 | CLOSED | `hxi2.rst:45-46`. |
| D10 unk path | CLOSED | crypto `:398-402` (full copy + `$error`), hxi2 contract item 7. |
| D11 `v_is_whole_reg` | CLOSED | `hxi2.rst:70`; yaml b27, d11; VCryptoDecode node row. |
| D12 EMUL table | CLOSED | `hxi2.rst` per-source EMUL: `hxi_id=1` never evaluates the funct EMUL table. |
| D13 cosim | CLOSED as policy | `hxi2.rst` ordering section: not compared this milestone. |
| D14 masked Zvkb | CLOSED as owner-signed | E3 confirmed; ISA string note. |

## New findings
- **N1 (M2 only, minor).** crypto `:760` and yaml o3 put the `.vx` SCALAR on lane 2 of *request beat 0*. If `M0 >= 1` (vstart at or above 8 elements) beat 0 is a phase-A copy beat whose lane 2 carries a STALE_VD pull, so the slots collide. Fix: say "lane 2 of the first phase-B beat (`j = 0`)"; lane 2 is free there because `.vx` has no VS1. Bypass ops (`eg_len = 0`) need no scalar and must not request it.
- **N2 (minor, wave table).** `VecCiiOperandServer` and `VecCiiTagTable` are both W3, but the server uses `VecCiiSrcLookupIO`, which is defined in `VecCiiTagTable.scala:104`. The type does not change in this feature, so it is safe; add a note, or move the server to W4 with the host's other consumers.
- **N3 (minor, omission).** `VecCiiTagTable` already has `numSrcReqLanes` (default 4, `:119,142`). W3 for the tag table lists only `speculative`; add "port 1 instantiates it with `numSrcReqLanes = 3`", and say `VecCiiHost` ties unused Src-Data lane 3 to zero and ignores request lane 3. Also: `OperandServer.scala:55-56` `require(numSrcLanes == 4)` is relaxed per hxi2 (confirmed in the text).
- **N4 (cosmetic).** yaml a16 uses owner `hierarchy` while the node list says `hierarchy.yaml`. `VecRegFileBank` has a node row but no requirement owner (its behaviour is covered by f3/f5 on `VecRegFile`). `DecodeUnit` row says "Parent of VecDecode"; per `hierarchy.yaml` `VecPipeline` is the parent, which does not change the order.

## Identity and liveness re-check
- `numHxi=1` identity: no new ungated constant. `hxi1Zvkb` is a Boolean that is read only under `usingHxi2`. `VecCiiOperandServer` keeps 4 for port 0. Port-0 eligibility terms are untouched. PASS.
- Liveness: `request && brResolved` for port 1 under `srcReuse` needs `br_mask`/`killed` available in the `srcReuse` branch of `VecIssueSlot`; they are slot-local signals (`:585`), so implementable. Per-port `older_pending` and the shared-grant arguments are unchanged. No new cycle introduced by the 3-lane request program (ordering FIFO and outstanding bound are lane-count independent). PASS.
