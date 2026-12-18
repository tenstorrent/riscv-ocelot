# P3 spec-drift defects (nlhdl spec vs committed generated Scala at HEAD)

Method: for each mode:new node in the A1.3 list, names declared in HEAD's generated file (classes, objects, lazy vals, defs, IO fields, constructor params) were searched for in the node's nlhdl text. Crude; IO-bundle class names (`*IO`) are expected to be absent because the spec describes ports in prose and are not listed as defects.

## Fixed (spec edit only)
- **VectorParams** (`pkg/VectorParams.nlhdl.scala`): added fields `stallReportCycles` (2000) and `enableVecCosimCheck` (true); lazy vals `ldRespTagSz`, `resvPtrSz`; the `isPow2` requires and the multiple-of requirement plus the `isPow2` import. Stale "default 96" corrected to 128.
- **PRN count conflict:** HEAD is `numVecPhysRegisters = 128`; the spec body already said 128 (E7 reverted 96, which deadlocked rename at coreWidth 4). The wrong text was in `hierarchy.yaml` comments (four places: VectorParams, VecRenameSpace, VecRegFile, VecRegFileBank notes); corrected to 128, 12 and 6 groups.

## Status per item (checked against HEAD's generated file, not by name search)

p3-rtl-gen progress at this check (git status of src/main/scala/v4): W0-W1 regenerated (VectorParams, consts, micro-op, parameters, config-mixins). W2 onward not yet regenerated, so every item below was fixed before its node's turn.

| Node | Item | Real? | Status |
|---|---|---|---|
| VecIssueUnit | `iss_uops_presquash_valid` | real | FIXED: spec now names the HEAD port; VecCiiHost text now says its own input `iss_presquash_valid` is driven from it by VecPipeline; the hxi2 text keeps the same names |
| VecIssueUnit | `live_busytable` input | real | FIXED (spec) |
| VecIssueSlot | `live_busytable`, `liveBusyOf`, `traceMatcherReadyRise` | real | FIXED (spec) |
| VecBusyTable | `live_busytable` output, `debug.busytable`, `VecBusyResp(vectorInstance)` | real | FIXED (spec) |
| VecRenameSpace | `live_busytable` pass-through | real | FIXED (spec) |
| VecGroupReady | `live_busy` input and the hold-arm-only level (not in the A1.3 list; unchanged by HXI2 so it should not be regenerated) | real | FIXED (spec), but see note below |
| VecPipeline | `live_busytable` and `iss_presquash_valid` wiring; `vrfRead`/`vrfWrite` helpers | real | FIXED (spec) |
| VecBundles | `CiiWbStatus`, `VecBundlesConsts`, `VecLcamSearch`, `VecLdSearch`, `VecQueueId`, `VecSnoopCandidate`, `VecSnoopHit` and `VecMemAccess` fields | real | FIXED: full field lists added |
| VecBundles | `VecPipelineIO`: spec said 3 constructor params, HEAD has 2; `dis_vec_uops` and `int_wakeups_alu` were in HEAD but in neither spec nor the `hierarchy.yaml` interface | real | FIXED in spec and in `hierarchy.yaml` |
| VecMapTable | `hint_w` | name only (wires described by formula); now named | FIXED |
| VecRegFileBank | `VecRegFileBankWritePort`, debug ports | debug ports already specified; class was not | FIXED |
| VecCiiTagTable | `brKilled`, lookup bundles | real (`brKilled` is `if (srcReuse)`, which the HXI2 `speculative` parameter replaces) | FIXED |
| VecCiiOperandServer, VecCiiWriteback, VDecode | `VecCiiSrcCtrl`, `VecCiiVrfWrite`, `VecCiiWbBeat`, `VDecodeLsInfo` | real (bundle definitions) | FIXED |
| VecRenameSpace, VecRegFile, VecDecode, VecCiiIssue, VecCiiComplete, VecCiiFlush, VecCiiHost | nothing beyond `*IO` class names | n/a | ok at member level |

## Important limit of this audit

The check is MEMBER-level (classes, ports, fields, parameters). It does not prove logic-level equality. The generated files carry hand edits made after generation, some of which say so explicitly (VecGroupReady: "the nlhdl text assumed the opposite `prns` contract ... this line follows the code that exists"; a "TEMP PROBE" block). A regeneration of any such node reproduces the spec, not the hand edit. Recommendation for P3: for nodes whose HXI2 change is small, apply the delta as a minimal patch to HEAD's generated file instead of regenerating (treat them as `edit_generated`), and regenerate only `VCryptoDecode`, `tt_cii_host_wrap_crypto` and the pure-parameter nodes. Always diff the regenerated file against HEAD and reject removed members or removed logic.
VecRegFileBank | spec-hxi2.f4 (nearest; no req owns the bank) | delta has no req ids; tag borrowed from W3 req. Spec also says no literal 9/3, but ctor defaults 9/3 left (sole instantiator VecRegFile passes explicitly; removing defaults = deletion).
VecCiiTagTable | spec-hxi2.e11 | speculative=false removes alloc_br_mask/br_resolve_mask/br_mispredict_mask/cop_clear ports; VecCiiHost.scala:431-434 wires them under srcReuse only and must gate on speculative too; VecCiiHost must pass speculative and numSrcReqLanes=3 for port 1 (hunk e10 needed no edit: src_lookup already replicated numSrcReqLanes times, any lane serves any op_id)
VecCiiFlush | spec-hxi2.e13, spec-hxi2.i6 | behaviour-only reqs (same-cycle grant kill, killed idempotence) already satisfied by existing kill_all/watchdog logic; no edit, no tag added
VecCiiFlush | spec-hxi2.e7 | delta says branch-mask inputs not elaborated when speculative=false, but existing !srcReuse assertions read alloc_br_mask and brupdate_mispredict; ports kept unconditional (numHxi=1 unchanged); host must pass speculativeArg=Some(false) for port 1
VecCiiComplete | spec-hxi2.g5 | 'port 1 has no rob_flags output' not applied: rob_flags is an unconditional Output in VecCiiCompleteIO and consumed ungated at VecCiiHost.scala:411 (other node); making it Option breaks numHxi=1 build. Host must tie it off or gate on hxiId. Only the hxiId ctor param (default 0) added; no scalar-dest path exists in the file so nothing to remove.
VecCiiIssue | spec-hxi2.a19 | default fuBit = FC_ALU not expressible as a constructor default (FC_ALU is a trait member); used -1 sentinel resolved to FC_ALU in body
VecCiiIssue | spec-hxi2.c4,h6,e5 | no code change needed (vl/vstart passed unmodified; credit counter already resets to 16)
VecCiiHost | spec-hxi2.e1 | `speculative` default `srcReuse` is not expressible as a Boolean ctor default (member of p); implemented as `speculativeArg: Option[Boolean] = None` (VecCiiFlush precedent). Callers bind `speculativeArg = Some(x)`.
VecCiiHost | spec-hxi2.g8 | `io.int_wb/fp_wb/rob_flags` are now `Option` (None at hxiId==1), so VecPipeline's port-0 uses need `.get`; numHxi=1 hardware unchanged but VecPipeline source must be updated.
VecCiiHost | spec-hxi2.e17 | TtCiiSharedResources and the vpu TTCii both addPath the tt-cii/src files (no cross-BlackBox once-only mechanism in Chisel); relies on sim filelist dedup. Also `fuBit` for port 1 uses FC_HXI1 (= FC_FDV alias).
