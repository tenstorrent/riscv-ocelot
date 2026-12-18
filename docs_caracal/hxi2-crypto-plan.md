# Plan: Marian crypto as HXI coprocessor #1 + dual-HXI Caracal

HXI = TT-CII. Today: one `VecCiiHost` (`cii`) in `VecPipeline`, fed by `IQ_V_ALU`, bound to the SV BlackBox `tt_cii_host_wrap` -> `tt_vpu_cii_wrapper_top`.
Marian crypto = Ara FU (`ext_ip/Marian/src/ip/marian/crypto_unit/`), Zvk* ops (Zvkned, Zvknh, Zvksh, Zvksed, Zvkg, Zvbb/Zvbc subset), lane-distributed operands `[NrLanes][3]` {vs2,vd,vs1}, `pe_req_t` in, per-lane result req/gnt out, 128/256-bit element groups.

## 0. Team and rules

| Role | Owns | Must not |
|---|---|---|
| **TPM** | Task board, phase gates, dependency order, LSF job ledger (jobid, config, log path, status), daily status, escalations | Edit RTL/tests |
| **Architect** | nlhdl specs (`src/main/nlhdl/**`), microarch docs (`cii.rst`, new `hxi2.rst`, `crypto-hxi.rst`), `spec-*.yaml` reqs, hand-written SV wrapper spec, review of every defect root cause | Run gen-rtl |
| **RTL designer** | `nlhdl gen-rtl` per node (Sonnet), SV wrapper code, build fixes, lint | Change a spec; deviations go back to Architect |
| **Verification** | Port Marian tests, unit TB, regressions, triage reports, defect tickets with waveform pointers | Fix RTL |

Standing rules (from CLAUDE.md/memory/site policy):
- Use `nlhdl gen-rtl` comment policy on every edit. gen-rtl on Sonnet. Never regenerate a node in parallel with its dependency.
- All builds and long sims via LSF `bsub` (builds: `-M 512G`, one config build at a time; 4x builds OOM-rebooted the server). Detect LSF with `pgrep -x sbatchd`, source profile.lsf in the same command, check `LSF_UNIT_FOR_LIMITS` before any `-M`. Poll >=30 s.
- Run dir `/localdev/$(whoami)/<run>/`, `TMPDIR=/localdev/$(whoami)/TMPDIR`; job copies results to NFS before exit; logs `-o` on NFS. No `/tmp`, no `rm -rf` in `/localdev`.
- Sims via `podman exec` into the persistent container. One cosim test at a time. `USE_IMAGE_WHISPER=1`, `run-binary-debug-hex`.
- Default config: `MegaBoomV4VectorWideConfig` (+ new `...Hxi2...` variant). Medium only for fast smoke.
- No filesystem walks; `git grep` / `git ls-files` inside repos only.
- numHxi=1 must stay bit-identical to today (gate G0 re-run after every RTL change).

## 1. Phases and gates

### P0 - Discovery (Architect + Verification, 1-2 d)
- A0.1 Inventory Marian `pe_req_t`, `ara_pkg`/`rvv_pkg` deps (`ips/`), what the unit needs from the sequencer (vinsn id, `vl`, `vstart`, `vtype`, `vd` hazard, `pe_vinsn_running_i`). Decide: vendor minimal pkg shim vs. include Ara pkgs. Output: dependency list.
- A0.2 Decode audit: which Zvk* opcodes Caracal decode currently rejects; how `instr` rides the CII issue packet; Zvk funct6/opcode map -> `hxi_id`.
- A0.3 Whisper audit (Verification): does installed Whisper accept `--isa ...zvk*`? Decides cosim on/off for crypto tests.
- A0.4 Hazard audit: Zvk ops read `vd` as source (vaesem/vsha2/vsm3c/vghsh): confirm CII old-dest path (`stale_pvdest`, `pvold_busy`) is valid for port 1.
- A0.5 Marian test inventory -> table (test, ops used, golden source, runtime deps). Candidates: `basic_aes/sha/sm3/sm4/gcm/bit_manip`, `key_expansion`, `*_benchmark`.
- **Gate G-P0:** signed-off dependency decisions + open-question list closed (see section 5).

### P1 - Specs (Architect, 3-4 d; parallel with P2)
- A1.1 `hxi2.rst` + `spec-hxi2.yaml`: `numHxi`, `hxi_id` in MicroOp, steering, per-port credits/tag tables, per-port kill, VRF read/write arbitration (round-robin, INT-lane priority preserved), ROB `clr_rob` per port, scalar-dest handling, in-order rule per port, deadlock analysis (shared VRF ports, tag exhaustion on one port must not block the other).
- A1.2 `crypto-hxi.rst`: wrapper microarch (FSM: FETCH/DEC/REQ/DRAIN/EX/WB), 256-bit beat <-> 4x64-bit lane slicing, element-group alignment (EGW128/256 vs LMUL members), vstart/vl rules, vd-as-source pull, results -> Writeback beat (`last`, `wb_dst_offset`), credit sizing, error behaviour (illegal op, vl=0).
- A1.3 nlhdl edits (specs only, no gen): `VectorParams` (`numHxi`, `hxi1Kind`), `MicroOp` (`hxi_id`), `VecCiiHost` (per-instance `desiredName` / `kind` param), `VecPipeline` (Vec of hosts), `VecCiiOperandServer`/`VecCiiWriteback` (N-way arbitration), `VecCiiFlush`, decode node (Zvk -> `hxi_id=1`, `IQ_HXI`), `tt_cii_host_wrap.nlhdl.sv` (`COPROC_KIND`).
- A1.4 Issue-queue decision (record in spec): shared `IQ_V_ALU` with per-port `fu_types` vs. dedicated in-order crypto IQ. Default: dedicated small IQ (no head-of-line block of vector arith). 
- **Gate G-P1:** specs reviewed by a second Architect pass; TPM confirms every req has an owner node.

### P2 - Crypto coprocessor (RTL designer + Architect review + Verification, ~1 wk)
- R2.1 Write `src/main/sv/v4/vpu/tt_crypto_cii_wrapper_top.sv` (hand SV per A1.2, bound in place, no copies). Port: `tt_cii_interface.coprocessor cii_intf`, `clk`, `reset_n`, debug wb.
- R2.2 Marian RTL vendoring: bind `ext_ip/Marian/src/ip/{crypto,marian/crypto_unit}` via `addPath` directly (no copies). Lint with project lint script pattern (`lint_vpu_cii.sh`).
- R2.3 Standalone TB (Verification): `tt_cii_host` model + relay + wrapper + crypto_unit, reusing Marian `crypto_unit_tb.sv`/`crypto_if.sv` vectors as golden. Directed: one op per Zvk class, LMUL>1 groups, vstart!=0, vl<EG, back-to-back ops, vd-source ops, credit starvation, kill.
- R2.4 LSF: standalone VCS build + run via `bsub`; log on NFS.
- **Gate G-P2:** standalone TB passes all directed ops bit-exact vs Marian golden; lint clean; no X on outputs.

### P3 - Dual-HXI in Caracal (Architect specs -> RTL designer gen-rtl, ~1.5 wk)
Order (each node: spec -> gen-rtl -> compile check; never parallel with its dependency):
1. `VectorParams`, `MicroOp` (`hxi_id`) - blast radius is ungated; expect DC(n) re-elaboration of dependents (see widening-blast-radius memory).
2. Decode: Zvk opcode recognition, `hxi_id`, uop fields needed by CII (vd as source, sew/vl).
3. Issue: new crypto IQ (or `fu_types` per port); dispatch routing.
4. `VecCiiHost` as per-instance module; tag tables/credits per instance.
5. `VecCiiOperandServer`, `VecCiiWriteback`: arbitration between hosts onto VRF read/write ports; priority rules from A1.1.
6. `VecCiiFlush`/kill, ROB completion (`clr_rob`) per port.
7. `tt_cii_host_wrap.nlhdl.sv`: `COPROC_KIND`; regenerate shim.
8. `VecPipeline`: `Vec(numHxi, VecCiiHost)`; new configs: `MegaBoomV4VectorWideHxi2Config` (+ Medium smoke config) in `BoomConfigs.scala`.
- After each node: Verification runs fast compile/elab (bsub) and G0.
- **Gate G-P3a:** numHxi=1 build bit-identical to baseline netlist normalization (`regen.sh check` gate f) AND vector regression unchanged (Mega baseline per `triage.sh`).
- **Gate G-P3b:** numHxi=2 elaborates; vector-only tests pass with port 1 idle.

### P4 - Test port (Verification, parallel with P3 from week 2)
- V4.1 Build a Caracal crypto test dir `tests/rvv/crypto/<test>/`: strip Marian runtime (crt0, UART, CLINT) -> `crt_vs.S` (mstatus.VS, zeroed regs, DRAM `tohost`; see `_axpy`/`*_bare` memories); pass = `tohost=1`.
- V4.2 Port order: `basic_aes` -> `key_expansion` -> `basic_sha` -> `basic_sm3` -> `basic_sm4` -> `basic_gcm` -> `basic_bit_manip` -> benchmarks (`aes/sha/sm3/sm4_benchmark`).
- V4.3 Each test self-checks vs golden (from Marian C reference or NIST KAT), no printf dependency; per-test op list recorded in a table.
- V4.4 Toolchain: confirm compiler/assembler accepts `zvk*` (`-march=..._zvkned_zvknha...`); else use `.insn`/macro encodings from `sw/inc/crypto/*`.
- V4.5 Cosim: if Whisper lacks Zvk, add a cosim bypass for HXI1 instructions (mask retire compare for those PCs) or disable cosim for crypto tests only; record choice. Never disable for vector regressions.
- **Gate G-P4:** ELFs build, run clean on the Marian reference (Spike/standalone TB model or golden-only check).

### P5 - Integration and E2E (all, ~1 wk)
- Build `Hxi2` config on LSF (single build at a time, `-M 512G`, run dir in `/localdev`, copy sim out to NFS).
- Run order: (1) `vset`/smoke on port 0 unchanged; (2) one-op crypto smoke (`vaesz`/`vaesem` single); (3) basic_aes; (4) rest of basic_*; (5) mixed vector+crypto interleave test (new, Verification) stressing arbitration; (6) benchmarks; (7) branch-mispredict + flush with crypto in flight; (8) full vector regression (Mega) to prove no regression.
- Triage loop: Verification files defect (test, cycle, waveform path, minimal repro) -> Architect root-causes against spec -> spec fix if needed -> RTL designer regenerates the node -> Verification reruns. TPM tracks defect count/aging.
- **Gate G-P5 (exit):** all ported crypto tests pass E2E on `Hxi2` Mega; vector regression == baseline (+/-1% cycles accepted); mixed test passes; G0 holds; docs updated; changes committed on a feature branch.

## 2. LSF job conventions (TPM-enforced)
- Build: `bsub -n <cores> -M 512G -R "rusage[mem=512G] span[hosts=1]" -o $PWD/<run>.log '<script>'` (verify unit via `LSF_UNIT_FOR_LIMITS` first; adjust syntax).
- Script: mkdir `/localdev/$(whoami)/<run>`, export TMPDIR, run `make CONFIG=<cfg> debug`, copy simv + needed outputs to NFS before exit.
- Sim jobs: short -> `bsub -I -q interactive -n 1`; regressions -> one job per batch, <=4 concurrent total, announce count first.
- Ledger columns: jobid | config | commit | purpose | log | state | result.

## 3. Risks
| Risk | Mitigation |
|---|---|
| `ara_pkg` dependency drags in Ara | Shim only the needed types (A0.1) |
| MicroOp widening ungated blast radius | Land P3 step 1 alone, rebuild before continuing |
| VRF port contention deadlock (2 hosts) | Spec deadlock proof in A1.1; directed mixed test in P5 |
| Whisper cannot check Zvk | Golden self-checks + cosim bypass (V4.5) |
| Zvk ops need vd as source with LMUL groups | A0.4 audit; directed vd-source tests in R2.3 |
| 512G LSF builds OOM server | Serialize builds |
| Marian runtime deps (CLINT/UART) in tests | Strip to bare `tohost` style |

## 4. Deliverables
Specs (`hxi2.rst`, `crypto-hxi.rst`, `spec-hxi2.yaml`); nlhdl nodes + generated Scala; `tt_crypto_cii_wrapper_top.sv`; standalone TB; `Hxi2` configs; ported ELFs in `tests/rvv/crypto/`; test/status report; defect log; LSF ledger.

## 5. Open questions (close in P0)
1. Whisper Zvk support / cosim policy.
2. Which Zvk subset must be supported (Marian implements all of Zvkned/Zvknh/Zvksh/Zvksed/Zvkg + bit-manip?).
3. Dedicated crypto IQ vs. shared `IQ_V_ALU`.
4. Does the toolchain in the container assemble `zvk*`?
5. Marian `ara_pkg` shim vs. vendoring Ara packages.
6. Branch name for the work (current: `adingtt/bump_chipyard`).
