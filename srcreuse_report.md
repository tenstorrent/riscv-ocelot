# HXI source reuse: baseline vs SrcReuseFull (MegaBoomV4VectorWide)

Config = MegaBoomV4VectorWideConfig, Full = MegaBoomV4VectorWideSrcReuseFullConfig, both built from boom 35b67549. All 22 ELFs run under Whisper cosim with `__perf_start/__perf_end` labels bracketing the vector kernel. IPC = instructions / cycles. Vector IPC = vector instructions / cycles. Vector instruction = mnemonic starting with `v`. `blackscholes` and `swaptions` exit non-zero by their own self-check (accepted: clean cosim). `sgemm-auto-vector` contains no vector instructions.

## Vector region (between __perf_start and __perf_end)

| bench | region instrs | vec instrs | region cyc base | region cyc full | speedup | IPC base | IPC full | vec IPC base | vec IPC full |
|---|---|---|---|---|---|---|---|---|---|
| _axpy | 36 | 19 | 213 | 213 | 1.000x | 0.17 | 0.17 | 0.089 | 0.089 |
| arith_mean | 158 | 51 | 915 | 689 | 1.328x | 0.17 | 0.23 | 0.056 | 0.074 |
| axpy (kernel) | 384 | 193 | 1800 | 1800 | 1.000x | 0.21 | 0.21 | 0.107 | 0.107 |
| conv1d | 12434 | 2042 | 12285 | 8555 | 1.436x | 1.01 | 1.45 | 0.166 | 0.239 |
| conv2d | 51580 | 8162 | 48412 | 32405 | 1.494x | 1.07 | 1.59 | 0.169 | 0.252 |
| inner_product | 710 | 321 | 2164 | 1448 | 1.494x | 0.33 | 0.49 | 0.148 | 0.222 |
| relu | 198 | 66 | 700 | 700 | 1.000x | 0.28 | 0.28 | 0.094 | 0.094 |
| sgemm-auto | 122393 | 0 | 136955 | 136955 | 1.000x | 0.89 | 0.89 | 0.000 | 0.000 |
| transpose | 2063 | 384 | 8819 | 8819 | 1.000x | 0.23 | 0.23 | 0.043 | 0.043 |
| axpy | 2819 | 1280 | 2482 | 2777 | 0.894x | 1.14 | 1.02 | 0.516 | 0.461 |
| blackscholes | 123648 | 64256 | 589515 | 490898 | 1.201x | 0.21 | 0.25 | 0.109 | 0.131 |
| canneal | 226 | 85 | 617 | 558 | 1.106x | 0.37 | 0.41 | 0.138 | 0.152 |
| jacobi2d | 145600 | 60860 | 392874 | 161675 | 2.430x | 0.37 | 0.90 | 0.155 | 0.376 |
| lavaMD | 515929 | 410137 | 2000067 | 822284 | 2.432x | 0.26 | 0.63 | 0.205 | 0.499 |
| matmul | 134387 | 44034 | 80171 | 74754 | 1.072x | 1.68 | 1.80 | 0.549 | 0.589 |
| matmul_acc | 20256 | 9730 | 13517 | 14166 | 0.954x | 1.50 | 1.43 | 0.720 | 0.687 |
| particlefilter | 324456 | 17816 | 863708 | 801185 | 1.078x | 0.38 | 0.41 | 0.021 | 0.022 |
| pathfinder | 55201 | 20520 | 80386 | 84454 | 0.952x | 0.69 | 0.65 | 0.255 | 0.243 |
| somier | 172996 | 56408 | 761426 | 730257 | 1.043x | 0.23 | 0.24 | 0.074 | 0.077 |
| spmv | 53750 | 23715 | 60902 | 97426 | 0.625x | 0.88 | 0.55 | 0.389 | 0.243 |
| streamcluster | 103936 | 51712 | 109489 | 88171 | 1.242x | 0.95 | 1.18 | 0.472 | 0.587 |
| swaptions | 42387 | 14152 | 127501 | 86104 | 1.481x | 0.33 | 0.49 | 0.111 | 0.164 |

## Whole program

| bench | cycles base | cycles full | speedup | IPC base | IPC full |
|---|---|---|---|---|---|
| _axpy | 4246 | 4246 | 1.000x | 0.371 | 0.371 |
| arith_mean | 11306 | 11071 | 1.021x | 0.664 | 0.677 |
| axpy (kernel) | 14636 | 14636 | 1.000x | 0.981 | 0.981 |
| conv1d | 23291 | 19551 | 1.191x | 0.886 | 1.055 |
| conv2d | 64891 | 48896 | 1.327x | 1.001 | 1.328 |
| inner_product | 8011 | 7101 | 1.128x | 0.245 | 0.249 |
| relu | 11326 | 11326 | 1.000x | 0.677 | 0.677 |
| sgemm-auto | 139416 | 139416 | 1.000x | 0.881 | 0.881 |
| transpose | 69411 | 69411 | 1.000x | 0.810 | 0.810 |
| axpy | 15641 | 15876 | 0.985x | 1.056 | 1.038 |
| blackscholes | 787619 | 688929 | 1.143x | 0.367 | 0.420 |
| canneal | 4001 | 4001 | 1.000x | 0.449 | 0.446 |
| jacobi2d | 836021 | 605291 | 1.381x | 0.712 | 0.984 |
| lavaMD | 4021156 | 2843566 | 1.414x | 0.638 | 0.902 |
| matmul | 221906 | 216281 | 1.026x | 1.656 | 1.699 |
| matmul_acc | 154956 | 155426 | 0.997x | 1.635 | 1.629 |
| particlefilter | 3313956 | 2660156 | 1.246x | 0.462 | 0.576 |
| pathfinder | 538736 | 542726 | 0.993x | 0.991 | 0.984 |
| somier | 1638146 | 1608966 | 1.018x | 0.473 | 0.481 |
| spmv | 685326 | 721756 | 0.950x | 0.497 | 0.472 |
| streamcluster | 954816 | 933471 | 1.023x | 1.236 | 1.264 |
| swaptions | 161954 | 120594 | 1.343x | 0.599 | 0.805 |

## Known slowdowns with SrcReuseFull, and why

Region cycles that got worse: spmv +60% (60902 to 97426), axpy_bare +12% (2482 to 2777), pathfinder +5% (80386 to 84454), matmul_acc +5% (13517 to 14166). Root cause measured for spmv and axpy_bare; pathfinder and matmul_acc are inferred from disassembly (traces not completed).

### Cause: in-order IQ_V_ALU issue versus out-of-order issue

With source reuse (`isAluQueue && srcReuse`) the vector ALU issue queue issues strictly in program order (`older_pending`, VecIssueUnit.scala:348). The in-order rule is what makes the cached source rows (cvrf) and pre-ready hints safe: a consumer cannot issue before its producer, and a younger writer cannot overtake an older reader or writer of the same arch row. The baseline queue is out of order: any entry whose operands are ready issues.

Cost of in-order issue: one op that is waiting on a long-latency producer (a load, gather, or any not-yet-woken source) blocks every younger op behind it, including ops that are independent and already ready. Ops that the baseline would issue and overlap with that wait are held until the head issues. Latencies that overlapped in the baseline serialize. Benefit of in-order issue: ALU-to-ALU chains read the producer result from the cached row and skip the register-file round trip, so dependent chains issue back to back (jacobi2d, conv, lavaMD, streamcluster gain 19% to 140%).

### spmv (measured)

Inner loop (0x800001e8 to 0x80000216): `vle64 v26; vle64 v24; vsll.vi v24; vloxei64 v24,(a4),v24; vfmacc.vv v25,v26,v24`. The gather address depends on `vsll`, and `vfmacc` depends on the gather.
- Baseline: `vsll` of iteration i+1 issues as soon as its `vle` returns, so the ~23-cycle gather of iteration i overlaps with iteration i+1.
- Full: `vsll` of iteration i+1 cannot issue until `vfmacc` of iteration i has issued, and that waits for gather i. Gathers serialize.
- spmv has no useful source reuse: every ALU source except the v25 accumulator comes from a load, so it pays the in-order cost and gets no benefit.

Evidence (cosim-free +verbose +vecTrace=1 runs; identical until the region starts at cycle 610919):
- Steady-state recurrence in Full is about 41 cycles per iteration (e.g. around cycle 630200: vsll grant 630210, wb 630221, vloxei load grant 630221, load fire 630227, gather wake 630250, vfmacc grant 630250, next vsll grant 630251).
- That vsll had its vle data back at cycle 630078 and waited about 132 cycles behind older ALU ops.
- About 2070 iterations in the region: 29 cycles per iteration in base, 47 in Full, about 17.6 cycles lost per iteration, which accounts for the whole +36.5k.
- Mean ALU-op dispatch to grant latency over the region: 83.8 cycles base, 151.9 Full. ALU op count is identical (8986), so the problem is issue order, not extra work.
- `pnr_stall` rising edges (request and not eligible; in Full means blocked by an older un-issued op): 1791 base vs 40490 Full.

### axpy_bare (measured)

The only vector ALU op is `vfmacc.vf` and all its sources come from loads, so source reuse gives no benefit, only the in-order cost. Over the whole run, ALU dispatch to grant latency is 33.5 base vs 53.6 Full cycles, with 73 of 256 `vfmacc` blocked by an older op. The region loses about 1.15 cycles per iteration. The hit is small because axpy is bound by the vector LSU, not the ALU. Part of the cost is a load-queue timing shift (`resv_deny`, `ld_admit_out_of_drain_order`, `ld_nack` all higher in Full), likely a secondary effect of ALU-queue head blocking holding entries longer; not root-caused.

### pathfinder and matmul_acc (inferred)

matmul_acc issues 16 independent `vfmacc.vf` per iteration whose scalar operands come from `fld` results arriving out of program order; pathfinder runs vslide/vmin/vadd chains behind loads. Both match the mechanism above; the +5% is consistent with it but unverified.

## Which workloads suffer from in-order ALU issue

A workload is hurt when all of these hold:
1. The vector ALU ops get their operands from loads, scalar loads (`fld`/`vfmacc.vf`), gathers or slides rather than from earlier ALU results, so source reuse has nothing to cache.
2. Operand arrival is out of program order or high latency (gather/indexed loads, cache misses, scalar loads of varying latency).
3. Independent ready ops sit behind a stalled older op, so the baseline would have overlapped them.

Worst cases: indexed/gather kernels (spmv, any `vluxei`/`vloxei` loop where the next iteration's index math can run under the current gather), pointer/index-chasing loops, and sparse or irregular access with loop-carried accumulation. Mild cases: load-bound streaming kernels with a single trailing ALU op (axpy_bare), kernels with many independent `vfmacc.vf` fed by scalar loads (matmul_acc), and slide/min/add chains behind loads (pathfinder).

Workloads that gain: long ALU-to-ALU dependency chains with reusable sources, mostly regular and cache-resident (jacobi2d, conv1d/2d, lavaMD, streamcluster, inner_product, particlefilter, matmul).

Unaffected (cycle-identical): kernels with no vector ALU queue pressure or no reuse opportunity and no stall (axpy-vector, relu, transpose, _axpy, sgemm-auto, canneal).

## Possible mitigation (not implemented)

Make the in-order constraint selective: an entry waits for older un-issued entries only if it has a pre-read (hinted) source or if its destination rows conflict (WAW) with an older entry's destination rows or (WAR) with its hinted-source rows. Otherwise it may bypass the head and read the register file as in the baseline. For spmv, `vsll v24` has no hinted source and its destination does not overlap the older `vfmacc` rows, so it would bypass. Needs per-slot destination and hinted-source row masks in VecIssueUnit. Estimated benefit: spmv region back to about 61k to 65k cycles. Consumers pre-readied on a bypassing producer need a producer-issued guard; the simplest safe rule is to let only ops that are not hinted-source producers bypass.
