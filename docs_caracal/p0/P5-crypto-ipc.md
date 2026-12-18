# P5: Caracal (Hxi2) vs Marian, AES per block

Caracal: MegaBoomV4VectorWideHxi2Config, bench_aes_perf (Marian zvkned.s, vl=4), cycles = mean of iterations 2-4 from `tests/rvv/crypto/perf_regions.py` on the cosim trace. Marian: ePrint 2024/1449 Table 1 (FPGA 75 MHz, CVA6+Ara2).

| Op | Marian cyc | Marian instret | Caracal cyc | Caracal instret | Caracal IPC | Marian/Caracal |
|---|---|---|---|---|---|---|
| AES-128 enc | 343 | 53 | 108 | 53 | 0.49 | 3.2x |
| AES-128 dec | 226 | 53 | 163 | 53 | 0.33 | 1.4x |
| AES-256 enc | 441 | 65 | 163 | 65 | 0.40 | 2.7x |
| AES-256 dec | 278 | 65 | 215 | 65 | 0.30 | 1.3x |

Key expansion (not in Marian): 158 (AES-128), 211 (AES-256) cycles. Cycles, not wall-clock. SM4/SHA/SM3 not measured (hang / Zvkb).
