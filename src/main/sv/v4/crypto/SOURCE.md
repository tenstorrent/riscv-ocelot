# Vendored Marian crypto_unit

Source: `generators/boom/ext_ip/Marian`, commit `e107560ac6a6882db3b3a88c460c60831c3e5cde`
(`src/ip/marian/crypto_unit/*.sv`, `src/ip/crypto/{aes,gcm,sha2,sm3,sm4}/src/*.sv`).
Cells (`cells/`) are pulp common_cells, see `cells/SOURCE.txt`.

## Files and edits against Marian

| Vendored file | Edit |
|---|---|
| all 9 `crypto_unit/*.sv` and the 11 `ip/*/*.sv` leaves (not `canright_sbox.sv`, which has no import) | `import ara_pkg::*;` -> `import crypto_pkg::*;`, `rvv_pkg::` -> `crypto_pkg::` (`sha.sv:47`, `operand_collector.sv:457`); duplicate `import rvv_pkg::*;` lines dropped |
| `crypto_unit.sv` | unused `import cf_math_pkg::idx_width;` removed |
| `operand_collector.sv`, `execution_units.sv` | the `$fatal` SVA block (already under `ifndef VERILATOR`) is additionally wrapped in `` `ifdef CRYPTO_ASSERTS `` (on in TB/lint, off in the core build) |
| `operand_collector.sv`, `write_back.sv` | D3: `patches/lmul8_counters.patch`, applied to the vendored copy: `[$clog2(MAXVL)-1:0]` -> `[$clog2(MAXVL):0]` on 4 declaration lines (6 signals): `operand_bytes_total_s`, `operand_bytes_read_d/q`, `result_bytes_total_s`, `result_bytes_written_d/q`. Needed because LMUL=8 moves VLEN=256 bytes, which wraps an 8-bit counter. Patch is a unified diff, `patch -p1` from this directory, against the file state after the package/assert edits above. |
| `operand_collector.sv`, `execution_units.sv` | `patches/hold_sva.patch` (assertion-only, under `CRYPTO_ASSERTS`; apply after `lmul8_counters.patch`, `patch -p1`): the six hold/stable SVAs `valid \|-> ##1 $stable(x) until $rose(ready)` become `(valid && !ready) \|=> ($stable(x) until_with ready)`. (The first version kept `##1` inside the until operand, which VCS evaluates as a sequence restarted each tick, so it false-fired one cycle after an accepted beat.) The Marian form false-fires on back-to-back handshakes (ready stays high, no `$rose`). The `&& !ready` antecedent differs from the P2-defects.md proposal: without it a valid that is accepted in cycle t and drops in t+1 would still fail. No logic touched. See `docs_caracal/p0/P2-defects.md` V1. |
| `operand_collector.sv` | `patches/ack_after_arg.patch` (functional, apply after `hold_sva.patch`): `pe_req_ack_s` additionally requires `!(arg_buff_valid_q && !crypto_args_ready_i)`. Without it the PE request is popped when the last operand byte is read, and `arg_buff_valid_q` (and `pe_crypto_req_o`) drop two cycles later even if the execution unit has not taken the last argument (exec stalled in EXEC waiting for `wb_ready`), losing the final element group under write-back back-pressure. |

`pkg/crypto_pkg.sv` is new and replaces `ara_pkg`, `rvv_pkg`, `riscv_pkg`. Marian names are kept.
ELEN=64, VLEN=256, NrVInsn=4, CryptoInsnQueueDepth=4, NR_LANES=4 (constant, was a macro); 21 ops in original
enum order; `pe_req_t` trimmed to {id, vfu, op, vs1, vs2, vd, scalar_op, vl, vstart, vtype}; `shuffle_index`
is the NrLanes==4 table only; `vfu_e` is reduced to {VFU_None, VFU_CryptoUnit}. Also holds `cry_ctl_t`,
`cry_ord_t`, `cry_kind_e`.

## Wrapper files (new)

`tt_crypto_cii_wrapper_top.sv`, `tt_crypto_decode.sv`, `tt_crypto_req_seq.sv`, `tt_crypto_steer.sv`,
`tt_crypto_pe_push.sv`, `tt_crypto_oldvd_ring.sv`, `tt_crypto_rbuf.sv`, `tt_crypto_wb_seq.sv`,
`tt_crypto_lane_perm.svh`, `lint_crypto_cii.sh`. Scope: M1 only. `ENABLE_ZVKB=1` has no M2 ALU behind it:
Zvkb ops take the `unk` path either way (old-vd copy + `$error`).

## Spec ambiguities resolved (report to lead)

1. Patch file is `patches/lmul8_counters.patch` (task text), not the spec's `patches/0001-widen-byte-counters.patch`.
2. Spec says `CRYPTO_ASSERTS` wraps the vendored `$fatal` SVA; that is a second (non-functional) edit besides D3.
3. Op-table `kind` and `done` fields are not materialised: the whole `cry_ctl_t` is stored (`has_vs1`/`vs_form`/`vd_src`
   replace `kind`); the `live` bit plus `free_o` replace `done`.
4. Bypass ops are encoded `m0 = em`, `m1 = em-1`, `nb = 0` so the request walk is phase A over `0..em-1`.
5. S_DEC fire and S_REQ accept are the same event: the d register loads the q register directly; the push-queue enqueue
   happens on that cycle, slot = `alloc_ptr`.
6. Writeback credit counter decrements on the cycle the beat is loaded into `wbo` (one cycle before `wb_valid`), which is
   conservative; the spec says "-1 per beat".
7. Src-Data delivery handshake to the unit operand registers is `valid & ready_o` of the unit's `fall_through_register`
   (the register accepts the beat; the collector then consumes it), not a wait for collector consumption.
8. `nat2lane`/`lane2nat` use the closed form for SEW32 and identity for every other `vsew` (only 32/64 reach the unit).
9. The `.vs` beat duplication `{EG0,EG0}` is applied for all `.vs` ops incl. `vstart_f == 0`.
10. `ENABLE_ZVKB=1` is accepted but unimplemented (M2); no elaboration error.
