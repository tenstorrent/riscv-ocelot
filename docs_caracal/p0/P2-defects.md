# P2 crypto wrapper: verification findings (standalone TB `crypto/tb/`)

## V1. Vendored hold/stable SVAs false-fire under back-to-back handshakes (not a functional defect)

Status: open, proposal only (no DUT file edited). Class: vendored Marian assertion, enabled by `CRYPTO_ASSERTS`.

Assertions (all of the form `valid |-> ##1 $stable(x) until $rose(ready)`, `$fatal` on failure):
* `execution_units.sv:406,411,416`  `ap_res_vld_hold`, `ap_res_stable`, `ap_req_stable` (ready = `wb_ready_i`)
* `operand_collector.sv:503,508,513` `ap_arg_vld_hold`, `ap_arg_stable`, `ap_scalar_stable` (ready = `crypto_args_ready_i`)

Case: T10.3 (writeback credits withheld, `+TESTS=T10.3`) fires `ap_res_vld_hold` at ~cycle 129;
T10.5 (rate-limited credits, `+TESTS=T10.5`) fires `ap_arg_vld_hold`.

Evidence: `+PROBE_UNIT` trace (logs `t103p`): at cycles 128/129 `result_valid=1, wb_ready=1` on consecutive
cycles, then valid drops. The RTL explicitly allows this streaming handshake
(`operand_collector.sv:197`: `ready = (args_ready & valid) | ~valid`; `execution_units.sv:194-197`: on
`wb_ready` a new argument is accepted and `result_valid` stays high with the next result). With `ready` held
high there is no `$rose(ready)`, so the `until` never terminates and the assertion fails when valid falls
after the last beat. No data or ordering error: all ops before and after check bit-exact, credits restore.

Both hold assertions are therefore false positives of the Marian SVA for a valid&&ready-every-cycle stream.
Hit only when the wrapper back-pressure makes ready stay high across results; it does not occur with
unthrottled traffic.

Proposed patch (for p2-rtl-crypto): keep the six assertions but change the termination condition from
`$rose(ready)` to `ready` (level), e.g.
`valid |-> ##1 $stable(valid) until_with ready` (and likewise `$stable(args_q)`, `$stable(scalar_q)`,
`$stable(crypto_result_q)`, `$stable(pe_crypto_req_q)`), applied in the vendored copies and documented in
SOURCE.md as a second assertion-only edit under `CRYPTO_ASSERTS`. Alternative: leave them out of the TB build.
TB switch to look past them meanwhile: `+NO_UNIT_HOLD_SVA`.

## V2. Reference-model note (TB side, resolved)

Marian's golden `vaeskf2` used `rcon[(rnd>>1)]`; FIPS-197 (and the unit) use `rcon[(rnd>>1)-1]`. The TB reference
is fixed and checked by an AES-256 key-expansion KAT; not a DUT issue.
