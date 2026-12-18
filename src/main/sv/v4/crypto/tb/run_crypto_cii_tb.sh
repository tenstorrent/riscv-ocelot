#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# Compile + run the standalone crypto CII testbench (crypto_cii_tb) with VCS.
# Meant to run INSIDE an LSF job (see submit_crypto_cii_tb.sh); site policy forbids
# compiles/sims on the login node.
#
#   run_crypto_cii_tb.sh [simv plusargs...]      e.g. +TESTS=T1a,T3 +SEED=7 +VERBOSE
# Env:
#   RUN      run name (default: tb)
#   BUILD    work dir (default /localdev/$(whoami)/crypto_cii_tb/$RUN)  -- local scratch
#   OUT      NFS dir logs are copied to before exit (default <this dir>/logs/$RUN)
#   DEFS     extra vcs defines, e.g. "+define+RING_DEPTH_TB=1 +define+FSDB"
#   VCS_HOME optional; otherwise vcs from PATH
# ---------------------------------------------------------------------------
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SV="$(cd "$HERE/../.." && pwd)"
CR="$SV/crypto"
ME="$(whoami)"
RUN="${RUN:-tb}"
BUILD="${BUILD:-/localdev/$ME/crypto_cii_tb/$RUN}"
OUT="${OUT:-$HERE/logs/$RUN}"
DEFS="${DEFS:-}"
[ -n "${VCS_HOME:-}" ] && export PATH="$VCS_HOME/bin:$PATH"
mkdir -p "/localdev/$ME/TMPDIR" "$BUILD" "$OUT"
export TMPDIR="/localdev/$ME/TMPDIR"

copy_back() {   # logs are the only thing kept on NFS
  cp -a "$BUILD"/compile.log "$BUILD"/run.log "$OUT"/ 2>/dev/null
  echo "logs copied to $OUT; scratch $BUILD can be cleaned up by the user"
}
trap copy_back EXIT

cd "$BUILD" || exit 2
echo "=== host $(hostname), build $BUILD, $(date) ==="

vcs -sverilog -full64 -nc -q -no_save +error+30 -timescale=1ns/1ps -j4 \
  +define+CRYPTO_ASSERTS $DEFS -top crypto_cii_tb -o "$BUILD/simv" \
  +incdir+"$HERE" +incdir+"$CR" +incdir+"$SV"/tt-cii/src \
  "$SV"/tt-cii/src/tt_cii_caracal_pkg.svh "$CR"/pkg/crypto_pkg.sv \
  "$CR"/cells/fifo_v2.sv "$CR"/cells/fifo_v3.sv "$CR"/cells/fall_through_register.sv \
  "$CR"/ip/aes/*.sv "$CR"/ip/gcm/*.sv "$CR"/ip/sha2/*.sv "$CR"/ip/sm3/*.sv "$CR"/ip/sm4/*.sv \
  "$CR"/aes.sv "$CR"/gcm.sv "$CR"/sha.sv "$CR"/sm3.sv "$CR"/sm4.sv \
  "$CR"/operand_collector.sv "$CR"/execution_units.sv "$CR"/write_back.sv "$CR"/crypto_unit.sv \
  "$CR"/tt_crypto_decode.sv "$CR"/tt_crypto_req_seq.sv "$CR"/tt_crypto_steer.sv \
  "$CR"/tt_crypto_pe_push.sv "$CR"/tt_crypto_oldvd_ring.sv "$CR"/tt_crypto_rbuf.sv \
  "$CR"/tt_crypto_wb_seq.sv "$CR"/tt_crypto_cii_wrapper_top.sv \
  "$SV"/tt-cii/src/rv_async_rst_dff.sv "$SV"/tt-cii/src/rv_async_rst_dff_Tdat.sv "$SV"/tt-cii/src/tt_cii_fifo.sv \
  "$SV"/tt-cii/src/tt_cii_channel.sv "$SV"/tt-cii/src/tt_cii_interface.sv "$SV"/tt-cii/src/tt_cii.sv \
  "$HERE"/crypto_ref_pkg.sv "$HERE"/crypto_cii_tb.sv > compile.log 2>&1
rc=$?
if [ $rc -ne 0 ]; then echo "=== COMPILE FAILED (rc=$rc), see compile.log ==="; tail -60 compile.log; exit $rc; fi
echo "=== compile OK ==="

"$BUILD/simv" -no_save "$@" > run.log 2>&1
rc=$?
grep -E "^\[(RESULT|PERF|KAT|TB)\]|\*\*\* (PASSED|FAILED)" run.log | grep -v "^\[TB\]\[ERR\]" | tail -150
echo "DUT-originated Error/Fatal lines: $(grep -cE '^(Error|Fatal)|\$error|\$fatal' run.log) (T12 expects some)"
if grep -q "\*\*\* PASSED \*\*\*" run.log; then echo "=== TB PASSED ==="; exit 0; else echo "=== TB FAILED (rc=$rc) ==="; exit 1; fi
