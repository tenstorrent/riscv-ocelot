#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# VCS elaboration lint for the Caracal CII crypto coprocessor wrapper (HXI port 1).
# Sibling of vpu/lint_vpu_cii.sh.
#
#   Usage:  ./lint_crypto_cii.sh [REPO_ROOT]   (default REPO_ROOT=/root/my-chipyard)
#   Env:    BUILD=<dir> (default /localdev/$(whoami)/crypto_cii_lint)
#           VCS_HOME must be set. Defines CRYPTO_ASSERTS so the SVA blocks elaborate.
#   Run it through the batch scheduler (site policy), not on the login node.
# ---------------------------------------------------------------------------
set -euo pipefail

REPO="${1:-/root/my-chipyard}"
SV="$REPO/generators/boom/src/main/sv/v4"
CR="$SV/crypto"
ME="$(whoami)"
BUILD="${BUILD:-/localdev/$ME/crypto_cii_lint}"
[ -n "${VCS_HOME:-}" ] && export PATH="$VCS_HOME/bin:$PATH"
mkdir -p "/localdev/$ME/TMPDIR"
export TMPDIR="/localdev/$ME/TMPDIR"

mkdir -p "$BUILD"; cd "$BUILD"

cat > cii_lint_tb.sv <<'TBEOF'
`include "tt_cii_caracal_pkg.svh"
module cii_lint_tb import tt_cii_caracal_pkg::*; ;
  logic clk = 1'b0, rst_n = 1'b0;
  tt_cii_interface #(
    .INSTR_T(cii_caracal_instr_t), .SRCID_T(cii_caracal_srcid_t),
    .SRC_OFFSET_T(cii_caracal_offset_t), .DST_OFFSET_T(cii_caracal_offset_t),
    .TAG_T(cii_caracal_tag_t), .SRC_DATA_T(cii_caracal_data_t),
    .DST_DATA_T(cii_caracal_data_t), .WB_STATUS_T(cii_caracal_wb_status_t),
    .SRC_FRWD_HINT_T(cii_caracal_frwd_hint_t),
    .CII_NUM_INST_ISSUE(CII_NUM_INST_ISSUE), .CII_NUM_SRC_REQ(CII_NUM_SRC_REQ),
    .CII_NUM_SRC_DAT_RSP(CII_NUM_SRC_DAT_RSP), .CII_NUM_DST_WB(CII_NUM_DST_WB),
    .CII_MISA(CII_MISA)
  ) intf (.clk(clk), .rst_n(rst_n));
  logic dbg_v; logic [256*8-1:0] dbg_d; logic [7:0] dbg_m;
  tt_crypto_cii_wrapper_top #(.VLEN(256)) dut (
    .clk(clk), .reset_n(rst_n), .cii_intf(intf.coprocessor),
    .debug_wb_vec_valid(dbg_v), .debug_wb_vec_wdata(dbg_d), .debug_wb_vec_wmask(dbg_m));
endmodule
TBEOF

vcs -sverilog -full64 -nc -q -no_save +error+30 +define+CRYPTO_ASSERTS -top cii_lint_tb -o "$BUILD/simv" \
  +incdir+"$CR" +incdir+"$SV"/tt-cii/src \
  "$SV"/tt-cii/src/tt_cii_caracal_pkg.svh "$CR"/pkg/crypto_pkg.sv \
  "$CR"/cells/fifo_v2.sv "$CR"/cells/fifo_v3.sv "$CR"/cells/fall_through_register.sv \
  "$CR"/ip/aes/*.sv "$CR"/ip/gcm/*.sv "$CR"/ip/sha2/*.sv "$CR"/ip/sm3/*.sv "$CR"/ip/sm4/*.sv \
  "$CR"/aes.sv "$CR"/gcm.sv "$CR"/sha.sv "$CR"/sm3.sv "$CR"/sm4.sv \
  "$CR"/operand_collector.sv "$CR"/execution_units.sv "$CR"/write_back.sv "$CR"/crypto_unit.sv \
  "$CR"/tt_crypto_decode.sv "$CR"/tt_crypto_req_seq.sv "$CR"/tt_crypto_steer.sv \
  "$CR"/tt_crypto_pe_push.sv "$CR"/tt_crypto_oldvd_ring.sv "$CR"/tt_crypto_rbuf.sv \
  "$CR"/tt_crypto_wb_seq.sv "$CR"/tt_crypto_cii_wrapper_top.sv \
  "$SV"/tt-cii/src/tt_cii_fifo.sv "$SV"/tt-cii/src/tt_cii_interface.sv \
  cii_lint_tb.sv

echo "=== elaboration OK: $BUILD/simv ==="
