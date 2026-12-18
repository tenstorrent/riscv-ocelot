#!/usr/bin/env bash
# Submit the crypto CII testbench to LSF (this site: LSF, LSF_UNIT_FOR_LIMITS=GB).
#   submit_crypto_cii_tb.sh <run-name> [simv plusargs...]
#   env: DEFS="+define+RING_DEPTH_TB=1"  MEM_GB=16  CORES=4  QUEUE=<only if needed>
# Job runs in /localdev/$(whoami)/crypto_cii_tb/<run> on the compute host, with TMPDIR set, and copies the
# logs to tb/logs/<run>/ (NFS) before it exits. LSF stdout/stderr goes to tb/logs/<run>.lsf.log.
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN="${1:-tb}"; shift || true
MEM_GB="${MEM_GB:-16}"; CORES="${CORES:-4}"
mkdir -p "$HERE/logs"
set +e
if [ -f /site/lsf/aus-hw/conf/profile.lsf ]; then source /site/lsf/aus-hw/conf/profile.lsf
elif [ -f /site/lsf/conf/profile.lsf ]; then source /site/lsf/conf/profile.lsf; fi
set -e
Q=(); [ -n "${QUEUE:-}" ] && Q=(-q "$QUEUE")
export RUN DEFS="${DEFS:-}"
bsub "${Q[@]}" -J "crypto_tb_$RUN" -n "$CORES" -M "$MEM_GB" -R "rusage[mem=$MEM_GB] span[hosts=1]" \
  -o "$HERE/logs/$RUN.lsf.log" bash "$HERE/run_crypto_cii_tb.sh" "$@"
