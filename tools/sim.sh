#!/usr/bin/env bash
# Compile + elaborate + run one testbench with NVC; VCD to build/<name>/<tb>.vcd.
#
# Usage: [PME_WAVE=1] bash tools/sim.sh <name> <tb_entity> <filelist.f> [stop_time e.g. 20ms]
#   filelist.f: one VHDL file per line, relative to project root, in compile order; '#' = comment.
# Exit code: 0 = testbench finished without assertion failure.
set -uo pipefail

readonly ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
export PATH="$PATH:/c/Program Files/NVC/bin"
readonly TAIL_LINES=15

[[ $# -ge 3 ]] || { sed -n '2,7p' "$0" | sed 's/^# \{0,1\}//'; exit 2; }
name=$1 tb=$2 flist=$3 stop=${4:-}
[[ -f $flist ]] || { echo "file list not found: $flist" >&2; exit 2; }

mapfile -t files < <(sed -e 's/\r$//' -e 's/#.*//' -e 's/[[:space:]]*$//' "$flist" | grep -v '^[[:space:]]*$')
[[ ${#files[@]} -gt 0 ]] || { echo "empty file list: $flist" >&2; exit 2; }

out="build/$name"
mkdir -p "$out"
log="$out/$tb.log"
# Waves are opt-in (PME_WAVE=1): NVC's FST->VCD conversion fails with "fstReaderOpen failed"
# on testbenches that finish at 0 ms (pure package/function tests), which would turn a PASS into rc=1.
run_opts=()
[[ ${PME_WAVE:-0} == 1 ]] && run_opts+=(--format=vcd "--wave=$out/$tb.vcd")
[[ -n $stop ]] && run_opts+=("--stop-time=$stop")

nvc --std=2008 "--work=work:$out/work" -a "${files[@]}" -e "$tb" -r "${run_opts[@]}" > "$log" 2>&1
rc=$?
tail -n "$TAIL_LINES" "$log"
echo "[sim] name=$name tb=$tb rc=$rc log=$log wave=$([[ ${PME_WAVE:-0} == 1 ]] && echo "$out/$tb.vcd" || echo off)"
exit $rc
