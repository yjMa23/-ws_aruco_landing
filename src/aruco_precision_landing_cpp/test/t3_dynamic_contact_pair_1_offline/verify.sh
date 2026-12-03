#!/usr/bin/env bash
set -euo pipefail

root=$(realpath "${1:?workspace root required}")
t3=$(realpath "${2:?read-only T3 evidence directory required}")
scratch=$(realpath "${3:?fresh scratch directory required}")
case "$scratch" in
  /tmp/*) ;;
  *) echo "BLOCKED: scratch directory must be under /tmp" >&2; exit 2 ;;
esac
if [[ -n "$(ls -A "$scratch")" ]]; then
  echo "BLOCKED: scratch directory is not empty" >&2
  exit 2
fi

cd "$root"
package=src/aruco_precision_landing_cpp
pair="$package/test/t3_dynamic_contact_pair_1_offline"
reviewed="$package/test/t3_single_cycle_command_replay_offline"
python3 -I -B "$pair/offline.py" "$root" "$t3"

g++-11 -std=c++17 -O1 -Wall -Wextra -ffunction-sections -fdata-sections \
  -I/usr/include/eigen3 -I"$package/include" -I"$package/test" \
  "$pair/project.cpp" "$package/src/terminal_nominal_model.cpp" \
  -Wl,--gc-sections -o "$scratch/project"
nm -C --defined-only "$scratch/project" > "$scratch/project.symbols"
if ! grep -Fq 'TerminalNominalModel::pack_control(' "$scratch/project.symbols" ||
   grep -E 'Episode::|TerminalContinuousPlant|Postcapture|\bsolver\b|TerminalNominalModel::(step|evaluate)' \
     "$scratch/project.symbols"; then
  echo "BLOCKED: projector link isolation" >&2
  exit 2
fi

timeout 15s python3 -B -m unittest discover -s "$reviewed" -v
for repeat in 1 2; do
  timeout 15s python3 -I -B "$reviewed/replay.py" --root "$root" > "$scratch/regression-$repeat.json"
  cmp "$reviewed/evidence.json" "$scratch/regression-$repeat.json"
  timeout 15s python3 -I -B "$pair/test_offline.py" "$root" "$t3" "$scratch/project" \
    > "$scratch/pair-$repeat.jsonl"
  cmp "$pair/evidence.jsonl" "$scratch/pair-$repeat.jsonl"
done
echo "PASS both regressions and pair checks reproduced byte-for-byte twice"
