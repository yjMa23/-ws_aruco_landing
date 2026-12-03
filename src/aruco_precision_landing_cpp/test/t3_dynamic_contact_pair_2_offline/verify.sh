#!/usr/bin/env bash
set -euo pipefail

root=$(realpath "${1:?workspace root required}")
t3=$(realpath "${2:?read-only T3 evidence directory required}")
delivery=$(realpath "${3:?read-only delivery Git object store required}")
adapter=$(realpath "${4:?frozen adapter source path required}")
scratch=$(realpath "${5:?fresh scratch directory required}")
if [[ "$scratch" != /tmp/* || -n "$(ls -A "$scratch")" ]]; then
  echo "BLOCKED_SCRATCH_ISOLATION" >&2
  exit 2
fi
export LC_ALL=C TZ=UTC TMPDIR="$scratch" GIT_OPTIONAL_LOCKS=0
cd "$root"
package=src/aruco_precision_landing_cpp
pair="$package/test/t3_dynamic_contact_pair_2_offline"
first="$package/test/t3_dynamic_contact_pair_1_offline"
legacy="$package/test/t3_single_cycle_command_replay_offline"
timeout 15s python3 -I -B "$pair/offline.py" "$root" "$t3" "$delivery" "$adapter"

mkdir "$scratch/sealed-regressions"
timeout 45s bash "$first/verify.sh" "$root" "$t3" "$scratch/sealed-regressions" \
  > "$scratch/sealed-regressions.log" 2>&1 || {
  cat "$scratch/sealed-regressions.log" >&2
  exit 2
}
cat "$scratch/sealed-regressions.log"
timeout 15s python3 -B -m unittest discover -s "$legacy" -v \
  > "$scratch/single-cycle-tests-repeat.log" 2>&1 || {
  cat "$scratch/single-cycle-tests-repeat.log" >&2
  exit 2
}
grep -Fq 'Ran 15 tests' "$scratch/sealed-regressions.log"
grep -Fq 'Ran 15 tests' "$scratch/single-cycle-tests-repeat.log"
[[ $(grep -Fc 'Ran 9 tests' "$scratch/sealed-regressions.log") == 2 ]]

closure="$scratch/closure"
for source in "$pair/project.cpp" "$first/project.cpp" \
  "$package/test/contact_window_interface_offline/window_safety.hpp" \
  "$package/src/terminal_nominal_model.cpp" \
  "$package/include/aruco_precision_landing_cpp/terminal_nominal_model.hpp" \
  "$package/include/aruco_precision_landing_cpp/contact_relative_state.hpp"; do
  install -D -m 0444 "$source" "$closure/$source"
done

timeout 25s g++-11 -std=c++17 -O1 -Wall -Wextra -ffunction-sections -fdata-sections \
  -I/usr/include/eigen3 -I"$closure/$package/include" -I"$closure/$package/test" \
  "$closure/$pair/project.cpp" "$closure/$package/src/terminal_nominal_model.cpp" \
  -Wl,--gc-sections -o "$scratch/project"
nm -C --defined-only "$scratch/project" > "$scratch/project.symbols"
if ! grep -Fq 'TerminalNominalModel::pack_control(' "$scratch/project.symbols" ||
   grep -Ei 'Episode::|TerminalContinuousPlant|Postcapture|interpolate|integrat|solver|TerminalNominalModel::(step|evaluate)' \
     "$scratch/project.symbols"; then
  echo "BLOCKED_PROJECTOR_LINK_ISOLATION" >&2
  exit 2
fi

for repeat in 1 2; do
  timeout 25s python3 -I -B "$pair/test_offline.py" "$root" "$t3" "$delivery" "$adapter" \
    "$scratch/project" "$scratch" > "$scratch/pair2-$repeat.jsonl"
done
cmp "$scratch/pair2-1.jsonl" "$scratch/pair2-2.jsonl"
cmp "$pair/evidence.jsonl" "$scratch/pair2-1.jsonl"
echo "PASS first pair and single-cycle archives, Pair 2 tests, and new evidence reproduced byte-for-byte twice"
