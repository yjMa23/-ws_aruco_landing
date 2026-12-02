#!/usr/bin/env bash
set -euo pipefail
export LC_ALL=C
export PYTHONDONTWRITEBYTECODE=1

src=src/aruco_precision_landing_cpp/test/contact_dynamic_window_support_numerical_domain_offline
old=src/aruco_precision_landing_cpp/test/contact_dynamic_window_support_readiness_offline
frozen=build/contact_dynamic_window_support_readiness_20261202/adoption_validation/rebuild
root=build/contact_dynamic_window_support_numerical_domain_20261202
out=${1:?supply a fresh child directory under the allowed build path}
[[ "$out" =~ ^build/contact_dynamic_window_support_numerical_domain_20261202/[a-zA-Z0-9_-]+$ ]]
[[ "$(df -Pk . | awk 'NR == 2 {print $4}')" -ge 524288 ]]
mkdir -p "$root"
mkdir "$out"
ulimit -f 16384
ulimit -c 0
exec > "$out/tests.log" 2>&1
start=$SECONDS
sha256sum --check "$src/inputs.sha256" > "$out/input-check.log"
flags=(-std=c++17 -O2 -Wall -Wextra -Werror -fno-fast-math -ffp-contract=off)
{
  date -u '+%Y-%m-%dT%H:%M:%SZ'
  g++ --version | head -1
  python3 -c 'import sys, mpmath; print(sys.version); print("mpmath", mpmath.__version__)'
  dpkg-query -W nlohmann-json3-dev libeigen3-dev
  printf 'Compiler flags: %s\n' "${flags[*]}"
} > "$out/toolchain.txt"
g++ "${flags[@]}" "$src/query.cpp" -o "$out/query"
g++ "${flags[@]}" "$src/interval_test.cpp" -o "$out/interval_test"
g++ "${flags[@]}" -I/usr/include/eigen3 "$old/query.cpp" -o "$out/historical_query"
"$out/interval_test"
python3 "$src/counterexample.py" "$out/historical_query" historical > "$out/historical-counterexample.json"
python3 "$src/counterexample.py" "$out/query" current > "$out/current-counterexample.json"
"$out/query" < "$frozen/requests.jsonl" > "$out/grid.jsonl"
python3 "$src/verify.py" "$out"
sha256sum --check "$src/inputs.sha256" > "$out/input-check-after.log"
sha256sum "$src"/* docs/reference/CONTACT_DYNAMIC_WINDOW_SUPPORT_NUMERICAL_DOMAIN.md \
  docs/guides/CONTACT_DYNAMIC_WINDOW_SUPPORT_NUMERICAL_DOMAIN_BUILD.md > "$out/source.sha256"
printf 'Bounded offline verification completed in %ss\n' "$((SECONDS-start))"
sha256sum "$out"/{query,interval_test,historical_query,grid.jsonl,verification.json,differences.json,preparation.json,frozen-witnesses.jsonl,adversarial-requests.jsonl,adversarial-results.jsonl,historical-counterexample.json,current-counterexample.json,sealed-contact-observations.json,toolchain.txt,input-check.log,input-check-after.log,source.sha256,tests.log} > "$out/results.sha256"
