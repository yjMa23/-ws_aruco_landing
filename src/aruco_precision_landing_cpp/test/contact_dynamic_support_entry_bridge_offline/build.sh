#!/usr/bin/env bash
set -euo pipefail
P=src/aruco_precision_landing_cpp
D="$P/test/contact_dynamic_support_entry_bridge_offline"
OUT="$(realpath "${1:?provide an existing evidence directory}")"
BASE="$(realpath build/contact_dynamic_support_entry_bridge_20261202)"
[[ "$OUT" == "$BASE" || "$OUT" == "$BASE/"* ]]
[[ ! -e "$OUT/arms.json" && ! -e "$OUT/summary.json" && ! -e "$OUT/SHA256SUMS" ]]
for location in "$OUT" /tmp; do
  df -Pm "$location" | awk 'END {exit ($4 < 512)}'
done
sha256sum --strict -c "$D/inputs.sha256" >/dev/null
RUN="$(mktemp -d /tmp/contact-bridge.XXXXXX)"
env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC TMPDIR="$RUN" timeout 180s g++-11 \
  -std=c++17 -O1 -Wall -Wextra -ffunction-sections -fdata-sections -Wl,--gc-sections \
  -I/usr/include/eigen3 -I"$P/include" -I"$P/test" -I"$P/test/terminal_nmpc_offline" \
  -I"$P/test/contact_postcapture_offline" "$D/point_evaluator.cpp" \
  "$P/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp" \
  "$P/test/terminal_nmpc_offline/terminal_continuous_plant.cpp" \
  "$P/src/terminal_nominal_model.cpp" -o "$RUN/point_evaluator"
env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC OPENBLAS_NUM_THREADS=1 timeout 60s \
  /usr/bin/python3 -B "$D/bridge.py" "$RUN/point_evaluator" "$OUT" "${2:-full}"
(
  set -o noclobber
  sha256sum "$D"/{bridge.py,point_evaluator.cpp,build.sh,inputs.sha256} \
    docs/reference/CONTACT_DYNAMIC_SUPPORT_ENTRY_BRIDGE.md \
    docs/guides/CONTACT_DYNAMIC_SUPPORT_ENTRY_BRIDGE_BUILD.md \
    "${OUT#"$PWD"/}"/{arms,summary}.json "${OUT#"$PWD"/}"/*.native.json > "$OUT/SHA256SUMS"
)
