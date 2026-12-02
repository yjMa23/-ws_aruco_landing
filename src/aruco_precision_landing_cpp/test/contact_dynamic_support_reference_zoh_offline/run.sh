#!/usr/bin/env bash
set -euo pipefail
set -o noclobber
P=src/aruco_precision_landing_cpp
D="$P/test/contact_dynamic_support_reference_zoh_offline"
OUT=build/contact_dynamic_support_reference_zoh_20261202
[[ "${1:-run}" == run || "${1:-run}" == check ]]
mkdir -p "$OUT"
[[ ! -e "$OUT/run.started.json" && ! -e "$OUT/preregistration.json" ]]
for location in "$OUT" /tmp; do
  df -Pm "$location" | awk 'END {exit ($4 < 512)}'
done
sha256sum --strict -c "$D/inputs.sha256"
TEMP_BUILD="$(mktemp -d /tmp/contact-zoh.XXXXXX)"
env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC TMPDIR="$TEMP_BUILD" timeout 180s g++-11 \
  -std=c++17 -O1 -Wall -Wextra -ffunction-sections -fdata-sections -Wl,--gc-sections \
  -I/usr/include/eigen3 -I"$P/include" -I"$P/test" -I"$P/test/terminal_nmpc_offline" \
  -I"$P/test/contact_postcapture_offline" "$D/runner.cpp" \
  "$P/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp" \
  "$P/test/terminal_nmpc_offline/terminal_continuous_plant.cpp" \
  "$P/src/terminal_nominal_model.cpp" -o "$TEMP_BUILD/contact_zoh"
env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC timeout 60s \
  /usr/bin/python3 -B "$D/execute.py" "$TEMP_BUILD/contact_zoh" "${1:-run}"
if [[ "${1:-run}" == check ]]; then exit 0; fi
STATUS=0
env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC timeout 60s \
  /usr/bin/python3 -B "$D/readback.py" "$OUT" >"$OUT/readback.json" 2>"$OUT/readback.stderr" || STATUS=1
env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC MPLBACKEND=Agg MPLCONFIGDIR="$TEMP_BUILD/mpl" \
  timeout 60s /usr/bin/python3 -B "$D/plot.py" "$OUT" 2>"$OUT/plot.stderr" || STATUS=1
sha256sum "$OUT"/* "$D"/* > "$OUT/SHA256SUMS"
exit "$STATUS"
