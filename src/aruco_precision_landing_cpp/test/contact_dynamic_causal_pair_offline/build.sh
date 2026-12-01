#!/usr/bin/env bash
set -euo pipefail
D=$(dirname "$0")
P=$(dirname "$(dirname "$D")")
OUT=${1:?evidence directory required}
test "$OUT" = build/contact_dynamic_causal_pair_20261201
test "$(df -Pm . | awk 'NR==2 {print $4}')" -ge 512
test ! -e "$OUT/pair.started.json"
mkdir -p "$OUT"
build=$(mktemp -d "$OUT/compile.XXXXXXXX")
exec > >(tee "$build/build.log") 2>&1
sha256sum -c "$D/pins.sha256"
g++ --version
dpkg-query -W g++-11 libeigen3-dev nlohmann-json3-dev python3 python3-matplotlib coreutils
g++ -std=c++17 -O2 -Wall -Wextra -Wno-maybe-uninitialized \
  -I/usr/include/eigen3 -I"$P/include" -I"$P/test" \
  -I"$P/test/terminal_nmpc_offline" -I"$P/test/contact_postcapture_offline" \
  -MMD -MF "$build/closure.d" \
  "$D/runner.cpp" "$P/test/terminal_nmpc_offline/terminal_continuous_plant.cpp" \
  "$P/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp" \
  "$P/src/terminal_nominal_model.cpp" "$P/src/terminal_synthetic_deck_trajectory.cpp" \
  "$P/src/contact_relative_state.cpp" "$P/src/deck_plane_geometry.cpp" \
  -o "$build/runner"
ldd "$build/runner"
ln "$build/runner" "$OUT/runner"
