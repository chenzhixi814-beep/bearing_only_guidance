#!/bin/sh
set -eu
base=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
core="$base/../bearing_only_guidance_core"
out="$base/artifacts/build"
headers=${MAVLINK_HEADERS:-/home/lazzzy/Projects/mavlink/out}
cmake -S "$base" -B "$out/runtime" -DCMAKE_BUILD_TYPE=Debug -DMAVLINK_HEADERS="$headers"
cmake --build "$out/runtime" -j 4
ctest --test-dir "$out/runtime" --output-on-failure
mkdir -p "$out/runtime-deps"
ln -sfn /usr/include/nlohmann "$out/runtime-deps/nlohmann"
python-zig c++ -target aarch64-linux-musl -static -std=c++17 -O2 -I "$headers" -I "$base/include" -I "$core/include" -I /usr/include/eigen3 -I "$out/runtime-deps" "$base/src/runtime.cpp" "$core/src/math.cpp" "$core/src/estimator.cpp" "$core/src/guidance.cpp" -o "$out/onboard_runtime_aarch64"
sha256sum "$out/onboard_runtime_aarch64"
