#!/bin/sh
set -eu
base=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
core="$base/../bearing_only_guidance_core"
out="$base/artifacts/build"
headers=${MAVLINK_HEADERS:-/home/lazzzy/Projects/mavlink/out}
cmake -S "$base" -B "$out/runtime" -DCMAKE_BUILD_TYPE=Debug -DMAVLINK_HEADERS="$headers"
cmake --build "$out/runtime" -j 4
ctest --test-dir "$out/runtime" --output-on-failure
mkdir -p "$out/toolchain"
printf '#!/bin/sh\nexec python-zig cc -target aarch64-linux-musl "$@"\n' > "$out/toolchain/cc"
printf '#!/bin/sh\nexec python-zig c++ -target aarch64-linux-musl "$@"\n' > "$out/toolchain/cxx"
chmod +x "$out/toolchain/cc" "$out/toolchain/cxx"
cmake -S "$base" -B "$out/arm64" -DCMAKE_SYSTEM_NAME=Linux -DCMAKE_SYSTEM_PROCESSOR=aarch64 -DCMAKE_C_COMPILER="$out/toolchain/cc" -DCMAKE_CXX_COMPILER="$out/toolchain/cxx" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXE_LINKER_FLAGS=-static -DMAVLINK_HEADERS="$headers"
cmake --build "$out/arm64" --target onboard_runtime -j 4
cp "$out/arm64/onboard_runtime" "$out/onboard_runtime_aarch64"
sha256sum "$out/onboard_runtime_aarch64"

MAVLINK_HEADERS="$headers" python3 "$base/tools/runtime_provenance.py"
python3 "$base/tools/mavlink_provenance.py" "$headers" "$out"
