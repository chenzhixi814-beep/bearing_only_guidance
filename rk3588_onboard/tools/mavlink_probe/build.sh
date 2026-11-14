#!/bin/sh
set -eu
base=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
headers=${MAVLINK_HEADERS:-/home/lazzzy/Projects/mavlink/out}
out="$base/../../artifacts/build"
mkdir -p "$out"
cc -O2 -Wall -Wextra -Werror -Wno-address-of-packed-member -I "$headers" "$base/mavlink_probe.c" -o "$out/mavlink_probe_host" -lm
python-zig cc -target aarch64-linux-musl -O2 -static -Wall -Wextra -Werror -Wno-address-of-packed-member -I "$headers" "$base/mavlink_probe.c" -o "$out/mavlink_probe_aarch64" -lm
sha256sum "$out/mavlink_probe_aarch64"
python3 "$base/provenance.py" "$headers" "$out"
