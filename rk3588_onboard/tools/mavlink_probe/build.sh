#!/bin/sh
set -eu
echo "Migrated: building unified runtime; use onboard_runtime_aarch64 mavlink <arguments>" >&2
exec sh "$(dirname "$0")/../build_runtime.sh"
