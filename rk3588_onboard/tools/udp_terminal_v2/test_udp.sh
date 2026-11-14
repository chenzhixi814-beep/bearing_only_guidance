#!/bin/sh
# Arguments: port max_console_hex_bytes log_root display(all|summary|none)
set -eu
base=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
case "$(uname -m)" in
    aarch64|arm64) receiver="$base/bin/udp_receiver_aarch64" ;;
    armv7l|armv8l) receiver="$base/bin/udp_receiver_armv7" ;;
    *)
        echo "Unsupported architecture: $(uname -m); compile the C sources with your SDK." >&2
        exit 1 ;;
esac
if [ ! -f "$receiver" ]; then
    echo "Missing $receiver; upload the complete udp_terminal_v2 folder." >&2
    exit 1
fi
chmod u+x "$receiver"
exec "$receiver" "${1:-12345}" "${2:-0}" "${3:-$base/logs}" "${4:-summary}"
