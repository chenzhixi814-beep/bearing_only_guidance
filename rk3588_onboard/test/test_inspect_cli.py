"""Check CRC-valid frame counts, source identification, and input errors."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile

from test_telemetry import frame, heartbeat

EXE = sys.argv[1]


def run(*args, stdin=None, code=0):
    result = subprocess.run([EXE, "inspect", *map(str, args)], input=stdin,
                            capture_output=True, timeout=5)
    assert result.returncode == code, result
    return json.loads(result.stdout) if result.stdout else None, result.stderr


def report(count, px4):
    return dict(frames=count, px4_system=px4, core_input_ready=False,
                reason="missing sample time validity reset and visual contracts",
                physical_control_tx=0)


with tempfile.TemporaryDirectory() as directory:
    path = Path(directory) / "rx.bin"
    foreign = heartbeat(255, 190, 8, 6) + heartbeat(16, 42)
    bad_crc = bytearray(heartbeat(99))
    bad_crc[-1] ^= 1
    v1 = frame(0, bytes(9), version=1, sys=40)
    mixed = b"noise" + foreign + bad_crc + heartbeat(42) + v1 + heartbeat(7)

    path.write_bytes(mixed)
    assert run(path) == (report(5, 42), b"")
    assert run("-", stdin=mixed) == (report(5, 42), b"")
    assert run("-", stdin=foreign) == (report(2, 0), b"")
    assert run("-", stdin=bad_crc, code=1) == (report(0, 0), b"")
    path.write_bytes(b"")
    assert run(path, code=1) == (report(0, 0), b"")

    missing = path.with_name("missing.bin")
    for invalid_path in (missing, path.parent):
        output, error = run(invalid_path, code=1)
        assert output is None and error
    for args in [(), ("--unknown",), (missing, "--unknown"), ("-", "-")]:
        output, error = run(*args, code=2)
        assert output is None and error

help_text = subprocess.run([EXE, "--help"], capture_output=True, text=True,
                           check=True, timeout=5).stdout
assert "inspect <rx.bin|->" in help_text
assert "time-inspect <timing.jsonl|->" in help_text
assert "preview" not in help_text
for removed in ("preview", "time-preview"):
    result = subprocess.run([EXE, removed, "unused"], capture_output=True, timeout=5)
    assert result.returncode == 2 and result.stderr

print("PASS inspect CLI frame counts, identity, and failures")
