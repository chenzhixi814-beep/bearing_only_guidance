"""Exercise file and stdin replay, historical windows, and exit status."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile

EXE = sys.argv[1]
START = 1_000_000_000


def sync(received, epoch=0, valid=True):
    return dict(type="sync", received_ns=received, epoch=epoch,
                sync_valid=valid, accepted=valid)


def odometry(sample, received, velocity, epoch=0):
    return dict(type="odometry", received_ns=received, sample_ns=sample,
                epoch=epoch, sync_valid=True, reason="ready", q=[1, 0, 0, 0],
                velocity=[velocity, 0, 0])


def jsonl(rows):
    return "".join(json.dumps(row) + "\n" for row in rows)


def run(*args, stdin=None, code=0):
    result = subprocess.run([EXE, "time-inspect", *map(str, args)], input=stdin,
                            capture_output=True, text=True, timeout=5)
    assert result.returncode == code, result
    return list(map(json.loads, result.stdout.splitlines())), result.stderr


def single(path, sample, now, *args, code=0):
    output, error = run(path, "--sample-ns", sample, "--now-ns", now,
                        *args, code=code)
    assert not error and len(output) == 2, (output, error)
    return output


def summary(records, queries, matched, skipped=0):
    return dict(type="summary", records=records, physical_control_tx=0,
                queries=queries, matched=matched, unmatched=queries - matched,
                skipped_missing_received_ns=skipped)


left = odometry(START, START + 1_000_000, 2)
right = odometry(START + 20_000_000, START + 21_000_000, 3)
sample = START + 10_000_000
boundary = right["received_ns"]
obs = dict(type="observation", sample_ns=sample, now_ns=boundary)
ready = dict(type="match", observation_ns=sample, now_ns=boundary, matched=True,
             core_input_ready=False, physical_control_tx=0,
             reason="time_matched_only", epoch=0, q=[1, 0, 0, 0],
             velocity=[2, 0, 0], velocity_sample_ns=START)

with tempfile.TemporaryDirectory() as directory:
    path = Path(directory) / "timing.jsonl"
    batch = jsonl([sync(START), left, obs, right, obs])
    path.write_text(batch)
    output, error = run(path)
    assert not error
    assert output == [
        dict(type="match", observation_ns=sample, now_ns=boundary, matched=False,
             core_input_ready=False, physical_control_tx=0, reason="waiting_right_sample"),
        ready,
        summary(3, 2, 1),
    ]
    assert run("-", stdin=batch) == (output, "")
    assert run(path, "--assert", code=1) == (output, "")
    assert run("-", "--assert", stdin=jsonl([sync(START), left, right, obs])) == (
        [ready, summary(3, 1, 1)], ""
    )
    assert run("-", "--assert", stdin=jsonl([sync(START)]), code=1) == (
        [summary(1, 0, 0)], ""
    )
    assert run("-", stdin="") == ([summary(0, 0, 0)], "")

    # File order would cache the right sample first and reject the older sample.
    path.write_text(jsonl([right, sync(START), left]))
    assert single(path, sample, boundary, "--assert") == [ready, summary(3, 1, 1)]

    # Sorting preserves original order at ties, including for duplicate samples.
    # A future epoch change appears first in the log. The right sample is included
    # precisely at its receive time, even though its sample time is earlier.
    reset_at = boundary + 1_000_000
    rows = [sync(reset_at, epoch=1), dict(left, received_ns=boundary),
            odometry(START, boundary, 99), right, sync(START),
            {"type": "observation"}, {"type": "sync"},
            dict(left, received_ns=None)]
    path.write_text(jsonl(rows))
    assert single(path, sample, boundary, "--assert") == [ready, summary(4, 1, 1, 2)]

    # A usable left sample precedes the right sample's late receipt.
    rows[1] = left
    path.write_text(jsonl(rows))
    miss, totals = single(path, sample, boundary - 1, "--assert", code=1)
    assert miss["reason"] == "waiting_right_sample"
    assert totals == summary(2, 1, 0, 2)
    miss, totals = single(path, sample, reset_at)
    assert miss["reason"] == "missing_left_sample"
    assert totals == summary(5, 1, 0, 2)

    # Expiry uses historical now, even when the log contains no invalidation.
    path.write_text(jsonl([sync(START), left, right]))
    expired = START + 3_000_000_000
    miss, totals = single(path, expired, expired)
    assert miss["reason"] == "sync_invalid" and totals == summary(3, 1, 0)

    # The original replay validates required fields. Single-query mode skips
    # missing receive times but still checks the format after the query window.
    for row in [{"type": "sync"}, dict(sync(START), received_ns=None),
                dict(sync(START), received_ns=1.5), {"type": "unknown"}]:
        assert run("-", stdin=jsonl([row]), code=1)[1]
    path.write_text(jsonl([sync(START), left, right, dict(sync(reset_at), epoch="bad")]))
    assert run(path, "--sample-ns", sample, "--now-ns", boundary, code=1)[1]

    path.write_text(jsonl([sync(START), left, right]) + json.dumps(sync(reset_at)))
    output, error = run(path, "--sample-ns", sample, "--now-ns", boundary, code=1)
    assert not output and "truncated" in error
    assert "truncated" in run("-", stdin='{"type":', code=1)[1]
    assert run("-", stdin='{"type":\n', code=1)[1]

    missing = path.with_name("missing.jsonl")
    assert run(missing, code=1)[1]
    assert run(path.parent, code=1)[1]
    for args in [(), ("--assert",), (missing, "--unknown"),
                 (missing, "--assert", "--assert"),
                 (missing, "--sample-ns"), (missing, "--sample-ns", 1),
                 (missing, "--now-ns", 1),
                 (missing, "--sample-ns", 0, "--now-ns", 1, "--sample-ns", 0),
                 (missing, "--sample-ns", 0, "--now-ns", 1, "--now-ns", 1)]:
        assert run(*args, code=2)[1]
    for value in ("", "-1", "9223372036854775808", "1.5", "3ns"):
        assert run(missing, "--sample-ns", value, "--now-ns", 1, code=2)[1]
    output, error = run("-", "--sample-ns", 0, "--now-ns", 2**63 - 1, stdin="")
    assert not error and output[0]["now_ns"] == 2**63 - 1
    assert output[1] == summary(0, 1, 0)

print("PASS time CLI file/stdin replay, historical queries, and failures")
