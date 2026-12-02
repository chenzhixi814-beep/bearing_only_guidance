"""Check CRC-valid frame counts, source identification, and input errors."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile

from test_telemetry import frame, heartbeat

# 本脚本用合成的 MAVLink 字节测试离线 inspect 命令，全程在本机运行。
# CTest 把编译好的 onboard_runtime 路径作为脚本的第一个参数传入。
EXE = sys.argv[1]


def run(*args, stdin=None, code=0):
    # 启动一次 onboard_runtime inspect。args 会展开为命令行参数，
    # stdin 是可选的标准输入字节，code 是本次期望的退出码。
    result = subprocess.run([EXE, "inspect", *map(str, args)], input=stdin,
                            capture_output=True, timeout=5)
    assert result.returncode == code, result
    # stdout 有内容时解析为 Python 字典。stderr 保留原始字节，便于检查报错。
    return json.loads(result.stdout) if result.stdout else None, result.stderr


def report(count, px4):
    # 构造期望的 JSON 内容。count 是通过解析的帧数，px4 是首次识别的
    # PX4 系统 ID，0 表示尚未识别。原始帧字节缺少时间与观测信息，
    # 所以 core_input_ready 为 False。离线检查实际发送的控制报文数为 0。
    return dict(frames=count, px4_system=px4, core_input_ready=False,
                reason="missing sample time validity reset and visual contracts",
                physical_control_tx=0)


# 临时目录在退出 with 块时自动清理。rx.bin 模拟串口原始字节记录。
with tempfile.TemporaryDirectory() as directory:
    path = Path(directory) / "rx.bin"
    # 两帧的 CRC 都有效，但第一帧来自地面站，第二帧的组件 ID 是 42。
    # 识别 PX4 要求心跳声明 PX4 autopilot 且组件 ID 为 1。
    foreign = heartbeat(255, 190, 8, 6) + heartbeat(16, 42)
    # bytearray 允许修改报文。异或 1 翻转末尾 CRC 字节的一位，制造坏帧。
    bad_crc = bytearray(heartbeat(99))
    bad_crc[-1] ^= 1
    # 消息 ID 0 是 HEARTBEAT。这帧使用 MAVLink v1 和全零载荷，
    # 用于验证 v1 有效帧也能被统计。
    v1 = frame(0, bytes(9), version=1, sys=40)
    # 混入普通字节、坏帧以及两个符合身份条件的 PX4 心跳。
    mixed = b"noise" + foreign + bad_crc + heartbeat(42) + v1 + heartbeat(7)

    # 文件路径和 "-"（从 stdin 读取）应得到相同结果。两帧 foreign、
    # 两帧 PX4 心跳和一帧 v1 共 5 帧有效。最先符合条件的系统 ID 是 42，
    # 后续 ID 7 也计入帧数。b"" 表示 stderr 为空。
    path.write_bytes(mixed)
    assert run(path) == (report(5, 42), b"")
    assert run("-", stdin=mixed) == (report(5, 42), b"")
    # 只有 foreign 时仍有 2 帧有效，PX4 系统 ID 保持为 0。
    assert run("-", stdin=foreign) == (report(2, 0), b"")
    # 只有坏帧或文件为空时，仍输出 JSON 汇总，退出码为 1。
    assert run("-", stdin=bad_crc, code=1) == (report(0, 0), b"")
    path.write_bytes(b"")
    assert run(path, code=1) == (report(0, 0), b"")

    # 文件不存在或误传目录时，退出码同样为 1，错误写入 stderr。
    missing = path.with_name("missing.bin")
    for invalid_path in (missing, path.parent):
        output, error = run(invalid_path, code=1)
        assert output is None and error
    # 参数缺失、包含未知选项或参数过多时，退出码为 2，且没有 JSON。
    for args in [(), ("--unknown",), (missing, "--unknown"), ("-", "-")]:
        output, error = run(*args, code=2)
        assert output is None and error

# 检查总帮助是否列出目前的离线诊断入口。text=True 将输出解码为字符串，
# check=True 会在 --help 的退出码非 0 时直接抛出异常。
help_text = subprocess.run([EXE, "--help"], capture_output=True, text=True,
                           check=True, timeout=5).stdout
assert "inspect <rx.bin|->" in help_text
assert "time-inspect <timing.jsonl|->" in help_text
assert "preview" not in help_text
# 已移除的子命令也实际调用一次，确认它们返回用法错误。
for removed in ("preview", "time-preview"):
    result = subprocess.run([EXE, removed, "unused"], capture_output=True, timeout=5)
    assert result.returncode == 2 and result.stderr

print("PASS inspect CLI frame counts, identity, and failures")
