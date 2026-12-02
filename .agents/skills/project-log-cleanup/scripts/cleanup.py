#!/usr/bin/env python3
"""Preview or remove generated logs from the two configured Linux checkouts."""

import argparse
import errno
import fcntl
import os
from pathlib import Path
import re
import shutil
import stat
import subprocess
import sys


PROJECT = Path("/home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance")
PX4 = Path("/home/lazzzy/Projects/PX4-Autopilot")
FLIGHT_LOGS = {".ulg", ".px4log"}
PROJECT_LOGS = FLIGHT_LOGS | {".log", ".mcap"}
SESSION_MARKERS = {"launch.resolved.json", "session-status.json"}
AUDIT_REPORTS = {
    "final-checks.txt", "final-run.txt", "installed-checks.txt",
    "installed-run.txt", "qgc-historical-exit.txt",
}
ARTIFACTS = {
    "build": "本机及 ARM64 构建产物",
    "logs": "运行和测试日志",
    "verification": "原始验证记录及报告",
}
DIRECTORY_FLAGS = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW | os.O_CLOEXEC
BUILD_COMMANDS = {"cmake", "ctest", "make", "gmake", "ninja", "colcon", "build_runtime.sh"}


def git(root, *args):
    # Inherited Git overrides can point ls-files at a different index or worktree.
    env = {key: value for key, value in os.environ.items() if not key.startswith("GIT_")}
    result = subprocess.run(
        ["git", "-C", str(root), *args], check=True, stdout=subprocess.PIPE, env=env,
    )
    return result.stdout


def tracked_paths(root):
    if root.resolve(strict=True) != root:
        raise RuntimeError(f"仓库路径包含符号链接 {root}")
    if os.fsdecode(git(root, "rev-parse", "--show-toplevel").removesuffix(b"\n")) != str(root):
        raise RuntimeError(f"路径不是预期的 Git 仓库根 {root}")
    # Protect both the index and HEAD, including staged deletions and gitlinks.
    index = git(root, "ls-files", "-z", "--cached")
    committed = git(root, "ls-tree", "-rz", "--name-only", "HEAD")
    return {root / os.fsdecode(name) for name in (index + committed).split(b"\0") if name}


def walk(path):
    def fail(error):
        raise error

    return os.walk(path, followlinks=False, onerror=fail)


def directory_exists(path):
    try:
        return stat.S_ISDIR(path.lstat().st_mode)
    except FileNotFoundError:
        return False


def managed_directory(root, relative):
    path = root
    for part in Path(relative).parts:
        path /= part
        if not directory_exists(path):
            if path.is_symlink() or path.exists():
                raise RuntimeError(f"管理路径必须是真实目录 {path}")
            return None
    return path


def data_candidates(data):
    sessions = data / "sessions"
    if directory_exists(sessions):
        yield from sessions.iterdir()
    for path, dirs, names in walk(data):
        directory = Path(path)
        if directory == data:
            dirs[:] = [name for name in dirs if name not in {
                "sessions", "baselines", "airframe-install-backups",
            }]
        if ".git" in dirs or ".git" in names:
            dirs.clear()
            continue
        if directory != data and SESSION_MARKERS.issubset(names) and all(
            stat.S_ISREG((directory / name).lstat().st_mode) for name in SESSION_MARKERS
        ):
            yield directory
            dirs.clear()
            continue
        audit = re.fullmatch(r"startup-console-audit-\d+", directory.name)
        for name in names:
            item = directory / name
            if item.suffix.lower() in PROJECT_LOGS or (audit and name in AUDIT_REPORTS):
                if stat.S_ISREG(item.lstat().st_mode):
                    yield item


def px4_candidates(root, tracked):
    for path, dirs, names in walk(root):
        directory = Path(path)
        if directory != root and (".git" in dirs or ".git" in names):
            dirs.clear()
            continue
        dirs[:] = [name for name in dirs if name != ".git" and directory / name not in tracked]
        for name in names:
            item = directory / name
            if item.suffix.lower() in FLIGHT_LOGS and item not in tracked:
                if stat.S_ISREG(item.lstat().st_mode):
                    yield item


def covered(path, targets):
    return path in targets or any(parent in targets for parent in path.parents)


def mountpoints():
    for line in Path("/proc/self/mountinfo").read_bytes().splitlines():
        field = line.split()[4]
        yield Path(os.fsdecode(re.sub(rb"\\([0-7]{3})", lambda m: bytes([int(m[1], 8)]), field)))


def preflight(targets, tracked, roots):
    protected = {path for path in tracked if covered(path, targets)}
    for path in targets:
        protected.update(parent for parent in path.parents if parent in tracked)
    conflicts = [f"Git 跟踪路径 {path}" for path in protected]
    for mount in mountpoints():
        if covered(mount, targets) or (
            any(mount.is_relative_to(root) for root in roots)
            and any(path.is_relative_to(mount) for path in targets)
        ):
            conflicts.append(f"挂载点 {mount}")
    if conflicts:
        return sorted(conflicts)

    for path in targets:
        if directory_exists(path):
            for directory, dirs, names in walk(path):
                if ".git" in dirs or ".git" in names:
                    conflicts.append(f"嵌套 Git 仓库 {directory}")
                    dirs.clear()
    return sorted(conflicts)


def proc_read(read, fallback):
    try:
        return read()
    except OSError as error:
        if error.errno not in {errno.ENOENT, errno.ESRCH, errno.EACCES, errno.EPERM}:
            raise
        return fallback


def process_references(proc, cwd):
    yield cwd
    yield proc_read((proc / "exe").readlink, None)
    for fd in proc_read(lambda: list((proc / "fd").iterdir()), []):
        yield proc_read(fd.readlink, None)
    for line in proc_read((proc / "maps").read_bytes, b"").splitlines():
        fields = line.split(maxsplit=5)
        if len(fields) == 6:
            yield Path(os.fsdecode(fields[5]))


def workload_path(args, cwd, project, px4, targets):
    if not args:
        return None
    names = {Path(arg).name for arg in args if arg}
    if {"launch", "bearing_only_guidance_sim"} <= names or (
        "sitl.launch.py" in names and cwd and cwd.is_relative_to(project)
    ):
        return project / "data"
    command = Path(args[0]).name
    if re.fullmatch(r"python(?:\d+(?:\.\d+)?)?|bash|sh|env", command):
        command = next((Path(arg).name for arg in args[1:] if not arg.startswith("-")), command)
    simulator = command == "px4"
    onboard = command in {"hezi", "onboard_runtime", "onboard_runtime_aarch64"}
    if command not in BUILD_COMMANDS and not simulator and not onboard:
        return None

    roots = (px4, project / "data") if simulator else (project / "rk3588_onboard",)
    if command in BUILD_COMMANDS:
        roots = (px4, project / "rk3588_onboard")
    scopes = [root for root in roots
              if any(path.is_relative_to(root) for path in targets)]
    paths = [cwd] if cwd else []
    for arg in args:
        value = arg.split("=", 1)[-1]
        if arg.startswith(("-B", "-C", "-S")) and len(arg) > 2:
            value = arg[2:]
        if value and (value.startswith("/") or (cwd and not value.startswith("-"))):
            paths.append(Path(os.path.normpath(cwd / value if cwd else value)))
    return next((path for path in paths
                 if covered(path, targets) or any(path.is_relative_to(scope) for scope in scopes)), None)


def active_processes(targets, project, px4):
    occupied = []
    for proc in Path("/proc").iterdir():
        if not proc.name.isdecimal() or int(proc.name) == os.getpid():
            continue
        cwd = proc_read((proc / "cwd").readlink, None)
        args = [os.fsdecode(arg) for arg in proc_read((proc / "cmdline").read_bytes, b"").split(b"\0") if arg]
        reference = None
        for path in process_references(proc, cwd):
            if path is not None and path.is_absolute():
                path = Path(str(path).removesuffix(" (deleted)"))
                if covered(path, targets):
                    reference = path
                    break
        if reference is None:
            reference = workload_path(args, cwd, project, px4, targets)
        if reference is not None:
            name = args[0] if args else proc_read((proc / "comm").read_text, "").strip()
            occupied.append(f"PID {proc.name} {name} 正在使用 {reference}")
    return occupied


def delete(path):
    # Open each ancestor without following symlinks, then delete relative
    # to the verified parent descriptor. rmtree unlinks symlinks inside a tree.
    if not shutil.rmtree.avoids_symlink_attacks:
        raise RuntimeError("此 Python 不支持防符号链接竞争的目录删除")
    fd = os.open("/", DIRECTORY_FLAGS)
    try:
        for part in path.parent.parts[1:]:
            child = os.open(part, DIRECTORY_FLAGS, dir_fd=fd)
            os.close(fd)
            fd = child
        mode = os.stat(path.name, dir_fd=fd, follow_symlinks=False).st_mode
        if stat.S_ISDIR(mode):
            shutil.rmtree(path.name, dir_fd=fd)
        else:
            os.unlink(path.name, dir_fd=fd)
    finally:
        os.close(fd)


def run(project, px4, apply=False):
    project_tracked = tracked_paths(project)
    px4_tracked = tracked_paths(px4)
    data = managed_directory(project, "data")
    if data:
        managed_directory(project, "data/sessions")
    groups = [
        ("项目 data/", sorted(data_candidates(data)) if data else []),
        ("PX4 未跟踪飞行日志", sorted(px4_candidates(px4, px4_tracked))),
    ]
    for name, description in ARTIFACTS.items():
        directory = managed_directory(project, f"rk3588_onboard/artifacts/{name}")
        groups.append((f"RK3588 artifacts/{name}/（{description}）",
                       sorted(directory.iterdir()) if directory else []))

    targets = {path for _, paths in groups for path in paths}
    for label, paths in groups:
        print(f"{label}（{len(paths)} 项）")
        for path in paths:
            print(f"  {str(path)!r}")
    sys.stdout.flush()
    if not targets:
        print("没有待清理项。")
        return 0

    conflicts = preflight(targets, project_tracked | px4_tracked, (project, px4))
    conflicts.extend(active_processes(targets, project, px4))
    if conflicts:
        for conflict in conflicts:
            print(f"已阻止清理，{conflict}", file=sys.stderr)
        return 1
    if not apply:
        print(f"只读预览，共 {len(targets)} 项。")
        return 0

    removed = 0
    for path in sorted(targets):
        try:
            delete(path)
        except (OSError, RuntimeError) as error:
            print(f"删除失败 {path!s}：{error}", file=sys.stderr)
        else:
            removed += 1
    print(f"已删除 {removed} 项，失败 {len(targets) - removed} 项。")
    return int(removed != len(targets))


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--apply", action="store_true", help="实际删除。默认只读预览。")
    args = parser.parse_args()
    try:
        if not args.apply:
            return run(PROJECT, PX4)
        fd = os.open(PROJECT, DIRECTORY_FLAGS)
        try:
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise RuntimeError("另一项项目日志清理正在执行") from error
            return run(PROJECT, PX4, apply=True)
        finally:
            os.close(fd)
    except (OSError, RuntimeError, subprocess.CalledProcessError) as error:
        print(f"清理停止，{error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
