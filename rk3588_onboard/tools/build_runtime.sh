#!/bin/sh

# 在开发电脑上运行，例如从仓库根目录执行 sh rk3588_onboard/tools/build_runtime.sh。
# 主机编译和 CTest 通过后，用同一份 CMakeLists.txt 交叉编译 RK3588 版。
# 生成的 ARM64 文件留在本机，部署是单独的步骤。

# -e 在构建或测试命令失败时停止，-u 将未定义的变量视为错误。
set -eu

# $0 是脚本路径。先进入 tools 的上一级，再用 pwd 得到 rk3588_onboard
# 的绝对路径。临时清空 CDPATH，避免 cd 搜索其他路径或输出额外内容。
base=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
# 记录相邻的共享核心目录。实际由 CMakeLists.txt 的 add_subdirectory 引入，
# 下方命令无需传入此变量。
core="$base/../bearing_only_guidance_core"
# runtime/ 和 arm64/ 各有自己的 CMake 缓存和编译产物。
out="$base/artifacts/build"
# MAVLINK_HEADERS 未设置或为空时，使用下面的本机默认路径。
headers=${MAVLINK_HEADERS:-/home/lazzzy/Projects/mavlink/out}

# 主机构建。-S 指向含 CMakeLists.txt 的源码目录，-B 指定构建目录。
# Debug 用于本机调试。省略 --target 会构建默认目标，包含测试所需程序。
cmake -S "$base" -B "$out/runtime" -DCMAKE_BUILD_TYPE=Debug -DMAVLINK_HEADERS="$headers"
cmake --build "$out/runtime" -j 4
# -j 4 允许四个编译任务并行。这里在构建完成后运行 CTest，失败时打印详情。
# 主机版程序位于 artifacts/build/runtime/onboard_runtime，供测试与同机 SITL 使用。
ctest --test-dir "$out/runtime" --output-on-failure

# 准备供 CMake 调用的 C/C++ 编译器包装脚本。
# 包装脚本给 python-zig 加上 aarch64-linux-musl 目标。
# 单引号保留 $@，让包装脚本在编译时原样转发 CMake 传入的全部参数。
mkdir -p "$out/toolchain"
printf '#!/bin/sh\nexec python-zig cc -target aarch64-linux-musl "$@"\n' > "$out/toolchain/cc"
printf '#!/bin/sh\nexec python-zig c++ -target aarch64-linux-musl "$@"\n' > "$out/toolchain/cxx"
chmod +x "$out/toolchain/cc" "$out/toolchain/cxx"

# ARM64 构建。沿用源码目录，把生成文件放到独立的 arm64/ 目录。
# CMake 按 Linux/aarch64 配置，用上面的编译器，采用 Release 优化和静态链接。
# 此处指定 --target onboard_runtime，只构建部署程序及其依赖。
cmake -S "$base" -B "$out/arm64" -DCMAKE_SYSTEM_NAME=Linux -DCMAKE_SYSTEM_PROCESSOR=aarch64 -DCMAKE_C_COMPILER="$out/toolchain/cc" -DCMAKE_CXX_COMPILER="$out/toolchain/cxx" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXE_LINKER_FLAGS=-static -DMAVLINK_HEADERS="$headers"
cmake --build "$out/arm64" --target onboard_runtime -j 4

# 复制为约定的 ARM64 交付文件名，并输出校验值，供部署前核对。
cp "$out/arm64/onboard_runtime" "$out/onboard_runtime_aarch64"
sha256sum "$out/onboard_runtime_aarch64"

# 在 artifacts/build/ 记录构建来源。第一条给 Python 脚本传入
# 实际采用的 MAVLink 头文件路径，输出运行时源码、依赖、产物及工具链记录。
MAVLINK_HEADERS="$headers" python3 "$base/tools/runtime_provenance.py"
# 第二条进一步记录 MAVLink 头文件哈希、CRC_EXTRA 和构建环境。
python3 "$base/tools/mavlink_provenance.py" "$headers" "$out"
