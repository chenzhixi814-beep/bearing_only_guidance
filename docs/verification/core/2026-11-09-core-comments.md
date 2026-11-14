# 2026-11-09 核心库注释与使用文档核对

本轮范围：`bearing_only_guidance_core` 的三个公共头文件、四个正式 C++ 源码/内部头文件、CMake/包说明的注释，以及新增 `USAGE.md` 和 README 入口。测试源码、夹具、算法、参数与 ROS 适配层均未修改。工作区原有未提交改动保留，没有提交或推送。

## 验证结果

| 核对 | 结果 |
| --- | --- |
| 任务前 C++ 快照对比 | 7 个文件去掉行注释并忽略行尾空格后完全一致 |
| 独立 CMake 配置与构建 | 成功，GNU C++ 15.2.0；构建目录 `/tmp/bog-comment-review/build` |
| CTest | python_reference、state_machine、runtime_contract 全部通过（3/3） |
| 安装 | 成功安装到 `/tmp/bog-comment-review/install`，三个头文件与源码逐字节一致 |
| 文档 C++ 示例 | 使用安装头文件按 C++17 编译为对象文件成功 |
| 外部 CMake 消费者 | `find_package(... 1 REQUIRED)` 与导出目标链接、构建、运行成功 |
| README/USAGE 相对链接 | 全部目标存在 |

复现命令：

```bash
cmake -S bearing_only_guidance_core -B /tmp/bog-comment-review/build \
  -DCMAKE_INSTALL_PREFIX=/tmp/bog-comment-review/install
cmake --build /tmp/bog-comment-review/build -j2
ctest --test-dir /tmp/bog-comment-review/build --output-on-failure
cmake --install /tmp/bog-comment-review/build
```

CTest 的详细原始记录位于 `/tmp/bog-comment-review/build/Testing/Temporary/LastTest.log`；示例与外部消费者验证文件也集中于该临时目录。临时快照和构建产物仅供本次复现，源码注释、USAGE、README 和本记录应保留；未清理用户已有产物。

本次验证到数学/离线状态机、安装后的 C++ 接口与文档链接层面。没有启动 SITL、修改 ROS 工作区安装配置、生成新的运行会话或进行 PX4 消息/未解锁/飞行闭环验证。该轮改动不改变运行配置，实际部署仍需按 USAGE 的分层流程验证时钟、消息版本、推力标定和闭环表现。
