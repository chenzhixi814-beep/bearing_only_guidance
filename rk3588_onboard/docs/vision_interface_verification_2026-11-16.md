# 视觉v1接口软件与部署核对（2026-11-16）

已实现：32字节v1解析、明确目标有效/失视、CLOCK_MONOTONIC采集时间检查、完成时间诊断、重复/乱序/冲突和uint32正常回绕、近似时间显式配置、UDP独占监听、独立vision入口和control视觉输入。使用用户确认的度制、X向右/Y向上，映射alpha=Y、beta=−X并转rad。未知模式切换不混用历史来源。

本机完整CTest19/19通过，165.47秒墙钟。包括新协议符号/时间/连续性测试，真实loopback UDP测试，UDP＋模拟PX4串口测试，以及既有通信和时间回归。联合测试覆盖MAVLink姿态预热、人工接管状态、追踪、明确失视转位置保持、完全停发超时和间隔恢复。修复了视觉输入状态码3与估计器输出TARGET_LOST枚举混用导致失视被当作输入错误的问题。

MAVLink姿态预热复用核心有效预览并要求显式启用控制发送；priming_only记录不调用核心published，不冒充已执行追踪。共享算法本身未修改。

ARM64静态编译通过，SHA256：a2298eb5ca6f27c91de5a4a7a73035b01f3d1c0156e501c96c6108f1acd5cea2。已按用户要求替换板端固定入口 `/root/rk3588_onboard/bin/onboard_runtime_aarch64`，配套配置在 `/root/rk3588_onboard/configs/vision_hezi_v1.json`。远端散列与本地一致，755执行权限，板端--help执行成功。旧版备份在 `/root/rk3588_onboard/backups/runtime-before-vision-v1-20261116/onboard_runtime_aarch64`。

同轮已替换 `/root/hezi` 为归档v002程序，SHA256：bd0b10c54a645b67bc5144557d32554a72779e7d76843c9ffa7cddce24dea7a4。旧版备份在 `/root/rk3588_onboard/backups/hezi-before-v002-20261116/hezi`。板端墙钟为1970年，版本日期不从板端文件时间推断。

没有启动hezi、视觉监听或飞控控制，没有实测新版厂家报文、时间参考点、近似精度、实际帧频或飞行效果；不得将软件回归或--help成功解释为这些项目通过。下一步按[视觉测试说明](vision_interface.md)启动独立vision，用户另行按厂家方式启动hezi。

本轮构建/测试、上传与备份记录集中在 `artifacts/verification/vision-v1-20261116/`；模拟器原始日志在 `artifacts/logs/vision-udp-*`、`vision-control-*`。版本程序与SHA256记录位于vendor/hezi/versions/v002-with-timestamp。所有源码修改未提交或推送。
