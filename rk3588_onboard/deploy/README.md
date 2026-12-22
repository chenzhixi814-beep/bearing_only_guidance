# RK3588 开机启动文件

适用于使用 BusyBox init、由 `/etc/init.d/rcS` 执行 `S??*` 脚本的同型视觉设备。`S95onboard-control` 管理板载 `control` 进程，厂家继续管理 `hezi`。开机脚本在后台启动 `control`，因此厂家后续仍可正常拉起 `hezi`。

## 部署文件

|文件|设备上的位置|
|---|---|
|`S95onboard-control`|`/etc/init.d/S95onboard-control`|
|`onboard_runtime_aarch64`|`/root/rk3588_onboard/bin/onboard_runtime_aarch64`|
|该设备验证过的两份 JSON|`/root/rk3588_onboard/configs/flight-control.json` 和 `/root/rk3588_onboard/configs/flight-vision.json`|

ARM64 产物由仓库的 `tools/build_runtime.sh` 生成。部署包含 `SHA256SUMS`，解包后用 `sha256sum -c SHA256SUMS` 核对。实机配置随设备准备，两份文件缺任意一份时服务跳过启动。仓库 `config/` 下的同名文件用于台架，台架复制路径见[测试指令](../TEST_COMMANDS.md)。

在目标设备维护窗口内，先用 `status` 检查旧服务是否运行，停止现有板载 `control`，备份旧二进制和已有的 `S95onboard-control`。将新文件按表安装，脚本与二进制权限均为 `0755`。文件安装后，下次上电将启动服务。`hezi` 及厂家启动文件沿用现有安装。

## 冷启动验收

1. 拆桨，保持 PX4 未解锁。重新上电，确认厂家 `hezi` 正常运行。
2. 执行 `/etc/init.d/S95onboard-control status` 检查 `control` 只有一个实例。用 `tail -n 80 /root/rk3588_onboard/logs/onboard-control.log` 核对视觉收包、飞控心跳、TIMESYNC 和 ODOMETRY。服务向 `/dev/ttyS9` 请求 `100 Hz` ODOMETRY，波特率为 `921600` bit/s。
3. 核对日志中的 `CONTROL mavlink_ready`。未解锁且局部位置有效时，核对输出为位置预热。解锁和切入 Offboard 由操作者控制。
4. 执行 `/etc/init.d/S95onboard-control stop`，查看最终 `CONTROL_RESULT`。正常停止可能显示 `INCOMPLETE reason=interrupted`，间隔恢复应为 `CONFIRMED`，未修改间隔时可为 `NOT_NEEDED`。`status` 应报告已停止。关机阶段同样由 `rcK` 调用 `stop`。

程序以 `continuous` 运行，无 3600 秒会话上限。启动时在板端 `/root/rk3588_onboard/logs/onboard-control.log` 末尾追加分隔行，再写入本次终端摘要。分隔行记录设备 UTC 时间和 Linux boot ID，设备时钟未校准时仍可按 boot ID 区分各次上电。服务不会自动清理该文件。台架逐帧审计仍使用独立的定时会话目录。

## 回退

先停止服务，保留本次日志，再移走 `S95onboard-control` 并恢复原二进制。原设备曾有同名脚本时一并恢复。
