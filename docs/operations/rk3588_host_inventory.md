# RK3588 导引头宿主环境调查记录

记录日期：2026-11-10（开发电脑时区 Asia/Tokyo）。本记录整理用户提供的终端输出和本次 SSH 只读查询结果，是设备当时状态的快照，不代表已完成真机制导部署。

## 1. 调查范围与结论

用户确认导引头采用 RK3588，摄像头固定安装。系统为 ARM64 Buildroot，已有程序 `/root/hezi` 正在运行；该程序打开相机采集节点、板载 UART，并加载 OpenCV 和 RKNN 运行库。目前未取得它的源码、视觉输出契约或飞控通信协议，尚不能决定将核心嵌入该程序还是通过进程间接口接入。

本次仅读取系统、进程、目录、运行库及设备信息。没有停止或重启程序，没有打开串口读取数据，没有采集相机，没有安装软件、部署二进制或修改设备配置。SSH 公钥配置由用户在自己的终端完成；本文不记录密码或密钥内容。

证据来源分为：用户终端输出、SSH 直接查询、基于证据的解释。未确认项单独列出，不将设备节点或库名当作协议和算法的证明。

## 2. 访问方式

| 项目 | 查询结果 |
| --- | --- |
| SSH 用户 | `root` |
| SSH 地址 | `fe80::a5b:b195:1f26:b7d4` |
| 开发电脑接口作用域 | `enxf8e43b1ba0e9` |
| 端口 | 默认 22 |
| 已验证认证方式 | 显式指定开发电脑已有私钥的公钥认证 |
| 已用密钥路径 | `/home/lazzzy/.ssh/id_ed25519_jetson_codex`，仅路径，不包含密钥内容 |

已成功执行的连接形式：

```bash
ssh -i /home/lazzzy/.ssh/id_ed25519_jetson_codex \
  -o IdentitiesOnly=yes -o BatchMode=yes -o ConnectTimeout=8 \
  'root@fe80::a5b:b195:1f26:b7d4%enxf8e43b1ba0e9'
```

该地址为带作用域的 IPv6 链路本地地址，接口名属于开发电脑；换电脑或接口后需重新确认。首次未显式指定该密钥时认证失败；指定后连接成功。查询时开发电脑未连接 SSH authentication agent。

SSH 客户端提示本次连接没有使用后量子密钥交换算法；未修改服务端 SSH 配置。

## 3. 系统与资源

| 项目 | 实际输出或状态 |
| --- | --- |
| 主机名 | `rk3588-buildroot` |
| 架构 | `aarch64` |
| 内核 | `Linux 5.10.226 #152 SMP Tue Aug 25 17:04:38 CST 2026` |
| 系统名称 | `Buildroot 2021.11` |
| 系统 VERSION | `linux-5.10-gen-rkr9.1-dirty` |
| 系统 ID / VERSION_ID | `buildroot` / `2021.11` |
| RK_BUILD_INFO | `a11@a11-virtual-machine Thu Jul 17 14:11:11 CST 2025 - rockchip_rk3588` |
| 内存 | 总计 7.7 GiB，已用 414 MiB，可用 7.1 GiB（用户查询时） |
| Swap | 0 B |
| 根文件系统 | `/dev/root` 挂载 `/`，14 G，总已用 1.3 G，可用 12 G |
| BusyBox | `v1.36.1 (2025-07-17 12:13:36 CST)` |

开发工具查询：`command -v g++ clang++ cmake ninja python3` 无输出，只能确定它们不在当时 PATH 中，不能据此断言整个文件系统没有工具链。`getconf` 不存在。后续查询发现 `lsusb` 位于 `/usr/bin/lsusb`，`netstat` 位于 `/usr/bin/netstat`；`file/readelf/ldd/ss` 在该次 PATH 查询中没有返回路径。

`ip -br link` 不受当前 BusyBox 支持；`ip link show` 可以使用。

目录及设备时间大量显示为 Jan 1 或 1970，不能将这些时间当作可信的调查日期、程序版本日期或传感器采样时间；尚未核对系统时钟及同步服务状态。

## 4. 运行程序及资源占用证据

用户提供的进程列表包含：

| PID（当时） | 程序 | 观察 |
| --- | --- | --- |
| 824 | `./hezi` | CPU 排序列表首个用户程序，未记录具体 CPU 百分比 |
| 545 | `/usr/bin/rkaiq_3A_server` | 程序正在运行，具体配置未查 |
| 810 | `./mediamtx` | 程序正在运行，具体流配置未查 |

SSH 确认 PID 824 的可执行文件为 `/root/hezi`，工作目录为 `/root`。标准输入指向 `/dev/null`，标准输出及错误输出指向 `/root/hezi.log`。

### hezi 打开的主要资源

| 资源 | 证据及边界 |
| --- | --- |
| `/dev/video11` | 文件描述符 34、46 指向该节点；sysfs 名称为 `rkisp_mainpath` |
| `/dev/ttyS9` | 文件描述符 17；sysfs device 指向 `../../../febc0000.serial`，是板载 UART 节点；对端、波特率和协议未查 |
| `/dev/i2c-1` | 文件描述符 32；用途未查 |
| `/dev/mpp_service` | 文件描述符 14 |
| `/dev/dri/card1` | 文件描述符 27 |
| `/dev/mali0` | 文件描述符 74 |
| DMA heap / dmabuf | 打开多个 heap 和大量 dmabuf；未测内存占用和缓冲延迟 |
| socket | 打开多个 socket；尚未确认端口、对端及应用协议 |
| OpenCL cache lock | `/.cache/opencv/4.x-dev/opencl_cache/.lock` |

打开资源说明程序在使用对应接口，不证明它输出了制导核心所需的测角、曝光时间或飞控状态。

### hezi 自动拉起脚本

已读取 `/root/check_hezi.sh`，主要行为为：每 3 秒检查 `pgrep -x hezi`；不存在时使用 `setsid ./hezi > ./hezi.log 2>&1 &` 启动。脚本屏蔽 SIGTERM/SIGHUP，启动子进程前临时恢复信号处理。

这是脚本内容证据；尚未确认当前由哪个启动入口执行、监控脚本本身是否运行及其工作目录。后续如需维护程序，应先查清自动拉起链路，不能仅终止 hezi 后假定它会保持停止。

## 5. 文件与运行库

### /root 中观察到的主要文件

| 路径 | 状态或大小（查询时） |
| --- | --- |
| `/root/hezi` | 可执行文件，5,236,832 字节 |
| `/root/hezi.log` | 40,570 字节；内容尚未读取 |
| `/root/config.json` | 1,072 字节；内容尚未读取 |
| `/root/camera_example` | 可执行文件，780,408 字节；未执行 |
| `/root/demo2` | 可执行文件，844,032 字节；未执行 |
| `/root/isp` | 可执行文件，4,138,896 字节；未执行 |
| `/root/gdb` | 可执行文件；未执行或附加进程 |
| `/root/mediamtx` | 可执行文件，42,267,108 字节 |
| `/root/mediamtx.yml` | 28,810 字节；内容尚未读取 |
| `/root/mediamtx.log` | 685 字节；内容尚未读取 |
| `/root/mediamtx_v1.12.0_linux_arm64v8.tar.gz` | 归档文件；文件名不作为当前运行版本的证明 |
| `/root/opencvlib.tar` | 归档文件，45,414,400 字节 |
| `/root/lib/`、`/root/model/`、`/root/bin/` | 目录存在；未完整盘点 |
| `/root/record/`、`/root/logs/` | 目录存在；未读取记录内容 |
| `/root/logs/run_1232_DKnpAi/`、`/root/logs/run_2153_nNLMnk/` | 查询时存在 |
| `/root/rtsp.sh`、`/root/test_udp.sh` | 脚本存在；未读取或执行 |
| `/root/scaling_frequency.sh`、`/root/disk_clean_cyclic.sh` | 脚本存在；未读取或执行 |
| `/root/disk.log`、`/root/gst_error.log`、`/root/start.log` | 日志存在；未读取 |
| `/root/video_00000.mkv` | 视频文件存在；未读取 |

发现这些文件不能证明存在源码或公开的进程间接口。未读取 shell 历史、SSH 密钥或完整进程环境变量。

### C/C++ 和视觉运行库

文件系统确认存在：

- `/lib/ld-linux-aarch64.so.1`
- `/lib/libc.so.6`
- `/usr/lib/libgcc_s.so.1`
- `/usr/lib/libstdc++.so.6 -> libstdc++.so.6.0.30`

`/proc/824/maps` 确认 hezi 映射了：

- `/usr/lib/libc.so.6`
- `/usr/lib/libstdc++.so.6.0.30`
- `/usr/lib/librknnrt.so`
- `/root/lib/libopencv_core.so.4.12.0`
- `/root/lib/libopencv_imgproc.so.4.12.0`
- `/root/lib/libopencv_photo.so.4.12.0`

这里只查询了匹配行的前 18 行，不是全部依赖清单。存在运行库不代表已有编译环境，也不证明任意 ARM64 二进制都兼容。交叉编译工具链、sysroot、C++17 支持及 ABI 仍需核对；尚未在设备上编译或运行核心测试。

## 6. 相机、串口、USB 与网络

用户确认摄像头固定安装；型号、分辨率、帧率、曝光时间戳和标定尚不清楚。

设备节点查询发现：

- `/dev/media0`、`/dev/media1`。
- `/dev/video0` 至 `/dev/video19`；这些不代表 20 个物理相机。
- `/dev/video-camera0 -> video11`。
- `/dev/video-dec0`、`/dev/video-enc0` 在输出中为普通文件，不是字符设备。
- `/dev/ttyFIQ0`、`/dev/ttyS4`、`/dev/ttyS5`、`/dev/ttyS9`。
- 当次通配符查询没有出现 `/dev/ttyUSB*`、`/dev/ttyACM*`。

`lsusb` 当次仅返回四个根集线器条目：

```text
Bus 003 Device 001: ID 1d6b:0001
Bus 001 Device 001: ID 1d6b:0002
Bus 004 Device 001: ID 1d6b:0001
Bus 002 Device 001: ID 1d6b:0002
```

该输出未显示枚举为主机侧 USB 外设的飞控；不据此排除 USB gadget 或其他链路。用户提到连接方式为 USB，但连接的是开发电脑还是飞控尚待确认。

`ip link show` 当次显示：

| 接口 | 状态 | 地址 |
| --- | --- | --- |
| `lo` | UP、LOWER_UP | loopback |
| `eth0` | UP、LOWER_UP，MTU 1500 | MAC `42:c4:7e:d6:79:50` |

开发电脑上的 `enxf8e43b1ba0e9` 与设备上的 `eth0` 不是同一个接口名；尚未核对物理链路拓扑。

执行 `netstat -tulnp 2>/dev/null` 未获得输出，且错误被重定向，不能据此断言没有监听端口。hezi 的文件描述符已证明存在 socket，后续需使用兼容的 netstat 参数或 `/proc/net` 核对。

## 7. 对当前核心接入的意义

当前核心及 ROS 宿主的契约见 [USAGE.md](../../bearing_only_guidance_core/USAGE.md)，无 ROS 宿主结构见其第 9 节。当前调查没有改变参数或控制行为。

| 项目 | 已知条件 | 接入前仍需确认 |
| --- | --- | --- |
| 编译部署 | ARM64，存在 C/C++ 运行库 | 厂商工具链/sysroot、库版本、ABI、核心编译及运行验证 |
| 视觉输入 | hezi 使用相机及视觉相关库 | 输出是像素还是测角；C 系轴向、rad/deg、有效性、run_id/epoch、曝光时间 |
| 安装几何 | 固定相机 | 内参、畸变、FRD 安装角与方向、光心参考点 |
| 飞控接收 | hezi 打开板载 UART | 是否连接飞控、协议、PX4 型号版本、采样时间、重置计数、状态及意图字段 |
| 飞控发送 | 未确认 | 心跳、姿态/推力、位置保持的协议映射及发送确认 |
| 时间 | 系统文件时间不可信 | 相机/PX4/宿主单调时钟映射、偏移漂移及同步失效处理 |
| 调度 | hezi 已运行 | 实际采样/接收/计算/发送频率和延迟，线程及接口所有权 |

当前还不能选择“修改 hezi”或“新增独立宿主”作为最终设计。优先获取现有程序接口，避免新增程序与 hezi 同时占用相机或串口，也避免复制已有视觉和通信逻辑。

## 8. 待补充资料及下一步只读查询

需要用户或厂商提供：

1. hezi 的源码、SDK、构建说明、协议文档及开发电脑上的位置。
2. USB 实际连接两端、飞控是否上电、飞控型号与 PX4 固件版本。
3. 相机型号、固定安装关系和标定资料。
4. 现有视觉输出样例及时间戳定义，飞控通信报文样例。
5. 预期控制分工：谁负责解锁、起飞、Offboard 切换及人工接管。

后续可继续只读检查配置结构、hezi 日志中的接口及初始化信息、启动入口、socket 端点、运行库版本及构建资料位置。读取配置和日志时应避免在报告中复制凭据；任何需要打开相机、串口、连接应用控制端口或启动测试程序的动作，应单独明确范围。

本记录应保留用于后续适配与环境复现。它没有包含飞行日志、原始图像、源码备份或完整远端文件副本，也没有构建、未解锁消息联调或飞行闭环验收结果。

## 9. 后续文件级备份（2026-11-10）

用户随后授权将设备文件备份到开发电脑当前项目目录。已完成本地备份，说明见 [备份 README](../../rk3588-backup-2026-11-10/README.md)（仅本机存在，已通过 `.git/info/exclude` 排除，不随仓库分发）。

备份覆盖根文件系统、已挂载的 `/oem` 和 `/userdata`；`/tmp`、`/run`、`/var/log` 单独归档。排除 `/proc`、`/sys`、`/dev` 等虚拟接口，socket 由 tar 跳过并记录。主归档约 615 MiB、8,445 个成员；临时归档约 29 KiB、416 个成员。两个传输退出码、压缩完整性检查和 tar 全量列目录均成功，SHA-256 清单已生成并核验。

压缩在开发电脑执行，未向设备写入临时归档或工具、未停止程序。为恢复连接，仅在开发电脑激活了既有的 `rk3588-direct-check` 网络配置。备份是运行系统的文件级读取，不是整盘镜像或原子快照，也不保证保留 ACL、扩展属性等全部元数据。SSH 日志及读取引起的访问时间变化仍可能发生。

归档包含敏感配置和密钥的可能性较高，目录权限为 0700、文件权限为 0600，应保留在本机，勿提交或公开。后续优先从本地归档分析；原始归档、校验清单和日志均保留，不自动清理。
