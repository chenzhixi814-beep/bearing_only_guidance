# RK3588 测角设备：本地程序分析与跟踪控制接入信息

日期：2026-11-10。所有分析读取本机 `rk3588-backup-2026-11-10/` 中的解压备份，没有再次连接设备，没有执行备份内程序，没有修改原始归档。本记录接续 [宿主环境调查](rk3588_host_inventory.md)，核心输入输出契约见 [USAGE.md](../../bearing_only_guidance_core/USAGE.md)。

## 1. 当前结论

现有部署包含相机采集、检测/跟踪、视频服务、串口/UDP 通信及录像功能。`hezi` 不是独立的纯视觉算法库，其功能还依赖 `libIntClass.so`、`libdetecttracker_rknn.so` 等动态库。

当前找到了视觉误差相关的历史 UDP 记录和程序符号，但还没有确认可直接用于核心 `Observation` 的完整接口：误差值的单位、坐标定义、采样时间和有效状态契约仍缺失。不能直接将日志中的 `errx/erry` 当作 alpha/beta，也不能把接收时间当作曝光时间。飞控协议及 PX4 输入输出字段尚未确认。

未找到可编辑的应用源码工程。调试信息中的源码路径只是编译时记录，不说明设备上存在对应文件；保留符号也不等于恢复了源码。

## 2. 证据路径与复现方式

以下路径均相对于本机备份目录：

| 证据 | 本地路径 |
| --- | --- |
| 主程序 | `persistent/root/hezi` |
| 配套视觉库 | `persistent/root/lib/libIntClass.so`、`libdetecttracker_rknn.so` |
| 应用配置 | `persistent/root/config.json` |
| 启动入口 | `persistent/etc/init.d/rcS` |
| 拉起脚本 | `persistent/root/check_hezi.sh` |
| 运行日志 | `persistent/root/hezi.log` |
| UDP 测试入口 | `persistent/root/test_udp.sh` |
| UDP 接收器 | `persistent/root/bin/udp_receiver_aarch64`、`udp_receiver_armv7` |
| 历史报文 | `persistent/root/logs/run_1232_DKnpAi/`、`run_2153_nNLMnk/` 中的 `raw_udp.txt`、`parsed_udp.csv` |
| 本次提取产物 | `analysis/hezi.symbols.txt`、`hezi.dwarf.txt`、`hezi.lines.txt`、`udp-summary.json` |

提取命令（只使用开发电脑工具，不执行目标程序）：

```bash
file persistent/root/hezi
readelf -h persistent/root/hezi
readelf -d persistent/root/hezi
nm -C persistent/root/hezi > analysis/hezi.symbols.txt
readelf --debug-dump=info persistent/root/hezi > analysis/hezi.dwarf.txt
readelf --debug-dump=decodedline persistent/root/hezi > analysis/hezi.lines.txt
nm -DC persistent/root/lib/libIntClass.so
nm -DC persistent/root/lib/libdetecttracker_rknn.so
```

原始备份及分析产物仅保存在本机，被 Git 本地排除。文档不复制设备凭据，后续分享前仍需审查厂商路径及设备信息。

## 3. 启动、模块与部署关系

```mermaid
flowchart TD
    Boot[etc/init.d/rcS] --> Media[mediamtx：视频服务]
    Boot --> Disk[disk_clean_cyclic.sh：存储维护]
    Boot --> Watch[check_hezi.sh：定期检查进程]
    Watch --> App[hezi]
    App --> Cam[相机采集与视频处理]
    App --> Int[libIntClass.so：图像回调接口符号]
    App --> Det[libdetecttracker_rknn.so：检测和跟踪符号]
    App --> Com[串口及 UDP 处理符号]
    App --> Record[录像和日志]
```

箭头表示启动关系或符号/依赖支持的模块关系，不是完整调用图。没有通过反汇编确定每个函数的调用条件。

`rcS` 先设置 `GST_VIDEO_CONVERT_USE_RGA=1`，将 `/root/lib` 加入 `LD_LIBRARY_PATH`，进入 `/root`，随后启动视频服务、磁盘清理及监控脚本。直接启动 hezi 的一行已注释，实际由监控脚本拉起。

因此，后续任何应用替换都需同时考虑启动监控、库加载路径及相机/串口所有权；当前没有执行替换。

## 4. 二进制及构建线索

| 项目 | 已确认信息 | 限制 |
| --- | --- | --- |
| ELF | 64 位、小端、AArch64、PIE、动态链接 | ARM64 架构匹配不等于运行库兼容 |
| 调试信息 | `with debug_info, not stripped` | 能看到函数/类型/文件行号映射，不包含完整源码文本 |
| 编译器记录 | `GNU C++20 12.4.0` | 是主编译单元的 producer 记录，不代表全部依赖相同 |
| 编译选项记录 | `-mcpu=cortex-a76.cortex-a55 -mabi=lp64 -g -std=gnu++20 -fstack-protector-strong -fPIE` | 当前核心要求 C++17；无需仅因宿主使用 C++20 而迁移核心标准 |
| 主源码路径 | `/mnt/hgfs/share/hh/dyt/dyt_20260825/example/main_20260828.cpp` | 编译机路径，备份未见该源码文件 |
| 构建目录 | `/mnt/hgfs/share/hh/dyt/dyt_20260825/build` | 可用于向厂商索取对应工程版本 |
| 其他源码路径 | 同工程的 `com/com.cpp`、`ringbuffer.cpp`、`uart_handle.cpp`、`udp_hanndle.cpp`、`sensor/sensor_driver.cpp` | 只确认编译时路径 |
| 动态 RPATH | 包含上述 build/lib 及 `/home/a11/Desktop/opencv/install/lib` | 设备启动另设置 `/root/lib`，需要核对部署时真实库解析 |

主程序 NEEDED 包含 `libIntClass.so`、`libdetecttracker_rknn.so`、多个 OpenCV 模块、libstdc++、libgcc、libc 等。主程序日志包含 `demo Compiled on: Oct 22 2026 at 09:38:51` 及另一个 `Compiled on: Aug 28 2026 at 15:05:39`；这些是日志字符串，不作为所有模块的统一版本号。

## 5. 视觉输入及配置线索

### 配置中实际存在的字段

| 字段 | 备份中的值 | 当前能确定的含义 |
| --- | --- | --- |
| `ir_model`、`vl_model` | 均为 `./model/vis_pv_n_20260819.rknn` | 模型文件路径 |
| `label_list` | `./model/labels_list.txt` | 标签路径；标签有 person、car、end |
| `ccd_x`、`ccd_y` | 各 30 个 0 | 数组存在；不能据名称确定单位、标定方式或索引含义 |
| `ir_x/ir_y`、`vl_x/vl_y` | 0 | 含义和作用阶段未确认 |
| `vl1_x/vl1_y` | -45 / 50 | 含义和作用阶段未确认 |

不要将这些字段替代核心的相机安装角、内参或畸变标定。

### 程序及日志证据

- 主程序符号有 `get_frame_0/1/2`、`readCameraConfig`、`writeCameraConfig`、`VideoRecorder`。
- `libIntClass.so` 导出 `registerImg0Callback`、`registerImg1Callback`，参数形式是 `std::function<void(int,char*,int,int,int)>`。参数名称、缓冲区生命周期、线程、格式和时间戳含义未确认，不能凭签名直接调用。
- `libdetecttracker_rknn.so` 有 `Detecthandleframe`、`Trackhandleframe`、`result_handle`、检测结果及跟踪相关符号，支持“配套库承担检测/跟踪”的判断；未确认对外稳定 ABI。
- 日志确认 `/dev/video11` 成功打开，并记录 `/dev/video20` 打开失败。二进制字符串中存在 video11 的 NV12 1920×1080 管道，以及 video20 的 YUY2 640×512 管道；字符串存在不证明两个管道均实际有效。
- 日志显示模型初始化信息，包括 640×640 检测输入及 MobileSAM 初始化。模型输入尺寸不等于相机采样分辨率或输出频率。
- `rtsp.sh` 显式配置 50 fps，但它只是一个脚本；不能用它证明 hezi 的采样率或控制延迟。

## 6. 通信、误差输出及历史数据

### 通信代码线索

主程序保留 `com_init`、`uart_rec`、`uart_handle`、`setSerialPortAttr`、`udp_init`、`udp_rec`、`udp_handle`、`udp_upload` 等符号，还有名称带 `feikong` 的函数。它们说明存在相关代码，不能据函数名判断使用 MAVLink、PX4 DDS 或某个具体飞控协议。

前次设备运行查询确认 hezi 打开了 `/dev/ttyS9`。当前备份日志同时显示 `Error opening /dev/ttyACM0`、`Error from tcgetattr`。这表明至少有一条串口初始化尝试失败，不代表所有串口均失败，也不能确定 ttyS9 的对端。USB 物理连接及飞控型号仍需用户确认。

### UDP 记录范围

`test_udp.sh` 按架构选择接收器；默认端口参数为 12345，日志目录默认 `$base/logs`。脚本默认值不证明历史运行时没有通过参数覆盖。

历史 CSV 的所有完整样本均记录来源 `127.0.0.1:5002`，长度 32 字节，解析器报告 `valid=1,error=OK`。这说明是本机回环接收记录；没有独立证明发送进程一定是 hezi，也不是来自飞控的证据。

| 日志分段 | 完整数值行 | 不完整行 | 接收时长 | dt 中位数 | dt 最小/最大 |
| --- | ---: | ---: | ---: | ---: | ---: |
| `run_1232_DKnpAi` | 7,822 | 0 | 156.591038 s | 19.967 ms | 4.222 / 224.081 ms |
| `run_2153_nNLMnk` | 81,673 | 1 | 1633.439687 s | 20.000 ms | 16.101 / 23.110 ms |

统计排除每段首行 dt，并排除字段不完整的行。第二段尾部存在一条不完整 CSV 行，可能与运行中备份有关，也可能原先如此，无法确定。两段中位接收节奏约 50 Hz，不等于独立有效图像/测角采样率；还可能包含重复状态。数据中的 UTC 为 1970 年，不能用于绝对时间同步。统计只覆盖历史日志，不是当前设备运行验收。

### 字段语义的证据边界

| CSV 字段 | 可确认的事实 | 不能据此认定 |
| --- | --- | --- |
| `packet_id`、`timestamp_utc`、`monotonic_us`、`dt_ms` | 接收日志记录了编号和接收侧时间信息 | 报文本身包含曝光时间或生产端帧号 |
| `x_raw/y_raw`、`errx/erry` | 两段完整行均满足 errx=x_raw/100、erry=y_raw/100 | 物理单位是 deg/rad/像素，或坐标方向与核心一致 |
| `valid/header_ok/checksum_ok` | 接收器的报文解析/校验结果 | 目标可见、测角新鲜或导数可用 |
| `track_not_standby` | 第一段有 0/1，第二段完整行均为 1 | 可直接当作 Observation.valid 或可靠锁定状态 |
| `mode_hex` | 两段完整行均为 00 | 其他模式的字段解释或相机类型 |
| `recording/pip/video_flag_*` | 记录器提供了这些字段 | 完整厂商状态机定义 |

以上缩放关系来自已有解析 CSV 的一致性检查，不是独立恢复协议或验证物理单位。调试信息在误差相关函数中也出现 `errx/erry` 局部变量，但不足以补齐单位和观测时刻。当前没有形成可用于控制的协议实现。

## 7. 接入核心前的数据契约缺口

本表描述接口需求，不修改现有算法或默认值。

| 核心输入/输出 | 类别、单位及参考系 | 已有证据 | 必须补齐的内容 |
| --- | --- | --- | --- |
| `Observation.alpha/beta` | 观测；rad，本库 C 系，相机光心方向 | 历史误差数值及视觉功能 | 单位、正方向、轴顺序、畸变/内参处理，与 C 系的转换关系 |
| `Observation.stamp` | 观测；统一时间域整数 ns，曝光/采样时刻 | 有接收端单调时间 | 曝光时间来源、生产端帧号、延迟、设备时钟映射；禁止直接替换为接收时间 |
| `valid/status/reason` | 观测状态 | 有报文校验及跟踪位 | 目标丢失、重新捕获、无效几何、重复帧的准确语义 |
| `run_id/epoch` | 观测连续性 | 未确认 | 程序重启、目标切换、时钟断段时的标识策略 |
| 相机安装/标定 | 观测几何；FRD 安装角 rad，像素内参 | 用户确认固定安装 | 安装方向、实际角度、内参、畸变、裁剪/缩放及配置唯一来源 |
| 实际姿态 | 观测；FRD→NED Hamilton wxyz | 通信代码存在 | PX4 字段来源、采样时间、quat_reset_counter、实收频率 |
| 局部状态 | 观测；NED m、m/s、rad，PX4 局部原点 | 未找到字段契约 | 位置/速度/航向、有效标志、固定顺序重置计数、采样时间 |
| 实际模式/用户意图 | 执行状态；报告时刻 | 有通信相关符号 | armed、实际 Offboard、用户请求分别来自哪里，不能互相代替 |
| 姿态/推力和位置保持 | 控制；四元数、归一化推力、NED m/rad | 未确认发送协议 | 输出接口、心跳语义、时间戳和成功交给传输层的定义 |
| 调度及所有权 | 宿主运行机制 | 已有采集/通信线程迹象 | 核心串行调用、线程/缓冲生命周期、队列延迟、串口唯一所有者 |

## 8. 应向厂商索取的具体资料

1. 对应 `dyt_20260825` 工程及当前 hezi 版本的源码、构建说明、工具链和 sysroot。可提供已提取的主文件路径和编译器记录帮助定位版本。
2. `libIntClass.so`、`libdetecttracker_rknn.so` 的头文件、ABI/版本说明、图像和结果回调示例、缓冲区所有权与线程约束。
3. UDP 输出文档：完整字段含义、误差物理单位、坐标正方向、模式/失视定义、采样时刻、输出是否重复旧结果。
4. `/dev/ttyACM0` 与 `/dev/ttyS9` 的用途、对端、串口配置及协议；飞控型号、固件版本和实际接线。
5. 相机型号、内参/畸变、安装关系，以及 `config.json` 各偏置数组的定义和生效流程。
6. 曝光/PX4/宿主时钟同步方法及测得延迟；不要仅提供名义 50 Hz。

优先利用厂商已有稳定接口，暂不替换 hezi、不占用它的串口或相机、不把未知单位误差直接送入控制。拿到上述契约后，先在离线数据上核对几何及时间，再开展未解锁输入输出联调。当前验证层级仅为本地文件、符号和历史日志分析，未验证实时消息接入或飞行闭环。

## 资料整理（2026-11-13）

runtime解包副本已核验并清理；persistent核对发现4项差异，整树保留；上述 persistent/runtime 路径为归档内部路径；分析产物未随仓库保留，见[证据索引](../../rk3588_onboard/docs/reference.md#evidence-identity)。重新分析前按[备份说明](../../rk3588_onboard/docs/operations.md#backup-recovery)恢复到独立目录。开发入口见[板载项目](../../rk3588_onboard/README.md)。
