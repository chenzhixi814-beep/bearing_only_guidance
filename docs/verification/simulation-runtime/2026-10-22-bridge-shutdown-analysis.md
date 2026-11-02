> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# ros_gz_bridge 退出段错误排查

## 已确认的事实

读取本机 Apport 文件 `/var/crash/_opt_ros_lyrical_lib_ros_gz_bridge_parameter_bridge.1000.crash`，使用 apport-unpack 解包并以 GDB 分析 CoreDump。该 core 的 PID=495607、命令行及会话目录，与 64 MiB DDS 正式验证会话完全一致。完整解包和堆栈仅保留在 `/tmp/camera-bridge-crash-analysis`、`/tmp/camera-bridge-backtrace.txt`，不把 core/环境/进程内存提交到仓库。

版本：ros_gz_bridge 3.0.10、Fast DDS 3.6.2、rmw_fastrtps 9.4.10、rclcpp 32.0.3，ROS 2 Lyrical / Gazebo Jetty，amd64。

崩溃线程是 Fast DDS 接收/读取线程，主要堆栈：

```text
libfastdds.so.3.6
DataReaderImpl::read_or_take
DataReaderImpl::take
rmw_fastrtps_shared_cpp::_take
libstdc++ thread entry
```

同时主线程已经从 main 返回、进入程序结束时的动态库清理：

```text
munmap
_dl_unmap_segments
_dl_close_worker
__dlclose
tracetools_fini
_dl_fini
__run_exit_handlers
exit
```

GDB 中正在被卸载的 link_map 对应 `librosidl_dynamic_typesupport_fastrtps.so`。因此，直接故障机制是退出时仍存在的 DDS 工作线程与类型支持/动态库卸载重叠，属于生命周期/退出清理问题；不是图像采样期间发现的数据错误。堆栈不足以单独证明每个内部对象的释放顺序。

## 节点引用环证据

克隆精确 release tag `3.0.10`，commit `c9972a9c2878ff3520a7a187a54032bd8cf57671`，只在 `/tmp/ros-gz-shutdown-source` 读取，未改系统安装。

该版本 RosGzBridge::handles_ 强持有 BridgeHandle，而 BridgeHandle::ros_node_ 是 `rclcpp::Node::SharedPtr`；add_bridge 使用 `shared_from_this()` 传入所属节点，形成：

```text
RosGzBridge -> handles_ -> BridgeHandle -> ros_node_ -> RosGzBridge
```

用链接本机已安装 libros_gz_bridge 的 C++ 小型诊断程序验证：

- spin 返回后 use_count=2（一个桥接句柄）。
- 直接 node.reset() 后 weak_ptr.expired()=false，节点析构函数未执行。
- 对照程序显式清空桥接句柄后 reset，节点析构函数执行、expired=true。

这证明本机安装库确实保留了节点，而不只是远端源代码上的推测。保留的节点也保留其 TimeSource、ROS/DDS 端点，和 core 中退出时仍存活的 DDS 工作线程吻合。上游已针对同一引用环合并修复，改为弱反向引用：

- https://github.com/gazebosim/ros_gz/issues/951
- https://github.com/gazebosim/ros_gz/pull/952
- Lyrical backport：https://github.com/gazebosim/ros_gz/pull/953

本机 apt-cache 显示已安装及候选均为 3.0.10，无可直接升级的候选版本。没有修改 apt 源或系统 ROS 包。

## 复现实验边界

- 独立域、没有图像源：默认/64 MiB × use_sim_time false/true，各 3 次，12/12 正常退出。
- 独立域、合成 clock：stock、保留引用环诊断程序、显式释放句柄诊断程序，各 3 次，9/9 正常退出；生命周期观测分别为未析构/正常析构。
- 实际 default 世界相机及 clock：stock、保留引用环程序、显式释放程序，各 5 次，15/15 正常退出；保留引用环程序全部未析构，释放程序全部正常析构。首个 stock 运行包含仿真初始化时段，其余在 READY 后。

本轮独立桥接关闭实验没有重现新的 SIGSEGV。因此不能声称“临时释放句柄已证明彻底修复偶发崩溃”。可靠结论是：历史 core 证明了退出卸载竞争，本机引用环也已实证；两者与已知上游缺陷高度吻合。仍需采用上游修复后，进行完整会话同时退出、重复启动停止及 50 Hz 图像回归，完成因果闭环验证。

原始计数见 空闲矩阵（`artifacts/2026-10-22-bridge-shutdown/idle-matrix.json`；原始产物已清理，仅保留报告）、合成时钟（`artifacts/2026-10-22-bridge-shutdown/clock-lifecycle.json`；原始产物已清理，仅保留报告）、实际图像源（`artifacts/2026-10-22-bridge-shutdown/active-lifecycle.json`；原始产物已清理，仅保留报告）。诊断程序在 `/tmp/camera-lifecycle-probe`；没有作为生产替代桥接安装。

## 推荐修复

采用上游弱引用修复，在独立本地 ROS overlay 中构建已固定版本的 ros_gz_bridge，保留系统包；之后用完整启动/退出重复验证。不要通过强制杀进程、忽略 -11、取消共享内存或关闭仿真时间来替代生命周期修复。本次只诊断并记录，没有安装补丁或宣称崩溃已修复。

## 完整会话再次复现

上述独立桥接实验完成后，对本次完整 default 仿真会话执行 Ctrl+C，同步停止 Gazebo、PX4、ROS bridge 和监视进程；PID=502230 的 ros_gz_bridge 再次 exit -11，退出后无残留进程。日志：`~/.ros/log/2026-10-22-19-56-42-646314-lazzy-501682/launch.log`。因此，本轮已在完整会话退出路径复现新的崩溃；前文“未复现”仅针对独立桥接先退出的矩阵，不包括该完整会话。该差异支持退出时序/资源生命周期竞争的判断，而非稳定的图像格式或吞吐故障。上游补丁的完整会话修复验证仍未执行。
