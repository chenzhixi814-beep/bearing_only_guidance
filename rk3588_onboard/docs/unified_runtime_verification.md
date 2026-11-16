# 统一板载程序整合验收

## 已验证

- 主机原有与迁移后的12项CTest全部通过，246.35秒墙钟时间。
- 最终异常回调处理修改后，协议、回放、时间契约与新增实时链路5项检查通过。
- 新增PTY实时链路验证了同步、里程计直接进入匹配缓存；与同一记录的离线查询结果逐项一致。
- ARM64静态编译通过；板卡执行--help、离线回放成功。
- 主机与板卡回放输出SHA256均为ff116e90d805abea823316d21c5c8c740573331304fba8e9dc43b3cb6fcc2285。
- 部署二进制SHA256为bb7e1867e53e67a50a273e1c0108befe273a40da1ae8c1cf4de9aed7a5ea768a，主机和板端一致。

## 板端部署

独立版本目录：

    /root/rk3588_onboard/tools/runtime/unified-20261114T172654

配置与事件是测试夹具，仅供离线回放。旧版本及厂家程序未覆盖，启动项未修改。
检查未发现ttyS9持有者后，以57600运行30秒，未收到有效帧，tx_frames=0，退出码3。
未启用采样语义确认，未发送控制，未改变飞控持久参数。
因此尚未验收真实PX4通信、动态同步质量或恢复读回；需要确认飞控供电、连线及当前波特率后复测。
不代表完成导引头接入或飞行闭环。

## 追溯产物

artifacts/packages下保留整合前源码归档、构建与测试日志、部署记录、板端原始日志压缩包及文件哈希。
artifacts/build/runtime-provenance.json记录实际源码与依赖内容哈希，provenance.json及crc-extra.json供独立协议分析。
构建目录可重建；packages及原始日志需要另行备份，不作为临时产物删除。
本轮未提交、未推送。

## 460800复验

重新上电后确认真实链路为460800 bit/s，8秒心跳验证PX4 sys1/comp1、armed=0，收402帧，发送8次心跳。
随后run持续35秒，启用历史已核实的sample-verified与legacy-timesync，保持100Hz请求选项；同步收到25次响应并收敛有效。
但ODOMETRY(331)没有收到，GET间隔没有取得非零原间隔（known=0、dirty=0），程序按原策略不设置消息流。
退出后的15秒独立读回同样未取得331非零间隔。没有修改持久参数或启用新的流配置。
因此确认了真实心跳与时间同步；真实ODOMETRY映射和内部匹配仍未验收，不把退出码0解释为全链路成功。
历史100Hz消息流是运行时配置，PX4重启不会由param save自动恢复；当前缺失原因仍需结合QGC流表及飞控状态核对。
本轮原始日志与读回证据位于artifacts/logs和artifacts/packages的460800后缀目录及压缩包。

## 开机配置后的65秒实测

会话：/root/rk3588_onboard/logs/unified-autostart-20261114T173845。460800、未解锁，启用历史核实的采样语义与旧固件同步地址兼容，100Hz请求与原间隔相同。
- 收6401条ODOMETRY，全程约99.47Hz；第20秒后45.013秒窗口约99.48Hz，同步有效覆盖100%。
- 55次同步响应全部接受；RTT中位5.24ms、P95 6.23ms。
- 采样时间重复0、倒退0；估计器reset_counter变化4次，已分epoch隔离；不推断其原因。
- 映射候选接收年龄中位7.19ms、P95 9.92ms；不是外部真值校验的绝对同步精度。
- 内部实时诊断65条，physical_control_tx全部为0；没有真实导引头曝光输入，不能验收视觉时间匹配或控制闭环。
- 原间隔10000us，退出恢复GET与独立15秒读回均为10000us，均退出0，无RESTORE_REQUIRED。
证明本次开机后100Hz流可用；源码未读回SD启动文件，不声称核验其文件内容。
原始日志、analysis.json及SHA256SUMS.json保存在artifacts/logs/unified-autostart-20261114T173845/，压缩证据在artifacts/packages/unified-autostart-20261114T173845.tgz。

## 目录整理验证

正式通信实现迁至src/communication.c和src/telemetry_internal.h；测试集中到test/；分析及归档工具集中到tools/。CMake、脚本和文档引用已更新。
统一build_runtime.sh完整执行成功：14项CTest全部通过（269.55秒墙钟），ARM64静态交叉编译成功。
构建日志：artifacts/verification/layout-build.log。新产物SHA256：65904f65f1fe7e15942f52c51f03533107b43b229db544f3d573bac83d7a27ac。
本轮仅目录与引用调整，未重新部署板端；板端保留前述已验收版本。厂家参考资料、历史原始日志和部署包均保留原位。

## artifacts清理后的查找方式

当前部署记录和最终验证日志在artifacts/verification/；最近100Hz实机原始日志保留在artifacts/logs/。
其他历史实机证据、旧部署版本及源码备份按原相对路径收入artifacts/archive/history-through-20261114.tar.gz，逐文件SHA256记录在同目录cleanup-manifest.json。
已删除可重建的CMake缓存、编译中间文件和PTY模拟测试日志；最终CTest报告保留。历史章节中其他旧路径可在归档内查找。
