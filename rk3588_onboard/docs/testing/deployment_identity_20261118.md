# 2026-11-18 板端部署身份与历史记录核验

## 当前安装版本

本次上电实读的 RK3588 固定入口程序与板端构建清单匹配。主机当前安装的 core_nodes 与仿真构建清单匹配。两份清单所列的 3 个核心实现文件和 5 个公共头文件均与当前源码哈希一致。

本次进程检查观察到板上 hezi 在运行，未见 onboard_runtime，主机也未见 core_nodes。当前两端运行时配置和行为的配对测量尚缺。以下历史会话的配置差异仅用于辨认档案，不代表当前配置差异。

## 板端部署身份

通过 IPv4 SSH 在已上电的 RK3588 上只读采集固定入口文件的 SHA256、进程名和 UDP 套接字表。采集时观察到 hezi 进程。板上 onboard_runtime_aarch64 文件与主机 artifacts/build 下的候选程序 SHA256 相同。此结论覆盖盘上文件，历史会话运行的具体版本仍需当次运行记录关联。

[板端原始读数](../../artifacts/verification/read-only-20261118-wt0WRw/board.txt) · [本地输入、哈希与比较计数](../../artifacts/verification/read-only-20261118-wt0WRw/manifest.json)

选取 11 月 8 日 default-unarmed 仿真会话和 new-fc-control-dry-01 板端历史会话作样本。按 JSON 对象键递归比较，两侧有 9 项差异。缺失的键及其子树计一项，对象外的值作为整体比较。两次历史采集不代表当前会话的配置。

11 月 17 日已有禁发测试的结束记录报告 108 条日志因锁竞争漏写，队列满丢弃为 0。该会话没有完整写出的设定值。此次核验没有新增飞控日志或飞行数据。

[历史日志完整性记录](../../artifacts/verification/state-match-20261117/log-batch-report-v2.md)

保留本页与上述证据目录。原始读数和清单位于 Git 忽略目录，跨机器复核时需一并复制。

## 构建清单独立复算

对当前检出的三个核心实现文件和 include 下五个公共 .hpp 文件重新计算 SHA256。8/8 项均与板端构建清单和仿真安装清单内的对应记录相符。板端清单的产物哈希同时匹配本地候选程序与本次 SSH 读取的固定入口。仿真安装清单的 core_nodes 条目也匹配工作区安装目录中的可执行文件。

以上核验基于现有构建清单。历史仿真会话是否启动了本次核验的安装文件，仍缺少当次会话的程序哈希关联。

[逐文件复算结果、清单哈希及安装产物身份](../../artifacts/verification/read-only-20261118-wt0WRw/source-identity.json)

## 历史配置来源复核

[历史会话的逐文件比较、配置核验及输入哈希](../../artifacts/verification/read-only-20261118-wt0WRw/historical-sim.json)

补入 11 月 17 日批量日志写入改版后的禁发会话快照，以及仓库内的核心测试夹具，以相同的递归比较方法复算。11 月 8 日仿真快照与两份板端快照各相差 9 项，两份板端快照彼此相差 2 项，因此相同的差异数量不能证明板端两次配置相同。两份板端快照与当前测试夹具均相差 2 项。旧板端快照与夹具的差异分布在顶层 board_runtime 段的有无，以及 guidance 段内的一项值。相似性本身不能证明文件是从夹具复制而来。

[四份输入的完整路径、SHA256 和六组比较计数](../../artifacts/verification/read-only-20261118-wt0WRw/config-lineage.json)

## 15 分钟历史视觉日志的完整性

重新逐行解析 manual-01 的 vision.jsonl，实存 45000 条帧记录、818 条统计记录、1 条结束记录。最后一次统计的收包数为 45000；结束记录另外报告 75 条日志漏写。该计数没有逐条类型，无法追溯漏写的是哪些记录。原始文件 SHA256 与历史 B02 报告相符。

[原始文件身份和逐类计数](../../artifacts/verification/read-only-20261118-wt0WRw/manual-01-log-counts.json)

## 所选会话的飞控日志归属

递归检查三份已归档会话目录内扩展名为 .ulg 或 .tlog 的文件。11 月 8 日 default-unarmed 仿真目录中找到一份 SITL ULog，文件头匹配 ULog 标识，已保存 SHA256。两份板端会话目录中均未找到上述类型的文件。对应的 control.jsonl 属于板端进程的记录，不能据此确认飞控内部状态。本次检查仅覆盖列出的本地会话目录；未读取飞控 SD 卡，也未按文件日期将其他会话的日志关联到实机。

[会话目录与文件清单](../../artifacts/verification/read-only-20261118-wt0WRw/session-flight-log-inventory.json)
