# 备份清单与恢复

原备份保留在 `../../rk3588-backup-2026-11-10/`，含persistent/runtime压缩归档、原README、SHA256SUMS、元数据、成员清单和诊断记录。含凭据，受限本地保存，不提交。
这是运行中读取的文件级备份，不是原子快照或可启动整盘镜像。

提取来源、目标与 SHA256 原计划见 `../artifacts/2026-11-10/source_manifest.json`，删除判定见同目录 `cleanup_verification.json`；这些分析产物已按保留策略清理，当前工作区不再提供。只有与归档逐文件核对一致的解包树才删除；存在差异则整树保留。完整历史日志需单独保留。

电脑恢复解包（普通用户、新受限目录，不执行其程序）：
```bash
mkdir -m 700 /tmp/rk3588-review
zstd -dc rk3588-backup-2026-11-10/persistent.tar.zst | tar -xf - -C /tmp/rk3588-review
```
命令从仓库根执行。删除的解包目录可如此重建；原始归档不删除。

## 实际整理结果

runtime逐文件核对一致，已删除重复解包树。persistent核对发现 `info/pinctrl`、`usr/bin/gst-client`、`usr/bin/gstd-client`、`usr/bin/gstd` 四项差异，整树保留，未为节省空间删除。analysis已迁入artifacts；原始归档均保留。备份当前约1.9 GB，新目录约63 MB。
