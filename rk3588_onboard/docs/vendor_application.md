# 厂商程序与运行关系

历史 `/root/hezi` 为应用二进制，不是源码目录。依赖相机、OpenCV/RKNN和厂商库；模型和动态库保留在原始归档，不复制为新项目依赖。
`check_hezi.sh` 每3秒检查hezi并自动拉起；忽略TERM/HUP；相对路径依赖工作目录；重启会覆盖hezi.log。不要只停止子进程开展联调。
历史曾打开video11和ttyS9；启动日志video20和ttyACM0打开失败。这不证明所有相机或串口均失效。设备名与对端需现场核对。

[参考配置和脚本](../reference/vendor_snapshot_2026-11-10/README.md)不是生效配置。模型路径指向vis_pv_n_20260819.rknn，标签person/car；偏置单位、坐标与生效过程待厂家说明。
完整二进制分析见[历史调查](../../docs/operations/rk3588_host_integration_findings.md)。
