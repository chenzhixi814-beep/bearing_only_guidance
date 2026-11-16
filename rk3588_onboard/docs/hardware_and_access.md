# 硬件与访问

整理日期2026-11-13；历史快照与用户终端证据不代表当前在线状态。
RK3588：aarch64，Buildroot 2021.11，Linux 5.10.226。完整证据见[环境调查](../../docs/operations/rk3588_host_inventory.md)。

三路引出：直连USB未成功枚举，用途待厂家确认；带模块USB识别为CP2102、电脑设备曾为 `/dev/ttyUSB0`；网线经ASIX USB网卡连接。接口名可能随设备变化。

## 默认SSH访问（2026-11-15更新）

用户指定后续登录与文件传输优先使用IPv4，电脑端执行：

```bash
ssh root@192.168.1.164
```

已实测与此前IPv6地址对应同一块RK3588。用户确认直接登录可用，默认不强制指定密钥；需要时可加 `-i ~/.ssh/id_ed25519_jetson_codex`。
电脑有线IPv4为192.168.1.10/24，板卡实测eth0为192.168.1.164/24；板卡地址是否固定尚未确认，厂家提到的192.168.1.64用途仍待确认，不作为默认SSH目标。

若电脑有线配置未激活，可执行已有命令；是否需要手动执行取决于自动连接设置：

```bash
nmcli connection up rk3588-direct-check
```

IPv4不可达时先核对网络与当前地址；IPv6仅作备用：

```bash
ssh -i ~/.ssh/id_ed25519_jetson_codex root@fe80::a5b:b195:1f26:b7d4%enxf8e43b1ba0e9
```

厂家要求TTL日志1500000、8N1无流控；Linux picocom实测实际返回1000000，同模块Windows据用户反馈可用。原因尚未最终解决，不认定必须换模块。TTL电平待确认。
板卡 `/dev/ttyACM0` 与电脑 `/dev/ttyUSB0` 是不同设备。

## PX4飞控

用户确认型号MICOAIR743v2，PX4固件，SKU MA_743v2_PX4_ESC，ESC BLUEJAY_60A。官方串口映射和待核对接线见[MICOAIR743v2 UART对接](px4_micoair743v2_uart.md)。

2026-11-13用户与厂家确认：与飞控连接使用RK3588载板J11。已通过原理图确认J11为UART9_M2，针1电源不接、针2 GND、针3 RX、针4 TX；UART1↔J11/ttyS9 已完成双向心跳验证，57600、8N1、无流控。历史占用检查不能替代每次启动前检查，详见上述对接文档。
