# 手动更新：新增921600串口波特率

本次只增加通信选项921600 bit/s；8N1、无流控、制导算法、消息频率和飞控参数不变。所有串口模式共用串口设置，基本mavlink及run/遥测入口均接受新速度。命令行启动生效，两端速度必须一致。

## 1. 电脑确认产物并上传临时文件

电脑在仓库根目录执行：

```sh
sha256sum rk3588_onboard/artifacts/build/onboard_runtime_aarch64
scp -O rk3588_onboard/artifacts/build/onboard_runtime_aarch64 \
  root@192.168.1.164:/tmp/onboard_runtime_aarch64.new
ssh root@192.168.1.164
```

若默认认证失败，scp和ssh均可添加`-i ~/.ssh/id_ed25519_jetson_codex`。这是临时上传文件，不是第二套运行入口。

## 2. 板卡确认无测试运行，备份后替换

以下在SSH板卡终端执行：

```sh
pgrep -af '[o]nboard_runtime'
sha256sum /tmp/onboard_runtime_aarch64.new
```

必须与电脑产物哈希一致。若有run、control、vision等测试进程，先在原窗口正常Ctrl+C并等其恢复、退出，再继续。不停止hezi，不使用kill -9。

确认无进程且哈希一致后执行：

```sh
mkdir -p /root/rk3588_onboard/backups
mkdir /root/rk3588_onboard/backups/before-921600-20261117-01
cp -p /root/rk3588_onboard/bin/onboard_runtime_aarch64 \
  /root/rk3588_onboard/backups/before-921600-20261117-01/onboard_runtime_aarch64
sha256sum /root/rk3588_onboard/backups/before-921600-20261117-01/onboard_runtime_aarch64
cp /tmp/onboard_runtime_aarch64.new /root/rk3588_onboard/bin/onboard_runtime_aarch64.new
chmod 755 /root/rk3588_onboard/bin/onboard_runtime_aarch64.new
mv /root/rk3588_onboard/bin/onboard_runtime_aarch64.new /root/rk3588_onboard/bin/onboard_runtime_aarch64
sha256sum /root/rk3588_onboard/bin/onboard_runtime_aarch64
/root/rk3588_onboard/bin/onboard_runtime_aarch64 --help
```

备份目录若已存在，换新编号，不覆盖旧备份。逐条执行；任何一条失败都先处理，不继续替换。最后哈希应与电脑一致。

## 3. 测试921600

飞控保持未解锁，确认ttyS9没有其他读者，再执行：

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 mavlink /dev/ttyS9 10 921600
```

出现`OPEN ... 921600`表示程序已打开串口并读回核对设置；持续`frames>0`、收到PX4心跳且`px4_fresh=1`才说明有效通信。只有bytes增加不代表数据正确。若打开失败，继续核查驱动和设备支持，不直接判为接线错误。

同时在QGC执行`mavlink status`，确认哪个实例收到板端心跳。新飞控当前TELEM3为921600，是候选接口；未实测前不把它认定为已接端口。此模式不发送控制设定值、不解锁或切换模式；退出恢复板端原串口设置。

## 4. 回退

确认测试正常退出、串口不占用后，恢复刚才备份：

```sh
cp /root/rk3588_onboard/backups/before-921600-20261117-01/onboard_runtime_aarch64 \
  /root/rk3588_onboard/bin/onboard_runtime_aarch64.restore
chmod 755 /root/rk3588_onboard/bin/onboard_runtime_aarch64.restore
mv /root/rk3588_onboard/bin/onboard_runtime_aarch64.restore /root/rk3588_onboard/bin/onboard_runtime_aarch64
```

保留备份哈希、电脑构建来源和测试输出。此步骤不改变/root/hezi，不自动启动control，也不修改飞控。

## 本次构建验证（2026-11-17）

20/20本机CTest通过（165.49秒），新增PTY测试确认mavlink和run入口实际设置B921600，正常结束恢复原termios。ARM64静态交叉编译通过。构建日志与测试日志保存在`artifacts/verification/baud-921600-20261117/`。这只证明软件设置及编译，不证明真实UART已接通；未连接或替换板端。

本次ARM64产物SHA256：`9a64d523ad9df77ee715495f48d4c2e23ef9884f49cfcbfc5a64c781b2d4dc31`。以后重新构建可能变化，应以上传文件实时计算结果为准。
