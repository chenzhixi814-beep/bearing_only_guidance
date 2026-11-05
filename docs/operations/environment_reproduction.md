# 环境复现与只读检查

`environment/baseline.json` 记录本次检查的 PX4 HEAD、全部子模块提交、Gazebo 子模块差异、ROS/Gazebo deb 版本、Agent/QGC 文件校验值、影响运行的环境变量及 PX4 参数文件校验值。`px4_msgs` 是 vendored 目录，来源提交为 `64775a2815731ce13e20c47eddbc5569f5df9d9b`（根 README 已记录），另以 Git tree 校验身份；没有证据的 QGC/Agent 语义版本不猜测，文件 SHA256 是此基线的精确身份。

```bash
/usr/bin/python3 bearing_only_guidance_sim/scripts/environment_manifest.py \
  /home/lazzzy/Projects/PX4-Autopilot \
  --check-patches environment/patches --output /tmp/environment-check.json
```

此命令只读。补丁检查报告 `applicable`、`already_applied` 或 `conflict`；冲突退出非零。缺失路径/命令在 manifest 中带非零返回值。源码树直接运行时，安装前缀优先由 `ament_index_python` 推断；若无法确定，显式传 `--prefix <install-prefix> --package-share <install-prefix>/share/bearing_only_guidance_sim`，否则命令报错而不是猜测路径。启动器另外强制检查必要可执行文件、目标配置、PX4 世界及 UDP 8888/Bridge TCP 端口。启动不会自动修改外部 PX4。

## 外部补丁

基线 PX4 提交见清单（当前 `605e82136daa6d30acc89af8f6f36e29c93037f3`）。先检出清单对应的子模块版本，分别在正确仓库目录运行：

```bash
git -C /path/PX4-Autopilot apply --check /absolute/path/environment/patches/px4.patch
git -C /path/PX4-Autopilot apply --check /absolute/path/environment/patches/px4-airborne-handover.patch
git -C /path/PX4-Autopilot/Tools/simulation/gz apply --check /absolute/path/environment/patches/gz-models.patch
```

确认检查通过后可手动去掉 `--check` 应用。PX4 补丁含磁力计坐标/单位修正、服务器插件配置及可选 DDS groundtruth 导出；`px4-airborne-handover.patch` 含 `mc_pos_control` 空中接管倾角初始化、无 PX4 依赖的纯判定函数和 host 测试；子模块补丁含 X500 磁力计噪声。未收录 `.vscode` 等个人编辑器设置。本次同步真值不依赖 DDS groundtruth 导出，可保留作交叉验证。插件在本项目构建，无需为采样再修改 PX4。补丁应用后按 `px4-airborne-handover.patch` 内的 host 测试说明显式编译运行，并记录 PX4 SITL 二进制 SHA256 与 `environment.json`。

每次启动的日志目录复制解析后的目标 YAML、全部启动参数和环境清单，并复制启动前已有的 PX4 `parameters*` 与 X500 airframe 默认脚本。参数文件是启动前状态，不等价于飞行中 `param show` 的实时导出；手动修改参数的试验需额外保存最终 `param show` 或 QGC 参数导出。

## Bridge

安装脚本先在同一文件系统的临时目录下载并检查 deb 元数据和完整解压，成功后替换安装目录；失败清理临时文件并恢复旧目录。`manifest.tsv` 记录包名、版本、架构和 SHA256，`packages/` 保留原 deb。可指定 `FOXGLOVE_VERSION` 和 `ROSX_VERSION` 重装精确版本。当前仓库原先已有的历史安装缺少下载记录；只有重新运行安装器才有新 manifest，不能事后编造其包校验值。

## 验证

```bash
colcon test --packages-select bearing_only_guidance_sim
colcon test-result --verbose
# 工作区已构建并 source install/setup.bash 后：
GUIDANCE_GZ_TEST=1 /usr/bin/python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_gazebo_integration.py
```

集成测试创建独立 Gazebo partition 和 ROS domain，以明确标识的合成物理 X500 检查采样；不启动 PX4、不依赖其真值扩展。测试覆盖 hover/line/circle、0.5×/1×/2×、暂停/恢复/重置及非零姿态和惯性质心偏移。完整 PX4/Bridge 与 GUI/手柄验收必须另记，不能用合成测试替代。
