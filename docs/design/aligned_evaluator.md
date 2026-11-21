# 精确评估记录与标定格式

[`aligned_evaluator.py`](../../bearing_only_guidance_sim/scripts/aligned_evaluator.py) 是只读离线评估入口。它不参与默认启动、不更改原始 ROS 消息或 PJ 曲线。调用方式：

```bash
python3 bearing_only_guidance_sim/scripts/aligned_evaluator.py calibration.json recording.jsonl --max-gap-ms 30
```

Python 仅使用标准库。输入记录为一行一个 JSON 对象。真值记录的时间来自 `TruthSnapshot.header.stamp`，单位纳秒；估计记录须保留 PX4 `timestamp_sample`，单位微秒，不能用 DDS 到达时间或消息发布的 `timestamp` 代替。

## 标定文件

```json
{
  "spatial": {
    "R_NG": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
    "translation_N_m": [0, 0, 0],
    "source": "独立标定记录编号"
  },
  "time_segments": [
    {
      "id": "run-a-epoch-0-reset-0",
      "run_id": "run-a",
      "epoch": 0,
      "sim_start_ns": 1000000000,
      "sim_end_ns": 2000000000,
      "px4_us_per_sim_ns": 0.001,
      "intercept_us": 0,
      "reset_counters": {"xy": 0, "z": 0, "vxy": 0, "vz": 0, "heading": 0, "quat": 0}
    }
  ]
}
```

示例中的单位矩阵、零平移和映射数值**只是格式示例，不能用于真实实验**。`R_NG` 把 Gazebo 世界 NED 分量转到 PX4 EKF 局部 NED；`translation_N_m` 是 Gazebo 世界原点在 PX4 NED 中的位置，满足 `p_N = R_NG p_G + translation_N_m`。脚本验证旋转矩阵正交且行列式为 +1。变换来源需由操作者在 `source` 记录。

时间段的关系是 `timestamp_sample_us = px4_us_per_sim_ns * sim_time_ns + intercept_us`。每段绑定一组位置、速度、航向及姿态重置计数。任何计数变化都必须建立并独立确认新段；旧段不能延伸到新段。同步偏移变化或锁步行为改变时同样需要重新确认映射。当前脚本不会从消息到达间隔估计映射，也不会跨段插值。

## JSONL 记录

真值记录：

```json
{"kind":"truth","run_id":"run-a","epoch":0,"stamp_ns":1000000000,"custom_drone":{"position_N_m":[0,0,0],"velocity_N_mps":[0,0,0],"orientation_xyzw":[0,0,0,1]}}
```

估计记录：

```json
{"kind":"estimate","run_id":"run-a","epoch":0,"segment_id":"run-a-epoch-0-reset-0","timestamp_sample_us":1000000,"reset_counters":{"xy":0,"z":0,"vxy":0,"vz":0,"heading":0,"quat":0},"position_N_m":[0,0,0],"velocity_N_mps":[0,0,0],"attitude_xyzw":[0,0,0,1]}
```

真值姿态来自聚合快照中的 `custom_drone` `EntityState`，是 FRD 到 Gazebo 世界 NED 的 Hamilton xyzw 四元数；PX4 姿态输入须将 `VehicleAttitude.q` 的 wxyz 重新排列成 xyzw。位置、速度、姿态必须代表同一 PX4 样本时刻。当前真值位置参考物理 `base_link` 惯性参数质心，当前偏移为零；改变模型后须重核参考点。

输出为 `kind=evaluation` 的 JSONL。有效行包含共同 Gazebo 采样时刻、三轴位置/速度误差和绕三个机体轴的姿态夹角；无效行包含 `reason`，不输出误差。真值只在同一 `(run_id, epoch)` 内匹配：精确匹配采样时刻时直接使用该样本（首/中/末均可），不要求双侧括点或间隔；需要插值时位置和速度线性插值、姿态用四元数球面插值，且真值间隔默认必须不超过 30 ms。位置和速度不外推。最近到达样本不会被自动配对。

本机 PX4 uXRCE-DDS 源码（`src/modules/uxrce_dds_client/uxrce_dds_client.cpp` 与 `Tools/msg/templates/ucdr/msg.h.em`）显示：同步时把估计的会话偏移加到 uORB 的 `timestamp` 和 `timestamp_sample` 后序列化；关闭同步时偏移为零。该机制本身不定义 Gazebo 仿真时钟到 PX4 时间的固定仿射映射。必须针对实际 lockstep/同步设置采集并记录独立映射依据。当前未提供本机 `T_NG` 标定，因此上面的程序具备拒绝不完整评估的能力，但还不能单独产出可用于算法验收的本机精确误差。
