# 2026-11-06 自动调参：Roll / Pitch 辨识候选

状态：**候选已提取；这次自动流程没有应用；未完成闭环飞行验证。** Yaw 辨识超时，不能把本记录视为一套已验收的三轴完整控制参数。

## 来源与工况

- 辨识会话：`data/sessions/2026-11-06-11-55-55-869984-lazzy-1234667`。
- 原日志：`px4_rootfs/log/2026-11-06/02_56_13.ulg`；只读副本：`data/analysis/2026-11-06-autotune/flight-snapshot.ulg`。
- 实际模式：Altitude，上锁状态为ARMED；自动辨识时姿态环参与，不是纯ACRO手动角速率工况。
- Roll/Pitch辨识通过，Yaw约20秒仿真时间后超时；未进入最终候选校验和应用阶段。
- [失败诊断与边界](../verification/vehicle-control/2026-11-06-autotune/README.md)，[原始候选JSON](../verification/vehicle-control/2026-11-06-autotune/roll-pitch-candidates.json)。

## 换算后的 PX4 候选参数

这些参数属于控制增益；不是显示或观测参数。角速率环对应FRD机体x轴Roll/p、y轴Pitch/q，参考为目标与反馈角速度误差；姿态P把角度误差映射到目标角速度（1/s）。各PID系数的量纲按PX4控制器归一化力矩及其角速度单位定义。表中数值来源唯一为上述日志辨识结果与本版本保存公式，不构成新的启动默认值；当前配置、QGC实际值和候选值不得混用。

| Roll参数名 | 候选值 | Pitch参数名 | 候选值 |
|---|---:|---|---:|
| `MC_ROLLRATE_K` | 1 | `MC_PITCHRATE_K` | 1 |
| `MC_ROLLRATE_P` | 0.0709300637245 | `MC_PITCHRATE_P` | 0.0708886757493 |
| `MC_ROLLRATE_I` | 0.0957000095698 | `MC_PITCHRATE_I` | 0.0956767706034 |
| `MC_ROLLRATE_D` | 0.00140311852049 | `MC_PITCHRATE_D` | 0.00140283284252 |
| `MC_ROLL_P` | 6.5 | `MC_PITCH_P` | 6.5 |

## 原始辨识值与换算

| 通道 | 日志时间，仿真s | kc | ki | kd | att_p |
|---|---:|---:|---:|---:|---:|
| ROLL | 447.248 | 0.0709300637245 | 1.34921646118 | 0.0197817180306 | 6.5 |
| PITCH | 454.424 | 0.0708886757493 | 1.34967637062 | 0.019789237529 | 6.5 |

本版本`copyGains()`在重新计算当轮状态前保存上一轮增益，因此采用进入PAUSE前最后一条active记录复原候选，不能直接用稍有差异的PAUSE状态值替代。

```text
MC_*RATE_K = 1
MC_*RATE_P = kc
MC_*RATE_I = kc × ki
MC_*RATE_D = kc × kd
MC_ROLL_P / MC_PITCH_P = att_p
```

`kc`不是直接写到`MC_*RATE_K`，原始`ki/kd`也不是QGC中的I/D。上表按PX4自动保存采用的parallel形式换算，显示值作适度舍入，原始精度保留在JSON中。

## 应用与验证记录

本次只归档，未向飞控写入候选，也未改启动配置。下一步如需试验，应先保存当前生效基线，一次只应用明确的一组参数，在相同工况下比较目标/实际/真值、停止回摆及饱和情况；角速率环与姿态环的验证分开记录。尚无新的飞行评价结果。

当前项目每次启动仍会通过`custom_drone.yaml`的`rate_gain_initial`初始化三轴K，本文件不会被launch自动加载。要固化为新默认版本，需另行明确接入配置并验证新会话实际值。
