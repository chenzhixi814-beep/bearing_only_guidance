> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# Acro read-only observation, 2026-10-27

Source session: `/home/lazzzy/.ros/log/2026-10-27-08-03-47-468282-lazzy-1115291`.
`flight-snapshot.ulg` is a byte copy of the actively written ULog; its tail may be incomplete.
`live-samples.jsonl` contains a separate 35-second ROS subscription-only observation.
No vehicle commands or parameter changes were issued; the operator's simulation was left running.

The ULog window 216.984–224.580 s has all three sticks and rate targets at zero.
Roll rate ranges approximately −33.7 to +12.0 deg/s, then approaches zero.
Throttle stick is constant at .342 (PX4 input scale −1 to +1).
Motor commands stay approximately .635–.707; allocator reports torque achieved throughout.
PX4 reports airborne, without ground contact, in nav_state=10 (Acro).
The measured roll response has overshoot and a slow decaying reversal, not demonstrated sustained divergence.
A separate centered-stick hold shows roll rate within approximately −.115 to +.128 deg/s at 255–265 s.
These observations support investigating rate-loop damping/integral dynamics but do not uniquely identify a gain to change.

Live ROS counts: gyro 8688, manual control 866, motor command 1737, status 69.
The live sample includes active stick movements and high throttle; overall extrema are not centered-stick statistics.
See `summary.json`, `centered-roll.png` and the reproducible `analyze.py`.
