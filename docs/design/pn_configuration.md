# PN 唯一计算入口与配置

只保留 `methods.pn`；`pn_math.acceleration()` 是唯一公式入口，无 nominal 包装。删除方法选择 CLI/launch/default_method；旧 launch 参数定点报退役错误，旧节点 CLI 由 argparse 拒绝。

`methods.pn.truth` 为严格 YAML 布尔：true 使用同步相对位置/速度真值；false 使用模拟测角设备 LOS 估计、变化率和观测时刻自身速度。估计链只用自身速度沿 LOS 的投影作为接近速度替代量，不包含测距。

参数数值唯一来源为 [guidance.yaml](../../bearing_only_guidance_sim/config/guidance.yaml)。分配公式见[PN 分配](pn_allocation.md)，执行与配置生效见[姿态三模式](command_modes.md)。
