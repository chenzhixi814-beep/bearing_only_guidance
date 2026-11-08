# 自包含模型与参数职责

## 配置职责

| 来源 | 职责 | 单位、坐标与参考点 | 生效步骤 |
|---|---|---|---|
| custom_drone.yaml airframe | 物理 | kg、m、kg·m²；CAD右后下，原点导引头尖端；中心惯量 | 安装配置或外部绝对路径；新会话 |
| 同上电机/旋翼字段 | 物理 | 旋翼质量kg、主惯量kg·m²、时间s、上限rad/s、slowdown正整数 | 四旋翼共用；新会话 |
| moment_constant / thrust_to_weight / drag_coefficient | 物理与控制映射 | m / 无量纲 / N/(m/s)² | 新会话生成模型与分配 |
| custom_drone.yaml parameters | 控制 | MC_*RATE_K 无量纲；P/I/D为PX4原生角速率增益（机体FRD，K乘P/I/D）；MC_ACRO_R/P/Y_MAX 为机体三轴满杆目标角速率，°/s | 启动加载；运行临时变化需显式保存 |
| camera_up.yaml | 观测 | 安装点FLU m、倾角deg、仿真采样Hz | 新会话；关闭相机不添加传感器 |
| visual_* / STL | 显示 | FLU m、rad、比例 | 新会话，不影响物理 |
| 项目强制层 | 控制映射与限制 | FRD质心相对杆臂m、PX4参数各自单位 | 启动覆盖，固定参数受监视 |

独立化迁移时 moment_constant=0.01、RATE_K=0.28；后续调参以当前基线文件为准。Acro 满杆角速率显式沿用本机 PX4 默认的三轴100°/s；尚未证明飞行性能。传感器采样率来自模板，ROS 接收频率和显示刷新频率另受桥接、计算及界面影响。

## 模型计算与来源

models/custom_drone/model.sdf 是只读模板，无 include、上游网格、外部链接。2026-11-08 从当时有效模型一次提取机身、旋翼、关节、传感器及插件；保留本地磁力计 ENU/Tesla 噪声修订。旋翼质量与主惯量、电机响应、1000 rad/s 上限和 slowdown=10 来自当时 PX4 X500 近似，现显式保存在 airframe；未来标定独立进行。传感器频率/噪声来自该模板，未实测辨识。接触圆柱/支撑箱是近似；STL 与临时桨叶只作显示。

prepare_performance 只复制项目模板到 run_dir/models/custom_drone，调用 apply_airframe(model_path, config_path)，写会话插件绝对路径和物理配置，再 calibrate_model(model_path)。模板与安装模型不修改。prepare_camera 仅添加或更新会话 base_link/camera_up，并保留桥接配置。

CAD 到 FLU 转换矩阵为 [[0,-1,0],[-1,0,0],[0,0,-1]]。整机质量 M、总质心 c，四转子质量 m_i、位置 p_i；机身质量 M_b=M−Σm_i，机身质心 c_b=(Mc−Σm_ip_i)/M_b。CAD 整机中心惯量近似赋给机身；汇总惯量使用平行轴定理 I_total=I_body+M_b(||d_b||²1−d_bd_bᵀ)+Σ[I_rotor+m_i(||d_i||²1−d_id_iᵀ)]，d 相对整机质心。因此它不等于原 CAD 总惯量。

非相机传感器沿用机身质心位置。相机杆臂从最终 base_link/inertial/pose 读取，保持既有约定。真值参考点仍为 base_link 质心，与整机质心略有差异。分配杆臂转换成整机质心相对 FRD，CT=6.5、KM=±0.01；本地 PX4 对整行绝对值均≤0.05 的轴清零，yaw=±CT·KM=±0.065 可保留偏航效能。

## 参数生命周期

加载顺序为 PX4 默认、独立 airframe（source rc.mc_defaults）、机型配置 parameters、项目强制层。parameters 与强制键重叠拒绝。每次全新 rootfs，由 rcS 初始化 SITL 校准标识；不建立额外种子，不继承共享 BSON。PX4_GZ_MODELS 在进程环境与 source 上游 gz_env.sh 后都指向会话 models。

机型配置只使用 custom_drone.yaml。物理/性能配置与 parameters 同文件加载，不再需要独立 schema_version/vehicle/airframe_id 或配置哈希匹配层；机型身份仍由项目常量与独立 airframe 管理。parameters 仅允许 vehicle_parameters.py 的 TUNABLE_PARAMETERS 登记表，包含三轴 K/P/I/D 和 Acro 满杆目标角速率，按本机 PX4 元数据与 REAL32 范围校验。与项目强制键重叠拒绝。

启动请求保存在 px4_parameters.requested.json，控制参数及配置路径/哈希保存在 vehicle_parameters.resolved.json；完整机型启动快照保存在 vehicle_config.resolved.yaml（STL转换为绝对路径以便导出配置可移动）。rcS 后一次读回，完成标记到达后 session_monitor 校验整数精确、浮点容差1e-4，成功写 initial.verified.json 才允许READY。运行中登记参数可被QGC调整，MPC_ACC_DECOUPLE固定启动请求1，精确读回，不再动态切换。

vehicle_parameters.py save 从已结束会话快照生成完整机型配置，仅用QGC标准五列文件更新登记控制参数。--param只更新显式选择项，其余参数与物理字段保留会话启动值。默认预览，--yes备份并原子替换，允许写源码配置，拒绝安装目录。保留Pitch/Roll/Yaw分组。来源会话与参数文件的对应关系由操作者负责，不声称哈希可认证来源。无需独立baseline或restore命令。

## 验收边界

静态物理等价、消息、READY、解锁、人工悬停/角速率响应、制导闭环分别记录，不能相互替代。比较飞行时固定工况，每次只改一项或明确耦合的一组；记录首次接近最短距离、失视、推力/倾角饱和以及仿真时间和墙钟时间。验证结果见[本次报告](../verification/vehicle-control/2026-11-08-custom-independence.md)。
