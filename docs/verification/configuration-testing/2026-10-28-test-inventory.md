# 测试用例清单（2026-10-28 快照）

> 2026-10-31 注：本文是 2026-10-28 的历史快照，测试文件数和用例数已变化；当前注册以 `bearing_only_guidance_sim/CMakeLists.txt` 和实际 pytest 收集为准，不再维护精确数量。

整理日期：2026-10-28。范围为当前工作区 `bearing_only_guidance_sim/test/`，包含尚未提交的相机光心、双视场与叠框改动；不是仅按 GitHub 已提交版本统计。

## 数量与阅读方式

本次实际执行 pytest 收集，得到 **521 个用例、24 个测试文件、193 个测试函数**。一个函数通过参数化展开成多个用例，例如七个方向乘三个姿态会产生 21 项；终端恢复检查重复 20 次也计为 20 项。数量不等于独立功能数量。

下表列出每个文件的功能；后续逐项表保留原函数名，方便搜索源码。用例数包括默认跳过的验收项。所有文件均已在包的 `CMakeLists.txt` 中注册。

2026-10-28 随后对当前工作区执行默认测试：**458 通过、0 失败、63 跳过、1 个警告，耗时 16.96 秒**。跳过项为真实 Gazebo 采样（14）、完整 SITL（43）及相机渲染（6），均需显式开关。警告来自系统 protobuf 使用已弃用的 UTC 时间接口。该结果不包含显式启用的仿真验收。上一轮精简时的 292 通过、123 失败、57 跳过属于此前源码状态，不能用于判断当前版本。


本轮已采用[配置生效、算法回归与飞行评价](../../operations/configuration_testing.md)约定：用户调参检查实际传递，算法测试使用固定输入，飞行记录保存会话解析配置快照。测试配置文件位于 `test/fixtures/algorithm/`，不作为运行默认值。

## 功能总览

| 测试文件 | 主要范围 | 函数数 | 参数化用例数 |
|---|---|---:|---:|
| [test_acceleration_tracking.py](../../../bearing_only_guidance_sim/test/test_acceleration_tracking.py) | 加速度反馈、PI 与执行环离线表征 | 27 | 54 |
| [test_camera_fov_overlay.py](../../../bearing_only_guidance_sim/test/test_camera_fov_overlay.py) | 视频叠框与双视场 | 10 | 20 |
| [test_camera_up.py](../../../bearing_only_guidance_sim/test/test_camera_up.py) | 相机模型、安装与光心 | 14 | 39 |
| [test_configuration_contract.py](../../../bearing_only_guidance_sim/test/test_configuration_contract.py) | 用户配置生效及飞行参数快照 | 3 | 4 |
| [test_execution_mapping.py](../../../bearing_only_guidance_sim/test/test_execution_mapping.py) | PX4 执行映射与配置 | 15 | 42 |
| [test_gazebo_integration.py](../../../bearing_only_guidance_sim/test/test_gazebo_integration.py) | 真实 Gazebo 采样验收 | 1 | 14 |
| [test_guidance_targets.py](../../../bearing_only_guidance_sim/test/test_guidance_targets.py) | 选定目标与制导生命周期 | 4 | 14 |
| [test_los_estimator.py](../../../bearing_only_guidance_sim/test/test_los_estimator.py) | LOS 估计器 | 12 | 18 |
| [test_los_guidance.py](../../../bearing_only_guidance_sim/test/test_los_guidance.py) | 纯方位制导与真值隔离 | 13 | 26 |
| [test_plot_samples.py](../../../bearing_only_guidance_sim/test/test_plot_samples.py) | 绘图采样转换 | 5 | 12 |
| [test_plotting_probe.py](../../../bearing_only_guidance_sim/test/test_plotting_probe.py) | Foxglove 绘图探针 | 3 | 6 |
| [test_pn_guidance.py](../../../bearing_only_guidance_sim/test/test_pn_guidance.py) | 真值 PN 几何与状态机 | 7 | 16 |
| test_pn_legacy.py（历史引用 `../../bearing_only_guidance_sim/test/test_pn_legacy.py`：当前仓库不存在） | 默认旧版固定前向 PN（可选律分派） | 4 | 15 |
| [test_pn_allocation.py](../../../bearing_only_guidance_sim/test/test_pn_allocation.py) | 可选择 PN 律、分派、侧向优先与回放 | 13 | 13 |
| [test_px4_terminal.py](../../../bearing_only_guidance_sim/test/test_px4_terminal.py) | PX4 终端与退出 | 4 | 30 |
| [test_runtime.py](../../../bearing_only_guidance_sim/test/test_runtime.py) | 运行健康与进程清理 | 10 | 14 |
| [test_sim_truth.py](../../../bearing_only_guidance_sim/test/test_sim_truth.py) | 真值坐标、EKF 原点与公共目标接口 | 18 | 21 |
| [test_single_target.py](../../../bearing_only_guidance_sim/test/test_single_target.py) | 单目标场景组合 | 3 | 14 |
| [test_sitl_acceptance.py](../../../bearing_only_guidance_sim/test/test_sitl_acceptance.py) | 完整 PX4 SITL 验收 | 5 | 43 |
| [test_startup.py](../../../bearing_only_guidance_sim/test/test_startup.py) | 启动预检与会话退出 | 11 | 11 |
| [test_static_constraints.py](../../../bearing_only_guidance_sim/test/test_static_constraints.py) | 视场约束、可行性筛选与位置保持 | 24 | 79 |
| [test_target_config.py](../../../bearing_only_guidance_sim/test/test_target_config.py) | 目标 YAML 配置 | 5 | 24 |
| [test_target_drone_trajectory.py](../../../bearing_only_guidance_sim/test/test_target_drone_trajectory.py) | 目标轨迹 | 10 | 26 |
| [test_tuning_campaign.py](../../../bearing_only_guidance_sim/test/test_tuning_campaign.py) | 调参损失、单变量与判决 | 7 | 7 |
| [test_vehicle_performance.py](../../../bearing_only_guidance_sim/test/test_vehicle_performance.py) | 机型、性能及首次接近评估 | 7 | 7 |
| [test_vehicle_bounds.py](../../../bearing_only_guidance_sim/test/test_vehicle_bounds.py) | 质量/惯量导出的物理边界 | 2 | 2 |
| [test_velocity_guidance.py](../../../bearing_only_guidance_sim/test/test_velocity_guidance.py) | 测角几何与姿态插值 | 3 | 23 |
| [test_world_system_loader.py](../../../bearing_only_guidance_sim/test/test_world_system_loader.py) | Gazebo 世界插件加载 | 4 | 5 |

## 运行层级与外部依赖

- 普通测试：数学、配置与状态机为主；其中部分仍依赖已生成的 ROS 消息、已安装的采样库、ROS 通信、WebSocket 或真实 POSIX 终端/进程，并非全部都是无外部依赖的纯单元测试。
- Gazebo 验收：`test_gazebo_integration.py` 默认跳过，设置 `GUIDANCE_GZ_TEST=1` 才启动真实 Gazebo，采用合成物理机体，不代表完整 PX4 飞行。
- SITL 验收：`test_sitl_acceptance.py` 默认跳过，设置 `GUIDANCE_SITL_TEST=1` 才启动完整 PX4 会话；此套测试保持未解锁，不验证自动飞行拦截成功率。
- 相机渲染：`test_camera_up.py::test_rendered_marker_matches_optical_projection` 默认跳过，设置 `GUIDANCE_CAMERA_IMAGE_TEST=1` 才运行无界面 Gazebo 渲染；只验证无遮挡静态标记的投影，不验证导引头遮挡。

## 逐项清单

### 加速度反馈与执行环 · `test_acceleration_tracking.py`

该文件覆盖重力/时间同步、PI、保护与执行环表征，共 54 项。本轮新增：

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_validate_config_accepts_zero_ki`](../../../bearing_only_guidance_sim/test/test_acceleration_tracking.py#L410) | `ki=0` 合法，`kp=0` 被拒绝 | 1 |
| [`test_zero_ki_is_pure_p_under_saturation`](../../../bearing_only_guidance_sim/test/test_acceleration_tracking.py#L419) | 饱和下纯 P 积分恒零、反算不写入积分 | 1 |
| [`test_simulate_accepts_initial_velocity_and_schedule`](../../../bearing_only_guidance_sim/test/test_acceleration_tracking.py#L443) | 初始速度、分段参考与 off 模式 | 1 |
| [`test_profile_summary_step_metrics`](../../../bearing_only_guidance_sim/test/test_acceleration_tracking.py#L458) | 阶跃上升/超调/调节/稳态指标 | 1 |
| [`test_profile_summary_ramp_and_saturation_recovery`](../../../bearing_only_guidance_sim/test/test_acceleration_tracking.py#L470) | 斜坡滞后、RMSE 与饱和恢复 | 1 |
| [`test_analysis_reports_takeover_and_miss_fields`](../../../bearing_only_guidance_sim/test/test_acceleration_tracking.py#L481) | 接管时刻、配对比例与采样/插值脱靶字段 | 1 |
| [`test_analysis_reports_crossing_seconds_and_interpolated_miss`](../../../bearing_only_guidance_sim/test/test_acceleration_tracking.py#L508) | 首次接近时间与弦插值脱靶 | 1 |

### 视频叠框与双视场 · `test_camera_fov_overlay.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_box_matches_pinhole_and_angle_boundaries`](../../../bearing_only_guidance_sim/test/test_camera_fov_overlay.py#L29) | 针孔投影与视场角边界对应的参考框位置 | 1 |
| [`test_annotate_preserves_source_padding_and_center`](../../../bearing_only_guidance_sim/test/test_camera_fov_overlay.py#L41) | 绘制不改原图、行尾填充和中心像素，拒绝非 RGB8 图像 | 1 |
| [`test_invalid_reference_configuration`](../../../bearing_only_guidance_sim/test/test_camera_fov_overlay.py#L65) | 拒绝缺失、越界、非有限值和错误类型的参考框配置 | 6 |
| [`test_equal_fovs_fit_image_edges`](../../../bearing_only_guidance_sim/test/test_camera_fov_overlay.py#L70) | 视频与导引头视场相等时，参考框落在图像边缘 | 1 |
| [`test_ros_overlay_transport_and_clean_shutdown`](../../../bearing_only_guidance_sim/test/test_camera_fov_overlay.py#L79) | 真实 ROS 图像收发、元数据保留、叠框结果和 Ctrl+C 退出 | 1 |
| [`test_video_changes_do_not_change_seeker_or_guidance`](../../../bearing_only_guidance_sim/test/test_camera_fov_overlay.py#L132) | 改变视频视场不改变导引头测角或制导 | 1 |
| [`test_seeker_changes_update_gate_and_box_but_not_video_intrinsics`](../../../bearing_only_guidance_sim/test/test_camera_fov_overlay.py#L171) | 改变导引头视场只改变可见性门限及参考框，不改视频内参 | 1 |
| [`test_sdf_and_camera_info_use_video_not_seeker`](../../../bearing_only_guidance_sim/test/test_camera_fov_overlay.py#L184) | SDF 与 CameraInfo 使用视频视场而非导引头视场 | 1 |
| [`test_old_fov_schema_requires_explicit_migration`](../../../bearing_only_guidance_sim/test/test_camera_fov_overlay.py#L209) | 旧视场字段必须显式迁移 | 5 |
| [`test_both_fovs_are_required`](../../../bearing_only_guidance_sim/test/test_camera_fov_overlay.py#L215) | 视频和导引头两套视场配置均为必填 | 2 |

### 相机模型、安装与光心 · `test_camera_up.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_overlay_preserves_original_model`](../../../bearing_only_guidance_sim/test/test_camera_up.py#L28) | 生成相机覆盖模型时保留上游动力学、惯性和原文件 | 1 |
| [`test_stream_watchdog_pause_and_resume`](../../../bearing_only_guidance_sim/test/test_camera_up.py#L61) | 相机流监控在暂停、恢复时正确判断超时 | 1 |
| [`test_mount_geometry_and_roundtrip`](../../../bearing_only_guidance_sim/test/test_camera_up.py#L71) | 不同安装角下的坐标轴、光学姿态和测角往返变换 | 5 |
| [`test_invalid_tilt_config`](../../../bearing_only_guidance_sim/test/test_camera_up.py#L108) | 拒绝非法安装角 | 6 |
| [`test_metric_lever_projection`](../../../bearing_only_guidance_sim/test/test_camera_up.py#L123) | 不同机体姿态下，相机与质心之间米制杆臂的投影 | 3 |
| [`test_final_model_com_resolution`](../../../bearing_only_guidance_sim/test/test_camera_up.py#L159) | 从最终模型解析质心位置并计算杆臂 | 1 |
| [`test_rendered_marker_matches_optical_projection`](../../../bearing_only_guidance_sim/test/test_camera_up.py#L175) | 真实无界面 Gazebo 渲染中，静态标记像素与光学投影一致 | 6 |
| [`test_seeker_angles_use_optical_origin`](../../../bearing_only_guidance_sim/test/test_camera_up.py#L299) | 导引头测角以光心为原点 | 1 |
| [`test_truth_and_direction_interfaces`](../../../bearing_only_guidance_sim/test/test_camera_up.py#L322) | 真值制导使用相对位置接口，LOS 制导使用方向接口 | 1 |
| [`test_invalid_mount_position`](../../../bearing_only_guidance_sim/test/test_camera_up.py#L350) | 拒绝非法安装位置 | 5 |
| [`test_height_field_requires_migration`](../../../bearing_only_guidance_sim/test/test_camera_up.py#L357) | 旧 height 字段必须迁移 | 1 |
| [`test_invalid_vertical_fov`](../../../bearing_only_guidance_sim/test/test_camera_up.py#L365) | 拒绝非法垂直视场 | 6 |
| [`test_real_camera_intrinsics`](../../../bearing_only_guidance_sim/test/test_camera_up.py#L372) | 真实相机的像素内参与视场配置一致 | 1 |

### PX4 执行映射与配置 · `test_execution_mapping.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_calibration_and_old_new_physics`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L38) | 从模型标定推力，并兼容新旧物理配置 | 1 |
| [`test_calibration_refuses_unsupported`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L51) | 拒绝不支持的转轴、质量等模型输入 | 3 |
| [`test_per_method_config_and_validation`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L56) | 分方法配置加载与校验 | 1 |
| [`test_independent_signs_and_rotations`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L69) | 六个轴向的符号与独立姿态旋转结果 | 6 |
| [`test_explicit_legacy_pn_limit_and_publish_acknowledgement`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L81) | 旧版 PN 显式上限及发布成功后的执行确认 | 1 |
| [`test_joystick_live_parameter_check`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L95) | 检查手柄相关 PX4 实时参数 | 1 |
| [`test_live_rate_tuning_preserves_mapping_checks`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L105) | 允许角速度增益在线调整，同时保留推力映射参数检查 | 3 |
| [`test_retired_cli_rejected`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L123) | 拒绝已退役的制导命令行参数 | 4 |
| [`test_rotation_equivariance`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L130) | 整体旋转场景时，加速度按同一旋转变换 | 1 |
| [`test_failed_transport_does_not_record_execution`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L140) | 发送失败不能记录成已执行指令 | 1 |
| [`test_operator_step_validation`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L156) | 人工加速度阶跃输入范围与有限值检查 | 6 |
| [`test_nominal_verification_deadline_holds`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L161) | 名义指令验证超过截止时间时停止执行 | 1 |
| [`test_global_fov_switch_requires_boolean`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L179) | 全局视场开关只接受布尔值 | 6 |
| [`test_removed_per_method_mode_and_preview_are_rejected`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L186) | 拒绝已删除的分方法模式和预览模式 | 1 |
| [`test_armed_cycle_publishes_json_diagnostic_after_float32_transport`](../../../bearing_only_guidance_sim/test/test_execution_mapping.py#L199) | 解锁状态下，float32 指令传输后仍可发布正确 JSON 诊断 | 6 |

### 真实 Gazebo 采样验收 · `test_gazebo_integration.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_real_sampler`](../../../bearing_only_guidance_sim/test/test_gazebo_integration.py#L23) | 真实采样插件在悬停、直线、圆周、往返和正弦场景下的消息、位置速度、采样时间及错误初始位置检查 | 14 |

### 选定目标与制导生命周期 · `test_guidance_targets.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_selection_and_lifecycle`](../../../bearing_only_guidance_sim/test/test_guidance_targets.py#L45) | 固定点/无人机及三种真值制导的目标选择、激活与退出 | 6 |
| [`test_selected_invalid_and_unselected_ignored`](../../../bearing_only_guidance_sim/test/test_guidance_targets.py#L75) | 选定目标无效时处理故障，非选定目标无效不影响控制 | 6 |
| [`test_moving_target_relative_velocity_and_common_translation`](../../../bearing_only_guidance_sim/test/test_guidance_targets.py#L93) | 移动目标相对速度计算及共同平移不变性 | 1 |
| [`test_target_validation`](../../../bearing_only_guidance_sim/test/test_guidance_targets.py#L121) | 拒绝非法目标选择 | 1 |

### LOS 估计器 · `test_los_estimator.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_decoupling_and_second_frame_nonuniform_initialization`](../../../bearing_only_guidance_sim/test/test_los_estimator.py#L23) | 姿态解耦、非等间隔第二帧初始化及 LOS 导数几何 | 1 |
| [`test_standard_alpha_beta_residual`](../../../bearing_only_guidance_sim/test/test_los_estimator.py#L40) | 标准 alpha-beta 残差更新公式 | 1 |
| [`test_wrap_duplicate_and_publication_does_not_refilter`](../../../bearing_only_guidance_sim/test/test_los_estimator.py#L49) | 角度跨 ±π、重复帧及发布不重复滤波 | 1 |
| [`test_bracket_no_extrapolation_and_future_samples`](../../../bearing_only_guidance_sim/test/test_los_estimator.py#L60) | 姿态须有前后括号，禁止外推，未来观测延后处理 | 1 |
| [`test_previous_fresh_result_while_waiting_and_no_grace`](../../../bearing_only_guidance_sim/test/test_los_estimator.py#L81) | 等待新输入时只允许使用仍新鲜的旧结果，无额外宽限 | 1 |
| [`test_vertical_loss_and_gap_reinitialize_without_reset`](../../../bearing_only_guidance_sim/test/test_los_estimator.py#L89) | 近垂直方向、目标丢失与长间隔后的重新初始化 | 1 |
| [`test_reset_clears_history`](../../../bearing_only_guidance_sim/test/test_los_estimator.py#L106) | 时钟、数据分段、姿态、速度、观测异常后清空历史 | 5 |
| [`test_invalid_angles_and_stale_velocity_are_not_valid`](../../../bearing_only_guidance_sim/test/test_los_estimator.py#L121) | 非法测角和过期速度不得输出有效结果 | 1 |
| [`test_older_duplicate_is_ignored_without_reset`](../../../bearing_only_guidance_sim/test/test_los_estimator.py#L134) | 忽略较旧重复帧，不误触发重置 | 1 |
| [`test_never_received_velocity_times_out_after_startup_wait`](../../../bearing_only_guidance_sim/test/test_los_estimator.py#L143) | 从未收到速度时，启动等待后必须超时 | 1 |
| [`test_filter_config_is_independent_and_strict`](../../../bearing_only_guidance_sim/test/test_los_estimator.py#L153) | 滤波配置独立加载并严格校验 | 1 |
| [`test_configured_rate_bandwidth_with_sinusoidal_observations`](../../../bearing_only_guidance_sim/test/test_los_estimator.py#L164) | 正弦观测验证固定测试配置的角速率滤波带宽 | 3 |

### 纯方位制导与真值隔离 · `test_los_guidance.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_common_acceleration_formula_current_vs_observation_velocity`](../../../bearing_only_guidance_sim/test/test_los_guidance.py#L53) | pursuit/pn_los 加速度公式以及当前速度和观测时速度的区别 | 2 |
| [`test_transient_wait_holds_and_recovers_without_latching`](../../../bearing_only_guidance_sim/test/test_los_guidance.py#L72) | 短暂目标丢失、等待姿态或角速率时保持并自动恢复 | 6 |
| [`test_fault_latches_until_manual_exit`](../../../bearing_only_guidance_sim/test/test_los_guidance.py#L87) | RESET、超时、非法输入锁存，须手动退出才能解除 | 3 |
| [`test_freshness_and_hold_safety`](../../../bearing_only_guidance_sim/test/test_los_guidance.py#L99) | 输入新鲜度及位置保持安全条件 | 6 |
| [`test_pn_nonclosing_keeps_forward_and_whole_vector_limit`](../../../bearing_only_guidance_sim/test/test_los_guidance.py#L117) | 不接近目标时仍保留 PN 前向项，并整体限幅 | 1 |
| [`test_node_subscription_isolation`](../../../bearing_only_guidance_sim/test/test_los_guidance.py#L129) | 节点按制导方法隔离订阅 | 1 |
| [`test_retired_method_message`](../../../bearing_only_guidance_sim/test/test_los_guidance.py#L143) | 退役方法给出明确提示 | 1 |
| [`test_replay_ignores_evaluation_truth`](../../../bearing_only_guidance_sim/test/test_los_guidance.py#L148) | 回放不使用评估真值作为控制输入 | 1 |
| [`test_los_record_invalid_fields_are_json_null`](../../../bearing_only_guidance_sim/test/test_los_guidance.py#L163) | 记录中无效 LOS 字段转成 JSON null | 1 |
| [`test_estimator_node_has_no_truth_subscription`](../../../bearing_only_guidance_sim/test/test_los_guidance.py#L175) | LOS 估计器节点不订阅真值 | 1 |
| [`test_estimator_transport_serializes_invalid_and_valid_results`](../../../bearing_only_guidance_sim/test/test_los_guidance.py#L186) | 有效与无效估计结果均可完成 ROS 消息序列化 | 1 |
| [`test_independent_los_schema_and_initial_comparison_parameters`](../../../bearing_only_guidance_sim/test/test_los_guidance.py#L204) | 独立 LOS 配置结构与初始对比参数 | 1 |
| [`test_heading_reset_latches_active_los_guidance`](../../../bearing_only_guidance_sim/test/test_los_guidance.py#L219) | 活动 LOS 制导遇到航向重置时锁存故障 | 1 |

### 绘图采样转换 · `test_plot_samples.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_local_values_and_microseconds`](../../../bearing_only_guidance_sim/test/test_plot_samples.py#L20) | 位置速度数值及微秒到 ROS 时间戳转换 | 1 |
| [`test_invalid_local`](../../../bearing_only_guidance_sim/test/test_plot_samples.py#L28) | 位置/速度有效标志分别控制输出 | 4 |
| [`test_nan_and_zero_time`](../../../bearing_only_guidance_sim/test/test_plot_samples.py#L34) | NaN 与零采样时间处理 | 1 |
| [`test_quaternion_reordering_only`](../../../bearing_only_guidance_sim/test/test_plot_samples.py#L41) | 四元数仅按消息字段顺序转换，不擅自归一化 | 1 |
| [`test_imu_relative`](../../../bearing_only_guidance_sim/test/test_plot_samples.py#L50) | IMU 相对采样时间、无效标记和时间边界 | 5 |

### Foxglove 绘图探针 · `test_plotting_probe.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_default_and_explicit_seeker_streams`](../../../bearing_only_guidance_sim/test/test_plotting_probe.py#L98) | 通过本地模拟 WebSocket/CDR 服务检查基础及导引头数据流 | 2 |
| [`test_bounded_failure_for_bad_or_silent_bridge`](../../../bearing_only_guidance_sim/test/test_plotting_probe.py#L106) | 握手卡住、静默或关闭连接时在限定时间内失败 | 3 |
| [`test_readiness_accepts_split_http_response`](../../../bearing_only_guidance_sim/test/test_plotting_probe.py#L113) | HTTP 握手响应分段到达时仍可识别就绪 | 1 |

### 真值 PN 几何与状态机 · `test_pn_guidance.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_rates_and_reconstruction`](../../../bearing_only_guidance_sim/test/test_pn_guidance.py#L22) | LOS 角速率解析值、有限差分及方向重建 | 5 |
| [`test_signs_vertical_and_acceleration`](../../../bearing_only_guidance_sim/test/test_pn_guidance.py#L40) | 轴向符号、垂直场景与加速度 | 1 |
| [`test_manual_gate_nan_preview_and_crossing`](../../../bearing_only_guidance_sim/test/test_pn_guidance.py#L88) | 人工 Offboard 门控、NaN 预览字段与穿越处理 | 1 |
| [`test_fault_latch`](../../../bearing_only_guidance_sim/test/test_pn_guidance.py#L114) | 陈旧、时钟、epoch、run、采样时间和无效真值故障锁存 | 6 |
| [`test_future_sample_deferred`](../../../bearing_only_guidance_sim/test/test_pn_guidance.py#L134) | 未来样本延迟使用 | 1 |
| [`test_vertical_holds_heading`](../../../bearing_only_guidance_sim/test/test_pn_guidance.py#L145) | 垂直 LOS 时保持航向 | 1 |
| [`test_integrated_pn_layout`](../../../bearing_only_guidance_sim/test/test_pn_guidance.py#L154) | PN 相关 PlotJuggler 布局绑定 | 1 |

### 在线固定前向 PN · `test_pn_legacy.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| `test_historical_analytic_outputs`（历史引用 `../../bearing_only_guidance_sim/test/test_pn_legacy.py#L23`：当前仓库不存在） | 固定前向 PN 解析输出与整体缩放限幅 | 5 |
| `test_active_paths_never_call_new_formula`（历史引用 `../../bearing_only_guidance_sim/test/test_pn_legacy.py#L32`：当前仓库不存在） | 开启或关闭视场约束时均不调用停用的新分配公式 | 2 |
| `test_legacy_yaml_validation`（历史引用 `../../bearing_only_guidance_sim/test/test_pn_legacy.py#L60`：当前仓库不存在） | 旧版 PN 参数拒绝零值、非法类型、非有限值和越界上限 | 6 |
| `test_online_diagnostics_and_first_offboard_cycle`（历史引用 `../../bearing_only_guidance_sim/test/test_pn_legacy.py#L69`：当前仓库不存在） | 第一个 Offboard 周期的诊断、加速度心跳与发布确认 | 2 |

### 可选择 PN 律 · `test_pn_allocation.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_dispatch_matches_selected_law`](../../../bearing_only_guidance_sim/test/test_pn_allocation.py#L26) | legacy/allocated 分派与非法律拒绝 | 1 |
| [`test_lateral_priority_retains_lateral_and_fills_forward`](../../../bearing_only_guidance_sim/test/test_pn_allocation.py#L40) | 侧向不被前向请求缩放，前向取剩余额度 | 1 |
| [`test_startup_reserve_floors_forward`](../../../bearing_only_guidance_sim/test/test_pn_allocation.py#L51) | 低速起步预留前向额度 | 1 |
| [`test_nonpositive_closing_zeroes_lateral_and_keeps_forward`](../../../bearing_only_guidance_sim/test/test_pn_allocation.py#L59) | `Vc<=0` 关闭侧向但保留正向需求 | 1 |
| [`test_lateral_demand_can_consume_full_budget`](../../../bearing_only_guidance_sim/test/test_pn_allocation.py#L67) | 侧向可占满球形容额度 | 1 |
| [`test_small_radial_rate_is_projected_and_reported`](../../../bearing_only_guidance_sim/test/test_pn_allocation.py#L75) | 小径向残差投影并记录 `rate_radial` | 1 |
| [`test_gross_radial_rate_is_rejected`](../../../bearing_only_guidance_sim/test/test_pn_allocation.py#L84) | 粗大非正交按输入故障拒绝 | 1 |
| [`test_non_unit_los_is_rejected`](../../../bearing_only_guidance_sim/test/test_pn_allocation.py#L91) | 非单位 LOS 拒绝 | 1 |
| [`test_allocation_diagnostics_are_json_safe`](../../../bearing_only_guidance_sim/test/test_pn_allocation.py#L98) | 诊断键与 JSON 序列化 | 1 |
| [`test_nominal_dispatches_both_pn_methods`](../../../bearing_only_guidance_sim/test/test_pn_allocation.py#L107) | pn_truth/pn_los 共用分派 | 1 |
| [`test_guidance_node_reports_allocated_law`](../../../bearing_only_guidance_sim/test/test_pn_allocation.py#L116) | 节点 `pn_law`、formula 与 null saturation_ratio | 1 |
| [`test_load_limits_defaults_and_rejects_bad_law`](../../../bearing_only_guidance_sim/test/test_pn_allocation.py#L133) | 默认 legacy、非法律拒绝、旧配置兼容 | 1 |
| [`test_replay_reproduces_recorded_legacy_nominal`](../../../bearing_only_guidance_sim/test/test_pn_allocation.py#L151) | 回放复现记录名义指令并区分两律 | 1 |

### PX4 终端与退出 · `test_px4_terminal.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_controlling_terminal_restored`](../../../bearing_only_guidance_sim/test/test_px4_terminal.py#L20) | 重复 20 次验证控制终端恢复及 shell 复用 | 20 |
| [`test_early_exit_preserves_code`](../../../bearing_only_guidance_sim/test/test_px4_terminal.py#L70) | 子进程提前退出时保留返回码 | 1 |
| [`test_cleanup_failure_still_restores_terminal`](../../../bearing_only_guidance_sim/test/test_px4_terminal.py#L76) | 清理失败仍恢复终端 | 1 |
| [`test_shutdown_faults_with_controlling_terminal`](../../../bearing_only_guidance_sim/test/test_px4_terminal.py#L87) | 初始化、终止、重复退出、后代进程、忽略信号、输出关闭/阻塞和恢复错误等故障注入 | 8 |

### 运行健康与进程清理 · `test_runtime.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_imu_health_requires_timestamp_progress_and_allows_reset`](../../../bearing_only_guidance_sim/test/test_runtime.py#L26) | IMU 健康依赖时间戳推进，允许时间重置 | 1 |
| [`test_imu_health_timeout_distinguishes_stall_from_interruption`](../../../bearing_only_guidance_sim/test/test_runtime.py#L32) | 区分 IMU 停滞与中断 | 1 |
| [`test_running_session_reports_stale_world_stats_not_init_timeout`](../../../bearing_only_guidance_sim/test/test_runtime.py#L39) | 运行阶段 world stats 过期不能误报初始化超时 | 1 |
| [`test_reset_detection_uses_world_time_when_ros_clock_stops`](../../../bearing_only_guidance_sim/test/test_runtime.py#L48) | ROS 时钟停止时仍用 world 时间检测重置 | 1 |
| [`test_running_session_reports_component_loss_without_startup_timeout`](../../../bearing_only_guidance_sim/test/test_runtime.py#L54) | 运行阶段组件丢失不能误报启动超时 | 1 |
| [`test_rotations_and_quaternion_sign`](../../../bearing_only_guidance_sim/test/test_runtime.py#L61) | 旋转及四元数正负号等价 | 3 |
| [`test_synthetic_seeker_rejects_zero_geometry`](../../../bearing_only_guidance_sim/test/test_runtime.py#L76) | 合成导引头拒绝零距离几何 | 1 |
| [`test_cleanup_kills_sigterm_ignoring_group`](../../../bearing_only_guidance_sim/test/test_runtime.py#L91) | 实际进程组忽略 SIGTERM 时仍被清理 | 1 |
| [`test_independent_time_progress`](../../../bearing_only_guidance_sim/test/test_runtime.py#L113) | clock 与 truth 的时间推进分别监控 | 3 |
| [`test_duplicate_timestamps_never_refresh_progress`](../../../bearing_only_guidance_sim/test/test_runtime.py#L125) | 重复时间戳不能刷新进度 | 1 |

### 真值坐标、EKF 原点与公共目标接口 · `test_sim_truth.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_origin_uses_truth_at_ekf_reference_after_spawn_drop`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L42) | 出生下落后，采用 EKF 参考时刻真值作为原点 | 1 |
| [`test_delayed_dds_reference_uses_raw_ref_timestamp_and_truth_interpolation`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L65) | DDS 参考延迟时使用原始参考时间并插值真值 | 1 |
| [`test_origin_and_pending_reference_are_cleared_on_new_segment`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L76) | run/epoch 切换清除原点及等待中的参考 | 2 |
| [`test_missing_reference_history_is_rejected_without_first_sample_fallback`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L88) | 参考历史缺失时拒绝，不能回退到首样本 | 1 |
| [`test_large_truth_gap_at_reference_is_rejected`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L95) | 参考时刻真值间隔过大时拒绝 | 1 |
| [`test_changed_ekf_reference_disables_old_compensation`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L103) | EKF 参考改变时停用旧补偿 | 1 |
| [`test_wait_for_future_truth_and_ignore_invalid_reference`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L112) | 等待未来真值并忽略非法参考 | 1 |
| [`test_pj_uses_compensated_positions_and_world_velocities`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L123) | 绘图使用补偿位置和世界速度 | 1 |
| [`test_ned_to_enu`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L136) | NED 到 ENU 变换 | 1 |
| [`test_enu_to_ned_position_and_velocity`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L141) | ENU 位置速度到 NED 变换 | 1 |
| [`test_gazebo_orientation_becomes_frd_to_ned`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L146) | Gazebo 姿态转换为 FRD 到 NED 姿态 | 1 |
| [`test_hover_velocity`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L154) | 悬停速度 | 1 |
| [`test_line_velocity_reverses`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L159) | 往返直线速度反向 | 1 |
| [`test_circle_tangent`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L168) | 圆周切向速度 | 1 |
| [`test_only_selected_target_loss_stops_target_monitoring`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L176) | 仅选定目标丢失才停止目标监控 | 1 |
| [`test_selected_target_uses_world_snapshot_and_stops_when_invalid`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L209) | 选定目标取自世界快照，无效时停止输出 | 2 |
| [`test_layout_target_bindings_do_not_depend_on_target_model_name`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L248) | 布局绑定不依赖目标模型名称 | 1 |
| [`test_selected_target_topics_over_ros`](../../../bearing_only_guidance_sim/test/test_sim_truth.py#L274) | 真实 ROS 收发验证选定目标公共话题 | 2 |

### 单目标场景组合 · `test_single_target.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_scenario`](../../../bearing_only_guidance_sim/test/test_single_target.py#L17) | 两种速度、两种轨迹及两种偏移的八个组合，检查初始点、速度与轨迹 | 8 |
| [`test_point_ignores_overrides`](../../../bearing_only_guidance_sim/test/test_single_target.py#L43) | 固定点目标忽略无人机运动覆盖参数 | 1 |
| [`test_invalid_overrides`](../../../bearing_only_guidance_sim/test/test_single_target.py#L52) | 拒绝非法目标、速度、路径和偏移覆盖 | 5 |

### 完整 PX4 SITL 验收 · `test_sitl_acceptance.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_single_target_session`](../../../bearing_only_guidance_sim/test/test_sitl_acceptance.py#L17) | 固定点/无人机场景的完整启动、Ctrl+C 或目标删除退出 | 4 |
| [`test_guidance_session`](../../../bearing_only_guidance_sim/test/test_sitl_acceptance.py#L119) | 五种制导、视场开关及三类目标场景的未解锁会话验收 | 30 |
| [`test_terminal_shutdown`](../../../bearing_only_guidance_sim/test/test_sitl_acceptance.py#L252) | 相机开关及启动/就绪/暂停阶段的终端退出 | 6 |
| [`test_interface_tool_unarmed_and_mapping_monitor`](../../../bearing_only_guidance_sim/test/test_sitl_acceptance.py#L341) | 未解锁接口测试工具及 PX4 映射监控 | 1 |
| [`test_los_estimator_exit_policy`](../../../bearing_only_guidance_sim/test/test_sitl_acceptance.py#L404) | LOS 估计器退出时，必需/可降级策略分别生效 | 2 |

### 启动预检与会话退出 · `test_startup.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_preflight_serializes_real_messages`](../../../bearing_only_guidance_sim/test/test_startup.py#L24) | 真实消息类型支持、序列化、环境及预检日志 | 1 |
| [`test_stale_shell_is_actionable`](../../../bearing_only_guidance_sim/test/test_startup.py#L45) | 未 source 正确工作区时给出可操作提示 | 1 |
| [`test_python_messages_without_native_type_support`](../../../bearing_only_guidance_sim/test/test_startup.py#L54) | 只有 Python 消息而缺少本地类型支持时失败 | 1 |
| [`test_missing_sampler_uses_temporary_prefix`](../../../bearing_only_guidance_sim/test/test_startup.py#L69) | 缺少 Gazebo 采样库时失败 | 1 |
| [`test_preflight_has_wall_timeout`](../../../bearing_only_guidance_sim/test/test_startup.py#L76) | 预检具有墙钟超时 | 1 |
| [`test_first_failure_survives_shutdown_cascade`](../../../bearing_only_guidance_sim/test/test_startup.py#L82) | 退出级联中保留第一个故障 | 1 |
| [`test_normal_shutdown_has_no_failure`](../../../bearing_only_guidance_sim/test/test_startup.py#L92) | 正常关闭无故障 | 1 |
| [`test_launch_rejects_stale_shell_before_starting_components`](../../../bearing_only_guidance_sim/test/test_startup.py#L99) | 启动阶段拒绝陈旧环境，组件启动前失败并保存报告 | 1 |
| [`test_shutdown_records_crashes_and_all_exits`](../../../bearing_only_guidance_sim/test/test_startup.py#L126) | 记录所有组件退出及关闭期间崩溃 | 1 |
| [`test_runtime_failure_survives_shutdown_crash`](../../../bearing_only_guidance_sim/test/test_startup.py#L138) | 运行故障不被随后关闭崩溃覆盖 | 1 |
| [`test_shutdown_summary_keeps_crashes_abnormal`](../../../bearing_only_guidance_sim/test/test_startup.py#L151) | 关闭摘要不能把桥接崩溃记成干净退出 | 1 |

### 视场约束、可行性筛选与位置保持 · `test_static_constraints.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_camera_parameter_chain`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L32) | 安装角、分辨率、视场到投影的参数链 | 12 |
| [`test_reject_camera_config`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L66) | 拒绝非法相机配置 | 15 |
| [`test_mapping_matches_px4_unsaturated_analytic`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L75) | PX4 未饱和映射与独立解析值一致 | 1 |
| [`test_nominal_formulas_and_vertical`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L91) | 追踪和平行接近名义公式及垂直场景 | 1 |
| [`test_feasible_passthrough_and_filter_without_centering`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L99) | 可行指令直接通过，筛选不额外强制居中 | 1 |
| [`test_infeasible_speed_and_solver_exception_revalidate`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L115) | 速度不可行或求解器异常后的重新验证 | 1 |
| [`test_late_or_false_solver_success_rejected`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L133) | 拒绝超时或虚假成功的求解结果 | 1 |
| [`test_unarmed_preview_and_acceleration_only_gate`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L149) | 未解锁只预览，加速度方法门控 | 6 |
| [`test_seeker_reports_margin_and_backside`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L169) | 导引头裕量与背面目标 | 1 |
| [`test_exact_image_boundaries_and_margins`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L181) | 图像精确边界与裕量 | 1 |
| [`test_current_speed_boundary_and_change_limits`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L194) | 当前速度边界及动态限制变化 | 1 |
| [`test_truth_state_future_deferral_is_synchronous_and_unarmed_offboard`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L206) | 真值未来样本同步延后，未解锁 Offboard 不执行 | 1 |
| [`test_nonfinite_command_never_transmitted`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L225) | 非有限指令永不发送 | 2 |
| [`test_tracking_hold_resume_fixed_px4_position`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L232) | 跟踪、固定 PX4 位置保持及恢复 | 3 |
| [`test_waiting_first_visibility_and_failed_filter_retry`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L279) | 首次可见性等待与筛选失败重试 | 1 |
| [`test_execution_intervals_repeat_and_gap`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L297) | 执行间隔、重复周期与时间间隙 | 1 |
| [`test_hold_input_faults`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L314) | 保持状态的真值/位置过期、无效位置和 NaN 航向故障 | 4 |
| [`test_next_speed_envelope_and_preview_not_execution`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L330) | 下一周期速度包络及预览不算执行 | 1 |
| [`test_diagnostic_serialization_failure_does_not_stop_control`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L340) | 诊断序列化失败不能停止控制发布 | 1 |
| [`test_visible_image_edge_does_not_require_margin_or_hover`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L364) | 可见图像边缘不额外要求裕量或悬停 | 1 |
| [`test_hold_local_age_limit_and_disarm_history`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L377) | 保持位置时效边界和解除武装历史 | 1 |
| [`test_truth_freshness_100_ms_without_publication_gap`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L394) | 100 ms 真值新鲜度与连续发布 | 1 |
| [`test_disabled_constraints_bypass_all_checks_and_preserve_execution`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L408) | 关闭约束时绕过筛选，并保留执行语义 | 3 |
| [`test_switch_preserves_input_faults_and_manual_lifecycle`](../../../bearing_only_guidance_sim/test/test_static_constraints.py#L470) | 约束开关不改变非法输入故障及人工模式生命周期 | 18 |

### 目标 YAML 配置 · `test_target_config.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_external_file_and_modes`](../../../bearing_only_guidance_sim/test/test_target_config.py#L17) | 外部文件及悬停/直线/圆周模式加载 | 3 |
| [`test_invalid_config`](../../../bearing_only_guidance_sim/test/test_target_config.py#L49) | 必填字段、有限值、方向、速度和运动参数校验 | 10 |
| [`test_missing_or_malformed_file`](../../../bearing_only_guidance_sim/test/test_target_config.py#L58) | 缺失或畸形文件报错 | 1 |
| [`test_legacy_fixture`](../../../bearing_only_guidance_sim/test/test_target_config.py#L69) | 旧目标配置兼容及覆盖参数处理 | 6 |
| [`test_invalid_scenario`](../../../bearing_only_guidance_sim/test/test_target_config.py#L85) | 波长、振幅、偏移等场景参数校验 | 4 |

### 目标轨迹 · `test_target_drone_trajectory.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_sine_retraces_curve_at_constant_speed`](../../../bearing_only_guidance_sim/test/test_target_drone_trajectory.py#L19) | 正弦路径按恒定速度往返 | 4 |
| [`test_straight_reflects_at_symmetric_endpoints`](../../../bearing_only_guidance_sim/test/test_target_drone_trajectory.py#L57) | 直线路径在对称端点反射 | 10 |
| [`test_straight_rejects_invalid_extent`](../../../bearing_only_guidance_sim/test/test_target_drone_trajectory.py#L64) | 拒绝非法直线范围 | 4 |
| [`test_hover`](../../../bearing_only_guidance_sim/test/test_target_drone_trajectory.py#L69) | 悬停位置 | 1 |
| [`test_line_reverses_at_endpoint`](../../../bearing_only_guidance_sim/test/test_target_drone_trajectory.py#L73) | 直线端点反向 | 1 |
| [`test_line_custom_direction_and_period`](../../../bearing_only_guidance_sim/test/test_target_drone_trajectory.py#L85) | 自定义直线方向和周期 | 1 |
| [`test_line_keeps_repeating_after_first_round_trip`](../../../bearing_only_guidance_sim/test/test_target_drone_trajectory.py#L94) | 多轮直线往返持续运行 | 1 |
| [`test_circle_counterclockwise_and_heading`](../../../bearing_only_guidance_sim/test/test_target_drone_trajectory.py#L104) | 逆时针圆周及切向航向 | 1 |
| [`test_circle_keeps_repeating_after_first_lap`](../../../bearing_only_guidance_sim/test/test_target_drone_trajectory.py#L113) | 多圈圆周持续运行 | 1 |
| [`test_invalid_speed`](../../../bearing_only_guidance_sim/test/test_target_drone_trajectory.py#L124) | 拒绝非法运动速度 | 2 |

### 机型、性能及首次接近评估 · `test_vehicle_performance.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_equivalent_model_detaches_upstream`](../../../bearing_only_guidance_sim/test/test_vehicle_performance.py#L13) | 等效性能模型与上游模型分离 | 1 |
| [`test_first_pass_ignores_later_pursuit`](../../../bearing_only_guidance_sim/test/test_vehicle_performance.py#L34) | 首次接近统计忽略后续追逐 | 1 |
| [`test_camera_overlay_retains_camera_and_inertial`](../../../bearing_only_guidance_sim/test/test_vehicle_performance.py#L46) | 相机覆盖仍保留相机与惯性 | 1 |
| [`test_no_first_approach_when_already_receding`](../../../bearing_only_guidance_sim/test/test_vehicle_performance.py#L62) | 初始即远离时不伪造首次接近 | 1 |
| [`test_custom_airframe_mass_com_inertia_and_allocation`](../../../bearing_only_guidance_sim/test/test_vehicle_performance.py#L69) | 自定义机体质量、质心、惯性和电机分配 | 1 |
| [`test_custom_allocation_survives_px4_weak_axis_filter`](../../../bearing_only_guidance_sim/test/test_vehicle_performance.py#L190) | 分配矩阵通过 PX4 弱轴过滤后仍保留控制能力 | 1 |
| [`test_guidance_uses_vehicle_limits_and_preserves_resolved_file`](../../../bearing_only_guidance_sim/test/test_vehicle_performance.py#L220) | 制导使用机型限制并保留解析配置文件 | 1 |

### 测角几何与姿态插值 · `test_velocity_guidance.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_geometry_roundtrip`](../../../bearing_only_guidance_sim/test/test_velocity_guidance.py#L14) | 多方向、多姿态的测角与 LOS 往返 | 21 |
| [`test_slerp_sign_and_limits`](../../../bearing_only_guidance_sim/test/test_velocity_guidance.py#L20) | SLERP 四元数符号、时间边界、插值间隔和缓存 | 1 |
| [`test_seeker_invalid_geometry_and_provenance`](../../../bearing_only_guidance_sim/test/test_velocity_guidance.py#L34) | 导引头无效几何、时间戳及 run/epoch 来源信息 | 1 |

### Gazebo 世界插件加载 · `test_world_system_loader.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_wait_for_initialized_world_even_when_service_is_already_visible`](../../../bearing_only_guidance_sim/test/test_world_system_loader.py#L12) | 服务已可见但世界尚未初始化时仍等待统计推进 | 1 |
| [`test_uninitialized_world_times_out_without_submitting_plugin`](../../../bearing_only_guidance_sim/test/test_world_system_loader.py#L43) | 世界未初始化时超时且不提交插件 | 1 |
| [`test_attachment_failure_is_single_request`](../../../bearing_only_guidance_sim/test/test_world_system_loader.py#L59) | 插件请求超时或被拒时只发送一次请求 | 2 |
| [`test_plugin_xml_release_gate_is_explicit`](../../../bearing_only_guidance_sim/test/test_world_system_loader.py#L77) | 世界插件 XML 显式写入 release gate | 1 |


### 用户配置生效与飞行快照 · `test_configuration_contract.py`

| 测试函数 | 检查内容 | 用例数 |
|---|---|---:|
| [`test_current_user_configuration_propagates`](../../../bearing_only_guidance_sim/test/test_configuration_contract.py#L22) | 当前用户 YAML 到制导、相机、滤波和目标配置的实际传递及解析文件往返 | 1 |
| [`test_alternative_tuning_is_consumed`](../../../bearing_only_guidance_sim/test/test_configuration_contract.py#L57) | 两组替代增益与安装角被消费，不固定用户默认值 | 2 |
| [`test_trial_snapshot_preserves_actual_session_parameters`](../../../bearing_only_guidance_sim/test/test_configuration_contract.py#L72) | 实际解析配置副本、哈希、源文件后续变化不污染副本、缺少滤波配置时标记不完整 | 1 |

## 手动验证和探针（不计入上述用例数）

这些脚本不由默认 pytest 自动收集，不能把“文件存在”当作“已完成验收”。

| 脚本 | 用途与执行影响 |
|---|---|
| `manual_camera_bridge_shutdown.py` | 通过 gdb 重现相机桥接依赖退出问题，需会话配置及输出目录。 |
| `manual_imu_timestamp_reset.py` | 发布合成 IMU 数据并注入时间倒退，用于验证重置处理。 |
| `manual_los_flight.py` | 隔离 SITL 飞行脚本，会解锁、起飞、进入 Offboard 并请求降落；可移动目标验证失锁恢复。与默认未解锁验收不同。 |
| `manual_plot_sample_delay.py` | 隔离 ROS 域，延迟原始消息 250 ms，检查仍保留采样时间。 |
| `manual_plot_sample_time.py` | 针对静止运行中的 SITL 检查时钟域、频率和暂停，包含仿真控制。 |
| `manual_world_target_removal.py` | 启用 SITL 验收中的目标删除分支。 |
| `probe_camera.py` | 只读测量相机在墙钟/仿真时间下的到达情况，输出 JSON。 |
| `probe_plotting_streams.py` | 只读检查真实 Foxglove WebSocket/CDR 话题兼容性和数据流。 |
| `probe_topic_rates.py` | 只读测量项目/PX4 话题频率，使用原始 CDR 回调。 |
| `fixtures/legacy_targets.yaml` | 旧版目标配置测试输入，不是独立可执行测试。 |

## 如何运行与核对

以下从工作区根目录 `/home/lazzzy/Projects/ros2_ws` 执行，沿用项目现有 ROS Python 工具链。

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash

# 只列出用例，不启动验收或执行断言。
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest --collect-only -q -p no:cacheprovider src/bearing_only_guidance/bearing_only_guidance_sim/test

# 默认测试；显式验收开关未设置时，相关用例自动跳过。
python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test

# 单文件 / 单函数（可选，按需要选择）。
python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_los_estimator.py
python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_pn_legacy.py::test_historical_analytic_outputs

# ament/colcon 注册的整包检查。
colcon test --packages-select bearing_only_guidance_sim
colcon test-result --verbose
```

显式验收需先按[仿真包 README](../../../bearing_only_guidance_sim/README.md)构建并安装最新源码，再加载 `install/setup.bash`；需要 PX4、Gazebo、插件和相关依赖。选择需要的命令执行：

```bash
GUIDANCE_GZ_TEST=1 python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_gazebo_integration.py
GUIDANCE_SITL_TEST=1 python3 -m pytest -q -s src/bearing_only_guidance/bearing_only_guidance_sim/test/test_sitl_acceptance.py
GUIDANCE_CAMERA_IMAGE_TEST=1 python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_camera_up.py -k rendered_marker
```

### 调参 campaign 与前视验证 · 新增测试

| 测试文件 | 检查内容 |
|---|---|
| `test_vehicle_bounds.py` | 质量/推力/阻力/倾角/角加速度边界与预检警告 |
| `test_tuning_campaign.py` | manifest、70/30 损失、baseline 尺度、invalid/no-crossing、单变量 diff、CI 判决、工具哈希 |
| `test_camera_up.py::test_forward_validation_camera_is_forward` | 前视验证相机 tilt=90、视场与默认一致 |
| `test_world_system_loader.py::test_plugin_xml_release_gate_is_explicit` | release gate XML 显式 true/false |

## 覆盖边界与后续维护

这些测试主要保护公式、输入合法性、时间/坐标约定、模式门控、故障锁存及接口传输。它们不能单独证明真实无人机飞行安全、闭环稳定性、拦截成功率、真实视觉识别质量或遮挡鲁棒性。完整 SITL 测试与数学测试的结论也应分别解读。

精简后仍保留少量布局、旧配置迁移及参数契约检查，因此“已经精简”不代表所有默认值断言都已消除。后续删除时以是否仍保护当前功能为依据；失败项先区分实际缺陷、旧断言和环境/安装不同步，再决定修复或移除。新增或删除测试后同步更新本清单及 `CMakeLists.txt` 注册项；本表用例数是本次收集快照。

`test_pursuit_configuration.py` 覆盖 pursuit 独立输入源选择、共享参数、严格布尔校验、旧名称及双份配置拒绝、缺失 LOS 变化率/观测时刻速度时的追踪和公共限幅。`test_los_guidance.py` 对 PN/pursuit 两种输入源检查控制订阅隔离，并覆盖失视保持及恢复。
