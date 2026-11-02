# 机体性能固定基线

`2026-10-29-custom-drone.yaml` 原样迁自 `docs/verification/2026-10-29-pn-tuning/config-baseline/custom_drone.yaml`，用于 `test_support_configuration_only_adds_contact_geometry`。

该夹具保留添加接地支撑前的固定配置，不能改为读取当前配置，也不能随调参自动更新。测试仍严格检查当前配置只增加指定接触几何；单位、坐标系和物理量含义保留在 YAML 原注释中。

SHA-256：`09471f31913017832951aebeccf40340d2331115990b6640cde45e6a57803cbe`。
