# 正四面体机器人的机械几何分析

Milestone 0 的仓库与模型审计见 [current_status.md](current_status.md)，模块和数据流见 [architecture_plan.md](architecture_plan.md)，假设与工程限制见 [risk_register.md](risk_register.md)。运动学基线见 [geometry_baseline.md](geometry_baseline.md)。CF12-6 的早期安装布局与备选驱动见 [舵机与机械方案](cf12_6_mechanical_design.md) 和 [CF12-6 单腿样机](cf12_6_prototype.md)。当前电机选型与带载验收见 [R5 单腿 Yaw 工装](yaw_bench_r5.md)，四腿干涉和质量分配见 [R6 四腿装配](four_leg_integration_r6.md)，承载路径和连续转动供电见 [R7 骨架与滑环](chassis_power_r7.md)，轴承与电池布置见 [R8 Pitch 支承与电池](pitch_bearings_battery_r8.md)，短轴传扭与防脱见 [R9 Pitch 传扭与装配](pitch_retention_r9.md)。

Pitch 舵盘的传扭连接、中心螺钉与可拆式轴承压盖见 [R10 Pitch 接口](pitch_interfaces_r10.md)。Yaw 空心主轴、止转接口和 Pitch 主动轮减重见 [R11 驱动减重](drive_lightening_r11.md)。Yaw 轴承及齿圈定位见 [R12 轴向保持](yaw_retention_r12.md)，滑环固定和线束走向见 [R13 滑环与线束](slip_ring_mount_r13.md)。

单腿台架总装、首件清单与带载验收见 [R14 双轴台架](dual_axis_bench_r14.md)。CF12-6 插头占位、滑环分路和台架实测记录见 [R15 Pitch 舵机端接](pitch_harness_r15.md)。线束在四腿整机中的连续转动间隙、分件位置和质量见 [R16 四腿装配](harness_clearance_r16.md)。空心主轴输出角测量见 [R17 Yaw 编码器](yaw_encoder_r17.md)。

机械验收优先核对正四面体四腿构型、原关节中心、连续 Yaw、Pitch ±120° 和足端对接包络。300 g 用作质量预算与载荷对照。质量允许随支承、安装和走线设计浮动，首件称重后以实际总质量、质心和落脚工况更新带载验证。

实体足端试件、对接面与回折干涉检查见 [R18 足端对接基准](foot_datum_r18.md)。首件以每个输出轴 ±0.50° 的跟踪误差和每个零件 0.10 mm 的外偏量校核整机回折，测量方法和记录表生成命令见 [首件同步误差与装配偏差](foot_datum_r18.md#首件同步误差与装配偏差)。

从 `swarm-bots` 根目录执行。已有环境可使用 `uv sync --locked --inexact --extra plot` 补齐绘图依赖。新环境加 `--extra dev` 以运行 pytest。在 Linux 上使用 `.venv/bin/python`。仅生成数值结果时，可给 `workspace` 与 `collision` 传入 `--no-plots`。Windows 迁移、CAD 依赖以及最新任务入口见 [Windows 交接说明](windows_handoff.md)。

```bash
.venv/bin/python -m swarmbots.design_analysis.cli inspect \
  --output runs/mechanical_design_300g/inspect

.venv/bin/python -m swarmbots.design_analysis.cli generate \
  --output runs/mechanical_design_300g/generate

.venv/bin/python -m swarmbots.design_analysis.cli workspace \
  --grid 33 --seed 42 --output runs/mechanical_design_300g/workspace

.venv/bin/python -m swarmbots.design_analysis.cli collision \
  --samples 2048 --seed 42 --output runs/mechanical_design_300g/collision

.venv/bin/python -m swarmbots.design_analysis.cli dock \
  --poses docs/mechanical_design/docking_cases.json --ports 1 1 \
  --output runs/mechanical_design_300g/dock
```

默认配置为 `configs/robots/tetrahedral.toml`，生成名义总质量为 0.300 kg 的模型。直接指定 `--urdf` 时使用该文件自身的质量。用 `--config` 指定候选 TOML；模板路径相对于该 TOML 解析。也可用 `--urdf` 直接分析已有同拓扑 URDF。每个运行目录包含实际输入的 `robot.urdf`、`manifest.json` 与 `summary.json`。对不同候选使用不同输出目录，并使用相同的采样设置。分析报告不需要 GPU、viewer 或运行训练任务。

## 参数变更

在候选 TOML 中使用 `[mechanical_analysis.parameters]`。支持：

- `body_radius_m`、`upper_length_m`、`lower_length_m`、`upper_radius_m`、`lower_radius_m`、`dock_offset_m`。
- `yaw_axis`、`pitch_axis`（三个分量）及 `pitch_limits_rad`（递增的两个端点）。Yaw 为连续关节。
- `body_mass_kg`、`upper_structure_mass_kg`、`lower_structure_mass_kg`、`motor_mass_kg`。腿部结构质量按单段计，关节点质量按单个关节计。指定 `target_mass_kg` 时，先应用部件覆盖，再等比例归一化质量及惯量。

例如加入 `lower_radius_m = 0.009` 后，生成器更新下段圆柱的视觉、碰撞尺寸和惯量，保持默认名义总质量。电池、控制器和连接器实体参数可在 `[mechanical_analysis.assumptions]` 中记录来源和状态。其质量和几何应在具备分配方案后录入模型。现有训练示例直接使用原有配置字段。若在训练里加载生成的 URDF，应显式配置 URDF 路径、单位缩放和 `use_urdf_mass = true`，并移除直径覆盖。

## 数据与测试

`forward(robot, angles, root)` 支持 `(..., 8)` 弧度角数组，顺序为 Leg 1–4 的 Yaw、Pitch。根位姿用米与 wxyz 四元数。工作空间 CSV 保存旋转矩阵、Jacobian 的两个位置奇异值及有符号间距。碰撞 CSV 分别保存逐构型结果与各干涉对的统计，`representative_collisions/worst_by_pair.json` 保留每对最深穿透的关节角及端口位置。

`dock` 的 JSON 输入给出一个或多个 A/B 基座位姿，可选 `angles_rad` 为两行八列的参考关节角。参与腿以参考姿态作为搜索初值，其余腿维持参考角。未提供时使用零位，若零位超限则取最近的限位。姿态集合的比例仅适用于该集合与搜索预算。

```bash
env -u PYTHONPATH PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  PYTHONDONTWRITEBYTECODE=1 .venv/bin/python -m pytest \
  -p no:cacheprovider -q -m 'not cuda' tests/design_analysis tests/custom_robot
```
