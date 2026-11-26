
# Codex 开发任务：模块化机器人机械设计评估与优化工具链

## 0. 角色与执行要求

你是一名机器人机械系统设计工程师、机器人动力学专家和科研软件工程师。

熟悉：

- 机器人机械结构设计。
- URDF / MJCF / CAD。
- 正运动学和 Jacobian。
- 多刚体动力学。
- 接触与碰撞检测。
- 关节执行器与传动机构设计。
- 机器人连接器力学。
- MuJoCo / MuJoCo Warp。
- Python 科学计算。
- 多目标优化。
- 强化学习与机器人控制。
- 机械设计自动化工具开发。

当前本地仓库已经具有一定的机器人模型和强化学习研究基础。

请阅读项目中的 `GOAL.md`，理解完整研究目标。

**本次任务要求你直接推进项目开发。**

不要停留在提出设计建议或简单编写分析文档的阶段。

你需要：

1. 检查本地仓库。
2. 识别已经实现的功能。
3. 确定当前缺少的机械设计分析能力。
4. 制定合理的软件架构。
5. 编写实际代码。
6. 运行测试。
7. 修复发现的问题。
8. 生成真实分析结果。
9. 编写使用文档。
10. 汇报下一阶段需要的工程数据。

项目开发应以当前实际代码和机器人模型为准，不要假设此前讨论的所有功能都已经实现。

---

# 1. 第一阶段：完整检查当前项目

## 1.1 检查仓库

首先执行：

```bash
pwd
git status --short
git log -1 --oneline
```

检查：

- 仓库当前版本。
- 工作区是否存在未提交修改。
- 现有目录结构。
- 项目运行环境。
- Python依赖管理方式。
- 已有机器人模型。
- 已有仿真代码。
- 已有测试。
- 已有开发文档。

不得覆盖用户现有修改。

如果项目已经存在参数化URDF生成器、机器人配置或动力学分析工具，优先检查、测试、复用和完善，不要重复实现。

重点查找：

```text
configs/robots/
assets/robots/
swarmbots/
design_optimization/
scripts/
tests/
docs/
```

上述目录只是可能的位置，以实际仓库为准。

## 1.2 检查机器人模型

定位：

```text
tetrahedral_4leg_20cm_2cm_700g.urdf
```

该文件是当前概念几何的源模板，原始质量为 700 g。默认机械分析按配置生成约 300 g 的名义模型，并校验生成模型和源模板的质量。

如果本地找不到此文件，检查项目是否已经使用其他路径存放该模型。

不得擅自使用旧版：

```text
tetrahedral_4leg_continuous_yaw_pitch_120deg.urdf
```

替代最新模型。

对于默认生成的机械分析 URDF，预期如下。

```text
Robot Links: 13

Active Joints: 8
Continuous Yaw Joints: 4
Limited Pitch Joints: 4

Fixed Docking Joints: 4

Nominal mass: 0.300 kg

Body Radius: 0.02575 m

Upper Leg Length: 0.0206 m
Lower Leg Length: 0.0515 m

Pitch Joint Limit:
[-2.094395102393195, 2.094395102393195] rad
```

这些值用于校验当前模型。

实际程序应当从URDF读取模型结构和物理参数，不应将这些数值作为不可修改的硬编码。

验证：

- XML格式。
- 所有Link。
- 所有Joint。
- 父子连接关系。
- 四条腿空间分布。
- 关节轴方向。
- 关节运动范围。
- 质量。
- 质心位置。
- 惯量矩阵。
- Visual Geometry。
- Collision Geometry。
- Docking Frame。
- 电机相关元数据。

特别检查：

1. 惯量矩阵是否正定。
2. 惯量是否符合物理可实现条件。
3. 质量及质心分布是否合理。
4. 关节安装位置是否符合实际几何结构。
5. 当前模型中是否存在不合理的零质量刚体。
6. URDF转换为MuJoCo后是否发生坐标系变化。
7. 连续关节是否错误地受到限位。
8. 连接器坐标系是否在转换过程中丢失。

质量及惯量存在问题时，需要生成诊断报告。

不能直接修改质量和惯量来消除问题。应先判断这些参数是概念占位值、非均匀质量分布，还是确实存在建模错误。

## 1.3 输出当前状态报告

生成：

```text
docs/mechanical_design/current_status.md
```

报告至少包含：

- 当前模型结构。
- 现有软件功能。
- 缺失的机械分析能力。
- 机器人参数及其来源。
- 当前工程风险。
- 需要用户进一步确认的参数。
- 本次计划新增的模块。
- 不同模块的依赖关系。

完成仓库审计后直接继续开发，不必等待用户逐项确认。

---

# 2. 第二阶段：建立机械设计参数系统

## 2.1 参数化设计要求

建立或完善机器人结构参数配置。

至少支持以下设计变量：

```text
body_radius

upper_leg_length
lower_leg_length

upper_leg_radius
lower_leg_radius

yaw_joint_axis
pitch_joint_axis

yaw_joint_limit
pitch_joint_limit

connector_radius
connector_thickness

body_mass
upper_leg_mass
lower_leg_mass
connector_mass

actuator_mass
actuator_torque
actuator_speed

battery_mass
controller_mass
```

这些变量需要区分：

- 来自现有URDF的参数。
- 用户指定的设计目标。
- 来自真实硬件型号的参数。
- 用于仿真的临时假设。

### 参数管理要求

优先采用现有项目使用的配置格式。

如果项目已有：

```text
configs/robots/tetrahedral.toml
```

则应直接复用和扩展。

不要无必要地同时维护TOML、JSON和YAML三套重复的结构参数。

建议明确每个参数的：

```text
name
value
unit
source
status
allowed_range
description
```

例如：

```toml
[design_targets]
nominal_mass_kg = 0.30
maximum_envelope_diameter_m = 0.20

[actuator_assumptions]
pitch_continuous_torque_nm = 0.3
pitch_peak_torque_nm = 1.0
```

以上力矩是用于初始参数扫描的假设，不是已经选定的电机性能。

## 2.2 统一模型生成

建立单一可信的参数来源。

目标：

```text
Parametric Robot Configuration
            │
            ├── URDF
            ├── Kinematics
            ├── Dynamics
            ├── Collision Analysis
            └── Design Reports
```

如果未来需要生成MJCF，也应从相同的参数配置和结构定义构建。

必须避免出现：

```text
URDF中的尺寸 = A
MuJoCo中的尺寸 = B
设计分析中的尺寸 = C
```

这样的数据不一致。

建议生成模型版本和参数摘要信息，便于比较不同候选设计。

## 2.3 参数化建模验收

至少验证：

- 当前模型可以被正确解析。
- 修改主体半径后关节安装位置同步更新。
- 修改腿长后足端位置同步更新。
- 修改质量后模型总质量正确。
- 修改Pitch限位后分析范围同步变化。
- 四条腿始终保持正确的正四面体分布。
- 对接坐标系随末端结构变化正确更新。
- 输出模型能够重新加载。

---

# 3. 第三阶段：建立运动学分析模块

建议建立：

```text
design_analysis/
└── kinematics/
    ├── forward_kinematics.py
    ├── jacobian.py
    ├── workspace.py
    ├── manipulability.py
    └── docking_reachability.py
```

如果仓库已有同等功能，直接复用。

## 3.1 正运动学

实现完整机器人运动链计算。

输入：

```text
Robot Configuration
Root Pose
Joint Positions
```

输出：

```text
Link Poses
Joint Poses
Connector Poses
```

支持批量计算。

需要将结果与MuJoCo模型进行数值对比。

## 3.2 Jacobian分析

计算每条腿末端的：

\[
J_i(q)=
\frac{\partial p_i}{\partial q_i}
\]

以及用于末端姿态分析的角速度Jacobian。

分析：

- 关节速度到连接器速度的映射。
- 奇异构型。
- 连接器位置可操纵性。
- 不同关节构型下的运动方向。

因为单腿只有2个主动自由度，不能将其视为满秩六自由度末端执行器。

可使用非零奇异值、可达切空间等指标评价其运动能力。

## 3.3 单腿工作空间

通过解析方法和数值采样计算：

```text
Workspace
Reachable Positions
Reachable Orientations
Collision-Free Workspace
```

建议支持：

```text
uniform sampling
grid sampling
random sampling
```

生成：

```text
workspace_3d.png
workspace_xy.png
workspace_xz.png
workspace_metrics.csv
```

重点检查Pitch在：

```text
-120° ~ +120°
```

范围内的可达性。

## 3.4 对接可达性

对于两个模块，给定：

```text
Robot A Root Pose
Robot B Root Pose
Docking Port A
Docking Port B
```

判断是否存在满足对接要求的关节配置。

条件包括：

- 对接点距离。
- 连接面法向。
- 相对扭转角。
- 关节限位。
- 自碰撞。
- 机器人之间的碰撞。

设计对接可达性指标：

```text
Docking Reachability Rate

Position Error

Normal Alignment Error

Required Joint Motion

Collision-Free Solution Ratio
```

需要考虑机器人主体位姿能够通过独立移动发生变化。

因此应区分：

```text
Fixed-base Docking Reachability
```

和：

```text
Mobile-base Docking Reachability
```

不要仅凭两个固定底座机械臂的工作空间判断自主对接能力。

---

# 4. 第四阶段：机器人自碰撞及几何可行性分析

建议建立：

```text
design_analysis/
└── collision/
    ├── collision_checker.py
    ├── configuration_sampling.py
    ├── minimum_clearance.py
    └── collision_report.py
```

优先使用MuJoCo已有的碰撞模型及接口。

## 4.1 碰撞检测

支持：

- 主体与腿部。
- 同一条腿不同结构段。
- 不同腿之间。
- 连接器与主体。
- 不同机器人之间。
- 已连接机器人内部。
- 地面及障碍物。

不得为了简化分析而全局关闭自碰撞。

相邻部件需要依据实际装配关系设置合理排除。

## 4.2 关节构型扫描

对八个关节进行随机及结构化采样。

对于每个采样构型记录：

```text
collision_detected
collision_pair
minimum_clearance
joint_positions
connector_positions
```

计算：

\[
\eta_{\mathrm{free}}
=
\frac{N_{\mathrm{collision-free}}}
{N_{\mathrm{sample}}}
\]

同时统计：

- 碰撞发生最多的部件组合。
- 碰撞最容易发生的关节角范围。
- 当前几何尺寸是否允许120°回折。
- 哪些关节空间区域适合自主对接。
- 哪些候选构型存在明显机械干涉。

## 4.3 输出报告

生成：

```text
reports/collision/
├── collision_summary.md
├── collision_statistics.csv
├── collision_heatmap.png
└── representative_collisions/
```

如果可以通过现有仿真工具实现，保存典型碰撞构型的可视化结果。

对可疑碰撞结果进行独立复核。

特别注意，URDF中的圆柱碰撞体只是概念几何，不包含实际轴承、电机壳体和连接盘。因此，应在报告中区分概念模型碰撞和详细CAD装配碰撞。

---

# 5. 第五阶段：建立多刚体动力学及载荷分析

这是本次开发最重要的部分。

建议建立：

```text
design_analysis/
└── dynamics/
    ├── static_equilibrium.py
    ├── joint_loads.py
    ├── inverse_dynamics.py
    ├── actuator_analysis.py
    ├── connector_loads.py
    ├── power_analysis.py
    └── load_cases.py
```

优先使用MuJoCo动力学接口。

不得根据简单杠杆公式生成全部机械设计结论。

解析公式主要用于基础校验和初步量级估算。

## 5.1 建立标准工况

至少实现下列工况。

### LC01：单体支撑

机器人在平地静止。

分析不同接触模式：

```text
Three-point Support
Two-point Support
Single-point Support
```

需要通过实际接触、平衡及外力约束求解，不能简单假设每条腿均匀承担重量。

输出：

```text
Joint Torque
Ground Reaction Force
Support Stability
```

### LC02：自主翻身

选取多种初始姿态。

例如：

```text
Body on Ground

Two Legs Touching Ground

One Leg Supporting

Random Initial Orientation
```

首先使用预定义关节轨迹或简单控制器进行仿真。

输出：

```text
Peak Joint Torque

RMS Joint Torque

Joint Velocity

Contact Impulse

Required Mechanical Work

Self-righting Feasibility
```

如果尚无有效翻身控制器，应明确记录哪些姿态无法完成翻身，而不能将失败解释为纯机械不可达。

### LC03：单体移动

使用周期性关节控制或已有简单控制器。

分析：

```text
Straight Motion
Turning
Repeated Acceleration
```

输出：

```text
Speed
Energy Consumption
Joint Torque Distribution
Contact Force
```

不要求本阶段获得最优步态。

### LC04：双机器人连接

构建两个模块的固定连接状态。

检查：

- 连接器相对姿态。
- 初始Weld约束稳定性。
- 连接后的关节载荷。
- 连接器作用力和力矩。

测试不同相对构型和支撑方式。

### LC05：集体承载

建立静态载荷案例：

```text
Two-robot Support

Three-robot Chain

Four-robot Chain

Branched Structure

Payload Support
```

分析：

```text
Joint Torque
Connector Tensile Force
Connector Shear Force
Connector Bending Moment
Connector Torsional Moment
```

对于不能维持静态平衡的构型，应报告失稳原因，而不是将瞬时求解器冲击峰值作为稳定承载能力。

### LC06：集体运动

在已有连接构型下施加简单协调关节动作。

输出：

```text
Collective Displacement
Joint Load Distribution
Connection Constraint Error
Energy Consumption
Dynamic Stability
```

## 5.2 动力学分析要求

所有结果必须明确单位：

```text
N
N·m
rad/s
W
J
kg
m
```

关节力矩分析至少给出：

```text
Maximum Torque

P95 Torque

P99 Torque

RMS Torque

Continuous Load Duration
```

还应分析关节力矩与转速的联合分布。

不能仅依据单个最大力矩值选型。

## 5.3 连接器载荷

对于每个连接器，在局部连接面坐标系下记录：

```text
Fx
Fy
Fz

Mx
My
Mz
```

定义：

```text
Normal Force
Shear Force
Bending Moment
Torsional Moment
```

需要明确局部坐标系定义及正负方向。

优先使用实际约束力和接触力接口。

如果MuJoCo Warp无法直接提供所需约束力数据，可以使用等价的CPU MuJoCo模型进行离线载荷重建和验证。

不能将未经校核的约束冲量直接作为真实连接器强度需求。

## 5.4 结果输出

生成：

```text
reports/load_cases/
├── LC01_static_support/
├── LC02_self_righting/
├── LC03_locomotion/
├── LC04_pair_connection/
├── LC05_collective_load/
└── LC06_collective_motion/
```

每个工况至少包含：

```text
config.json

results.csv

summary.md

plots/
```

报告应明确：

- 机械模型版本。
- 控制器参数。
- 工况边界条件。
- 物理引擎参数。
- 求解器设置。
- 分析时间。
- 数据来源。
- 假设和限制。

---

# 6. 第六阶段：执行器及传动系统设计分析

建议建立：

```text
design_analysis/
└── hardware/
    ├── actuator_requirements.py
    ├── actuator_database.py
    ├── transmission_analysis.py
    ├── bearing_loads.py
    ├── power_budget.py
    ├── mass_budget.py
    └── packaging_constraints.py
```

## 6.1 执行器需求

根据第五阶段的真实仿真载荷，分别计算Yaw和Pitch执行器要求。

至少包括：

```text
Required Continuous Torque

Required Peak Torque

Required Maximum Speed

Torque-Speed Operating Points

RMS Torque

Mechanical Output Power

Estimated Electrical Power
```

输出候选执行器所需的最低性能要求。

## 6.2 不直接复用100 N·m模型限值

当前URDF：

```text
effort = 100
velocity = 10
```

不得直接作为真实电机能力。

应该将其标记为尚未完成硬件选型的模型参数。

另外，不得使用当前URDF中保留的旧电机标签，直接认定实际电机已经确定。

## 6.3 执行器数据库

建立可扩展的执行器参数表。

字段至少包含：

```text
Manufacturer
Model
Mass
Dimensions
Rated Torque
Peak Torque
Rated Speed
Maximum Speed
Gear Ratio
Backlash
Voltage
Efficiency
Price
Data Source
Verification Status
```

第一版可先提供数据结构、导入器及筛选算法。

不得编造真实商品参数。

如缺少真实电机型号，使用明确标记的假设执行器进行可行性分析。

## 6.4 传动机构

分别考虑Yaw和Pitch：

```text
Motor
Reduction Gear
Output Shaft
Bearing
Encoder
Mechanical Housing
```

重点检查：

- 轴向空间。
- 径向空间。
- 减速器和轴承的安装关系。
- 输出轴承受的弯矩。
- 关节刚度。
- 回程间隙。
- 传动效率。
- Yaw连续旋转线束或滑环方案。

第一版主要输出设计需求与接口，不要求生成完整CAD装配体。

---

# 7. 第七阶段：连接器机械设计需求分析

建议建立：

```text
design_analysis/
└── connector/
    ├── connector_requirements.py
    ├── load_envelope.py
    ├── docking_tolerance.py
    ├── connector_geometry.py
    └── concept_comparison.py
```

## 7.1 连接器基本要求

每条腿末端的连接器应兼具：

```text
Ground Contact

Autonomous Docking

Mechanical Connection

Load Transfer

Controlled Release
```

## 7.2 承载能力需求

根据LC04、LC05和LC06输出：

```text
Required Tensile Force

Required Shear Force

Required Bending Moment

Required Torsional Moment

Impact Load

Fatigue Consideration
```

明确区分：

- 正常工作载荷。
- 短时间峰值载荷。
- 极限或意外载荷。
- 需要额外安全系数的设计载荷。

## 7.3 对接能力需求

根据运动学分析输出：

```text
Required Capture Distance

Required Lateral Tolerance

Required Angular Tolerance

Required Twist Alignment

Docking Approach Velocity

Connection Time
```

注意机器人单腿只有两个主动自由度。

不能假设单个足端连接器能够独立实现任意六自由度位姿。

## 7.4 连接器方案评估

建立候选方案评估表：

```text
Electromagnet

Electropermanent Magnet

Permanent Magnet + Release

Mechanical Latch

Magnetic Capture + Mechanical Lock
```

根据工况分析确定必要承载能力。

输出：

```text
Connector Design Requirements
```

暂不要求完成连接器的电磁有限元设计。

如果没有实际材料、磁体或机械锁扣数据，只生成定量需求和可验证的方案比较，不给出未经验证的最终强度结论。

---

# 8. 第八阶段：结构设计参数敏感性分析

建立参数扫描模块：

```text
design_analysis/
└── optimization/
    ├── parameter_sweep.py
    ├── sensitivity_analysis.py
    ├── feasibility_filter.py
    └── pareto_analysis.py
```

## 8.1 第一轮设计变量

建议选择：

```text
Body Radius

Upper Leg Length

Lower Leg Length

Leg Radius

Pitch Joint Limit

Body Mass Ratio

Actuator Torque Limit

Connector Size
```

从当前机器人附近的小范围扰动开始。

不要求一开始进行完整高维搜索。

## 8.2 参数扫描

每组候选参数需要计算：

```text
Envelope Diameter

Total Mass

Workspace Metrics

Collision-Free Ratio

Docking Reachability

Estimated Joint Torque

Connector Load Requirement
```

先执行几何和物理可行性筛选。

对于通过筛选的少量候选结构，再执行更高成本的动力学仿真。

## 8.3 多目标评价

至少考虑：

\[
f_1 = \text{Workspace Performance}
\]

\[
f_2 = \text{Docking Feasibility}
\]

\[
f_3 = \text{Load-bearing Capability}
\]

\[
f_4 = \text{Mass}
\]

\[
f_5 = \text{Actuator Requirement}
\]

\[
f_6 = \text{Collision Risk}
\]

区分需要最大化和最小化的目标。

在未获得可信制造和执行器数据前，不要将某个参数方案宣布为最终最优机械设计。

## 8.4 输出

生成：

```text
reports/design_optimization/
├── parameter_sweep.csv
├── feasible_designs.csv
├── sensitivity_report.md
├── pareto_front.png
└── candidate_comparison.md
```

给出建议进入下一轮CAD设计的候选结构。

---

# 9. 第九阶段：与 SwarmBots 的关系

本项目已有SwarmBots相关研究基础。

SwarmBots应继续用于：

- 多机器人动力学仿真。
- 群体连接拓扑管理。
- 集体任务环境。
- 后续强化学习训练。

但当前阶段的重点是机械设计合理性。

因此需要建立两个相互独立、但共享机器人模型的分析层：

```text
                Parametric Robot Model
                         │
            ┌────────────┴────────────┐
            │                         │
            ▼                         ▼
    Mechanical Analysis         SwarmBots
            │                         │
            ▼                         ▼
   Workspace / Dynamics       MARL / Control
            │                         │
            └────────────┬────────────┘
                         ▼
                Design Evaluation
```

建议第一版优先完成：

```text
Mechanical Analysis
```

并保留后续接入：

```text
SwarmBots Training
```

的明确接口。

如果当前仓库已经完成了自定义机器人适配，可直接复用。

如果尚未完成，不应为了建立机械设计分析模块而大规模重构强化学习框架。

后续可以使用强化学习评价候选机械结构，但必须先满足基本机械可实现性约束。

---

# 10. 第十阶段：自动生成机械设计报告

建立统一分析入口。

例如：

```bash
python -m design_analysis.cli inspect \
    --urdf path/to/robot.urdf
```

```bash
python -m design_analysis.cli workspace \
    --config path/to/robot_config.toml
```

```bash
python -m design_analysis.cli collision \
    --config path/to/robot_config.toml
```

```bash
python -m design_analysis.cli loads \
    --config path/to/robot_config.toml
```

```bash
python -m design_analysis.cli sweep \
    --config path/to/design_sweep.toml
```

这些是期望实现的命令接口示例。

具体命令名称应根据当前仓库的Python包和CLI组织方式决定。

最终文档必须使用真实可运行的命令。

## 10.1 综合分析报告

生成：

```text
reports/mechanical_design_report.md
```

报告结构：

### 1. Robot Overview
机器人总体结构及设计目标。

### 2. Geometry
主体、腿部、关节及连接器参数。

### 3. Kinematics
工作空间及运动学性能。

### 4. Collision
碰撞构型、最小间距及机械干涉。

### 5. Dynamics
关节载荷、接触力及能耗。

### 6. Connector Loads
连接器力和力矩需求。

### 7. Actuator Requirements
执行器连续力矩、峰值力矩及转速要求。

### 8. Mass and Power Budget
整机质量及功率预算。

### 9. Design Risks
机械实现中的主要风险。

### 10. Optimization Results
参数敏感性和候选结构比较。

### 11. Recommendations
下一阶段CAD和硬件设计建议。

所有报告中的数字必须来自真实代码计算、已有输入数据或明确标注的工程假设。

禁止生成没有运行依据的实验结果。

---

# 11. 开发优先级与阶段验收

不要尝试一次性实现全部模块。

按照以下顺序推进。

## Milestone 0：项目审计

交付：

```text
current_status.md
architecture_plan.md
risk_register.md
```

验收条件：

- 正确识别当前项目功能。
- 正确解析最新URDF。
- 明确缺失功能和开发顺序。
- 不破坏现有代码。

## Milestone 1：运动学及几何分析

交付：

```text
参数化模型
正运动学
Jacobian
工作空间
自碰撞检测
对接可达性基础分析
自动测试
可视化结果
```

验收条件：

- 正运动学结果与MuJoCo一致。
- 正四面体几何关系正确。
- 能够正确处理无限位Yaw。
- 能够正确处理±120° Pitch。
- 能够识别典型碰撞。
- 所有报告具有可复现的输入和随机种子。

## Milestone 2：动力学和载荷分析

交付：

```text
标准工况
关节力矩分析
关节速度分析
连接器力学分析
功率分析
工况报告
```

验收条件：

- 载荷分析具有明确的物理依据。
- 与简单静力学算例进行交叉验证。
- 可以区分正常载荷与瞬时求解器冲击。
- 能够输出用于执行器选型的量化指标。

## Milestone 3：工程设计需求

交付：

```text
执行器需求
传动需求
连接器需求
质量预算
功率预算
空间布局约束
```

验收条件：

- 能够明确哪些性能来自真实硬件。
- 能够明确哪些性能仍属于假设。
- 能够指出当前约 300 g 目标下存在的主要机械设计风险。

## Milestone 4：参数优化

交付：

```text
参数扫描
灵敏度分析
可行设计筛选
Pareto分析
候选机械结构对比
```

验收条件：

- 至少完成一组真实参数扫描。
- 各候选结构使用一致的评价指标。
- 不同参数的模型能够重新生成。
- 能够复现设计比较结果。

---

# 12. 软件工程要求

必须遵守以下要求：

1. 优先复用现有仓库。
2. 不重复实现已经存在的模块。
3. 不覆盖用户未提交的代码。
4. 不随意删除原有文件。
5. 核心分析逻辑与CLI解耦。
6. 物理单位统一采用SI。
7. 所有随机采样支持固定Seed。
8. 所有数值结果支持保存和复现。
9. 使用Python类型标注。
10. 对外接口有清晰Docstring。
11. 关键计算有单元测试。
12. 不依赖可视化界面才能完成分析。
13. 不在核心计算过程中使用不必要的Python逐环境循环。
14. 如果GPU不可用，应能够运行不依赖GPU的分析。
15. 所有分析工具应能够以当前URDF为输入。
16. 不将关节控制限值和实际机械能力混为一谈。
17. 不将刚体连接约束视为真实连接器强度证明。
18. 不将仿真任务成功率视为机械制造可行性证明。
19. 不编造电机、轴承或连接器商品参数。
20. 不编造测试结果和计算性能。

---

# 13. 文档要求

生成：

```text
docs/mechanical_design/
├── README.md
├── current_status.md
├── architecture_plan.md
├── robot_parameters.md
├── kinematics.md
├── collision_analysis.md
├── dynamics_analysis.md
├── actuator_requirements.md
├── connector_requirements.md
├── design_optimization.md
├── testing.md
├── risk_register.md
└── future_work.md
```

文档以中文为主，专业术语保留英文。

README必须明确：

- 如何安装依赖。
- 如何检查URDF。
- 如何运行运动学分析。
- 如何生成工作空间。
- 如何分析自碰撞。
- 如何运行载荷工况。
- 如何查看分析结果。
- 如何进行参数扫描。
- 如何新增其他机器人模型。
- 如何与SwarmBots联合使用。

---

# 14. 第一轮具体执行任务

现在开始实际开发。

**第一轮必须优先完成Milestone 0和Milestone 1。**

执行顺序：

### Step 1

检查仓库及当前URDF。

确定现有功能、依赖关系和技术风险。

### Step 2

检查已有参数化机器人配置。

如已有生成器，测试并完善。

如没有，再建立必要的最小实现。

### Step 3

实现正运动学及连接器位姿计算。

为各条腿建立数值测试。

### Step 4

实现Jacobian及运动学奇异性分析。

### Step 5

实现单腿三维工作空间采样与可视化。

### Step 6

建立机器人自碰撞检测。

重点分析Pitch ±120°区域。

### Step 7

实现双机器人对接几何可达性基础测试。

### Step 8

建立第一版机械设计几何分析报告。

### Step 9

运行全部相关测试。

修复发现的错误。

### Step 10

记录开发结果，并直接推进Milestone 2中能够可靠实现的静态载荷基线。

第一轮结束时，应该能够对当前约 20 cm、300 g 的机器人给出客观的机械几何设计评价。

---

# 15. 最终输出格式

完成当前执行范围后，输出：

## A. 项目当前状态

说明检查到的真实仓库结构和已实现功能。

## B. 已完成的开发

列出所有新增及修改文件。

## C. 机器人基础分析

至少提供：

- 几何参数。
- 质量参数。
- 关节配置。
- 腿部工作空间。
- 典型运动学奇异性。
- 自碰撞统计。
- 对接可达性分析。

## D. 实际测试结果

列出：

```text
Test Name
Test Command
Expected Result
Actual Result
Status
```

## E. 当前发现的机械问题

按照严重程度排序：

```text
Critical
High
Medium
Low
```

## F. 对下一轮机械设计的建议

明确下一阶段需要：

- 调整哪些尺寸。
- 确定哪些执行器性能。
- 验证哪些连接器载荷。
- 获取哪些实际硬件参数。
- 执行哪些样机实验。

## G. 下一阶段实施计划

说明Milestone 2及后续阶段的具体工作。

---

# 16. 最重要的执行原则

这是一个真实的机器人机械设计与算法研究项目。

项目的目标是通过可验证的工程分析，逐步设计出能够真实制造且满足工况的模块化机器人。

因此：

**不要仅仅让机器人在仿真中运动起来。**

**不要把机械参数视为已经确定的最终设计。**

**不要使用强化学习结果代替机械强度和工程可实现性验证。**

**不要在没有真实执行器参数的情况下宣称机械设计已经合理。**

所有分析、代码和文档都应当服务于最终机械设计决策。

从当前本地仓库出发，立即执行Milestone 0和Milestone 1，在测试通过后继续推进能够完成的Milestone 2内容。

如果遇到缺少CAD、电机型号、连接器材料或实验设备等限制，应完成所有不依赖这些数据的工作，并明确记录阻塞项。

不要只输出开发计划。

请直接进行代码修改、执行测试、生成报告，最终交付可以继续开展机器人机械设计研究的第一版工具链。