# Tetrahedral URDF 机器人

使用仓库根目录的原始 URDF 构建单机总质量为 0.700 kg 的仿真机器人。每个实例拥有一个自由基座、8 个力矩执行器与 4 个足端坐标系。MuJoCo 保留完整安装旋转、惯性坐标系、视觉及圆柱碰撞几何。Dock body 作为无质量固定坐标系供 Weld 引用，同位 site 供查看器显示坐标轴。

## 尺寸

当前 700 g、2 cm 腿径版本可直接使用[独立 URDF](../../assets/robots/tetrahedral/tetrahedral_4leg_20cm_2cm_700g.urdf)。文件内已写入最终几何、质量和惯量，关节轴、限位和足端坐标系与训练配置编译后的模型一致。

两份示例配置均使用 `robot.length_scale=0.103` 与 `robot.leg_diameter_m=0.02`。球心到最远对接点为 9.991 cm，两倍距离给出的完整伸展直径为 19.982 cm。球体直径为 5.15 cm，两段腿长分别为 2.06 cm 和 5.15 cm，腿部视觉与碰撞圆柱直径均为 2 cm，足端坐标系偏移为 2.06 mm。

导入时等比例缩放关节平移、视觉与碰撞几何、足端和质心位置，再应用单独配置的腿部直径。URDF 本身保留原始尺寸。默认质量仍为 700 g，先按长度比例的平方缩放惯量，再按固定质量的均匀圆柱调整腿部径向惯量。关节轴、安装角和角度限位沿用源文件。Python 直接构造 `URDFTetraSwarm` 时，`length_scale` 缺省为 `1.0`，`leg_diameter_m` 缺省时沿用缩放后的 URDF 直径。评估旧版 1.03 cm 细腿 checkpoint 时，使用原实验配置或加上 `--set robot.leg_diameter_m=false`。

2 cm 腿部模型在零位无自碰撞。在同一组 1,024 个独立均匀采样的关节姿态中，1.03 cm 与 2 cm 腿部分别有 1 和 8 个姿态出现自碰撞。2 cm 模型的最深干涉发生在第 2、4 条腿的下段，两条腿的 `(Yaw, Pitch)` 分别为 `(-35.26°, 119.67°)` 和 `(26.87°, 105.10°)`，碰撞点约为球心坐标系中的 `(1.44, -2.26, -4.76) cm`。这些数据来自静态姿态扫描，自碰撞仍由物理模型处理。

## 质量与惯量

原始 URDF 的占位质量合计 9 kg。默认质量模型将 0.700 kg 中的 80% 分给 8 个关节位置，每处 70 g。其余 140 g 按原 URDF 的连杆质量比例分配。电机用关节轴处的点质量近似，连杆质心和惯量通过平行轴定理重新计算。这一分配用于反映质量主要集中在电机的条件，电机自身转动惯量和各连杆分配仍需实测标定。

`[robot]` 中的 `mass_kg` 与 `motor_mass_fraction` 可独立覆盖。使用 `--set robot.use_urdf_mass=true` 或 Python 参数 `mass_kg=None` 可复现使用源文件惯量的旧实验。Checkpoint 加载和录像会校验质量设置及电机质量占比。

## 运行

仓库的 `train_policy.py` 示例可直接用 700 g 机器人训练原有 WallEasy 和 POWallMedium 任务。训练配置、双机器人用法及评估结果见[墙任务指南](wall_training.md)。

命令从仓库根目录执行。Linux 使用 `.venv/bin/python`，Windows 使用 `.venv\Scripts\python.exe`。配置由 Python 标准库读取 TOML，`--set` 接受 TOML 字面量。

```bash
.venv/bin/python examples/custom_robot.py smoke \
  --set 'simulation.device="cpu"' --set simulation.num_envs=2

.venv/bin/python examples/custom_robot.py view \
  --set 'simulation.device="cpu"' --set swarm.max_agents=4 \
  --set 'swarm.initialization="connected"' --set 'swarm.topology="tree"'
```

查看器支持选择机器人、关节、连接器，调节关节力矩，发出连接和释放请求，切换随机动作以及显示关节与拓扑。按键说明在终端打印。连接需要对两个足端分别发出请求。

以下命令进行小规模 CPU 对接训练。完成后使用同一组配置，将 `train` 换为 `evaluate --checkpoint <模型路径>` 或 `record --checkpoint <模型路径>`。在无桌面 Linux 环境可使用 EGL 录像。

```bash
.venv/bin/python examples/custom_robot.py train \
  --set 'benchmark="CustomRobot-PairDocking-v0"' \
  --set 'simulation.device="cpu"' --set simulation.num_envs=2 \
  --set simulation.episode_length=50 --set training.total_timesteps=80 \
  --set 'training.model_scale="2.5M NOP0.75M"' \
  --set swarm.max_agents=2 --set swarm.dock_spawn_gap=0.0006 \
  --set scenario.stable_connection_steps=3
```

默认配置使用 128 个 CUDA 世界、4 个分散机器人和 10 个物理子步。其训练算法为 `mappo__deepset_critic`，关闭 NOP。训练保存策略、价值网络、归一化统计、机器人设置及训练记录。恢复或录像时校验 URDF 哈希、长度比例、腿部直径、关节和执行器顺序、力矩与对接设置以及观测和动作形状。可在保持这些契约的前提下切换种子、初始构型或 Episode 时长。

## Python API

```python
from swarmbots import make_env
from swarmbots.learn import train
from swarmbots.mjw_env.swarm.custom_urdf_swarm import URDFTetraSwarm
from swarmbots.mjw_env.swarm.mjw_homogeneous_swarm import MJWPreConnectedUnitLocationsConfig

swarm = URDFTetraSwarm(
    "tetrahedral_4leg_continuous_yaw_pitch_120deg.urdf",
    MJWPreConnectedUnitLocationsConfig(num_units=2, pool_seeds=range(10000, 10100)),
    initialization="connected",
    topology="chain",
)
options = {"swarm": swarm}
env = make_env("CustomRobot-ConnectedLocomotion-v0", device="cpu", num_envs=2, scenario_kwargs=options)
try:
    observations, info = env.reset(seed=42)
    topology = env.get_connector_topology()
    metadata = env.model_metadata
finally:
    env.close()

# CUDA training
# train("CustomRobot-ConnectedLocomotion-v0", scenario_kwargs=options, use_nop=False)
```

`get_connector_topology()` 返回物理邻接矩阵、双方索引、扭转角、世界足端位姿及已连接双方的相对位姿。相对变换在当前足端局部系中表达。应用可基于独立的通信规则构造通信邻接。默认观测为 `simulator_full`，本地向量中包含世界坐标和精确连接状态。策略和价值网络继续使用框架原有的 public 与 privileged 字段划分。真机观测需要单独实现传感器和通信模型。

## 初始构型

- `single` 使用一个模型槽。 `random_yaw` 控制初始航向随机化，`attitude_noise_deg` 控制倾斜范围。
- `separate` 用网格和 `spawn_spacing` 分开放置机器人，各槽独立着地并采样朝向。
- `connected` 支持 `chain`、二叉 `tree`、`star` 和 `random_tree`。四个足端的星形最多容纳 5 个机器人。
- `partial_connected` 用 `connected_units` 指定首个连接群规模，其余机器人沿场景横向分开。预连接使用实际足端位置和姿态，按碰撞包围球拒绝初始重叠，同一连接群整体着地。
- `swarm.active_agent_counts` 声明各群体规模的相对采样权重。设置固定容量、以较少机器人参与时，用零权重登记最大容量。如 4 个槽且始终使用 2 个，可设 `{ "2" = 1.0, "4" = 0.0 }`。未激活槽通过 agent mask 屏蔽动作、连接和训练贡献，物理上沿用远端停车区。场景应在停车区外运行。
- `dock_spawn_gap` 使用水平相向的指定足端初始化一对空闲机器人。小间距阶段默认关闭预 settling，保留对准条件。可用 `dock_spawn_pair` 选初始足端；按难度增加间距，随后切换为普通分散初始化。

普通重置使用实际碰撞几何的球面和圆柱支撑函数来计算最低点。默认 CPU settling 时间来自任务，`scenario.reset_settle_time` 可覆盖。正向动力学接触随姿态和地面条件变化。

## 任务与尺度

| 任务 | 成功条件及设置 |
| --- | --- |
| `CustomRobot-SingleLocomotion-v0` | 单机器人主体进入目标圆。 |
| `CustomRobot-PairDocking-v0` | 一个有效足端配对持续满足 Weld、距离、法向和碰撞穿透阈值。 `scenario.docking_pair` 指定足端对，缺省接受任意有效对。 `scenario.stable_connection_steps` 设置持续步数。 |
| `CustomRobot-ConnectedLocomotion-v0` | 全部活跃机器人主体进入目标圆。默认固定预连接构型。 `scenario.allow_reconfiguration=true` 启用连接器动作。 |

任务输出成功率、每 Episode 平面速度、到达时间及关节机械功估计。机械功按动作步末端的速度与关节力矩幅值积分估计，真机电能和子步精确积分需要额外测量。碰撞代价使用当前有效机器人的最大自碰撞或机器人间穿透深度，地面支撑接触不计入该代价。

已有 MoveToGoal、WallEasy、WallMedium、Climb、PayloadPlane 和 PayloadGoal 可以直接注入 swarm。选择 `robot.type="native"` 使用原生 preset 的群体构型。`[swarm]` 与 `[connector]` 字段用于自定义模型。下表给出可独立调整的尺度参数，任务距离和物理时间需要根据实验设置。

| 任务 | 需要联合检查的参数 |
| --- | --- |
| MoveToGoal | `goal`、`goal_radius`、`plane_size`、初始分布和 Episode 时长。 |
| Wall | `wall_height`、`wall_distance`、`street_width`、`swarm_start_y`、`wall_pass_thresholds`、`wall_success_threshold`、爬墙奖励距离。初始试验可用 0.60 m 墙高、3.0 m 墙距、15 m 街宽、2.0 m 成功阈值。 |
| Climb | 平台几何、起点至平台净空、水平和垂直到达容差。 |
| Payload | `payload_radius`、`payload_mass`、`payload_offset_y`（平面）或 `payload_spawn_y`（目标）、目标分布和成功半径。 |

本版本按任务显式设置场景尺度。形态并非各向等比，原生基准的成绩和阈值仅适用于其原生实验配置。

## 执行器与 Weld

归一化动作以 15 N·m 为默认关节力矩尺度。默认关节阻尼为 0.1 N·m·s/rad，armature 为 0.01 kg·m²，关节干摩擦为零。这些是初始仿真设置，真机值需要标定。 `[control.yaw]` 和 `[control.pitch]` 分别配置 `torque_limit`、`velocity_limit`、`damping`、`frictionloss` 和 `gear_ratio` 等参数。力矩和速度上限取 URDF 与显式配置中的较小值。速度保护在动作更新时切掉继续加速的命令，动力学仍可能在外力或子步作用下越过上限。URDF `hardware` 标签作为元数据收录。位置、速度和混合控制需要增加各自的反馈控制律。

默认连接阈值为 0.02 m 与 15°，扭转角离散为 8 档。可将 `connector.distance_threshold` 与 `connector.normal_angle_tolerance_deg` 改为 0.10 m 与 60°进行宽松课程试验。 `twist_tolerance_deg` 默认取半个角度桶，设置更小的值可要求入位。正动作请求连接，零动作维持状态，任一侧的负动作可累计至释放阈值。

连接使用理想化固定 Weld。对接相对位姿来自双方足端刚体变换；扭转档位用于激活前匹配，激活后约束相对旋转。吸引力、延迟、耗能、自动脱开和失效载荷需增加独立的物理模型。 `connection_torquescale` 是 Weld 平移与旋转误差的长度权重。当前 URDF 足端只有坐标系，碰撞只使用 URDF 已有几何。

模型沿用 MuJoCo 的相邻 body 过滤。不同腿之间、基座与非相邻下段、不同机器人之间的碰撞保持开启。多腿同时回折时确实会干涉，见验证报告。

## 多任务

`MultiScenarioVectorEnv` 可组合一致的动作与局部观测空间。给各任务配置相同最大槽位，通过 agent mask 声明实际机器人数量。包装器填充全局和特权字段并提供 `scenario_id`。自定义单体任务和双体对接已在同一容量下实际混跑。公开 `train` 当前按单个任务创建环境。联合训练需要显式构造场景条件策略、记录各任务的观测有效区及语义，并校验按任务归一化和评估。

[架构分析](architecture_analysis.md) · [验证与性能数据](validation.md)
