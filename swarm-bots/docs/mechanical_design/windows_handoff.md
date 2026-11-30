# Windows · SolidWorks 结构设计交接

独立交接分支 `handoff/windows-solidworks` 继承 SwarmBots 基线 `6e9ead4`。Git 工作区根目录保留 `GOAL.md` 和 `CODEX_TASK.md`，`swarm-bots/` 保留源码，`swarm-bots/runs/mechanical_design_300g/` 保留当前机械分析的数据链、原厂 STEP、首件文件与实测表。依赖环境在 Windows 上用 `uv.lock` 重建。

## 先在 SolidWorks 打开这些文件

以下路径相对于工作区内的 `swarm-bots/`。STEP 的长度单位为 **mm**，导入时保留文件单位，之后用量测确认基准。

| 用途 | 文件 |
| --- | --- |
| 固定四腿位置、机架和足端基准 | [R18 四腿零位总装 STEP](../../runs/mechanical_design_300g/r18_foot_datum/r18_four_leg_datum_assembly.step) |
| 建立可编辑的 1 号腿与双轴台架 | [R23 单腿台架主装配](../../../solidworks/R23/R23_Leg1_Bench.SLDASM) · [43 个分件及坐标系清单 CSV](../../runs/mechanical_design_300g/r23_first_article/first_article_parts.csv) |
| 制作动态试验工装 | [R24 Yaw 工装](../../runs/mechanical_design_300g/r24_yaw_dynamic_adapter/adapter_with_foot_and_tube.step) · [R25 Pitch 加长轴](../../runs/mechanical_design_300g/r25_pitch_dynamic_adapter/pitch_dynamometer_shaft.step) · [R26 对中测量模板](../../runs/mechanical_design_300g/r26_bench_alignment/alignment_measurements.json) |
| 建立电子件和线束布局 | [R27 电子件空间 STEP](../../runs/mechanical_design_300g/r27_power_layout/r27_verified_electronics_pockets.step) · [R28 定子出口障碍物及报告](../../runs/mechanical_design_300g/r28_stator_routes/) |
| 导入采购件外形 | [`vendor_inputs/`](../../runs/mechanical_design_300g/vendor_inputs/) 下的 Pololu 与 CF12-6 原厂 STEP |

1. **从 R23 原生主装配继续设计。** 在 SolidWorks 2025 中打开表中的 .SLDASM，保持同级 `Parts/` 的相对路径。总装含 105 个独立零件实例，另有四个可拆加载工装位于 `LoadFixtures/`。R18 的 STEP 仍可用于对照四腿参考位置。
2. **在原生模型中编辑。** 大部分零件以独立导入实体为基体，支持直接编辑和追加草图、切除、孔等特征。内圈隔套 `inner_race_spacer.SLDPRT` 已重建为带直径尺寸的环形草图和拉伸特征。该装配保留零位基准。继续运动设计时打开[独立双轴运动装配](../../../solidworks/R23/Motion/R23_Leg1_Motion.SLDASM)，并查阅[配合、行程与首件判定](../../../solidworks/R23/Motion/README.md)。后续分件、装配和工程图以 .SLDPRT、.SLDASM、.SLDDRW 保存。
3. **锁定主基准后再改零件。** 主体参考半径 **25.75 mm**，Yaw 到 Pitch 轴距 **20.60 mm**，Pitch 轴到足端对接面 **53.56 mm**，零位球心到足端 **99.91 mm**。四腿保持正四面体布置。足端对接面沿腿端局部 `+Z`，挡肩、孔配合、紧固尺寸以实物测量后的工程图确定。名义 300 g 用于机械预算，CAD 应对实际零件赋材并复核整机质量及质心。 [足端基准与误差预算](foot_datum_r18.md)
4. **首轮校核优先覆盖三种状态。** 检查单腿零位、Pitch ±120° 端位和 17 段整机回折路径。SolidWorks 中用干涉检查和最小间隙检查定位装配问题，修改后的机构继续用 Python 复算两轴误差、制造外偏和运动包络。把完成的分件重新导出 STEP，连同 `.SLDASM`、`.SLDPRT` 和工程图一起留档。 [干涉检查](https://help.solidworks.com/2025/english/SolidWorks/sldworks/t_detecting_interferences.htm) · [间隙检查](https://help.solidworks.com/2025/english/SolidWorks/sldworks/t_Clearances_verifying_in_assemblies.htm)

### R23 导入修复记录

本机 SolidWorks 2025 SP5 的实体检查在 Yaw 电机上报出 1 项故障，在 Pitch 舵机子件 `pitch_servo_12` 上报出 6 项面间不一致。前者用输入诊断修复；后者从原始几何提取实体，在零件局部坐标中经 IGES 中转并用 SolidWorks 重新缝合为实体。原始 STEP 保存在原归档位置。

原生主装配重新打开后，105 个零件均为单一实体，SolidWorks `IBody2.Check3` 报告零故障。逐件核对零位变换、相对体积变化和局部质心偏移，结果见[实体与位置校验 CSV](../../../solidworks/R23/geometry_check.csv)。采购件几何供安装和包络校核。修复件的最大相对体积变化为 0.00102%，最大局部质心偏移为 0.000017 mm。另将主装配导出为 AP203 STEP 后在本机回读，Pitch 舵机子件重新出现 6 项面间不一致。本次验收以通过检查的原生装配及其分件为准。运动配合、间隙与实物配合需单独验收。

## 恢复 Git 和 Python 复算环境

把 `Modular_robot_SolidWorks.bundle` 复制到 Windows 的短路径，在 64 位 PowerShell 中离线克隆。直接复制含 `.git` 的工作区也可打开 Git 历史，此时从 `git status` 开始检查。

```powershell
git clone -b handoff/windows-solidworks .\Modular_robot_SolidWorks.bundle Modular_robot_SolidWorks
Set-Location .\Modular_robot_SolidWorks
git status --short --branch
Set-Location .\swarm-bots
```

URDF 的哈希参与 checkpoint 兼容检查，原厂 STEP 和上游报告的哈希参与 CAD 输入校验。Git 属性固定源码 URDF 的行尾，归档的 STEP 和报告按原始字节版本化。

在 `swarm-bots/` 下运行以下命令可在导入前逐件比对 R23 采购加工清单中的 STEP 与导出时的 SHA-256。脚本在文件缺失或摘要不符时返回错误，正常时输出核对件数。

```powershell
.\examples\check_first_article.ps1
```

```powershell
uv python install 3.13
uv sync --locked --inexact --extra dev --extra plot
uv pip install --python .\.venv\Scripts\python.exe -r requirements-cad.txt
.\.venv\Scripts\python.exe -c "from OCP.STEPControl import STEPControl_Reader; import shapely; print(shapely.__version__)"
.\.venv\Scripts\python.exe -m pytest -q -m 'not cuda' tests/design_analysis tests/custom_robot tests/test_training_example_outputs.py
.\.venv\Scripts\python.exe -m swarmbots.design_analysis.cli inspect --output runs/windows_check/inspect
```

CAD 脚本直接使用 OpenCascade 的 OCP 接口和 Shapely。两项均已按这次分析的 Linux 环境固定版本，PyPI 提供 CPython 3.13 Windows x64 wheel。此安装命令将 CAD 依赖放入项目 `.venv`，后续同步请沿用 `--inexact`。STEP 可用支持 STEP 的 CAD 软件直接打开。 [OCP](https://pypi.org/project/cadquery-ocp-novtk/7.9.3.1.1/) · [Shapely](https://pypi.org/project/shapely/2.2.0/)

### Windows 复算记录

2026-11-26 在 Windows 11 企业版 LTSC（26100）、uv 0.13.3、CPython 3.13.16 上验证了交接提交 `eadd331`。本机注册的 SolidWorks 可执行文件版本为 33.5.0.0053。此次验收覆盖命令行计算和 STEP 文件完整性，原生装配配合及台架结果待实测。

| 核对项 | 本机结果 |
| --- | --- |
| R23 分件 | Windows PowerShell 检查 43/43 个 STEP 摘要一致 |
| 上述 pytest 命令 | 81 项通过，11 项 CUDA 测试由标记过滤 |
| 模型检查 | 生成 URDF 与 R22 归档输入的 SHA-256 一致；名义质量 0.300 kg，零位对接半径 99.91 mm |
| 概念模型几何 | 每腿 33 × 33 网格的径向范围约 50.34–99.91 mm。随机 2048 组中 18 组碰撞，四腿同时取 Pitch 端位的 16 组中 11 组碰撞。两组固定基座对接样例找到 1 组候选 |
| R22 铝轴承架静载 | CAD 质量预算 303.18 g；零位三脚支撑各工况的 Yaw、Pitch 峰值分别为 0.00149 和 0.04960 N·m |
| R28 输入版本对照 | 在同一 Windows 环境复跑两版输入。旧输入重现零候选和全部 20 个出口续接判定；当前输入选中的 4 号腿 STEP 经 OpenCascade 回读为 1 个实体 |

下列命令复用上一步生成的模型，将本机结果写入 `runs/windows_check/`。

```powershell
$cad = 'runs/mechanical_design_300g'
$out = 'runs/windows_check'
.\.venv\Scripts\python.exe -m swarmbots.design_analysis.cli workspace --grid 33 --seed 42 --output "$out/workspace"
.\.venv\Scripts\python.exe -m swarmbots.design_analysis.cli collision --samples 2048 --seed 42 --output "$out/collision"
.\.venv\Scripts\python.exe -m swarmbots.design_analysis.cli dock --poses docs/mechanical_design/docking_cases.json --ports 1 1 --output "$out/dock"
.\.venv\Scripts\python.exe -m examples.mechanical_joint_loads --urdf "$out/inspect/robot.urdf" --mass-budget "$cad/r21_mass_budget/r21_mass_budget.json" --foot-datum-report "$cad/r18_foot_datum/r18_foot_datum.json" --output "$out/r22_joint_loads.json"
```

## 仿真和训练验收

机械分析和 CAD 可以先在 CPU 上运行。有 NVIDIA GPU 时先确认 `nvidia-smi`，再按 GPU 指南安装 MSVC x64 Build Tools 和 Windows SDK，测试 CUDA 编译与自定义机器人。保留 `uv.lock` 对 CUDA PyTorch 和 Windows Triton 的版本选择。Windows 桌面录屏使用本机图形后端，避免沿用 Linux 的 `MUJOCO_GL=egl`。 [GPU 安装](../gpu_setup.md#windows)

```powershell
nvidia-smi
.\.venv\Scripts\python.exe -c "import torch; print(torch.__version__); assert torch.cuda.is_available(); print(torch.cuda.get_device_name())"
.\.venv\Scripts\swarmbots.exe smoke SwarmBots-WallEasy-v0 --device cuda --num-envs 2 --compiled
.\.venv\Scripts\python.exe examples\custom_robot.py smoke --config configs/robots/tetrahedral_wall.toml --set simulation.num_envs=2 --steps 20
.\.venv\Scripts\python.exe -m pytest -q -m cuda tests/custom_robot
```

机械分析以 **300 g** 为概念质量。按当前 CAD 的估算，含足端试件的铝架和尼龙架方案分别约 **303.18 g**、**294.11 g**。训练 TOML 有独立的 **700 g** 配置，用原始 URDF 的尺寸缩放和腿径覆盖构建模型。迁移包带有 `runs/custom-wall-20cm/` 的细腿历史 checkpoint，加载前用 `--set robot.leg_diameter_m=false` 恢复对应几何。复用其他 checkpoint 时保留对应 URDF、质量、腿径、动作与观测配置。CUDA 吞吐和随机采样轨迹以新机器实测为准。 [质量与几何验收](foot_datum_r18.md) · [训练设置](../custom_robot/README.md)

## 当前开发接点

| 优先级 | 已有结果与接下来的验收 |
| --- | --- |
| **四腿机械总装与足端** | Windows 上从[原生四腿总装](../../../solidworks/FourLeg/FourLeg_Robot.SLDASM)切换零位和回折位。[整机记录](../../../solidworks/FourLeg/README.md)关联了修订机架、逐件核对及足端载荷。下一版锁止结构按独立支承与多机悬臂分别设计，并验证实际力臂与材料。 |
| **R28 四路定子线束** | R27 已筛出两处 `16 × 12 × 5 mm` 电子件空间。当前 R28 输入为 4 号腿找到 6 个候选，选中一条通往 2 号空间的路径。下一步在 SolidWorks 核对该走线，并为 1–3 号腿搜索分段路径；四路合装仍需复核全行程、0.50 mm 净空与 2.50 mm 最小弯曲半径。 |
| **R23–R26 单腿样机** | 用 `first_article_parts.csv`、单腿 STEP 和双轴加载工装推进 1 号腿首件。R26 对中表仍待填实测。按顺序验收静载、回差、带载中心距、动态温升、滑环压降与通信。 |
| **整机供电、连接器与载荷** | 完成主控和机载电源布局、主动足端连接器及台架拉剪弯扭测试。实物称重后更新质量、质心与惯量，复算实际构型载荷，再推进控制策略训练。 |

当前提交自带的 `r28_stator_corridor.json`（SHA-256 前缀 `386369b56aac`）在 1、2、4 号腿的 Yaw 电机障碍物上增加了 `exact_step`，允许按电机实体计算净空。移除这三个字段可逐字节重建归档报告对应的输入（`401a1a9e6603`）。归档结果 `[0, 0, 0, 0]` 对应旧输入。下列命令使用当前输入，Windows 实测输出 `Route candidates [0, 0, 0, 6], simultaneously routed legs [4]`。所选曲线的弯曲半径下界为 3.036 mm，运动件净空下界为 1.50 mm。在输出目录打开 `r28_fixed_stator_leads.step` 可核对其装配位置。

```powershell
.\.venv\Scripts\python.exe -m examples.mechanical_route_stator_leads `
  --corridor runs/mechanical_design_300g/r28_stator_routes/r28_stator_corridor.json `
  --pockets runs/mechanical_design_300g/r27_power_layout/r27_power_layout.json `
  --output runs/windows_check/r28_stator_routes
```

R18–R28 的上游生成步骤使用机械文档中的参数。原厂输入在 `runs/mechanical_design_300g/vendor_inputs/`，`--motor-step` 指向 `pololu-3068.step`，这是 R3 已校核的无编码器 CAD 外形。实际首件的 Yaw 电机候选仍为 #4796。`--pitch-step` 指向 `cf12.step`。 [装配链](foot_datum_r18.md#复现) · [制样和台架](dual_axis_bench_r14.md) · [走线](chassis_power_r7.md#滑环定子到电子件的进线)
