# Windows · SolidWorks 结构设计交接

独立交接分支 `handoff/windows-solidworks` 继承 SwarmBots 基线 `6e9ead4`。Git 工作区根目录保留 `GOAL.md` 和 `CODEX_TASK.md`，`swarm-bots/` 保留源码，`swarm-bots/runs/mechanical_design_300g/` 保留当前机械分析的数据链、原厂 STEP、首件文件与实测表。依赖环境在 Windows 上用 `uv.lock` 重建。

## 先在 SolidWorks 打开这些文件

以下路径相对于工作区内的 `swarm-bots/`。STEP 的长度单位为 **mm**，导入时保留文件单位，之后用量测确认基准。

| 用途 | 文件 |
| --- | --- |
| 固定四腿位置、机架和足端基准 | [R18 四腿零位总装 STEP](../../runs/mechanical_design_300g/r18_foot_datum/r18_four_leg_datum_assembly.step) |
| 建立可编辑的 1 号腿与双轴台架 | [R23 单腿台架总装 STEP](../../runs/mechanical_design_300g/r23_first_article/leg_1_neutral_on_bench.step) · [43 个分件及坐标系清单 CSV](../../runs/mechanical_design_300g/r23_first_article/first_article_parts.csv) |
| 制作动态试验工装 | [R24 Yaw 工装](../../runs/mechanical_design_300g/r24_yaw_dynamic_adapter/adapter_with_foot_and_tube.step) · [R25 Pitch 加长轴](../../runs/mechanical_design_300g/r25_pitch_dynamic_adapter/pitch_dynamometer_shaft.step) · [R26 对中测量模板](../../runs/mechanical_design_300g/r26_bench_alignment/alignment_measurements.json) |
| 建立电子件和线束布局 | [R27 电子件空间 STEP](../../runs/mechanical_design_300g/r27_power_layout/r27_verified_electronics_pockets.step) · [R28 定子出口障碍物及报告](../../runs/mechanical_design_300g/r28_stator_routes/) |
| 导入采购件外形 | [`vendor_inputs/`](../../runs/mechanical_design_300g/vendor_inputs/) 下的 Pololu 与 CF12-6 原厂 STEP |

1. **先建立参考总装。** 用 3D Interconnect 打开 R18 和 R23，保留原 STEP 作为基准。当前文件交付的是实体几何。即使 SolidWorks 将总装导入为多实体零件，也可用它核对初始位置，再用 R23 分件重建可动装配。 [SolidWorks STEP 导入帮助](https://help.solidworks.com/2025/english/SolidWorks/sldworks/t_reading_step_iges_acis_sw.htm)
2. **在独立目录建立原生工作版。** 在工作区根目录的 `solidworks/` 保存 `.SLDASM` 和 `.SLDPRT`。固定主体，分别用 Yaw 主轴和 Pitch 横轴建立旋转配合，Yaw 保留连续转动，Pitch 设置 ±120°。用 `first_article_parts.csv` 的 `frame` 列和 R23 零位总装定位分件。需要独立编辑时在工作副本断开 STEP 链接，再逐步补建孔、螺纹、轴肩、挡圈槽和材料属性。 [SolidWorks 3D Interconnect 帮助](https://help.solidworks.com/2025/english/SolidWorks/sldworks/t_turning_3d_interconnect_on_off.htm)
3. **锁定主基准后再改零件。** 主体参考半径 **25.75 mm**，Yaw 到 Pitch 轴距 **20.60 mm**，Pitch 轴到足端对接面 **53.56 mm**，零位球心到足端 **99.91 mm**。四腿保持正四面体布置。足端对接面沿腿端局部 `+Z`，挡肩、孔配合、紧固尺寸以实物测量后的工程图确定。名义 300 g 用于机械预算，CAD 应对实际零件赋材并复核整机质量及质心。 [足端基准与误差预算](foot_datum_r18.md)
4. **首轮校核优先覆盖三种状态。** 检查单腿零位、Pitch ±120° 端位和 17 段整机回折路径。SolidWorks 中用干涉检查和最小间隙检查定位装配问题，修改后的机构继续用 Python 复算两轴误差、制造外偏和运动包络。把完成的分件重新导出 STEP，连同 `.SLDASM`、`.SLDPRT` 和工程图一起留档。 [干涉检查](https://help.solidworks.com/2025/english/SolidWorks/sldworks/t_detecting_interferences.htm) · [间隙检查](https://help.solidworks.com/2025/english/SolidWorks/sldworks/t_Clearances_verifying_in_assemblies.htm)

## 恢复 Git 和 Python 复算环境

把 `Modular_robot_SolidWorks.bundle` 复制到 Windows 的短路径，在 64 位 PowerShell 中离线克隆。直接复制含 `.git` 的工作区也可打开 Git 历史，此时从 `git status` 开始检查。

```powershell
git clone -b handoff/windows-solidworks .\Modular_robot_SolidWorks.bundle Modular_robot_SolidWorks
Set-Location .\Modular_robot_SolidWorks
git status --short --branch
Set-Location .\swarm-bots
```

URDF 的哈希参与 checkpoint 兼容检查，原厂 STEP 和上游报告的哈希参与 CAD 输入校验。Git 属性固定源码 URDF 的行尾，归档的 STEP 和报告按原始字节版本化。

```powershell
uv python install 3.13
uv sync --locked --inexact --extra dev --extra plot
uv pip install --python .\.venv\Scripts\python.exe -r requirements-cad.txt
.\.venv\Scripts\python.exe -c "from OCP.STEPControl import STEPControl_Reader; import shapely; print(shapely.__version__)"
.\.venv\Scripts\python.exe -m pytest -q -m 'not cuda' tests/design_analysis tests/custom_robot tests/test_training_example_outputs.py
.\.venv\Scripts\python.exe -m swarmbots.design_analysis.cli inspect --output runs/windows_check/inspect
```

CAD 脚本直接使用 OpenCascade 的 OCP 接口和 Shapely。两项均已按这次分析的 Linux 环境固定版本，PyPI 提供 CPython 3.13 Windows x64 wheel。此安装命令将 CAD 依赖放入项目 `.venv`，后续同步请沿用 `--inexact`。STEP 可用支持 STEP 的 CAD 软件直接打开。 [OCP](https://pypi.org/project/cadquery-ocp-novtk/7.9.3.1.1/) · [Shapely](https://pypi.org/project/shapely/2.2.0/)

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
| **R28 四路定子线束** | R27 已筛出两处 `16 × 12 × 5 mm` 电子件空间。R28 单段曲线搜索四腿候选均为零。下一步重点验证 3、4 号腿的早转弯与分段路径，再把四条线束一起放入 CAD，复核整周 Yaw、Pitch ±120°、0.50 mm 净空和至少 2.50 mm 的弯曲半径。 |
| **R23–R26 单腿样机** | 用 `first_article_parts.csv`、单腿 STEP 和双轴加载工装推进 1 号腿首件。R26 对中表仍待填实测。按顺序验收静载、回差、带载中心距、动态温升、滑环压降与通信。 |
| **整机供电、连接器与载荷** | 完成主控和机载电源布局、主动足端连接器及台架拉剪弯扭测试。实物称重后更新质量、质心与惯量，复算实际构型载荷，再推进控制策略训练。 |

复跑当前 R28 基线。`Route candidates [0, 0, 0, 0]` 表示本轮复现了尚未接通四路的状态，报告用于继续排查。

```powershell
.\.venv\Scripts\python.exe examples\mechanical_route_stator_leads.py `
  --corridor runs/mechanical_design_300g/r28_stator_routes/r28_stator_corridor.json `
  --pockets runs/mechanical_design_300g/r27_power_layout/r27_power_layout.json `
  --output runs/windows_check/r28_stator_routes
```

R18–R28 的上游生成步骤使用机械文档中的参数。原厂输入在 `runs/mechanical_design_300g/vendor_inputs/`，`--motor-step` 指向 `pololu-3068.step`，这是 R3 已校核的无编码器 CAD 外形。实际首件的 Yaw 电机候选仍为 #4796。`--pitch-step` 指向 `cf12.step`。 [装配链](foot_datum_r18.md#复现) · [制样和台架](dual_axis_bench_r14.md) · [走线](chassis_power_r7.md#滑环定子到电子件的进线)
