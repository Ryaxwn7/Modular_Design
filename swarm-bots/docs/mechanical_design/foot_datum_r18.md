# R18 足端对接基准试件

R18 将 R16 的足端圆柱占位替换成带定位榫的实体试件，与 R17 编码器、滑环和四腿机构装到同一总成。试件用于名义对接面的几何验证、足端静载与重复装配。实际自锁、断开、供电和通信接口继续按后续连接器设计验证。 [R16 整机线束](harness_clearance_r16.md) · [R17 编码器](yaw_encoder_r17.md)

## 机械接口

| 特征 | 首件尺寸 |
| --- | --- |
| 坐标基准 | Pitch 下段坐标原点和方向沿用 URDF，足端接触面垂直局部 Z，面中心在 Z = 53.56 mm |
| 圆盘 | 最大直径 13.70 mm，圆盘背面 Z = 51.50 mm，轴向厚 2.06 mm，两端倒角，正面平面直径 13.00 mm |
| 连接榫 | 截面 2.20 × 2.20 mm，伸入碳管 7.00 mm，榫中心 X = −2.00 mm、Y = −3.25 mm |
| 碳管接口 | 原碳管 4.00 × 4.00 mm、壁厚约 0.80 mm，名义内孔 2.40 × 2.40 mm，四面各有 0.10 mm 胶层空间 |

试件用 7075 铝作为刚度验证候选，圆盘和榫采用一体加工。以正面平面作对接基准，从背面加工偏置榫。榫根保留刀具圆角，量实物碳管内孔和端面后处理内口倒角并做干装。固化在平板上保压，碳管切口靠合圆盘背面，保持原对接中心和面法向。加载先做低载检查，再验证端面偏载时的管口剥离、榫根塑性变形与胶接转动。几何校核不含胶层的剥离和冲击。

CAD 用 R16 原圆盘包络和碳管内孔分别验证外盘与榫的包含关系。装入方向沿局部 −Z，由外侧向内试插 8 mm。对接按所有足端处于零位、两机端口正对的条件校核，配对端口的面从两侧接近，终点保持原 URDF 对接基准。

## 整机几何结果

- 33 个进件采样点均无实体交叠。零位四个对接面中心距球心均为 **99.91 mm**。每个端口除了对接圆盘，整机在该端口面后方至少有约 **2.06 mm** 的轴向余量。两台零位整机沿一对端口的共法线直线接近时，各自保持在对接平面的两侧。该结论覆盖四端口任意配对及绕对接轴的相对转角，前提是端口法线正对且面中心对齐。
- 历史回折姿态及其 ±0.75° 单关节扰动中，新足端未出现跨腿交叠。原姿态下最接近的是 1 号足端与 4 号叉架，实体间隙约 **1.08 mm**。
- 546 个全机姿态中，检查了 171 个含足端的跨腿实体候选，15 个姿态存在足端交叠。最深的样本是 Yaw 全零、Pitch 为 `[−120°, +120°, −120°, +120°]`，2、4 号足端交叠约 **41.39 mm³**。这里保留 ±120° 的单轴行程，跨腿组合按实际动作路径安排，几何包络复核应覆盖相邻叉架和足端。
- 重新导入 STEP 并核对了 394 个总装实体。足端分件回读为一个有效实体。

## 满行程回折路径

在四条腿 Pitch 零位时，将 Yaw 从零位同步调到 **[−45°, +135°, −75°, +165°]**，按 1 至 4 号腿排列。固定该组 Yaw 后，使四条腿的 Pitch 从零角以相同进度转向各自的 +120° 或 −120° 端点。零位预转和 16 种转向组合共 17 段。对每段中的跨腿足端、碳管、叉架，以区间中点投影间隙扣除两实体的最大转动弦长，必要时细分区间。全路径保守间隙下界约 **0.54 mm**，Yaw 预转段约 **8.64 mm**。

R18 的上述间隙覆盖所列三个远端部件的同步动作。首件需量执行器同步误差、碳管端位与带载变形。

R19 调用完整的 394 实体版本，复核 Yaw 预转及随后的 16 段 Pitch 行程。Yaw 预转段覆盖 70,778 对跨腿及对机架的随动实体，Pitch 每段覆盖 11,230 对。对几何长宽变化较大的主轴分段求包络，五个接近的转动件与固定件组合通过全周圆柱包络核对。17 段均通过 **0.50 mm** 间隙筛选，模型保守下界为 **0.500 mm**（Yaw）和 **0.507 mm**（16 段 Pitch 中最小值）。该结果适用于名义 CAD 和规定的同步动作。各腿内部的轴承、齿轮啮合和线束配合使用单腿检查，装配后仍需实测动作间隙与带载挠度。

## 首件同步误差与装配偏差

R20 在同一条路径上允许各腿的输出侧 Yaw 和 Pitch 独立偏离名义角。检查同时覆盖应当保持的轴，例如回折时固定在预转角的 Yaw。由各实体至关节轴的最大距离计算两轴误差可能造成的位移，再给两个实体分别扣除相对名义 CAD 的外偏量。外偏量包含制造、装配、线束位置和本工况下的带载变形。剩余间隙的筛选目标取 0.10 mm。

在 394 个名义 CAD 实体上分别按每轴 ±0.25° 和 ±0.50° 校核，两组各 17 段均通过。每组均给两个实体各预留 0.10 mm 外偏量。±0.50° 条件下，跨腿及对机架的保守净空下界约为 **0.10007 mm**。首件记录表采用 ±0.50° 条件，为每段正向和回程各留一行，共 34 行。

台架在同一时间基准下记录公共动作进度和八个输出侧角度。Yaw 使用校准后的输出编码器，Pitch 以外部角度基准在负载侧量测，CF12-6 回包一并留存。比较的是每轴实际角度和该时刻公共进度对应的参考角。使用离散采样时，记录各轴实际输出速度上界及参考速度上界，将两者之和乘以最大采样间隔的一半计入每轴误差，再加量测不确定度。实际角度应保持在关节行程内。

逐段低速正向与回程检查，用同一装配和载荷条件标注输出角误差、外偏量和最小实测间隙。后续增加载荷时重新测量变形及同步误差。轴承游隙、齿轮回差和传动啮合仍按单腿台架程序验收。 [双轴台架](dual_axis_bench_r14.md) · [Yaw 输出角校准](yaw_encoder_r17.md)

## 质量与试件验证

每个铝试件约 **0.93 g**，四件约 **3.74 g**。R7 的 9.04 g 目录预算已经覆盖八只 Yaw 主轴承和四只 MR63ZZ 小齿轮支承。R21 分件表已按 0.99 g 主轴承预留加法兰余量、0.28 g 每只 MR63ZZ 重新分配，去掉了小齿轮支承重复计入的 **1.66 g** 钢环包络。足端试件用来验证对接几何，最终连接器、主控和机载电源按实际配置称量。300 g 继续作为载荷与质量预算的参考。 [R7 轴承预算](chassis_power_r7.md)

| 总装预算 | 尼龙轴承架 | 铝轴承架 |
| --- | ---: | ---: |
| 中心机架 | 4.46 g | 4.46 g |
| 四腿的 Yaw 固定侧 | 79.92 g | 89.00 g |
| 四腿的 Yaw 随动侧，含 Pitch 舵机 | 181.10 g | 181.10 g |
| 四腿的 Pitch 随动侧，含碳管和足端试件 | 28.63 g | 28.63 g |
| 合计 | **294.11 g** | **303.18 g** |
| 零位质心相对球心 `[X, Y, Z]` | `[−0.030, +0.620, +0.045]` mm | `[−0.035, +0.610, +0.051]` mm |
| 17 段回折终点中最大质心偏移 | 0.85 mm | 0.83 mm |

R21 用同一总装重建分件账本。钢铝零件、尼龙结构和碳管按 CAD 体积和材料密度估算，电机按整件标称质量，轴承和线束的预留保留来源。轴承内外圈、滑环出线和编码器占位按其整件或预留项计重。脚本用 URDF 正运动学转换每件质心，质心结果对应表中所列装配和姿态。CSV 有 314 条估算或预留记录和 4 条待补件记录，实测列留空。正式足端装上时，称量新件并扣除被替换的试件。

整机零位质心可用任意三足支撑下的称重反力验证。三只称台去皮后分别记录各足反力，用实测接触点坐标按反力加权，得到该落地姿态下的质心投影。换到另一组非平行支撑面重复，利用两个投影恢复相对机身球心的三维质心，再用剩余两组支撑面复核。外接线应有独立支承并留松弛，记录有线和线缆脱开时的总重差。限位块或锁定件若用于保持零位，需称量并扣除其质量和力矩。

## 复现

从 `swarm-bots` 根目录执行，环境需可导入 OCP 和 Shapely。输出加工分件、含编码器的四腿总装和几何、装配、质量报告。

```bash
PYTHONPATH=.:/path/to/cad/site-packages .venv/bin/python examples/mechanical_foot_datum.py \
  --urdf runs/mechanical_design_300g/generate/robot.urdf \
  --r3-report runs/mechanical_design_300g/pololu_r3_checked/r3_yaw_study.json \
  --r7-report runs/mechanical_design_300g/r7_chassis_verified/r7_chassis.json \
  --r10-dir runs/mechanical_design_300g/r10_pitch_interfaces_verified \
  --r11-dir runs/mechanical_design_300g/r11_drive_lightening_final \
  --r12-dir runs/mechanical_design_300g/r12_yaw_retention_final \
  --r13-dir runs/mechanical_design_300g/r13_slip_ring_mount_revised \
  --r15-dir runs/mechanical_design_300g/r15_pitch_harness \
  --r17-dir runs/mechanical_design_300g/r17_yaw_encoder_verified \
  --motor-step /path/to/mmgm-cb.step --pitch-step /path/to/cf12.step \
  --output runs/mechanical_design_300g/r18_foot_datum
```

复核回折路径时使用同一 URDF 和同一批 Pitch 实体。移除 `--yaw-deg` 可重新搜索 Yaw 相位。

```bash
PYTHONPATH=.:/path/to/cad/site-packages .venv/bin/python examples/mechanical_foot_phases.py \
  --urdf runs/mechanical_design_300g/generate/robot.urdf \
  --r10-dir runs/mechanical_design_300g/r10_pitch_interfaces_verified \
  --r11-dir runs/mechanical_design_300g/r11_drive_lightening_final \
  --pitch-step /path/to/cf12.step \
  --foot-step runs/mechanical_design_300g/r18_foot_datum/r18_datum_foot.step \
  --yaw-deg -45 135 -75 165 --margin-mm 0.5 \
  --output runs/mechanical_design_300g/r18_foot_datum/r18_folding_phases_margin.json
```

复核其余跨腿和机架间隙时，用 `examples/mechanical_assembly_motion.py` 替换第一条命令的脚本，加入 `--margin-mm 0.5 --all-stages`，并将 `--output` 指向 `runs/mechanical_design_300g/r19_assembly_motion/r19_half_mm_strokes.json`。该命令默认采用本节预转角。可用 `--stages 0` 单独校核预转段。

复现误差校核时，使用上述整机命令，指定 `--yaw-error-deg`、`--pitch-error-deg` 和 `--part-error-mm`，将 `--margin-mm` 设为 0.10。17 段均通过时，可用 `--acceptance-csv` 导出正向和回程的 34 行实测模板。

生成逐件质量表时，用 `examples/mechanical_mass_budget.py` 替换第一条命令的脚本，输出到 `runs/mechanical_design_300g/r21_mass_budget`。JSON 记录两种轴承架材料的估计质量、质心和计算依据，CSV 供首件称量。
