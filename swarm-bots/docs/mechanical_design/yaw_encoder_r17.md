# R17 连续 Yaw 输出角编码器

R17 为 Pololu #4796 的减速后 Yaw 主轴增加 **MPS MA600A 侧轴读头和沿直径充磁的单对极磁环**。输出角直接在 Yaw 主轴读取，可配合反向加载测量传动回差。Pitch 继续用 CF12-6。四面体拓扑、关节中心、Yaw 连续旋转、Pitch ±120° 和名义足端基准沿用 R16。 [R16 四腿装配](harness_clearance_r16.md) · [MA600A 规格](https://www.monolithicpower.com/en/ma600a.html)

## 输出侧安装

| 部件 | 首件尺寸与安装 |
| --- | --- |
| 磁环 | 外径 14.50 mm，内径 9.00 mm，厚 2.00 mm。磁化方向沿一条直径，圆周上只有一对极。采用定制 N35 NdFeB 候选，进货核对磁化方向、尺寸、批次和磁性能。 |
| 磁环座 | 空心主轴外径约 8 mm。磁环座孔径名义 8.09 mm，由下沿形成轴向定位，薄胶层固定并设零位对线记号。磁环位于 Yaw 局部 Z = 8.20–10.20 mm。从拆下 Pitch 支架、转子线束尚未端接的轴外端滑入。穿线孔 Ø5 mm，R12 两侧轴承与挡圈沿用。 |
| 固定读头 | QFN-16 最大外包 3.10 × 3.10 × 1.05 mm，含焊接余量。7.10 × 4.36 × 0.60 mm PCB 裸板占位，敏感点名义在半径 10.20 mm、Z = 9.20 mm。芯片敏感点距封装顶面名义约 0.30 mm，芯片平面与磁环平行。 |
| 固定支架 | 1 mm 厚底脚落在 R12 上轴承压盖。把相应 M1.6 × 3 螺钉替换为 M1.6 × 4 沉头件，CAD 保留原螺钉尖端平面，沉头与支架顶面齐平。首件实测螺钉头高、有效牙长、支架防转和压盖保持。PCB 在固定侧点胶固定，预留出线段。 |

磁环曾尝试位于 Pitch 支架外侧，该处的环形占位与支架实体干涉。选定位置的磁环与 R14 静载力臂共用裸轴。先按 R14 完成静载，取下力臂后安装磁环，完成多圈角度校准与动态带载测试。拆装编码器后重新核对零位、磁环跳动和 Pitch 零位。 [侧轴布置](https://www.monolithicpower.com/en/learning/resources/using-magalpha-rotary-magnetic-sensors-in-side-shaft-mode) · [MA600A 原厂数据手册](https://www.monolithicpower.com/en/documentview/productdocument/index/version/2/document_type/Datasheet/lang/EN/sku/MA600A) · [R14 台架](dual_axis_bench_r14.md)

四腿的读头统一装在各自 Yaw 局部 180° 方位。磁环外侧到芯片外壳的名义间隙为 **1.40 mm**，磁环座下沿与挡圈包络之间为 **0.14 mm**。磁环座从轴外端进件的 25 个采样均无干涉。每腿 3,528 个 Yaw/Pitch 组合姿态和 72 个纯 Yaw 姿态相对新增编码器部件的采样检查，合计 5,320 个包络候选进入实体求交，均无正体积交叠。读头装好且磁环移除时，R14 静载力臂局部 0° 的最终就位姿态通过实体检查。沿该方向侧向进件时，后夹爪会经过读头电路板的空间。首件的夹爪进件及编码器安装顺序以最新台架复核为准。 [单腿分件与静载工装](dual_axis_bench_r14.md#首件分件-cad)

补充检查把整套磁环相对固定读头沿径向移动 ±0.25 mm、轴向移动 ±0.15 mm。9 个位置均无实体交叠，最小间隙为 **0.85 mm**，位于磁环与 PCB 外形之间。STEP 已重新导入并核对 8 份分件、四腿安装位置的 32 个实体、单腿总装的 99 个实体。

## 磁场和接口

MA600A 由固定侧 3.3 V 供电，通过 SPI 回读，走线留在机身侧。四颗芯片的静态供电估算为 30 mA。上电直接恢复本圈绝对角，运行时按连续帧累计圈数，跨断电保存圈数由整机状态管理。样机先用独立片选并按原厂推荐退耦，后续结合四腿线缆长度验证时钟边沿、掉帧和控制器连接。板级布线、插接和整机线束的正式尺寸仍待确定。 [MA600A 产品页](https://www.monolithicpower.com/en/ma600a.html) · [SPI 接口与多圈计数](https://www.monolithicpower.com/en/documentview/productdocument/index/version/2/document_type/Datasheet/lang/EN/sku/MA600A)

均匀磁化自由空间模型对磁环内外圆柱面作积分。用 MPS 侧轴算例的已发表结果作软件交叉验证。名义 N35 余磁取 1.195 T。2 mm 磁环在读头处的径向与切向幅值为约 72.2 和 25.3 mT，幅值比约 2.85，可作为 BCT 初调输入。144 组公差场点覆盖 1.17–1.22 T、直径 ±0.05 mm、高度 ±0.05 mm、读头径向 ±0.25 mm 和轴向偏移至 0.35 mm。2 mm 磁环的计算场幅覆盖约 21.5–86.9 mT。附近钢挡圈、轴承、螺钉、磁环退磁偏差、其他电机磁体和工作电流引起的磁场均需在整套样件上实测。 [MPS 侧轴算例](https://www.monolithicpower.com/en/learning/resources/using-magalpha-rotary-magnetic-sensors-in-side-shaft-mode) · [MA600A 校准应用笔记](https://www.monolithicpower.com/en/an245-calibration-of-the-ma600a)

1.5 mm 薄环在相同读头位置做了同样的自由空间筛选，计算场幅约 16.1–67.4 mT，四只磁环本身可减约 1.52 g。该方案需把薄环轴向居中后验证强度、实际最小场幅与整周角度误差。首件以 2 mm 环做带钢件和驱动通电的基线。

首件用外部角度基准分别正转、反转逐 5° 记录，校准幅值比和零点，再查整周误差、重复上电、过零和至少三圈连续转动。同步记录 Pololu 启动、带载、CF12-6 扫掠、相邻腿驱动和热稳态行为，核对 CF12-6 位置回读是否受新增磁环影响。首轮角度误差筛选值暂取 0.5°，后续由实际对接公差确定。0.5° 在 51.5 mm 力臂处相当于约 0.45 mm 切向偏差。 [MPS 整周校准方法](https://www.monolithicpower.com/en/an245-calibration-of-the-ma600a)

## 质量

每只 2 mm 磁环约 **1.52 g**。扣除替换的原螺钉后，支架、套环、电路板及线束预留使每腿净增 **1.76 g**，四腿净增约 **7.03 g**。尼龙轴承架预算小计 **290.37 g**，铝轴承架为 **299.45 g**。最终足端、主控和机载电源单列待装。300 g 作为质量参考，保留同几何铝架用于首件刚度验证。以台架测得的载荷间隙、变形、回差和实际总质量选定材料。 [R16 基线质量](harness_clearance_r16.md#质量与制样)

## 复现

从 `swarm-bots` 根目录执行，环境需可导入 OCP 和 Shapely。输出磁环、磁环座、读头支架等分件 STEP、四腿编码器位置、单腿装配、检查 JSON 和台架记录表。

```bash
PYTHONPATH=.:/path/to/cad/site-packages .venv/bin/python examples/mechanical_yaw_encoder.py \
  --urdf runs/mechanical_design_300g/generate/robot.urdf \
  --r3-report runs/mechanical_design_300g/pololu_r3_checked/r3_yaw_study.json \
  --r7-report runs/mechanical_design_300g/r7_chassis_verified/r7_chassis.json \
  --r10-dir runs/mechanical_design_300g/r10_pitch_interfaces_verified \
  --r11-dir runs/mechanical_design_300g/r11_drive_lightening_final \
  --r12-dir runs/mechanical_design_300g/r12_yaw_retention_final \
  --r13-dir runs/mechanical_design_300g/r13_slip_ring_mount_revised \
  --r15-dir runs/mechanical_design_300g/r15_pitch_harness \
  --motor-step /path/to/mmgm-cb.step --pitch-step /path/to/cf12.step \
  --output runs/mechanical_design_300g/r17_yaw_encoder_verified
```
