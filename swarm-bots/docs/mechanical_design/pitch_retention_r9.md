# R9 Pitch 传扭与轴向保持

首台外接电源样机使用 Pololu #4796 驱动 Yaw，使用 Waveshare CF12-6 驱动 Pitch。Pitch 保留 9 mm 中心距、原关节中心和 ±120° 行程。R9 在 R8 的双轴承支承上加入可拆式齿轮、D 形驱动轴、带双平面的钢套、横销和 E 形挡圈。 [Yaw 选型与测试](yaw_bench_r5.md) · [Pitch 轴承](pitch_bearings_battery_r8.md) · [R10 舵盘与轴承压盖](pitch_interfaces_r10.md)

## 传力与装配

| 部件 | 名义尺寸和作用 |
| --- | --- |
| 主动与从动齿轮 | 18/18 齿，模数 0.5，压力角 20°，齿宽 3 mm，齿面局部 Y = 16.10–19.10 mm。舵机侧采用 Ø4.95 mm 圆孔占位，花键连接仍需定尺。 |
| 驱动短轴 | Ø4.98 mm 穿过 Ø5 mm 轴承内圈。D 平面距轴心 1.69 mm，过槽后的齿轮有效结合长 3.06 mm。从动齿轮 D 孔的平面距轴心 1.73 mm。 |
| 挡圈与齿轮凸台 | DIN 6799 的 3.2 mm 槽规格，槽宽 0.64 mm，槽外保留 1.00 mm 轴头。挡圈厚 0.60 mm，外径按 7.30 mm 包络。直径 6.20 mm 的齿轮凸台面对驱动侧内圈。 |
| 驱动套与叉耳 | 钢套外径 8.30 mm，两平面相距 6.60 mm，直接传扭至叉耳。钢套凸台面对驱动侧内圈。Ø1.50 × 10 mm 横销连接短轴和钢套，叉耳留 Ø1.68 mm 装拆通孔。 |
| 被动侧 | Ø4.98 mm 独立短轴配 Ø1.00 × 10 mm 横销，侧向载荷经 DDL-850 座回传。 |

横销尺寸可采用目录件。首件需按实测轴销公差确定钢套孔的固定配合，叉耳通孔留装拆间隙。挡圈 STEP 用外廓和开口宽度描述装配空间。 [挡圈外廓与槽宽](https://arconring.com/wp-content/uploads/2025/06/E-Ring-D1500-DIN-6799.pdf) · [DIN 6799 适用轴径](https://www.dueemmesidol.it/en/products/retaining-rings/din-6799/) · [圆柱销规格](https://www.automotioncomponents.co.uk/media/files/datasheet/amech.apin.pdf)

DDL-1050 的目录内圈参考直径为 6.40 mm，倒角最小尺寸为 0.10 mm。Ø6.20 mm 凸台对 Ø5 mm 轴孔提供 0.60 mm 径向台肩，超过 NMB 通用小轴向载荷设计表给出的 0.40 mm 起点。该检查只适用于目录名义尺寸。首件还需确认端面垂直度、凸台根部圆角和轴承盖间隙。 [DDL-1050 目录](https://product.minebeamitsumi.com/en/product/category/bearing/miniature_small/parts/DDL1050.html) · [NMB 轴肩设计](https://product.minebeamitsumi.com/en/technology/bearing/ballbearings_cat-3_004-11.html)

先装支承和叉架，从侧面放入从动齿轮。将 D 面对准，从驱动侧轴承外侧推入短轴。装入钢套，从另一侧推入被动短轴，再装两枚横销。E 形挡圈横向推入槽内。舵机侧小齿轮须留到从动齿轮就位后安装。CAD 检查了七条零件通过路径及两枚销的最终位置。卡簧夹具和冲子还需按实际操作空间选取。

从动齿轮经 D 形短轴、横销和双平面钢套把扭矩传给叉架，侧向力经两侧支承回到支架。以 0.35 N·m 为计算点，按 2 mm 等效力臂估算的横销平均双剪应力约 49.5 MPa，按半侧 D 平面计算的名义接触压强约 68.4 MPa。台架应复核销的弯曲、齿轮孔口压痕、叉耳变形和循环后的滑移。

## CAD 复核和质量

| 复核项 | 结果 |
| --- | --- |
| 名义轴向游隙 | 检查 −0.08、−0.05、0、+0.05、+0.08 mm。±0.05 mm 内无正体积交叠，超程两端均首先触及驱动侧轴承。负向由钢套凸台止挡，正向由从动齿轮凸台止挡。名义总游隙 0.10 mm。 |
| 齿形啮合 | 中心距 8.97、9.00、9.03 mm 与相位偏移 −0.05°、0、+0.05° 组合内采样 1,305 次。无齿形交叠，全组最小轮廓距离 0.0215 mm。 |
| 四腿零位及历史回折 | 零位 341 组实体求交，历史回折 12 组跨腿实体求交，机架与改形件另做零位检查，均无正体积交叠。 |
| 同腿与固定件运动 | 同腿 Pitch 的 97 个姿态中有 1,242 组候选做实体求交。每腿 3,528 个角度网格姿态复核改形件与固定件，四腿合计 1,916 组候选做实体求交。均无正体积交叠。 |
| 输出回读 | 单腿装配 26 个实体，九个分件各 1 个实体。 |

齿形复核使用名义几何和共轭啮合相位，轮廓距离用于几何筛选。运动表覆盖所列采样和历史回折构型，四腿同时运动的其他构型与实际公差需要结合样机复核。

每腿九个 R9 分件合计约 **6.96 g**。钢制分配为齿轮副 2.01 g、两根轴 1.93 g、驱动钢套 0.46 g、两枚销和挡圈 0.33 g。尼龙叉架为 2.22 g。四腿净减少 0.21 g，整机已建账小计约 254.49 g，零位小计质心相对球心为 `[−0.048, +0.667, +0.088]` mm。

计入 Yaw 目录轴承质量和 Pitch 钢包络储备后，质量预算达到 **271.01 g**，距 300 g 约 **28.99 g**。该余额还需容纳轮毂连接、滑环、实际紧固件、足端、供电和电子件。CF12-6 四只按 84 g 计的基准存在约 ±8 g 的规格范围，应以实物称量收敛。当前电池定位与工作电流仍需进一步闭合，首台样机采用外接电源。 [R8 电池占位](pitch_bearings_battery_r8.md#机身电池占位)

## 样机验收顺序

1. 量 CF12-6 的 25T 花键外径、齿高、可啮合长度、台阶端面和中心螺钉。当前官方 STEP 的轴输出包络至局部 Y 约 15.1 mm，主动轮齿面从 Y = 16.1 mm 起。需要定尺带跨接段的花键轮毂及紧固方式，并补做拆装与扫掠校验。 [CF12-6 原厂图及规格](https://docs.waveshare.com/CF12-6_Servo)
2. 以实际轴承、销和挡圈做一套配合样件，记录空载转动阻力、装配后的轴向游隙、挡圈拉脱、轴承外圈保持和两方向卸载回零。分别称量齿轮、两根轴、钢套、叉架和保持件。
3. 用 6 V Yaw 与 7.4 V Pitch 各自限流供电。在两方向记录关节侧 0.26 N·m 持续工况与 0.35 N·m 短时工况的电流、速度、温升和回差。同步记录 Yaw 多圈和 Pitch 全行程联动时的插头电压与总线错误。小齿轮跨接段、轴承保持和首件负载结果是批准四腿制件的条件。 [台架加载方法](yaw_bench_r5.md#台架筛选) · [滑环与配电](chassis_power_r7.md#连续-yaw-供电接口)

## 复现

从 `swarm-bots` 根目录执行，环境需可导入 OCP 和 Shapely。上游报告应对应原厂 STEP 的校验和。输出包含单腿 STEP、九个改形分件和 JSON。

```bash
PYTHONPATH=.:/path/to/cad/site-packages .venv/bin/python examples/mechanical_pitch_retention.py \
  --urdf runs/mechanical_design_300g/generate/robot.urdf \
  --r3-report runs/mechanical_design_300g/pololu_r3_checked/r3_yaw_study.json \
  --r7-report runs/mechanical_design_300g/r7_chassis_verified/r7_chassis.json \
  --r8-report runs/mechanical_design_300g/r8_pitch_verified/r8_pitch_support.json \
  --motor-step /path/to/mmgm-cb.step --pitch-step /path/to/cf12.step \
  --output runs/mechanical_design_300g/r9_pitch_retention_verified
```
