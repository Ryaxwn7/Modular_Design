# R8 Pitch 支承与电池占位

R8 沿用 Pololu #4796、CF12-6 和 R7 的机身骨架。以原 Pitch 轴为基准更换两侧的标准轴承占位、保留连续 Yaw 与 Pitch ±120°，同时用 R7 总装筛查机载供电空间。 [R7 骨架和供电](chassis_power_r7.md) · [R6 四腿装配](four_leg_integration_r6.md) · [R9 短轴传扭和装配](pitch_retention_r9.md)

## Pitch 支承与侧向载荷

| 部位 | 候选硬件 | Pitch 局部 Y 尺寸 |
| --- | --- | --- |
| 驱动侧 | NMB DDL-1050，5 × 10 × 3 mm，目录基本静额定载荷 276 N | 轴承 Y = 19.25 至 22.25 mm，轴套座外径 12 mm |
| 被动侧 | NMB DDL-850，5 × 8 × 2 mm，目录基本静额定载荷 130 N | 轴承 Y = −17.30 至 −15.30 mm，轴套座外径 10 mm |
| 两段轴 | Ø5 mm 钢短轴，驱动侧由齿轮伸入叉架，被动侧止于舵机外侧 | 驱动轴 Y = 16.10 至 24.65 mm，被动轴 Y = −19.10 至 −15.15 mm |

轴承按厂家尺寸用实体包络建模。铝支架加厚两侧座体，叉架按轴承套和支筋包络开圆周让位，轴向名义间隙取 0.15 mm。驱动侧叉耳外端加长 0.8 mm，将驱动结合长度保留在 2.25 mm。局部叉耳尺寸变化未移动关节与足端基准。短轴 STEP 提供圆柱几何，齿轮和叉架的止转接口、轴向保持、配合公差及防尘仍需首件设计。 [DDL-1050 原厂规格](https://product.minebeamitsumi.com/en/product/category/bearing/miniature_small/parts/DDL1050.html) · [DDL-850 原厂规格](https://product.minebeamitsumi.com/en/product/category/bearing/miniature_small/parts/DDL850.html)

按 18 齿、模数 0.5、20° 压力角估算。取齿轮、驱动侧轴承和叉耳结合中心的轴向位置分别为 17.6、20.75、23.525 mm，用两处简支反力核对本地悬臂传力。0.26 N·m 和 0.35 N·m 时总啮合力分别约 61.5 N 和 82.8 N，驱动侧轴承反力估算约 131 N 和 177 N。0.35 N·m 下目录静额定值与反力之比约 1.56。该筛选点用于选择承载样件。地面冲击、反向循环、轴承保持和叉架挠度应在实物台架验证。 [DDL-1050 原厂额定载荷](https://product.minebeamitsumi.com/en/product/category/bearing/miniature_small/parts/DDL1050.html)

| 复核项 | 结果 |
| --- | --- |
| 零位与机架 | 传动装配 293 组候选做实体求交，改形件与机架另做实体求交，均无正体积交叠 |
| 同腿 Pitch 扫掠 | −120° 至 +120° 按 2.5° 采样，97 个姿态、1,067 次实体复核，均无正体积交叠 |
| 改形件对固定部件 | 每腿 3,528 个 Yaw/Pitch 网格姿态，1,916 组候选实体复核均无正体积交叠 |
| 历史回折 | 跨腿实体复核无正体积交叠 |
| STEP 回读 | 单腿支承装配回读 22 个实体，叉架、支架和两只短轴的分件各回读 1 个实体 |
| 质量与分布 | 新支架、叉架和四对钢短轴使 R7 已建账小计增加 8.21 g，达到 254.70 g。零位小计质心相对球心为 `[−0.047, +0.665, +0.087]` mm |
| 按 300 g 预算 | 加 9.04 g Yaw 轴承目录质量和 7.47 g Pitch 轴承实心钢包络预留，共约 271.21 g，尚余 28.79 g。短轴止转和保持件、滑环、足端、电池及电子件继续从该余额计入 |

仅作质量敏感性估算，若给未来电池预留 18.4 g，其他未计件合计剩约 10.39 g。轴承和电机均应按实物称重后更新预算。

## 机身电池占位

以前一版的中心骨架、滑环、四条腿和原足端基准为对象，搜索四个体面法向、六个棱方向及四个顶点方向。每种外形枚举 120,960 个位置与朝向，保留最大半径 78 mm 内的结果。保留原零位任意三足着地的筛选使用四个支撑平面，其至机身中心距离约 33.30 mm，电池外形另留 1.0 mm 名义余量。包络先做固定件分离检查，通过的候选用 15° 和 5° 网格与单腿扫掠复核，筛选间隙取 0.5 mm。此结果覆盖选定采样和包络，连续位置、姿态和装配路径需单独验证。

BETAFPV 的 300 mAh 2S 参考电池外形 45 × 17 × 12 mm、质量 18.4 g。保护板、出线和插头用 61 × 19 × 14 mm 的工程占位比较。保留三足支撑面的采样中，两种外形均未通过固定件筛选。放开支撑面约束，在给定半径内的运动采样中也均无通过位置。29 × 16 × 11 mm 的纯包络有外置通过点，最近点外轮廓半径约 75.3 mm，侵入某一原三足接地平面约 40.2 mm。该点用于说明空间冲突。 [BETAFPV 电池规格](https://betafpv.com/products/300mah-2s-lipo-battery-2pcs)

分体方案的单块 23 × 15 × 7 mm 占位有 487 个固定件筛选通过点，扫掠后为零。把每块外形再缩至 16 × 12 × 5 mm，可在机身两处同时布置，外轮廓半径各约 34.50、35.02 mm，三足平面最小余量各约 2.80、6.83 mm。两处位置提供外形目标，未包含电芯正负极引线和保护件布局。

两处小包络也已代入 R8 Pitch 改形。包络彼此分离下界 10.54 mm。5° 网格最小分离下界分别为 1.74 和 1.25 mm。以角区间中点的分离平面扣除 Yaw 和 Pitch 的转动弦长上界，再细分未证实区间，覆盖了各腿连续角度范围。两处均无未证实区间。保守的连续分离下界约为 0.054 和 0.00064 mm，工程公差与线束布置仍需单独留余量。

同尺寸供应商例子 PD451214H15 约 14 × 12 × 4.5 mm、30 mAh、15C，目录持续电流约 0.45 A。两只串联后的持续电流仍约 0.45 A，远低于 R7 的 4.65 A 整机工作点估算。机载电池当前没有同时满足供电与布置的确认方案。单腿带载样机按外接限流电源推进，同时以实测步态电流决定后续电源和电池舱是否需要重排。 [分体电芯目录](https://www.pdbattery.com/high-rate-rc-lipo-battery-cell-list.html) · [R7 供电估算](chassis_power_r7.md#连续-yaw-供电接口)

## 复现

两个 STEP 与 R3 校验和匹配，R7 JSON 对应已验证骨架。两个脚本从 `swarm-bots` 根目录运行，环境需可导入 OCP 与 Shapely。

```bash
PYTHONPATH=.:/path/to/cad/site-packages .venv/bin/python examples/mechanical_pitch_support.py \
  --urdf runs/mechanical_design_300g/generate/robot.urdf \
  --r3-report runs/mechanical_design_300g/pololu_r3_checked/r3_yaw_study.json \
  --r7-report runs/mechanical_design_300g/r7_chassis_verified/r7_chassis.json \
  --motor-step /path/to/mmgm-cb.step --pitch-step /path/to/cf12.step \
  --output runs/mechanical_design_300g/r8_pitch_verified
```

复现电池筛选时以 `examples/mechanical_packaging.py` 运行相同输入，把输出目录改为 `runs/mechanical_design_300g/r8_battery_verified`。在 Pitch 支承脚本中增加 `--battery-report runs/mechanical_design_300g/r8_battery_verified/r8_battery_search.json`，可对两处小包络在 R8 联合几何上做连续角区间检查。
