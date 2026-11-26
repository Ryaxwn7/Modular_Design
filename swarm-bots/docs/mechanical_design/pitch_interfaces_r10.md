# R10 CF12-6 舵盘连接与 Pitch 轴承外圈保持

首台单腿样机沿用 Pololu #4796 连续 Yaw 和 CF12-6 Pitch。R10 打通了原厂舵盘到主动轮的传扭、中心螺钉装拆和 Pitch 轴承外圈保持。四面体关节中心、9 mm 的 Pitch 齿轮中心距、±120° 行程及足端基准沿用 R9。 [R9 短轴](pitch_retention_r9.md) · [Yaw 选型与加载](yaw_bench_r5.md) · [R11 驱动减重](drive_lightening_r11.md)

## 舵盘与主动轮

原厂 STEP 的正 Y 舵盘配 25T 花键，端面位于 Pitch 局部 Y = 14.30 mm。八个安装孔在 Ø12 mm 分布圆上，STEP 孔径 1.60 mm。现有短轴接近该分布圆上方，加厚主动轮底板后，中心距 9 mm 的邻轴会限制外圈紧固件。首件仍使用原厂舵盘的花键，将传扭孔移到舵盘的实心区。 [CF12-6 规格](https://docs.waveshare.com/CF12-6_Servo) · [原厂二维图与 STEP](https://docs.waveshare.com/CF12-6_Servo/Resources-And-Documents)

| 接口 | 名义几何 |
| --- | --- |
| 两枚传扭销 | Ø1.50 × 3 mm，中心在原舵盘轴局部 X = ±4.25 mm，Z = 9.00 mm，分布圆 Ø8.50 mm。舵盘 CAD 给 Ø1.54 mm 孔。销在舵盘内啮合 1.90 mm，在钢制主动轮底板内啮合 1.10 mm。最终配合以样件材料和回差实测确定。 |
| 一体主动轮 | 底板 Ø10.70 mm、厚 1.10 mm，桥接段 Ø6.90 mm，外齿保持 18 齿、模数 0.50 和 3 mm 齿宽。底板背面 Ø5.16 mm 让过原厂轴端。 |
| 中心螺钉 | CAD 候选为 M2.5 × 6，螺距 0.45 mm，头部落在 Y = 16.60 mm 座面，从 3 mm 齿宽内通过。相对原厂 STEP，名义螺孔重叠长度约 3.6 mm，距图示钻尖过渡约 1.1 mm。购买或加工前须量原件的螺距、有效牙长和到底尺寸。 |

力由原厂花键进舵盘，经两枚销传入主动轮。中心螺钉夹紧这一叠层，转矩筛选按销的机械传扭计算。0.35 N·m 下，均分载荷时每销约 41 N，对应平均单剪应力约 23 MPa、舵盘孔的名义承压约 14.5 MPa。单销先受力时分别约 47 MPa 和 29 MPa。原厂公开材料及孔的疲劳数据不足，需要实物检验。

主动轮同轴性依赖配钻的销孔，当前 Ø1.54 mm 孔与 Ø1.50 mm 销给 0.02 mm 单边名义间隙，在 Ø8.50 mm 分布圆上单独贡献约 0.54° 峰峰几何回差。样机应以花键中心定位舵盘和主动轮，使用同一基准配钻并铰孔。检验主动轮径向跳动后，确认装配误差和带载位移合计仍落在 R9 已验证的中心距 9.00 ± 0.03 mm 内。中心螺钉装拆角度按单腿实体检查选 **Pitch +90°**，在第一轮通电前用手转确认。 [原厂螺钉长度提示](https://docs.waveshare.com/CF12-6_Servo/FAQ) · [R9 啮合范围](pitch_retention_r9.md#cad-复核和质量)

## 轴承与压盖

驱动侧采用 NMB DDLF-1050，规格 5 × 10 × 3 mm、外法兰 Ø11.20 mm。被动侧采用 DDLF-850，规格 5 × 8 × 2 mm、外法兰 Ø9.20 mm。两者法兰均为 0.60 mm 厚，目录基本静额定载荷分别为 276 N 和 130 N。与 R9 同宽，两个轴承中心和短轴台阶位置不移动。 [DDLF-1050 规格](https://product.minebeamitsumi.com/en/product/category/bearing/miniature_small/parts/DDLF1050.html) · [DDLF-850 规格](https://product.minebeamitsumi.com/en/product/category/bearing/miniature_small/parts/DDLF850.html)

法兰朝向舵机侧。铝座开 0.62 mm 深沉台，钢压盖厚 0.55 mm，各用两颗 M1.6 × 2.5 螺钉固定。驱动侧、被动侧螺钉中心分别取 `(X, Z) = (±6.55, −2.15)` mm 和 `(±5.55, −1.65)` mm。压盖从外法兰区域止挡，驱动侧在主动轮邻面做 Ø10.30 mm 避让。两侧名义外圈轴向间隙均为 0.02 mm。CAD 轴移显示，向压盖移动即触及压盖，远离压盖 0.02 mm 仍可通过，达 0.03 mm 时触及台肩。实际装配需按轴承实测宽度和沉台深度设置间隙，避免外圈因公差被夹紧。量测螺钉有效旋入长度，首件同时验证压盖挠度、螺钉拉脱余量和使用后的孔口磨损。 [圆柱头螺钉规格](https://eshop.boellhoff.de/out/media/pdf/DIN_912_Edelstahl_A2___en.pdf)

先在空支架上由内侧装两只轴承和压盖，四枚压盖螺钉用外径不超过 2.60 mm 的直形工具通过。装叉架后，从动轮保持比工作位置向舵机侧偏 0.8 mm，由 `+X` 送入，进入时齿轮中心比关节轴高 8 mm。再降到关节轴，向 `+Y` 推到工作位置。装入短轴、横销和挡圈，最后装舵机、带销主动轮和中心螺钉。更换轴承需先移出舵机和齿轮。 [R9 短轴装配](pitch_retention_r9.md#传力与装配)

## CAD 和质量结果

十三条单腿局部检查通过，包含舵盘与底板转动包络、主动轮外径与压盖避让、从动轮的三段入座路径、两只轴承入座及四枚压盖螺钉的工具路径。以 5° 检查中心螺钉直线装拆，可通过的取样点覆盖 −120° 至 −45°、+45° 至 +120°。STEP 回读单腿装配为 35 个实体，十四个分件各回读 1 个有效实体。

四腿零位检查 509 对实体，历史回折检查 12 对跨腿实体，同腿 Pitch 的 97 个角度点检查 2,531 对实体。改形件与固定件按每腿 3,528 个 Yaw/Pitch 姿态筛选，共 1,916 对候选求交。各项均无正体积交叠。结果用于所列构型的名义 CAD 筛选。四腿同时运动的其他构型及负载变形仍要用样机复核。

每腿新增的已建账质量约 2.29 g，包括主动轮改形 0.84 g、中心螺钉与双销 0.63 g、两只压盖及四枚螺钉 0.74 g、铝座改形 0.08 g。四腿合计增加 9.14 g，已建账小计 263.64 g，零位小计质心相对球心为 `[−0.046, +0.739, +0.085]` mm。该质心采用 21 g 舵机基准和 CAD 部件密度，轴承预留另计。

计入轴承预留后为 **280.83 g**，距 300 g 约 **19.17 g**。螺钉采用实心钢包络，实际重量待称量。若为 18.4 g 的参考电池留质量，其他未建账件只余约 0.77 g，且该电池的实体包络在 R8 里尚未找到合适位置。制样先用外接电源，同时把减重集中在主动轮新增钢底板与保持件，整机电池舱以实测电流迭代。 [R8 电池筛查](pitch_bearings_battery_r8.md#机身电池占位)

## 首件放行

1. 称原厂舵机和舵盘，实量 25T 配合、中心螺纹及端面跳动。做钻孔试件，检查铰孔后开裂、销的保持力和孔壁。复核上电前的自由转动阻力。
2. 测轴承外圈间隙和短轴游隙，记录 Pitch 零位和满行程的阻力及回差。用正反向 0.26 N·m 到热稳态，使用 0.35 N·m 做短时筛选，卸载后检查齿跳、销孔滑移和压盖挠度。
3. 连同 #4796、Yaw 滑环和独立限流电源在双轴台架试验。记录带载速度、热稳态、回差、舵机插头电压和总线错误。机载电池与装配后质量仍用实测步态电流和称量决定。 [台架方法](yaw_bench_r5.md#台架筛选) · [滑环与供电接口](chassis_power_r7.md#连续-yaw-供电接口)

## 复现

在 `swarm-bots` 根目录运行，CAD 环境需可导入 OCP 和 Shapely。下列命令导出分件、单腿装配和 JSON。局部快速复核可加 `--local-only`。

```bash
PYTHONPATH=.:/path/to/cad/site-packages .venv/bin/python examples/mechanical_pitch_interfaces.py \
  --urdf runs/mechanical_design_300g/generate/robot.urdf \
  --r3-report runs/mechanical_design_300g/pololu_r3_checked/r3_yaw_study.json \
  --r7-report runs/mechanical_design_300g/r7_chassis_verified/r7_chassis.json \
  --r9-report runs/mechanical_design_300g/r9_pitch_retention_verified/r9_pitch_retention.json \
  --motor-step /path/to/mmgm-cb.step --pitch-step /path/to/cf12.step \
  --output runs/mechanical_design_300g/r10_pitch_interfaces_verified
```
