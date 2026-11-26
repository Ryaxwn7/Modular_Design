# R11 Yaw 主轴与 Pitch 主动轮减重

首件电机继续选 Pololu #4796 和 Waveshare CF12-6。R10 的四根钢制 Yaw 主轴共 30.47 g，是最大的非电机单项。R11 保留 Ø8／Ø5 mm 空心轴、轴承跨度、齿轮平面、两轴中心和原约 200 mm 足端几何，采用 7075-T6/T651 棒料主轴，在上端补齐止转及防脱接口。钢制 Pitch 主动轮只从底板切除低利用率的材料。 [R10 质量基线](pitch_interfaces_r10.md#cad-和质量结果) · [7075 棒材典型数据](https://online.kaiseraluminum.com/depot/PublicProductInformation/Document/1028/Kaiser_Aluminum_7075_Rod_and_Bar.pdf) · [R12 Yaw 轴向保持](yaw_retention_r12.md)

## Yaw 主轴与支架装配

- 轴承位沿用 Ø8 mm，两个轴承中心在 Yaw 局部 Z = −7.50、+3.50 mm。NMB DDL-1280ZZ 目录规格为 8 × 12 × 3.5 mm，静额定载荷 249 N，可用作当前座体的样件候选。轴颈最终按实测轴承、表面处理后尺寸和温差制定配合。 [NMB 轴承规格](https://product.minebeamitsumi.com/en/product/category/bearing/miniature_small/parts/DDL1280ZZ.html) · [NMB 配合与防爬动](https://product.minebeamitsumi.com/en/technology/bearing/ballbearings_cat-3_004-10.html)
- Yaw 至 Pitch 轴原点距 20.60 mm。主轴顶端 6.50 mm 与支架套合，名义回转外径 Ø7.98 mm，双平面跨距 7.20 mm。支架配合腔按 Ø8.02 mm、平面对边 7.22 mm 建模。扭矩经双平面传递。由 CAD 名义尺寸估算，这一接口单独贡献约 0.67° 峰峰角游隙，首件应配对加工并在反向加载后记录角差。
- 轴向保持采用 Ø1 × 8 mm 圆柱销。销孔在 Pitch 局部 Y = 3.90、Z = −6.75 mm，沿 X 开孔，主轴外圆在相应位置切 Ø1.10 mm 浅槽。销最内侧与 Ø5 mm 穿线孔径向分离 0.90 mm，槽底到孔壁剩 0.85 mm。支架先滑至轴端，再插销。槽与销的差值提供约 ±0.05 mm 名义轴向行程。轴两端承载架对 Yaw 轴承和齿圈的轴向定位仍需定尺。
- 以 0.35 N·m 扭矩校核双平面，按两处有效半面均分的名义面压约 18.2 MPa。圆管段按 20 mm 工作长度估算扭转约 0.044°。以 20 N 轴向试载及约 4.25 mm 保守销跨估算，销的中心点载荷弯曲应力约 216 MPa。首件用有材质证明的钢销，试验时分别观察销的挠曲、铝槽压痕、孔的保持和线束刮擦。

采用刚性双简支的梁模型，以 10 N 轴端横向力、0.35 N·m 外加弯矩和正反向的 26.6 N 齿轮合力做同平面筛选。铝轴计算出峰值轴承反力约 67.5 N，轴端挠度不超过 0.0056 mm，齿轮平面轴身挠度不超过 0.00037 mm。该模型只计轴体，验收按带载齿轮中心距和回差实测收口，重点测轴承座、法兰、支架和温升后的配合。 [Yaw 中心距验收](chassis_power_r7.md#首件验证)

## Pitch 主动轮

主动轮保持钢材、18 齿、模数 0.5、3 mm 齿宽及 R10 的两销和中心螺钉。两侧避空仅位于 1.10 mm 厚的底板，中心轮毂保留 Ø6.96 mm 外径，两个销之间保留 3.10 mm 宽横向带。销孔边到受力方向的最小名义余肉为 0.80 mm。按 0.35 N·m、单销承担全部扭矩的投影面积估算，剪出应力约 46.8 MPa。制样时保留齿根和座面、让避空转角可加工并倒钝，做正反向循环后检查孔口滑移和挠曲。 [R10 舵盘接口](pitch_interfaces_r10.md#舵盘与主动轮)

## 质量与 CAD 复核

| 质量项 | R10 每腿 | R11 每腿 |
| --- | ---: | ---: |
| Yaw 空心主轴 | 7.62 g | 2.67 g |
| Pitch 钢主动轮 | 1.83 g | 1.48 g |
| Pitch 支架 | 5.96 g | 5.97 g |
| Yaw 接口防脱销 | 0.00 g | 0.05 g |

四腿合计减 **20.90 g**。已建账部分约 242.73 g，零位质心相对球心为 `[−0.050, +0.782, +0.093]` mm。计入沿用的轴承预留为 **259.93 g**，距 300 g 约 **40.07 g**。若给 18.4 g 参考电池留出质量，其他未建账件还有约 21.67 g。机载仍需验证电芯与线束位置、并发电流和壳体包络，单腿继续按外接限流电源制样。 [R8 电池占位记录](pitch_bearings_battery_r8.md#机身电池占位)

主轴和支架共同随 Yaw 转动。R11 实体对 R10 同刚体包络做差，四件新几何均落在旧装配占体之内，因此继承 R10 已核对姿态的外部间隙。另做新接头局部验证，包含轴与支架实体求交、防脱销入位、Ø5 mm 通道及短行程两向止挡。单腿防脱销送入路径与 20 项周边 CAD 部件均无实体交叠。该几何证据针对名义形状，轴承跑合、定位件耐久和整机动作仍需台架或实机验证。 [R10 复核范围](pitch_interfaces_r10.md#cad-和质量结果)

STEP 回读得到单腿装配 57 个实体、接头装配 3 个实体，四个分件各 1 个有效实体。

## 首件验收顺序

1. 钢轴与铝轴共用同一套座体做对照，记录轴颈、内圈游隙、装销前后的旋转阻力、线束余量和左、右轴端的跳动。
2. 在双平面按正、反方向施加 0.26 N·m 持续和 0.35 N·m 短时工况，记录角差、齿轮中心距变化、卸载后的永久变形和温升。支架另做两个轴向方向的 20 N 筛选，卸载后确认止挡游隙和销无迁移。
3. 确认铝轴轴承位在热稳态无内圈滑移或磨屑，滑环线束在 Yaw 多圈和 Pitch 全行程下保持通畅，再决定四腿用材。带载速度、总线错误及电流记录沿用 R5/R7 台架方法。 [R5 加载方法](yaw_bench_r5.md#台架筛选) · [R7 滑环与配电](chassis_power_r7.md#连续-yaw-供电接口)

## 复现

从 `swarm-bots` 根目录执行。需要可导入 OCP 和 Shapely 的环境，以及完整的 R10 报告、单腿 Pitch STEP 和分件 STEP。输出为单腿双轴装配、接头装配、四个分件 STEP 和 JSON。

```bash
PYTHONPATH=.:/path/to/cad/site-packages .venv/bin/python examples/mechanical_drive_lightening.py \
  --urdf runs/mechanical_design_300g/generate/robot.urdf \
  --r3-report runs/mechanical_design_300g/pololu_r3_checked/r3_yaw_study.json \
  --r7-report runs/mechanical_design_300g/r7_chassis_verified/r7_chassis.json \
  --r10-dir runs/mechanical_design_300g/r10_pitch_interfaces_verified \
  --motor-step /path/to/mmgm-cb.step --pitch-step /path/to/cf12.step \
  --output runs/mechanical_design_300g/r11_drive_lightening_final
```
