# R12 Yaw 轴承、主轴与齿圈定位

R12 将 Yaw 定位结构接在 7075 Ø8／Ø5 mm 空心主轴和 R7 分体轴承架上。单腿继续采用 #4796 与 CF12-6，保留连续 Yaw、原关节中心、Pitch ±120° 行程和足端几何。Yaw 轴承中心为局部 Z = −7.50、+3.50 mm，大齿圈仍在 Z = −2.00 mm。 [R11 空心轴](drive_lightening_r11.md) · [R7 支架与滑环](chassis_power_r7.md) · [R13 实际布线占位](slip_ring_mount_r13.md)

## 上轴承定位与下轴承浮动

两侧采用 NMB DDLF-1280ZZ 候选，目录规格 8 × 12 × 3.5 mm，外法兰 Ø13.60 × 0.80 mm，参考内、外圈肩径分别为 9.10、11.24 mm。两法兰朝各自轴承架外侧。载荷由腿侧支架进主轴和内圈，再经轴承外圈及架体回机身。上侧承担双向轴向定位，下侧承担径向载荷并允许轴向浮动。 [NMB 原厂规格](https://product.minebeamitsumi.com/en/product/category/bearing/miniature_small/parts/DDLF1280ZZ.html)

| 部位 | 名义设计 |
| --- | --- |
| 上轴承外圈 | 法兰沉台深 0.82 mm，0.55 mm 钢盖封住外侧，外圈名义轴向间隙 0.02 mm。压盖孔径 Ø12.12 mm，只覆盖法兰外环。 |
| 上轴承内圈 | Ø8.88 mm 主轴台肩到内圈端面名义间隙 0.04 mm，另一端配 Ø8.88／Ø8.04 × 1.70 mm 钢隔圈，再用 DIN 471 DSH-8 挡圈保持。槽径 Ø7.60 mm，槽宽 0.90 mm，槽底到穿线孔名义余厚 1.30 mm。 |
| 下轴承外圈 | 外圈随内圈和轴的公差位置滑动，法兰在肩与盖之间约有 ±0.18 mm 名义空间，由盖防脱。轴颈配合、外圈滑动阻力与内圈防爬需在实物上定尺。 |

对上轴承内圈而言，轴向推入方向由台肩限位，拉出方向由挡圈和钢隔圈限位。Ø8.88 mm 台肩提供约 0.44 mm 径向接触宽度，落在目录内圈肩径以内。压盖与挡圈的 CAD 使用保守外廓。首件量台肩、隔圈、挡圈厚度及外圈沉台，选择钢隔圈厚度，把整轴端游隙控制在约 0.15 mm 以内，并确认下轴承两端仍留可用行程。用热稳态和正反载荷检查磨屑、角间隙和内圈爬动。 [NMB 轴肩设计](https://product.minebeamitsumi.com/en/technology/bearing/ballbearings_cat-3_004-11.html) · [Rotor Clip DSH-8](https://www.rotorclip.com/product/dsh-8/)

## 齿圈、轮芯和法兰装配

钢齿圈的四个原凸榫继续把转矩传给铝轮芯。轮芯与轴法兰新增两枚 Ø1.20 × 3.0 mm 钢销，分布圆 Ø10.40 mm，相位 22.5° 与 202.5°。轴法兰外径扩大到 Ø14.56 mm，四个 M1.6 × 4 沉头螺钉从机身侧穿过法兰进入铝轮芯，名义有效啮合长度 2.50 mm。0.35 N·m 下两销均分约 33.7 N/销，相当于约 29.8 MPa 名义单剪应力。反向测试仍需查销孔接触、跑合回差及螺钉扭紧状态。 [R5 齿圈凸榫](yaw_bench_r5.md) · [M1.6 沉头螺钉尺寸](https://feva.sk/wp-content/uploads/2021/02/Technicke-parametre-din-965.pdf)

齿圈两端的 0.60 mm 限位环用四套 M1.6 × 6 低圆柱头螺钉、0.15 mm 垫片和低螺母夹住。按螺钉头高 1 mm、螺母高 1 mm、原轴承平面推算，零位转动紧固件距两侧座体的轴向余量各约 0.25 mm。M1.6 × 6 的名义露尾约 0.15 mm，首件须核实端部倒角后螺母仍有完整可用牙长。垫片和螺钉头按图示限高，装车前记录锁紧后的压板变形和螺纹有效啮合。 [DIN 84 螺钉规格](https://eshop.wuerth.de/Slotted-cheese-head-DIN-84-steel-58-nickel-plated-E2J-SCR-CYL-DIN84-58-E2J-M16X3/0040761603.sku/en/US/EUR/) · [M1.6 薄螺母规格](https://www.nbk1560.com/en-US/products/specialscrew/nedzicom/lowsmallheadscrew/SHNS-LP/SHNS-M1.6/SHNS-M1.6-LP/)

## CAD 结果与质量

- 四腿压盖的两枚螺钉均可沿局部 X 轴对置安装，分布圆 Ø15.64 mm。新压盖、螺钉座和螺钉在零位与原邻件无正体积交叠，齿圈固定件和主轴挡圈的一整圈包络在零位也通过。各腿新增 Yaw 硬件的保守包络彼此分离。对单腿验证了外圈两端止挡、内圈隔圈座、两只轴承从外侧装入及挡圈安装工具的包络，并确认 Ø5 mm 穿线通道通畅。
- 把 R11 Pitch 实体与四腿新增 Yaw 硬件的保守包络对照，按 5° 步长复核每腿 3,528 个 Yaw/Pitch 姿态。160 个包络候选进入实体求交，均无正体积交叠。该检查覆盖新增 Yaw 硬件，实际装配线束与负载变形仍需复核。
- R12 Yaw 装配 STEP 回读为 40 个实体，19 个分件各回读 1 个有效实体。CAD 名义接触与装配空间已检查，加工公差、温升配合和实际工具仍需首件校验。
- 按尼龙架保留轻量基线，已建账约 **252.37 g**，零位质心相对球心为 `[−0.048, +0.752, +0.090]` mm。含轴承预留总计 **271.18 g**，比 R11 增加 **11.25 g**，距 300 g 约 **28.82 g**。其中转动件净增 5.75 g，固定件净增 3.08 g，挡圈目录质量 0.80 g，法兰轴承额外预留 1.62 g。
- 若首件与后续四腿均使用相同几何的铝制轴承架，预算约 **280.26 g**，距 300 g 约 **19.74 g**。两种预算都还要容纳滑环实物、足端、电子件及机载电源。首台继续使用外接限流电源。 [R8 电池布置](pitch_bearings_battery_r8.md#机身电池占位)

## 首件操作

1. 先配钻轮芯和轴法兰并装销、螺钉、齿圈限位环，再装两只轴承架。上、下轴承分别从各自外侧进入并加压盖。量隔圈和挡圈装好后的轴向游隙，拉、推各施加 20 N 筛选保持能力。轴承架可先以铝制件验证直接攻牙；若选择打印尼龙，实测微型螺纹拉脱、蠕变和反复拆装保持力。
2. 最后装滑环与 Pitch 支架，核对 Ø5 mm 穿线孔、滑环出线和连续手转。手转后带载验证双向 0.26 N·m 持续与 0.35 N·m 短时工况，记录齿轮中心距、回差、电流、温升和插头电压，并与 R11 钢轴参照件对比。 [R5 台架](yaw_bench_r5.md#台架筛选) · [R7 滑环](chassis_power_r7.md#连续-yaw-供电接口)

## 复现

在 `swarm-bots` 根目录执行，环境需可导入 OCP 与 Shapely。输出包含 Yaw 装配 STEP、四腿的轴承盖与座分件、主轴、轮芯、内圈隔圈 STEP 和检查 JSON。

```bash
PYTHONPATH=.:/path/to/cad/site-packages .venv/bin/python examples/mechanical_yaw_retention.py \
  --urdf runs/mechanical_design_300g/generate/robot.urdf \
  --r3-report runs/mechanical_design_300g/pololu_r3_checked/r3_yaw_study.json \
  --r7-report runs/mechanical_design_300g/r7_chassis_verified/r7_chassis.json \
  --r10-dir runs/mechanical_design_300g/r10_pitch_interfaces_verified \
  --r11-dir runs/mechanical_design_300g/r11_drive_lightening_final \
  --motor-step /path/to/mmgm-cb.step --pitch-step /path/to/cf12.step \
  --output runs/mechanical_design_300g/r12_yaw_retention_final
```
