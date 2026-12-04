# R15 Pitch 舵机端接与滑环供电

R15 将 R13 转子出线接到 CF12-6 的 AMP2.0-3P 接口。首件沿用 **Pololu #4796 驱动 Yaw、Waveshare CF12-6 驱动 Pitch、MMC118-S06 跨越 Yaw**。首件由独立限流电源供电，Yaw 为 6 V，Pitch 为 7.4 V，台架侧共用信号地。 [R13 滑环与线束](slip_ring_mount_r13.md) · [R14 单腿试验](dual_axis_bench_r14.md) · [CF12-6 接口](https://docs.waveshare.com/CF12-6_Servo/FAQ)

## 装配

原厂 STEP 中两个插座在舵机背面。选正 X 一侧插座，端接随 Yaw 一起转动。坐标以 Yaw 主轴为原点，正 Z 指向足端。外露插头占位以 `X = 6.90, Z = 38.35 mm` 定位，从 `Y = −9.17 mm` 沿负 Y 伸出 4.00 mm，截面限为 **2.00 × 6.10 mm（X × Z）**。尾线朝 +X 侧出；先固定 R13 线夹，再在舵机壳体外侧固定线束。走线以 Ø2.20 mm 圆形外包络和 2.50 mm 中心线弯曲半径校核。插头占位覆盖外露本体，卡扣、插入段、压接端子和固定带需要用供应商线头实测核对。 [CF12-6 原厂 STEP](https://docs.waveshare.com/CF12-6_Servo/Resources-And-Documents)

早期直尾候选的外露长度增至 8 mm 时，在 Pitch 约 +10° 至 +40° 的已测姿态会碰到叉架。端接须用短外伸、侧出线形式，台架前量插头总外伸、宽高和出线实际弯曲半径。CAD 线束中心线长 **39.78 mm**，台架供电估算按 60 mm 裁线留端接和调试余量。最终按实际压接长度修剪并固定。

所选外露插头和线缆包络在同腿 Pitch ±120° 的 **97 个采样姿态**均无实体交叠。四条腿各做 **72 个 Yaw 采样**，相对 R7 固定驱动件和机身中心环均无实体交叠。插头外露本体在 Pitch 零位沿负 Y 拔出 8 mm 的 17 个采样也通过，首件装拆取该角度。R16 补齐对机架支撑臂的检查，并覆盖线束对相邻腿和同腿 Pitch 下段的连续角度。实物卡扣、绝缘层和固定带仍需装配确认。 [R16 四腿间隙](harness_clearance_r16.md)

与 R14 台架静载夹具的分离下界通过不随旋转变化的坐标核对。线束最低 Z 高出 Yaw 力臂和螺钉最高 Z 约 **7.00 mm**。线束包络的最大 Pitch 径向距离小于 Pitch 力臂和螺钉的最小径向距离，保守余量约 **21.26 mm**。 [R14 力臂和装配坐标](dual_axis_bench_r14.md#与台架相接)

STEP 回读核对了单腿总装的 92 个实体和四组线束的 8 个实体。插头占位与线缆占位的分件 STEP 各回读 1 个有效实体。

## 供电分路

| 回路 | S06 通道 | 转子侧 |
| --- | --- | --- |
| VP | 2 红、5 蓝 | 并联到舵机电源正极 |
| GND | 1 黑、4 绿 | 并联到舵机电源负极和信号参考地 |
| DATA | 3 黄 | 接 1 Mbps 半双工单线 |
| NC | 6 白 | 两端独立绝缘 |

颜色对应 MOFLON 目录环路序号。台架逐根核对导通和隔离，用实物原配插头、驱动板和电表确认 CF12-6 端极性。Waveshare 参考电路是 3.3 V 半双工，参考图上用的是 5264-3A 接口，CF12-6 舵机侧按 AMP2.0-3P 实物核对。现有 ESP32 工程的伺服接口是 50 Hz PWM，台架通信由 Waveshare 参考适配器或等效半双工电路完成。四腿定制板仍需独立设计相应接口和分支保护。 [MOFLON 环路和颜色](https://www.moflon.com/pdf/mmc118.pdf) · [Waveshare 参考电路](https://files.waveshare.com/wiki/CF35-12/Bus_servo_control_circuit.pdf)

按 R13 两端合计 140 mm AWG32 及新增单端 60 mm AWG28 电源尾线计算，下表为 20 °C 的铜导线筛选。接触电阻、插针和焊接压降由后续实测补齐。0.105 V 是 60 °C 时 0.9 A 两路均流的导线压降。CF12-6 标称 0.9 A 额定、2 A 堵转，滑环每通道标称 1 A。 [CF12-6 规格](https://docs.waveshare.com/CF12-6_Servo) · [MMC118 规格](https://www.moflon.com/pdf/mmc118.pdf)

| 工况 | 最大单环电流 | 总导线压降 |
| --- | ---: | ---: |
| S06 0.9 A，两路均分 | 0.45 A | 0.091 V |
| S06 1.5 A，两路电阻标称值 ±20% | 0.90 A | 0.147 V |
| S06 1.5 A，正极单路开路 | 1.50 A | 0.208 V |
| S06 2.0 A，两路电阻标称值 ±20% | 1.20 A | 0.196 V |
| S08 2.0 A，三路并联，一路 −20%、两路 +20% | 0.857 A | 0.154 V |
| S08 2.0 A，正极单路开路，其余两路 ±20% | 1.20 A | 0.175 V |

- S06 上电先以 0.3 A 限流，完成直连回读和滑环静止回读后，逐步进入 0.9 A 工况。1.5 A 是外接电子负载的受监测筛选点。同步量正、负各两路峰值，任一路到 1 A 或丢失并联支路即停止该工况。临时分流器应四路对称，并用 Kelvin 测量，避免测试接线把实际不均流掩盖。
- 停止、正向和反向各采三档外接负载。记录舵机侧电压最小/最大值、对固定侧的地电位抬升、胶囊温度。随后换回实际舵机做 R14 双轴通信工况，同时在收端以其就地 GND 为基准记录 DATA 电平和回包。舵机入口的 4–8.4 V 是供电规格，扭矩与速度仍以实际插头电压和负载记录判定。 [CF12-6 电平和供电](https://docs.waveshare.com/CF12-6_Servo/FAQ) · [R14 负载记录](dual_axis_bench_r14.md#验收顺序)
- 如果实测运动需要超过 S06 安全电流窗口，同系列 **MMC118-S08** 是第一备选。通道 7 橙加入 VP、8 紫加入 GND。厂商列出相同名义胶囊外形，八芯的实际出线直段、直径、拖曳、质量及 R13 四腿出线间隙均需重新确认。该分配在电阻偏差模型下通过 2 A 正常分流筛选，仍需处理单路开路。 [MMC118-S08 目录](https://www.moflon.com/mmc118.html)

## 质量与复现

在 R13 四腿预算上，每腿给插头、三芯尾线、焊接及固定材料暂留 0.65 g，新增 **2.60 g**。尼龙轴承架方案暂为 **283.35 g**，余 **16.65 g**。同几何铝架方案暂为 **292.42 g**，余 **7.58 g**。0.65 g 是估算预留，需由首件称量替换。两份预算的余额继续覆盖最终足端、控制器和机载电源，尚未证明自带电池的四腿整机可以达到 300 g。 [R13 质量基线](slip_ring_mount_r13.md#cad-与质量) · [R8 电池空间筛选](pitch_bearings_battery_r8.md#机身电池占位)

仅计 R8 质量为 18.4 g 的参考电池，尼龙轴承架方案已至 301.75 g。该电池在 R8 的布置筛选也未通过。现阶段用外接电源取得两轴带载电流，再根据实测并发需求筛选机载电源。 [R8 电池规格和布置结果](pitch_bearings_battery_r8.md#机身电池占位)

从 `swarm-bots` 根目录执行，环境需可导入 OCP 和 Shapely。输出端接包络 STEP、单腿与四组线束位置 STEP、干涉报告、供电估算和 9 项空白电气记录。

```bash
PYTHONPATH=.:/path/to/cad/site-packages .venv/bin/python examples/mechanical_pitch_harness.py \
  --urdf runs/mechanical_design_300g/generate/robot.urdf \
  --r3-report runs/mechanical_design_300g/pololu_r3_checked/r3_yaw_study.json \
  --r7-report runs/mechanical_design_300g/r7_chassis_verified/r7_chassis.json \
  --r10-dir runs/mechanical_design_300g/r10_pitch_interfaces_verified \
  --r11-dir runs/mechanical_design_300g/r11_drive_lightening_final \
  --r12-dir runs/mechanical_design_300g/r12_yaw_retention_final \
  --r13-dir runs/mechanical_design_300g/r13_slip_ring_mount_revised \
  --motor-step /path/to/mmgm-cb.step --pitch-step /path/to/cf12.step \
  --output runs/mechanical_design_300g/r15_pitch_harness
```
