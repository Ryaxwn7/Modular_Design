# R16 四腿装配与 Pitch 线束连续间隙

R16 将 R15 的短尾侧出插头与线缆装进四腿 CAD，沿用 R7 机架、R12 Yaw 轴承和齿圈、R13 滑环和 R11 Pitch 支承。四腿首件候选仍为 Pololu #4796、CF12-6 和 MMC118-S06，沿用原关节中心、连续 Yaw 与 Pitch ±120°。 [R11 Pitch 支承](drive_lightening_r11.md) · [R12 Yaw 轴向保持](yaw_retention_r12.md) · [R13 滑环安装](slip_ring_mount_r13.md) · [R15 插头和线束](pitch_harness_r15.md)

## 干涉检查

对相邻腿和机架，先用包住 CAD 实体的长方体计算方向投影。各 Yaw 可独立连续转动，投影上界由包络顶点沿 Yaw 轴的距离和旋转半径算出。各 Pitch 每 1° 取包络投影，扣除最近相邻角度间旋转可能造成的最大弦长。有效的投影分离下界覆盖两腿同时转动及采样之间的角度。

同腿的 Pitch 下段与插头、尾线之间以 20° 区间起算。先算包围盒分离，遇到接近的姿态时再算 CAD 实体距离，并扣除本区间内 Pitch 的最大位移。以 2 mm 为细化校核的目标间隙，必要时对半细分区间。零位同转侧的舵机与走线继续使用 R15 的实体装配检查。

| 检查对象 | 覆盖数量 | 保守间隙下界 |
| --- | ---: | ---: |
| 相邻腿活动零件和端接 | 1,704 项 | 约 9.69 mm，尾线对相邻足端占位 |
| 机身及各腿固定件 | 1,840 项 | 约 10.70 mm，尾线对本腿 Yaw 轴承压盖螺钉 |
| 同腿 Pitch 下段 | 单腿 20 项，四腿复用 | 约 2.11 mm，短尾插头对叉架 |

以上各项均获得正间隙。四个对接基准在零位距机身中心 99.91 mm，保留约 200 mm 的名义足端包络。含一体机架的四腿 STEP 已重新导入，核对了 366 个实体。

覆盖对象为 R15 插头和尾线，以及总装所列固定件、相邻腿现有零件与占位。最终足端连接器、卡扣、护套和固定带的实物包络仍需代入。四腿其余零件彼此的碰撞与整机承载由对应的机构验证覆盖。

## 质量与制样

每条腿把 R15 的 0.65 g 端接预留暂分成插头 0.25 g、尾线及接线固定材料 0.40 g。使用 CAD 外包络体积中心近似位置，记录零位和历史回折构型下每条腿端接的位置和质量。R13 已建账零件加上这批端接后，小计 **255.37 g**，零位质心相对机身球心为 **[−0.022, +0.719, +0.015] mm**。含其他预留的尼龙架方案仍为 **283.35 g**，同几何铝架方案为 **292.42 g**。首件装配后单独称量插头与压接端子、裁短尾线、固定带和胶。 [R15 质量预算](pitch_harness_r15.md#质量与复现)

## 复现

从 `swarm-bots` 根目录执行，环境需可导入 OCP 和 Shapely。JSON 中每项都有检查对象和保守间隙，另输出含 R7 一体机架的零位四腿 STEP。导出时读取与 R7 JSON 同目录的 `r7_chassis.step`。

```bash
PYTHONPATH=.:/path/to/cad/site-packages .venv/bin/python examples/mechanical_harness_clearance.py \
  --urdf runs/mechanical_design_300g/generate/robot.urdf \
  --r3-report runs/mechanical_design_300g/pololu_r3_checked/r3_yaw_study.json \
  --r7-report runs/mechanical_design_300g/r7_chassis_verified/r7_chassis.json \
  --r10-dir runs/mechanical_design_300g/r10_pitch_interfaces_verified \
  --r11-dir runs/mechanical_design_300g/r11_drive_lightening_final \
  --r12-dir runs/mechanical_design_300g/r12_yaw_retention_final \
  --r13-dir runs/mechanical_design_300g/r13_slip_ring_mount_revised \
  --r15-dir runs/mechanical_design_300g/r15_pitch_harness \
  --motor-step /path/to/mmgm-cb.step --pitch-step /path/to/cf12.step \
  --output runs/mechanical_design_300g/r16_harness_clearance_verified --export-assembly
```
