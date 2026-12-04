# RT28Y 双承力肩足端

可从 [四腿总装](RT28Y_FourLeg.SLDASM) 查看安装和回折，也可打开 [双足对接装配](RT28Y_Docking_Pair.SLDASM)，按配置查看靠近、导向、捕获、插入、锁紧和释放。保留本目录的 Parts 和子装配相对位置。[锁紧截面对照](seated_section.png) 标出了新增的内侧承力肩。

## 运动与包络

- [SolidWorks 装配检查](native_assembly_check.csv)记录了双足九种配置，均未检出相交。四腿折叠位和零位各有 152 和 148 处原总装相交记录，其中涉及本次足端的记录均为零。
- [回折验证](../../Loads/Qualification/BroadFit/RT28Y/Proof/fold_tolerance.json)覆盖 17 段运动。按本次安装偏差，同腿跨运动件校核的保守间隙为 0.101 mm。[整机径向包络计算](../../Loads/Qualification/BroadFit/RT28Y/Proof/radial_envelope.csv)给出零位直径上界约 200.36 mm，考虑俯仰后的直径上界约 200.63 mm。
- [磁吸导向交接计算](../../Loads/Qualification/BroadFit/RT28Y/Proof/pilot_handoff.json)在受控准静态靠近的 768 个样本中均完成交接，最小间隙余量 0.0135 mm。该数值还需样件验证。

## 承载筛选

下表为同一 64 N 轴向和 5.4 N 横向筛选工况，取九种面形中各零件最高的单元顶点等效应力。两个峰值可能来自不同面形。对照值为锁钩 1585 MPa、接收盘 1103 MPa。

| 几何版本 | 锁钩峰值 MPa | 接收盘峰值 MPa | 设计决定 |
| --- | ---: | ---: | --- |
| [RT28Y 双肩](../../Loads/Qualification/BroadFit/RT28Y/Dual_x_240/mating_contact.csv) | 4165 | 3877 | 留作原生装配和运动基线 |
| [RT28Y1 内肩周向修缘](../../Loads/Qualification/BroadFit/RT28Y1/Dual_x_240/mating_contact.csv) | 1962 | 2200 | 保留修缘方向，继续改善边缘载荷 |
| [RT28AB 增厚支撑](../../Loads/Qualification/BroadFit/RT28AB/Dual_x_240/mating_contact.csv) | 9105 | 2498 | 本轮筛选超限，停止沿用此支撑形状 |
| [RT28AC 内肩径向修缘 0.006 mm](../../Loads/Qualification/BroadFit/RT28AC/Dual_x_240/mating_contact.csv) | 1994 | 2714 | 原面积上继续修缘使接收盘峰值升高 |
| [RT28AD1 内肩向内加宽 0.160 mm](../../Loads/Qualification/BroadFit/RT28AD1/Dual_x_240/mating_contact.csv) | 2037 | 2141 | 内肩重合面积从 0.209 增至 0.456 mm²，但平面工况仅分担 17.3 N |
| [RT28AE1 加宽并将内承力面抬高 0.012 mm](../../Loads/Qualification/BroadFit/RT28AE1/Dual_x_240/mating_contact.csv) | 2364 | 1906 | 平面工况内肩分担 34.9 N，接收盘峰值下降，锁钩峰值升高 |

[四端口受力边界](../../Loads/Qualification/BroadFit/RT28Y/Proof/Loads/seat_centroid_bounds.csv)允许接触合力作用点在承力区域内变化，计入质心偏差的单钩轴向力上界约 90.1 N。完成承载验收还需按同一工况的轴向、横向及弯扭分量共同校核，并检查公差和网格敏感性。目前该版本只用于数字设计评审。

## 悬空弯曲时的非预期接触

[RT28AD1 完整足端检查](../../Loads/Qualification/BroadFit/RT28AD1/Proof/SeatedPair/full_head_check.json)在三个对接角位的九个同轴状态中未发现相交。另对两端接收盘的平面边界逐点测量，在 6.25 和 6.35 mm 半径上每隔 5° 均能找到直径至少 0.10 mm 的对置区域，已计入 0.065 mm 横向偏差和 0.16° 周向偏差。[盘面区域记录](../../Loads/Qualification/BroadFit/RT28AD1/Proof/compression_rim.csv)

按前盘承压、锁钩受拉建立刚体接触模型，1944 个载荷与承压半径组合中，所选锁钩最大拉力为 43.42 N。该工况需要两盘相对倾斜 0.877°。将这一姿态施加到完整实体后，倾斜到 0.438° 时，锁钩已经与对侧凸轮环相交 0.0135 mm³。因此这个较低拉力不能用于承载验收。下一版在主动转子的外翼上方设置轴向止推台，先测实际空行程，再检查偏转载荷下的凸轮间隙和止推台强度。[载荷明细](../../Loads/Qualification/BroadFit/RT28AD1/Proof/Loads/rim_reactions.json) · [实体接触明细](../../Loads/Qualification/BroadFit/RT28AD1/Proof/tilted_lock_contacts.csv)

RT28AG 在三个偏心条件下将转子空行程限制到约 0.024 mm。缩短行程后，三枚止转键同一方向的直齿面重合深度均为零，另一方向约 0.0035 mm。原行程下两个方向的最小重合分别约为 0.11 和 0.0745 mm。继续采用原行程的设计也需要按实测较浅侧和公差复核，原分析采用的双向 0.080 mm 不能直接沿用。[短行程测量](../../Loads/Qualification/BroadFit/RT28AG/Thrust_0.json) · [短行程键面](../../Loads/Qualification/BroadFit/RT28AG/Proof/torque_key_depth.csv) · [原行程键面](../../Loads/Qualification/BroadFit/RT28AD1/Proof/torque_key_depth.csv)

RT28AH 和 RT28AI 保留完整锁紧行程，在锁钩下方增加托肩。上肩受拉时扣住接收盘内侧，下托肩在反向受力时抵住对侧盘面。外侧托肩在顶开位置进入本端凸轮环，RT28AI 因此改用靠近轮毂的内侧托肩。其三个对接角位和正负偏心计算共得到 27 个投影重合面积，单爪范围为 0.0863–0.1673 mm²。投影重合只用于确认托肩能对上盘面，受力后的接触面积另由仿真确定。[外侧托肩干涉](../../Loads/Qualification/BroadFit/RT28AH/Proof/jaw_cam_intersections.csv) · [内侧托肩面积](../../Loads/Qualification/BroadFit/RT28AI/Proof/compression_jaw_overlap.csv) · [RT28AI 锁钩零件](../../Loads/Qualification/BroadFit/RT28AI/MD_Compact_Hook_Study.SLDPRT) · [RT28AI 接收盘零件](../../Loads/Qualification/BroadFit/RT28AI/MD_Compact_Receiver_Study.SLDPRT)
