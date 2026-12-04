# RT28AO 足端对接数字样机

在 [四腿总装](RT28AO_FourLeg.SLDASM) 中查看安装，在 [双足装配](RT28AO_Docking_Pair.SLDASM) 中切换磁吸、插入、锁紧与释放配置。此版保留 RT28AN 的锁钩，并在接收盘的三个外承力面改变轴向高度，使偏载下的压力在更大范围内分布。

| 项目 | 同版本结果 |
| --- | --- |
| SolidWorks 零件 | [接收盘](../../Loads/Qualification/BroadFit/RT28AO/RT28AO_Receiver.SLDPRT) 的入口及从动件凹槽保留原生特征。将圆角从 0.10 改为 0.12 mm，再恢复、保存并重新打开，零件体积为 47.93336 mm³。承力面的六个加工控制量保存在几何模型中。用 1710 条轴向射线比对原生零件的导出实体与有限元输入，三处承力面均覆盖，每处有 492 条射线命中目标高度。[编辑记录](../../Loads/Qualification/BroadFit/RT28AO/RT28AO_Receiver.csv) · [面形控制量](../../Loads/Qualification/BroadFit/RT28AO/model.json) · [几何比对](../../Loads/Qualification/BroadFit/RT28AO/Proof/native_seat_geometry.json) |
| 原生装配 | 双足的 9 个配置均无干涉。四腿折叠和零位的相交分别有 152、148 项，均属于原机构，涉及新增足端的项数为零。[SolidWorks 检查记录](native_assembly_check.csv) |
| 质量及包络 | 足端 3.43576 g，整机 313.17650 g。按几何离散结果，零位和全俯仰扫掠的直径分别约为 200.35 和 200.61 mm。单独记录了电机、传动及线路超出足端圆柱量规的体积。[质量与质心](../../Loads/Qualification/BroadFit/RT28AO/Proof/Loads/mass_and_inputs.json) · [包络计算](../../Loads/Qualification/BroadFit/RT28AO/Proof/radial_envelope.csv) · [各部件占用](../../Loads/Qualification/BroadFit/RT28AO/Proof/package_occupancy.csv) |
| 锁紧位置 | 名义双足在 0.83 mm 轴向行程、26° 转角时，首次承力接触的面间距落在 0.15149 至 0.15153 mm。止转面测得最浅啮合量 0.0745 mm，扣除 0.030 mm 轴向余量后为 0.0445 mm。[首次接触](../../Loads/Qualification/BroadFit/RT28AO/Proof/SeatedPair/full_head_check.json) · [止转面测量](../../Loads/Qualification/BroadFit/RT28AO/Proof/torque_key_depth.json) |
| 单钩承载 | 64 N 法向力叠加 5.4 N 剪力。九种制造面形下锁钩峰值为 1368 MPa，低于 1585 MPa 限值。接收盘九种面形中有两种超过 1103 MPa，径向斜面为 1227 MPa，凸面叠加反向斜度为 1243 MPa，最高超限 12.7%。[各面形离散接触与应力](../../Loads/Qualification/BroadFit/RT28AO/Dual_x_240/mating_contact.csv) |
| 回折与释放 | 17 段回折均通过，同腿最小间隙计入零件偏差后为 0.101 mm。对中、正向和反向偏差三种情况各检查 29 个动作位置；锁钩与本侧接收盘、对侧接收盘及对侧锁钩的相交体积均为零。[回折](../../Loads/Qualification/BroadFit/RT28AO/Proof/fold_tolerance.json) · [正向偏差](../../Loads/Qualification/BroadFit/RT28AO/Release_positive.csv) · [反向偏差](../../Loads/Qualification/BroadFit/RT28AO/Release_negative.csv) · [对中](../../Loads/Qualification/BroadFit/RT28AO/Release_aligned.csv) |
| 捕获、驱动与断电 | 768 个准静态初始姿态完成导向交接，最大剩余对位偏差 0.0115 mm。按 29808 条导向轨迹及驱动模型，锁紧、反转收钩各需 8.762 N·mm，卸载后脱座需 8.034 N·mm，顶开需 5.686 N·mm；模型连续可用 10.353 N·mm。断电时按假设的重力扰动，止退弹片势垒与扰动功之比的下界为 1.126。[捕获条件](../../Loads/Qualification/BroadFit/RT28AO/Proof/pilot_handoff.json) · [导向与偏差](../../Loads/Qualification/BroadFit/RT28AO/Proof/guide_float.json) · [动作扭矩](../../Loads/Qualification/BroadFit/RT28AO/Proof/drive_torque_sensitivity.csv) · [断电保持](../../Loads/Qualification/BroadFit/RT28AO/Proof/power_off_detent.csv) |

RT28AO 用于比较外承力面的改型效果。下一轮还需单独验证本侧止推台根部，因为该处在 RT28AN 的六分量壳体计算中控制强度。当前版本未通过悬空承载验收。

从重新打开的原生四腿总装测量接收盘加载面的外圆中心，四个零位面心至球心均为 99.910 mm，四个回折面心至球心均为 50.344 mm。面法向及面心位置均已同初始四腿总装逐腿比对。端面加载平面的外圆半径为 6.50 mm。[八个姿态测量](native_docking_faces.csv)

端口 4 悬空的六分量载荷下，本侧止推台名义峰值约 3271 MPa，与该面形接收盘的单钩偏载峰值出现在不同位置。受载转子全部二次单元外表面与刚性对侧凸轮的距离，在名义面形的有限元几何上证实大于 0.005 mm。此检查包括钩尖局部弹性变形；制造偏差与凸轮变形仍需另验。[本侧止推反力与应力](../../Loads/Qualification/BroadFit/RT28AO/Joint/ElasticSeats/own_housing.json) · [受载转子与凸轮间隙](../../Loads/Qualification/BroadFit/RT28AO/Joint/ElasticSeats/deformed_cam_gap.json)
