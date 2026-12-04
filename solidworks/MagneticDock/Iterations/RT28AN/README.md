# RT28AN 足端对接数字样机

可在 [四腿总装](RT28AN_FourLeg.SLDASM) 中查看足端安装，在 [双足装配](RT28AN_Docking_Pair.SLDASM) 中切换对接配置。本版在锁钩顶部增加让位，保留 RT28AL 接收盘承力面。[可编辑锁钩](../../Loads/Qualification/BroadFit/RT28AN/RT28AN_Hook_Adjustable.SLDPRT) 的凸轮避让切深已在 SolidWorks 中从 0.145 mm 改为 0.137 mm，再恢复、保存并重开。[零件重建记录](../../Loads/Qualification/BroadFit/RT28AN/RT28AN_Hook_Adjustable.csv)

| 检查 | 结果 |
| --- | --- |
| 总装与回折 | 双足 9 个配置均无实体干涉。四腿折叠和零位分别有原机构相交 152、148 项，涉及新增足端的相交均为零。17 段回折在建模偏差下的同腿最小间隙为 0.101 mm。[原生装配检查](native_assembly_check.csv) · [回折检查](../../Loads/Qualification/BroadFit/RT28AN/Proof/fold_tolerance.json) |
| 质量与包络 | 完整足端约 3.436 g，整机约 313.176 g。零位直径上界约 200.36 mm，全俯仰上界约 200.63 mm。驱动及走线有部分体积位于足端圆柱量规之外。[部件占用](../../Loads/Qualification/BroadFit/RT28AN/Proof/package_occupancy.csv) · [整机径向包络](../../Loads/Qualification/BroadFit/RT28AN/Proof/radial_envelope.csv) |
| 对接导向 | 在受控准静态模型抽样的 768 个初始条件下均完成导向交接，所测间隙为 0.55、1.00、1.50 mm。[初始条件与结果](../../Loads/Qualification/BroadFit/RT28AN/Proof/pilot_handoff.json) |
| 两机悬空 | 端口 4、名义面形、导向销均分剪力时，解得相对倾角 1.076°。按轮毂拟合姿态重建，锁钩至对侧凸轮环最小间隙为 0.0367 mm。该几何检查尚未包括钩尖局部弹性变形。[六分量结果](../../Loads/Qualification/BroadFit/RT28AN/Joint/SixShared/joint_faces.json) · [受载间隙](../../Loads/Qualification/BroadFit/RT28AN/Joint/SixShared/tilted_lock_check.json) |
| 局部承载 | 单钩 64 N 法向叠加 5.4 N 剪力，首轮九种面形的锁钩、接收盘峰值分别约 1455、1342 MPa。独立重新划分网格后，接收盘峰值约 1347 MPa，高于 1103 MPa 限值约 22%。[首轮应力](../../Loads/Qualification/BroadFit/RT28AN/Dual_x_240/mating_contact.csv) · [重新划分网格后的应力](../../Loads/Qualification/BroadFit/RT28AN/Calibrated_x240/mating_contact.csv) |
| 四机支承 | 按两组各两机、各有一处可传递反力矩的支座计算，每处需承担约 9.21 N 支反力、最高约 926 N·mm 反力矩。[布置明细](../../Loads/Qualification/BroadFit/RT28AN/Proof/Loads/chain_supported_pairs.csv) |

RT28AN 保留为装配与载荷对照版。下一版修改接收盘外承力面的高度分布，并用新几何重新划分网格，复查载荷重分配后锁钩和接收盘各自的峰值。当前证据仅来自数字验证。

将本侧止推台、接收盘及焊接背板的弹性变形反馈到两端的接触平衡后，端口 4 名义工况有 57 个止推积分点受力，合计 39.00 N，受力处最大轴向位移 0.0189 mm。本侧接收盘在止推台根部的线弹性峰值约 3299 MPa；加入面形变化后最高约 3467 MPa。该处需要调整承力截面，并复查接触区网格敏感性。在这一量级不能用线弹性峰值预测屈服后的真实应力。[名义止推传力](../../Loads/Qualification/BroadFit/RT28AN/Joint/ElasticSeats/own_housing.json) · [控制面形](../../Loads/Qualification/BroadFit/RT28AN/Joint/ElasticSeats/Form/tangent_plus/own_housing.json)

在该版胶层、碳管材料和边界假设下，方榫接头跨四端口、姿态、夹持及网格组合的碳管破坏指数上界为 0.628，胶层两个方向的上界分别为 0.399 和 0.466，采用的判据界限均为 1。[接头组合应力与破坏指数](../../Loads/Qualification/BroadFit/RT28AN/Proof/Loads/joint_interaction.csv)
