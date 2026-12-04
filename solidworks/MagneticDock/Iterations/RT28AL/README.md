# RT28AL 足端对接样机

从[四腿总装](RT28AL_FourLeg.SLDASM)查看集成，从[双足装配](RT28AL_Docking_Pair.SLDASM)切换对接配置。此版沿用 RT28AK 的锁钩，在接收盘外侧承力面中央磨去 0.009 mm、在周向两端额外修去 0.020 mm，以减少载荷集中。[接收盘零件](../../Loads/Qualification/BroadFit/RT28AL/MD_Compact_Receiver_Study.SLDPRT)中可修改从动件凹槽圆角，已验证将圆角从 0.10 改为 0.12 mm、恢复后保存并重新打开。[重建记录](../../Loads/Qualification/BroadFit/RT28AL/MD_Compact_Receiver_Study.csv)

| 项目 | 数字验证结果 |
| --- | --- |
| 运动配置 | 双足装配 9 个配置均为零干涉。四腿折叠、零位均无涉及新增足端的相交，原机构分别为 152、148 项。[SolidWorks 记录](native_assembly_check.csv) |
| 质量与包络 | 单只完整足端 3.437 g，单机 313.181 g。零位及全俯仰径向包络的直径上界分别约 200.36 和 200.63 mm。[质量与质心](../../Loads/Qualification/BroadFit/RT28AL/Proof/Loads/mass_and_inputs.json) · [部件包络](../../Loads/Qualification/BroadFit/RT28AL/Proof/radial_envelope.csv) |
| 磁吸交接 | 初始间隙 0.55、1.00、1.50 mm，横向偏差 0.15、0.35 mm，倾角 ±1°、钟向误差 ±5°。受控准静态模型的 768 个样本均进入导向交接位，最小净空余量为 0.01352 mm。[交接计算](../../Loads/Qualification/BroadFit/RT28AL/Proof/pilot_handoff.json) |
| 内外肩分担 | 64 N 法向力叠加 5.4 N 剪力时，平面工况的内肩从 RT28AK 的 6.84 N 提升到 23.12 N；最不利凹面工况之一，外肩从约 61 N 降到约 40 N。[RT28AK 对照](../../Loads/Qualification/BroadFit/RT28AK/Dual_x_240/mating_contact.csv) · [RT28AL 九种面形](../../Loads/Qualification/BroadFit/RT28AL/Dual_x_240/mating_contact.csv) |
| 单钩强度 | 九种面形的锁钩峰值最高 1524 MPa，当前采用的限值为 1585 MPa。接收盘最高 1470 MPa，超过 1103 MPa 限值约 33%。控制工况为 hollow_plus，峰值位于承力面下约 0.039 mm。[应力记录](../../Loads/Qualification/BroadFit/RT28AL/Dual_x_240/mating_contact.csv) · [控制单元网格质量](../../Loads/Qualification/BroadFit/RT28AL/Dual_x_240/cap_hotspot_mesh.csv) |
| 四机载荷边界 | 两个能同时提供支反力和反力矩的支座，每个支座各支承一对模块。在已枚举的 48 种布置中，每处的支反力为 9.214 N，反力矩上界为 926.2 N·mm。支座需同时承担力和力矩。[逐布置计算](../../Loads/Qualification/BroadFit/RT28AL/Proof/Loads/chain_supported_pairs.csv) |

RT28AL 用于数字评审。接收盘在当前单钩筛查中超限，装配中的位置干涉检查也不能代替受载变形检查，尚未达到悬空承载验收条件。

RT28AL 的端口 4 六分量悬空算例已经收敛。在导向销均分横向力、接触面取名义形状的条件下，两片接收盘直接承担 38.87 N 压力。锁钩、对侧接收盘的峰值分别约 1465、774 MPa。按求出的姿态重建实体时，两端倾斜 1.074°，锁钩顶部仍与对侧凸轮环相交 0.00340 mm³。轮毂拟合重建未包含钩头局部弹性弯曲，强度结论还需覆盖制造偏差及其他受载姿态。[六分量及应力](../../Loads/Qualification/BroadFit/RT28AL/Joint/SixShared/joint_faces.json) · [受载相交明细](../../Loads/Qualification/BroadFit/RT28AL/Joint/SixShared/tilted_lock_contacts.csv)

## 后续改型对照

RT28AK 的端口 4 悬空算例同时施加六个载荷分量。名义形状、均分导向销剪力假设下，静止盘面合计承压 38.74 N，120° 锁钩承拉 39.38 N。按有限元求出的盘面姿态和转子轮毂姿态重建完整实体，倾角 1.020° 时锁钩与对侧凸轮环相交 0.00199 mm³。该重建保留轮毂的转动和移动，局部弹性弯曲只反映在有限元结果中。[六分量平衡](../../Loads/Qualification/BroadFit/RT28AK/Joint/SixShared/joint_faces.json) · [干涉位置](../../Loads/Qualification/BroadFit/RT28AK/Joint/SixShared/tilted_lock_check.json)

RT28AM 在锁钩外缘承力面额外修去 0.012 mm，同一 64 N 筛查下接收盘峰值升至至少 2252 MPa，选型保留 RT28AL 承力面。RT28AN 转而降低锁钩外端顶部，在 RT28AK 的同一受载姿态下复测五个位置，消除了上述凸轮相交。RT28AN 仍需按自身刚度求解悬空工况，并复核接收盘的强度。[RT28AM 筛查](../../Loads/Qualification/BroadFit/RT28AM/Dual_x_240/mating_contact.csv) · [RT28AN 同姿态对照](../../Loads/Qualification/BroadFit/RT28AN/Proof/AK_load_pose/tilted_lock_check.json)
