# RT28AI 四腿足端数字样机

用 SolidWorks 打开同目录的 `RT28AI_FourLeg.SLDASM` 查看四腿集成，用 `RT28AI_Docking_Pair.SLDASM` 查看同型足端的对接顺序。保留同目录子装配及 `Parts` 的相对位置。此版在锁钩下方增加内侧托肩，悬空受弯时由对侧托肩承压。

| 数字检查 | 结果 |
| --- | --- |
| SolidWorks 总装 | 双足端的 9 个配置均为零干涉。四腿 Folded、Neutral 中涉及新增足端的干涉均为零，原机构分别报告 152、148 项。见 [原生装配记录](native_assembly_check.csv)。 |
| 整机回折 | 17 段通过。同腿运动件计入零件偏移后的间隙下界为 0.10049 mm。见 [回折记录](../../Loads/Qualification/BroadFit/RT28AI/Proof/fold_tolerance.json)。 |
| 磁吸交接 | 准静态模型覆盖 768 个离散工况，全部完成导向交接。见 [捕获工况](../../Loads/Qualification/BroadFit/RT28AI/Proof/pilot_handoff.csv)。 |
| 悬空受弯 | 端口 4 的受载姿态重建中，锁钩与对侧凸轮环相交 0.00641 mm³，姿态倾角为 0.36836°。见 [相交零件及体积](../../Loads/Qualification/BroadFit/RT28AI/Proof/tilted_lock_contacts.csv)。 |
| 单钩接触筛查 | 64 N 法向力叠加 5.4 N 剪力，九种面形中最不利的锁钩和接收盘分别约为 2134 MPa 和 2333 MPa，超过本轮采用的 1585 MPa 和 1103 MPa 限值。见 [逐工况计算结果](../../Loads/Qualification/BroadFit/RT28AI/Dual_x_240/mating_contact.csv)。 |

RT28AI 保留作几何与载荷对照。后续用同一载荷和偏差复测抬高托肩、加宽外侧承力面两项修改。本目录记录的是数字验证，尚未完成实物承载或释放试验。
