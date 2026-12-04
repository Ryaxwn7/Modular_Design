# RT28T 足端对接试算

RT28T 沿用 Ø13.70 mm 足端、99.91 mm 零位端面和原驱动。此次修改把锁钩顶筋的外缘从 R5.635 收到 R5.589 mm，保留三只锁钩和单侧 26° 旋紧行程。可在 SolidWorks 中查看双足端九个姿态及四腿中立、折叠配置。原生装配的检查中，新增足端干涉均为零。数字强度结果超限，此版本仅供设计对照。[四腿总装](RT28T_FourLeg.SLDASM) · [双足端总装](RT28T_Docking_Pair.SLDASM) · [装配检查](native_assembly_check.csv)

## 候选取舍

下列数值取 240° 锁钩和接收槽的一组保守组合载荷，轴向 64 N、横向 5.4 N，包含轴心偏置、0.16° 周向误差和九种加工面形。每列给出九种结果中的最大单元侧顶点应力，单位 MPa。

| 版本 | 锁钩 | 承力盖 | 背板及焊缝 | 修改 |
|---|---:|---:|---:|---|
| RT28P | 1981.7 | 1442.6 | 686.3 | 加厚钩颈，承力盖开释放让位槽 |
| RT28Q | 1774.8 | 1448.4 | 687.6 | 锁钩顶部增加内侧加强筋 |
| RT28R | 1778.4 | 1244.1 | 656.5 | 让位槽末端与原有 R0.090 mm 支撑圆角相切 |
| RT28T | 6650.4 | 2759.0 | 662.6 | 采用 RT28S 减小端部让位量的承力盖，收窄锁钩顶筋 |
| 材料许用值 | 1585 | 1103 | 828 | 锁钩 MP35N、承力盖 Ti-10V-2Fe-3Al、背板 Ti-6Al-4V |

RT28R 的 R5.9479 mm、36.117° 剖面仅保留原支撑表面的一处交点。旧版同一剖面有三处交点，形成薄边和台阶。RT28R 的三组锁钩—承力盖正反转检查、九个整头名义姿态均无超阈值实体交叠。加入 0.016 mm 轴向叠差后，60° 对接钟位、插到底且尚未旋转时，0.057/0.029 mm 的横向相对偏置使锁钩与对侧凸轮相交 0.000190 mm³。这个条件淘汰了宽顶筋。

RT28T 用原生 SolidWorks 零件复验顶筋加工特征。将精加工深度从 0.010 改为 0.004 mm，再恢复、保存并重开，成品体积为 26.93867 mm³。保留 0.065 mm 的任意方向横向偏置、0.016 mm 轴向叠差时，按凸轮和铆钉实际实体的高度分层，对全部钟位计算的轴向间隙下界为 0.0010 mm。该下界仅覆盖两端平行、已导向的锁钩与对侧驱动。磁吸阶段另测了倾斜和横向误差，768 组数字样本均进入 0.15 mm 的导向接管位置，最小间隙为 0.01352 mm。

RT28S 开始减少承力盖两端的让位量以分散载荷。单独评估较宽顶筋时，减小让位量使更多角向区域参与承载，也使受力接近钩尖外侧的加工交线。锁钩应力峰值落在高度仅 0.000242 mm 的四面体。这个峰值对网格和实体表面过渡敏感，不能据此放行。RT28U 继续使用收窄的顶筋，并把三只锁钩的承力面同时磨平 0.0035 mm，磨削面内缘在 R5.627 至 R5.657 mm 内平滑过渡。

最不利导向轨迹、12.60 mm 板簧反力臂和既定摩擦假设下，RT28T 模型的凸轮轴旋紧、反转和顶开扭矩分别为 8.76、8.76 和 5.69 N·mm，估算可用扭矩为 10.35 N·mm。断电保持计算的下限工况中，越过止退位置所需的弹簧能量与重力可做功之比为 1.115。驱动输出、摩擦和止退力均需实物测量。[驱动计算](../../Loads/Qualification/BroadFit/RT28T/Proof/drive_torque_sensitivity.csv) · [断电保持](../../Loads/Qualification/BroadFit/RT28T/Proof/power_off_detent.csv)

RT28U 修磨后，原钩尖热点周围 0.045 mm 内的最小四面体高度从 0.000081 增至 0.00722 mm。名义面形的锁钩和承力盖峰值分别为 1013 和 1076 MPa。凹面形的载荷仍集中在两端，九组工况仍有超限。RT28V 增加端部让位，RT28W 进一步把承力盖径向过渡起点从 R5.897 提前到 R5.831 mm，沿原支撑圆角收尾。[钩尖网格比较](../../Loads/Qualification/BroadFit/RT28U/tip_mesh_comparison.csv) · [RT28U 面形结果](../../Loads/Qualification/BroadFit/RT28U/Vertex_x_240/mating_contact.csv) · [RT28W 加工尺寸](../../Loads/Qualification/BroadFit/RT28W/model.json)

## 复查数据

- [RT28P 强度](../../Loads/Qualification/BroadFit/RT28P/Vertex_x_240/mating_contact.csv) · [RT28Q 强度](../../Loads/Qualification/BroadFit/RT28Q/Vertex_x_240/mating_contact.csv) · [RT28R 强度](../../Loads/Qualification/BroadFit/RT28R/Vertex_x_240/mating_contact.csv)
- [承力盖剖面坐标](../../Loads/Qualification/BroadFit/RT28R/receiver_exit_sections.csv) · [RT28R 凸轮偏置干涉](../../Loads/Qualification/BroadFit/RT28R/Proof/peer_cam_witnesses.csv) · [RT28T 凸轮与铆钉连续间隙](../../Loads/Qualification/BroadFit/RT28T/Proof/peer_drive_clearance.csv)
- [顶筋原生特征重建](../../Loads/Qualification/BroadFit/RT28T/MD_Compact_Hook_Study.csv) · [磁吸接管](../../Loads/Qualification/BroadFit/RT28T/Proof/pilot_handoff.json) · [四端口载荷](../../Loads/Qualification/BroadFit/RT28T/Proof/Loads/port_strength.csv)
- [RT28S 热点单元质量](../../Loads/Qualification/BroadFit/RT28S/Vertex_x_240/hook_hotspot_mesh.csv) · [RT28U 锁钩加工尺寸](../../Loads/Qualification/BroadFit/RT28U/model.json)
- [RT28T 强度](../../Loads/Qualification/BroadFit/RT28T/Vertex_x_240/mating_contact.csv) · [磁吸正确与错位钟位对照](../../Loads/Qualification/BroadFit/RT28T/Proof/stowed_clock_controls.csv) · [17 段回折](../../Loads/Qualification/BroadFit/RT28T/Proof/fold_tolerance.json)
