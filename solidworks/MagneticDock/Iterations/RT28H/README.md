# RT28H 足端对接候选

本版已完成 17 段回折复核。计入零件及关节偏差后，跨腿或机身的最小间隙下界为 0.10033 mm，同腿为 0.10125 mm。锁钩、两只接收盖和对侧锁钩另做名义及正、反装偏共 33 个离散工位，最大计算重叠量为 1.8×10⁻⁸ mm³，低于模型的几何判据。[回折公差](../../Loads/Qualification/BroadFit/RT28H/Proof/fold_enclosure_result.json) · [偏装工位](../../Loads/Qualification/BroadFit/RT28H/Fit_-1.csv)

SolidWorks 2025 冷开四腿中立、折叠两个配置，各确认 4 只新版足端，均未新增足端干涉。基础机构分别保留 148、152 项既有干涉。局部足端机构、驱动及电控体积合计 656.37 mm³，其中 570.64 mm³ 位于原端头直径内，470.28 mm³ 同时位于原端头轴向范围内。[装配记录](native_assembly_check.csv) · [空间占用](../../Loads/Qualification/BroadFit/RT28H/Proof/package_occupancy.csv)

四机仅首端固定时，根部弯矩上界为 3458.03 N·mm。48 个理想静态双支承布局中，在机身 1 和 3 分别提供支承，每处需承受 9.215 N 和至多 926.29 N·mm 的力偶；该条件要求支承能够传递力矩。[双支承反力](../../Loads/Qualification/BroadFit/RT28H/Proof/Loads/chain_supported_pairs.csv)

[四腿总装](RT28H_FourLeg.SLDASM) · [同型对接副](RT28H_Docking_Pair.SLDASM) · [共用足端](RT28H_Common_Head.SLDASM) · [可编辑锁钩](../../Loads/Qualification/BroadFit/RT28H/MD_Compact_Hook_Study.SLDPRT) · [可编辑接收盖](../../Loads/Qualification/BroadFit/RT28H/MD_Compact_Receiver_Study.SLDPRT)

**本版在 240° 钩位承载超限，卸载反转时钩肩与对侧接收唇干涉。** 原对接面保持 Ø13.70 mm，零位球心至对接面中心为 99.91 mm。整机质量估算 313.217 g，单足端 3.446 g。按该质量和质心重算，两机单端悬空、1.5 倍载荷的四端口最大弯矩上界为 471.37 N·mm。[质量及质心](../../Loads/Qualification/BroadFit/RT28H/Proof/Loads/mass_and_inputs.json) · [六分量载荷](../../Loads/Qualification/BroadFit/RT28H/Proof/Loads/port_strength.csv)

64 N 拉力叠加 5.4 N 横载的九种面形中，锁钩、接收盖和底座含焊区的单元顶点峰值分别为 1589.7、1438.0 和 841.5 MPa，三个峰值可出现在不同面形。按四号端口同时出现的六分量复算，接收盖仍达 1418.8 MPa。方榫—碳管接口的两组胶层相互作用指数分别为 0.399 和 0.458，碳管为 0.628，判据上限均为 1。[偏载](../../Loads/Qualification/BroadFit/RT28H/Vertex_x_240/mating_contact.csv) · [四号端口](../../Loads/Qualification/BroadFit/RT28H/Port4_x_240/mating_contact.csv) · [胶接接口](../../Loads/Qualification/BroadFit/RT28H/Proof/Loads/joint_interaction.csv)

反向凸轮压下托盘至 0.690 mm、两端面贴合时，锁钩与对侧接收盖出现约 0.000076 mm³ 实体重叠。此姿态位于“加载锁紧”和“释放”两个装配配置之间。[逐姿态干涉清单](../../Loads/Qualification/BroadFit/RT28H/Proof/Intermediate/full_head_contacts.csv)

| 候选 | 实体改动与取舍 |
| --- | --- |
| RT28E | 将接收承力面两端修低 0.018 mm，加宽环焊区。240° 钩位九种面形的接收盖峰值为 2176 MPa，按四号端口同一姿态的六分量组合复算为 2083 MPa。[验证记录](../RT28E/README.md) |
| RT28F | 将端部修低量改为 0.011 mm，过渡从 5° 延伸至 13.5°。R0.115 mm 支承圆角在正偏旋紧时与对侧接收盖重叠 0.000216 mm³。恢复 R0.090 mm 后，盖体峰值降至 1312 MPa，仍高于 1103 MPa 屈服下限。[圆角碰撞](../../Loads/Qualification/BroadFit/RT28F/Diagnostic_positive.csv) · [R0.090 mm 接触结果](../../Loads/Qualification/BroadFit/RT28F/R090/Vertex_x_240/mating_contact.csv) |
| RT28G | 将承力唇从 0.384 加厚到 0.424 mm，并延长钩颈 0.040 mm 以保留落座行程。240° 钩位接收盖峰值为 1417 MPa。完整双足端检查在插入、锁紧、加载锁紧三态分别发现 9、3、3 项重叠，涉及对侧凸轮环和铆钉。中立包络直径增加 0.037 mm。[碰撞对清单](../../Loads/Qualification/BroadFit/RT28G/Proof/SeatedPair/full_head_contacts.csv) · [局部应力](../../Loads/Qualification/BroadFit/RT28G/Vertex_x_240/mating_contact.csv) |
| RT28H | 保留加厚接收唇，在钩顶 R5.500–5.585 mm 间渐变修低，外侧减薄 0.040 mm，为对侧凸轮和铆钉让位。SolidWorks 中可编辑 `Peer_cam_tip_clearance` 的切深；已将 0.040 改为 0.030 mm、重建、恢复并冷开验证。[锁钩实改记录](../../Loads/Qualification/BroadFit/RT28H/MD_Compact_Hook_Study.csv) · [实体参数](../../Loads/Qualification/BroadFit/RT28H/model.json) |

三个相对钟位、九个完整双足端配置均无正体积干涉，SolidWorks 重开对接副的九个配置也均为零干涉。中立外接球恢复到 Ø200.242 mm，全俯仰外接球为 Ø200.606 mm。受控磁吸模型中，初始间隙 0.55、1、1.5 mm，横向偏差 0.15、0.35 mm，倾角 ±1°、钟向偏差 ±5° 的 768 个离散组合均进入导向交接位。最小接近间隙只有 0.01766 mm；该数值依赖姿态控制、磁力模型和轴向公差，应在首件上复测。[双头实体检查](../../Loads/Qualification/BroadFit/RT28H/Proof/SeatedPair/full_head_check.json) · [SolidWorks 记录](native_assembly_check.csv) · [整机包络](../../Loads/Qualification/BroadFit/RT28H/Proof/radial_envelope.csv) · [捕获边界](../../Loads/Qualification/BroadFit/RT28H/Proof/pilot_handoff.json)
