# RT28I 足端对接副

本版保留 RT28H 的 MP35N 锁钩与驱动，在三组入口之间将接收盖承力唇内壁精加工至 R5.640 mm，去除两处 0.010 mm 径向台阶。三组共去除约 0.118 mm³。单足端质量为 3.44525 g，整机估算质量为 313.21444 g。[加工参数](../../Loads/Qualification/BroadFit/RT28I/model.json) · [质量与质心](../../Loads/Qualification/BroadFit/RT28I/Proof/Loads/mass_and_inputs.json)

[四腿总装](RT28I_FourLeg.SLDASM) · [同型对接副](RT28I_Docking_Pair.SLDASM) · [足端子装配](RT28I_Common_Head.SLDASM) · [可编辑接收盖](../../Loads/Qualification/BroadFit/RT28I/MD_Compact_Receiver_Study.SLDPRT) · [可编辑锁钩](../../Loads/Qualification/BroadFit/RT28I/MD_Compact_Hook_Study.SLDPRT)

SolidWorks 冷开对接副，九个配置均无报告干涉。装入四腿后，折叠及中立各确认四只新版头，新增头部干涉均为零，原机构分别有 152 和 148 项既有干涉。17 段回折的跨腿或机身最小间隙下界为 0.10033 mm，同腿为 0.10125 mm。中立及全俯仰外接球直径为 200.242 和 200.606 mm。[SolidWorks 重开记录](native_assembly_check.csv) · [双头姿态](../../Loads/Qualification/BroadFit/RT28I/Proof/SeatedPair/full_head_check.json) · [回折公差](../../Loads/Qualification/BroadFit/RT28I/Proof/fold_enclosure_result.json) · [包络](../../Loads/Qualification/BroadFit/RT28I/Proof/radial_envelope.csv)

## 承载结果与后续修形

240° 钩位按同一组 64 N 轴向、5.4 N 径向外载计算九种面形。RT28I 的盖体峰值位于从动销槽外端，坐标为 R6.264 mm、整机足端局部极角 283.1°、Z52.850 mm。下表记录每个零件在九种面形中的最大单元顶点应力，单位为 MPa。[RT28I 接触计算](../../Loads/Qualification/BroadFit/RT28I/Vertex_x_240/mating_contact.csv)

| 版本 | 锁钩 | 接收盖 | 底座含焊区 |
| --- | ---: | ---: | ---: |
| RT28H | 1589.7 | 1438.0 | 841.5 |
| RT28I | 1608.4 | 1272.2 | 795.7 |
| RT28J | 1595.1 | 1106.3 | 682.7 |
| 模型采用的屈服下限 | 1585 | 1103 | 828 |

RT28H 的自由接缝位移回放识别出 R6.8 mm 处最大 0.00153 mm 的计算穿透，表明焊圈外侧未连接接触面的建模方式会影响局部响应。RT28J 将接收盖与底座的环焊外半径由 6.61 延至 6.80 mm，并按有效熔合仅到 6.74 mm 单独计算。两套实体均在已有母材内，整体尺寸和占用体积守恒。焊后材料性能、能达到的有效熔合宽度及热变形仍需试件验证。[位移回放](../../Loads/Qualification/BroadFit/RT28H/Vertex_x_240/unwelded_seam.csv) · [焊区公差实体](../../Loads/Qualification/BroadFit/RT28J/model.json) · [RT28J 接触计算](../../Loads/Qualification/BroadFit/RT28J/Vertex_x_240/mating_contact.csv)

后续样件把从动销槽的六道竖边加 R0.100 mm 圆角，已在 SolidWorks 将半径改为 0.120 mm，重建后恢复原值，保存并冷开复验。锁钩根部另由 R0.075 调至 R0.105 mm。对应的接收盖和锁钩均有原生零件。[槽口圆角实改记录](../../Loads/Qualification/BroadFit/RT28K/MD_Compact_Receiver_Study.csv) · [带圆角接收盖](../../Loads/Qualification/BroadFit/RT28K/MD_Compact_Receiver_Study.SLDPRT) · [加大根部圆角的锁钩](../../Loads/Qualification/BroadFit/RT28L/MD_Compact_Hook_Study.SLDPRT)
