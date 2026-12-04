# RT28AR 止推台加劲试件

此版在接收盘三个薄台肩的根部加料，零件可在 [SolidWorks](../../Loads/Qualification/BroadFit/RT28AR/RT28AR_Receiver.SLDPRT) 中打开。[四腿总装](RT28AR_FourLeg.SLDASM) 和 [双足装配](RT28AR_Docking_Pair.SLDASM) 保留了用于对照的安装与锁紧配置。

| 检查 | 数字结果 |
| --- | --- |
| 加劲位置 | 从 RT28AQ 的 21.8° 周向终点缩至 20.75°，端部渐变角为 0.70°。重开后的原生接收盘体积为 47.94161 mm³，比 RT28AO 增加 0.00825 mm³。[零件编辑记录](../../Loads/Qualification/BroadFit/RT28AR/RT28AR_Receiver.csv) · [根部剖面](../../Loads/Qualification/BroadFit/RT28AR/Proof/thrust_shelf_section.png) |
| 装配 | 双足 9 个名义配置均无实体干涉，四腿折叠及零位均无涉及新增足端的干涉。[原生装配记录](native_assembly_check.csv) |
| 正向偏差 | 在相对转角偏差 +0.16°、轴线偏移 (−0.032, −0.015) mm、轴颈偏移 (+0.025, +0.014) mm 下，29 个锁紧和释放位置均无相交。[逐位置结果](../../Loads/Qualification/BroadFit/RT28AR/Release_positive.csv) |
| 反向偏差 | 三组偏差反向后，面间距 0.130 mm 时，锁钩与对侧接收盘已相交约 0.0000152 mm³。相交区域位于半径 5.888 mm、局部周向角 20.289°。此处妨碍肩面按设计顺序就座。[相交区域坐标和体积](../../Loads/Qualification/BroadFit/RT28AR/Proof/entry_negative.json) |

RT28AR 保留为载荷路径与时序干涉的对照试件。反向偏差导致此版未通过对接验收。RT28AT 改用 RT28AO 接收盘，并在锁钩转子的翼面加工 0.030 mm 避让槽，以改变载荷传入薄台肩的位置。[转子加工量与模型来源](../../Loads/Qualification/BroadFit/RT28AT/model.json)
