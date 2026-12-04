# RT28AV 足端内圈止推面

RT28AT 的三个释放偏差工况各检查了 29 个位置，未发现超出 0.000001 mm³ 的相交。沿用 RT28AO 的端口 4 悬空载荷后，本侧接收盘在名义面形下的峰值从 3271 降至 2745 MPa，九种面形中的最高值为 2904 MPa，仍高于接收盘材料的 1103 MPa 屈服参考值。仅给外侧锁翼开卸载槽不足以通过承载验收。[RT28AT 本侧应力](../../Loads/Qualification/BroadFit/RT28AT/Joint/Matched_AO/own_housing.json) · [各面形结果](../../Loads/Qualification/BroadFit/RT28AT/Joint/Matched_AO/Form)

RT28AV 从 RT28AU 的原生 SolidWorks 零件继续建模。在转子半径 3.755 至 3.875 mm 处增加一圈轴向承力面，并在本侧接收盘底面加工半径 3.705 至 3.925 mm 的对应环槽。设计意图是让载荷传入接收盘内圈，减少外侧薄台肩承担的轴向力。原生特征保留两道直径、基准平面和轴向尺寸。[锁环零件](../../Loads/Qualification/BroadFit/RT28AV/RT28AV_Hook_Adjustable.SLDPRT) · [接收盘零件](../../Loads/Qualification/BroadFit/RT28AV/RT28AV_Receiver.SLDPRT)

| 检查 | 结果 |
| --- | --- |
| 原生可编辑性 | 转子凸台高度从 0.115 调为 0.123 mm，接收盘切深从 0.266 调为 0.258 mm。两件均已重建、恢复尺寸、保存并重新打开。[转子记录](../../Loads/Qualification/BroadFit/RT28AV/RT28AV_Hook_Adjustable.csv) · [接收盘记录](../../Loads/Qualification/BroadFit/RT28AV/RT28AV_Receiver.csv) |
| 内圈止推面重叠 | 升程 0.83 mm、锁紧转角 26° 时，名义轴向间隙 0.001 mm。三个轴颈位置的实体投影重叠面积为 2.867 至 2.876 mm²。实际受力面积取决于弹性接触及轴向公差。[重叠测量](../../Loads/Qualification/BroadFit/RT28AV/Proof/inner_race_overlap.csv) |
| 质量 | 足端模型质量为 3.43669 g，四腿整机 313.18021 g。对比 RT28AU，每个足端增加约 1.13 mg。[RT28AV 质量与质心](../../Loads/Qualification/BroadFit/RT28AV/Proof/Loads/mass_and_inputs.json) · [RT28AU 质量与质心](../../Loads/Qualification/BroadFit/RT28AU/Proof/Loads/mass_and_inputs.json) |
| 两足运动 | 包含内部驱动与导向件的九个刚体状态均未检出正体积相交。[双头检查](../../Loads/Qualification/BroadFit/RT28AV/Proof/SeatedPair/full_head_check.json) |
| 四腿回折路径 | 对新件与原扫掠实体做精确布尔差集。新转子增加的材料全部落在随同一条腿运动的已验证包络内，接收盘也完全在该包络内。复核 3768 对运动实体后，原 17 段路径的最小跨腿及底盘间隙下界为 0.10033 mm，同腿计入零件偏差后的间隙下界为 0.10125 mm。[几何包含和逐段间隙](../../Loads/Qualification/BroadFit/RT28AV/Proof/fold_containment.json) |
| 端面高度敏感性 | 试算将转子止推面升高 0.008 mm，并将接收盘槽底降低 0.008 mm。在对中位置，首个硬止挡出现在 0.81498 至 0.81502 mm 升程；对侧就位间距为 0.13844 mm，止转键最小实测几何啮合深度降至 0.059 mm。这组偏差是设计试算值，实物加工能力待测。[止挡位置](../../Loads/Qualification/BroadFit/RT28AV/Proof/RaceTolerance/early/stop_0.json) · [键深](../../Loads/Qualification/BroadFit/RT28AV/Proof/RaceTolerance/early/key_depth.json) |

承载验收尚待本侧止推反力分配、局部应力、受载凸轮间隙及制造偏差结果。若端面高度偏差使内圈提前接触，还需用实际止挡位置复核对侧锁钩就位与卸载释放。
