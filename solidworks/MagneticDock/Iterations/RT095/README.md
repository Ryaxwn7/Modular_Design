# RT095 同型足端数字样机

打开 [四腿整机](RT095_FourLeg.SLDASM)、[两机对接副](RT095_Docking_Pair.SLDASM) 或 [共用足端](RT095_Common_Head.SLDASM)。装配使用本仓库内的相对文件层级，复制时保留 MagneticDock、FourLeg 和 R23 目录。三钩高度与接收盖十二处入口让位是原生可编辑特征。两个零件在本机做过尺寸实改、恢复、保存和重开。[锁钩零件](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/MD_Compact_Hook_Study.SLDPRT) · [接收盖零件](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/MD_Compact_Receiver_Study.SLDPRT)

## 机构和空间

六极磁阵列先对正。主动端用 30° 凸轮行程抬升三钩 0.70 mm，再转 26° 进入对端接收唇。受拉时托盘有 0.13 mm 轴向浮动供止转齿入座。钩头相对于短钩加长 0.028 mm，收回后最高点比对接面前伸 0.018 mm。两端用同一套零件。零位球心到名义对接面中心保持 99.91 mm。

以新模型替换原足端后，整机质量为 313.178 g，一套足端为 3.436 g。接收盖保持 Ø13.70 mm，驱动支架最大局部半径约 9.12 mm。在收回姿态，足端机械件、驱动和电子件的实体或采购占位体合计 655.18 mm³，其中 86.89% 位于 Ø13.70 mm 圆柱内，71.62% 位于原足端轴向长度内的同径圆柱内。跨关节总线单列。整机以球心计的中立包络直径为 200.242 mm，任意俯仰角的上界为 200.606 mm，与原足端相同。[逐件占用](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Leaf095/package_occupancy.csv) · [逐件包络](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Leaf095/radial_envelope.csv)

| 验证 | 结果 | 适用范围 |
| --- | --- | --- |
| 原生 SolidWorks 重开 | 完整机械对接副 9/9 配置零干涉，四腿总装两配置均无新增干涉 | 中立位及折叠位分别保留原底盘、腿机构既有的 148、152 对干涉记录。[原生记录](native_assembly_check.csv) |
| 四腿回折 | 17/17 段通过。跨腿及底盘最小间隙下界 0.10033 mm，同腿扣除独立零件偏差后为 0.10125 mm | 使用原生中立位导出的 394 个匹配实体及本版本替换实体。[连续路径、公差与几何指纹](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Leaf095/fold_enclosure_result.json) |
| 磁吸接近 | 768/768 个组合进入 0.15 mm 导向交接位。最大销位错差 0.01149 mm，双端突出量及轴向公差计入后的最小净空 0.09766 mm | 初始间隙 0.55、1、1.5 mm，横向偏移 0.15、0.35 mm，倾角 ±1°、钟向误差 ±5°，采用受控倾角与弱强磁力灵敏度模型。[参数、对照与结果](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Leaf095/pilot_handoff.json) |
| 断电静止保持 | 最弱公差的弹性能与可释放重力势能之比为 1.141 | 原弹片配较重的 MP35N 转盘时为 0.802。新弹片厚 0.095 ± 0.005 mm，电机内部不平衡按整机组等效偏心 0.020 mm。[新版计算](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Leaf095/power_off_detent.csv) |
| 方榫、胶层与碳管 | 13 组网格、装偏与材料组合中，钛背壳峰值上界 392.8 MPa，碳管组合利用率最大 0.629，胶层最大 0.460 | 两机单机悬空，载荷含 1.5 倍系数。有限元使用本版背壳、六处塞焊根及实测几何焊环截面，胶层按连续满粘。[材料组合校核](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Leaf095/Loads/joint_interaction.csv) |

## 承载与候选取舍

补入弹片在两处球窝之间持续滑动的摩擦、轴向反力及轴颈损失后，RT095 的锁紧扭矩上界为 8.737 N·mm，超过该版可连续提供的 6.552 N·mm。后续传动改型见 [RT28B](../RT28B/README.md)。

单机悬空时，四端口弯矩上界为 471.31 N·mm，单钩轴向、横向上界分别为 63.405 N、5.370 N。对锁钩与对端接收盖同时施加 64 N 与 5.37 N，计入可分离的支撑、导向面和制造面形误差。新版将退刀起点移至椭圆根部与直段相切之后。正切向分载的九种面形在两组网格下，锁钩最大应力分别为 1,287.9 和 1,405.9 MPa；反切向细网格为 1,413.3 MPa，正径向为 1,483.4 MPa。全强度 MP35N 暂按 1,585 MPa 下限。其余方向、接触压痕及网格收敛仍影响验收。[完整载荷向量](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Leaf095/Loads/port_strength.csv) · [正径向计算](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Combined_x_positive/mating_contact.csv)

四机仅在链首固定、其余三机悬空时，根部弯矩上界为 3,457.60 N·mm，超过两机验证载荷。对于静止四机链，可分别支承第 1、3 个机身，每处夹具承接一对机身并主动承担力偶。按中间截面零力、零力矩分配，48 种端口和钟向组合中每处支承需提供 9.214 N 的力和最高 926.18 N·mm 的力偶。实际柔性支承的反力分配与四机动态运动还需单独验证。[支承反力和力偶](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Leaf095/Loads/chain_supported_pairs.csv)

首件需测磁体位置与六分量捕获力、加工后锁钩磁导率、球窝深度及弹片自由长度、支承卸载后的开锁电流与扭矩。锁肩局部压痕、接收唇焊接热影响区、胶接质量与碳管循环载荷应在同一试件版本上记录。

## Windows 原生装配复现

打开本机 SolidWorks，在仓库根目录执行下列命令。生成器读取对应版本的 CAD 清单与导向状态，放入实际姿态并冷重开检查。已有候选文件会被复验。整机引用原四腿底盘，因此需要保留仓库的原目录层级。

```powershell
$dock = 'solidworks/MagneticDock'
$candidate = "$dock/Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Leaf095"
& "$dock/Native/BuildCandidateAssembly.ps1" -Study $candidate -Drive "$dock/DriveJournal/Leaf095" -OutputDirectory "$dock/Iterations/RT095"
```
