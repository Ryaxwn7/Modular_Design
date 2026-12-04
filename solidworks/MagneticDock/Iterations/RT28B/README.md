# RT28B 同型足端数字样机

[四腿总装](RT28B_FourLeg.SLDASM) · [对接副](RT28B_Docking_Pair.SLDASM) · [单足端](RT28B_Common_Head.SLDASM)。在本机 SolidWorks 2025 打开，保留仓库原目录层级。锁钩高度与接收盖入口具备可编辑特征，两级传动的三件齿轮由齿形参数生成，保存为原生实体零件。

| 项目 | 本版数字结果 |
| --- | --- |
| 空间占用 | 保留 99.91 mm 对接基准和 Ø13.70 mm 接收盖。整机 313.210 g，单足端 3.444 g。足端机械、电控与驱动共占 656.21 mm³，其中 570.48 mm³ 位于 Ø13.70 mm 同轴圆柱内，470.44 mm³ 同时位于原端头轴向范围内。电机夹座局部半径 9.121 mm。跨关节总线另计。[占用明细](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Ratio28FormB/package_occupancy.csv) |
| 整机运动 | 中立外接球 Ø200.242 mm，任意俯仰角包络 Ø200.606 mm，均与原端头相同。17 段回折全部通过，计入偏差后与另一条腿或底盘的最小间隙下界 0.10033 mm，同腿为 0.10125 mm。[包络](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Ratio28FormB/radial_envelope.csv) · [回折](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Ratio28FormB/fold_enclosure_result.json) |
| 完整对接副 | 本机重开后 9 个配置均为零干涉。四腿中立、折叠位均有四个新足端，新增干涉为零，原底盘与腿机构分别有 148、152 项既有干涉。独立实体计算检查三个被动端钟向，受载落座面间隙 0.13922 mm。[SolidWorks 记录](native_assembly_check.csv) · [实体结果](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Ratio28FormB/SeatedPair/full_head_check.json) |
| 传动与保持 | 连续可用 10.353 N·mm；锁紧和回转收钩最多需 8.762 N·mm，受支承后的脱座需 8.034 N·mm，顶开需 5.686 N·mm。最弱弹片公差下，断电越过球窝所需弹性能为可释放重力势能的 1.127 倍。脱座工况限定残余轴拉 0.035 N、横力 0.05 N、弯矩 0.20 N·mm、扭矩 0.10 N·mm。[扭矩](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Ratio28FormB/drive_torque_sensitivity.csv) · [断电](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Ratio28FormB/power_off_detent.csv) |
| 传动公差 | 保留 2.88 和 4.50 mm 两处中心距，外啮合 13/51、内啮合 12/87，凸轮减速比 28.442。针对中心距 ±0.040 mm、各侧轮廓误差 0.006 mm，对全齿距的空转间隙作连续包围检查，齿顶缩短后的最小理论重合度分别为 1.037、1.126。计入上游减速器假定 4° 回差，两级累加后，刚性凸轮端换向空行程上界为 2.288°。操作时需由实际端位确认完全锁紧或释放。[齿形输入](../../DriveJournal/form_b.json) · [间隙与重合度](../../DriveJournal/Ratio28FormB/rolling_clearance.csv) · [双向齿面接触界限](../../DriveJournal/Ratio28FormB/reversal.json) |
| 两机与四机 | 两机单端悬空，含 1.5 倍系数的四端口最大弯矩 471.36 N·mm。单钩轴拉和横向力分别以 63.412 N、5.371 N 为界。13 组碳管与胶接模型的最大利用率分别为 0.629、0.460。四机链仅首端固定时可达 3457.96 N·mm；分别支承机身 1 和 3 的理想静止工况，每个支承需承担 9.215 N 和最多 926.27 N·mm 的力偶。[六分量载荷](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Ratio28FormB/Loads/port_strength.csv) · [碳管与胶接](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Ratio28FormB/Loads/joint_interaction.csv) · [四机支承](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Ratio28FormB/Loads/chain_supported_pairs.csv) |

RT095 的 18 倍减速机构未达到连续扭矩要求。RT28A 提高了减速比，在名义位形通过 SolidWorks 重建，但外啮合在中心距 −0.040 mm 时产生 0.000307 mm² 齿廓重叠，中心距 +0.040 mm 时理论重合度降至 0.783。RT28B 为两级齿轮分别调整齿顶、齿根和齿厚，将复合轮毂半径减到 0.550 mm。电机小齿轮孔至齿根最小料厚只剩 0.0467 mm，齿根强度、轴上固定与实际加工能力仍需校核。[RT28A 几何检查](../RT28A/native_assembly_check.csv) · [RT28A 齿面失效工况](../../DriveJournal/Ratio28Hub060/rolling_clearance.csv)

**RT28B 未通过接收盖强度验收。** 单钩 64 N 轴拉与 5.4 N 正径向力同时作用于零度钩位。对九种面形细化到 0.045 mm 接触区网格后，最不利组合的接收盖局部应力从上一组网格的 1067.85 MPa 上升到 1117.68 MPa，超过 Ti-10V-2Fe-3Al 的 1103 MPa 屈服下限。该点位于承力唇背面，距焊缝 0.50 mm 内的材料在此工况最高为 775.52 MPa。全组最大接触格平均压力为 3.341 GPa，仍需校核压痕。[细网格九种面形](../../Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Ratio28FormB/Fine_x_0/mating_contact.csv)

各钟向的组合载荷、收敛性、钢件与加工后锁钩对捕获范围的影响仍待验收。首件应测量实际齿形和回差、捕获六分量力、满载断电保持、卸载后的释放扭矩和重复对接后的磨损。

## Windows 复现

在仓库根目录执行。原生装配使用本版本实体碰撞与质量清单，已有装配进入重开复验。更改齿形后需使用新的版本目录，重新生成实体、载荷和碰撞结果。

```powershell
$dock = 'solidworks/MagneticDock'
$drive = "$dock/DriveJournal"
$study = "$dock/Loads/Qualification/BroadFit/Mouth_R160_T050_Carrier_Clear_Slot/Clock33_MP/Radial08/RootTangent/Ratio28FormB"
$cad = '.\swarm-bots\.venv\Scripts\python.exe'
& $cad "$drive/check_gear_mesh.py" "$drive/Ratio28FormB" --profile-allowance .006 --center-intervals 80
& $cad "$drive/reversal.py" "$drive/Ratio28FormB"
& "$dock/Native/BuildCandidateAssembly.ps1" -Study $study -Drive "$drive/Ratio28FormB" -OutputDirectory "$dock/Iterations/RT28B"
```

要从齿形参数另建传动实体，运行 `gear_trial.py`，依次传入基线 `DriveJournal/Leaf095` 和新的输出目录，并指定 `--hub-radius .550 --profiles solidworks/MagneticDock/DriveJournal/form_b.json`。
