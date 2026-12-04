# RT28N 足端卸载释放与承载

RT28N 可用于查看完整的对接和反转释放几何。三只锁钩的根部圆角为 R0.105 mm，接收盖的六个从动销槽转角为 R0.100 mm。端面直径 Ø13.70 mm，零位球心至端面中心 99.91 mm。新增机构、驱动和电控的实体及占用体积合计 656.18 mm³，其中 570.46 mm³ 位于 Ø13.70 mm 以内，470.10 mm³ 同时位于原轴向长度内。整机估算质量 313.2133 g，单头 3.4450 g。[几何与材料参数](../../Loads/Qualification/BroadFit/RT28N/model.json) · [零件占用](../../Loads/Qualification/BroadFit/RT28N/Proof/package_occupancy.csv) · [质量与质心](../../Loads/Qualification/BroadFit/RT28N/Proof/Loads/mass_and_inputs.json)

[四腿总装](RT28N_FourLeg.SLDASM) · [对接副](RT28N_Docking_Pair.SLDASM) · [共用头](RT28N_Common_Head.SLDASM) · [接收盖](../../Loads/Qualification/BroadFit/RT28N/MD_Compact_Receiver_Study.SLDPRT) · [锁钩](../../Loads/Qualification/BroadFit/RT28L/MD_Compact_Hook_Study.SLDPRT)

## 卸载释放

RT28H 的九个静态配置均无干涉，但在两端面闭合、托盘降至 0.690 mm 后的 26° 至 12° 反转过程中，六个中间姿态的钩肩擦进对侧接收盖。RT28M 将承力面轴向修低 0.022 mm。带正偏差反转时，在 R5.858 至 R5.890 mm 仍出现重叠，其中 26° 的交叠体积为 0.000220 mm³。[RT28H 中间工位](../../Loads/Qualification/BroadFit/RT28H/Proof/Intermediate/full_head_check.json) · [RT28M 碰撞位置](../../Loads/Qualification/BroadFit/RT28M/reverse_contact_locations.csv)

RT28N 将完整修形宽度延伸到 R5.920 mm，并在 R5.948 mm 过渡回原轮廓。正偏、反偏和名义各取 29 个工位，覆盖捕获后的上升、旋转、承力间隙收紧以及卸载后的凸轮回程。检查活动锁钩对本端接收盖、对侧接收盖和对侧锁钩。87 个工位的对侧实体交叠均为零，本端最大计算交叠为 1.8×10⁻⁸ mm³，低于 10⁻⁶ mm³ 几何判据。正偏下，0.70 mm 抬升时可收紧的端面间隙为 0.02561 mm。[正偏](../../Loads/Qualification/BroadFit/RT28N/Release_1.csv) · [反偏](../../Loads/Qualification/BroadFit/RT28N/Release_-1.csv) · [名义](../../Loads/Qualification/BroadFit/RT28N/Release_0.csv)

## 整机与承载

SolidWorks 冷开对接副的九个配置均无报告干涉。四腿中立及折叠位各含四只新版足端，新增足端干涉均为零，分别保留原机构的 148 和 152 项既有干涉。17 段回折的跨腿或机身最小间隙下界为 0.10033 mm，同腿为 0.10125 mm。中立及全俯仰外接球直径分别为 200.242 和 200.606 mm。[原生装配检查](native_assembly_check.csv) · [回折公差分析](../../Loads/Qualification/BroadFit/RT28N/Proof/fold_enclosure_result.json) · [包络](../../Loads/Qualification/BroadFit/RT28N/Proof/radial_envelope.csv)

两机单端悬空、载荷系数 1.5 时，四端口最大弯矩上界为 471.36 N·mm。四机单端固定的根部上界为 3458.00 N·mm。若在第 1、3 机分别提供能传力矩的支承，48 种端口与钟位组合中，每处支承需承受 9.215 N 和最高 926.28 N·mm。[四端口载荷](../../Loads/Qualification/BroadFit/RT28N/Proof/Loads/port_strength.csv) · [双支承平衡](../../Loads/Qualification/BroadFit/RT28N/Proof/Loads/chain_supported_pairs.csv)

240° 钩位在 64 N 拉力、5.4 N 径向力和九种面形误差下，锁钩、接收盖、底座含焊区的单元顶点应力最大值分别为 2008、1513、665 MPa。各零件最大值可来自不同面形，屈服下限分别为 1585、1103、828 MPa。锁钩峰值在上颈与承肩的过渡，接收盖峰值在扩展的让位区。该版未通过承载验收。[接触结果](../../Loads/Qualification/BroadFit/RT28N/Vertex_x_240/mating_contact.csv) · [热点网格](../../Loads/Qualification/BroadFit/RT28N/Vertex_x_240/mesh_quality.json)

磁吸与姿态控制模型在 0.55、1.0、1.5 mm 初始间隙，0.15、0.35 mm 横向偏差，±1° 倾角、±5° 钟向偏差及模型增益扰动的 768 个离散组合中均到达导向交接位置。最小计算接近间隙为 0.01766 mm。结果依赖低速受控接近、磁体强度及装配公差，后续需在实物上测量。[捕获组合与控制组](../../Loads/Qualification/BroadFit/RT28N/Proof/pilot_handoff.json)

四号端口同一姿态六分量映射到 240° 钩位后，复算峰值为锁钩 1947 MPa、接收盖 1459 MPa、底座含焊区 645 MPa。放大偏载与真实姿态组合都判定锁钩和接收盖超限。方榫碳管的失效指数上界为 0.628，两组胶面指数为 0.399 和 0.466。按本版实际落座间隙重测，止转销全径有效接收长度下界为 0.304 mm，销等效应力上界 170 MPa。[端口姿态复算](../../Loads/Qualification/BroadFit/RT28N/Port4_x_240/mating_contact.csv) · [方榫与胶层](../../Loads/Qualification/BroadFit/RT28N/Proof/Loads/joint_interaction.csv) · [止转销有效接收长度](../../Loads/Qualification/BroadFit/RT28N/Proof/Loads/guide_engagement.json)

驱动计算采用凸轮环端扭矩。支承并卸载后，插入旋紧、退锁起始、反转收回、顶开四段分别需要最高 8.762、8.034、8.762、5.686 N·mm；给定传动效率与电机工况下可用 10.353 N·mm。断电止退簧片在模型下限、公称重心偏心上限假设下，越出定位槽的能垒为重力做功的 1.120 倍。该比值仅覆盖模型中的准静态重力扰动。轴颈摩擦、簧片曲线、偏心、磁体和焊带仍需实物核验。[驱动敏感性](../../Loads/Qualification/BroadFit/RT28N/Proof/drive_torque_sensitivity.csv) · [断电保持](../../Loads/Qualification/BroadFit/RT28N/Proof/power_off_detent.csv)

### 复算

从仓库根目录运行。CAD 环境需能导入 OCP；接触求解环境需有项目使用的 Gmsh、scikit-fem 及稀疏分解依赖。RT28N 原始的 0.135/0.045 mm 网格在锁钩圆角过渡处产生零体积四面体。下列结果使用 0.130/0.043 mm 网格，重建热点单元并检查单元形状。

```powershell
$dock = 'solidworks/MagneticDock'
$broad = "$dock/Loads/Qualification/BroadFit"
$study = "$broad/RT28N"
$cad = '.\swarm-bots\.venv\Scripts\python.exe'
$fem = "$env:TEMP/magdock-strength-fem/Scripts/python.exe"
& $cad "$broad/check_lock_fit.py" --rotor "$broad/RT28L/nominal.step" --cap "$study/receiver_plate.step" --output "$env:TEMP/RT28N_release_positive.csv" --roll .16 --offset -.032 -.015 --journal .025 .014 --measure-loaded-seat --release
& $fem "$dock/Loads/mating_contact.py" --model "$study/model.json" --output "$env:TEMP/RT28N_240" --formed-rotor "$broad/RT28L/mesh_limit.step" --mesh .130 --face-mesh .043 --radial-cells 9 --arc-cells 18 --active-site 240 --passive-site 240 --radial-offset -.064 --tangential-offset .020 --roll .16 --load 64 --shear-xy 5.4 0 --master-side receiver --beta-cap --distributed-stops --rotor-alloy "$dock/Loads/rotor_alloy_comparison.json" --vertex-stress
```
