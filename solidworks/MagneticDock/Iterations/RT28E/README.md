# RT28E 足端与承载复核

SolidWorks 2025 重开后，对接副 9 个配置均为零干涉。四腿中立与折叠位均装入 4 只本版足端，涉及新足端的干涉为零。原底盘及关节的既有干涉分别为 148、152 项。[SolidWorks 原生检查](native_assembly_check.csv)

方榫—胶层—碳管接口按同一姿态的重力和力矩复算，涵盖四端口、对接钟位、胶层与管材弹性模量、管偏心和支承位置。以 1 为上限，两个方向胶面的最大组合利用率分别为 0.399 和 0.458，碳管为 0.628。此项数字结果独立于接收盖的局部接触超限。[胶层与碳管交互校核](../../Loads/Qualification/BroadFit/RT28E/Proof/Loads/joint_interaction.csv) · [输入指纹](../../Loads/Qualification/BroadFit/RT28E/Proof/Loads/bonded_inputs.json)

[四腿总装](RT28E_FourLeg.SLDASM) · [同型对接副](RT28E_Docking_Pair.SLDASM) · [共用足端](RT28E_Common_Head.SLDASM) · [可编辑接收盖](../../Loads/Qualification/BroadFit/RT28E/MD_Compact_Receiver_Study.SLDPRT) · [可编辑锁钩](../../Loads/Qualification/BroadFit/RT28E/MD_Compact_Hook_Study.SLDPRT)

**接收盖在两机单端悬空的设计工况下超限。** 本版保留 Ø13.70 mm 对接面和 99.91 mm 球心基准。三处接收承力面的名义凸起降至 0.002 mm，每个承力面从中心两侧 7° 起逐渐修低，在 12° 处达到 0.018 mm。环焊熔合区从 R6.37–6.61 mm 加宽至 R6.30–6.61 mm，新增的 0.418 mm³ 熔合区全部位于原背体金属内。整机质量估算 313.209 g。[承力面、背体和熔合区](../../Loads/Qualification/BroadFit/RT28E/Rim030/model.json) · [零件编辑后重建、恢复与重开记录](../../Loads/Qualification/BroadFit/RT28E/MD_Compact_Receiver_Study.csv)

| 240° 钩位，九种面形的最大单元顶点应力 | 锁钩 MP35N | 接收盖 Ti-10V-2Fe-3Al | 背体及焊区 Ti-6Al-4V |
| --- | ---: | ---: | ---: |
| RT28D，64 N 轴拉与 5.4 N 正径向 | 6072 MPa | 1786 MPa | 869 MPa |
| RT28E，同载荷、同制造面形范围 | 1539 MPa | 2176 MPa | 789 MPa |
| RT28E，四号端口同一重力姿态的组合反力 | 1463 MPa | 2083 MPa | 766 MPa |
| 采用的材料屈服下限 | 1585 MPa | 1103 MPa | 828 MPa |

四号端口组合工况的力为 (−0.3214, −4.5956, 0.0677) N，力矩为 (−461.263, 32.243, −0.793) N·mm。按三处轴向反力、首先接触的导向件承接横向力、三处共同平衡剩余扭矩求得 240° 钩位的轴向、径向、切向力分别为 62.0465、4.6068、−0.0532 N。每次均衡验算三项力和三项力矩。864 条记录覆盖四端口、四种切口坐标、三个钩位、两种横向分配和九个载荷方向指标；本版已将上表所列组合回代三维接触模型。[六分量工况](../../Loads/Qualification/BroadFit/RT28E/Port4_x_240/selected_wrench.json) · [组合应力](../../Loads/Qualification/BroadFit/RT28E/Port4_x_240/mating_contact.csv) · [全部候选载荷](../../Loads/Qualification/BroadFit/RT28E/Proof/Loads/hook_wrenches.csv)

64 N 复测中，凹形负倾斜使接收盖热点位于 R5.746 mm、局部钟向 25.556°。该四面体的形状质量指标为 0.617，正四面体为 1。同工况平均压力最高的接触格为 3.196 GPa。RT28D 极端钩尖峰值所在单元的指标仅为 0.062，其数值对剖分敏感。超过屈服后的线弹性应力用于识别风险，不能作为塑性变形量。[RT28E 网格和热点](../../Loads/Qualification/BroadFit/RT28E/Vertex_x_240/mesh_quality.json) · [RT28D 对照](../../Loads/Qualification/BroadFit/RT28D/Vertex_x_240/mesh_quality.json)

两只完整足端在三个对接钟位的九个配置中均无正体积干涉。四腿全程 17 段回折通过，跨腿或机身以及同腿间隙下界分别为 0.10033、0.10125 mm。中立和全俯仰外接球直径分别为 200.242、200.606 mm。受控磁吸模型的 768 个离散初态均进入导向区，最大导向载荷 0.261 N。可用凸轮扭矩为 10.353 N·mm，锁紧需最高 8.762 N·mm，支承卸载后的脱座和顶开分别需 8.034 和 5.686 N·mm。最弱弹片条件下断电保持能量比为 1.125。[几何对接副](../../Loads/Qualification/BroadFit/RT28E/Proof/SeatedPair/full_head_check.json) · [回折](../../Loads/Qualification/BroadFit/RT28E/Proof/fold_enclosure_result.json) · [磁吸交接](../../Loads/Qualification/BroadFit/RT28E/Proof/pilot_handoff.json) · [驱动](../../Loads/Qualification/BroadFit/RT28E/Proof/drive_torque_sensitivity.csv) · [断电](../../Loads/Qualification/BroadFit/RT28E/Proof/power_off_detent.csv)

复算时，从仓库根目录调用 `Loads/Qualification/BroadFit/paired_shoulders.py` 对 RT28D 指定 `--retain-hook --crown .002 --end-relief 7 12 .018`，接着调用同目录的 `rim_fusion.py` 并指定 `--inner 6.30`。将两脚的几何与材料输入送入 `Loads/mating_contact.py`，网格和载荷的实参见[计算参数](../../Loads/Qualification/BroadFit/RT28E/Vertex_x_240/parameters.json)。再以 `Loads/hook_wrenches.py` 读取本版 Proof/Loads，指定上述参数文件和 `--site 240 --criterion axial_plus_shear_0`，可重跑四号端口组合工况。脚本路径均相对 solidworks/MagneticDock。首件仍需测量面形和焊缝、接触压痕、磁力、齿隙和带支承释放扭矩。
