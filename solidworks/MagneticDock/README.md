# 磁吸与短行程螺旋锁紧足端

**RT28N 已在 SolidWorks 冷开四腿总装和同型对接副，仍有锁钩及接收盖的局部强度超限。** 六极磁阵列引导两只相同足端对接，单侧凸轮抬升并旋转三只 MP35N 锁钩。该版在卸载反转时给钩肩让位，名义及两组偏装下共检查 87 个局部工位。17 段回折满足原间隙判据，中立和全俯仰外接球分别为 Ø200.242 和 Ø200.606 mm。[RT28N 四腿总装](Iterations/RT28N/RT28N_FourLeg.SLDASM) · [RT28N 对接副](Iterations/RT28N/RT28N_Docking_Pair.SLDASM) · [当前验证记录](Iterations/RT28N/README.md) · [接收唇与焊带取舍](Iterations/RT28I/README.md)

以下 MD 文件为上一版基线。该版锁钩的局部复算峰值为 1,151 MPa，材料屈服下限为 1,103 MPa。[基线网格复核](Loads/rotor_root_refinement.csv) · [机构与工况数据](Geometry/README.md)

| 在 SolidWorks 打开 | 查看内容 |
| --- | --- |
| [四腿整机 MD_FourLeg.SLDASM](MD_FourLeg.SLDASM) | 四条腿分别装入相同足端、配套碳管、控制板和跨 Pitch 线束。使用 Neutral、Folded 配置。 |
| [对接副 MD_Docking_Pair.SLDASM](MD_Docking_Pair.SLDASM) | 主动侧驱动，被动侧保留同一套机构。按 Approach、PilotGuided、Inserted、Locked、LoadedLocked、Released、Ejected 和 Withdrawn 检查过程，Captured 显示两面贴合。 |
| [共用足端 MD_Common_Head.SLDASM](MD_Common_Head.SLDASM) | 检查收回和锁紧状态，双击零件编辑。凸轮环铆钉孔尺寸已在本机实改、重建、恢复并重开。[尺寸修改记录](native_feature_check.csv) |

![锁紧位置的锁钩、磁极和传动机构](Head_Locked_Internal.png)

机构以六极磁阵列捕获，两端的平面与导向销配准。主动侧凸轮先转 30°，抬升三只一体钛合金锁钩 0.70 mm，再转 26° 进入对端接收唇。受拉后，托环轴向浮动，三枚固定止退齿进入托盘方窝。释放时先支承并卸载悬空模块，反转退锁，再由背面凸轮和滚子顶开。保持推出并撤离可以避免重新吸合。[磁捕获和撤离试验](Capture/README.md) · [驱动件装配](Drive/ASSEMBLY.md)

## 包络和方案取舍

零位球心至对接面中心维持 99.91 mm，对接面外径维持 Ø13.70 mm。端面后方的电机夹座需要更宽的局部空间，距对接轴最远约 9.12 mm，比端面半径多 2.27 mm。把完整驱动藏在原足端圆柱内的早期布局与原 Pitch 舵机相交。改型把电机偏到侧后方，再沿足面方向前移 0.52 mm，为原厂软排线让出回折间隙。[逐件占用和包络](Verification/package_occupancy.csv)

以球心为中心，按实体表面计算，旧足端和新总装的中立外接球直径均约 **200.24 mm**。允许腿 Pitch 在 ±120° 内运动时，控制端面外缘的最大直径约 **200.61 mm**，发生在约 6.92° 附近。这里包含端面半径和边缘倒角，199.82 mm 是两倍的零位对接中心距离。表面离散弦差目标为 0.003 mm。[原件与替换件逐项对照](Verification/radial_envelope.csv)

单端锁止机构、驱动和末端电控的 CAD 实体占用合计 656.56 mm³。用 Ø13.70 mm 同轴圆柱与各零件做实体求交，570.65 mm³（86.9%）位于原端面直径以内，85.91 mm³ 外凸，其中 83.23 mm³ 来自驱动。再限定至旧端头 44.50–53.56 mm 的轴向范围，仍有 470.78 mm³ 落在这段圆柱内。跨 Pitch 的导轨、线束、固定件和中立柔缆另占 203.40 mm³，已装入对应关节。[各零件的体积交集](Verification/package_occupancy.csv)

| 迭代中改变的部位 | 选择依据 |
| --- | --- |
| 锁钩、接收盖与承力翼 | 22.5° 双肩锁头缩短了行程，但单边偏载会使内唇或塞焊边应力超过屈服限。26° 锁转扩大有效承长，改由靠近外周焊带的外唇受拉。主动端把承力翼移至钩根下方，缩短了外肩到壳体的力臂。[历版核心体积和质量](Verification/core_variants.csv) · [接收唇对照](Loads/WorstReceiver/receiver_lip_mesh.csv) |
| 托盘材料 | 在最薄尺寸、偏载和 0.055 mm 压带工况下，钩根四边收圆将 Ti-6Al-4V 托盘的局部峰值从 1,106 降至 903 MPa，仍高于所用 828 MPa 屈服值。现选 Ti-10V-2Fe-3Al 的 AMS 4984 状态，只替换 26.29 mm³ 的托盘，每端增加约 0.0058 g。原厂列出的最低 0.2% 屈服强度为 1,103 MPa，复算使用其 109.6 GPa 拉伸模量和 0.32 泊松比。[TIMET 材料表 2 和表 3](https://www.timet.com/documents/datasheets/metastable-beta-alloys/timetal-10-2-3.pdf) |
| 碳管连接 | 单内榫在管口发生剥离超限。保留 7.5 mm 外抱套和内榫，将下管设计指定为六层轴向 AS4/8552 方管。13 组有限元覆盖胶和管的刚度、偏心、网格及支承位置，碳管、胶层两侧的最大组合利用率分别为 0.627、0.398、0.493，限值为 1。首件须按实际铺层制成方管后验证。[铺层与材料](Loads/tube_material.json) · [组合应力](Loads/joint_interaction.csv) |
| 顶开驱动 | 远端止推将顶开扭矩放大到约 10.19 N·mm。滚子与局部止推靴让保守工况需求降至约 4.70 N·mm，估计可供 6.55 N·mm。推出后用约 3.2 N 的受控撤离力完成分离。[驱动和释放结果](Capture/README.md) |
| 电机出线 | 原厂 2.2 mm 宽软排线和控制板、接头及两端固定件均纳入实体模型。跨 Pitch 动态柔缆使用恒长滚动回弯。[电控与线束](Electronics/README.md) |

## 验证记录和复现

带 12 µm 承压面修形的接收盖已在本机 SolidWorks 2025 SP5 保存为独立评审件。零件树中的 `Lock_mouth_corner_reliefs` 控制 12 处锁口让位。把共用直径从 0.32 改为 0.30 mm 后，实体体积从 49.79476 增至 49.84469 mm³。恢复直径并重开后体积为 49.79477 mm³，材料为 Ti-10V-2Fe-3Al。三组装配偏差各取 11 个姿态，检查名义锁钩与两盖、对端托盘的实体交集，33 个姿态均低于 0.000001 mm³。外偏 0.064 mm 的 64 N 细网格接触计算中，接收盖峰值为 1,855 MPa，超过 1,103 MPa 材料下限。该件保留作机构与强度迭代对照。[原生评审件](Loads/Qualification/BroadFit/Mouth_R160_T160_Rib5875_Blend130_Land10_Clear_Sweep/Receiver12/MD_Receiver_Sweep_Study.SLDPRT) · [尺寸实改与重开记录](Loads/Qualification/BroadFit/Mouth_R160_T160_Rib5875_Blend130_Land10_Clear_Sweep/Receiver12/MD_Receiver_Sweep_Study.csv) · [细网格接触结果](Loads/Qualification/BroadFit/Mouth_R160_T160_Rib5875_Blend130_Land10_Clear_Sweep/Receiver12/Integrated_0.064/mating_contact.csv)

另试过保持凸轮行程 0.70 mm，将三只钩头局部加长 0.160 mm，名义托盘每端增加 0.00503 g。两端接收盖之间可以完成中立插入，但扩展到完整对端驱动后，钩头进入从动凸轮环和铆钉的空间。用带前后轴颈的驱动实体检查，名义同轴插入时额外前伸约 0.047 mm 即出现交集。后续候选计入两端驱动的实际占用。[三钩实体尺寸](Loads/Qualification/BroadFit/Mouth_R160_T160/ExtendedHeads/nominal.json) · [对端各件的可用深度](Loads/Qualification/BroadFit/peer_drive_depth.csv)

宽肩候选的双面接触计算把 64 N 分配到实际重合的承压区，覆盖盘和盖的弹性变形、单边止挡及端面形状误差。在径向偏置 −0.064 mm 的首组工况，原平面在 0.292 mm² 几何搭接中只有 0.077 mm² 的等效均压面积。将入口外角加工为 R0.16 mm 让位并对承压面作微米级形状修正后，理想端面的等效面积增至 0.268 mm²，接收盖峰值仍为 1,314 MPa，超过 828 MPa。该候选仍需改变接收盖的传力截面。[平面基准](Loads/Qualification/BroadFit/Mated_inner/mating_contact.csv) · [让位和面形修正](Loads/Qualification/BroadFit/Mouth_R160/Transfer/mating_contact.csv)

把三个外唇所在环带的最薄厚度从 0.334 mm 增至 0.494 mm，再求解同一偏位下的承压面修形，理想端面的盖峰值降至 917 MPa。组合 ±0.20° 倾斜和 0.009 mm 凹形误差时，盘与盖的峰值分别可达 1,878 和 1,382 MPa。这项厚度比较使用单个锁钩的轴向载荷，尚需匹配主动端插入深度和对端容腔。其几何保存在独立的分析目录。[加厚盖的实体](Loads/Qualification/BroadFit/Mouth_R160_T160/receiver_plate.step) · [逐工况应力及高度修形](Loads/Qualification/BroadFit/Mouth_R160_T160/Designed/mating_contact.csv)

- 查看原生装配中的 [四端安装与柔缆配置](robot_states.csv)、[重开及实体检查](robot_inspection.csv)、[实际干涉配对](robot_interferences.csv) 和 [双头状态](pair_states.csv)。零件和机器人子装配之间有相对引用，复制时保留本目录以及相邻的 FourLeg 和 R23 源零件目录。
- 本机 SolidWorks 可通过只读验证器逐配置重建并复查。它使用本机安装的互操作库，结束时关闭本次打开的文件。[原生复验入口](Native/README.md)
- 17 段检查使用原整机的实际 SolidWorks 中立位导出，394 个基线实体按体积与质心唯一匹配。辅助几何封装为 ZIP，内含该次导出的 STEP。[可复现的基线](Verification/FourLeg_baseline.zip) · [逐腿抽查](Geometry/robot_poses.csv) · [连续校核](Geometry/continuous_fold.json)
- 悬挂强度取更新质量和质心，检查同一工况的三向力和三向力矩，并对锁销、单边接收唇、止转销、背壳、胶层和碳管分别校核。四机链同时给出未支承工况和理想夹具支承反力。[结构模型、材料和边界条件](Loads/README.md) · [四机支承平衡](Loads/chain_supported_pairs.csv)
- 首件需测量磁极中心和吸力曲线，检查失电受载保持、释放扭矩、顶开后的牵引力，量测止推间隙并检查滚道寿命。实际钛合金、碳管铺层、胶接处理、焊缝和管口疲劳均需试件验证。几何和数值放行范围以对应版本的材料及载荷记录为准。

```powershell
$cadPy = (Resolve-Path .\swarm-bots\.venv\Scripts\python.exe).Path
$baselineDir = Join-Path $env:TEMP 'fourleg_native_work'
Expand-Archive -Force solidworks/MagneticDock/Verification/FourLeg_baseline.zip $baselineDir
$baseline = Join-Path $baselineDir 'fourleg_neutral_verified.step'
& $cadPy solidworks/MagneticDock/Geometry/check_robot.py --native $baseline
& $cadPy solidworks/MagneticDock/Geometry/check_continuous.py --native $baseline
& $cadPy solidworks/MagneticDock/Verification/fold_tolerances.py --native $baseline --enclosures
& $cadPy solidworks/MagneticDock/Electronics/check_bus.py --native $baseline
& $cadPy solidworks/MagneticDock/Verification/envelope.py --native $baseline
& $cadPy solidworks/MagneticDock/Verification/packing.py
```
