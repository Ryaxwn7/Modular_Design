# 同型磁捕获锁紧头的结构核算

本目录核算一个端面固定、其余模块由重力加载的刚性悬臂。全姿态指中立构型整机相对重力的连续空间转动。腿关节在运动中改变姿态、跌落冲击、步态惯性、寿命及胶层老化需另给载荷谱。锁住后，托盘整体 T 销、对端接收唇、托盘承压肩、两端盖、焊接背壳和碳管接头依次传力。抗扭由独立直剪销承担。取磁吸、电机保持和面摩擦对结构承载的贡献为零。

## 当前数字核算状态

采用 AS4/8552 碳管、圆角托盘的当前质量输入为 312.750190 g。中立质心在整机球心坐标为 (−0.020810, +0.568209, +0.009735) mm。单个完整新头质量 3.329184 g。几何修订生效后以 `mass_and_inputs.json` 内的版本与材料为准。原 R0.14 转角的屈服校核及原低刚度通用碳管的组合校核均检出了超限。当前样机放行仍需完成下列正在计算的改型，不能由旧部件表推定。

## 载荷、质量和工况

质量从 R21 铝方案和已修订机架的 303.155176 g 开始，在原坐标逐个扣掉四个旧足端，对碳管导入倒角取新旧 STEP 的体积及一阶矩之差，再装入四套新足端、驱动和电子件。四个端口分别按 R18 定位变换放回整机。电机和减速头合计 0.53 g，包含自带输出轴。外装齿轮和支承单独计入。绝缘线按包络的铜密度取上界，跨 Pitch 柔缆只计中立形态一次。六片磁体孔及电机夹套间隙按满胶上界逐处分配质量与一阶矩。材料、电子元件和质量假设可见 `assumptions.json` 和 `head_mass.csv`。裸电机和减速头质量来自制造商资料。[0308 电机](https://eshop.faulhaber.com/en/0308A003B/0308A003B) · [03B 减速头](https://faulhaber.com.cn/fileadmin/Import/Media/EN_03B_DFF.pdf)

在每个端面的坐标系中计算有符号的 F=Wĝ、M=r×F。r 为悬空各模块质心的平均位置，原点位于接合面中心。W 为悬空质量乘以 9.80665 m/s² 和 1.5，ĝ 为重力方向单位向量。四个入口和各自相向侧的 60°、180°、300° 钟位均计算，四机再遍历两次下游接合的九种相位。链路采用项目中立姿态的 1/2 号首尾串接，在第一个进入端为 2/3/4 号时从 1 号端出。任意另选腿的拓扑可从 `chain()` 加入。

`cut_frames.csv` 保存 16 个两机、144 个四机截面，`chain_middle_frames.csv` 补充四机链中段的 48 个截面。每个截面保留法向、横向及扭弯关联。表中六个分量来自同一姿态，各指标的极值可能来自不同姿态。`port_strength.csv` 与 `chain_middle_strength.csv` 给出逐端口的实际网格载荷及连续上界。扫描经纬各 1°，逐方向的指标是范数、绝对值及正部的次线性组合。最近采样方向的弦差不超过 π/180，因此连续上界取采样最大值除以 1−π/180。质量和装配偏心引起的附加力矩单独以 Wδr 计。上下游刚体变换采用相向法线和实际同型配准。旧接口 8 N、52 N·mm 的正反六个分量基准及其 1.5 倍另列 `coupon_strength.csv`。

### 四机所需的支承

按 1–2–3–4 串接时，单端固定在 1 号会使 1–2 根部承担三台、2–3 中段承担两台、3–4 承担一台。312.73 g 版本下根部的弯矩与扭矩上界分别约 3453 与 2356 N·mm，中段约 1532 与 885 N·mm。端部悬挂一台的相应值约 471 与 3.4 N·mm。不同指标的控制姿态各异。两端单纯压在地上，接触方向、摩擦、足位与刚度都影响反力，需以其实际边界重新计算。

另一种可构造的支承在 1 号、3 号机身分别设置可施加完整力和力偶的夹具。令 W 为单机带 1.5 系数的重力向量，d 为该夹持机质心指向其邻接悬空机质心的向量。每个夹具在本机质心提供 −2W、−d×W，同时将 2–3 的六轴实测残余调至零，可得到两段独立悬臂。1–2 与 3–4 各悬一台。每个夹具所需力为 9.20 N，所需力偶上界约 925 N·mm，包含两机质心位置偏差。表中列出全部 48 个端口与钟位组合，将三个独立方向代入力、矩平衡的残差均为零。真实夹具偏离该平衡时，应把测得的六分量残余带回每个截面。两段方案的可用载荷仍取决于一台悬空本身的锁止验证。见 `chain_supports.py` 和 `chain_supported_pairs.csv`。

## 三处锁销、接收槽、止挡和焊缝

最终主动托盘和三枚一体锁钩采用 Ti-10V-2Fe-3Al、AMS 4984 固溶时效状态。Ti-6Al-4V 托盘最薄全圆角版在单钩恶劣压条下计算为 903.4 MPa，高于 828 MPa。更换材料后单独按 E=109.6 GPa、ν=0.32、ρ=4.65 g/cm³ 重新求解和计入整机。1103 MPa 是 TIMET 表 3 对相应锻坯状态保证的最低 0.2% 屈服值，需要毛坯和热处理证书对应。接收盖、背体、止挡和焊体继续按 Ti-6Al-4V 核算。[TIMETAL 10-2-3 制造商资料，表 2、3](https://www.timet.com/documents/datasheets/metastable-beta-alloys/timetal-10-2-3.pdf)

三个等分轴向座按静力三点分担反算 Fz/3+2(Mx sinθ−My cosθ)/(3R)。一阶偏差筛查将所有正反力集中到一根先接触销，再全部压到单侧接收唇，由对置端面承担压缩反力。局部翘曲或装配强加预紧会改变这一分配，预紧量须实测或另给上界。终止平面坡度取 1°，主动托盘前托肩和后反鞋的单向反力均按实际端面和初始间隙求解。直剪销按单根承受同时出现的侧力、抗扭力与残余斜面回转力计算，未对三销作均分。

在 312.750190 g 版本，4 号端相向 180° 的单钩轴拉控制姿态给出力 (3.8088, 2.5691, 0.2408) N，力矩 (−257.923, 382.316, 0.762) N·mm。将该截面的法向与弯矩映射到三处承点并加入偏心、全姿态外包，单钩轴拉上界 63.3174 N。1 号端相向 60° 的横向控制姿态对应力 (2.4379, 3.9015, 0) N，力矩 (−389.759, 243.549, 2.616) N·mm。横向合力与扭矩按最小作用半径折算至单钩的上界 5.3626 N。二者分别向上取 64、5.37 N，同时施加于同一外肩。轴力和横力都含 1.5 倍系数。

主动端将横载施加于 1.760 × 0.055 mm 压条，托盘上下承压肩、三处止退齿的六个侧壁、内孔与固定毂均允许分离和接触。在有齿壁/毂模型里无需设置虚构的水平固定点。R3.752 毂配 R3.770 孔，直径间隙验收 0.026–0.045 mm，并计 0.005 mm 基准偏心，三处 J 槽中断的弧段不参与支承。三钩位置分别施加 64 N 及半径 5.81245 N 外接八边形的八个横载顶点。最薄椭圆根首轮 27 组计算最大 702.08 MPa，较 1103 MPa 筛查值低 400.92 MPa。与同网格纯拉解逐积分点对照，钩根偏应力增量的最大 von Mises 范数为 131.84 MPa，止退齿侧最大接触压力 161.84 MPa。八方向结果用于非线性接触筛查；跨越接触状态时，线性叠加不能证明八个方向之间的精确极值。接收盖和焊体的线性横载模型用两个单位解对整圆方向求上界。`rotor_combined.csv` 记录独立方向、反力平衡和相对固定盖的真实径移。

26° 锁止的解析条梁采用 1.760 mm 有效弧长、0.080 mm 压宽，独立三维单肩试验进一步收窄到 0.055 mm。去掉内侧法兰并扩大内侧槽口后，未加载时按真实外肩获得的最短弧长为 2.396 mm、最小径向搭接为 0.120 mm，开放内侧最小净空为 0.160 mm。验收还需从该搭接扣除活动销与接收盖的相对径向弹性位移。装偏验证以径向和切向分别 ≤0.020 mm、钟位误差 ≤0.16° 为前提。T 头和槽唇按薄悬臂条弯曲与横剪分别报告。固定盘和壳体以退火 Ti-6Al-4V 棒材 0.2% 屈服 **828 MPa** 筛查。毛坯状态、局部圆角应力、焊接热影响区及疲劳仍须按实际制件确认。整体端面工况将六分量全部施加到 R6.27–6.49 mm 的连续焊根，解析按最小作用半径 6.27 mm、有效喉深 0.20 mm。接收盖单钩校核直接导入真实近缘焊根、内毂分布弧焊与塞焊，贴面仅在有熔合实体的区域共节点。[Ti-6Al-4V 棒材数据](https://www.laube.com/titanium/grades/grade-5/)

## 背壳、碳管和胶层

`back_body_fem.py` 对真实背壳外缘施加六组静力等效载荷，固定内榫及外套的有效胶接侧壁，取三个二次四面体网格。主判据采用 `bonded_joint.py` 的钛、碳管、胶层全接头模型，主模型在接近真实管端的 Pitch z=36.10 mm 处夹持碳管，并以 z=40 mm 复算边界敏感性，使管口与肩部相隔 0.15 mm。0.10 mm 内、外胶层分别连接内榫、小腿管和锥形外套，外胶按外套实际避让窗切除。四种 x/y 各 ±0.025 mm 的安装偏心分别改变两侧胶厚。理想连续粘接模型逐个检查胶层与两基体共有的面积，逐组核对等效外沿载荷与支反力。纤维沿管轴，输出钛 von Mises、碳管轴向正应力与轴面剪应力模、胶层沿方形壁面的剥离及切应力。在线性模型中用六个单位解组合有符号载荷。各积分点对三维重力映射的最大奇异值给出任意重力方向的最大值，COM 偏差用纯力矩灵敏度范数再外包。P99.9 按材料体积加权。胶边的尖点会使局部峰值随网格改变，分位数可用于判读受影响的体积。

内外胶按全长满隙计入质量，密度采用 1.16 g/cm³。受力模型按实际端部与齿轮窗口产生胶膜。每个上界由同一高斯点的三维重力映射求得。胶的组合利用率为剥离正应力与两切应力分别除以 37、32、32 MPa 后的欧氏范数。管材的组合利用率按轴向应力、横向面内应力张量范数和含纵轴的两剪应力模，以 200、18、30 MPa 归一后取欧氏范数。两项的筛查上限均为 1。胶的两种壁面方向都在所有胶积分点审查，角部用较不利者。焊环载荷与接收盖集中焊点各有独立模型。[3M DP460 技术数据表](https://multimedia.3m.com/mws/media/2365880O/3m-scotch-weld-epoxy-adhesive-dp460-off-white.pdf)

既有 4 mm 通用拉挤管在其 15 GPa 轴向压缩模量敏感性下，管身组合利用率达到 1.655，峰位在 Pitch z=40.067 mm，距离旧夹持面 0.067 mm。外胶的两侧组合利用率达到 1.250、1.221，分别在 z=44.065、44.067 mm，贴近真实外胶自由端。分量单独筛查掩盖了该胶端的组合超限。原材料的三个指标和输入在 `PultrudedComparison/`。其公开的 4 mm 外方、2.50 mm 内方规格也有别于模型的 2.40 mm 内方。[拉挤材料数据表](https://media.easycomposites.co.uk/datasheets/EC-TDS-Carbon-Fibre-Pultrusions.pdf) · [商品外方和内方规格](https://www.easycomposites.us/carbon-fiber-box-section)

现选管材为按图定制的 Hexcel HexPly 8552/35%/134 AS4 单向碳纤维预浸料。六层沿管轴铺放，周向搭接位置错开。单层名义固化厚 0.130 mm，六层合计 0.780 mm，方模成形后必须实测达到 4.00 mm 外方、2.40 mm 内方和 0.80 mm 壁厚。制造商给出 25 °C 干态轴压、轴拉模量分别为 128、141 GPa，横向模量 10 GPa，密度 1.58 g/cm³。模型分别取轴向两端值。制造商典型轴压、横拉与面内剪强度分别为 1531、81、114 MPa。本报告保留原较低的 200、18、30 MPa 筛查值；材料表中的平板试验不能直接认证成形方角、接缝与胶接界面。纵横剪切模量 4.2 GPa、泊松比 0.27/0.30 属工程输入。材料档在 `tube_material.json`。[Hexcel HexPly 8552 数据表，第 2 页](https://www.hexcel.com/wp-content/uploads/2025/12/HexPly_8552_eu_DataSheet1.pdf)
胶层候选为 3M Scotch-Weld DP460，计算 E=2.7 GPa，并取 1.6 和 3.4 GPa 检查刚度影响，ν=0.35。公开实验采用的典型拉伸强度 37 MPa、剪切强度 32 MPa 只作模型筛查。钛和实际管材的表面处理、胶厚、固化制度、温湿环境和循环决定本接头的界面强度。[3M 产品资料](https://www.3m.com/3M/en_US/p/d/b40066439/) · [DP460 试验材料数据，表 3](https://www.mdpi.com/2073-4360/11/1/139)

### 已否决的单内榫

在单内榫已加 R0.35 过渡、碳管入口已倒角后，311.054 g 模块的两机 1.5 倍全姿态精细模型仍出现钛 1993 MPa、胶剪切 67.4 MPa、剥离 111 MPa。胶层剪切和剥离 P99.9 分别达到约 38.8 和 54.6 MPa。碳管轴向 90.5 MPa、轴面剪切 30.3 MPa。最不利钛点在 Pitch (−0.89, −2.14, 51.28) mm 的内榫根部。旧版精确实体、质量、载荷和计算结果保存在 `InnerKeyBaseline/`，可按 `bonded_inputs.json` 逐项核对。已据此转向内外双面套接。

### 制件验收时需要记录的数值

1. 称重四套完整头部和整机，测中立质心以及锁止、释放两端位的变化。实际重心、材料和黏合剂用量代入 `analyze.py` 更新各端口六分量。
2. 每对端头在三个许可钟位测相对平移、绕端面法线钟差、头部倾角和两承压唇高差。单边用压印或位移法获取受力长度和宽度，验证先接触单唇的载荷分配。止退狗齿的最小入窝深度、净径向宽分别为 0.080、0.540 mm。单剪销填入全径有效接收长度，当前最小 0.31 mm。
3. 在碳管样条和实际表面处理的钛件上按设计胶厚、实际固化和工作温湿条件测试剪切、剥离及弯曲，报告破坏部位、数值与离散性。焊接制件检查熔深、最窄焊带与未熔区，做不少于设计包络的弯、扭和一次加载后残余变形检查。需循环寿命结论时，另外记录目标循环次数、载荷谱、允许间隙增长、循环后保持力和解锁转矩。
4. 静态试验从 `coupon_strength.csv` 的六轴正反方向分量和 `port_strength.csv` 的同一行六分量加载。对每一端及最不利钟位记录六轴传感器读数、挠度、残余间隙和解锁结果。额定使用载荷和 1.5 倍设计工况分开记录。

## 复现

从项目根目录运行，解析部分用原项目带 NumPy、OCP 的 Python。有限元实测环境为 Windows x64、CPython 3.13.16、NumPy 2.5.5、SciPy 1.18.1、Gmsh 4.15.2、scikit-fem 12.0.2、CVXOPT 1.3.3。CVXOPT 的 CHOLMOD 只分解刚度矩阵的一侧，在本机可降低稀疏求解的提交内存。

```powershell
& .\swarm-bots\.venv\Scripts\python.exe -B solidworks/MagneticDock/Loads/analyze.py
& .\swarm-bots\.venv\Scripts\python.exe -B solidworks/MagneticDock/Loads/chain_supports.py
& .\swarm-bots\.venv\Scripts\python.exe -B solidworks/MagneticDock/Loads/test_strength.py -v
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
& "$env:TEMP\magdock-strength-fem\Scripts\python.exe" -B solidworks/MagneticDock/Loads/back_body_fem.py
& "$env:TEMP\magdock-strength-fem\Scripts\python.exe" -B solidworks/MagneticDock/Loads/bonded_joint.py
& "$env:TEMP\magdock-strength-fem\Scripts\python.exe" -B solidworks/MagneticDock/Loads/qualify_rotor.py
& "$env:TEMP\magdock-strength-fem\Scripts\python.exe" -B solidworks/MagneticDock/Loads/qualify_rotor.py --gap-corners
& "$env:TEMP\magdock-strength-fem\Scripts\python.exe" -B solidworks/MagneticDock/Loads/qualify_rotor.py --sensitivity
$dockLoadDir=Resolve-Path solidworks/MagneticDock/Loads
$dockReceiver=Join-Path $dockLoadDir "Qualification/Receiver"
& "$env:TEMP\magdock-strength-fem\Scripts\python.exe" -B "$dockLoadDir/receiver_lip_fem.py" --step "$dockReceiver/centerworst26_receiver_plate.step" --back "$dockReceiver/centerworst26_back_body.step" --weld-prefix centerworst26_ --lip-thickness .334 --near-rim-band --bearing-length 1.76 --bearing-width .055 --start-deg 21.5 --proof-load 64 --outer-only --output-dir "$dockReceiver"
& "$env:TEMP\magdock-strength-fem\Scripts\python.exe" -B "$dockLoadDir/qualification.py"
```

`mass_and_inputs.json`、`mesh_inputs.json` 和 `bonded_inputs.json` 记录结果对应的输入哈希。解析测试检查质量去重、接触几何公差、公称载荷分配以及 208 个截面各 900 个独立重力方向都在报告的连续包络内。

