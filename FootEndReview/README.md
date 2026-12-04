# 单足台架与功能足端打样

做 Yaw 角度观测和 Pitch 控制，使用 **R29 单足台架**。先用校正后的基准足标定两根关节，测试磁吸、插锁和顶开时换上带专用叉的功能足。安装两种配置时，正侧原厂舵盘中心螺钉均须拆下，由一枚 M2.5×6 取代。初次通电由外部夹具承重，先确认计数方向、实际减速比、回差和停机行为。[整套打样包](../R29_功能足单足打样包.zip) · [单台 Excel BOM](r29_bom.xlsx) · [CSV](r29_bom.csv) · [现成驱动板与接线](bench_compatibility.md)

![带编码器 N20 的功能足试验台及转接叉](r29/bench.png)

## 按安装位置选模型

| 安装位置 | 模型及用途 | 决定装配的接口 |
|---|---|---|
| R29 单足控制台架 | [校正版基准足 STEP](r29/bench_datum_corrected.step)用于双轴标定；[功能足 STEP](r29/bench_oe_head.step)用于夹具卸载后的对接试装。[台架适配与分件](r29/README.md) | 保留 Waveshare 编码器 N20、原 Pitch 短轴与偏置齿轮。功能足须装 R29 专用叉。 |
| R29 放宽机架的四腿基准足 | [四腿校正版 STEP](chassis/four_leg_datum_corrected.step) · [四组实例及机架间隙](chassis/README.md) | 四个安装面的原零位与原机架尺寸保留，每腿主动侧仅装一枚中心螺钉。此构型用于基准足。 |
| 原机紧凑足端 OE | [带双销和卡簧的单足 STEP](original/oe_retained_foot.step) · [四足零位 STEP](original/oe_four_leg.step) · [SolidWorks 四足审查装配](original/SolidWorks/OEF_FourLeg.SLDASM) | 在原 Pitch 轴上装 4.02 mm 方孔拨叉，Ø2.69 mm 双销固定一体式足榫。开槽上腿提供运动空间。中央机身是参考球，方轴、压盖和紧凑驱动的完整安装另需设计。 |
| CF12Compact B 八舵机机体 | [单足 STEP](cad/distal.step) · [SolidWorks 四腿整机](cad/SolidWorks/FE_B_FourLeg.SLDASM) · [双机装配](cad/SolidWorks/FE_B_Pair.SLDASM) | Ø5 mm 轴、左右叉片、舵盘与四枚 M2×6 连接一体钛背座。零位端面距机心 162.56 mm。[制造规格、STL 与模型](cad/README.md) |

基准来自 [GOAL.md](../GOAL.md)、[CODEX_TASK.md](../CODEX_TASK.md)、[原机坐标及包络](../solidworks/OriginalEnvelope/README.md) 和 [B 型完整八舵机装配](../solidworks/CF12Compact/CC_B_FourLeg.SLDASM)。仓库的 SolidWorks 原生装配依赖相邻目录中的现有零件。用 Git LFS 拉取完整工作区并保留目录关系；跨 CAD 查看或交给加工方时用对应毫米制 STEP。

![原机紧凑足端与四足零位几何](original/assembly.png)

## 装配与运动验证

**R29 控制台架。** 校正版基准足读回 108 个实体，功能足读回 165 个实体；对应的全部实体配对分别是 5,778 和 13,530 对。原正侧中心螺钉已从两种装配移除。两版余下 9 对正交体均已单列，涉及厂内配合和舵盘安装界面，包括花键与中心螺纹；首件按实际舵盘、花键、螺纹深度及轴承配合量配。[整台装配的逐对复查](r29/assembly_contacts.csv) · [功能足安装、送销与卡圈空间](r29/README.md)

在收钩状态、无临时外接线的刚性模型中，首件建议 Pitch 软件限位 **±100°**，新增区域对其余台架刚性件的间隙估算下界为 **0.901 mm**；原台架未改动区域另见 R29 的 0.361 mm 运动筛查。Yaw 在模型中覆盖一整圈。Pitch 两端向 ±120° 延伸时，细分扫掠给出的最小剩余估计仅 **0.100 mm**，尚有实际制造、软线和弹性变形要量测。功能足端面距 Pitch 轴 83.21 mm，零位台架外廓 86 × 68 × 154.21 mm。[逐角度结果](r29/pitch_clearance.csv) · [端区运动余量](r29/endrange.json)

**原机 OE。** 每足的三片 Ø2.60 mm 固定足台围绕端面布置。它们在水平落足时先于收回的锁钩接地，名义高差 0.282 mm。0–3° 任意方位倾斜，扣除装配误差、磨耗及接地预算后剩余 0.034 mm。原机零位端面半径保持 99.91 mm，硬件足头扫掠直径约 202.414 mm。所需径向空间相对概念值 199.82 mm 增加约 1.30 mm/侧。[原机足台与支撑三角形](original/ground.json) · [硬件包络](original/port_envelope.csv)

带卡簧的实装组件相对开槽上腿连续扫过 Pitch ±120°，计入 ±0.5° 跟踪误差和 0.20 mm 制造装配预算，净距下界 0.100 mm。在原机 17 段规定折叠动作中，足与足、足与其他上腿、足与参考球的保守间隙下界分别为 9.264、14.298、5.514 mm。四足零位、独立足头九态和双头对接九态的 SolidWorks 复查均无实体干涉。双头副每态的 80 个零件另与基线逐一比对位置、转角和抑制状态。9 工位 × 3 钟位的交叉检查另覆盖变更材料与对侧机构。[安装路径与制造说明](original/README.md) · [连续行程](original/upper_installed_retained.json) · [四足折叠](original/fold_installed.json) · [原生干涉报告](original/SolidWorks/native_check.csv) · [九态姿态差](original/SolidWorks/nine_state_pose.csv) · [三钟位对接](original/new_material_pair_check.csv)

**CF12 B。** 方梁为推出凸轮增加 R1.42 mm 局部避让，405 个凸轮角度经采样与误差扣减，最小间隙下界 0.346 mm。九态对接、三个对接钟位以及四腿和双机姿态另有复开记录。整圈 Yaw、Pitch ±104° 运动检查覆盖 ±100° 软件范围，运动件与机身固定结构剩余至少 5.398 mm。最紧位置在支承叉片和固定止挡之间，名义 0.250 mm；扣除 0.200 mm 尺寸预算及 0.040 mm 网格余量，仅余 0.010 mm。这处需在首件实测间距、轴向窜动和垫片厚度。[凸轮](cad/ejector_clearance.json) · [四腿原生干涉](cad/SolidWorks/B_FourLeg_reopen.csv) · [双机姿态](cad/SolidWorks/robot_pose_check.csv) · [运动最小间隙](assembly/motion_clearance.csv) · [三钟位间隙](assembly/three_clock_fit.csv)

## 强度结果与首件加载

**R29 首件。** 实际转接叉按两档网格核对。PA12 打印叉在所建平面组合载荷下位移最高 2.41 mm，足以吃掉运动间隙。此件用于空载试装。需要施加端面力时，以外部夹具托住足头并平衡力矩；同形 7075-T6 叉的计算位移约 0.054 mm，金属首件仍须实测孔销和轴系的总变形。[R29 转接叉局部强度与试样条件](r29/fork_strength.md)

材料筛查取 Ti-6Al-4V 屈服 828 MPa、接收唇 Ti-10V-2Fe-3Al 屈服 1103 MPa。300 g、600 g 表示两种机器质量假设；横挂按 1.5 倍重力、机心至质心最大偏移 5 mm 计算。B 现版估算质量为 569.80 g。两版分别按各自的端面力臂施加六分量负载。[B 版质量、质心与载荷](loads/README.md) · [原机小腿有限元](original/strength/README.md) · [B 版有限元及锁唇接触](strength/README.md)

| 工况 | 原机 OE | CF12 B | 决定 |
|---|---:|---:|---|
| 600 g 全向悬挂，实际可同时出现的横向工况，壳体峰值 | 846 MPa | 1320 MPa | 两版均超过 828 MPa。 |
| 600 g 全向悬挂，单钩最先受力，接收唇名义应力上界 | 1285 MPa | 2015 MPa | 两版均超过 1103 MPa。300 g 整机悬挂仍需成品锁口接触试验。 |
| 夹具承担重量及悬臂力偶，按 8 N 轴力、2 N 剪力、20 N·mm 弯矩、10 N·mm 扭矩筛查 | 壳体约 50.0 MPa | 壳体约 49.6 MPa | 可按夹具低载试装流程进行；用六维传感器实测残余负载。 |

打印件用于量配、走线和动作试装。承载试件须采用分件说明中的金属材料、销、卡簧和轴承。对接实验先托住双方机体，消除自重和偏心力矩，依次验证接近、导向、插入、锁止、卸载、退锁、顶开和退出。测量钩口接触印迹、塑性变形、端面相对回陷及电机温升。实物载荷、寿命和动态落足仍待样机测试。[首件着地与循环试验条件](contact/README.md)
