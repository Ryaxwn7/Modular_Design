# CF12 B 足端结构

单足实物结构见 [distal.step](distal.step)，单位 mm。模型以当前 CF12 B 的 Pitch 轴心为原点。对接面中心沿局部 Z 位于 53.56 mm。B 整机和原包络 OE_Neutral 的 Pitch 轴长度基准不同；本足端适配 B 案已有的叉轴、舵盘与 RT28AU 头部，OE 参照装配仅用于原坐标和外凸核对。

| 制样件 | 每足数量 | 主要尺寸与加工要求 |
|---|---:|---|
| [一体背座、方梁和横桥](parts/spine.step) | 1 | Ti-6Al-4V。横桥 10 × 40 × 4，Z=29…33，方梁根部 R0.7。保留磁阵列、锁止行程与控制板胶接基准；轻加工孔口和钩口前后比较配合。 |
| [支承侧叉片](parts/cheek_left.step) / [驱动侧叉片](parts/cheek_right.step) | 各 1 | Ti-6Al-4V，板厚 2，Ø5 叉轴孔；驱动侧保留舵盘孔组。两片各用两枚沉头螺钉连接到横桥，中心距 6。 |
| [紧固件参考组](parts/fasteners.step) | 4 枚 | M2 × 6 沉头钢螺钉。模型以螺纹根径和简化头形检查占用，孔位 X=±3、Z=31。实物确认头型、底孔、攻牙有效深度和拧紧力矩。 |
| 固定着地台 | 与背座一体 | 三片 Ø2.60，中心分布圆半径 9，间隔 120°，顶面 Z=53.96；相对对接面高 0.40。着地姿态、磨损余量及载荷谱见[触地校核](../contact/README.md)。 |

每足用上述一体背座替换原背壳、碳方管、套座、延长段和横桥，沿用头部锁环、接收盘、驱动件和电子件。先在台架上装头并核对凸轮推出及回缩，再安装两片叉片、连接舵盘和叉轴。沉孔试片测量两侧齐平程度；装后测足台共面度及收钩量。随附 STL 可用于几何试配。承载件的屈服与寿命评估以指定金属材料和加工状态为前提。

参数化实体由 design.py 生成；manufactured.json 保存体积、质心及外廓。实验外圈和三条斜撑已撤回。复核撤回后的模型，在顶开工位定位到实心方梁一角与凸轮的 0.02276 mm³ 交叠。最终在梁上用 R1.42 球端局部避让，去除 1.78035 mm³。经过 −45° 至 +56° 的 405 个凸轮姿态，新增材料至凸轮的最小网格间隙为 0.3994 mm，扣除半步转动和 0.04 mm 网格估计余量后为 0.3457 mm。[凸轮扫掠数据](ejector_clearance.json)局部接触、背壳及锁唇的结构边界见[强度校核](../strength/README.md)。


## 打开与复算

- [B 四腿整机](SolidWorks/FE_B_FourLeg.SLDASM) 和 [双机接近、贴合及退出](SolidWorks/FE_B_Pair.SLDASM) 使用当前工作区的 CF12Compact 和 MagneticDock 部件，交接时保留相对目录。单足入件及配线检查可用 [FE_distal](SolidWorks/FE_distal.SLDASM)。跨软件查看使用包含全部64个实体的 [distal.step](distal.step)。
- [对接副](SolidWorks/FE_docking_pair.SLDASM) 保留 Approach、PilotGuided、Captured、Inserted、Locked、LoadedLocked、Released、Ejected、Withdrawn 九种工位；新头机构按原双头副实际零件姿态生成。九态各80个零件的冷开位置与姿态均逐件对照原生基线。[九态逐件变换](SolidWorks/pair_pose_check.csv) · [SolidWorks双头干涉结果](SolidWorks/docking_pair_reopen.csv)
- [OpenCascade 复核](fit.json) 记录单足新增/改动实体涉及的234对零件及各双头工位161对候选碰撞组合。中心补强件体积、孔位与轴向行程对应仓库内当前 STEP 散列。三种钟位的独立检查请参阅上级目录的 assembly 结果。
- 四腿整机的 18 个配置各核对 20 个直接子件，双机的 3 个配置各核对 2 台整机。与 CF12Compact 布局逐件比较，平移最大差 5.56 × 10⁻¹⁴ mm。复开检查了单机 Neutral、Step_04、Step_12、Folded 与双机 Approach、Face、Retreat，全部零件解析成功，干涉数均为 0。[全部配置的位置与方向](SolidWorks/robot_pose_check.csv) · [单机干涉](SolidWorks/B_FourLeg_reopen.csv) · [双机干涉](SolidWorks/B_Pair_reopen.csv)
- 原生背座、左叉片、右叉片各含 1 个实体，四枚螺钉共 4 个实体。背座 STEP 体积为 2123.889739 mm³，SolidWorks 独立读数为 2123.889593 mm³。各零件的跨内核体积差均小于 0.00015 mm³。[原生实体测量](SolidWorks/part_volumes.csv)

开发过程中，按文件替换引用的试装副把两头的钩组都保存在锁止姿态。九个工位均出现相同的三个干涉体，所属零件均为头 1 和头 2 的 RT28AS_Hook_Adjustable，三个区域的体积分别为 2.304592、2.304338、2.304274 mm³。这是试装副保存各工位时引入的姿态错误。交付副逐配置重建了原机构叶件位置，并复开核对各姿态；三处干涉均已消除。两钩组另按相同姿态用 OpenCascade 直接求交集和最短距离。[九态钩组间隙](opposing_hooks.json)

若要重新生成，在工作区内用 swarm-bots 的 Python 环境运行 design.py。SolidWorks 2025 实例启动后，运行 Build.ps1 并给出其进程ID。Snapshot 阶段从原生 CC_Distal 和 RT28AU_Docking_Pair 导出实际叶件及位姿；Build 阶段在指定输出目录中生成并复开装配；VerifyPair 和 VerifyRobot 阶段分别比较九态头部零件与整机每一配置的直接子件。Measure 阶段测量四类制样件的实体数与体积。修改参数后应使用新的空原生输出目录生成版本。进行离线几何复核时运行 check_fit.py 和 check_opposing_hooks.py；有 python-fcl 的环境另可用 check_ejector.py 加快照路径验证凸轮行程。
