# CF12-6 四面体机器人数字样机

**本目录保存 A、B 两种历史构型，B 案作为尺寸和干涉对照。** 当前设计从[原机碰撞包络和运动拓扑](../OriginalEnvelope/README.md)推进。B 案四只固定 Yaw、四只随动 Pitch 全部采用 CF12-6。Yaw 为单级 1∶1 同步带，Pitch 为同轴直驱，四足共用 RT28AU 磁吸与锁环机构。控制板参考 General Driver for Robots，2S 电池直供舵机，ESP32 独立稳压。模型用于数字评审和单腿台架准备，悬空承载与续航仍待验收。[四腿总装](CC_B_FourLeg.SLDASM) · [双机接近总装](CC_B_Pair.SLDASM) · [采购件和接口](BOM.md) · [供电图](Power.md)

在 SolidWorks 2025 中从总装打开。保留相邻的 MagneticDock 目录，以便解析足端引用。四腿总装含 Neutral、Step_01 至 Step_16、Folded 十八个配置。每个配置重开后逐项核对直接子件路径及变换。主体、叉架、支承件和适配器有原生零件；肩部斜撑由参数截面放样实体导入并保留两端或中间截面草图，舵机为 14 实体厂家几何。[原生配置验证](full_checks.csv) · [分阶段路径](B_fold17.csv)

要拖动关节，打开 [B 四腿运动配合总装](CC_B_FourLeg_Mated.SLDASM)。八个转动副共 16 个原生配合，保留一个零位配置供自由拖动。构建后逐腿驱动 Yaw +12°、Pitch −17°，恢复零位并重新打开核对位置。两种单腿的运动配合也单独保存。[A 单腿](CC_A_Articulated.SLDASM) · [B 单腿](CC_B_Articulated.SLDASM) · [复开记录](mated_checks.csv)

## 机械选择

| 数字样机指标 | A 同轴 | B 短同步带 |
|---|---:|---:|
| 中央结构和四个固定肩位 XYZ，mm | 138.9 × 144.1 × 146.1 | 161.0 × 138.5 × 165.0 |
| 中心到零位对接面，mm | 178.56 | 162.56 |
| 四腿零位 XYZ，mm | 218.7 × 217.0 × 217.0 | 200.2 × 198.5 × 198.5 |
| 收拢 XYZ，mm | 191.8 × 218.8 × 196.5 | 173.3 × 200.3 × 178.0 |
| 全行程居中球包络直径，mm | 357.91 | 325.91 |
| 整机质量预算，g | 590.8 | 520.9 |
| 零位质心 XYZ，mm | 0.31，0.08，0.26 | −2.42，−0.93，−1.23 |

B 用两个 20 齿轮和 104 mm 节线长的带，把滑环布置在空心主轴的内端。A 的同轴输出占用了胶囊滑环安装轴线，改用 Ø35 mm 穿孔滑环；B 的中央固定结构较宽，Pitch 轴向内移动了 16 mm，整机扫掠直径因此缩短约 32 mm。原版 199.82 mm 是零位对接面中心半径的两倍，B 案的 200.2 mm 是零位轴向包围盒的一边。质量预算含未称重滑环、接插件、控制板和线束估值。[A 布局](CC_A_Layout.SLDASM) · [B 布局](CC_B_Layout.SLDASM) · [肩部剖面](shoulder_sections.png) · [质量明细](mass_budget.csv)

## 运动、对接与换电

- 旧布局重算时，Yaw 步长 5°、Pitch 步长 2°。四腿在正负方向首次采到的腿管与固定舵机正体积干涉分别为 96°、92°、96°、90°。这是离散网格中首次采到接触的位置，已足以排除旧布局的 ±100° 工作要求。[实体碰撞记录](legacy_contacts.csv)
- 四条腿的软件工作限位均取 **−100°、+100°**。止挡名义首次接触为 ±109°。按每轴校准误差 ±0.5° 与齿隙上限 0.5° 最坏同向合并，另预留 2° 制动越程。圆周止挡的两件各外偏 0.10 mm，在 5.8 mm 作用半径约消耗 2° 角裕量。数字网格覆盖 ±104°；真实制动距离须实测。四肩位中，B 的运动下段对固定结构，扣除采样运动界限和两件外偏后，最低估值 8.78 mm。独立转动的相邻两腿包围球间距下界 70.08 mm。[四肩位扫掠](four_shoulder_sweep.csv) · [独立四腿与整机包络](B_fold_results.json)
- 对侧止挡与相邻结构是最紧位置。沿 Pitch 轴的间隔在旋转中保持不变，名义 0.25 mm，两件各外偏 0.10 mm 后余 0.05 mm。其余不可用轴向分离证明的部件按 0.25° Pitch 步长复核；Yaw 转架另按 1° 整圈复核。网格计算基于 SolidWorks 三角表面，面片近似、轴承实际游隙和弹性变形须在样件阶段另计。配合轴与孔、舵盘接触面单独按原生装配检查。[细化净空](working_clearance.csv) · [止挡首次接触](pitch_mesh.csv) · [单肩原生检查](native_motion.csv)
- 两案分别复开六个原生配置，最终实体干涉数均为零。B 四腿的零位、收拢、两个中间配置，以及双机 3 mm 接近、端面贴合、5 mm 退出，均已进行整装实体检查。两机同型足端以 60° 配准；头内捕获、螺旋锁紧、释放用保留的 RT28AU 对接副独立查看。B 零位对接时，非对接头部结构至少退在端面后 2.06 mm。[四腿与双机原生检查](full_motion.csv) · [锁紧机构总装](../MagneticDock/Iterations/RT28AU/RT28AU_Docking_Pair.SLDASM)
- 650 电池与主插头、均衡插头沿 +X 抽出 90 mm，主板和四个固定肩位保持就位。最小名义间隙 1.00 mm，扣除平移采样和两件外偏后余 0.55 mm。电池最大本体占抽屉内部矩形体积约 78.7%。CAD 抽出检查采用断开电源后的包和插头占位；舱盖锁扣、软线实际弯曲半径、舵机拆装工具路径仍需要细化。[换电计算](battery_pull.csv)
- B 案 Pitch 另有滚动柔性排线评审总装。中心线路径长 58.12 mm、宽 2.5 mm，反折半径 4.5 mm；由内外圆弧和半圆过渡在 ±109° 内保持理论长度。全扫掠占位对运动件的轴向净距 3.00 mm，整圈对固定结构的计算下界 16.31 mm。样件须核实端部夹持、铜厚、载流、弯折寿命和固定尾线走向。该件在独立评审总装中表示，避免主总装把中性线形当成全行程刚性实体。[排线评审总装](CC_B_Flex_review.SLDASM) · [路线参数](flex_geometry.json) · [四肩位检查](flex_clearance.csv)

## 承载边界

B 以 520.9 g 质量预算和 1.5 倍重力载荷计算。一台悬空时，接合面设计力 7.66 N，全姿态采样的最大弯矩约 1.27 N·m。被悬机器人的 Pitch 最坏约 0.86 N·m，固定主体一侧的 Pitch 最坏约 1.68 N·m，均超过 CF12-6 在 7.4 V 的 0.363 N·m 额定负载。所有端口组合中，重力接近对接轴正向或反向、半锥角 11.9° 以内满足本模型的关节静态扭矩筛选。**这仅限定关节扭矩；目前没有已认证的整机悬空姿态。** [四端口六分量载荷](port_loads.csv) · [关节力矩与姿态](joint_hold.csv)

| B 案载荷筛选 | 任意重力方向的采样峰值 | 距对接轴 5° 以内的采样峰值 |
|---|---:|---:|
| 锁钩颈部等效应力上界 | 480 MPa | 62 MPa |
| 接收槽唇条带根部弯曲 | 1,492 MPa | 196 MPa |
| 方榫等效应力上界 | 1,025 MPa | 110 MPa |
| 碳管轴向纤维应力 | 200 MPa | 22 MPa |
| 胶层名义组合剪应力 | 41.1 MPa | 4.5 MPa |

使用 RT28AU 的最坏截面参数，重新施加新版重力和力臂。上述为截面校核，槽唇条带模型对横向承载给出很高的需求。单叉片承担全部弯矩的弱轴估算最高约 210 MPa，Ø10/6 mm 主轴名义弯曲约 20 MPa。焊接、粘接、碳管层合、孔边应力、舵盘与带轮锁固、打印叉架刚度都需要材料及工艺数据再验算。优先台架工况是有支承的双机贴合和轴向轻载。[足端截面结果](foot_section_loads.csv) · [近轴向结果](near_axial_strength.csv) · [叉架和主轴](shaft_fork.csv)

四机链给出一种显式支承条件：在第 1、3 台主体分别设置能承受力和力矩的外部支承，各自承担两台的重量。B 的每处支承设计力约 15.32 N，所需力偶上界约 2.53 N·m，理想静力平衡下中间切口卸载。该方案对足端内部和首尾悬空关节仍保留上表约束。[48 种端口与时钟组合](chain_supports.csv)

## 台架与复算

下一步先测 B 单腿。记录跨环后的远端电压、电池端电流、角度回差、连续过零时的误码、停机越程和温升，再复测 0.25 mm 止挡侧隙。实物以同一低速轨迹运行 10 分钟，比较 650 / 850 mAh 的电量消耗。控制板现阶段为机内器件布置；线束仅建插接、固定和旋转端空间，完整柔性线束、定制 PCB 和样机测试尚未完成。[电气接口与台架边界](Power.md)

Windows 复算使用仓库的 Python 3.13、NumPy、OpenCascade，网格距离另需 python-fcl 0.7.0.11。先开 SolidWorks 2025，在本目录运行以下命令。已有原生文件会被复开校验；如修改了几何参数，先将受影响的自产零件、父装配移至备份目录，再生成新版本。原生足端引用保留原目录层级。

```powershell
$py = (Resolve-Path ../../swarm-bots/.venv/Scripts/python.exe).Path
$mesh = Join-Path $env:TEMP cf12_review_mesh
& $py legacy_sweep.py
& $py layout.py
./Build.ps1
./Build.ps1 -AuditOnly
./Build.ps1 -MeshDirectory $mesh
& $py native_study.py $mesh
& $py travel.py $mesh
& $py clearance.py $mesh
& $py fold.py $mesh --variant B --cad
./Build.ps1 -Layout (Resolve-Path full_layout.xml).Path
./Build.ps1 -FullAudit
./Build.ps1 -AddHinges
./Build.ps1 -FullHinges
& $py pitch_flex.py $mesh
./Build.ps1 -Layout (Resolve-Path flex_layout.xml).Path
& $py strength.py
& $py sections.py $mesh
```

厂家 CF12 STEP 的 SHA-256 为 D2487DAE72A9F8096B51E3755115A55569E57D467281BBDA5849AA0CA99D75AD。若需从干净检出重新生成供应商零件，将厂家文件解包至 swarm-bots/runs/mechanical_design_300g/vendor_inputs/cf12.step。普通打开现有原生文件不需要该 STEP。
