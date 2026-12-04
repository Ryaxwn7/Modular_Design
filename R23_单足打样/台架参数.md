# R14 单腿双轴台架及首件清单

R14 将 Pololu #4796、CF12-6、R12 Yaw 轴向定位组件和 R13 滑环走线装到同一份单腿 CAD。首件以外接可限流电源运行。装配沿用四面体设计的关节中心及足端基准，Yaw 连续，Pitch ±120°。报告保留足端对接占位和 CF12-6 端接接口，力臂与底座是台架零件。 [R5 选型](yaw_bench_r5.md) · [R12 Yaw 轴端接口](yaw_retention_r12.md) · [R13 滑环和走线](slip_ring_mount_r13.md)

接线前按 R15 确认插头空间、滑环通道和分流，随后执行本页的双轴验收。 [R15 端接和供电](pitch_harness_r15.md)

装上最终足端、主控及机载电源后实测总质量与质心。从 300 g 基线允许浮动，复核实物的运动包络和带载间隙。在原单足全重、53.56 mm 力臂的近似下，质量为 300、330、350 g 时，1.5 倍载荷的关节扭矩分别约为 0.236、0.260、0.276 N·m，2 倍载荷分别约为 0.315、0.347、0.368 N·m。用实际质量、落脚点和动作持续时间调整原 0.26/0.35 N·m 台架筛选点。 [原单足载荷模型](cf12_6_mechanical_design.md#舵机能力与载荷)

## 分件质量与负载筛选

R22 使用 R21 四腿分件质量和质心，其中铝架方案为 303.18 g、尼龙架方案为 294.11 g。通过足端 Jacobian 和随动件重力矩计算输出轴负载。零位三足支撑采用各足端中心作为水平面点接触，求解反力平衡。其余工况以单足外力和重力方向可独立取极值为条件，在全 Pitch 行程中取保守上界。Yaw 相位绕轴改变时保留力臂范数。该模型覆盖准静态点载荷，冲击、滑环和轴承摩擦、加速惯量、对接传递力偶和多机外载各需独立输入。

| 铝架首件工况 | 单足点载荷 | Yaw 输出扭矩 | Pitch 输出扭矩 |
| --- | ---: | ---: | ---: |
| 四种零位三足支撑中的峰值 | 0.980–1.003 N／支撑足 | 0.0015 N·m | 0.0496 N·m |
| 单足一倍机重上界 | 2.973 N | 0.163 N·m | 0.161 N·m |
| 单足 1.5 倍机重上界 | 4.460 N | 0.243 N·m | 0.240 N·m |
| 单足两倍机重上界 | 5.946 N | 0.324 N·m | 0.320 N·m |
| 足端试件横向载荷上界 | 8.000 N | 0.435 N·m | 0.430 N·m |

现在的 **0.26 N·m 持续筛选点**覆盖铝架预算下的 1.5 倍机重准静态算例，Yaw 和 Pitch 分别约余 0.017 和 0.020 N·m。**0.35 N·m 短时筛选点**覆盖两倍机重算例，允许时长仍须通过输出转速和温升实测确定。8 N 是足端试件结构工况，按独立夹具承受反扭矩开展测试。若后续任务要求机器人主动维持对应横载，再按 0.43 N·m 量级单独复核两轴持续能力与传动。 [质量与质心](foot_datum_r18.md#质量与试件验证)

从 `swarm-bots` 复现 R22。

```bash
PYTHONPATH=. .venv/bin/python examples/mechanical_joint_loads.py \
  --urdf runs/mechanical_design_300g/generate/robot.urdf \
  --mass-budget runs/mechanical_design_300g/r21_mass_budget/r21_mass_budget.json \
  --foot-datum-report runs/mechanical_design_300g/r18_foot_datum/r18_foot_datum.json \
  --output runs/mechanical_design_300g/r22_joint_loads/r22_joint_loads.json
```

## 与台架相接

- 底板和四个立柱沿用 R5。新增定子线夹支柱坐标为 Yaw 局部 `X = −14.0, Y = +5.0` mm，底板补 Ø3.30 mm 通孔，柱底留 M3 攻牙底孔。独立支柱接到定子应力释放夹，便于拔下整条腿后检修。R13 滑环支架补 Ø3.24 mm 的螺钉头和工具避让，沿用 R12 轴承压盖和原螺钉有效旋入长度。
- 旧 R5 力臂在装好 Pitch 后会碰到上段支架、转子线束和线夹。新 Yaw 力臂从侧面夹住主轴裸露段，臂板位于 Yaw 局部 Z = 8.50–10.00 mm，两枚 M1.6 × 6 螺钉固定夹爪。孔中心距 Yaw 轴 50.00 mm。夹紧前量 7075 轴实物直径及夹爪闭合量，加载时用记号检查夹爪滑移。满圈运行前拆下静载力臂。
- Pitch 静载用分体夹座夹住原 4 × 4 mm 碳管，夹面覆盖局部 Z = 44.8–50.8 mm，配两个 M2 × 8 螺钉。拉力孔中心取 Pitch 局部 `X = −9.00, Z = +49.18` mm，至 Pitch 轴的垂直距离为 50.00 mm。接触面可加软衬，拧紧程度由实物夹持稳定与碳管表面状态确定。沿 XZ 面内切向加载，不用舵机堵转反力承受静载夹具。

零位单腿与工装做了 250 项候选实体求交，未发现非预期交叠。Pitch 零位下，Yaw 静载夹具按 10° 步长以 36 个相对安装角检查。Pitch 夹具沿 −120° 至 +120° 检查 97 个采样点。两套夹具各有两条未紧固夹爪进件路径，从 12 mm 外至安装位置各查 25 点。以上夹具检查均无实体交叠，实际夹紧刚度和载荷下变形仍需测量。

导出的 STEP 已重新导入并核对实体数。零位单腿含 90 个实体，带底板和支柱的台架总装含 96 个实体。

## 单腿首件备料

| 部位 | 单腿数量与规格 | 制样确认 |
| --- | --- | --- |
| 驱动 | Pololu #4796 1，Waveshare CF12-6 1。Yaw 14/70 齿，模数 0.4。Pitch 18/18 齿，模数 0.5 | 实测 Pololu D 轴和机长，实测 CF12-6 25T 舵盘与中心螺纹。 [Pololu](https://www.pololu.com/product/4796/specs) · [Waveshare](https://docs.waveshare.com/CF12-6_Servo) |
| Yaw 轴承 | DDLF-1280ZZ 2，MR63ZZ 1，DSH-8 轴用挡圈 1，钢隔圈 1 | 量法兰面及隔圈，调整上端游隙并确保下端仍可浮动。 [R12 轴向定位](yaw_retention_r12.md#上轴承定位与下轴承浮动) |
| Yaw 主轴和齿圈 | R13 空心轴 1，轮芯 1，齿圈 1，上下限位环各 1。法兰钢销 Ø1.20 × 3 mm 两枚，M1.6 × 4 沉头四枚，限位环 M1.6 × 6 螺钉、薄螺母和 0.15 mm 垫片各四件 | 量配钻销孔、螺纹有效长度和齿圈跳动。 [R12 齿圈紧固件](yaw_retention_r12.md#齿圈轮芯和法兰装配) |
| Pitch 轴承和传扭 | DDLF-1050 1，DDLF-850 1，两片压盖。两根短轴、驱动套、两侧横销、DIN 6799 3.2 挡圈各一套 | 配钻舵盘时用 Ø1.50 × 3 mm 双销，中心螺钉 M2.5 × 6 以实测确认。 [Pitch 主动轮](pitch_interfaces_r10.md#舵盘与主动轮) · [Pitch 短轴](pitch_retention_r9.md) |
| 旋转供电 | MMC118-S06 1，修订定子支架 1，顺应套 1，定/转子夹座各 1，定子支架用 M1.6 × 4 两枚 | 称量实物，量出线直段、壳体和转子鼻端，再确认实际固定方法。 [R13 滑环固定](slip_ring_mount_r13.md#机械接口) |
| 台架 | R5 底板一件、主轴架与电机安装立柱各两件，独立线夹支柱一件，Yaw 与 Pitch 夹具各一套 | 准备可限流 6 V 和 7.4 V 电源、力计、角度基准和可控制动器或旋转扭矩计。动态加载附件尺寸依实物仪器定。 |

## 首件分件 CAD

R23 从当前 R18 总装提取 1 号腿的分件。33 个腿部和 10 个静载工装分件的 STEP 均已回读，并核对实体有效性、体积及质心。`first_article_parts.csv` 记录各 STEP 的局部坐标、外廓、加工类别和文件摘要。`leg_1_neutral_on_bench.step` 给出最新零位装配关系。电机、轴承、滑环及标准紧固件沿用本页备料清单，编码器及磁环见 R17。 [Yaw 输出编码器](yaw_encoder_r17.md)

Yaw 力臂和磁环共用主轴裸露段。保留固定读头、移除磁环时，筛查了 36 个力臂朝向，所有能就位的朝向都存在侧向进件干涉。首件先使用原轴承盖螺钉进行 Yaw 静载，保留外部量角基准。在此状态，0° 朝向的两侧夹爪分别从 12 mm 外进件，各查 25 点均通过。静载结束后卸下力臂，再装磁环和固定读头，完成角度校准及动态带载。已装编码器的首件若需重做静载，应恢复原螺钉后再夹装。Pitch 夹具的两条进件路径各查 25 点，并与新增编码器、线束和足端复核，覆盖 97 个名义 Pitch 扫掠角。

零位装配前先量实际轴承内外圈、法兰、挡圈及舵盘，以此定轴承配合、螺纹有效长度、沉头深度和配钻尺寸。首件主轴采用 7075，两个 Yaw 轴承架用铝件验证刚度。齿轮加工以给定模数、齿数和中心距为输入，出件后复核齿根、齿宽、跳动及正反向回差。足端键榫和偏置按碳管实测内孔定装。分件 STEP 给出名义几何，加工图应补充这些量配及验收数据。 [轴承与主轴](yaw_retention_r12.md) · [舵盘与主动轮](pitch_interfaces_r10.md) · [碳管与足端](foot_datum_r18.md)

生成分件时，把下方复现命令中的脚本换成 `examples/mechanical_first_article.py`。保留其他输入，另传 `--r14-dir runs/mechanical_design_300g/r14_dual_axis_bench_verified`、`--r15-dir runs/mechanical_design_300g/r15_pitch_harness` 和 `--r17-dir runs/mechanical_design_300g/r17_yaw_encoder_verified`，输出目录取 `runs/mechanical_design_300g/r23_first_article`。

## Yaw 动态加载接口

R24 为 1 号腿增加一套可拆工装，保留输出磁环和读头。Pitch 保持零位，两片夹爪从侧面夹住下段方碳管，足端试件位于中间的空腔。法兰接到两片夹爪，提供一段与 Yaw 同轴的 **Ø6 × 14 mm** 外接轴。制动器扭矩从轴端经夹爪、碳管、叉架和主轴传递。固定制动器及反力座由台架独立支撑，通过量过偏心和补偿能力的联轴器接入，出件前确认联轴器实际夹持长度、轴径和允许偏摆。

| 特征 | Pitch 下段局部尺寸 |
| --- | --- |
| 夹爪 | Ø24 mm 外廓，Z = 44.80–55.50 mm。管夹截面 4.10 × 4.10 mm，轴向夹持长 6.30 mm。两侧用 M2.5 通栓和垫片，螺钉不触及碳管。 |
| 足端空腔 | Ø14.40 mm，Z = 51.10–55.50 mm。对 Ø13.70 mm 足端试件名义径向余量 0.35 mm。 |
| 法兰与外接轴 | 法兰 Z = 55.50–59.50 mm，四孔位于 X = ±8.90 mm、Y = ±2.20 mm，夹爪的 M2.5 攻牙深度按实物确认。轴颈 Z = 59.50–73.50 mm，按联轴器确定配合和根部倒角。 |

已在 105 个实体的 R23 台架上校核。三件工装和碳管、足端在名义安装状态无正体积交叠，夹爪和法兰的三条进件路径共通过 91 个采样点。在 Pitch 零位，装好的三件工装距其余台架和腿部零件的轴向分离量为 **7.55 mm**，Yaw 转动不改变该轴向距离。三件分件及含碳管和足端的五实体装配均已回读。外部联轴器、制动器及其支座按实测尺寸另查装配净空。

先合拢夹爪并量夹持间隙，再固定法兰。通过实测碳管截面选薄衬和夹紧量，在管面和夹爪作见证线，观察试载时的滑移和压痕。用百分表测轴端整周跳动和轴向窜动，在实际制动器支承上核对允许值。从空载及 0.05 N·m 起逐级加载，分别记录马达端电压、电流、制动器扭矩、Yaw 输出转速和温升，并在卸载后查碳管、叉架胶接、夹头紧固和零位。装着同轴工装时保持 Pitch 零位，拆除工装及制动器连接后再做 Pitch 行程和双轴联动。

模型按均匀薄壁闭口截面估算，在 0.35 N·m 时 Ø6 轴的名义扭转剪应力约 8.25 MPa，碳管平均壁剪应力约 21.4 MPa。假设碳管等效剪切模量为 3–10 GPa，自由段扭转约 0.67–2.23°。因此带载转角用主轴编码器和外部基准分别记录。碳管壁厚、铺层、夹持处压溃和叉架胶接均需实物验证。Pitch 零位偏差 0.05° 会使外接轴端偏移约 0.064 mm，对中验收以整圈实测和联轴器允许力为准。

```bash
PYTHONPATH=.:/path/to/cad/site-packages .venv/bin/python examples/mechanical_yaw_dynamic_adapter.py \
  --first-article-dir runs/mechanical_design_300g/r23_first_article \
  --output runs/mechanical_design_300g/r24_yaw_dynamic_adapter
```

## Pitch 动态加载接口

R25 将驱动侧短轴替换为一件式加长试验轴。原 D 形传扭面、Ø4.98 mm 轴承位、挡圈槽和横销位置沿用 R23。轴在叉耳外的 `Y = 24.65–28.00 mm` 延续 Ø4.98 mm，再增至 **Ø6 × 14 mm** 作为台架联轴器轴颈。扭矩从从动齿轮的 D 面传入加长轴，制动器在输出侧施加载荷。叉架、碳管及足端的受力继续由单独的足端加载用例覆盖。加长轴用于单腿台架，整机装配前换回原短轴。

基于 105 个实体的 R23 台架校核，在拆除横销和挡圈后，试验轴沿 12 mm 进件路径的 49 个采样点均无实体交叠。加长段绕 Pitch 轴旋转包络不变，在 Yaw 零位时覆盖完整 ±120°。加长轴 STEP 已回读验证。外部联轴器、制动器及支座按实物复核净空。

断电后取下驱动侧横销和齿轮 E 形挡圈。新轴从 `+Y` 外侧插入，按原相位复装横销和挡圈，再核对轴向游隙。台架将 Yaw 保持在零位，制动器与扭矩计由独立座支承。联轴器对中后，分段低速从 −120° 到 +120°，先在两方向验证空载行程，再按 0.05 至 0.26 N·m 逐级测试。0.35 N·m 只用于规定时长的短时筛选。记录联轴器跳动、实际 Pitch 输出角、CF12-6 位置回读、带载电流、插头电压、温升和负载下的轴向游隙。拆下联轴器并换回原轴后，再执行连续 Yaw 和 Pitch 联动测试。

0.35 N·m 下，Ø4.98 mm 光轴段的名义扭转剪应力约 **14.4 MPa**，Ø6 mm 轴颈约 **8.25 MPa**。横销孔和变径处的局部应力、材料疲劳及配合以样件为准。轴端距 Yaw 轴 42 mm，Yaw 偏离 0.05° 时轴端横移约 0.037 mm，并产生同量级角度偏差。外部制动器的安装和联轴器的补偿量按实物尺寸确认，保持原轴向游隙并避免额外径向载荷。 [Pitch 驱动与保持](pitch_retention_r9.md)

```bash
PYTHONPATH=.:/path/to/cad/site-packages .venv/bin/python examples/mechanical_pitch_dynamic_adapter.py \
  --first-article-dir runs/mechanical_design_300g/r23_first_article \
  --output runs/mechanical_design_300g/r25_pitch_dynamic_adapter
```

## 对中、轴向游隙与齿轮中心距

R26 的录入表用三组数据筛选台架。联轴器填写有来源的同时偏移限值，并记下型号、负载条件和依据。对中测量包括联轴器近端的中心偏心、轴线夹角、轴颈中心整圈轨迹半径、从轴保持零位时的最大输出侧角误差和有符号轴向偏移。用两个正交方向的数据求轨迹半径。输入偏心和角度的上界需包含测量不确定度。旋转式动态加载或往复带载时，按对应方向和全过程的最大值录入。R26 结合两套 CAD 轴颈的长度，逐项核对径向、角向与轴向的剩余量。

轴向游隙在接联轴器前后分别量两端止点和无外力时的中位。两轮使用相同表座基准和轻探测力。只看总行程会漏掉两端止点一起偏移的情况，R26 同时核对三个位置的变化是否超过差值测量不确定度。若发现中位偏移、行程缩短或轴向预紧，先调整外侧支座，再重测空载阻力和游隙。此筛选核对几何及测到的窜动，联轴器传入的力仍需结合实物刚度、调心和制动负载验证。

齿轮中心距按两轴线连线方向量测，记录空载、+0.26、−0.26、+0.35 和 −0.35 N·m。每次将绝对误差和量测不确定度一起计入 **±0.03 mm** 的既有齿形筛选区间，Yaw 名义中心距 **16.80 mm**，Pitch 为 **9.00 mm**。以 0.35 N·m、空载偏差 0.010 mm、量测不确定度 0.005 mm 为例，加载位移仅余 **0.015 mm**。只计 20° 齿轮径向分离力时，Yaw 与 Pitch 的支承等效径向刚度分别需约 **607 N/mm** 和 **1,887 N/mm** 才能落在该预算内。制样后以带载量测复核，支架选材、齿轮啮合与制动器对中共同影响结果。 [Yaw 中心距基线](chassis_power_r7.md) · [Pitch 齿形基线](pitch_retention_r9.md#cad-复核和质量)

以下命令生成空白 JSON 测量表、刚度敏感性和待测状态。录完实物数据后用 `--measurements` 指向该表并指定新的输出目录，可复算各项余量。

```bash
.venv/bin/python examples/mechanical_bench_alignment.py \
  --yaw-adapter-report runs/mechanical_design_300g/r24_yaw_dynamic_adapter/r24_yaw_dynamic_adapter.json \
  --pitch-adapter-report runs/mechanical_design_300g/r25_pitch_dynamic_adapter/r25_pitch_dynamic_adapter.json \
  --output runs/mechanical_design_300g/r26_bench_alignment
```

## 验收顺序

1. 断电装配。测空心轴径向跳动、轴向游隙、齿轮中心距、全行程手转阻力及滑环拖曳。用直接连接给 CF12-6 读回一次，再通过滑环在 Yaw 静止时对照。固定侧与转动侧按 R13 各自应力释放。滑环通道先测均流，再确定工作限流。
2. 静载以各轴校准后的实际垂直力臂折算。名义 50 mm 时按 1.0、2.0、3.6、5.2、7.0 N 对应 0.05、0.10、0.18、0.26、0.35 N·m，正反向各测。轴向保持另做双向 20 N 筛选。记录夹具滑移、中心距和卸载后的永久变形。
3. 动态加载时移除静载力臂，使用可控制动器或扭矩计。两方向逐级加载到 0.26 N·m，记录稳定电流、速度及热趋势。Yaw 以 R5 的 0.375 A 初始持续筛选线判读，Pitch 记录 7.4 V 端和插头端电压。0.35 N·m 按短时工况单独记录持续时长。先满足低负载运行，再在两方向测试 Yaw 多圈与 Pitch 全行程联动，记录 1 Mbps 通信回包、错误、线束位移和滑环压降。 [Pololu 连续工况建议](https://www.pololu.com/product/3068/faqs) · [CF12-6 官方规格](https://docs.waveshare.com/CF12-6_Servo)

CSV 模板预置 40 个双向静载和动态加载记录及 4 个通信用例，实测字段留空。当前阶段已验证 CAD，首件未接入本机台架。双轴工装准备就绪后仍需获得实物载荷、编码后的带载速度与温升，届时再确认四腿选型和生产材料。

## 复现

从仓库根目录执行。环境需可导入 OCP 和 Shapely。输出单腿 STEP、带工装的零位 STEP、工具坐标及分件 STEP、CAD 检查 JSON 和测量模板 CSV。

```bash
PYTHONPATH=.:/path/to/cad/site-packages .venv/bin/python examples/mechanical_dual_axis_bench.py \
  --urdf runs/mechanical_design_300g/generate/robot.urdf \
  --r3-report runs/mechanical_design_300g/pololu_r3_checked/r3_yaw_study.json \
  --r7-report runs/mechanical_design_300g/r7_chassis_verified/r7_chassis.json \
  --r10-dir runs/mechanical_design_300g/r10_pitch_interfaces_verified \
  --r11-dir runs/mechanical_design_300g/r11_drive_lightening_final \
  --r12-dir runs/mechanical_design_300g/r12_yaw_retention_final \
  --r13-dir runs/mechanical_design_300g/r13_slip_ring_mount_revised \
  --motor-step /path/to/mmgm-cb.step --pitch-step /path/to/cf12.step \
  --output runs/mechanical_design_300g/r14_dual_axis_bench_verified
```
