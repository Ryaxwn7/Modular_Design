# 单足台架打样入口：R29 控制、打印与足端接口

组装带编码器的 R29 单足台架时，可先用基准足调试 Yaw 和 Pitch，再换入专用转接叉和 OE 双销榫功能足头。下单按一台功能足头台架的总表，Yaw 只选“点动观测”或“位置闭环”一列。原 R29 压缩包覆盖基准足，功能足头的制造文件与总表随本目录交付。[一台功能足头台架备料表（Excel）](r29_bom.xlsx) · [相同清单（CSV）](r29_bom.csv) · [改装单足总装 STEP](r29/bench_oe_head.step)

## 一台 R29 的机械件

| 用途 | 数量及制作要求 | 仓库入口 |
|---|---|---|
| 总装、尺寸与装配顺序 | 单足零位台架 86 × 68 × 124.16 mm，单位 mm。图中含用于角度对照的选配磁环和读头 | [修订基准足单足总装 STEP](r29/bench_datum_corrected.step) · [打样说明](../R29_N20/打样说明.md) |
| 自制件、料件改制与工装 | 分件 BOM 共 44 行，每行 1 件。43 个通用件包括 31 个自制件、1 个舵盘改制件、1 个下方管截料和 10 个工装件。44 个 STEP 与 44 个同名 STL 均已逐件核对 | [分件 BOM、XYZ 外廓与 STEP 路径](../R29_N20/分件BOM.csv) · [43 个通用试装 STL](../R29_N20/通用试装STL/) |
| N20 专用面垫片 | 上述第 44 件。12 × 10 × 1.40 mm，中心通孔 Ø5，两孔 Ø1.8、中心距 9 mm。原装金属面板厚 2 mm，垫片可先打印量配，实测厚度、孔深及轴端余量后加工铝件 | [垫片 STL](../R29_N20/face_spacer.stl) · [垫片 STEP](../R29_N20/face_spacer.step) |
| 轴承、滑环、紧固件、控制器和仪器 | 24 项采购清单按单足计，含可选读头及磁环。Yaw 用两只 DDLF-1280ZZ、一只 MR63ZZ。Pitch 用 DDLF-1050 和 DDLF-850 各一只。滑环为 MMC118-S06。N20 的两枚固定螺钉须按实测齿箱牙深确定 | [外购件 BOM、规格与数量](../R29_N20/外购件BOM.csv) |
| 齿轮与承载件 | Yaw 模数 0.4、14/70 齿，Pitch 模数 0.5、18/18 齿。静载首件主轴用 7075，Yaw 轴承架用铝件。舵盘按原件配钻，方管按来料截取。塑料试配件用于核对尺寸、走线与操作空间。承载试验按原设计材料、轴承配合、齿根和扭矩分级记录加工与检验 | [继承的首件材料、机械接口和量配说明](../R23_单足打样/台架参数.md) |

原 R29 压缩包保留初版 117 个文件，内含历史装配。请从新版打样包打开修订的基准足或功能足 STEP。原基准足总装同时建入了主动侧舵盘的原厂中心螺钉和台架加长螺钉，修订版已移出原厂正侧旧件，反侧原厂中心件保留。四腿机架 `chassis_N20.stl` 用于四腿版本，单足使用通用 STL 中的 `base.stl`。R29 零位进行实体交叠检查，电机最后 14 mm 插入行程通过；Yaw 一整圈、Pitch ±120° 的现有几何检查给出最小间隙估计下界 0.361 mm。该数值覆盖 R29 随包基准足，尚需用打印件、实际插头及加工公差实测。[新版功能足单足打样包](../R29_功能足单足打样包.zip) · [原 R29 历史归档](../R29_N20_打样包.zip) · [插装行程](../R29_N20/assembly_path.json) · [运动间隙](../R29_N20/motion_bounds.json)

## 改装一只功能足头

R29 原叉、下方管和基准足三个结构件换为一件专用转接叉与 OE 足头。依靠原方管夹持的 Pitch 静载吊耳和后夹爪一并退出备料，其余 39 个 R29 分件按表上的必备、夹具或选配条件取用。新叉保留原精密轴耳、传扭套、两端短轴、齿轮、轴承和已配钻的主动舵盘。取下舵机主动侧出厂 2-5_4 中心螺钉，配钻舵盘和钢主动轮用一枚 M2.5 × 6 中心螺钉共同夹紧，保持反侧原装件。量螺纹、到底余量和拧紧后的转阻。[全总装正体积清单与配合判读](r29/assembly_contacts.md)先用 PA12 SLS/MJF 打印，量配原轴耳；转接叉的两孔名义 Ø2.75 mm，对应足头榫孔 Ø2.70 mm。两根 Ø2.69 有头销各装一只 Rotor Clip DE-1.9ST PD，车削槽底 Ø1.87、槽宽 0.56、端余量 1.05 mm。随货金属卡簧按安装外径 Ø4.80 mm 查间隙。[新叉 STEP](r29/r29_oe_fork.step) · [新叉 STL](r29/r29_oe_fork.stl) · [金属榫及背座 STEP](original/oe_head_spine.step) · [成品销、卡簧与槽参数](original/retained_pins.json)

新版功能足总成零位读回 165 个实体，对接面距 Pitch 轴 83.21 mm，足台距轴 83.61 mm。旧 53.56 mm 力臂的扭矩结论须按新力臂换算。功能足台架控制限位取 Pitch ±100°，新增刚性件在该范围及整圈 Yaw 内的间隙估算下界为 0.901 mm。进入极限角前请按改装报告另查末段运动和网格误差；原台架沿用件见上文 R29 检查。关节空载调试阶段先收起磁锁并卸下静载力臂。足头主动锁紧试验采用独立活动引线，留出松弛量，先在零位、再在实物测过的有限角度下操作。几何整圈 Yaw 不能直接作为带临时线缆整圈通电的验证。[改装尺寸、估算质量与文件摘要](r29/geometry.json) · [转接叉装配行程和间隙](r29/fit.json) · [R29 改装和验证](r29/README.md)

## 现成控制板与首次通电

| 通道 | 采购与接线 | 首件检查 |
|---|---|---|
| Yaw 驱动 | Waveshare DCGM-N20-12V-EN-200RPM，SKU 26377，一只。配 Pololu Jrk G2 21v3（#3142）一块。限流 12 V 进 Jrk，OUTA、OUTB 接电机，PC 经 USB 点动。Jrk 标称连续 2.6 A，原厂 N20 堵转电流 ≤1.1 A | 到货核对 150∶1、空载 200 rpm、六针侧插头。背部线缆留在台架固定侧。供应商归档 STEP 文件名带“298”，订单及整圈校准以 SKU 26377 为准。[Waveshare 电机规格和接线图](https://www.waveshare.com/product/dcgm-n20-12v-en-200rpm.htm) · [本地原厂外形图](../R29_N20/vendor/DCGM-N20-PDF-2D/DCGM-N20-12V-EN-200RPM.pdf) · [Pololu Jrk 规格及支持的反馈模式](https://www.pololu.com/product/3142) |
| Yaw 角度观测 | Raspberry Pi Pico（RP2040）一块，USB 接 PC；Pico 3V3、GND 给编码器供电，A→GP2、B→GP3。原厂 AB 霍尔输出带上拉，使用原厂六针图确认电机、编码器电源与两相信号 | 7 个 A 相周期/电机转 × 150 × 四边沿 × 70/14 = 21,000 计数/关节转。机械回零后发送 `z`，用量角基准核对正反向 90° 均约 5,250 计数，再测回差。Jrk 的内建位置反馈接受模拟电压；现有 Pico 程序单独输出增量角度，Yaw 台架以开环占空比运行。断电须重新对零。[观测程序](../R29_N20/yaw_observer/yaw_observer.ino) · [原厂编码器规格](https://www.waveshare.com/product/dcgm-n20-12v-en-200rpm.htm) |
| Pitch 控制 | Waveshare CF12-6 舵机和 Servo Driver with ESP32 各一件，刷原厂 CF 系列固件，用独立 7.4 V 限流供电。CF12-6 为半双工串行总线，舵机侧 AMP2.0-3P。R29 的 N20 单独接 12 V | 先直连识别舵机 ID 和回读当前位置，再经六路滑环复测电源和总线。按 R15 的 Pitch 分路逐根测通，逐步加载。R15 引用的旧 Yaw 电源属于上一代电机。[CF12-6 电气规格](https://docs.waveshare.com/CF12-6_Servo) · [原厂刷板及连接步骤](https://docs.waveshare.com/CF12-6_Servo/Web-Use) · [R29 的 Pitch 滑环接线](../R29_N20/pitch_harness_r15.md) |

选配输出端 MA600A 读头及径向充磁单对极环用于量化齿隙和滑移；两者以独立读头 PCB 和实物安装配套。现有自带 AB 编码器已能在回零后观测 Yaw 相对角。外部量角基准用于区分电机端计数与实际关节角误差。[外购清单](../R29_N20/外购件BOM.csv)

### 需要 Yaw 自动到达并保持目标角时

可在采购时把 Yaw 的 Jrk 和 Pico 两项换成 **Basicmicro RoboClaw 2x7A, 34VDC** 一块，使用 M1 通道。该成品板在板上解码 AB 并运行速度和位置闭环，Windows 版 Motion Studio 可经 USB 调参和发位置指令。原 R29 BOM 仍对应“手动点动、独立记录角度”首件。此任选方案已核对厂商接口与输入规格，整套台架尚待通电验收。[控制器原厂规格](https://downloads.basicmicro.com/docs/roboclaw_datasheet_2x7A.pdf) · [Motion Studio 位置控制](https://resources.basicmicro.com/layout-and-common-operations-in-motion-studio/)

1. 用台架 12 V 接 B+、B−，电机两线接 M1A、M1B。板上编码器 +5 V 和 GND 接 N20 编码器 VCC、GND，A/B 接 EN1 A/B。两端均支持此 5 V 逻辑连接，Pico 从该回路移除。Pitch 继续用独立 7.4 V 与原舵机板。RoboClaw 会在减速时回馈能量；普通单向台式电源需另配厂商的 VClamp 及其功率电阻，或使用具吸收能力的 12 V 台架电源。[引脚图和电气额定值](https://downloads.basicmicro.com/docs/roboclaw_datasheet_2x7A.pdf) · [Waveshare 编码器供电](https://www.waveshare.com/product/dcgm-n20-12v-en-200rpm.htm) · [台式电源回馈处理](https://resources.basicmicro.com/manual/roboclaw/operational-requirements/)
2. 固定台架、卸除力臂载荷、确认能随手停机，在 Motion Studio 选 Encoder 1 = Quadrature。先限制占空比和 M1 电流，从能空载起转的低值开始，并记录实际电流。1.1 A 是 N20 原厂堵转电流上限，不能用作持续电流。先在 PWM 窗口正反向慢速点动，确认正向计数增加、反向减少，再相对机械零位清零。对照外部量角基准，正转一整圈预期约 21,000 计数、反向返回近零。把实测每圈数用于角度换算，实测正反向回差单独记录。[编码器接线、方向测试与整圈标定](https://resources.basicmicro.com/quadrature-encoders-how-they-work/) · [电流及正反转配置](https://resources.basicmicro.com/manual/roboclaw/motion-studio-general-settings/)
3. 先整定速度环，再整定位置环。在已核实的台架净空内设置 M1 位置、速度、加减速限制，先从零位命令小幅正反阶跃，比较目标、计数和外部角度，监测超调与回差后再逐步扩大。保留首件限流、PID、计数/转记录，每次重启重建机械零位。此闭环调节电机侧推算角，最终足端角度精度以输出端实测为准。[原厂位置整定及行程设置](https://resources.basicmicro.com/roboclaw-motor-controllers-getting-started-guide/)

## 功能足端的机械与电气边界

| 样件 | 能直接配套的结构 | 与 R29 的差异 |
|---|---|---|
| R29 基准足 | 原 `pitch_fork` 接 4 × 4 × 15.45 mm 下方管及 13.70 × 13.70 × 9.06 mm 基准足。保留原叉、短轴、齿轮和舵盘做单轴与双轴试验 | 回读 R29 局部 STEP，驱动侧叉座在 Y=22.40…24.65 mm 处具有 Ø8.4 圆柱面；舵盘轴位于 Pitch 轴之外 9 mm，由 18/18 齿轮传动。该基准足不含磁吸锁。[原叉](../R29_N20/pitch/pitch_fork.step) · [舵盘](../R29_N20/pitch/pitch_drilled_horn.step) · [基准足](../R29_N20/foot/datum_foot.step) |
| CF12Compact B 功能足 | 一体钛背座一件，2 mm 钛叉片左右各一件，M2 × 6 沉头螺钉四枚；与 B 原有叉轴、舵盘和 RT28AU 磁锁头配套。背座及叉片 STL 可先试装 | B 驱动侧叉片位于 Y=18…20 mm，绕 Ø5 叉轴孔布置四个 Ø1.7 舵盘孔，孔圆半径 6 mm。R29 带偏置齿轮的原叉与这一轴系不能直接互换。R29 专用转接叉接 OE 双销榫，与 B 叉片的四孔舵盘接口不同。B 配合结果适用于 B 本体配 B 足端。[B 单足装配及制造说明](cad/README.md) · [B 打印与机加工分件](cad/parts/) · [配合记录](cad/fit.json) |
| 原尺寸 OE 双销榫足 | 一体足头、配套方孔叉座、两根 Ø2.69 mm 有头销。榫孔 Ø2.7 mm，中心距 8 mm；叉座另有 4.02 mm 方孔，按原机 4.00 mm 方形传扭配对件设计。两只 Rotor Clip DE-1.9ST PD 卡簧按定版槽及装拆空间安装 | OE 的方孔、双销底榫与 R29 下方管及 B 叉片分属三套装配基准。原机方案装在 OE 专用方孔叉座和上腿让位件上。R29 改装只共用足头与成品销、卡簧，另用 R29 专用转接叉。此套局部接口的净距和强度记录随 OE 装配提供；整机驱动与承载状态见原尺寸方案说明。[OE 足头试装 STL](original/oe_head_spine.stl) · [带卡簧的双销及叉座总装](original/oe_retained_foot.step) · [OE 上腿](original/oe_upper_clearance.step) · [销孔配合](original/clevis_fit.json) · [OE 强度](original/strength/README.md) |

主动锁紧与顶开使用足头内另一只 FAULHABER 0308A003B + 03B 125 及独立三相控制器。足端电子目录记录 3.0 V 降压、STM32G031、STSPIN233、板形与柔缆包络；原理图、布板和启动换相仍待样板验证。R29 的 Jrk、Pico 和 ESP32 舵机板负责关节测试。机械首件可用独立支架卸载足头并测量锁止行程，主动锁驱动需要单独的驱动与限流验证。B、OE 的全向 600 g 悬挂均有超限工况。[足端电子和柔缆](../solidworks/MagneticDock/Electronics/README.md) · [B 强度](strength/README.md) · [OE 强度](original/strength/README.md)

采购总表中，磁锁内部的 55 个收回态 CAD 实体分别对应零件、焊区、组件包络和同件状态。转盘的三钩随转盘一体加工，六处毂焊和相连的周焊按焊接工序发包；电机输出轴及尾线随电机总成，板上半导体与无源件按一套 PCBA 询价。环、簧片与弹簧的不同位置不重复订。采购数量列假定从零搭一台；已经持有的 R29 件在选定方案下按库存扣减。用于两头对接的第二只对端和夹具另计。最终 AU 具体 STEP 路径以逐件覆盖清单为准。[足头 55 实体清单](original/summary.json) · [最终 AU 零件及散列](../solidworks/MagneticDock/Loads/Qualification/BroadFit/RT28AU/Proof/Loads/cad_inputs.json)
