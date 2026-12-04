# 核心采购件与设计接口

数量按一台四腿整机。外购件质量采用厂家数据或明确标记的预算值。逐件坐标、质量取值依据和虚拟展开腿号见 [质量明细](mass_budget.csv)。

| 部件 | 型号 / 数量 | CAD 与订货接口 |
|---|---|---|
| Yaw、Pitch 舵机 | Waveshare CF12-6，SKU 36022，8 只 | 同型半双工串行总线，7.4 V 工作点，AMP2.0-3P 两端口。厂家 STEP 导入为 14 实体零件。STEP 自带圆舵盘，端面在舵机局部 Z=6.5 mm，中央螺钉顶为 7.3 mm。联接板避开中央螺钉，四个 Ø1.7 孔与舵盘 Ø12 分度圆上的对角孔配合。装配前核对舵盘螺纹和螺钉长度。[微雪图纸与 CAD](https://docs.waveshare.com/CF12-6_Servo/Resources-And-Documents) |
| 首选电池 | Tattu 650 mAh 2S1P 75C，标准 7.4 V、XT30，1 包 | 标称 57 × 31 × 12 mm、43 g。按 62 × 33 × 14 mm 最大包络设计。均衡座与主电源插头分别占位。[厂家](https://genstattu.com/tattu-650mah-2s1p-75c-7-4v-lipo-battery-pack-with-xt30-plug.html) |
| 容量备选 | GNB8502S80A，标准 7.4 V、XT30，替代 1 包 | 标称 62 × 30 × 16 mm、56 ± 2 g。沿相同方向换电，厚度要求更换抽屉并复验。容量按同一轨迹实测决定。[厂家](https://www.gaoneng.shop/products/gaoneng-gnb-2s-7.4v-850mah-80c-xt30-lipo-battery) |
| 台架原板 | Waveshare General Driver for Robots，1 块 | 通过 XH2.54 输入直接接 2S，按板上 5 A 长期舵机输出上限使用。串行控制参考 Servo Driver with ESP32 的半双工接口；机内板另设四腿电源支路。[官方说明](https://www.waveshare.com/wiki/General_Driver_for_Robots) · [原理图](https://files.waveshare.com/wiki/common/General_Driver_for_Robots.pdf) |
| 机内板 | 自制 ESP32 模组载板，1 块 | 48 × 29 × 1.6 mm PCB，单列高件、天线空间、四个支路插座、VBAT 开关和分流器。电子布局阶段，PCB 布线、热设计和保护器件额定值待定。[供电与接口图](Power.md) |
| A 案滑环 | JINPAT LPT009-0204-05S，4 只 | 套装在联接轴外。Ø9.55 孔、Ø35 外径、26.6 mm 长，2 × 4 A 加 5 路信号。25 g/只为未称重预算。[厂家规格表](https://jinpatslipring.com/upload/portal/20241014/a8eb79757f5ec87cbd72a5ed3e13c76e.pdf) |
| B 案滑环 | JINPAT LPC-06A，4 只 | 胶囊 Ø22 × 19.2 mm、法兰 Ø44.5 mm、安装孔分度圆 Ø34.9 mm、转子凸出 9.2 mm。6 × 2 A，核对后缀 A 和实际出线方向。14 g/只为整件预算。[厂家产品](https://www.electricslipring.com/h-pd-270.html) · [厂家系列图](https://jinpatslipring.com/upload/portal/20241014/a598c3b9435687e68ef081d89d45ee6f.pdf) |
| B 案带传动 | 等径 20T、2 mm 齿距、32 mm 名义中心距，4 套 | 每条节线理论长 104 mm，52 齿。舵机安装槽沿中心线 ±1 mm。CAD 表示节距、轮体、带的连续内外轮廓和护罩；采购须匹配带宽、带轮齿型、轮毂固定和实际可供规格。 |
| 关节轴承 | 6800 型 10 × 19 × 5 mm，8 只；Pitch 对侧 5 × 10 × 4 mm，4 只 | 双 Yaw 轴承与独立支承座。密封、游隙、静载、配合和轴向保持件取决于最终工艺。 |
| 四个同型足端 | RT28AU，每台 4 套 | 同型磁吸导引、锁环、止退与顶开机构；已核查的完整头部作为子装配引用。足端执行器沿用 FAULHABER 0308A003B 与 03B 125；参考足端装配工艺和独立本地驱动。[原生总成](../MagneticDock/Iterations/RT28AU/RT28AU_Common_Head.SLDASM) · [足端传动说明](../MagneticDock/Drive/ASSEMBLY.md) |

国产经销商、淘宝或 Alibaba 采购时按上述厂家型号、孔距、额定电压和连接器核对。同名容量的高压 LiHV 包、不同滑环后缀、不同舵盘孔距须按各自图纸复核。供应商未提供修订号的项目按链接及本地输入哈希追溯。
