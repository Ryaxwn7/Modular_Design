# 足端控制器与跨 Pitch 走线

每条腿的驱动板连接旋转侧原有的电源、地和半双工串行总线。板上电源将两节电池总线降到 3.0 V，微控制器驱动三相桥。三相只在末端板与电机之间传输。滑环沿用两个正极、两个回流、一个数据和一个备用回路。调度锁紧或释放时，应保持 Pitch 已卸载，电机和该腿关节的合计电流必须落在原滑环的两路并联预算内。[既有 Pitch 电源与通信](../../../swarm-bots/examples/mechanical_pitch_harness.py)

| 位号 | 器件和模型范围 |
| --- | --- |
| U1 | STM32G031G8U6，4 × 4 mm 封装，处理地址、换相、电流限幅和角度计数。[ST 封装资料](https://estore.st.com/en/products/microcontrollers-microprocessors/stm32-32-bit-arm-cortex-mcus/stm32g0-series/stm32g0x1/stm32g031g8.html) |
| U2 | STSPIN233，3 × 3 × 1 mm 三相桥，配三路低端电流采样。额定电机电流 56 mA，限流需在控制器中落实。[ST 数据表](https://www.st.com/resource/en/datasheet/stspin233.pdf) |
| U3 | TPS62160，2 × 2 mm 可调降压，外接电感与电容。[TI 数据表](https://www.ti.com/product/TPS62160) |
| M1 | FAULHABER 0308A003B 与出厂预装的 03B 125 减速头。0308A 的径向软排线宽 2.2 mm。模型按固定裁短、开窗热压接到板耳处理，预留夹座。裁短后的导体节距、铜箔与胶的结合力须用来料试片确认。[0308 图纸](https://www.faulhaber.com/fileadmin/Import/Media/EN_0308_B_DFF.pdf) · [03B 图纸](https://www.faulhaber.com/fileadmin/Import/Media/EN_03B_DFF.pdf) |

板和管之间有独立绝缘座及两层胶膜。座位于外抱套后方，板向 +X 偏置以容纳加厚的套管。刚性板主体为 6.50 × 10.30 × 0.50 mm，另带电机软排线焊接耳。源模型给出器件、无源件分组、夹座和各端接的包络。电气原理图、PCB 布线及无位置传感器的启动换相仍待样板验证。可用电机反电动势和换相计数监督运转，必须实测上电回零、失步和卡滞识别后才能依赖其状态反馈。[板件质量与质心](electronics.csv)

## 跨关节柔性段

1.50 mm 宽、0.075 mm 厚的三线单层轧制铜柔性电路在负 Y 侧导轨内滚动。内轨半径 6.30 mm，外轨半径 12.50 mm，回弯半径 3.10 mm。随着 Pitch 转动，回弯位置变化，展开长度恒为 50.859 mm。源程序在 −120° 至 +120° 每 1° 核对一次长度。两端分别固定在 Yaw 和 Pitch 侧。固定导轨背面、内外壁及线端都纳入模型。总装中立位和两个端位分别使用对应的柔缆实体。[关节扫角](flex_motion.csv) · [材料与弯折设计](https://www.allflexinc.com/wp-content/uploads/2024/03/Minimum-Bend-Radius-Considerations-in-Flexible-Circuits.pdf)

按 18 µm 铜、两条各宽 0.38 mm 的供电线，柔性段每路约 0.13 Ω，100 mA 时往返压降约 26 mV。使用端部线材、转接点、滑环后的整条支路还需测量。动态段采用无过孔平行导线，最终叠层、温升和循环寿命须由制板和弯折试验确认。[三线柔缆及固定件质量](pitch_bus.csv)

## Windows 复现

布线复核还检查相邻实体的端接距离。原四条腿 R15 线束和新引线各有一个接点。跨 Pitch 柔缆在 −120°、−60°、0°、60°、120° 分别检查两个固定端，随后依次核对移动侧引线、控制板、电机排线和电机后端面。名义模型各端相接。铜箔的电气导通、电阻和焊点强度需在制板后量测。[各端接点的实体距离](termination_gaps.csv)

从项目根目录运行。完整基线 STEP 默认取本机已核对的 394 实体中立位导出，通过 `--native` 可另选该文件。复算会用当前足端、柔缆和旧总装比较 17 段的起点、中点和终点。刚性板件和柔缆的移动边界分别由整机几何验证和滚动路径给出。[轨迹采样](bus_paths_poses.csv) · [正体积交叠](bus_paths_hits.csv)

```powershell
& .\swarm-bots\.venv\Scripts\python.exe solidworks/MagneticDock/Electronics/build_electronics.py
& .\swarm-bots\.venv\Scripts\python.exe solidworks/MagneticDock/Electronics/pitch_bus.py
& .\swarm-bots\.venv\Scripts\python.exe solidworks/MagneticDock/Electronics/check_bus.py
```
