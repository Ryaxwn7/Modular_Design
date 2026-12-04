# RT28D 同型足端

[四腿总装](RT28D_FourLeg.SLDASM) · [对接副](RT28D_Docking_Pair.SLDASM) · [共用足端](RT28D_Common_Head.SLDASM) · [锁钩](../../Loads/Qualification/BroadFit/RT28D/MD_Compact_Hook_Study.SLDPRT) · [接收盖](../../Loads/Qualification/BroadFit/RT28D/MD_Compact_Receiver_Study.SLDPRT)

**RT28D 通过了足端装配和回折几何检查，在偏载接触校核中超限。** 保留为几何基线和失效对照。总装依赖工程目录中的底盘和关节件。

锁钩颈下采用 R0.075 mm 圆角，外承力面沿半径延伸 0.024 mm。接收盖名义承力面凸起为 0.005 mm，六个入口的外侧壁开至 R5.948 mm。试过的 0.040 mm 加宽方案在导向和落座时都与对侧接收盖重叠。0.024 mm 方案修改入口前仍出现 0.00273 mm³ 重叠，修改后，名义和两种装偏方向共 33 个工位均无体积重叠。[尺寸参数](../../Loads/Qualification/BroadFit/RT28D/model.json) · [正偏检查](../../Loads/Qualification/BroadFit/RT28D/Fit_1.csv) · [反偏检查](../../Loads/Qualification/BroadFit/RT28D/Fit_-1.csv) · [名义检查](../../Loads/Qualification/BroadFit/RT28D/Fit_0.csv)

| 项目 | 数字验证结果 |
| --- | --- |
| 原生装配 | SolidWorks 重开后，对接副 9 个配置零干涉。四腿折叠、中立配置各有 4 个新版足端，涉及新足端的干涉均为零。基础机构既有干涉分别为 152 和 148 项。[原生检查](native_assembly_check.csv) |
| 空间 | 基准距离 99.91 mm，端面 Ø13.70 mm。足端机构、驱动和电控占用 656.09 mm³，其中 570.36 mm³ 位于原端头直径内，470.31 mm³ 同时位于原端头的轴向范围。中立位外接球 Ø200.242 mm，全俯仰 Ø200.606 mm，均与原总装相同。整机质量估算 313.209 g，单足端 3.444 g。[占用明细](../../Loads/Qualification/BroadFit/RT28D/Proof/package_occupancy.csv) · [包络](../../Loads/Qualification/BroadFit/RT28D/Proof/radial_envelope.csv) · [质量与质心](../../Loads/Qualification/BroadFit/RT28D/Proof/Loads/mass_and_inputs.json) |
| 回折 | 17 段全部通过，计入关节偏差 0.5° 和零件偏差 0.1 mm 后，跨腿或机身最小间隙下界为 0.10033 mm，同腿为 0.10125 mm。[回折公差检查](../../Loads/Qualification/BroadFit/RT28D/Proof/fold_enclosure_result.json) |
| 捕获和释放 | 受控接近模型覆盖初始间隙 0.55、1.0、1.5 mm，横向偏差 0.15、0.35 mm，倾角 ±1°，钟向偏差 ±5°。768/768 个离散组合进入导向交接位，29,808 条导向轨迹的最大导向力为 0.261 N。可用凸轮扭矩 10.353 N·mm，旋紧和反转收钩各需最高 8.762 N·mm，支承卸载后脱座 8.034 N·mm，顶开 5.686 N·mm。弱弹片端断电保持能量比为 1.125。[捕获](../../Loads/Qualification/BroadFit/RT28D/Proof/pilot_handoff.json) · [动作扭矩](../../Loads/Qualification/BroadFit/RT28D/Proof/drive_torque_sensitivity.csv) · [保持](../../Loads/Qualification/BroadFit/RT28D/Proof/power_off_detent.csv) |
| 载荷 | 单机悬空、1.5 倍系数下，四端口最大弯矩上界为 471.36 N·mm。四机只固定首端达 3457.95 N·mm。分别支承机身 1、3 的理想静态双支承布局，每处最高需承担 9.215 N 和 926.27 N·mm 支承力偶。[端口载荷](../../Loads/Qualification/BroadFit/RT28D/Proof/Loads/port_strength.csv) · [48 种双支承组合](../../Loads/Qualification/BroadFit/RT28D/Proof/Loads/chain_supported_pairs.csv) |

240° 钩位以 64 N 轴向及 5.4 N 正径向同时加载。在九种面形中，凹形负倾斜使 12° 至 14° 端段承担 12.91 N，锁钩单元顶点线弹性应力升至 6072 MPa。接收盖最大为 1786 MPa，背体及焊区为 869 MPa。超过材料下限后的线弹性数值仅用于定位。该钩位最大接触格平均压力为 2.071 GPa，虽低于 RT28C 的 3.710 GPa，钩端局部弯曲反而加重。这个结果决定下一版应同时处理钩端和环焊根。[应力与位置](../../Loads/Qualification/BroadFit/RT28D/Vertex_x_240/mating_contact.csv) · [接触压力及轴力分布](../../Loads/Qualification/BroadFit/RT28D/Vertex_x_240/contact_cells.csv) · [载荷与网格参数](../../Loads/Qualification/BroadFit/RT28D/Vertex_x_240/parameters.json)

13 齿电机小齿轮采用 R0.016 mm 齿根圆角。在刚性轴孔、全齿宽接触、0.88 N·mm 输入扭矩的二维截面模型中，三档网格的齿根峰值为 436、494、482 MPa。轴孔连接、偏载和疲劳还需验证。[齿轮截面结果](../../DriveJournal/Root016/motor_pinion_section.csv) · [模型假设](../../DriveJournal/Root016/motor_pinion_section_inputs.json)
