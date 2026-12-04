# 模块化机器人 · SolidWorks 工作区

开发目标和任务在 [GOAL.md](GOAL.md) 与 [CODEX_TASK.md](CODEX_TASK.md)。从 [Windows 与 SolidWorks 交接说明](swarm-bots/docs/mechanical_design/windows_handoff.md) 开始。SwarmBots 源码、依赖锁定和分析脚本位于 [`swarm-bots/`](swarm-bots/)，运行命令时进入该目录。

| 用途 | 入口 |
| --- | --- |
| 单足控制台架首件 · Waveshare 编码器 N20 | [完整打样包](R29_功能足单足打样包.zip) · [单台采购、控制板和接线](FootEndReview/bench_compatibility.md) · [功能足适配与测试限制](FootEndReview/README.md) |
| 足末端设计与强度复核 | [装配、行程与强度结果](FootEndReview/README.md) · [原机紧凑足端](FootEndReview/original/README.md) · [CF12 B 足端](FootEndReview/cad/README.md) |
| 当前八舵机紧凑结构设计 | [原机碰撞包络、关节坐标和首轮器件容纳检查](solidworks/OriginalEnvelope/README.md) |
| 磁吸＋螺旋锁紧足端 | [四腿 SolidWorks 总装](solidworks/MagneticDock/MD_FourLeg.SLDASM) · [双足对接副](solidworks/MagneticDock/MD_Docking_Pair.SLDASM) · [设计迭代与数字验证](solidworks/MagneticDock/README.md) |
| 四腿整机 | [打开原生 SolidWorks 总装](solidworks/FourLeg/FourLeg_Robot.SLDASM) · [数字集成验收](solidworks/FourLeg/README.md) · [R18 几何基线 STEP](swarm-bots/runs/mechanical_design_300g/r18_foot_datum/r18_four_leg_datum_assembly.step) |
| 足端连接器承载 | [整机载荷与锁止要求](solidworks/FourLeg/ConnectorLoads/README.md) · [试件有限元与端面接触测试](solidworks/FourLeg/ConnectorLoads/Elasticity/README.md) |
| 单腿首件设计 | [R23 双轴运动主装配](solidworks/R23/Motion/R23_Leg1_Motion.SLDASM) · [行程与首件验收记录](solidworks/R23/Motion/README.md) · [零位基准](solidworks/R23/R23_Leg1_Bench.SLDASM) · [43 个分件清单](swarm-bots/runs/mechanical_design_300g/r23_first_article/first_article_parts.csv) |
| 台架测试 | [R26 对中测量模板](swarm-bots/runs/mechanical_design_300g/r26_bench_alignment/alignment_measurements.json) |
| Yaw 首件静载 | [可编辑 SolidWorks 静载装配](solidworks/R23/YawStatic/R23_Yaw_Static.SLDASM) · [夹爪改动、进件验证与分级载荷](solidworks/R23/YawStatic/README.md) |
| 电子件和走线 | [R27 电子件包络](swarm-bots/runs/mechanical_design_300g/r27_power_layout/r27_verified_electronics_pockets.step) · [R28 定子出线报告](swarm-bots/runs/mechanical_design_300g/r28_stator_routes/r28_stator_routes.json) |

后续设计以 `solidworks/` 中的原生装配（.SLDASM）、零件（.SLDPRT）和工程图（.SLDDRW）为主。R23 从上表主装配继续编辑，交付时一并保留 `R23/Motion/` 及 `R23/Parts/`。STEP 用于跨软件交换和归档；几何改动后从原生模型重新导出，再更新分析配置。

工作区分支为 `handoff/windows-solidworks`，继承 SwarmBots 上游基线 `6e9ead4`。原厂和分析用的 STEP 原样纳入 Git，可从本地 bundle 离线克隆。R18 总装 STEP 约 112 MiB，超过 GitHub 普通 Git 文件的 100 MiB 限制。 [GitHub 文件大小限制](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github)
