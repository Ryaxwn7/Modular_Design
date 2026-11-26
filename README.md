# 模块化机器人 · SolidWorks 工作区

开发目标和任务在 [GOAL.md](GOAL.md) 与 [CODEX_TASK.md](CODEX_TASK.md)。从 [Windows 与 SolidWorks 交接说明](swarm-bots/docs/mechanical_design/windows_handoff.md) 开始。SwarmBots 源码、依赖锁定和分析脚本位于 [`swarm-bots/`](swarm-bots/)，运行命令时进入该目录。

| 用途 | 入口 |
| --- | --- |
| 四腿装配参考 | [R18 四腿总装 STEP](swarm-bots/runs/mechanical_design_300g/r18_foot_datum/r18_four_leg_datum_assembly.step) |
| 单腿首件设计 | [R23 单腿台架 STEP](swarm-bots/runs/mechanical_design_300g/r23_first_article/leg_1_neutral_on_bench.step) · [43 个分件清单](swarm-bots/runs/mechanical_design_300g/r23_first_article/first_article_parts.csv) |
| 台架测试 | [R26 对中测量模板](swarm-bots/runs/mechanical_design_300g/r26_bench_alignment/alignment_measurements.json) |
| 电子件和走线 | [R27 电子件包络](swarm-bots/runs/mechanical_design_300g/r27_power_layout/r27_verified_electronics_pockets.step) · [R28 定子出线报告](swarm-bots/runs/mechanical_design_300g/r28_stator_routes/r28_stator_routes.json) |

把后续 SolidWorks 原生装配、分件和工程图放入工作区的 `solidworks/`。引用上表路径下的 STEP 作为结构基准，把实测数据另存后再更新分析配置。

工作区分支为 `handoff/windows-solidworks`，继承 SwarmBots 上游基线 `6e9ead4`。原厂和分析用的 STEP 原样纳入 Git，可从本地 bundle 离线克隆。R18 总装 STEP 约 112 MiB，超过 GitHub 普通 Git 文件的 100 MiB 限制。 [GitHub 文件大小限制](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github)
