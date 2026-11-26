# Milestone 0 · 架构与依赖

1. **模型**从现有 TOML 的机械分析表和独立 URDF 解析几何与物理参数。生成器按名义总质量缩放质量和惯量，同步修改视觉、碰撞体、关节安装点、足端 frame 和受影响的惯量。生成的 URDF 字节和哈希贯穿整个运行。
2. **静态分析**由 `swarmbots.design_analysis` 提供。NumPy 执行批量树遍历、Jacobian、采样和对接候选搜索。复用 `URDFRobotModel` 生成 CPU MuJoCo 模型和对接 site，调用 `mj_geomDistance` 检查有符号间距。对接角度采用现有 Warp 内核的坐标和扭转约定。
3. **报告与入口**调用分析 API，写入 CSV、JSON 和可选 PNG。绘图使用现有 `plot` extra 和 Agg 后端。每次运行保存独立 URDF、版本、种子、采样范围与阈值，便于在 CAD 更新后复测。
4. **训练**仍通过 `examples/custom_robot.py` 加载原有机器人、仿真和任务字段。机械分析表由机械 CLI 读取。已有训练和 checkpoint 流程继续使用其原始建模路径。后续动力学分析可复用本轮输出的模型和代表构型。

开发按模型审计与回读、FK/Jacobian、碰撞与工作空间、双机对接、CLI 验收的顺序执行。
