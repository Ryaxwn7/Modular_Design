# 自定义机器人架构分析

本地基线为 `6e9ead4`。仓库根目录的 `tetrahedral_4leg_continuous_yaw_pitch_120deg.urdf` 是本次模型源。实际安装为 MuJoCo 3.10、Warp 1.14、PyTorch 2.12.1。普通沙盒无法初始化 CUDA，随后确认宿主运行可访问 RTX 4080。

| 环节 | 现有实现及适配入口 |
| --- | --- |
| 模型装配 | `MJWHomogeneousSwarm.create_swarm_spec` 用 `unit.py` 参数化构建原生机器人。各 Scenario 在任务场景的 site 上 attach swarm spec，再 compile 得到单个 host MjModel。采用独立 URDF swarm 子类，原生生成保留。 |
| 导入 | MuJoCo URDF importer 能保留惯性、视觉、碰撞和固定 body。需禁用静态融合、视觉丢弃和几何推算惯量。带质量运动 link 与无质量固定 dock body 均可保留。合成旋转惯性样本显示原生导入会遗漏惯性轴旋转，适配层显式将源张量旋转至 link 坐标系。导入后补自由基座、执行器和调试 site。实验配置可指定总质量与集中在关节的电机质量占比，适配层在编译前重算惯量。 |
| 索引 | `MJWModelMetadata` 按 Unit 前缀汇集自由基座与 hinge 的 qpos、qvel、控制索引，按名称建立 dock 和 equality 查找表。机器人描述应保持腿号顺序，实际名称或索引缺失应在初始化报错。 |
| 并行 | `mjw.put_model` 上传一个模型，`mjw.make_data(nworld=...)` 分配批量状态。Warp 数组经 `wp.to_torch` 暴露张量，步进沿用现有 CUDA Graph 路径。 |
| 初始化 | Pool 按 seed 生成位置、四元数、连接双方索引和 twist，活跃标记由池构建。Scenario 负责应用平移、绕 Z 旋转和 CPU settling 快照。原生几何最低点近似不适用于圆柱，应直接计算碰撞几何支撑高度。 |
| 连接 | 模型预分配各机器人对、dock 对、离散 twist 的 body weld。Warp 选择互为最近候选，双向更新 partner 和 twist，切换每个世界的 eq_active。连续动作正值请求或维持，负值累积释放。对接角需要与预组装和 Weld 共用同一旋转约定。 |
| 空间和算法 | `scenario_spaces.py` 根据每个机器人 hinge 数和 dock 数构造空间。默认 8 hinge 与 4 dock 对应动作 8+4、局观测 71。MAPPO、MAT、SAC、TD3 使用空间、布局和 agent mask。策略侧还会从环境元数据读取关节分组。 |
| 任务入口 | `benchmark.registry.make_env(..., scenario_kwargs={"swarm": swarm})` 已存在。MoveToGoal、Wall、Climb、PayloadPlane 与 PayloadGoal preset 都接受该参数。 `learn.train` 经 `make_training` 转发同一参数。环境尺寸、初始分布与奖励阈值由任务 preset 分别定义。 |
| 多任务 | `MultiScenarioVectorEnv` 要求相同动作、本地观测和 agent mask 空间与 SAME_STEP。它填充全局和特权字段并加入 scenario_id。不同任务可用相同模型容量和不同有效数量。公开训练构建入口接收单 Benchmark ID。 |
| 训练、评估与录像 | `learn/checkpointing.py` 保存学习器和归一化状态；环境设置由训练元数据收集。评估和录像能接收同一 scenario_kwargs。读取 checkpoint 时需要区分物理模型兼容性和张量空间兼容性。 |
| 回归检查 | 现有测试覆盖连接内核、状态跟踪、着地、settling、autoreset、多场景拼接、训练及 checkpoint。新增验证须覆盖原 URDF FK、物理模型及实际自定义任务流程。 |

## 技术风险

- 每世界 equality 容量随机器人数量平方增长。4 个 dock、8 个 twist 时，2、4、5、8 个机器人分别注册 128、768、1280、3584 个 weld。接触和约束 workspace 容量仍需要分别测量。
- 足端 20 mm 偏移让参考框架与碰撞端面存在距离。参考坐标重合时，圆柱表面无需接触。Weld 的 torquescale 是约束加权长度，物理抗扭极限需要独立建模。
- 关节到 ±120° 时需要观察不同腿间的接触。默认 MuJoCo 父子碰撞过滤要与实际几何核对。
- 原生 wall 奖励部分使用主体半径作高度参考。新模型的站立高度和障碍尺寸需要分别校验。Payload 净空和质量同样影响任务难度。
- 采用现有的 inactive slot 掩码及远端停车布局。后续如果任务覆盖停车区域，需要独立的逐世界接触隔离。

MuJoCo 接口参考见 [编译与约束配置](https://mujoco.readthedocs.io/en/latest/XMLreference.html) 和 [Euler 旋转转换](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mju-euler2quat)。
