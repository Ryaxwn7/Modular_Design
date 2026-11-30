# 四腿总装的几何核对

## 零位来源

以 R18 四腿归档 STEP 和同版本 URDF 为基准，按每条腿实际的机架安装面、驱动相位、读头方位和线束生成零位库存。分别回读归档的 394 个实体，并用体积和三维质心一一匹配。重建件与归档件的最大质心偏差为 0.000044 mm，最大相对体积偏差为 0.0034%。机架占 1 个实体，1 号腿 99 个，2 至 4 号腿各 98 个。[逐体对应表](source_bodies.csv)

## 机架让位

原生总装检出机架与 2 号腿固定座及一枚紧固螺钉交叠。在 2 号腿 Yaw 安装坐标中，用 X = 3.25…10.60 mm、Y = −3.00…3.00 mm、Z = −12.80…−8.00 mm 的长方体切出局部让位。对照归档几何复算，修改后固定座间隙为 0.230 mm，螺钉间隙为 0.820 mm。机架仍是一个有效实体；OpenCascade 和 SolidWorks 分别保留了各自积分得到的体积与世界质心。[OpenCascade 复核记录](chassis_relief.json) · [SolidWorks 零件属性](chassis_revision.csv)

让位只切到 2 号腿 cradle_2、4 号腿 cradle_1 两条路径的直杆段。原直径为 3.30 mm。用每根杆中心线最高位置的完整圆截面，扣去让位平面以上的圆弓形，可得切槽范围内保守留厚 2.115 mm、截面积 5.790 mm²，至少保留原面积的 67.69%。这一结果量化了加工余量。受载刚度、局部应力集中和疲劳寿命仍须按最终制造工艺验证。

## 回折与对照工况

逐段读取 R19 的 Yaw 预转和 16 组 Pitch 回折，并核对 R20 的同段角度和 URDF 指纹。从零位归档实体出发，按正运动学放置每一个零件。在每段起点、中点、终点，逐足检查对机架及其余三腿各实体的间隙。先以包围盒计算距离下界，下界小于 2 mm 的候选按实体精查。输出的间隙是该姿态的保守下界，表中的连续全程下界来自原 R19 与 R20。归档参考共 204 条四足采样记录，最小下界 2.112 mm。附加的碰撞对照将所有 Yaw 设为零、四个 Pitch 依次取 −120°、+120°、−120°、+120°，2、4 号足端复现 41.386 mm³ 交叠。

记录以 R18 参考几何为准。机架本次让位在旧几何内移除材料，其余零件几何相同时，机架侧可用间隙只会增加。原厂零件的导入修复误差和实物装配偏差仍以原生装配和首件验收记录为准。[回折结果与碰撞对照](fold_ports.csv) · [原回折路径](../../../swarm-bots/docs/mechanical_design/foot_datum_r18.md)

从工作区根目录在 Windows PowerShell 运行以下命令，可分别重建机架让位核对记录和四足回折样本。使用 `--export <文件名.step>` 可额外导出修订机架的交换文件。

```powershell
.\swarm-bots\.venv\Scripts\python.exe .\solidworks\FourLeg\Verification\rebuild_chassis_relief.py
.\swarm-bots\.venv\Scripts\python.exe .\solidworks\FourLeg\Verification\verify_fold_ports.py
```

从 SolidWorks 打开最终主装配的 Neutral 配置并导出整机 STEP。以下命令接受该零位文件，脚本根据世界质心和中性位原生体积唯一识别 394 个实体，校核 2 号腿机架让位后的质心，并按实际转轴与传动比驱动两轴的输入小齿轮。运行时用导出文件的实际路径替换命令中的文件名。

```powershell
.\swarm-bots\.venv\Scripts\python.exe .\solidworks\FourLeg\Verification\verify_fold_ports.py --native-step .\fourleg_neutral_verified.step
```

对最终 SolidWorks 零位导出的 STEP 重跑结果为 394 个实体逐项唯一匹配。最大质心差 0.01222 mm，最大相对体积差 0.08634%。17 段首、中、末点共 204 条逐足检查全部通过，最小保守下界 2.111816 mm，出现在第 3 段终点的 3 号足与 2 号腿尾线包络之间；碰撞对照中 2、4 号足交叠 41.386296 mm³。该下界涵盖所检查姿态的全部跨腿足端对手件及中央机架。原生导出采样、原 R19/R20 全行程证据的适用范围分别见两表。[最终几何采样](native_fold_ports.csv) · [导出指纹与匹配误差](native_fold_ports.source.json) · [归档几何采样](fold_ports.csv)
