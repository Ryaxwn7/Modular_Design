# RT28AU 四腿总装

用 Git LFS 检出完整仓库后，在 SolidWorks 2025 中打开 [RT28AU_FourLeg.SLDASM](RT28AU_FourLeg.SLDASM)。四腿共用同一足端。单独检查对接动作可打开 [RT28AU_Docking_Pair.SLDASM](RT28AU_Docking_Pair.SLDASM)。

足端使用 [RT28AS 可编辑锁环](../../Loads/Qualification/BroadFit/RT28AS/RT28AS_Hook_Adjustable.SLDPRT) 和 [RT28AP 接收盘](../../Loads/Qualification/BroadFit/RT28AP/RT28AP_Receiver.SLDPRT)。保留仓库目录结构，以便解析共用的传动件、机器人本体及腿部子装配引用。

本版供数字样机评审。两足对接的九个配置均未检出干涉。四腿零位与折叠位分别保留原机构的 148 项和 152 项相交，涉及新增足端的项数均为零。四个零位对接面中心距球心均为 99.91 mm。悬空承载尚未通过验收。[装配检查](native_assembly_check.csv) · [对接面测量](native_docking_faces.csv)
