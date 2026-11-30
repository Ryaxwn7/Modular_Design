# 在 SolidWorks 中复查

在保留整个 `solidworks` 目录结构的 Windows 计算机上安装 SolidWorks 桌面版。当前成品在 SolidWorks 2025 SP5 中验证。磁连接器沿用 `FourLeg` 和 `R23` 的底盘、关节和传动件，迁移时应一并复制这两个目录。

从本目录执行以下命令。脚本从本目录定位成品，使用本机安装的 SolidWorks 互操作库和 .NET Framework 编译器。若安装有多个版本，可用 `-SolidWorksDirectory` 指定相应安装目录。

```powershell
.\Verify.ps1
```

验证器通过本机 SolidWorks 以只读方式打开成品，读取同一交付目录中的零件清单和姿态表。它对锁头各配置复查实体数量、拓扑、体积及凸轮铆孔尺寸，对双头配置复查姿态、间隙和精确实体干涉，对四腿配置复查引用、活动线束、实体和全机干涉。终端逐配置输出结果，脚本在断言失败时返回错误。

若要从磁盘冷开复验，可先保存并关闭三个产品主装配。验证器保留运行前已打开的用户文档，结束时恢复其配置并关闭验证过程中主动打开的文档。脚本使用新建的临时目录编译验证程序。

正式验收记录在 `last_run.txt`。对应的 `verified_sha256.csv` 使用相对于 `MagneticDock` 的路径，列出原生装配、原生零件及设计清单的 SHA-256。完成新版本的设计评审后，可执行 `.\Verify.ps1 -RecordHashes`，完整复检通过后才会生成该版本的文件指纹。

升降托盘采用 TIMETAL Ti-10V-2Fe-3Al（AMS 4984）。该材料及其密度已保存在 `MD_lift_rotor.SLDPRT` 中，完整材料定义位于 `Native/Materials/Modular_Robot.sldmat`。如需将同一材料重新指派给其他零件，可在 SolidWorks 的“系统选项 → 文件位置 → 材料数据库”中添加 `Native/Materials`。关闭并重开后的原生体积与质量见 [托盘材料记录](rotor_material.csv)。
