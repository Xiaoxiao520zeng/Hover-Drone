# R17 无人机树枝夹持器

完整下载 R17 后，在浏览器中打开 [打开这里.html](打开这里.html)。文件夹已包含 [10 段仿真视频](视频索引.md) 和 [三维抓取查询](Simulation/CaptureSpace.html)，可离线使用。请保留原有目录结构。

- [SketchUp 主模型](SketchUp/Main.skp) 和 [总成与分件](SketchUp/Layout.skp) 在 SketchUp 2025 中打开。
- [12,025 组数据](Simulation/CaptureSpace50-Dense.csv) 适用于直径 50 mm 理想长圆柱。合围判定不保证锁止、承载或飞行安全。
- 在本目录用 Node.js 执行 `node work/dense17.cjs 0 1` 复算。保留所有原始文件名，部分未改变的几何输入沿用旧版本命名。

## 整机仿真与尺寸

[整机对照页](WholeDrone/index.html) · [装配与计算说明](WholeDrone/README.md) · [整机 SketchUp](WholeDrone/01_整机装配/R17_Assembly.skp) · [实测核对表](WholeDrone/05_实测核对/待测参数.csv)

WholeDrone 收录参考机身与 R17 夹头总成、130 组外包尺寸、13 个整机动力学工况、计算程序和结果。机身由示意模型重建，安装孔距未实测。
