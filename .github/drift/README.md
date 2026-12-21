# V2 百米林地定位复测

2026-12-21 · GitHub 托管 Linux · ArduCopter SITL · 无 GPS · 无真实硬件

**最终 8 架次均绕过 8 棵阻挡直线的树、到达并降落上锁。** 实际水平到点偏差 2.73～8.25 cm，三维到点偏差 2.75～8.26 cm。仅比较原有的 5 种设置，原始 V2 水平到点偏差 76.25～181.53 cm，修复后 2.73～6.65 cm。另一次断深度保护试验单独计分。

主要漂移来自当前合成传感器与原始 OpenVINS 配置下的航向估计误差。V2 起飞修正和相机平移路径无法解释这么大的横向偏移。修复在本仿真的 OpenVINS 输出之后加入右目深度、光流与惯性方向约束，另修正慢变的相对高度误差。OpenVINS 核心、真实硬件参数、起终点、障碍物布局、到点阈值与时限均保持原样。

[修复提交](https://github.com/Xiaoxiao520zeng/Hover-Drone/commit/2fddd0deec8c012df4d3ef2f6405633a596b5a8b) · [复现说明](https://github.com/Xiaoxiao520zeng/Hover-Drone/blob/2fddd0deec8c012df4d3ef2f6405633a596b5a8b/drone/code/jetson-openvins-ego/sim/forest100/README.md) · [8 次闭环与断流试验](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50713920418) · [独立复算](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50714577220) · [汇总数据](results.csv) · [沿程数据](progress.csv)

![同一飞行中原始与辅助定位的水平误差](drift.svg)

## 实际到点与避障

表内均为厘米。终点是结束导航、发出降落指令时的物理位置，基准为起飞前飞控中心。最近净距是所有记录帧的机身包络与树干的最小距离。新增的三个种子改变噪声和时序，树木几何保持固定。

| 成像 / 传感器 / 种子 | 原 V2 水平到点 | 修复后水平到点 | 修复后三维到点 | 高度保持 RMSE | 最近净距 |
| --- | ---: | ---: | ---: | ---: | ---: |
| [raw / batch2 / 23](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50713920418/job/156490681346) | 79.89 | 6.35 | 6.48 | 1.32 | 43.01 |
| [matched / batch2 / 23](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50713920418/job/156490681239) | 76.25 | 2.73 | 2.75 | 1.15 | 56.04 |
| [raw / batch2 / 71](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50713920418/job/156490681202) | 99.41 | 6.65 | 6.66 | 1.35 | 57.60 |
| [matched / batch2 / 71](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50713920418/job/156490681292) | 181.53 | 5.42 | 5.52 | 1.30 | 50.39 |
| [raw / ideal / 71](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50713920418/job/156490681189) | 77.89 | 5.37 | 5.37 | 1.08 | 54.11 |
| [raw / batch2 / 37](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50713920418/job/156490681193) | 新增 | 5.55 | 5.56 | 1.29 | 44.44 |
| [matched / batch2 / 109](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50713920418/job/156490681211) | 新增 | 8.25 | 8.26 | 1.29 | 48.17 |
| [raw / batch2 / 137](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50713920418/job/156490681247) | 新增 | 6.70 | 7.05 | 1.16 | 53.91 |

**检查方法。** 原控制判据为估计距离小于 18 cm、速度小于 0.22 m/s，持续至少 0.55 s。独立脚本进一步要求物理水平及三维到点偏差均不超过 18 cm、三维定位和定高 RMSE 各不超过 10 cm、净距至少 10 cm、里程计和点云年龄分别不超过 160 和 350 ms、起飞时两条高度路径相差小于 5 mm。额外界限为本次测试采用的工程检查值，未用于修改控制器。8 架次里程计最大年龄 103.1 ms，点云最大年龄 160.0 ms。

## 同架次定位精度

8 架次全程水平 RMSE 的中位数从 37.73 cm 降至 1.18 cm。同一次飞行的两个估计都换算到飞控中心，使用同一时间戳和相同物理基准，没有事后拟合航向或尺度。表中箭头从原始 OpenVINS 指向辅助输出。定位误差是估计与物理位置之差，到点偏差是物理位置与目标之差。RMSE 表示均方根误差。

| 成像 / 传感器 / 种子 | 航向 RMSE（°） | 水平 RMSE（cm） | 末帧水平定位误差（cm） | 辅助三维 RMSE（cm） |
| --- | ---: | ---: | ---: | ---: |
| raw / batch2 / 23 | 0.500 → 0.027 | 36.70 → 0.96 | 51.95 → 0.84 | 0.97 |
| matched / batch2 / 23 | 0.381 → 0.028 | 11.49 → 1.21 | 20.79 → 1.96 | 1.22 |
| raw / batch2 / 71 | 0.578 → 0.033 | 52.65 → 1.67 | 67.90 → 2.52 | 1.71 |
| matched / batch2 / 71 | 0.921 → 0.034 | 38.76 → 3.03 | 99.79 → 5.53 | 3.06 |
| raw / ideal / 71 | 0.830 → 0.024 | 48.78 → 0.83 | 28.97 → 0.91 | 0.84 |
| raw / batch2 / 37 | 0.583 → 0.029 | 14.59 → 1.15 | 26.07 → 1.04 | 1.17 |
| matched / batch2 / 109 | 0.599 → 0.029 | 54.23 → 2.21 | 96.20 → 3.46 | 2.22 |
| raw / batch2 / 137 | 0.526 → 0.026 | 32.85 → 0.74 | 53.44 → 1.70 | 0.76 |

[独立防护测试](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50713920418/job/156490681375)仅在测试容器中从传感器时刻 40 s 起阻断深度发布。最后点云时间 39.90 s，40.26 s 触发 `stale cloud`，当时点云年龄 360 ms。飞控转入降落、上锁，最小树干净距 61.34 cm。每个任务先运行 6 个几何与回退单元测试。

## 原因定位

### 1. 位置平滑的差距只有毫米量级

[原始 5 架次](https://github.com/Xiaoxiao520zeng/Hover-Drone/blob/b69dc899be478c6829d983a02054f6fcf2a9e4c4/.github/hover-check/README.md)都采用同一版起飞补丁。导航过程中，物理位置和速度积分位置的最大三维差距为 1.20 mm。两者分别用于 `raw` 和 `matched` 成像。无论选择哪条路径都出现了米级漂移，理想 IMU、无额外噪声与延迟的对照也偏了 77.89 cm。切换成像路径仍会改变特征和闭环路径，无法仅凭相机平移差值预测最终结果。旧脚本的 `image_vs_truth_max_m` 总是比较积分位置与物理位置，新版分开报告传感器路径差和实际成像路径差。

### 2. 水平误差主要沿航向误差积累

原始 OpenVINS 的航向均方根误差为 0.61°～1.27°。仅把逐时刻航向误差作用于物理位移增量，最差一组预测横向偏移 −1.906 m，实测 −1.820 m。5 组横向轨迹的残差均方根为 2.8～7.2 cm。这个分解仅作事后归因。在线定位从未使用真值航向、树木列表或目标坐标。

[独立惯导检查](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50707386282/job/156469896125)按原调度重建同一虚拟陀螺仪，单独积分得到 0.08°～0.10° 的航向均方根误差。模拟器 100 Hz 信号是截至时间戳的 10 ms 平均。运行时用最近的角速度预测半个窗口，未回写采集戳或减少交付延迟。

虚拟陀螺仪只注入白噪声，没有持续零偏游走。按 79.15 Hz 和 0.00157 rad/s 单样本标准差粗略换算，噪声密度约为 0.00018 rad/s/√Hz，沿用的配置为 0.003。该换算假设理想采样，带抖动的批处理仍要用回放校验。参考 [Kalibr 噪声模型](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model) 和 [OpenVINS 标定说明](https://docs.openvins.com/gs-calibration.html)。

### 3. 分项试验与取舍

| 云端对照 | 观察 |
| --- | --- |
| [同一原始轨迹，8 种设置](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50707687704) | 双目 2675 帧，图像和 IMU 哈希分别相同。原始末帧水平定位误差 78.83 cm，仅补时差为 87.20 cm，同时调整陀螺噪声及时间关系为 44.72 cm。 |
| [特征密度](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50708192142)和[零偏先验](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50708419326) | 增加特征的一组末帧误差只有 5.73 cm，全程水平均方根仍达 19.00 cm。加入合成陀螺校准先验可减小航向误差，跨轨迹仍不稳定。 |
| [只改滤波器的闭环试飞](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50709459555) | 一架次实际水平偏差 33.05 cm，另一架次在约 93 m 处反复转向和重规划，超时后降落。保留失败记录，没有放宽时限、到点或过期判据。 |
| [光流一致性筛选](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50709727303)和[视觉残差权重](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50711072126) | 更强的光流筛选没有稳定改善。相同的保守权重在不同轨迹的末帧误差为 1.56～57.68 cm。最终代码未合入这些 OpenVINS 补丁。 |
| [仅配准稀疏深度](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50710418171) | 最差一组定位末帧误差由 1.82 m 降至 1.05 m。相邻几何面不足以单独约束所有自由度。 |
| [陀螺与局部位移](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50710985397)、[平面](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50711297064)、[右目纹理](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50711751779)和[去掉冗余配准](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50712351845) | 通过起始机头及同源陀螺稳定姿态，依据可见地面及稳定的竖直面方向校正，右目光流约束位移。去掉慢速点云配准后，原 5 条回放的末帧水平误差为 1.36～4.87 cm。 |
| [ROS 启动排查](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50712128737) | 首版节点用到了旧版 SciPy 没有的 `as_matrix`，这组测试未解锁。已兼容 `as_dcm` 并在 Noetic 镜像中验证。 |
| [接入闭环](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50712008004)和[高度反馈对照](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50712757251) | 有一次实际相对高度 1.135 m，辅助定位报 1.135 m，飞控报 0.996 m。保留飞控高度新鲜度保护，按辅助相对高度低通修正慢偏差。相同设定的闭环路径仍受异步调度影响，重新跑的原始 matched 71 水平到点偏差为 59.10 cm。 |

回放的传感器生成、估计、计分分开执行。原记录没有保存每幅深度图，因此从记录的运动与原渲染器重建右目和深度。只有合成观测及原始里程计进入配准进程。闭环使用 ROS 上实际发布的消息。当控制路径改变，原始输出的同刻比较只能说明定位差异，无法反推出原始里程计单独控制会飞到哪里。

## 压力测试与适用范围

- [规律丢帧](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50712351845)只屏蔽定位器的部分深度输入，仍沿用记录的路径。每十帧去掉一帧，5 组末帧水平误差约 1.0～4.8 cm。从第 40 秒开始[持续停止向定位器提供深度](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50713310873)后，部分回放超过 20 cm。真实闭环中的点云过期保护单独测试。
- [模拟深度噪声](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50713609932)在回放中对有效的光轴深度独立加入 5 mm 标准差的高斯扰动并重新量化，5 组末帧水平误差为 0.64～11.23 cm。额外噪声改变了航向约束的可用性。这项试验未覆盖真实深度相机的系统误差和空间相关空洞。
- 仿真假定水平静止起步、虚拟陀螺无持续偏置、纹理平地、稀疏且与右目对齐的深度、共同方向的方柱树干。未试验真实圆树干、非平地、枝叶遮挡、长期漂移的硬件时钟及实机振动。结果只适用于这组 V2 仿真。
- 只改动 [V2 原提交](https://github.com/Xiaoxiao520zeng/Hover-Drone/commit/2ef194be4abbd3633c31d713aeb38301a7ad3b73) 的 `sim/forest100` 目录。独立修复分支为 `codex/forest-v2-drift`。用 `FOREST_ODOM=openvins` 可关闭辅助定位及相对高度修正进行对照。

## 如何核对

[最后一轮测试脚本](https://github.com/Xiaoxiao520zeng/Hover-Drone/tree/8b17ea97b6198dcaceaeb0230adbc847ee4d283d/.github/drift)在 Linux 运行器上从固定版本取出候选代码。每次用同一个 ArduCopter 4.6.3 + V2 软件飞控，二进制 SHA-256 为 `ef985b68659891ecd5b39ca6bb6fc6a3120c5df12d3fdb2c0ffbf5b6aff77c41`。运行仿真的 Docker 容器不接入外部网络。先前试验文件用于保留实验历史，正式飞行由 [run.sh](run.sh) 直接运行修复提交，不调用实验版本的 setup.py。

[独立复算脚本](independent-release.py)重新下载 8 套飞行记录，核对所有仿真 Python 与 Shell 文件的哈希，在 77,364 个原始与辅助定位的共同采集时刻重算水平、三维和航向指标，并复核地面起点、过树、物理终点、到点保持时间、消息时序和上锁状态。沿程表每 2 m 采样一条，最后一条取导航结束前的最后一对估计。曲线仅用于展示，全程指标使用全部有效样本。

飞行原记录由 Actions 临时保留 7 天，汇总表、沿程数据、图和测试判据随本报告存档。
