# 100 米无 GPS 林地仿真

本目录针对 V2 的平地、方柱树干和虚拟平行双目。导航坐标系原点由起飞前的机体确定，初始机头为 +X。目标为前方 100 m、相对高度 1 m。SITL 负责动力学，OpenVINS 负责双目惯性里程计，EGO 负责根据点云规划。仅运行软件飞控。

## 两种定位方式

| FOREST_ODOM | 规划、飞控和点云使用的坐标系 |
| --- | --- |
| `assisted`（本仿真默认） | 从 OpenVINS 的局部位移出发，用同一套虚拟相机的陀螺仪、右目图和深度约束增量。同时用辅助里程计的相对高度估计飞控回报高度的慢偏差。 |
| `openvins` | 保持原始 OpenVINS 里程计、原始 TF 和飞控相对高度反馈，供对照。 |

[observer.py](observer.py) 只订阅 `/ov_msckf/odomimu`、`/oak/imu/data`、`/oak/right/image_rect` 和 `/oak/stereo/image_raw`。它按采集戳配对右目图和深度，在已有的两个位姿之间插值，将修正作用于当前及后续输出。规划仍用飞控中心。独立 ROS master 内只有一份 `global → imu` 变换，点云和里程计使用同一个坐标系。

- 模拟惯导的 100 Hz 数据代表截至标记时刻的 10 ms 平均值。使用最近一次角速度向前传播半个窗口，不更改原始测量或交付时间。
- [plane_flow.py](plane_flow.py) 用稀疏深度拟合局部地面，估计倾角和高度。存在可靠的平行或正交竖直面组时，首次观测提供相对航向参考。程序不读取树木位置、目标、航线或真值。
- 用预测相对位姿补偿右目图的透视变化，将地面光流残差换算为米。缺少足够内点时保留里程计增量。子坐标系速度仍来自 OpenVINS。随位姿旋转的协方差没有经过融合后的统计标定。
- 控制保留飞控相对高度的新鲜度检查。对辅助定位高度与飞控相对高度之差做 1.5 s 低通，差值异常时暂停更新。里程计 160 ms、点云 350 ms 的过期保护不变。任务到点仍要求估计距离小于 18 cm、速度小于 0.22 m/s 并持续 0.55 s。

## 在隔离的 Linux 云端环境复现

依赖见[仿真准备](../hover_sitl/README.md)和[工作空间构建](../../README.md)。在干净的 ArduPilot 4.6.3 源码 `92b0cd788ec29406f26c6f9c31d5ceedbd1cc538` 上仅应用 [takeoff-v2.patch](../hover_sitl/patches/takeoff-v2.patch) 后构建。云端对照使用 640 × 400、75 mm 基线、焦距 400 px 的[合成相机配置](https://github.com/Xiaoxiao520zeng/Hover-Drone/blob/3448d3d3d794f3bc23b3b9e922811d475a71edde/.github/hover-check/rig.py)，无需实机标定或硬件。

从 `drone/code/jetson-openvins-ego` 目录执行。每次运行使用独立的 ROS master 和输出目录，请按顺序运行。

```bash
(cd sim/forest100 && python3 -B -m unittest -v test_plane_flow)
FOREST_ODOM=openvins CAMERA_PATH=raw PROFILE=batch2 SEED=23 bash sim/forest100/run.sh forest
FOREST_ODOM=assisted CAMERA_PATH=raw PROFILE=batch2 SEED=23 bash sim/forest100/run.sh forest
python3 sim/forest100/evaluate.py output/forest100/forest-*
```

`CAMERA_PATH=raw` 使用物理位置成像，`matched` 使用积分位置成像。两种方式都以物理位置计分。种子固定传感器噪声和批次抖动，ROS 调度和重规划可能使两次飞行路径不同。

## 判读

- `metrics.json` 中 `xy_rmse_m`、`position_rmse_m` 分别为导航段水平、三维定位均方根误差。另看 `true_goal_xy_error_m` 和 `true_goal_3d_error_m`，它们比较物理飞控中心与目标，包含控制误差。控制器报告到达并不能证明实际到点。
- 辅助模式保留 `openvins_fc.csv` 和 `registration.csv`。前者与 `fc.csv` 按同一采集时刻、同一飞控中心比较，原始与修正的末帧水平误差分别为 `openvins_end_xy_error_m` 与 `end_xy_error_m`。两个诊断文件的时间为 ROS 秒，减 800 得到传感器相对秒。
- `height_feedback.csv` 分开记录飞控相对高度、辅助里程计相对高度和控制采用的高度。`height_rmse_m` 始终按实际高度计算。

本实现依赖水平静止起步、模拟陀螺无持续偏置、已对齐的右目深度、连续可见的平坦纹理地面。方柱的共同方向有助于抑制航向漂移。真实圆树干、斜坡、风、曝光变化、深度空洞及硬件时钟误差均需另行验证。本目录不改变实机启动文件、OpenVINS 源码或硬件参数。
