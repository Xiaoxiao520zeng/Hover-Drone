# 起飞高度回归与树林到点复核

2026-12-21，GitHub 托管的 Linux 运行器。这里只记录 `codex/hover-cloud-check` 的合成测试，未连接实体飞控、Jetson 或相机，未使用实机标定。结论限于本次仿真。

**V2 消除了原有起飞高度异常，12 次短程复测通过。100 米树林的 5 次测试均绕过障碍并完成降落，但按 18 cm 的真实终点距离复核，5 次均超限。**

## 测了哪一版

- 被测代码来自 [feat/jetson-no-gps-sitl 的 2ef194b](https://github.com/Xiaoxiao520zeng/Hover-Drone/commit/2ef194be4abbd3633c31d713aeb38301a7ad3b73)。运行器以该提交的 `drone/` 替换测试工作区中的同名目录。测试分支保留早期补丁，供 V1 对照使用。
- 从 [ArduPilot 4.6.3 的 92b0cd7](https://github.com/ArduPilot/ardupilot/tree/92b0cd788ec29406f26c6f9c31d5ceedbd1cc538) 分别构建原版和单独应用 [takeoff-v2.patch](https://github.com/Xiaoxiao520zeng/Hover-Drone/blob/2ef194be4abbd3633c31d713aeb38301a7ad3b73/drone/code/jetson-openvins-ego/sim/hover_sitl/patches/takeoff-v2.patch) 的版本。构建 V2 时使用干净的上游源码，不叠加 V1。两版飞行共用 OpenVINS、EGO、相机几何和传感器配置。
- [编译日志](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50703995805/job/156459146676)确认 `libraries/SITL/SIM_Aircraft.cpp` 的 Git 对象从 `634334404bb6083d1c833ee23a1be8064f83bed3` 变成 `beb77b33c0b73205862eae28696dda54b257445a`。被测分支的 [README 构建步骤](https://github.com/Xiaoxiao520zeng/Hover-Drone/blob/2ef194be4abbd3633c31d713aeb38301a7ad3b73/drone/code/jetson-openvins-ego/sim/hover_sitl/README.md#L11-L27) 尚未应用补丁。需在干净的上述版本上按提交说明应用 V2 并重新构建。
- ROS Noetic，Ubuntu 20.04 容器，x86-64，1 kHz 多旋翼仿真，2 kg 均匀包络惯量，合成双目 640 × 400、焦距 400 像素、基线 75 mm。双 GPS 关闭。`raw` 按物理位置成像，`matched` 按平滑速度积分位置成像。后者是脚本默认值。

## 起飞与短程回归

[地面单测](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50703995805/job/156459146524)抽取实际 C++ 地面条件，用平面和垂直方向积分单独验证。施加 1 m/s² 向上加速度 50 ms 后，原版高度仍为 0，V1、V2 上升 1.275 mm。再单独设置触地后 2 mm/s 的上升余速并施加重力，250 ms 后 V1 上移 0.5 mm 且仍有余速，V2 位移和余速均归零。

[无臂](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50703995805/job/156461143132)和[展开包络](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50703995805/job/156461143126)各有 1 次原版对照和 6 次 V2 飞行。下表为同一 `batch2`、种子 23、`raw` 绕墙条件。

| 机身 | 版本 | 起飞时物理高度与速度积分高度最大差 (mm) | 悬停高度 RMSE (cm) | 绕墙垂直定位 RMSE (cm) | 绕墙三维定位 RMSE (cm) |
| --- | --- | ---: | ---: | ---: | ---: |
| 无臂 | 原版 | 95.075 | 23.36 | 10.82 | 10.85 |
| 无臂 | V2 | 0.870 | 2.92 | 0.32 | 0.52 |
| 展开包络 | 原版 | 95.433 | 22.19 | 9.86 | 10.01 |
| 展开包络 | V2 | 0.872 | 3.09 | 0.51 | 1.04 |

悬停高度按实际爬升相对 1 m 目标计算。垂直与三维定位误差在绕墙跟随期间，按采集时刻比较飞控中心的视觉估计与物理真值。起飞时的峰值差比较的是两个位置来源，不能直接当作视觉定位误差。

原版 2 次均超限。V2 的 10 次 `raw`、2 次 `matched` 全部通过，每组任务显示的 6/7 包含原版对照。每个机身用 `raw` 运行 1 次理想悬停与 4 次绕墙（`batch2` 种子 23 和 71、`ideal` 和 `batch5` 种子 23），再用 `matched` 运行 1 次 `batch2` 种子 23 绕墙。

[短程检查](review.py)要求双路 GPS 关闭、正常完成并停机、悬停高度 RMSE 至多 10 cm。绕墙另核验三维定位 RMSE 至多 10 cm、实际终点误差至多 18 cm、采样净距至少 10 cm、里程计和点云帧龄分别至多 160 ms 和 350 ms。[起飞检查](check_liftoff.py)要求修复后物理高度与速度积分高度最大差小于 5 mm。展开包络仅增加几何边界并重算惯量，未模拟机械臂运动。

## 100 米树林

无臂机身，8 棵树干挡住起点至目标的直线。保持被测分支 [CONTROL_MODE=both](https://github.com/Xiaoxiao520zeng/Hover-Drone/blob/2ef194be4abbd3633c31d713aeb38301a7ad3b73/drone/code/jetson-openvins-ego/sim/forest100/run.sh#L7-L12)，定高使用飞控相对高度。实际高度 RMSE 按物理高度相对 1 m 计算。视觉垂直定位 RMSE 取评估脚本的 `z_rmse_m`。

[到点代码](https://github.com/Xiaoxiao520zeng/Hover-Drone/blob/2ef194be4abbd3633c31d713aeb38301a7ad3b73/drone/code/jetson-openvins-ego/sim/forest100/nav.py#L309-L369)用估计位置与飞控相对高度计算距离，距离小于 18 cm、速度小于 0.22 m/s 持续至少 0.55 秒后返回 `goal`。[独立复算](audit-forest.py)用最后一个控制指令的时刻对齐 `truth.csv`，以起飞前的飞控中心为原点，计算结束导航时的物理位置到目标点 (100, 0) m 的水平距离。按同一 18 cm 数值另列真实水平距离是否达标，便于区分任务完成和物理到点精度。

| 成像 | 输入 | 种子 | 控制器估计水平距离 (cm) | 实际水平距离 (cm) | 导航期间最近距离 (cm) | 实际高度 RMSE (cm) | 视觉垂直定位 RMSE (cm) | 树干最小净距下界 (cm) | 实际水平距离 ≤18 cm |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| [raw](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50703995805/job/156461143134) | batch2 | 23 | 8.10 | 79.89 | 79.89 | 7.19 | 7.05 | 39.49 | 否 |
| [matched](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50703995805/job/156461143164) | batch2 | 23 | 3.55 | 76.25 | 75.79 | 8.03 | 11.92 | 47.85 | 否 |
| [raw](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50705431096/job/156463896645) | batch2 | 71 | 7.46 | 99.41 | 96.93 | 6.54 | 12.79 | 40.29 | 否 |
| [matched](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50705431096/job/156463896679) | batch2 | 71 | 2.89 | 181.53 | 181.53 | 3.11 | 4.12 | 52.99 | 否 |
| [raw](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50705431096/job/156463896667) | ideal | 71 | 4.45 | 77.89 | 76.55 | 3.51 | 4.44 | 52.18 | 否 |

五次都关闭 GPS、经过 8 棵挡路的树并正常降落停机。记录的最小树干净距下界为 39.49 cm。五次都返回 `goal`，但控制器估计仅剩 2.89～8.10 cm 时，真实水平误差仍有 76.25～181.53 cm。导航期间的 100 Hz 真值记录也没有一次进入 18 cm 半径。云端任务成功说明试验执行完毕、检查脚本正常运行，实际水平到点这一项为 **0/5**。

- 五次使用同一个 SITL 二进制文件，SHA-256 为 `ef985b68659891ecd5b39ca6bb6fc6a3120c5df12d3fdb2c0ffbf5b6aff77c41`。起飞阶段两种高度来源的最大差均小于 0.9 mm。长航程仍存在估计漂移，种子 71 的 `raw`、`batch2` 视觉垂直定位 RMSE 达到 12.79 cm，而实际定高 RMSE 为 6.54 cm。
- `batch2` 采用约 79.15 Hz 的分批 IMU 及模拟延迟、噪声和等效偏置。`ideal` 采用 100 Hz IMU，移除上述附加噪声、偏置和延迟，仍有 77.89 cm 的水平终点误差。各次是独立闭环飞行，样本不足以给两种成像方式排名。
- 优先复查视觉惯性里程计的航向漂移。离线把同刻航向误差逐段叠加到真实水平位移，用它预测横向误差的变化，五次残差 RMSE 为 2.76～7.20 cm。例如种子 71 的 `raw`、`batch2` 横向定位误差变化为 −99.22 cm，仅由航向误差预测为 −99.48 cm。这种一致性提供排查方向，尚不能证明唯一根因。这一步只作离线评估，控制器没有收到真值。
- [成像逻辑](https://github.com/Xiaoxiao520zeng/Hover-Drone/blob/2ef194be4abbd3633c31d713aeb38301a7ad3b73/drone/code/jetson-openvins-ego/sim/forest100/nav.py#L211-L218)在两种模式下均写入速度积分轨迹。[评估脚本](https://github.com/Xiaoxiao520zeng/Hover-Drone/blob/2ef194be4abbd3633c31d713aeb38301a7ad3b73/drone/code/jetson-openvins-ego/sim/forest100/evaluate.py#L111-L114)的 `image_vs_truth_max_m` 始终比较该轨迹与物理轨迹，在 `raw` 模式下不能据此推断相机位置被平滑了。

## 复查入口

- [首轮 50703995805](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50703995805)对应 [0a0a8fb](https://github.com/Xiaoxiao520zeng/Hover-Drone/commit/0a0a8fbc5139b7454d8388738d3bde9e580ac6d8)，含地面单测、两机身对照和树林种子 23。短程归档内的 `review.json`、`liftoff.json` 与 `climb.csv` 记录分项结果。
- [复核 50705431096](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50705431096)对应 [1b6c8de](https://github.com/Xiaoxiao520zeng/Hover-Drone/commit/1b6c8de6a62b39cd62526b7ab3ec29ef46f43325)，独立复算[首轮两份树林记录](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50705431096/job/156463744125)，另测种子 71。日志中搜索 `INDEPENDENT` 可核对末次指令与真值。树林输出的 `metrics.json` 和 `逐树净距.csv` 可用于复查导航、定位和几何间距。
- [工作流](../workflows/hover-cloud-check.yml)在独立测试分支通过提交标记 `[check-v2]` 选择固定的被测提交，加 `[forest-repeat]` 仅复测种子 71 的树林场景。标记 `[audit-50703995805]` 读取先前保存的种子 23 原始数据。原始观测归档设置保留 7 天，过期后首轮归档复算步骤无法直接重放。飞控与 ROS 编译产物只保留 1 天。
