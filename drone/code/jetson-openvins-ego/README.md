# Jetson 双目定位与局部避障

本目录对应 `algorithm_original_candidate` 的 ROS 1 主程序。OAK-D Pro 提供双目图像、IMU 和深度，OpenVINS 估计运动，深度点云变换到 `global` 后交给 EGO-Planner。操作员可以在 RViz 中选一个目标，查看规划结果。默认入口只做地面联调，不向飞控发指令，也不控制机械臂。

维护归属见[无人机组分工](../../../docs/team.md)，具体负责人待登记。参考硬件为 Jetson、标准 OAK-D Pro 和装有 ArduPilot 的 X25 EVO。Jetson 子型号、JetPack 和飞控固件版本待确认。

## 构建

在 Linux 下用 Git 克隆仓库，保留两个 `*_ws/src` 目录中的相对符号链接。以下命令都从本 README 所在目录开始。

- 使用 ROS Noetic、catkin、C++14、Eigen3、Boost、Ceres、PCL、OpenCV 和匹配的 `cv_bridge`。Python 3 端需要 NumPy、PyYAML、rospy 和 tf。ROS 消息依赖见各包的 `package.xml` 和 `CMakeLists.txt`。
- 地面联调还需要 `depthai_ros_driver`、`depth_image_proc`、`pcl_ros`、nodelet、tf2_ros 和 RViz。回放需要 rosbag。
- 板端使用 ARM64 OpenCV 4.2。按[包名与校验值](dependencies/opencv-4.2-packages.json)准备匹配的开发包和运行库，将其解包到 `dependencies/opencv-4.2/`，保留 `usr/include/opencv4` 和 `usr/lib/aarch64-linux-gnu` 等目录。仓库不含这些二进制依赖。下面的[工具链文件](config/opencv42-toolchain.cmake)只适用于该布局。

在干净的 Bash 终端分别构建两个工作空间。命令按板端的包选择和构建配置整理。

```bash
source /opt/ros/noetic/setup.bash
root="$PWD"
(
  cd "$root/openvins_ws" &&
  catkin_make --build build_opencv42 -j2 \
    -DCATKIN_DEVEL_PREFIX="$PWD/devel_opencv42" \
    -DCMAKE_TOOLCHAIN_FILE="$root/config/opencv42-toolchain.cmake" \
    -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF \
    -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -g0" \
    -DENABLE_ARUCO_TAGS=OFF -DDISABLE_MATPLOTLIB=ON \
    -DCATKIN_WHITELIST_PACKAGES="ov_core;ov_init;ov_msckf"
) &&
(
  cd "$root/ego_ws" &&
  catkin_make --build build_opencv42 -j2 \
    -DCATKIN_DEVEL_PREFIX="$PWD/devel_opencv42" \
    -DCMAKE_TOOLCHAIN_FILE="$root/config/opencv42-toolchain.cmake" \
    -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF \
    -DCATKIN_WHITELIST_PACKAGES="quadrotor_msgs;plan_env;path_searching;bspline_opt;traj_utils;ego_planner;waypoint_generator"
)
```

## 启动前准备

1. **准备本机标定。** 按[模板](config/openvins/kalibr_imucam_chain.yaml.example)在相同目录创建 `kalibr_imucam_chain.yaml`。分别填写两路矫正图像的 `fx, fy, cx, cy` 和完整的 4×4 `T_imu_cam` 数值矩阵。平移用米，核对左右目顺序、分辨率、畸变和右目深度投影。模板含文字占位符，不能直接运行。仿真也要使用与输入一致的标定。真实标定文件已列入忽略规则。
2. **确认时间和配置。** [OpenVINS 参数](config/openvins/estimator_config.yaml)沿用 G 组。[相机与 IMU 时差](config/oak_timing.yaml)以秒计，初值为零，仍须标定。相机配置沿用板端文件的批量阈值 5、陀螺仪请求 100 Hz、旋转向量请求 400 Hz。临时对照参数未写入。请求频率与实测输出频率要分别检查。
3. **确认参考点。** 参见[坐标与尺寸](AIRFRAME-FRAMES.md)。地面入口默认使用相机 IMU，仿真默认使用飞控外壳中心。`use_fc_center` 可以切换。位置在 `global`，线速度在里程计子帧，EGO 用同一帧姿态转到 `global`。安装尺寸是参考值，D1 仍待测。地面入口网格为 0.125 米，水平和垂直膨胀参数均为 0.45 米。双杆测试的 0.25 米仅供台架对照。

## 地面联调与仿真

在 Jetson 物理桌面终端运行 `bash scripts/start_fusion_rviz.sh`。脚本加载两个工作空间、使用本机端口 11331 并启动相机、定位、点云、规划和 RViz。要测试标称飞控中心，可在命令后加 `use_fc_center:=true`。

### 无 GPS 软件飞控仿真

[本机仿真说明](sim/hover_sitl/README.md)包含 ArduCopter SITL、无臂机身模型、纹理墙、OpenVINS 和 EGO 的闭环测试。按说明准备本地软件飞控、MAVLink 模块和标定后，运行 `bash sim/hover_sitl/run.sh wall`。另有悬停、传感器对照和中断退出测试。该入口不接实机。

### 外部仿真与回放

仿真请另开独立终端，使用单独的 ROS master。以下入口等待外部仿真器提供 `/clock`、`/oak/imu/data`、左右目矫正图像和 CameraInfo，以及 `/oak/stereo/image_raw`。也可追加 `bag:=/path/to/sim.bag` 回放包含这些话题和时钟的本地仿真包。

```bash
source /opt/ros/noetic/setup.bash
source "$PWD/openvins_ws/devel_opencv42/setup.bash" --extend
source "$PWD/ego_ws/devel_opencv42/setup.bash" --extend
export ROS_MASTER_URI=http://127.0.0.1:11332
export ROS_IP=127.0.0.1
roslaunch --port 11332 "$PWD/launch/sim_candidate.launch" rviz:=true
```

| 检查顺序 | 应看到的结果 |
| --- | --- |
| 定位 | 双目和 IMU 连续到达，初始化后 `/ov_msckf/odomimu` 连续更新。选择飞控中心时另有 `/candidate/odom_fc`。 |
| 地图 | `/candidate/cloud_global` 位于 `global`，障碍物方向和距离与场景一致。若缺失，先看深度投影和采集时刻的 TF。 |
| 规划 | 等待定位稳定后在 RViz 发送目标。查看 `/candidate/goal` 和新发布的 `/candidate/bspline`，历史控制点不代表当前有效路线。 |

[串行回放](launch/openvins_serial_baseline.launch)需要显式提供 `bag` 和已创建的 `output_dir`。双杆旧回放使用 `output/avoidance/rod-replay.bag` 作为本地示例路径，航点必须与该次定位原点匹配。

发布脚本已在 Jetson 上复用板端工作空间完成无 GPS 纹理墙仿真，未在全新环境重新构建或验证实机飞行。外部仿真器、设备标定原件、数据集、录包、运行记录、编译产物和备用 VINS-Fusion 不在本目录。

## 源码来源

- [OpenVINS v2.7 基线](https://github.com/rpng/open_vins/tree/93adc241390d13e99232652cf05cbe18a93c7bea)的三个包，保留 [GPLv3 许可](open_vins/LICENSE)与[绘图库许可](open_vins/ov_core/src/plot/LICENSE)。本项目调整了 ROS 1 时间戳、回调和退出过程，增加了[飞控中心里程计](open_vins/ov_msckf/scripts/fc_center_odom.py)。
- [EGO-Planner 基线](https://github.com/ZJU-FAST-Lab/ego-planner/tree/bfda51284c8c1b476043255a8145ef925a3778a5)的五个规划包、消息包和航点生成器，保留 [GPLv3 许可](ego-planner/LICENSE)和包内原有声明。项目改动包括里程计速度转换和独立垂直膨胀。
- 公开副本将本机计时输出改用相对文件名，移除个人路径和录包名称，测试程序的默认录包名为 `sample.bag`。上游完整示例与数据入口见以上基线。
