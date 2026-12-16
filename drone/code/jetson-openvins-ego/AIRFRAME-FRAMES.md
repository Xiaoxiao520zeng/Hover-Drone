# X25 EVO 与 OAK-D Pro 安装尺寸

**仿真规划默认使用 X25 EVO 外壳几何中心，实机入口默认使用相机 IMU。** 两者共用固定地图 `global`。飞控中心由相机里程计和[安装尺寸](config/airframe_geometry.yaml)推算，未接入飞控硬件，也没有改变地图膨胀。

以飞控外壳几何中心为零点，正面朝上，箭头指向机头。沿用 [ROS 机体轴向](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)，X 向前、Y 向左、Z 向上。这个点与机体重心、飞控内部各 IMU 的位置需分别看待。表内单位为毫米，配置文件用米。

整机约 2 kg，暂不计额外抓取负载。飞控用螺丝和垫片固定在底板上，相机用螺丝固定在与底板垂直的安装板上。两者水平正装。飞控使用 ArduPilot，Jetson 与飞控通过以太网连接，尚未验证通信。机械臂安装在机体顶部，高度按展开状态测量，运动过程中不会超出机体前后左右边界。

## 量尺与换算

[CUAV 官方规格](https://doc.cuav.net/controller/x25-evo/)给出的外壳长、宽、高为 76.5、45.45、32.2。按长边沿机头方向、底面位于外壳中心下方 16.1 计算。相机水平正装，按 [Luxonis 机械图第 6 页图 2](https://github.com/luxonis/oak-hardware/blob/master/DM9098_OAK-D-Pro/Datasheet/OAK-D-Pro_Datasheet.pdf)取 RGB 镜头中心距壳底 19.5。

| 位置 | 换算 | 相对飞控外壳中心 |
|---|---|---|
| RGB 前表面中心 | 67 + 76.5 ÷ 2 | 前 105.25 |
| RGB 横向中心 | (26.5 − 26.5) ÷ 2 | 左右居中 |
| 机架底板上表面、相机外壳底面 | −6.55 − 16.1 | 下 22.65 |
| RGB 中心高度 | 19.5 − 6.55 − 16.1 | 下 3.15 |
| 机械臂最高处 | 200 − 16.1 | 上 183.9 |
| 机体最低处 | 176 + 16.1 | 下 192.1 |
| 桨叶扫过的前后边界（仿真假设） | 180 ÷ 2 + 152.4 ÷ 2 | 前后各 166.2 |
| 桨叶扫过的左右边界（按对称计算） | 332.4 ÷ 2 | 左右各 166.2 |

飞控底面高出机架底板 6.55，相机壳底与底板上表面平齐。上 200、下 176 都从飞控外壳底面量起，机械臂展开时整机高 376，垫片只影响相机与飞控的相对位置。67 从飞控前沿沿机头方向量到 RGB 前玻璃。

左右、前后电机中心距均为 180，按正方形计算对角距约 254.56，两条实测均为 255。6 英寸桨的标称直径为 152.4，扫掠长宽均为 332.4，对角最大跨度约 406.96，与原斜向读数 405 接近。166.2 是轴向半宽。按居中模型，最远桨尖到中心的水平距离约 203.48。

**D1 未实测。** D1 指飞控外壳前沿至前电机中心连线的纵向距离。仿真暂取 (180 − 76.5) ÷ 2 = 51.75。若实际 D1 多出 δ，前部边界应增加 δ，后部应减少 δ。相机与飞控之间的直接测量不依赖 D1。

旧读数归档：飞控前后沿向外 160、200 算出的总长 436.5，旧宽 325 以及左右各伸出 155 算出的宽 355.45，与最新电机间距及桨径不符，均不再参与计算。角点到桨叶的四个 200 缺少方向分量。相机相对飞控每侧实测伸出 26.5，标称 25.775，两侧相同，暂按横向居中。

## 相机内部位置

设备标定文件识别为 OAK-D-PRO-FF、DM9098、R9M2E9。选用 [Luxonis ROS Noetic 的 OAK-D-PRO 安装模型](https://github.com/luxonis/depthai-ros/blob/ae04ca2edc15806291d2a314b5a4b2dce83fae2b/depthai_descriptions/urdf/include/base_macro.urdf.xacro)和[对应外壳模型](https://github.com/luxonis/depthai-ros/blob/ae04ca2edc15806291d2a314b5a4b2dce83fae2b/depthai_descriptions/urdf/models/OAK-D-PRO.stl)做标称换算。模型中 RGB 前玻璃中心位于相机机械原点附近，IMU 向后 8、向右 37.945、向下 0.790。由此得到下表。

| 点 | X 前 | Y 左 | Z 上 |
|---|---:|---:|---:|
| 飞控外壳中心 | 0 | 0 | 0 |
| RGB 前玻璃中心 | 105.25 | 0 | −3.15 |
| 相机 IMU 标称位置 | 97.25 | −37.945 | −3.94 |
| 用候选 cam1 标定反算的右目 | 105.25 | −37.5 | −3.15 |

表格小数来自计算，实际安装精度取决于量尺和模型。设备 JSON 的 `imuExtrinsics` 指向 CAM_A，平移字段按厘米转为毫米为 [37.948, 0.790, −2.000]。它与 [Luxonis 板卡数据](https://github.com/luxonis/depthai-boards/blob/main/boards/OAK-D-PRO.json)一致。这个量使用相机传感器坐标。[厂家说明](https://docs.luxonis.com/software-v3/depthai/depthai-components/coordinate-systems)区分传感器与前玻璃基准，RVC2 没有逐机的壳体点位。不能把其中的 −2 直接替换机械模型的 −8，也不要叠加两次偏移。

## 规划参考点

配置中的旋转矩阵 R 把相机 IMU 的向量转到飞控外壳的前左上坐标。若 p 是 IMU 在飞控系的位置，反向向量必须用 −Rᵀp，得到飞控中心在 IMU 系的 [−3.94, −37.945, 97.25] 毫米。请按[标定模板](config/openvins/kalibr_imucam_chain.yaml.example)填写本机数据，再用 cam1 外参交叉检查该方向。它不能直接作为世界坐标下的固定偏移。

[换算节点](open_vins/ov_msckf/scripts/fc_center_odom.py)仅在规划开启且 `use_fc_center:=true` 时随候选全局点云入口启动。它保留原始 `/ov_msckf/odomimu`，新增静态 TF `imu → fc_center` 和里程计 `/candidate/odom_fc`。相机动态 TF、深度点云及 global 的原点不变。RViz 原有的蓝色 IMU 轨迹仍表示相机 IMU。

若 Q 将 IMU 轴转到 global，r 表示飞控中心在 IMU 系中的向量，则飞控中心位置为 `p_imu + Q r`，姿态为 `Q Rᵀ`。局部线速度为 `R (v_imu + ω_imu × r)`，角速度为 `R ω_imu`。EGO 用该帧姿态将线速度转到 global。里程计沿用输入的采集时间，协方差按固定安装关系做一阶传播，不含量尺误差。若换算配置自相矛盾，节点拒绝启动。输入坐标系或姿态无效时跳过该帧。

| 入口 | 默认参考点 | 切换方法 |
|---|---|---|
| [仿真](launch/sim_candidate.launch) | 飞控外壳中心 | `use_fc_center:=false` 恢复相机 IMU |
| [地面融合](launch/fusion_live_rviz.launch)及 [启动脚本](scripts/start_fusion_rviz.sh) | 相机 IMU | `use_fc_center:=true` 选择标称飞控中心 |
| [独立全局点云](launch/ego_global_cloud.launch) | 相机 IMU | 同上，须输入 OpenVINS 原始里程计 |

改变开关后应在新的规划会话内重新选点。地图中心、起点和目标都指向选中的参考点。原来为 IMU 指定的历史目标和双杆试验保留原参考点。启用飞控中心时不要重复平移点云或给速度再做一次全局旋转。实机安装误差与 D1 均未验证，地图格心偏移量不能直接当作可用净空。
