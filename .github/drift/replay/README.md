# Hover Drone V2 · 100 米林地飞行

[观看或下载 43 秒 MP4](flight.mp4?raw=true) · [查看三维模型文件](Hover-Drone-3D.html) · [下载原画视频、离线查看器和 GLB](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50740441752/artifacts/17412352241)

![机身环绕展示和绕行第 4 棵树的动态节选](close-pass.webp)

**上面是节选。** 完整视频开头 6 秒展示机身，随后回放约 118 秒的导航过程。常规路段以 4 倍速播放，绕第 4 棵树时切回原速。第 22 秒左右会停住一秒，便于查看右后桨盘与树干的位置。

视频原画为 1600 × 900，仓库内的版本为 1280 × 720，两版均为 24 帧/秒。下载合并包需登录 GitHub，保留至 2027 年 3 月 11 日。仓库中的动图、静帧、MP4 和单文件三维查看器独立于该压缩包。

## 机身来自哪里

| 前置 OAK-D Pro、双层机架和下置三叶桨 | 机尾的 Jetson 接口、飞控和线束 |
| --- | --- |
| ![机头](airframe-front.jpg) | ![机尾](airframe-rear.jpg) |

按 [model.sdf](https://github.com/Xiaoxiao520zeng/Hover-Drone/blob/2fddd0deec8c012df4d3ef2f6405633a596b5a8b/drone/code/gazebo/models/hover_drone_no_arm/model.sdf) 给出的位姿装配仓库里已有的 [5 份 COLLADA 网格](https://github.com/Xiaoxiao520zeng/Hover-Drone/tree/2fddd0deec8c012df4d3ef2f6405633a596b5a8b/drone/code/gazebo/models/hover_drone_no_arm/meshes)。两种桨叶各用两次，装配后共 7 个外观部件组、181,745 个三角面。模型保留原始尺寸和安装位置。电机对角轴距 255.0 mm，按初始桨叶角度计算的外廓为 323.48 × 332.32 × 187.42 mm。

这是[仓库中的无机械臂版](https://github.com/Xiaoxiao520zeng/Hover-Drone/blob/2fddd0deec8c012df4d3ef2f6405633a596b5a8b/drone/code/gazebo/README.md)，不含机械臂、夹具和对应线束。部分电子设备和接插件在仓库中就是简化外形。视频里的桨叶转速只为示意。

[机身与设备大图](airframe.jpg)

## 飞行判定用了哪些部分

| 机身上叠加碰撞体 | 从上方看桨盘扫掠范围 |
| --- | --- |
| ![机身叠加碰撞体](collision-overlay.jpg) | ![俯视 30 个碰撞体](collision-plan.jpg) |

V2 飞行时，ArduCopter SITL 使用 2 kg 质量及简化惯量。与树干的净距由模型中的 30 个碰撞体估算。青色表示机身和设备的 26 个近似几何体，橙色表示 4 个桨盘扫过的整圈空间。细小线缆和紧固件不会逐件参与判断。详细外观只用于事后可视化。

要自己转动机身，请将 [Hover-Drone-3D.html](Hover-Drone-3D.html) 用 GitHub 文件页的下载按钮保存，再用支持 WebGL 2 和 DecompressionStream 的浏览器打开。拖动旋转，滚轮或双指缩放。也可以用机头、机尾、俯视按钮，切换外观与碰撞体。这份文件只显示静态模型，无需联网、连接设备或启动仿真。合并包中的 GLB 以米为单位，Y 轴向上。

## 飞行回放如何生成

![导航中的外部视角、机载左目重建和局部俯视图](forest-flight.jpg)

选择了[云端复测记录](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50713920418/job/156490681346)中净距最小的那架次，使用 [V2 修复版](https://github.com/Xiaoxiao520zeng/Hover-Drone/commit/2fddd0deec8c012df4d3ef2f6405633a596b5a8b)，相机模式 raw、配置 batch2、种子 23。飞行期间未录制外部视频。回放从 `reference.csv` 和 `truth.csv` 读取 100 Hz 的仿真参考位置和姿态四元数，按飞控盒中心对齐机体，使用同一架次的障碍物坐标。跟拍相机、灯光和颜色为后期添加，青线标记实际轨迹。

把原始起始位姿按飞控中心配准后，机体最低点会在虚拟地面下约 7.4 cm。回放保留原坐标，展示完整导航段，省略了起降。开场模型按自身基准单独展示，未用来验证地面接触。

![导航开始后 50.80 秒的最近通过点](closest-pass.jpg)

导航开始后 **50.80 秒**，右后桨盘经过第 4 棵树，记录的保守净距下界为 **43.01 cm**。这次导航用时 **117.91 秒**，绕过 8 棵挡路树，终点水平偏差为 **6.35 cm**。这些数值仅描述该次仿真。

## OpenVINS 的相机画面

![绕过第四棵树时的四个左目采集时刻](left-eye.jpg)

从左到右、从上到下为导航第 47.80、49.30、50.00 和 50.80 秒附近的左目图。原仿真用带灰度纹理的方柱代表树干。这里按 20 Hz 的原始采集时间戳、对应机体姿态、原 [nav.py](https://github.com/Xiaoxiao520zeng/Hover-Drone/blob/2fddd0deec8c012df4d3ef2f6405633a596b5a8b/drone/code/jetson-openvins-ego/sim/forest100/nav.py) 成像函数和该架次仿真相机参数重建。没有保存逐帧原视频。

[8 架次定位与避障统计](../README.md) · [云端视频生成](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50739249445) · [三维装配和离线浏览器测试](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50739716789) · [GLB 校验和两版视频逐帧解码](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50740441752)
