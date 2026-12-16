# Hover-Drone 无机械臂机身 · Gazebo

无人机组维护的双层四旋翼静态模型。用它在环境中摆放机体、核对朝向和估算空间占用。模型使用 SDFormat 1.9 与本地 COLLADA 网格，无需下载在线模型或安装 ROS。

| 机头方向 | 机尾方向 |
| --- | --- |
| ![前置相机与下置桨](preview/front.png) | ![飞控、以太网与朝后的 USB 接口](preview/aft.png) |

两图来自 Gazebo Sim 7.9 的外部观察相机。模型本身不发布图像，也没有电机动力学、飞控插件或可动关节，不能直接用于飞行仿真。

## 预览

从仓库根目录在 Ubuntu 或 WSL 的 Bash 中执行。

```bash
cd drone/code/gazebo
export GZ_SIM_RESOURCE_PATH="$PWD/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim -r worlds/preview.sdf
```

WSL 如遇渲染窗口崩溃，可尝试在同一终端运行 `LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe gz sim -r worlds/preview.sdf`。本次无界面相机检查使用了该软件渲染方式。

## 放进已有环境

1. 保持 [models/hover_drone_no_arm/](models/hover_drone_no_arm/) 目录完整。使用上面的环境变量，或将整个模型目录复制到已有的 Gazebo 模型搜索目录。搜索路径要指向 `hover_drone_no_arm` 的**父目录**，详见 [Gazebo 资源查找说明](https://gazebosim.org/api/sim/7/resources.html)。
2. 在已有场景的 `<world>` 内加入以下内容，按需调整 `pose`。随后从设置过路径的终端启动该场景。

```xml
<include>
  <uri>model://hover_drone_no_arm</uri>
  <pose>0 0 0 0 0 0</pose>
</include>
```

`pose` 依次为 x、y、z（米）和横滚、俯仰、偏航（弧度）。原点位于四个电机轴端最低点所在平面的中心。地面在 z = 0 时，示例位姿使轴端刚好触地。机头与镜头朝 +X，机体左侧为 +Y，上方为 +Z。网格已换算为米，无需额外缩放。

## 模型范围与尺寸

- [model.sdf](models/hover_drone_no_arm/model.sdf) 包含一个静态 `base_link`。机架来自项目的两层板件装配，保留 X25 EVO、前置 OAK-D Pro、立装 Jetson Orin NX、电池、PMU、四合一电调、分电件、线束及四副下置三叶桨。Jetson 的 USB 接口朝机尾，飞控与机载电脑之间的以太网线为绿色。没有机械臂、夹具、专用托架或执行线束。
- [网格](models/hover_drone_no_arm/meshes/) 分为机架及电机、设备、线束和两种桨叶。设备外形为简化示意，一分二转接件按照片比例估算。若要调节单副桨的静止角度，可修改对应 `prop_*` 视觉项的偏航角。
- 按当前桨叶姿态，外形沿 X、Y、Z 约为 **323.5 × 332.3 × 187.4 mm**。单桨直径约 152.4 mm，四个电机轴心位于 x、y 各 ±90.156 mm 的位置。
- 碰撞几何由盒体和圆柱近似。每个 `sweep_*` 圆柱覆盖整副桨的旋转范围，四桨合计的水平占用约 **332.7 × 332.7 mm**。即使画面中桨叶静止，桨叶之间的空隙也会参与碰撞。细线、开孔和紧固件未逐一建模，碰撞结果只适合粗略检查。

## 无界面验证

在上述 Gazebo 目录和同一终端运行。

```bash
gz sdf -k models/hover_drone_no_arm/model.sdf
SDF_PATH="$PWD/models${SDF_PATH:+:$SDF_PATH}" gz sdf -k worlds/preview.sdf
gz sim -s -r --iterations 100 worlds/preview.sdf
```

本版本在 Ubuntu 22.04（WSL）、Gazebo Sim 7.9.0、libsdformat 13.9.0 上通过两份 SDF 校验和 100 步服务端加载。五个 DAE 均通过 Gazebo 网格读取检查。尺寸来自模型，未以实机校核质量、惯量或飞行性能。
