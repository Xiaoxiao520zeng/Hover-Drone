# V2 林地飞行回放

此处使用[已复测的 V2 代码](https://github.com/Xiaoxiao520zeng/Hover-Drone/commit/2fddd0deec8c012df4d3ef2f6405633a596b5a8b)和[原始闭环飞行记录](https://github.com/Xiaoxiao520zeng/Hover-Drone/actions/runs/50713920418/job/156490681346)。选用 raw、batch2、种子 23，它是 8 架次中净距最小的一次。

## 仓库中的无人机

| 机头和下置三叶桨 | 机尾和设备走线 |
| --- | --- |
| ![机头](airframe-front.jpg) | ![机尾](airframe-rear.jpg) |

直接按照 [model.sdf](https://github.com/Xiaoxiao520zeng/Hover-Drone/blob/2fddd0deec8c012df4d3ef2f6405633a596b5a8b/drone/code/gazebo/models/hover_drone_no_arm/model.sdf) 装配五份 COLLADA 网格。两类桨叶分别实例化两次，共 7 个视觉部件组、181,745 个三角面。未改动顶点、装配角度或缩放。对角电机轴距为 255.0 mm。按仓库中螺旋桨初始角度，外廓为 323.48 × 332.32 × 187.42 mm。

原仓库的无机械臂版模型已有简化的设备外形。仿真在判断净距时使用 30 个盒体和圆柱碰撞体，包括 4 个整圈桨盘。软件飞控按 2 kg 质量和包络惯量运行。三维外观由本次回放器加载，未参与传感器生成、避障或碰撞判定。

## 飞行与相机

![第四棵树附近的机身跟拍](sweep-view.jpg)

以真实位置成像的这一架次中，回放器从 `reference.csv` 和 `truth.csv` 读取模拟飞控中心和姿态四元数。世界坐标与模型原点通过飞控碰撞盒中心配准。橙色条带和青色轨迹是观察标记。外部画面的材质、光照与跟拍镜头用于展示。

![绕过第四棵树前后的左目图像](left-eye.jpg)

上图从左至右、从上至下依次为导航开始后 47.80、49.30、50.00 和 50.80 秒附近最新一帧左目图。按 20 Hz 采集戳、原 `nav.py` 渲染函数与虚拟相机配置重建。实际用于定位的场景是带灰度纹理的方柱和地面。未留存原逐帧视频。

导航开始后 50.80 秒，右后桨盘与树干的保守净距下界为 43.01 cm。整个导航段持续约 117.9 秒，绕过 8 棵挡路树，实际终点水平偏差为 6.35 cm。

[查看 8 架次定位与避障统计](../README.md)
