# 无 GPS 纹理墙仿真

无人机组维护，负责人见[团队分工](../../../../../docs/team.md)。在 Jetson 本机用 ArduCopter SITL 驱动虚拟机体，给 OpenVINS 和 EGO 提供合成双目、IMU 和深度。程序只启动软件飞控和本机 ROS，不连接真实 X25 EVO、相机或机械臂。SITL 参数仅适用于本测试。

## 准备

从[Jetson 子项目](../../README.md)的根目录 `drone/code/jetson-openvins-ego` 执行以下命令。先按该页构建两个工作空间，在本机准备有效的 `config/openvins/kalibr_imucam_chain.yaml`。相机模板中的字母占位符不能直接用于仿真。请保留仓库中的[无臂机身 SDF](../../../gazebo/models/hover_drone_no_arm/model.sdf) 和相对路径。仿真使用 ArduPilot 内置动力学，无需启动 Gazebo。

测试环境为 Linux、ROS Noetic、Python 3.8、NumPy、SciPy、OpenCV 和 PyYAML。绘图还需 Matplotlib 和 Noto Sans CJK 字体。运行时关闭 Python 用户级包搜索，请确认加载 ROS 的 Python 环境能导入上述包。

软件飞控基于 [ArduPilot 4.6.3 源码](https://github.com/ArduPilot/ardupilot/tree/92b0cd788ec29406f26c6f9c31d5ceedbd1cc538)。本目录 copter.parm 由该版本的 Tools/autotest/default_params/copter.parm 调整机型与定位来源而来，参见[上游许可](https://github.com/ArduPilot/ardupilot/blob/92b0cd788ec29406f26c6f9c31d5ceedbd1cc538/COPYING.txt)。在本机准备该版本及子模块和构建依赖。将 AP 指向源码目录，生成仅在本地使用的两份文件。

```bash
export AP=/path/to/ardupilot
export SITL_DIR="$PWD/dependencies/arducopter-sitl"
mkdir -p "$SITL_DIR"
(
  cd "$AP" &&
  python3 -B waf configure --board sitl --no-submodule-update --disable-tests &&
  python3 -B waf copter
)
cp "$AP/build/sitl/bin/arducopter" "$SITL_DIR/arducopter"
mav="$AP/modules/mavlink"
python3 -B "$mav/pymavlink/tools/mavgen.py" --lang=Python3 --wire-protocol=2.0 \
  --no-validate -o "$SITL_DIR/sitl_mav.py" "$mav/message_definitions/v1.0/ardupilotmega.xml"
```

## 运行

每次只运行一个实例。软件飞控的 JSON 回传使用本机 UDP 9012，其他 ROS 和 MAVLink 入口使用独立端口。已有实例占用 9012 时脚本会退出。

```bash
bash sim/hover_sitl/run.sh hover
bash sim/hover_sitl/run.sh wall
bash sim/hover_sitl/series.sh 23 71
python3 -sB sim/hover_sitl/check_interrupt.py
```

单轮第一行打印结果目录。运行 `python3 -sB sim/hover_sitl/report.py 结果目录` 统计完成的试验，绕墙成功后可用 `plot.py` 绘图。批量命令在 `output/hover_sitl/` 创建每轮目录及汇总目录，生成 results.json、对照明细.csv 和 comparison.png。任一轮失败会保留记录并停止汇总。日志、CSV、飞控状态和图均留在板端。

| PROFILE | 外部定位输入 |
|---|---|
| ideal | 双目 20 Hz，IMU 100 Hz，无额外延迟、噪声和偏置 |
| batch2（默认） | IMU 约 79.15 Hz，每 2 条合发，模拟 IMU 噪声、偏置和传输延迟 |
| batch5 | 与 batch2 同源的噪声，每 5 条合发，使用对应的延迟分布 |
| noise | 100 Hz，加入随机噪声 |
| batch2_nobias | 和 batch2 相同，去掉静止重力缺口的等效偏置 |

例如 `PROFILE=batch5 SEED=71 bash sim/hover_sitl/run.sh wall`。深度 10 Hz。带延迟组的图像到达延迟约 34 ms，IMU 第一轴的 +0.27 m/s² 仅为单姿态重力缺口的等效假设。采集时间戳与到达时间分开保存。模型未覆盖机械臂、桨叶振动或真实光照变化。

## 数据流与边界

- 使用 2 kg 均匀长方体包络近似惯量及重心。初始相机 IMU 为世界原点，前左上为正。默认 CAMERA_PATH=matched 按平滑速度积分合成图像，raw 组用物理位置。碰撞检查和误差评估始终使用物理位置。墙在前方 2.4 m，宽 1.5 m，目标为 (4.6, 0, 1) m。
- 仿真副本覆盖两项启动静止判定，使地面产生里程计。OpenVINS 输出经飞控中心换算后，/candidate/odom_fc 同时给规划和软件飞控提供反馈。飞控采用视觉水平位置、三轴速度、模拟气压计和罗盘。两路 GPS 均关闭，仅设置固定地理原点。检查 verification.json 中的参数回读和外部定位状态。
- 跟随器读取 /candidate/bspline，按 20 Hz 发送速度。LEAD_S 默认 0.5 秒，仅预读当前样条的水平速度。超过 80 ms 不再预测位置，里程计超过 160 ms 或点云超过 350 ms 会结束跟随。启动前若缺少时间对应的 TF，早期点云可能被丢弃。发目标前需有新鲜定位及有效点云。
- supervise.py 记录中断信号和进程退出顺序。正常中断时先结束本轮仿真飞行，再关闭 roslaunch 和 roscore。主动 SIGTERM 测试应记录中断并返回 143，测试脚本校验子进程状态。events.jsonl 可用于排查。强制杀进程和节点单独崩溃仍可能造成中断。

板端开发版本曾用种子 23 和 71 各跑三组。六轮均完成绕墙和降落，另做了主动中断验证。每组样本有限，结论只适用于合成场景，未验证实机飞行。
