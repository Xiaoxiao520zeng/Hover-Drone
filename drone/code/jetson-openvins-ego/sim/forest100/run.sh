#!/usr/bin/env bash
# 独立仿真。仅加载候选目录现有工作空间，不启动相机、硬件飞控、录包或 RViz。
set -e
here="$(cd "$(dirname "$0")" && pwd)"
cd "$here/../.."
case "${1:-}" in forest) ;; *) echo '使用 bash run.sh forest'; exit 2;; esac
export CONTROL_MODE=both
export FOREST_ODOM="${FOREST_ODOM:-assisted}"
case "$FOREST_ODOM" in assisted|openvins) ;; *) echo 'FOREST_ODOM 仅支持 assisted / openvins'; exit 2;; esac
export PROFILE="${PROFILE:-batch2}" SEED="${SEED:-23}"
case "$PROFILE" in ideal|batch2|batch5|noise|batch2_nobias|rate79|noise79) ;; *) exit 2;; esac
[[ "$SEED" =~ ^[0-9]+$ ]] || exit 2
export CAMERA_PATH="${CAMERA_PATH:-matched}" LEAD_S="${LEAD_S:-0.5}"
case "$CAMERA_PATH" in raw|matched) ;; *) exit 2;; esac
case "$LEAD_S" in 0|0.25|0.4|0.5) ;; *) exit 2;; esac
# 仅从已准备好的本机仿真目录加载依赖。所有输出放在 Git 已忽略的目录中。
export SITL_DIR="${SITL_DIR:-$PWD/dependencies/arducopter-sitl}"
[[ "$SITL_DIR" = /* ]] || { echo "SITL_DIR 需要绝对路径" >&2; exit 2; }
for file in "$SITL_DIR/arducopter" "$SITL_DIR/sitl_mav.py" config/openvins/kalibr_imucam_chain.yaml ../gazebo/models/hover_drone_no_arm/model.sdf; do
  [[ -s "$file" ]] || { echo "请按仿真说明准备 $file" >&2; exit 2; }
done
[[ -x "$SITL_DIR/arducopter" ]] || { echo "软件飞控文件不可执行" >&2; exit 2; }
mkdir -p "$PWD/output/forest100"
SIMDIR="$(mktemp -d "$PWD/output/forest100/$1-$PROFILE-$SEED-XXXXXX")"
export SIMDIR
echo "$SIMDIR"
exec > >(tee "$SIMDIR/run.log") 2>&1
export PYTHONPATH="$SITL_DIR:${PYTHONPATH:-}"
ulimit -c 0
test -d "$SIMDIR" || exit 1
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
source /opt/ros/noetic/setup.bash && source openvins_ws/devel_opencv42/setup.bash --extend && source ego_ws/devel_opencv42/setup.bash --extend || exit 1
export ROS_IP=127.0.0.1 ROS_HOME="$SIMDIR/ros" ROS_LOG_DIR="$SIMDIR/ros/log"
unset ROS_HOSTNAME
mkdir -p "$ROS_LOG_DIR"
ulimit -c 0
port=$(python3 -B -c 'import socket;s=socket.socket();s.bind(("127.0.0.1",0));print(s.getsockname()[1])')
export ROS_MASTER_URI=http://127.0.0.1:$port
# 仅给本次独立仿真覆盖静止判定，实机文件保持不变。
sed -e 's|$(dirname)|'"$PWD"'/launch|g' -e '/<param name="config_path"/a\    <param name="zupt_max_disparity" value="0.0" type="double"/><param name="zupt_chi2_multipler" value="0.0" type="double"/>' launch/openvins_oak.launch > "$SIMDIR/vio.launch"
sed -e 's|$(dirname)/openvins_oak.launch|'"$SIMDIR"'/vio.launch|g' -e 's|$(dirname)|'"$PWD"'/launch|g' launch/sim_candidate.launch > "$SIMDIR/sim.launch"
# 只在隔离的 ROS master 覆盖固定网格尺寸，保留分辨率和膨胀。
sed -i '/^<\/launch>/i\  <param name="/candidate_ego/grid_map/map_size_x" value="224.0" type="double"/>\n  <param name="/candidate_ego/grid_map/map_size_y" value="24.0" type="double"/>' "$SIMDIR/sim.launch"
# 在独立仿真的临时启动文件中切换里程计。点云 TF 和规划必须使用同一坐标系。
if [[ "$FOREST_ODOM" == assisted ]]; then
  sed -i '/name="publish_global_to_imu_tf"/s/value="true"/value="false"/' "$SIMDIR/vio.launch"
  sed -i '/<include file=".*\/ego_global_cloud.launch">/a\      <arg name="odom_topic" value="/forest/odomimu"/>' "$SIMDIR/sim.launch"
  grep -q 'name="publish_global_to_imu_tf" value="false"' "$SIMDIR/vio.launch"
  grep -q 'name="odom_topic" value="/forest/odomimu"' "$SIMDIR/sim.launch"
fi
echo "FOREST_ODOM=$FOREST_ODOM"
# exec 保留入口 PID，信号由同一进程记录并协调退出。
exec python3 -B -u "$here/supervise.py" "$port" "$1"
