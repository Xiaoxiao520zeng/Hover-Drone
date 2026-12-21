#!/bin/bash
set -eo pipefail
cd drone/code/jetson-openvins-ego
# The simulation creates private mktemp directories as root inside Docker.
# Make only the generated, synthetic evidence readable by the hosted artifact uploader.
trap 'if test -d output/forest100; then chmod -R a+rX output/forest100; fi' EXIT
for archive in /ws/.built/*.tar; do tar xf "$archive"; done
python3 /ws/.github/hover-check/rig.py
source /opt/ros/noetic/setup.bash
source openvins_ws/devel_opencv42/setup.bash --extend
source ego_ws/devel_opencv42/setup.bash --extend
for p in ov_msckf ego_planner waypoint_generator; do rospack find "$p"; done
export SITL_DIR="$PWD/dependencies/arducopter-sitl" PROFILE="${PROFILE:-batch2}" SEED="${SEED:-23}"
sha256sum --check "$SITL_DIR/liftoff-patch.sha256"
work=/ws/.github/drift
python3 "$work/setup.py"
if [[ "$MODE" == replay ]]; then
    mapfile -t sources < <(find /ws/record -name 'forest-*' -type d -mindepth 1 -maxdepth 1)
    test "${#sources[@]}" = 1
    export RECORD="${sources[0]}"
    cp "$work/replay.py" sim/forest100/fly.py
fi
status=0
timeout -k 70s 1000s bash sim/forest100/run.sh forest || status=$?
result=$(find output/forest100 -mindepth 1 -maxdepth 1 -type d -name 'forest-*' -print -quit)
test -n "$result"
sha256sum "$SITL_DIR/arducopter" > "$result/binary.sha256"
cp "$SITL_DIR/liftoff-patch.sha256" "$result/"
cp /tmp/state_*.txt "$result/" || true
cp config/openvins/{estimator_config,kalibr_imu_chain}.yaml "$result/"
if [[ -s "$result/state_estimate.txt" ]]; then
    head -2 "$result/state_estimate.txt" | cut -c1-290
    tail -1 "$result/state_estimate.txt" | cut -c1-290
fi
if test -e "$result/observer.log"; then head -20 "$result/observer.log"; tail -10 "$result/observer.log"; fi
if [[ $status != 0 ]]; then
    tail -35 "$result/launch.log" || true
    tail -25 "$result/sitl.log" || true
fi
if [[ "$MODE" == flight ]]; then
    cat "$result/geometry.json" "$result/verification.json" || true
    python3 sim/forest100/evaluate.py "$result"
    cat "$result/进度.csv" "$result/逐树净距.csv"
    python3 /ws/.github/drift/flight-report.py "$result"
    python3 /ws/.github/hover-check/audit-forest.py "$result"
else
    test -s "$result/replay.json"
fi
exit "$status"
