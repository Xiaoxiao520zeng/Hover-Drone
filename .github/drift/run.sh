#!/bin/bash
set -eo pipefail
cd drone/code/jetson-openvins-ego
trap 'if test -d output/forest100; then chmod -R a+rX output/forest100; fi' EXIT
work=/ws/.github/drift
sha256sum sim/forest100/*.{py,sh} >/tmp/source.sha256
for archive in /ws/.built/*.tar; do tar xf "$archive"; done
python3 /ws/.github/hover-check/rig.py
source /opt/ros/noetic/setup.bash
source openvins_ws/devel_opencv42/setup.bash --extend
source ego_ws/devel_opencv42/setup.bash --extend
for p in ov_msckf ego_planner waypoint_generator; do rospack find "$p"; done
export SITL_DIR="$PWD/dependencies/arducopter-sitl" PROFILE="${PROFILE:-batch2}" SEED="${SEED:-23}"
sha256sum --check "$SITL_DIR/liftoff-patch.sha256"
sha256sum --check /tmp/source.sha256
echo 'ef985b68659891ecd5b39ca6bb6fc6a3120c5df12d3fdb2c0ffbf5b6aff77c41  dependencies/arducopter-sitl/arducopter' | sha256sum -c
(cd sim/forest100 && bash -n run.sh && python3 -B -W error::RuntimeWarning -m unittest -v test_plane_flow)
case "$CASE" in
    release) ;;
    cutoff) python3 "$work/cutoff.py" inject ;;
    baseline) export FOREST_ODOM=openvins ;;
    *) exit 2;;
esac
status=0
timeout -k 70s 1000s bash sim/forest100/run.sh forest || status=$?
result=$(find output/forest100 -mindepth 1 -maxdepth 1 -type d -name 'forest-*' -print -quit)
test -n "$result"
sha256sum "$SITL_DIR/arducopter" > "$result/binary.sha256"
cp "$SITL_DIR/liftoff-patch.sha256" "$result/"
cp /tmp/source.sha256 "$result/"
cp config/openvins/{estimator_config,kalibr_imu_chain}.yaml "$result/"
if test -e "$result/observer.log"; then head -12 "$result/observer.log"; tail -6 "$result/observer.log"; fi
if [[ $status != 0 ]]; then
    tail -20 "$result/launch.log" || true
    tail -10 "$result/sitl.log" || true
fi
cat "$result/geometry.json" "$result/verification.json" || true
python3 sim/forest100/evaluate.py "$result"
cat "$result/进度.csv" "$result/逐树净距.csv"
if [[ "$CASE" == cutoff ]]; then
    python3 "$work/cutoff.py" verify "$result" "$status"
    exit 0
fi
sha256sum --check /tmp/source.sha256
python3 /ws/.github/hover-check/audit-forest.py "$result"
if [[ "$CASE" == release ]]; then
    if grep -Eq 'Traceback|\[ERROR\]|RuntimeWarning' "$result/observer.log"; then exit 1; fi
    python3 "$work/flight-report.py" "$result" --strict
else
    python3 "$work/flight-report.py" "$result"
fi
exit "$status"
