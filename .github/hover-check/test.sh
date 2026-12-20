#!/bin/bash
set -eo pipefail
cd drone/code/jetson-openvins-ego
# The simulation creates private mktemp directories as root inside Docker.
# Make only the generated, synthetic evidence readable by the hosted artifact uploader.
trap 'if test -d output/hover_sitl; then chmod -R a+rX output/hover_sitl; fi' EXIT
for archive in /ws/.built/*.tar; do tar xf "$archive"; done
python3 /ws/.github/hover-check/rig.py
source /opt/ros/noetic/setup.bash
source openvins_ws/devel_opencv42/setup.bash --extend
source ego_ws/devel_opencv42/setup.bash --extend
for p in ov_msckf ego_planner waypoint_generator; do rospack find "$p"; done
# The workspace is a disposable copy. Only the simulated body changes.
printf '\n' >> sim/hover_sitl/geometry.py
cat /ws/.github/hover-check/extended.py >> sim/hover_sitl/geometry.py
export CLOUD_HULL="${CLOUD_HULL:-extended}"
outdir="$PWD/output/hover_sitl"
failures=0
mkdir -p "$outdir"
# Same ROS nodes, IMU model, camera intrinsics, timestamps and speedup on both sides.
for spec in original:wall:batch2:23:raw fixed:wall:batch2:23:raw fixed:wall:batch2:71:raw fixed:wall:ideal:23:raw fixed:wall:batch5:23:raw fixed:wall:batch2:23:matched fixed:hover:ideal:23:raw; do
    IFS=: read -r model scenario profile seed camera <<< "$spec"
    export CAMERA_PATH="$camera"
    export SITL_DIR="$PWD/dependencies/arducopter-sitl"
    if [[ "$model" == original ]]; then SITL_DIR="$PWD/dependencies/arducopter-control"; fi
    echo "=== $spec ==="
    status=0
    SEED=$seed PROFILE=$profile timeout -k 70s 205s bash sim/hover_sitl/run.sh "$scenario" || status=$?
    result=$(find "$outdir" -mindepth 1 -maxdepth 1 -type d -name "$scenario-$profile-$seed-??????" -print -quit)
    test -n "$result"
    mv "$result" "$result-$model-$camera"
    result="$result-$model-$camera"
    sha256sum "$SITL_DIR/arducopter" > "$result/binary.sha256"
    if [[ "$model" == fixed ]]; then cp "$SITL_DIR/liftoff-patch.sha256" "$result/"; fi
    cat "$result/verification.json" || true
    if [[ $status == 0 ]] && python3 sim/hover_sitl/report.py "$result"; then
        echo "COMPLETE $spec"
    else
        echo "FAILED $spec exit $status"
        tail -45 "$result/launch.log" || true
        tail -20 "$result/sitl.log" || true
        failures=$((failures+1))
        if [[ ! -s "$result/truth.csv" ]]; then break; fi
    fi
done
python3 /ws/.github/hover-check/review.py output/hover_sitl
python3 /ws/.github/hover-check/check_liftoff.py output/hover_sitl
exit "$failures"
