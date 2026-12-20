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
# Pace both hardware profiles identically. No changes to sensor timestamps, controller or thresholds.
echo "Body model: $CLOUD_HULL. Repository default pacing (speedup 5)."
failures=0
export CLOUD_HULL="${CLOUD_HULL:-extended}"
for spec in hover:ideal:23 wall:ideal:23 wall:batch2:23 wall:batch2:71 wall:batch5:23 wall:batch2:23:raw; do
    IFS=: read -r scenario profile seed camera <<< "$spec"
    export CAMERA_PATH="${camera:-matched}"
    echo "=== $spec ==="
    status=0
    SEED=$seed PROFILE=$profile timeout -k 70s 205s bash sim/hover_sitl/run.sh "$scenario" || status=$?
    result=$(ls -td output/hover_sitl/"$scenario-$profile-$seed-"* | head -1)
    if [[ "$CAMERA_PATH" == raw ]]; then
        mv "$result" "$result-raw"
        result="$result-raw"
    fi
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
# Process failures still fail this job. The separate accuracy screen is recorded in review.json.
exit "$failures"
