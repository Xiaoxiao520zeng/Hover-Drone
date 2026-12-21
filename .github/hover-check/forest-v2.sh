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
status=0
timeout -k 70s 900s bash sim/forest100/run.sh forest || status=$?
result=$(find output/forest100 -mindepth 1 -maxdepth 1 -type d -name 'forest-*' -print -quit)
test -n "$result"
sha256sum "$SITL_DIR/arducopter" > "$result/binary.sha256"
cp "$SITL_DIR/liftoff-patch.sha256" "$result/"
cat "$result/geometry.json" "$result/verification.json" || true
if [[ $status != 0 ]]; then
    tail -30 "$result/launch.log" || true
    tail -25 "$result/sitl.log" || true
fi
python3 sim/forest100/evaluate.py "$result"
cat "$result/进度.csv" "$result/逐树净距.csv"
python3 - "$result" <<'PY'
from pathlib import Path
import sys, json, os
import numpy as np

p = Path(sys.argv[1])
def read(file):
    return json.loads((p / file).read_text())

m = read('metrics.json')
assert read('geometry.json')['camera'] == os.environ['CAMERA_PATH']
assert m['gps_fix'] == 0 and read('verification.json')['external']
assert m['reason'] == 'goal' and m['disarmed']
assert m['min_tree_gap_m'] > 0 and m['passed'] == m['blockers'] > 0
# Check the physical trajectory against the independent velocity integral,
# including takeoff. This does not alter the path used to render raw frames.
ref, sensor = [np.loadtxt(p / (name + '.csv'), delimiter=',') for name in ('reference', 'sensor')]
assert np.allclose(ref[:, 0], sensor[:, 0], rtol=0, atol=1e-6)
truth = np.genfromtxt(p / 'truth.csv', names=True, dtype=None, encoding='utf8', delimiter=',')
climb = truth['phase'][-len(ref):] == 'climb'
assert climb.any()
delta = np.max(np.abs((ref[:, 3] - sensor[:, 3])[climb]))
print('FOREST climb_vertical_separation_m', delta)
assert delta < 0.005
PY
exit "$status"
