"""Offline geometry and interface checks. No device access, no flight commands."""
import csv
import math
import sys
from pathlib import Path
import yaml
root = Path("drone/code/jetson-openvins-ego")
sys.path.insert(0, str(root / "sim/hover_sitl"))
import geometry as g

cfg = yaml.safe_load((root / "config/airframe_geometry.yaml").read_text())
axes = [g.poses[i, :2] for i, name in enumerate(g.names) if name.startswith("sweep_")]
d = sorted(math.dist(a, b) * 1000 for i, a in enumerate(axes) for b in axes[i+1:])
print("SDF motor distances mm", d)
assert len(d) == 6 and max(abs(a-b) for a,b in zip(d, [180]*4 + [255]*2)) < 1
print("Configured extents m", cfg["extents_m"])
r17 = Path("01_网页与计算/R17/WholeDrone")
with (r17 / "02_尺寸/全部130组尺寸.csv").open(encoding="utf-8-sig") as f:
    parts = [row for row in csv.reader(f) if "微动" in "".join(row) or "触板" in "".join(row)]
assert parts
for row in parts:
    print(row)
with open("drone/design/wiring.csv", encoding="utf-8-sig") as f:
    wiring = [r for r in csv.reader(f) if r[0].startswith("SW-")]
assert [r[0] for r in wiring] == ["SW-COM", "SW-NO", "SW-USB"]
for r in wiring:
    print(r[:9])

# Hypothetical single NO contact. 15 ms debounce, 20 ms USB report period.
# A wire break and an unpressed NO contact give the same high input.
def sample(closed):
    stable = previous = closed(0)
    changed = 0
    levels = []
    for t in range(1, 161):
        state = closed(t)
        if state != previous:
            previous, changed = state, t
        if t - changed >= 15:
            stable = state
        if t % 20 == 0:
            levels.append(int(stable))
    return levels

cases = {"idle":lambda t:False, "short":lambda t:25<=t<35,
         "bounce":lambda t:t in (21,23) or 26<=t<100,
         "stuck_closed":lambda t:True, "broken_NO":lambda t:False}
signals = {k: sample(v) for k,v in cases.items()}
print("Illustrative switch reports every 20 ms:", signals)
assert signals["short"] == signals["idle"] == signals["broken_NO"] == [0]*8
assert signals["bounce"] == [0,0,1,1,1,0,0,0]
assert signals["stuck_closed"] == [1]*8
print("Electrical model only. Does not establish switch travel, wiring or lock.")
