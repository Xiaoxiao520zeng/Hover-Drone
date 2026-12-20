"""Synthetic parallel stereo pair. Simulation only. Never use to configure real hardware."""
from pathlib import Path
import yaml
import numpy as np
dst = Path("config/openvins/kalibr_imucam_chain.yaml")
assert not dst.exists()
doc = dst.with_suffix(".yaml.example").read_text().splitlines()
cams = yaml.safe_load("\n".join(doc[1:]))
geo = yaml.safe_load(Path("config/airframe_geometry.yaml").read_text())["nominal_geometry"]
F = np.array(geo["rotation_fc_from_imu"])
C = np.array([[0,0,1],[-1,0,0],[0,-1,0]])
for i, y in enumerate((0.0375, -0.0375)):
    T = np.eye(4)
    T[:3,:3] = F.T @ C
    T[:3,3] = F.T @ (np.array([0.10525, y, -0.00315]) - geo["imu_in_fc_m"])
    cam = cams["cam%d"%i]
    cam["intrinsics"] = [400.0,400.0,319.5,199.5]
    cam["T_imu_cam"] = T.round(8).tolist()
# OpenCV YAML expects nested flow sequences inside block maps.
lines = ["%YAML:1.0", "# Virtual stereo rig for offline tests only"]
for name, cam in cams.items():
    lines += [name+":", "  T_imu_cam:"]
    for row in cam.pop("T_imu_cam"):
        lines.append("    - "+str(row))
    for key, val in cam.items():
        lines.append("  "+key+": "+str(val))
dst.write_text("\n".join(lines)+"\n")
print(dst.read_text())
