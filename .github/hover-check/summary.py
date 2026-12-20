"""Write the results to the hosted runner's summary. No flight computation."""
from pathlib import Path
import json
data=json.loads(Path('drone/code/jetson-openvins-ego/output/hover_sitl/review.json').read_text())
print("### No-GPS takeoff regression")
print("Synthetic stereo calibration, 75 mm baseline. ORIGINAL is the unpatched control. FIXED changes only the SITL ground constraint. RAW uses physical camera positions.")
print("The screen requires no GPS, disarm, hover RMSE ≤ 10 cm, plus for wall runs a clean audit, VIO RMSE ≤ 10 cm, final actual error ≤ 18 cm, sampled clearance ≥ 10 cm, and fresh data.")
print()
print("|Case|Pass|Hover RMSE cm|VIO RMSE cm|Goal error cm|Hull clearance cm|R17 replay cm|Notes|")
print("|---|---|---:|---:|---:|---:|---:|---|")
for row in data:
    def cm(k):return f"{row[k]*100:.2f}" if k in row else "—"
    notes=", ".join(row.get("failed_checks", [])) or row.get("error","")
    print("|"+"|".join([row['case'], str(row['screen_pass']), cm('hover_height_rmse_m'), cm('tracking_rmse_m'),cm('goal_error_m'),cm('nominal_box_gap_m'),cm('r17_replay_gap_m'), notes])+"|")
print()
print("The 376 mm hull and R17 replay are geometric bounds sampled at 100 Hz. R17 geometry is only replayed. Bench and flight performance are unverified.")

p=Path('drone/code/jetson-openvins-ego/output/hover_sitl/liftoff.json')
if p.exists():
    print("\n|Case|Physical–sensor peak discrepancy (mm)|Climb VIO z peak (cm)|Hover RMSE (cm)|")
    print("|---|---:|---:|---:|")
    for r in json.loads(p.read_text()):
        print("|{}|{:.3f}|{:.2f}|{:.2f}|".format(r['case'],1000*r['climb_separation_m'],100*r['climb_vio_z_peak_m'],100*r['hover_rmse_m']))
