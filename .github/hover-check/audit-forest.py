"""Read-only audit at the command time. Never import the candidate's estimator or evaluator."""
import json
import os
from pathlib import Path
import sys
import numpy as np


def inspect(folder):
    def table(name):
        return np.loadtxt(folder/(name+'.csv'), delimiter=',', ndmin=2)

    def meta(name):
        return json.loads((folder/(name+'.json')).read_text())

    def yaw(w, x, y, z):
        return np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z))

    truth = np.genfromtxt(folder/'truth.csv', names=True, dtype=None, encoding='utf8', delimiter=',')
    t = truth['t'] - float((folder/'time_origin.txt').read_text())
    assert np.all(np.diff(t) > 0)
    xyz = np.column_stack([truth[k] for k in ('x','y','z')])
    # Start at the pre-arm physical FC origin, with no fitted yaw or scale.
    origin = int(np.argmin(abs(t)))
    assert abs(t[origin]) < 1.e-6 and truth['armed'][origin]==0
    xyz = xyz - xyz[origin]
    tr = truth['phase'] == 'track'
    fc, cmd, ctrl = map(table, ['fc','commands','controls'])
    start, x0, y0, tx, ty, tz = np.loadtxt(folder/'mission.txt')
    assert np.allclose([tx-x0, ty-y0, tz], [100,0,1], rtol=0, atol=1e-6)
    assert np.all(np.diff(cmd[:,0]) > 0) and np.allclose(cmd[:,0], ctrl[:,0])
    assert np.all(np.diff(fc[:,0]) > 0)
    assert abs(t[tr][-1] - cmd[-1,0]) < .011
    # This predicts the controller's decision, using the actual values it logged.
    predicted_distance = np.hypot(cmd[:,5] - tx, cmd[:,6] - ty)
    control_dist = np.hypot(predicted_distance, ctrl[:,1] - tz)
    true_distance = np.hypot(xyz[:,0] - 100, xyz[:,1])
    at_cmd = np.array([np.interp(cmd[-1,0], t, v) for v in xyz.T])
    goal = float(np.hypot(at_cmd[0]-100, at_cmd[1]))
    # Check VIO against the physical FC, sampling the latter at VIO timestamps.
    f = fc[(fc[:,0] >= start) & (fc[:,0] <= cmd[-1,0])]
    x, y, z = [np.interp(f[:,0], t, v) for v in xyz.T]
    ex, ey, ez = f[:,1]-x0-x, f[:,2]-y0-y, f[:,3]-fc[:50,3].mean()-z
    # Apply only the recorded yaw difference to physical displacements.
    # This is an offline consistency check, never a control input or a causal proof.
    actual_yaw = -np.unwrap(yaw(*[truth[q] for q in ('qw','qx','qy','qz')]))
    est_yaw = np.unwrap(yaw(f[:,11], f[:,8], f[:,9], f[:,10]))
    delta = est_yaw - np.interp(f[:,0], t, actual_yaw)
    angle = .5*(delta[:-1]+delta[1:])
    yaw_dy = np.cumsum(np.sin(angle)*np.diff(x)+(np.cos(angle)-1)*np.diff(y))
    drift_y = ey[1:]-ey[0]
    def rms(a):
        return float(np.sqrt(np.mean(a*a)))
    m = meta('metrics')
    settings = meta('verification')
    assert settings['gps_max_fix']==0 and all(settings['params'][key]==0 for key in ['GPS1_TYPE','GPS2_TYPE'])
    assert all(settings['params'][key]==1 for key in ['SIM_GPS_DISABLE','SIM_GPS2_DISABLE'])
    assert truth['armed'][-1]==0 and m['reason']=='goal'
    assert np.min(truth['gap']) > 0
    assert abs(goal - m['true_goal_xy_error_m']) < .002, (at_cmd, m['truth_xyz_m'])
    assert abs(rms(xyz[tr,2]-tz) - m['height_rmse_m']) < .002
    report = dict(camera=meta('geometry')['camera'], profile=m['profile'], seed=m['seed'],
        binary=(folder/'binary.sha256').read_text().split()[0],
        controller_goal_xy_m=float(predicted_distance[-1]), controller_goal_3d_m=float(control_dist[-1]),
        actual_goal_xy_m=goal, inside_18cm_xy=bool(goal<=.18), closest_xy_m=float(true_distance[tr].min()),
        actual_xyz_m=at_cmd.tolist(), true_height_rmse_m=rms(xyz[tr,2]-tz),
        vio_relative_xy_rmse_m=rms(np.hypot(ex,ey)), vio_relative_z_rmse_m=rms(ez),
        first_last_y_drift_m=float(drift_y[-1]), yaw_integrated_y_m=float(yaw_dy[-1]),
        yaw_model_residual_rmse_m=rms(drift_y-yaw_dy),
        min_sampled_tree_gap_m=float(np.min(truth['gap'])), num_track_samples=int(tr.sum()),
        odom_age_max_s=float(cmd[:,-2].max()), cloud_age_max_s=float(cmd[:,-1].max()))
    print('INDEPENDENT ' + json.dumps(report, allow_nan=False))
    note = 'within' if report['inside_18cm_xy'] else 'outside'
    message = (f"**{report['camera']} · {m['profile']} · seed {m['seed']}** — "
               f"estimated horizontal gap {predicted_distance[-1]:.3f} m, "
               f"measured gap {goal:.3f} m ({note} 18 cm), "
               f"closest approach {report['closest_xy_m']:.3f} m. "
               f"Physical height RMSE {report['true_height_rmse_m']:.3f} m.")
    print(message)
    if os.getenv('GITHUB_STEP_SUMMARY'):
        with open(os.environ['GITHUB_STEP_SUMMARY'],'a') as dest:
            print(message+'\n',file=dest)


if __name__=='__main__':
    assert len(sys.argv)>1
    for name in sys.argv[1:]:
        inspect(Path(name))
