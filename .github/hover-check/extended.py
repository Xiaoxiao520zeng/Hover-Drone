# Executed only inside the temporary Docker workspace, after the SDF has loaded.
# Add one box for the *measured platform* with its arm extended. No arm kinematics.
import os
if os.environ.get("CLOUD_HULL") == "extended":
    import yaml
    config = yaml.safe_load((root.parents[1]/"config/airframe_geometry.yaml").read_text())
    limits = config["extents_m"]
    lo = -np.array([limits["rear"],limits["right"],limits["down"]])
    hi = np.array([limits["front"],limits["left"],limits["up"]])
    names.append("nominal_extended_hull")
    xyz = np.vstack([xyz,(hi+lo)/2])
    half = np.vstack([half,(hi-lo)/2])
    box = np.r_[box,True]
    print("Extra collision hull; update uniform-box inertia at unchanged mass. Extents:",hi-lo)
