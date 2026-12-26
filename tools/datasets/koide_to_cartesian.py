"""Convert koide3's Livox bags to cam0/data/<ts>.png and lidar0/data/<ts>.pcd,
each bag a view: its first image, and all its scans merged."""
import glob
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import bag  # noqa: E402

src, dst = sys.argv[1], sys.argv[2]
os.makedirs(os.path.join(dst, "cam0", "data"), exist_ok=True)
os.makedirs(os.path.join(dst, "lidar0", "data"), exist_ok=True)


def write_pcd(path, pts):
    pts = pts.astype(np.float32)
    header = (
        "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n"
        "TYPE F F F F\nCOUNT 1 1 1 1\n"
        f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(pts)}\nDATA binary\n")
    with open(path, "wb") as f:
        f.write(header.encode())
        f.write(pts.tobytes())


info = None
for k, d in enumerate(sorted(glob.glob(os.path.join(src, "rosbag2_*")))):
    db = glob.glob(os.path.join(d, "*.db3"))[0]
    ts = (k + 1) * 1000000000
    for _, c in bag.messages(db, "/image"):
        stamp, h, w, enc, step, data = bag.image(c)
        img = np.frombuffer(data, np.uint8).reshape(h, step)[:, :w * 3]
        img = img.reshape(h, w, 3)
        if enc == "rgb8":
            img = img[:, :, ::-1]
        cv2.imwrite(os.path.join(dst, "cam0", "data", f"{ts}.png"), img)
        break
    if info is None:
        for _, c in bag.messages(db, "/camera_info"):
            info = bag.camera_info(c)
            break
    clouds = []
    for _, c in bag.messages(db, "/livox/points"):
        _, fields, pts = bag.pointcloud2(c)
        xyzi = np.stack([pts["x"], pts["y"], pts["z"], pts["intensity"]], 1)
        clouds.append(xyzi[np.abs(xyzi[:, :3]).sum(axis=1) > 0])
    cloud = np.concatenate(clouds)
    write_pcd(os.path.join(dst, "lidar0", "data", f"{ts}.pcd"), cloud)
    print(os.path.basename(d), ts, len(clouds), "scans", len(cloud), "points",
          [f[0] for f in fields])

# The camera, plumb_bob k1 k2 p1 p2 k3 as k1 k2 k3 p1 p2
_, h, w, model, d, k = info
intrinsic = [k[0], k[4], k[2], k[5], d[0], d[1], d[4], d[2], d[3]]

# The guess, koide3's automatic initial guess T_lidar_camera, inverted
t = np.array([0.01329274206061581, -0.055999414521382934, 0.0033183505131586903])
q = [0.002471267432195032, 0.7121558216581672, 0.0030750358632291534, 0.7020103437059168]
x, y, z, qw = q
R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * qw), 2 * (x * z + y * qw)],
              [2 * (x * y + z * qw), 1 - 2 * (x * x + z * z), 2 * (y * z - x * qw)],
              [2 * (x * z - y * qw), 2 * (y * z + x * qw), 1 - 2 * (x * x + y * y)]])
R_CL, t_CL = R.T, -R.T @ t
qw = np.sqrt(1 + np.trace(R_CL)) / 2
qx = (R_CL[2, 1] - R_CL[1, 2]) / (4 * qw)
qy = (R_CL[0, 2] - R_CL[2, 0]) / (4 * qw)
qz = (R_CL[1, 0] - R_CL[0, 1]) / (4 * qw)
fmt = lambda v: "[" + ", ".join(f"{x:.10g}" for x in v) + "]"
with open(os.path.join(dst, "config.yaml"), "w") as f:
    f.write(f'data_path: "{dst}"\n\n')
    f.write(f"cam0:\n  resolution: [{w}, {h}]\n")
    f.write('  camera_model: "BrownConrady5"\n')
    f.write(f"  intrinsic: {fmt(intrinsic)}\n\n")
    f.write("# koide3's automatic initial guess, T_lidar_camera inverted\n")
    f.write(f"lidar0:\n  extrinsic: {fmt(list(t_CL) + [qx, qy, qz, qw])}\n")
print(open(os.path.join(dst, "config.yaml")).read())
