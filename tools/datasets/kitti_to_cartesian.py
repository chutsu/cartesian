"""Convert frames of a KITTI raw drive to cam0/data/<ts>.png and
lidar0/data/<ts>.pcd, the rectified gray camera image_00 and the Velodyne,
each frame a view, for CalibCameraLidarDirect.

KITTI's calibration, T_C0L = R_rect_00 * T_velo_to_cam, is written to
truth.yaml, and the guess of config.yaml is it perturbed by `rpy` [deg] and
`t` [m], as the evaluations of targetless methods do.

Usage: kitti_to_cartesian.py <date_dir> <drive> <dst> [step] [count]
       e.g. /data/kitti_raw/2011_09_26 0005 /data/kitti_cartesian/0005
"""
import os
import shutil
import sys

import numpy as np

date_dir, drive, dst = sys.argv[1], sys.argv[2], sys.argv[3]
step = int(sys.argv[4]) if len(sys.argv) > 4 else 15
count = int(sys.argv[5]) if len(sys.argv) > 5 else 10
rpy = np.radians([2.0, -2.0, 2.0])
t_off = np.array([0.06, -0.06, 0.05])

date = os.path.basename(os.path.normpath(date_dir))
drive_dir = os.path.join(date_dir, f"{date}_drive_{drive}_sync")
os.makedirs(os.path.join(dst, "cam0", "data"), exist_ok=True)
os.makedirs(os.path.join(dst, "lidar0", "data"), exist_ok=True)


def read_calib(path):
    values = {}
    for line in open(path):
        key, _, rest = line.partition(":")
        try:
            values[key] = np.array([float(x) for x in rest.split()])
        except ValueError:
            pass
    return values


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


def to_vec7(T):
    R, t = T[:3, :3], T[:3, 3]
    w = np.sqrt(1 + np.trace(R)) / 2
    q = [(R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w),
         (R[1, 0] - R[0, 1]) / (4 * w), w]
    return list(t) + q


def euler321(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


# KITTI's calibration: the Velodyne to the rectified camera 0
velo = read_calib(os.path.join(date_dir, "calib_velo_to_cam.txt"))
cam = read_calib(os.path.join(date_dir, "calib_cam_to_cam.txt"))
T_velo = np.eye(4)
T_velo[:3, :3] = velo["R"].reshape(3, 3)
T_velo[:3, 3] = velo["T"]
R_rect = np.eye(4)
R_rect[:3, :3] = cam["R_rect_00"].reshape(3, 3)
T_CL = R_rect @ T_velo
P = cam["P_rect_00"].reshape(3, 4)
w, h = cam["S_rect_00"].astype(int)

# The guess, perturbed
dT = np.eye(4)
dT[:3, :3] = euler321(*rpy)
dT[:3, 3] = t_off
T_guess = T_CL @ dT

# The frames, each a view
frames = sorted(os.listdir(os.path.join(drive_dir, "image_00", "data")))
for k, name in enumerate(frames[::step][:count]):
    stem = name[:-4]
    ts = (k + 1) * 1000000000
    shutil.copy(os.path.join(drive_dir, "image_00", "data", name),
                os.path.join(dst, "cam0", "data", f"{ts}.png"))
    scan = os.path.join(drive_dir, "velodyne_points", "data", stem + ".bin")
    pts = np.fromfile(scan, dtype=np.float32).reshape(-1, 4)
    write_pcd(os.path.join(dst, "lidar0", "data", f"{ts}.pcd"), pts)
    print(stem, ts, len(pts), "points")

fmt = lambda v: "[" + ", ".join(f"{x:.10g}" for x in v) + "]"
with open(os.path.join(dst, "config.yaml"), "w") as f:
    f.write(f'data_path: "{dst}"\n\n')
    f.write(f"cam0:\n  resolution: [{w}, {h}]\n")
    f.write('  camera_model: "Pinhole"\n')
    f.write(f"  intrinsic: {fmt([P[0, 0], P[1, 1], P[0, 2], P[1, 2]])}\n\n")
    f.write("# KITTI's calibration perturbed by 2 deg about each axis and 10 cm\n")
    f.write(f"lidar0:\n  extrinsic: {fmt(to_vec7(T_guess))}\n")
with open(os.path.join(dst, "truth.yaml"), "w") as f:
    f.write("# KITTI's calibration, T_C0L = R_rect_00 * T_velo_to_cam\n")
    f.write(f"extrinsic: {fmt(to_vec7(T_CL))}\n")
print(open(os.path.join(dst, "config.yaml")).read())
print(open(os.path.join(dst, "truth.yaml")).read())
