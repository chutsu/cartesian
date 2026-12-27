"""Convert a KITTI calibration recording, a <date>_drive_<n>_extract of the car
still in front of checkerboards, for CalibCameraLidar: one view, the image of
the unrectified gray camera image_00 and all the Velodyne scans merged, the
scene still.

KITTI's calibration, T_C0L = T_velo_to_cam, is written to truth.yaml, and the
guess of the config is it perturbed by 2 degrees about each axis and 10 cm.

Usage: kitti_calib_to_cartesian.py <date_dir> <drive> <dst> [frame]
       e.g. /data/kitti_raw/2011_09_29 0108 /data/kitti_cartesian/calib_0108
"""
import os
import shutil
import sys

import numpy as np

date_dir, drive, dst = sys.argv[1], sys.argv[2], sys.argv[3]
frame = int(sys.argv[4]) if len(sys.argv) > 4 else 10
date = os.path.basename(os.path.normpath(date_dir))
rec = os.path.join(date_dir, f"{date}_drive_{drive}_extract")
fmt = lambda v: "[" + ", ".join(f"{x:.10g}" for x in v) + "]"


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
    cr, sr, cp, sp = np.cos(r), np.sin(r), np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


# KITTI's calibration: the Velodyne to the unrectified camera 0, and its
# intrinsics, OpenCV's k1 k2 p1 p2 k3 as k1 k2 k3 p1 p2
velo = read_calib(os.path.join(date_dir, "calib_velo_to_cam.txt"))
cam = read_calib(os.path.join(date_dir, "calib_cam_to_cam.txt"))
T_CL = np.eye(4)
T_CL[:3, :3] = velo["R"].reshape(3, 3)
T_CL[:3, 3] = velo["T"]
K = cam["K_00"].reshape(3, 3)
k1, k2, p1, p2, k3 = cam["D_00"]
intrinsic = [K[0, 0], K[1, 1], K[0, 2], K[1, 2], k1, k2, k3, p1, p2]
w, h = cam["S_00"].astype(int)
dT = np.eye(4)
dT[:3, :3] = euler321(*np.radians([2.0, -2.0, 2.0]))
dT[:3, 3] = [0.06, -0.06, 0.05]
T_guess = T_CL @ dT

# One view: the image, and all the scans merged, the car still
ts = 1000000000
for sub in ("cam0/data", "lidar0/data"):
    os.makedirs(os.path.join(dst, sub), exist_ok=True)
image = os.path.join(rec, "image_00", "data", f"{frame:010d}.png")
shutil.copy(image, os.path.join(dst, "cam0", "data", f"{ts}.png"))
scan_dir = os.path.join(rec, "velodyne_points", "data")
scans = sorted(os.listdir(scan_dir))
pts = np.concatenate([np.loadtxt(os.path.join(scan_dir, s), dtype=np.float32)
                      for s in scans])
write_pcd(os.path.join(dst, "lidar0", "data", f"{ts}.pcd"), pts)
print(len(scans), "scans", len(pts), "points")

with open(os.path.join(dst, "config.yaml"), "w") as f:
    f.write(f'data_path: "{dst}"\n\n')
    f.write(f"cam0:\n  resolution: [{w}, {h}]\n")
    f.write('  camera_model: "BrownConrady5"\n')
    f.write(f"  intrinsic: {fmt(intrinsic)}\n\n")
    f.write("# KITTI's calibration, perturbed by 2 deg and 10 cm\n")
    f.write(f"lidar0:\n  extrinsic: {fmt(to_vec7(T_guess))}\n")
with open(os.path.join(dst, "truth.yaml"), "w") as f:
    f.write("# KITTI's calibration, T_C0L = T_velo_to_cam, unrectified\n")
    f.write(f"extrinsic: {fmt(to_vec7(T_CL))}\n")
