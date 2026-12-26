"""Convert the ACSC sample data to cam0/data/<ts>.png, lidar0/data/<ts>.pcd."""
import glob
import os
import shutil
import sys

import numpy as np

src, dst = sys.argv[1], sys.argv[2]
os.makedirs(os.path.join(dst, "cam0", "data"), exist_ok=True)
os.makedirs(os.path.join(dst, "lidar0", "data"), exist_ok=True)


def write_pcd(path, pts):
    pts = pts.astype(np.float32)
    header = (
        "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n"
        "TYPE F F F F\nCOUNT 1 1 1 1\n"
        f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(pts)}\nDATA binary\n"
    )
    with open(path, "wb") as f:
        f.write(header.encode())
        f.write(pts.tobytes())


for png in sorted(glob.glob(os.path.join(src, "images", "*.png"))):
    k = int(os.path.basename(png)[:-4])
    ts = (k + 1) * 1000000000
    shutil.copy(png, os.path.join(dst, "cam0", "data", f"{ts}.png"))
    a = np.load(os.path.join(src, "pcds", f"{k:06d}.npy"), allow_pickle=False)
    a = a[np.abs(a[:, :3]).sum(axis=1) > 0]  # Drop the invalid points at 0
    write_pcd(os.path.join(dst, "lidar0", "data", f"{ts}.pcd"), a)
    print(k, ts, len(a))

# The intrinsics: fx fy cx cy, and OpenCV's k1 k2 p1 p2 k3 as k1 k2 k3 p1 p2
K = np.loadtxt(os.path.join(src, "intrinsic"))
d = np.loadtxt(os.path.join(src, "distortion"))
k1, k2, p1, p2, k3 = d
intrinsic = [K[0, 0], K[1, 1], K[0, 2], K[1, 2], k1, k2, k3, p1, p2]

# The guess of T_C0L: the LiDAR x forward, y left, z up, the camera z
# forward, x right, y down. Quaternion of C_C0L, x y z w
C = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]], dtype=float)
w = np.sqrt(1 + np.trace(C)) / 2
q = [(C[2, 1] - C[1, 2]) / (4 * w), (C[0, 2] - C[2, 0]) / (4 * w),
     (C[1, 0] - C[0, 1]) / (4 * w), w]

fmt = lambda v: "[" + ", ".join(f"{x:.10g}" for x in v) + "]"
with open(os.path.join(dst, "config.yaml"), "w") as f:
    f.write(f'data_path: "{dst}"\n\n')
    f.write('target0:\n  target_type: "checkerboard"\n')
    f.write("  rows: 6\n  cols: 8\n  square_size: 0.08\n\n")
    f.write("cam0:\n  resolution: [2048, 1536]\n")
    f.write('  camera_model: "BrownConrady5"\n')
    f.write(f"  intrinsic: {fmt(intrinsic)}\n\n")
    f.write(f"lidar0:\n  extrinsic: {fmt([0, 0, 0] + q)}\n")
print(open(os.path.join(dst, "config.yaml")).read())
