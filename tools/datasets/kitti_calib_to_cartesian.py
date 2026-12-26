"""Convert a KITTI calibration recording, a <date>_drive_<n>_extract of the car
still in front of checkerboards, for the camera-LiDAR calibration of the
unrectified gray camera image_00 and the Velodyne:

- <dst>/direct: for CalibCameraLidarDirect, one view, the image and all the
  scans merged, the scene still.
- <dst>/target: for CalibCameraLidar, a view per checkerboard, the same image
  and merged scan. The boards are found by size, from the largest, and kept
  if they triangulate with the stereo pair image_00/image_01 to squares of
  `square` +- 1.5%. KITTI's boards differ by up to about 1%, 7 cm at 7 m,
  so board k is target k with its square from the stereo pair, its corners
  in target<k>/cam0/<ts>.csv and no corners for the other targets.

KITTI's calibration, T_C0L = T_velo_to_cam, is written to truth.yaml, and the
guess of the configs is it perturbed by 2 degrees about each axis and 10 cm.

Usage: kitti_calib_to_cartesian.py <date_dir> <drive> <dst> [frame]
       e.g. /data/kitti_raw/2011_09_29 0108 /data/kitti_cartesian/calib_0108
"""
import os
import shutil
import sys

import cv2
import numpy as np

date_dir, drive, dst = sys.argv[1], sys.argv[2], sys.argv[3]
frame = int(sys.argv[4]) if len(sys.argv) > 4 else 10
square = 0.1  # The squares of KITTI's boards [m]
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


def find_boards(img, min_side=3, max_side=13):
    """All the checkerboards, [(inner (cols, rows), corners)], the sizes tried
    from the largest, each board masked once found"""
    img = img.copy()
    sizes = [(c, r) for c in range(min_side, max_side + 1)
             for r in range(min_side, c + 1)]
    sizes.sort(key=lambda s: -s[0] * s[1])
    flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    boards = []
    for size in sizes:
        while True:
            ok, corners = cv2.findChessboardCornersSB(img, size, flags=flags)
            if not ok:
                break
            corners = corners.reshape(-1, 2)
            boards.append((size, corners))
            # Mask the board, grown by a square on each side
            hull = cv2.convexHull(corners.astype(np.float32)).reshape(-1, 2)
            c = corners.mean(axis=0)
            d = np.linalg.norm(corners[1] - corners[0])
            grown = hull + np.sign(hull - c) * d * 1.2
            cv2.fillConvexPoly(img, grown.astype(np.int32), 128)
    return boards


def stereo_squares(cam, boards0, boards1):
    """The median square of each board of image_00 triangulated with its
    match in image_01 [m], or None"""
    K = [cam[f"K_0{i}"].reshape(3, 3) for i in range(2)]
    D = [cam[f"D_0{i}"] for i in range(2)]
    R1, T1 = cam["R_01"].reshape(3, 3), cam["T_01"].reshape(3, 1)
    P0 = np.hstack([np.eye(3), np.zeros((3, 1))])
    P1 = np.hstack([R1, T1])
    norm = lambda i, uv: cv2.undistortPoints(
        uv.reshape(-1, 1, 2), K[i], D[i]).reshape(-1, 2)
    squares = []
    for size, c0 in boards0:
        best = None
        for size1, c1 in boards1:
            for c1o in (c1, c1[::-1]) if size1 == size else ():
                X = cv2.triangulatePoints(P0, P1, norm(0, c0).T,
                                          norm(1, c1o).T)
                X = (X[:3] / X[3]).T
                x1 = R1 @ X.T + T1
                err = np.abs(x1[:2] / x1[2] - norm(1, c1o).T).mean()
                if np.median(X[:, 2]) > 0 and (best is None or err < best[0]):
                    best = (err, X)
        if best is None:
            squares.append(None)
            continue
        G = best[1].reshape(size[1], size[0], 3)
        d = np.concatenate([
            np.linalg.norm(np.diff(G, axis=0), axis=2).ravel(),
            np.linalg.norm(np.diff(G, axis=1), axis=2).ravel()])
        squares.append(np.median(d) if d.std() < 0.05 * square else None)
    return squares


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

camera = (f"cam0:\n  resolution: [{w}, {h}]\n"
          '  camera_model: "BrownConrady5"\n'
          f"  intrinsic: {fmt(intrinsic)}\n\n"
          "# KITTI's calibration perturbed by 2 deg about each axis and 10 cm\n"
          f"lidar0:\n  extrinsic: {fmt(to_vec7(T_guess))}\n")
os.makedirs(dst, exist_ok=True)
with open(os.path.join(dst, "truth.yaml"), "w") as f:
    f.write("# KITTI's calibration, T_C0L = T_velo_to_cam, unrectified\n")
    f.write(f"extrinsic: {fmt(to_vec7(T_CL))}\n")

# The merged scan, the car still
image = os.path.join(rec, "image_00", "data", f"{frame:010d}.png")
scans = sorted(os.listdir(os.path.join(rec, "velodyne_points", "data")))
scan_dir = os.path.join(rec, "velodyne_points", "data")
pts = np.concatenate([np.loadtxt(os.path.join(scan_dir, s), dtype=np.float32)
                      for s in scans])
scan = os.path.join(dst, "merged.pcd")
write_pcd(scan, pts)
print(len(scans), "scans", len(pts), "points")


def add_view(root, ts):
    for sub in ("cam0/data", "lidar0/data"):
        os.makedirs(os.path.join(root, sub), exist_ok=True)
    shutil.copy(image, os.path.join(root, "cam0", "data", f"{ts}.png"))
    pcd = os.path.join(root, "lidar0", "data", f"{ts}.pcd")
    if os.path.lexists(pcd):
        os.remove(pcd)
    os.symlink(os.path.relpath(scan, os.path.dirname(pcd)), pcd)


# Direct: one view
direct = os.path.join(dst, "direct")
add_view(direct, 1000000000)
with open(os.path.join(direct, "config.yaml"), "w") as f:
    f.write(f'data_path: "{direct}"\n\n' + camera)

# Target: a view per board, 8 x 6 squares, 7 x 5 inner corners
imgs = [cv2.imread(os.path.join(rec, f"image_0{i}", "data",
                                f"{frame:010d}.png"), 0) for i in range(2)]
boards = find_boards(imgs[0])
squares = stereo_squares(cam, boards, find_boards(imgs[1]))
target = os.path.join(dst, "target")
shutil.rmtree(target, ignore_errors=True)
used = []
for (size, corners), sq in zip(boards, squares):
    ok = size == (7, 5) and sq is not None and abs(sq / square - 1) < 0.015
    print(size, corners.mean(axis=0).round(0), sq, "used" if ok else "")
    if ok:
        used.append((corners, sq))


def write_csv(target_id, ts, sq, corners):
    csv = os.path.join(target, f"target{target_id}", "cam0", f"{ts}.csv")
    os.makedirs(os.path.dirname(csv), exist_ok=True)
    with open(csv, "w") as f:
        f.write(f"timestamp {ts}\ncamera_id 0\ntarget_type checkerboard\n")
        f.write(f"target_id {target_id}\nrows 6\ncols 8\n")
        f.write(f"square_size {sq:f}\ncorners_detected {len(corners)}\n\n")
        f.write("# point_id kp_x kp_y pt_x pt_y pt_z\n")
        for i, (u, v) in enumerate(corners):
            r, c = divmod(i, 7)
            f.write(f"{i} {u} {v} {c * sq} {r * sq} 0\n")


for k, (corners, sq) in enumerate(used):
    ts = (k + 1) * 1000000000
    add_view(target, ts)
    for j, (_, sq_j) in enumerate(used):
        write_csv(j, ts, sq_j, corners if j == k else [])
with open(os.path.join(target, "config.yaml"), "w") as f:
    f.write(f'data_path: "{target}"\n\n')
    for j, (_, sq) in enumerate(used):
        f.write(f'target{j}:\n  target_type: "checkerboard"\n')
        f.write(f"  rows: 6\n  cols: 8\n  square_size: {sq:.5f}\n\n")
    f.write(camera)
print(len(used), "boards")
