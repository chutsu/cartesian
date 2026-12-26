"""Convert MIAS-LCEC TF70 or TF360, targetless pairs of a merged Livox scan
and an image, for CalibCameraLidarDirect:

- <dst>/<name>: one view, the pair <name>, e.g. TF70_G1_01
- <dst>/<group>: the views of the pairs of a group, e.g. TF70_G1, if they
  have the same reference extrinsic and intrinsics

A pair without a valid reference JSON is skipped, 7 of TF70 are cut short.
Each has truth.yaml, the reference T_CL of the pair or group from
true_json/suppose<name>.json, and config.yaml with it perturbed by 2 degrees
about each axis and 10 cm as the guess.

Usage: mias_tf_to_cartesian.py <src> <dst>
       e.g. /data/mias_lcec/tf70 /data/mias_lcec/tf70/cartesian
"""
import glob
import json
import os
import sys
from collections import defaultdict

import numpy as np

src, dst = sys.argv[1], sys.argv[2]
fmt = lambda v: "[" + ", ".join(f"{x:.10g}" for x in v) + "]"


def rodrigues(r):
    angle = np.linalg.norm(r)
    if angle < 1e-12:
        return np.eye(3)
    k = r / angle
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def euler321(r, p, y):
    cr, sr, cp, sp = np.cos(r), np.sin(r), np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def to_vec7(T):
    R, t = T[:3, :3], T[:3, 3]
    w = np.sqrt(1 + np.trace(R)) / 2
    q = [(R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w),
         (R[1, 0] - R[0, 1]) / (4 * w), w]
    return list(t) + q


def write(root, names, ref):
    """The dataset of the pairs `names`, one view each, 1 s apart"""
    for sub in ("cam0/data", "lidar0/data"):
        os.makedirs(os.path.join(root, sub), exist_ok=True)
    for k, name in enumerate(names):
        ts = (k + 1) * 1000000000
        files = [(name + "_1.png", f"cam0/data/{ts}.png"),
                 (name + "_merge.pcd", f"lidar0/data/{ts}.pcd")]
        for s, d in files:
            d = os.path.join(root, d)
            if os.path.lexists(d):
                os.remove(d)
            os.symlink(os.path.join(src, "data", s), d)

    cam = ref["cloudCamera"]
    K = cam["Intrinsic"]["K"]
    k1, k2, p1, p2, k3 = [x[0] for x in cam["Intrinsic"]["D"]]
    intrinsic = [K[0][0], K[1][1], K[0][2], K[1][2], k1, k2, k3, p1, p2]
    w = ref["picRenderChoice"]["picWidth"]
    h = ref["picRenderChoice"]["picHeight"]
    T_CL = np.eye(4)
    T_CL[:3, :3] = rodrigues(np.array([x[0] for x in cam["Extrinsic"]["R"]]))
    T_CL[:3, 3] = [x[0] for x in cam["Extrinsic"]["T"]]
    dT = np.eye(4)
    dT[:3, :3] = euler321(*np.radians([2.0, -2.0, 2.0]))
    dT[:3, 3] = [0.06, -0.06, 0.05]
    with open(os.path.join(root, "config.yaml"), "w") as f:
        f.write(f'data_path: "{root}"\n\n')
        f.write(f"cam0:\n  resolution: [{w}, {h}]\n")
        f.write('  camera_model: "BrownConrady5"\n')
        f.write(f"  intrinsic: {fmt(intrinsic)}\n\n")
        f.write("# The reference perturbed by 2 deg about each axis and 10 cm\n")
        f.write(f"lidar0:\n  extrinsic: {fmt(to_vec7(T_CL @ dT))}\n")
    with open(os.path.join(root, "truth.yaml"), "w") as f:
        f.write("# The reference of MIAS-LCEC, T_CL\n")
        f.write(f"extrinsic: {fmt(to_vec7(T_CL))}\n")


# The pairs, and the groups of the pairs with the same reference
pattern = os.path.join(src, "data", "*_1.png")
names = sorted(os.path.basename(p)[:-6] for p in glob.glob(pattern))
groups = defaultdict(list)
refs = {}
for name in names:
    path = os.path.join(src, "true_json", "suppose" + name + ".json")
    try:
        refs[name] = json.load(open(path))
    except json.JSONDecodeError:
        print(name, "skipped, its reference is not valid JSON")
        continue
    write(os.path.join(dst, name), [name], refs[name])
    groups[name.rsplit("_", 1)[0]].append(name)
for group, members in groups.items():
    key = lambda n: json.dumps(refs[n]["cloudCamera"]["Intrinsic"]) + \
        json.dumps(refs[n]["cloudCamera"]["Extrinsic"])
    same = len({key(n) for n in members}) == 1
    print(group, len(members), "pairs", "same reference" if same else
          "different references, no group dataset")
    if same:
        write(os.path.join(dst, group), members, refs[members[0]])
