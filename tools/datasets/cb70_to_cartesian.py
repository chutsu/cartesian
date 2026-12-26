"""Convert MIAS-LCEC CB70 to cam0/data/<ts>.png, lidar0/data/<ts>.pcd."""
import glob
import json
import os
import sys

src, dst = sys.argv[1], sys.argv[2]
os.makedirs(os.path.join(dst, "cam0", "data"), exist_ok=True)
os.makedirs(os.path.join(dst, "lidar0", "data"), exist_ok=True)

# The views, sorted by angle then distance, one second apart
names = sorted(os.path.basename(p)[:-6] for p in glob.glob(src + "/data/*_1.png"))
from collections import Counter
intrinsics = Counter()
for k, name in enumerate(names):
    ts = (k + 1) * 1000000000
    png = os.path.join(src, "data", name + "_1.png")
    pcd = os.path.join(src, "data", name + "_merge.pcd")
    for s, d in [(png, f"cam0/data/{ts}.png"), (pcd, f"lidar0/data/{ts}.pcd")]:
        d = os.path.join(dst, d)
        if os.path.lexists(d):
            os.remove(d)
        os.symlink(s, d)
    ref = json.load(open(os.path.join(src, "true_json", "suppose" + name + ".json")))
    cam = ref["cloudCamera"]["Intrinsic"]
    intrinsics[json.dumps(cam)] += 1
    ext = ref["cloudCamera"]["Extrinsic"]
    R = [x[0] for x in ext["R"]]
    T = [x[0] for x in ext["T"]]
    print(f"{ts} {name} R {R} T {T}")
print("distinct intrinsics:", len(intrinsics))

cam = json.loads(intrinsics.most_common(1)[0][0])  # Of most of the views
K = cam["K"]
k1, k2, p1, p2, k3 = [x[0] for x in cam["D"]]
intrinsic = [K[0][0], K[1][1], K[0][2], K[1][2], k1, k2, k3, p1, p2]
fmt = lambda v: "[" + ", ".join(f"{x:.10g}" for x in v) + "]"
with open(os.path.join(dst, "config.yaml"), "w") as f:
    f.write(f'data_path: "{dst}"\n\n')
    f.write('target0:\n  target_type: "checkerboard"\n')
    f.write("  rows: 8\n  cols: 10\n  square_size: 0.08\n\n")
    f.write("cam0:\n  resolution: [1200, 800]\n")
    f.write('  camera_model: "BrownConrady5"\n')
    f.write(f"  intrinsic: {fmt(intrinsic)}\n\n")
    f.write("lidar0:\n  extrinsic: [0, 0, 0, 0.5, -0.5, 0.5, 0.5]\n")
print(open(os.path.join(dst, "config.yaml")).read())
