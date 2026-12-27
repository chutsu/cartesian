# Datasets

Converters of public camera-LiDAR datasets to the layout the calibrators read:
`<dst>/cam0/data/<ts>.png`, `<dst>/lidar0/data/<ts>.pcd` and a
`<dst>/config.yaml`. They need Python 3 with NumPy and OpenCV, not ROS.

- `koide_to_cartesian.py <bags_dir> <dst>`: koide3's Livox bags (ROS 2), each
  bag a view, its first image and its scans merged, for
  `CalibCameraLidar`, the guess koide3's automatic initial guess.
- `acsc_to_cartesian.py <sample_dir> <dst>`: the ACSC sample, a Livox and
  views of a checkerboard of 7 x 5 inner corners of 0.08 m.
- `cb70_to_cartesian.py <cb70_dir> <dst>`: MIAS-LCEC CB70, a Livox Mid-70 and
  views of a checkerboard of 10 x 8 squares of 0.08 m.
- `mias_tf_to_cartesian.py <tf_dir> <dst>`: MIAS-LCEC TF70 or TF360, a Livox
  Mid-70 or Mid-360 without a target, each pair a dataset, and each group of
  pairs with one reference, for `CalibCameraLidar`. Skips the 7 pairs of
  TF70 whose reference JSON is cut short.
- `kitti_to_cartesian.py <date_dir> <drive> <dst> [step] [count]`: frames of
  a KITTI raw drive, the rectified gray camera and the Velodyne, each frame a
  view, for `CalibCameraLidar`. The scans are not corrected for the
  motion of the car.
- `kitti_calib_to_cartesian.py <date_dir> <drive> <dst> [frame]`: a KITTI
  calibration recording, the car still before checkerboards, the unrectified
  gray camera and the Velodyne, one view, all its scans merged, for
  `CalibCameraLidar`.
- `bag.py`, `ros1bag.py`: readers of ROS 2 (sqlite, CDR) and ROS 1 bags.

The converters of datasets with a reference extrinsic write it to
`<dst>/truth.yaml`, and the guess of the config is the reference perturbed by
2 degrees about each axis and about 10 cm, as the evaluations of targetless
methods do.

The ACSC and CB70 configs have a checkerboard target, `target0`, for a
target-based calibrator; `CalibCameraLidar` ignores it.
