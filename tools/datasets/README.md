# Datasets

Converters of public camera-LiDAR datasets to the layout the calibrators read:
`<dst>/cam0/data/<ts>.png`, `<dst>/lidar0/data/<ts>.pcd` and a
`<dst>/config.yaml`. They need Python 3 with NumPy and OpenCV, not ROS.

- `koide_to_cartesian.py <bags_dir> <dst>`: koide3's Livox bags (ROS 2), each
  bag a view, its first image and its scans merged, for
  `CalibCameraLidarDirect`, the guess koide3's automatic initial guess.
- `acsc_to_cartesian.py <sample_dir> <dst>`: the ACSC sample, a Livox and a
  checkerboard of 7 x 5 inner corners of 0.08 m, for `CalibCameraLidar`.
- `cb70_to_cartesian.py <cb70_dir> <dst>`: MIAS-LCEC CB70, a Livox Mid-70 and
  a checkerboard of 10 x 8 squares of 0.08 m, for `CalibCameraLidar`.
- `bag.py`, `ros1bag.py`: readers of ROS 2 (sqlite, CDR) and ROS 1 bags.

The configs have no board outline (`board0`), measure it and add it for the
edge residuals.
