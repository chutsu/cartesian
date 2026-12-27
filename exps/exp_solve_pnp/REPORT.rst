SolvePnp methods
================

How accurate, reliable and fast are the three methods of ``SolvePnp``, for
cameras of fields of view of 90 - 180 degrees and different amounts of keypoint
noise? A planar grid of points is placed at random poses in front of each
camera, its keypoints projected with the camera model and noise added, so the
true pose is known exactly. Each method estimates the pose from the same
keypoints.

Setup
-----

+----------------+-------------------------------------------------------------+
| Setting        | Value                                                       |
+================+=============================================================+
| Target         | a planar grid of 6 x 8 points, 0.05 m apart                 |
+----------------+-------------------------------------------------------------+
| Poses          | 300 per camera, 0.3 - 1 m from the target, tilted at most   |
|                | 60 deg, the whole target in the image                       |
+----------------+-------------------------------------------------------------+
| Keypoint noise | 0 px, 0.5 px, 1 px, Gaussian                                |
+----------------+-------------------------------------------------------------+
| Failure        | no estimate, or an error above 10 deg or 0.2 m              |
+----------------+-------------------------------------------------------------+

Cameras:

+----------------+---------------+-----------------------------------+
| Model          | Field of view | Notes                             |
+================+===============+===================================+
| BrownConrady4  | 90 deg        | distortion [-0.2, 0.05, 0.0, 0.0] |
+----------------+---------------+-----------------------------------+
| KannalaBrandt4 | 120 deg       |                                   |
+----------------+---------------+-----------------------------------+
| KannalaBrandt4 | 180 deg       |                                   |
+----------------+---------------+-----------------------------------+
| Mei4           | 180 deg       | xi 1                              |
+----------------+---------------+-----------------------------------+

Methods:

+--------+---------------------------------------------------------------------+
| Method | How the pose is estimated                                           |
+========+=====================================================================+
| OPENCV | OpenCV's solvePnP, its iterative method, on the keypoints           |
|        | undistorted to a pinhole camera, the keypoints more than 85 degrees |
|        | off the optical axis left out.                                      |
+--------+---------------------------------------------------------------------+
| CERES  | The reprojection errors through the camera model, of all the        |
|        | keypoints, minimized with Ceres, from the pose of the homography of |
|        | the target to the rays of its keypoints.                            |
+--------+---------------------------------------------------------------------+
| EIGEN  | The same reprojection errors and start as CERES, minimized with a   |
|        | Levenberg-Marquardt of Eigen on the 6 x 6 normal equations.         |
+--------+---------------------------------------------------------------------+

Results
-------

The pose error of an estimate ``T_est`` of the true pose ``T_true`` of the
target in the camera has two parts:

- **Rotation error** [deg]: the angle of the rotation between the estimated and
  the true orientation of the target, of ``inv(T_true) * T_est``.
- **Translation error** [mm]: the distance between the estimated and the true
  position of the target in the camera, ``|t_est - t_true|``, the target 0.3 - 1
  m away.

Without noise every method recovers the pose exactly, the errors are rounding
errors, so the tables below are of the noisy keypoints. A failed estimate is
left out of the errors and counted on its own.

Summary
~~~~~~~

- On the 90 and 120 degree cameras the medians of the errors of the three
  methods are within 10% of each other.
- On the 180 degree cameras, at 1 px of noise, CERES and EIGEN have 21% less
  rotation error than OPENCV (median 0.74 against 0.94 deg) and 23% less
  translation error (2.5 against 3.3 mm).
- CERES and EIGEN reach the same pose, the same errors.
- Failures, of all 3600 estimates of a method: OPENCV 2, CERES 0, EIGEN 0.
- Median time of an estimate: OPENCV 170 us, CERES 129 us, EIGEN 71 us.

Rotation error
~~~~~~~~~~~~~~

Rotation error [deg] of each method, the median of the estimates and in brackets
the 90th percentile, of 300 poses per camera, by the field of view of the camera
[deg] and the keypoint noise [px].

.. image:: images/rotation_error.png
   :width: 100%
   :alt: Rotation error against keypoint noise, by camera

+----------------+-----+-------+---------------+---------------+---------------+
| Camera         | FoV | Noise | OPENCV        | CERES         | EIGEN         |
+================+=====+=======+===============+===============+===============+
| BrownConrady4  | 90  | 0.5   | 0.188 (0.527) | 0.187 (0.518) | 0.187 (0.519) |
+----------------+-----+-------+---------------+---------------+---------------+
| BrownConrady4  | 90  | 1     | 0.377 (1.041) | 0.375 (1.035) | 0.375 (1.035) |
+----------------+-----+-------+---------------+---------------+---------------+
| KannalaBrandt4 | 120 | 0.5   | 0.237 (0.724) | 0.222 (0.653) | 0.222 (0.653) |
+----------------+-----+-------+---------------+---------------+---------------+
| KannalaBrandt4 | 120 | 1     | 0.475 (1.440) | 0.443 (1.316) | 0.443 (1.315) |
+----------------+-----+-------+---------------+---------------+---------------+
| KannalaBrandt4 | 180 | 0.5   | 0.488 (1.501) | 0.353 (0.837) | 0.354 (0.837) |
+----------------+-----+-------+---------------+---------------+---------------+
| KannalaBrandt4 | 180 | 1     | 0.964 (3.000) | 0.705 (1.673) | 0.705 (1.672) |
+----------------+-----+-------+---------------+---------------+---------------+
| Mei4           | 180 | 0.5   | 0.463 (1.360) | 0.384 (0.904) | 0.384 (0.905) |
+----------------+-----+-------+---------------+---------------+---------------+
| Mei4           | 180 | 1     | 0.931 (2.747) | 0.765 (1.795) | 0.765 (1.796) |
+----------------+-----+-------+---------------+---------------+---------------+

Translation error
~~~~~~~~~~~~~~~~~

Translation error [mm] of each method, the median of the estimates and in
brackets the 90th percentile.

.. image:: images/translation_error.png
   :width: 100%
   :alt: Translation error against keypoint noise, by camera

+----------------+-----+-------+--------------+-------------+-------------+
| Camera         | FoV | Noise | OPENCV       | CERES       | EIGEN       |
+================+=====+=======+==============+=============+=============+
| BrownConrady4  | 90  | 0.5   | 0.77 (1.94)  | 0.76 (1.97) | 0.76 (1.97) |
+----------------+-----+-------+--------------+-------------+-------------+
| BrownConrady4  | 90  | 1     | 1.54 (3.90)  | 1.51 (3.95) | 1.51 (3.95) |
+----------------+-----+-------+--------------+-------------+-------------+
| KannalaBrandt4 | 120 | 0.5   | 0.77 (2.50)  | 0.74 (2.28) | 0.74 (2.28) |
+----------------+-----+-------+--------------+-------------+-------------+
| KannalaBrandt4 | 120 | 1     | 1.57 (5.25)  | 1.49 (4.56) | 1.49 (4.56) |
+----------------+-----+-------+--------------+-------------+-------------+
| KannalaBrandt4 | 180 | 0.5   | 1.58 (4.42)  | 1.18 (3.16) | 1.18 (3.16) |
+----------------+-----+-------+--------------+-------------+-------------+
| KannalaBrandt4 | 180 | 1     | 3.17 (8.90)  | 2.35 (6.44) | 2.35 (6.43) |
+----------------+-----+-------+--------------+-------------+-------------+
| Mei4           | 180 | 0.5   | 1.80 (5.73)  | 1.39 (3.94) | 1.39 (3.94) |
+----------------+-----+-------+--------------+-------------+-------------+
| Mei4           | 180 | 1     | 3.61 (11.70) | 2.81 (7.84) | 2.81 (7.84) |
+----------------+-----+-------+--------------+-------------+-------------+

Failures
~~~~~~~~

Failed estimates of each method, of the 300 poses x 3 noise levels of a camera:
no estimate, or an error above 10 deg or 200 mm.

+------------------------+--------+-------+-------+
| Camera                 | OPENCV | CERES | EIGEN |
+========================+========+=======+=======+
| BrownConrady4 90 deg   | 0      | 0     | 0     |
+------------------------+--------+-------+-------+
| KannalaBrandt4 120 deg | 0      | 0     | 0     |
+------------------------+--------+-------+-------+
| KannalaBrandt4 180 deg | 2      | 0     | 0     |
+------------------------+--------+-------+-------+
| Mei4 180 deg           | 0      | 0     | 0     |
+------------------------+--------+-------+-------+

Time
~~~~

Median time of an estimate [us], of the noisy keypoints, on one core.

.. image:: images/time.png
   :width: 100%
   :alt: Time of an estimate, by camera and method

+------------------------+--------+-------+-------+
| Camera                 | OPENCV | CERES | EIGEN |
+========================+========+=======+=======+
| BrownConrady4 90 deg   | 167    | 127   | 64    |
+------------------------+--------+-------+-------+
| KannalaBrandt4 120 deg | 171    | 133   | 78    |
+------------------------+--------+-------+-------+
| KannalaBrandt4 180 deg | 173    | 134   | 80    |
+------------------------+--------+-------+-------+
| Mei4 180 deg           | 165    | 121   | 60    |
+------------------------+--------+-------+-------+

Notes
-----

- OPENCV undistorts the keypoints to a pinhole camera and minimizes the errors
  there. Far off the axis of a wide camera a pixel of noise is many pixels of
  the pinhole camera, so those errors weigh too much, and the keypoints more
  than 85 degrees off the axis have to be left out, so it is the least accurate
  on the 180 degree cameras.
- CERES and EIGEN minimize the same errors in the pixels of the camera model,
  from the same start, so they reach the same pose. They start from the
  homography of the target to the rays of its keypoints in a virtual camera that
  looks at the target, so a target 90 degrees off the axis is no worse.
- EIGEN solves the 6 x 6 normal equations itself, without the problem set up of
  Ceres, which makes it the fastest.
- The times are of one estimate on one core, with the start of CERES and EIGEN
  included.
