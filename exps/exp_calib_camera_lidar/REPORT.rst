Camera-LiDAR calibration
========================

How close to a reference, how reliable and how fast are the methods of
``CalibCameraLidar``, and of the experiment's ``CalibCameraLidarExp``, on real
data of Livox LiDARs, from starts about the reference? Each method is an initial
guess and a refinement. The references are other calibrations, not a ground
truth, so an error from them is the error of the method and of the reference
together.

Setup
-----

+---------+--------------------------------------------------------------------+
| Setting | Value                                                              |
+=========+====================================================================+
| Starts  | 5 per dataset, the same for every method, about the reference: a   |
|         | rotation about a random axis up to 5 deg and a translation along a |
|         | random direction up to 0.1 m, uniform, seed 0                      |
+---------+--------------------------------------------------------------------+
| Failure | no result, or an error from the reference above 50 mm or 2 deg     |
+---------+--------------------------------------------------------------------+
| Time    | of the solve, the initial guess and the refinement, the views      |
|         | loaded before, on all the cores                                    |
+---------+--------------------------------------------------------------------+

Datasets:

+-------------------+----------------------------------------------------------+
| Dataset           | Description                                              |
+===================+==========================================================+
| koide3_avia       | koide3's Livox Avia bags of                              |
|                   | direct_visual_lidar_calibration, 5 still views of a      |
|                   | room, each scan accumulated into a dense cloud. The      |
|                   | reference is koide3's own result.                        |
+-------------------+----------------------------------------------------------+
| fast_calib_mid360 | FAST-Calib's Livox Mid-360 and a camera, 4 still views   |
|                   | of a board in a room, each scan accumulated, sparser     |
|                   | than the Avia's. The reference is our calibration on the |
|                   | board, its translation checked against the holes of the  |
|                   | board within 2 mm.                                       |
+-------------------+----------------------------------------------------------+

Initial guesses:

+---------------+--------------------------------------------------------------+
| Initial guess | How                                                          |
+===============+==============================================================+
| features      | ALIKED and LightGlue features matched between the LiDAR      |
|               | intensity, rendered from the start, and the images, and the  |
|               | extrinsic solved from the matches of all the views with PnP. |
|               | The default of ``CalibCameraLidar``.                         |
+---------------+--------------------------------------------------------------+

Refinements, at the blurs of the images 4, 2 and 1 px:

+------------+-----------------------------------------------------------------+
| Refinement | How                                                             |
+============+=================================================================+
| edges      | Least squares of the distance of the LiDAR edge points,         |
|            | occluding and intensity edges, to the Canny edges of the        |
|            | images, with a Cauchy loss. The refinement of                   |
|            | ``CalibCameraLidar``.                                           |
+------------+-----------------------------------------------------------------+
| NID        | The normalized information distance of the LiDAR intensities    |
|            | and the image values where the points project, with L-BFGS and  |
|            | a trust region, the visible points rendered again each round.   |
|            | In ``CalibCameraLidarExp`` only.                                |
+------------+-----------------------------------------------------------------+
| NGF        | Least squares of normalized gradient fields, 1 - (n_L . n_I)^2  |
|            | of the directions of the gradients of the LiDAR, intensity or   |
|            | depth, and of the image. In ``CalibCameraLidarExp`` only.       |
+------------+-----------------------------------------------------------------+

Results
-------

The error of each result from the reference, a dot a start, the bar the median
of the results that did not fail, the dotted line the failure threshold. The
errors beyond the plot are drawn at its top.

koide3_avia
~~~~~~~~~~~

.. image:: images/errors_koide3_avia.png
   :width: 100%
   :alt: Errors from the reference of koide3_avia, by method

Starts 38 - 84 mm and 0.9 - 4.5 deg from the reference.

+-------------+--------+-----------+-----------+----------+---------+----------+
| Method      | Failed | Trans.    | Trans.    | Rot. 50% | NID 50% | Time 50% |
|             |        | 50% [mm]  | max [mm]  | [deg]    |         | [s]      |
+=============+========+===========+===========+==========+=========+==========+
| features +  | 0 / 5  | 1.5       | 3.8       | 0.045    | 0.96203 | 25       |
| edges       |        |           |           |          |         |          |
+-------------+--------+-----------+-----------+----------+---------+----------+
| features +  | 0 / 5  | 3.0       | 4.5       | 0.063    | 0.96185 | 23       |
| NID         |        |           |           |          |         |          |
+-------------+--------+-----------+-----------+----------+---------+----------+
| features +  | 1 / 5  | 2.4       | 2.8       | 0.065    | 0.96198 | 23       |
| NGF         |        |           |           |          |         |          |
+-------------+--------+-----------+-----------+----------+---------+----------+

The mean offset of the results that did not fail from the reference, in the
frame of the reference, and their spread about it, the rms of their distances to
the mean. A method that ends at the same place from every start has a small
spread, whatever its offset.

+------------------+--------------------+-------------+
| Method           | Mean offset [mm]   | Spread [mm] |
+==================+====================+=============+
| features + edges | [-0.1, -1.1, -0.6] | 1.7         |
+------------------+--------------------+-------------+
| features + NID   | [-2.5, -0.2, -1.4] | 1.4         |
+------------------+--------------------+-------------+
| features + NGF   | [-1.0, -1.5, +0.1] | 1.5         |
+------------------+--------------------+-------------+

fast_calib_mid360
~~~~~~~~~~~~~~~~~

.. image:: images/errors_fast_calib_mid360.png
   :width: 100%
   :alt: Errors from the reference of fast_calib_mid360, by method

Starts 38 - 84 mm and 0.9 - 4.5 deg from the reference.

+-------------+--------+-----------+-----------+----------+---------+----------+
| Method      | Failed | Trans.    | Trans.    | Rot. 50% | NID 50% | Time 50% |
|             |        | 50% [mm]  | max [mm]  | [deg]    |         | [s]      |
+=============+========+===========+===========+==========+=========+==========+
| features +  | 5 / 5  | -         | -         | -        | -       | 63       |
| edges       |        |           |           |          |         |          |
+-------------+--------+-----------+-----------+----------+---------+----------+
| features +  | 0 / 5  | 11.4      | 13.2      | 0.416    | 0.95652 | 25       |
| NID         |        |           |           |          |         |          |
+-------------+--------+-----------+-----------+----------+---------+----------+
| features +  | 0 / 5  | 17.8      | 18.8      | 0.695    | 0.95678 | 15       |
| NGF         |        |           |           |          |         |          |
+-------------+--------+-----------+-----------+----------+---------+----------+

The mean offset of the results that did not fail from the reference, in the
frame of the reference, and their spread about it, the rms of their distances to
the mean. A method that ends at the same place from every start has a small
spread, whatever its offset.

+----------------+---------------------+-------------+
| Method         | Mean offset [mm]    | Spread [mm] |
+================+=====================+=============+
| features + NID | [+9.6, +5.4, -1.5]  | 2.3         |
+----------------+---------------------+-------------+
| features + NGF | [+4.9, +17.3, +1.7] | 0.7         |
+----------------+---------------------+-------------+

Notes
-----

- The NID is computed for every method, after the initial guess and at the
  result, so the NID of the results compares the methods without a reference. A
  lower NID is not a more accurate extrinsic, the NID is flat near its minimum.
- The edges are of two kinds, the occluding edges of the depths of the LiDAR and
  the Canny edges of its rendered intensities. Where the intensities are noisy,
  as of the Mid-360, most of the intensity edges are noise, each near some edge
  of a textured image, so the residuals cannot tell them from the real ones, and
  the edges can diverge, as on ``fast_calib_mid360``. Without the intensity
  edges they do not diverge there, but are about ten times less accurate on
  ``koide3_avia``.
- The feature matching renders the LiDAR intensities, a dense scan renders like
  a photograph, a sparse one less so, and the matches of the PnP are not precise
  enough to stay in the refinement, the refinement is on the edges, the NID or
  the gradients alone.
