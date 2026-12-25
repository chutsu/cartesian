#pragma once
#include <map>

#include <opencv2/core.hpp>

#include "../camera/CameraGeometry.hpp"
#include "../core/DataType.hpp"

namespace cartesian {

/**
 * A feature tracked through the frames of one camera: its keypoint in each
 * frame, by timestamp, and the point it measures once there is one.
 *
 *     // The point of the track, if there is enough parallax
 *     Vec3 p_W;
 *     const double min_parallax_deg = 1.0;
 *     const double max_reproj_error = 3.0; // [px]
 *     if (track.triangulate(camera, T_WC_first, T_WC_last, min_parallax_deg,
 *                           max_reproj_error, p_W)) {
 *       ...
 *     }
 */
struct FeatureTrack {
  int camera_id = -1;   // Camera that tracks the feature
  size_t track_id = -1; // Id of the track, unique within its camera
  int point_id = -1;    // Id of the point, -1 if the track has none

  std::map<timestamp_t, cv::KeyPoint> keypoints; // Measurements (ts -> pixel)
  bool triangulated = false; // Point was triangulated, not just initialized

  /**
   * Triangulate the track from its first and last measurements, given the
   * camera poses T_WC at their times. Fails if there is not enough parallax
   * (`min_parallax_deg`), the point is behind a camera, or it reprojects more
   * than `max_reproj_error` [px] from the measurements.
   *
   * @return true with the point in the world frame in `p_W`, else false
   */
  bool triangulate(const CameraGeometry &camera_geom,
                   const Mat4 &T_WC_first,
                   const Mat4 &T_WC_last,
                   const double min_parallax_deg,
                   const double max_reproj_error,
                   Vec3 &p_W) const;
};

} // namespace cartesian
