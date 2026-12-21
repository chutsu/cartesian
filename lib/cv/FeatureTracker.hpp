#pragma once
#include <map>
#include <set>

#include "../core/DataType.hpp"

#include "FeatureTrack.hpp"
#include "GridDetector.hpp"

namespace cartesian {

/** Feature tracker of one camera */
struct FeatureTracker {
  GridDetector detector;
  cv::Mat image_km1;
  std::map<size_t, FeatureTrack> tracks;
  std::set<size_t> tracking;
  size_t next_track_id = 0;

  /**
   * Track the features of the previous image into `image` taken at `ts`, with
   * optical flow and RANSAC to reject outliers, then detect new features to
   * start tracks when fewer than 70% of `max_features` are being tracked
   */
  void track_features(const timestamp_t ts,
                      const cv::Mat &image,
                      const CameraGeometry &camera_geom,
                      const int max_features);
};

} // namespace cartesian
