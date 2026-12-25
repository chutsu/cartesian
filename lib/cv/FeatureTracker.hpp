#pragma once
#include <map>
#include <set>

#include "../core/DataType.hpp"

#include "FeatureTrack.hpp"
#include "GridDetector.hpp"

namespace cartesian {

/**
 * Feature tracker of one camera: tracks the features of the previous image into
 * the next one with optical flow, rejects the outliers with RANSAC, and detects
 * new features with a `GridDetector` when too few are tracked.
 *
 *     FeatureTracker tracker;
 *     tracker.track_features(ts, image, camera, 100); // At most 100 features
 *     for (const size_t track_id : tracker.tracking) {
 *       const FeatureTrack &track = tracker.tracks.at(track_id);
 *       ...
 *     }
 */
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
