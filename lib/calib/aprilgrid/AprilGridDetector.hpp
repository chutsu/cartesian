#pragma once

#include "../../core/DataType.hpp"
#include "../CalibTargetDetector.hpp"

#include "AprilGrid.hpp"
#include "AprilGridConfig.hpp"

// AprilTags3 by Ed Olsen
extern "C" {
#include "apriltag/apriltag.h"
#include "apriltag/common/getopt.h"
#include "apriltag/tag36h11.h"
}

// AprilTags by Michael Kaess, Tag36h11.h needs TagDetector.h first
#include "ethz_apriltag/TagDetector.h"
#include "ethz_apriltag/Tag36h11.h"

namespace cartesian {

/**
 * AprilGrid Detector
 *
 * The refinement of the corners with cv::cornerSubPix is off by default, and
 * not recommended: the corners of both detectors come from lines fitted to
 * whole tag edges, which are more accurate than a local search around the
 * corner.
 *
 *     AprilGridDetector detector{config};
 *     detector.set_detector("olsen"); // "kaess" by default
 *     const auto grids = detector.detect(ts, camera_id, image);
 */
struct AprilGridDetector : CalibTargetDetector {
  // Settings
  int min_border_dist = 5;
  std::string detector_type = "kaess";
  std::map<int, AprilGridConfig> target_configs;
  std::map<int, int> target_lut; // tag_id, target_id

  // Form target lut
  void form_target_lut();

  // Ed Olsen's AprilTag detector
  apriltag_family_t *olsen_tf = nullptr;
  apriltag_detector_t *olsen_detector = nullptr;

  void olsen_setup();
  void olsen_cleanup();
  void olsen_detect(const cv::Mat &image,
                    std::vector<int> &tag_ids,
                    std::vector<int> &corner_indicies,
                    std::vector<Vec2> &keypoints);

  // Michale Kaess's AprilTag detector
  std::unique_ptr<ethz_apriltag::TagDetector> kaess_detector;

  void kaess_setup();
  void kaess_detect(const cv::Mat &image,
                    std::vector<int> &tag_ids,
                    std::vector<int> &corner_indicies,
                    std::vector<Vec2> &keypoints);

  /** Constructor / Destructor **/
  AprilGridDetector(const AprilGridConfig &target_config);
  AprilGridDetector(const std::map<int, AprilGridConfig> &target_configs);
  virtual ~AprilGridDetector();

  /** Set detector */
  void set_detector(const std::string &detector_type);

  /** Detect AprilGrid **/
  std::vector<CalibTarget::Ptr> detect(const timestamp_t ts,
                                       const int camera_id,
                                       const cv::Mat &image) override;
};

} // namespace cartesian
