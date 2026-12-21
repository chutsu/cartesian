#include "AprilGridDetector.hpp"

#include <algorithm>
#include <cmath>

#include "../../core/Macros.hpp"

namespace cartesian {

AprilGridDetector::AprilGridDetector(const AprilGridConfig &target_config) {
  target_configs[target_config.target_id] = target_config;
  form_target_lut();
  olsen_setup();
  kaess_setup();
}

AprilGridDetector::AprilGridDetector(
    const std::map<int, AprilGridConfig> &target_configs)
    : target_configs{target_configs} {
  form_target_lut();
  olsen_setup();
  kaess_setup();
}

AprilGridDetector::~AprilGridDetector() { olsen_cleanup(); }

void AprilGridDetector::form_target_lut() {
  for (const auto &[target_id, target_config] : target_configs) {
    const int tag_id_offset = target_config.tag_id_offset;
    const int num_tags = target_config.tag_rows * target_config.tag_cols;
    const int tag_id_end = tag_id_offset + num_tags;

    for (int tag_id = tag_id_offset; tag_id < tag_id_end; ++tag_id) {
      if (target_lut.count(tag_id)) {
        const int lut_id = target_lut[tag_id];
        FATAL("tag_id: %d already exists in target_id: %d!", tag_id, lut_id);
      }

      target_lut[tag_id] = target_id;
    }
  }
}

void AprilGridDetector::olsen_setup() {
  olsen_tf = tag36h11_create();

  olsen_detector = apriltag_detector_create();
  olsen_detector->quad_decimate = 1.0;
  olsen_detector->quad_sigma = 0.0; // Blur
  olsen_detector->nthreads = 2;
  olsen_detector->debug = 0;
  olsen_detector->refine_edges = 1;

  apriltag_detector_add_family(olsen_detector, olsen_tf);
}

void AprilGridDetector::olsen_cleanup() {
  apriltag_detector_destroy(olsen_detector);
  tag36h11_destroy(olsen_tf);
}

void AprilGridDetector::olsen_detect(const cv::Mat &image,
                                     std::vector<int> &tag_ids,
                                     std::vector<int> &corner_indicies,
                                     std::vector<Vec2> &keypoints) {
  assert(image.channels() == 1);
  const int image_width = image.cols;
  const int image_height = image.rows;

  // Make an image_u8_t header for the Mat data
  const int32_t stride = image.step[0];
  image_u8_t im = {image_width, image_height, stride, image.data};

  // Detector tags
  zarray_t *detections = apriltag_detector_detect(olsen_detector, &im);
  for (int i = 0; i < zarray_size(detections); i++) {
    apriltag_detection_t *det;
    zarray_get(detections, i, &det);

    // Check tag id
    // if (det->id < 0 || det->id >= (tag_rows_ * tag_cols_)) {
    //   continue;
    // }

    // Check if too close to image bounds
    bool bad_tag = false;
    for (int i = 0; i < 4; i++) {
      bad_tag |= det->p[i][0] < min_border_dist;
      bad_tag |= det->p[i][0] > image_width - min_border_dist;
      bad_tag |= det->p[i][1] < min_border_dist;
      bad_tag |= det->p[i][1] > image_height - min_border_dist;
      if (bad_tag) {
        break;
      }
    }

    tag_ids.push_back(det->id); // Bottom left
    tag_ids.push_back(det->id); // Bottom right
    tag_ids.push_back(det->id); // Top right
    tag_ids.push_back(det->id); // Top left

    corner_indicies.push_back(0); // Bottom left
    corner_indicies.push_back(1); // Bottom right
    corner_indicies.push_back(2); // Top right
    corner_indicies.push_back(3); // Top left

    // apriltag has the center of pixel (0, 0) at (0.5, 0.5), shift the corners
    // to our convention (and OpenCV's), where it is at (0, 0)
    const Vec2 half_pixel{0.5, 0.5};
    keypoints.push_back(Vec2{det->p[0][0], det->p[0][1]} - half_pixel); // BL
    keypoints.push_back(Vec2{det->p[1][0], det->p[1][1]} - half_pixel); // BR
    keypoints.push_back(Vec2{det->p[2][0], det->p[2][1]} - half_pixel); // TR
    keypoints.push_back(Vec2{det->p[3][0], det->p[3][1]} - half_pixel); // TL
  }
  apriltag_detections_destroy(detections);
}

void AprilGridDetector::kaess_setup() {
  using ethz_apriltag::TagDetector;
  kaess_detector = std::make_unique<TagDetector>(ethz_apriltag::tagCodes36h11);
}

void AprilGridDetector::kaess_detect(const cv::Mat &image,
                                     std::vector<int> &tag_ids,
                                     std::vector<int> &corner_indicies,
                                     std::vector<Vec2> &keypoints) {
  assert(image.channels() == 1);
  const int image_width = image.cols;
  const int image_height = image.rows;

  const auto detections = kaess_detector->extractTags(image);
  for (const auto &tag : detections) {
    // Check detection
    if (tag.good == false) {
      continue;
    }

    // Check tag id
    // if (tag.id < 0 || tag.id >= (tag_rows_ * tag_cols_)) {
    //   continue;
    // }

    // Check if too close to image bounds
    bool bad_tag = false;
    for (int i = 0; i < 4; i++) {
      bad_tag |= tag.p[i].first < min_border_dist;
      bad_tag |= tag.p[i].first > image_width - min_border_dist;
      bad_tag |= tag.p[i].second < min_border_dist;
      bad_tag |= tag.p[i].second > image_height - min_border_dist;
      if (bad_tag) {
        break;
      }
    }

    tag_ids.push_back(tag.id); // Bottom left
    tag_ids.push_back(tag.id); // Bottom right
    tag_ids.push_back(tag.id); // Top right
    tag_ids.push_back(tag.id); // Top left

    corner_indicies.push_back(0); // Bottom left
    corner_indicies.push_back(1); // Bottom right
    corner_indicies.push_back(2); // Top right
    corner_indicies.push_back(3); // Top left

    keypoints.emplace_back(tag.p[0].first, tag.p[0].second); // Bottom left
    keypoints.emplace_back(tag.p[1].first, tag.p[1].second); // Bottom right
    keypoints.emplace_back(tag.p[2].first, tag.p[2].second); // Top right
    keypoints.emplace_back(tag.p[3].first, tag.p[3].second); // Top left
  }
}

void AprilGridDetector::set_detector(const std::string &detector_type) {
  this->detector_type = detector_type;
}

std::vector<CalibTarget::Ptr> AprilGridDetector::detect(const timestamp_t ts,
                                                        const int camera_id,
                                                        const cv::Mat &image) {
  // Detect AprilTags
  std::vector<int> tag_ids;
  std::vector<int> corner_indicies;
  std::vector<Vec2> keypoints;
  if (detector_type == "kaess") {
    kaess_detect(image, tag_ids, corner_indicies, keypoints);
  } else if (detector_type == "olsen") {
    olsen_detect(image, tag_ids, corner_indicies, keypoints);
  } else {
    throw std::runtime_error("Invalid detector type! " + detector_type);
  }

  // Refine the corners of the tags of the targets that refine their corners,
  // in a window of about half a module (a tag is 10 modules wide for kaess,
  // with a 2 module black border, and 8 for olsen)
  const double modules = (detector_type == "kaess") ? 10.0 : 8.0;
  for (size_t i = 0; i + 3 < keypoints.size(); i += 4) {
    const auto lut = target_lut.find(tag_ids[i]);
    if (lut == target_lut.end()) {
      continue;
    }
    if (target_configs.at(lut->second).refine_corners == false) {
      continue;
    }

    const double side = (keypoints[i + 1] - keypoints[i]).norm();
    const int window = static_cast<int>(std::round(0.6 * side / modules));
    const int half_window = std::clamp(window, 2, 8);
    const auto begin = keypoints.begin() + i;
    std::vector<Vec2> corners(begin, begin + 4);

    refine_corners_subpix(image, corners, half_window, half_window);
    std::copy(corners.begin(), corners.end(), keypoints.begin() + i);
  }

  // Form AprilGrids
  std::map<int, AprilGrid::Ptr> aprilgrids;
  for (const auto &[target_id, target_config] : target_configs) {
    const auto config = target_configs[target_id];
    aprilgrids[target_id] = std::make_shared<AprilGrid>(ts, camera_id, config);
  }

  // Add measurement
  for (size_t i = 0; i < tag_ids.size(); ++i) {
    const auto tag_id = tag_ids[i];
    if (target_lut.count(tag_id) == 0) {
      continue;
    }

    const auto target_id = target_lut[tag_id];
    const auto corner_index = corner_indicies[i];
    aprilgrids[target_id]->add(tag_id, corner_index, keypoints[i]);
  }

  // Form result
  std::vector<CalibTarget::Ptr> result;
  for (const auto &[target_id, target] : aprilgrids) {
    result.push_back(target);
  }

  return result;
}

} // namespace cartesian
