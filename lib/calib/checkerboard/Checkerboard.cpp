#include "Checkerboard.hpp"

#include <opencv2/imgproc.hpp>

#include "CheckerboardDetector.hpp"

namespace cartesian {

/******************************************************************************
 * CHECKERBOARD
 *****************************************************************************/

Checkerboard::Checkerboard(const timestamp_t &ts,
                           const int camera_id,
                           const CheckerboardConfig &config)
    : CalibTarget{"checkerboard",
                  ts,
                  camera_id,
                  config.target_id,
                  config.get_object_points()},
      config{config} {}

int Checkerboard::save(const fs::path &save_path) const {
  return CalibTarget::save_corners(save_path,
                                   {"rows " + std::to_string(config.rows),
                                    "cols " + std::to_string(config.cols),
                                    "square_size " +
                                        std::to_string(config.square_size)});
}

StatusOr<Checkerboard::Ptr> Checkerboard::load(const fs::path &data_path) {
  timestamp_t ts = 0;
  int camera_id = 0;
  std::string target_type;
  CheckerboardConfig config;
  std::map<std::string, std::string> fields;
  std::map<int, Vec2> corners;
  RETURN_IF_ERROR(CalibTarget::load(data_path,
                                    ts,
                                    camera_id,
                                    target_type,
                                    config.target_id,
                                    fields,
                                    corners));
  const char *path = data_path.c_str();
  if (target_type != "checkerboard") {
    return STATUS_ERROR("[%s] is not a checkerboard!", path);
  }
  RETURN_IF_ERROR(get_field(fields, "rows", config.rows));
  RETURN_IF_ERROR(get_field(fields, "cols", config.cols));
  RETURN_IF_ERROR(get_field(fields, "square_size", config.square_size));

  auto target = std::make_shared<Checkerboard>(ts, camera_id, config);
  for (const auto &[id, kp] : corners) {
    target->add(id, kp);
  }
  return target;
}

cv::Mat Checkerboard::draw(const cv::Mat &image,
                           const int marker_size,
                           const cv::Scalar &color) const {
  cv::Mat bgr;
  if (image.channels() == 1) {
    cv::cvtColor(image, bgr, cv::COLOR_GRAY2BGR);
  } else {
    bgr = image.clone();
  }

  for (const auto &[id, kp] : keypoints) {
    cv::circle(bgr, cv::Point2f(kp.x(), kp.y()), marker_size, color, 1);
  }
  return bgr;
}

} // namespace cartesian
