#include "Charuco.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/aruco_dictionary.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>

namespace cartesian {

/******************************************************************************
 * CHARUCO
 *****************************************************************************/

Charuco::Charuco(const timestamp_t &ts,
                 const int camera_id,
                 const CharucoConfig &config)
    : CalibTarget{"charuco",
                  ts,
                  camera_id,
                  config.target_id,
                  config.get_object_points()},
      config{config} {}

int Charuco::save(const fs::path &save_path) const {
  const auto rows = std::to_string(config.rows);
  const auto cols = std::to_string(config.cols);
  const auto square_size = std::to_string(config.square_size);
  const auto marker_size = std::to_string(config.marker_size);

  std::vector<std::string> fields;
  fields.push_back("rows " + rows);
  fields.push_back("cols " + cols);
  fields.push_back("square_size " + square_size);
  fields.push_back("marker_size " + marker_size);
  fields.push_back("dictionary " + config.dictionary);
  return CalibTarget::save_corners(save_path, fields);
}

StatusOr<Charuco::Ptr> Charuco::load(const fs::path &data_path) {
  timestamp_t ts = 0;
  int camera_id = 0;
  std::string target_type;
  CharucoConfig config;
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
  if (target_type != "charuco") {
    return STATUS_ERROR("[%s] is not a charuco board!", path);
  }
  RETURN_IF_ERROR(get_field(fields, "rows", config.rows));
  RETURN_IF_ERROR(get_field(fields, "cols", config.cols));
  RETURN_IF_ERROR(get_field(fields, "square_size", config.square_size));
  RETURN_IF_ERROR(get_field(fields, "marker_size", config.marker_size));
  RETURN_IF_ERROR(get_field(fields, "dictionary", config.dictionary));
  RETURN_IF_ERROR(config.check_dictionary());

  auto target = std::make_shared<Charuco>(ts, camera_id, config);
  for (const auto &[id, kp] : corners) {
    target->add(id, kp);
  }
  return target;
}

cv::Mat Charuco::draw(const cv::Mat &image,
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
