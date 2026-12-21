#pragma once

#include <string>

#include <opencv2/core.hpp>

#include "../core/DataType.hpp"

#include "TimelineEvent.hpp"

namespace cartesian {

struct CameraEvent : TimelineEvent {
  int camera_id = -1;
  std::string image_path;
  cv::Mat frame;

  CameraEvent(const timestamp_t ts_,
              const int camera_id_,
              const std::string &image_path_);

  CameraEvent(const timestamp_t ts_,
              const int camera_id_,
              const cv::Mat &frame_);

  virtual ~CameraEvent() = default;
};

} // namespace cartesian
