#pragma once

#include <string>

#include <opencv2/core.hpp>

#include "../core/DataType.hpp"

#include "TimelineEvent.hpp"

namespace cartesian {

/**
 * An image of the camera `camera_id` at a timestamp, added with
 * `Timeline::add(ts, camera_id, image_path)` or `(ts, camera_id, image)`. The
 * event has either the path of the image file, `image_path`, so that a long
 * sequence does not hold all its images in memory, or the image itself,
 * `frame`, the other one is empty.
 *
 *     timeline.add(ts, 0, "/data/cam0/data/1403636579763555584.png");
 *
 *     if (auto camera = dynamic_cast<CameraEvent *>(event)) {
 *       cv::Mat image = camera->frame;
 *       if (image.empty()) {
 *         image = cv::imread(camera->image_path, cv::IMREAD_GRAYSCALE);
 *       }
 *       swf.add_camera_frame(camera->ts, camera->camera_id, image);
 *     }
 */
struct CameraEvent : TimelineEvent {
  int camera_id = -1;     ///< Camera of the image
  std::string image_path; ///< Path of the image file, or empty
  cv::Mat frame;          ///< Image, or empty if there is a path

  CameraEvent(const timestamp_t ts_,
              const int camera_id_,
              const std::string &image_path_);

  CameraEvent(const timestamp_t ts_,
              const int camera_id_,
              const cv::Mat &frame_);
};

} // namespace cartesian
