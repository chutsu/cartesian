#include "Timeline.hpp"

#include <iterator>

#include "../calib/CalibTarget.hpp"

#include "CalibTargetEvent.hpp"
#include "CameraEvent.hpp"
#include "ImuEvent.hpp"
#include "LidarEvent.hpp"

namespace cartesian {

Timeline::~Timeline() {
  for (auto &kv : data) {
    delete kv.second;
  }
}

void Timeline::add(const timestamp_t &ts,
                   const int camera_id,
                   const std::string &image_path) {
  timestamps.insert(ts);
  data.insert({ts, new CameraEvent{ts, camera_id, image_path}});
}

void Timeline::add(const timestamp_t &ts,
                   const int camera_id,
                   const cv::Mat &image) {
  timestamps.insert(ts);
  data.insert({ts, new CameraEvent{ts, camera_id, image}});
}

void Timeline::add(const timestamp_t &ts, const Vec3 &acc, const Vec3 &gyr) {
  timestamps.insert(ts);
  data.insert({ts, new ImuEvent{ts, acc, gyr}});
}

void Timeline::add(const timestamp_t &ts,
                   const int camera_id,
                   const CalibTarget::Ptr &calib_target) {
  const int target_id = calib_target->target_id;
  timestamps.insert(ts);
  const auto &target = calib_target;
  data.insert({ts, new CalibTargetEvent{ts, camera_id, target_id, target}});
}

void Timeline::add(const timestamp_t &ts,
                   const int lidar_id,
                   const LidarScan::Ptr &scan) {
  timestamps.insert(ts);
  data.insert({ts, new LidarEvent{ts, lidar_id, scan}});
}

int Timeline::getNumEvents(const timestamp_t &ts) {
  const auto range = data.equal_range(ts);
  return std::distance(range.first, range.second);
}

std::vector<TimelineEvent *> Timeline::getEvents(const timestamp_t &ts) const {
  std::vector<TimelineEvent *> events;

  const auto range = data.equal_range(ts);
  for (auto it = range.first; it != range.second; it++) {
    events.push_back(it->second);
  }

  return events;
}
} // namespace cartesian
