#include <gtest/gtest.h>

#include "core/DataType.hpp"
#include "timeline/CalibTargetEvent.hpp"
#include "timeline/CameraEvent.hpp"
#include "timeline/ImuEvent.hpp"
#include "timeline/LidarEvent.hpp"
#include "timeline/Timeline.hpp"
#include "timeline/TimelineEvent.hpp"

namespace cartesian {

TEST(Timeline, timeline_event) {
  const std::string event_type = "event_t";
  const timestamp_t event_ts = 0;
  TimelineEvent event(event_type, event_ts);
}

TEST(Timeline, CameraEvent) {
  const timestamp_t ts = 0;
  const int camera_id = 0;
  const std::string image_path = "";
  CameraEvent event(ts, camera_id, image_path);
}

TEST(Timeline, ImuEvent) {
  const timestamp_t ts = 0;
  const Vec3 acc{0.0, 0.0, 0.0};
  const Vec3 gyr{0.0, 0.0, 0.0};
  ImuEvent event(ts, acc, gyr);
}

TEST(Timeline, CalibTargetEvent) {
  const timestamp_t ts = 0;
  const int camera_id = 0;
  const int target_id = 0;
  const CalibTarget::Ptr calib_target;
  CalibTargetEvent event(ts, camera_id, target_id, calib_target);
}

TEST(Timeline, LidarEvent) {
  auto scan = std::make_shared<LidarScan>();
  scan->ts = 10;
  scan->points.emplace_back(1.0, 2.0, 3.0);

  Timeline timeline;
  timeline.add(scan->ts, 1, scan);
  const auto events = timeline.getEvents(10);
  ASSERT_EQ(events.size(), 1);
  const auto lidar = dynamic_cast<LidarEvent *>(events[0]);
  ASSERT_NE(lidar, nullptr);
  ASSERT_EQ(lidar->type, "LidarEvent");
  ASSERT_EQ(lidar->lidar_id, 1);
  ASSERT_EQ(lidar->scan, scan); // Shared, not copied
}

} // namespace cartesian
