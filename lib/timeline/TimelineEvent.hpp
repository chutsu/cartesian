#pragma once

#include <string>

#include "../core/DataType.hpp"

namespace cartesian {

/**
 * The base of the events of a `Timeline`: the type of the event, the name of
 * its class, e.g. "ImuEvent", and its timestamp. The timeline creates the
 * events with `Timeline::add` and owns them, it deletes them when it is
 * destroyed, so an event pointer is valid as long as its timeline is.
 *
 * Read the events of a timestamp with `Timeline::getEvents`, and cast them to
 * the type of the event to get its data, a `CameraEvent`, an `ImuEvent`, a
 * `CalibTargetEvent` or a `LidarEvent`:
 *
 *     for (TimelineEvent *event : timeline.getEvents(ts)) {
 *       if (auto camera = dynamic_cast<CameraEvent *>(event)) {
 *         ...
 *       } else if (auto imu = dynamic_cast<ImuEvent *>(event)) {
 *         ...
 *       } else if (auto target = dynamic_cast<CalibTargetEvent *>(event)) {
 *         ...
 *       } else if (auto lidar = dynamic_cast<LidarEvent *>(event)) {
 *         ...
 *       }
 *     }
 */
struct TimelineEvent {
  std::string type; ///< Class of the event, e.g. "ImuEvent"
  timestamp_t ts;   ///< Timestamp [ns]

  TimelineEvent();
  TimelineEvent(const std::string &type_, const timestamp_t &ts_);
  virtual ~TimelineEvent() = default;
};

} // namespace cartesian
