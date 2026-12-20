#pragma once

#include "../calib/CalibTarget.hpp"
#include "../core/Core.hpp"

#include "TimelineEvent.hpp"

namespace cartesian {

struct CalibTargetEvent : TimelineEvent {
  int camera_id;
  int target_id;
  CalibTargetPtr calib_target;

  CalibTargetEvent(const timestamp_t ts_,
                   const int camera_id_,
                   const int target_id_,
                   const CalibTargetPtr &calib_target_);

  virtual ~CalibTargetEvent() = default;
};

} // namespace cartesian
