#pragma once

#include "../calib/CalibTarget.hpp"
#include "../core/DataType.hpp"

#include "TimelineEvent.hpp"

namespace cartesian {

struct CalibTargetEvent : TimelineEvent {
  int camera_id;
  int target_id;
  CalibTarget::Ptr calib_target;

  CalibTargetEvent(const timestamp_t ts_,
                   const int camera_id_,
                   const int target_id_,
                   const CalibTarget::Ptr &calib_target_);

  virtual ~CalibTargetEvent() = default;
};

} // namespace cartesian
