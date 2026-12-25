#pragma once

#include "../calib/CalibTarget.hpp"
#include "../core/DataType.hpp"

#include "TimelineEvent.hpp"

namespace cartesian {

/**
 * A calibration target, an AprilGrid, a checkerboard or a ChArUco board, as
 * the camera `camera_id` detected it in its image at a timestamp. Added with
 * `Timeline::add(ts, camera_id, target)`, the target id is the one of the
 * target. The detection may have no corners if the target was not seen, check
 * `calib_target->detected()`.
 *
 *     timeline.add(ts, camera_id, target);
 *
 *     if (auto target = dynamic_cast<CalibTargetEvent *>(event)) {
 *       if (target->calib_target->detected()) {
 *         calib.add_measurement(ts, target->camera_id, target->calib_target);
 *       }
 *     }
 */
struct CalibTargetEvent : TimelineEvent {
  int camera_id;                 ///< Camera that detected the target
  int target_id;                 ///< Id of the target
  CalibTarget::Ptr calib_target; ///< Detection of the target

  CalibTargetEvent(const timestamp_t ts_,
                   const int camera_id_,
                   const int target_id_,
                   const CalibTarget::Ptr &calib_target_);
};

} // namespace cartesian
