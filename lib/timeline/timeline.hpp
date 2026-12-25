#pragma once

/**
 * All the timeline headers. Include the headers you use instead, this header is
 * for the code that uses most of them.
 *
 * Contents:
 *
 * - CalibTargetEvent.hpp: Calibration target detected by a camera
 * - CameraEvent.hpp: Image of a camera
 * - ImuEvent.hpp: IMU measurement
 * - Timeline.hpp: Events ordered by timestamp
 * - TimelineEvent.hpp: Base of the events
 */

#include "CalibTargetEvent.hpp"
#include "CameraEvent.hpp"
#include "ImuEvent.hpp"
#include "Timeline.hpp"
#include "TimelineEvent.hpp"
