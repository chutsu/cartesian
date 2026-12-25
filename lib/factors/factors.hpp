#pragma once

/**
 * All the factors headers. Include the headers you use instead, this header is
 * for the code that uses most of them.
 *
 * Contents:
 *
 * - BetweenFactor.hpp: Relative pose of two poses
 * - CalibCameraFactor.hpp: Reprojection of a target point, camera calibration
 * - CalibCameraImuFactor.hpp: Reprojection of a target point, camera-IMU
 * - CameraFactor.hpp: Reprojection of a point
 * - Factor.hpp: Base of the factors
 * - GnssFactor.hpp: Antenna position and baseline heading
 * - ImuFactor.hpp: Preintegrated IMU measurements between two states
 * - LidarPlaneFactor.hpp: Distance of a LiDAR point to a target plane
 * - MarginalizationFactor.hpp: Prior of marginalized parameters
 * - ParamBlock.hpp: Types of the parameter blocks
 */

#include "BetweenFactor.hpp"
#include "CalibCameraFactor.hpp"
#include "CalibCameraImuFactor.hpp"
#include "CameraFactor.hpp"
#include "Factor.hpp"
#include "GnssFactor.hpp"
#include "ImuFactor.hpp"
#include "LidarPlaneFactor.hpp"
#include "MarginalizationFactor.hpp"
#include "ParamBlock.hpp"
