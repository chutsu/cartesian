#pragma once

/**
 * All the calib headers. Include the headers you use instead, this header is
 * for the code that uses most of them.
 *
 * Contents:
 *
 * - aprilgrid/AprilGrid.hpp: AprilGrid detected in an image
 * - aprilgrid/AprilGridConfig.hpp: Config of an AprilGrid
 * - aprilgrid/AprilGridDetector.hpp: AprilGrid detector
 * - charuco/Charuco.hpp: ChArUco board detected in an image
 * - charuco/CharucoConfig.hpp: Config of a ChArUco board
 * - charuco/CharucoDetector.hpp: ChArUco detector
 * - checkerboard/Checkerboard.hpp: Checkerboard detected in an image
 * - checkerboard/CheckerboardConfig.hpp: Config of a checkerboard
 * - checkerboard/CheckerboardDetector.hpp: Checkerboard detector
 * - CalibCamera.hpp: Camera calibrator
 * - CalibCameraImu.hpp: Camera-IMU calibrator
 * - CalibCameraLidar.hpp: Camera-LiDAR calibrator, LiDAR extrinsics
 * - CalibCameraLidarDirect.hpp: Camera-LiDAR calibrator without a target
 * - CalibInit.hpp: Initial estimates of a calibration
 * - CalibProblem.hpp: Calibration problem, the base of the calibrators
 * - CalibTarget.hpp: Base of the calibration targets
 * - CalibTargetChain.hpp: Transforms between the targets
 * - CalibTargetConfig.hpp: Base of the target configs
 * - CalibTargetDetector.hpp: Base of the target detectors
 * - CalibTargetGeometry.hpp: Geometry of a target in a problem
 * - CameraChain.hpp: Transforms between the cameras
 * - LissajousTrajectory.hpp: Lissajous trajectory in front of a target
 * - SolvePnp.hpp: Pose of a camera relative to a target
 */

#include "aprilgrid/AprilGrid.hpp"
#include "aprilgrid/AprilGridConfig.hpp"
#include "aprilgrid/AprilGridDetector.hpp"
#include "charuco/Charuco.hpp"
#include "charuco/CharucoConfig.hpp"
#include "charuco/CharucoDetector.hpp"
#include "checkerboard/Checkerboard.hpp"
#include "checkerboard/CheckerboardConfig.hpp"
#include "checkerboard/CheckerboardDetector.hpp"
#include "CalibCamera.hpp"
#include "CalibCameraImu.hpp"
#include "CalibCameraLidar.hpp"
#include "CalibCameraLidarDirect.hpp"
#include "CalibInit.hpp"
#include "CalibProblem.hpp"
#include "CalibTarget.hpp"
#include "CalibTargetChain.hpp"
#include "CalibTargetConfig.hpp"
#include "CalibTargetDetector.hpp"
#include "CalibTargetGeometry.hpp"
#include "CameraChain.hpp"
#include "LissajousTrajectory.hpp"
#include "SolvePnp.hpp"
