#pragma once

/**
 * All the sim headers. Include the headers you use instead, this header is for
 * the code that uses most of them.
 *
 * Contents:
 *
 * - SimCalib.hpp: Simulated camera and camera-IMU calibrations
 * - SimCamera.hpp: Ground truth cameras that see a field of view
 * - SimCircle.hpp: Sensor moving around a circle
 * - SimImu.hpp: IMU measurements along a trajectory
 * - SimPoseSampling.hpp: Random camera poses around a board
 * - SimRenderer.hpp: Images of a board seen by a camera
 * - SimTarget.hpp: Calibration boards to simulate
 * - SimTrajectory.hpp: Interface of a sensor trajectory
 * - SimVio.hpp: Simulated visual-inertial data
 */

#include "SimCalib.hpp"
#include "SimCamera.hpp"
#include "SimCircle.hpp"
#include "SimImu.hpp"
#include "SimPoseSampling.hpp"
#include "SimRenderer.hpp"
#include "SimTarget.hpp"
#include "SimTrajectory.hpp"
#include "SimVio.hpp"
