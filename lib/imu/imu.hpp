#pragma once

/**
 * All the imu headers. Include the headers you use instead, this header is for
 * the code that uses most of them.
 *
 * Contents:
 *
 * - ImuBiases.hpp: Accelerometer and gyroscope biases
 * - ImuBuffer.hpp: Buffer of timestamped measurements
 * - ImuGeometry.hpp: IMU, its parameters and extrinsic
 * - ImuParams.hpp: Noise of an IMU and the gravity
 * - ImuPreintegrate.hpp: Preintegration of IMU measurements
 */

#include "ImuBiases.hpp"
#include "ImuBuffer.hpp"
#include "ImuGeometry.hpp"
#include "ImuParams.hpp"
#include "ImuPreintegrate.hpp"
