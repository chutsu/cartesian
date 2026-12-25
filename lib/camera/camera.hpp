#pragma once

/**
 * All the camera headers. Include the headers you use instead, this header is
 * for the code that uses most of them.
 *
 * Contents:
 *
 * - BrownConrady4.hpp: Pinhole, radial-tangential distortion of 4 coefficients
 * - BrownConrady5.hpp: Pinhole, radial-tangential distortion of 5 coefficients
 * - CameraGeometry.hpp: Camera, its model, intrinsics and extrinsic
 * - CameraModel.hpp: Interface of the camera models
 * - DoubleSphere.hpp: Double sphere model
 * - EUCM.hpp: Extended unified camera model
 * - KannalaBrandt4.hpp: Fisheye, equidistant distortion of 4 coefficients
 * - KannalaBrandt5.hpp: Fisheye, equidistant distortion of 5 coefficients
 * - Mei4.hpp: Unified model, radial-tangential distortion of 4
 * - Mei5.hpp: Unified model, radial-tangential distortion of 5
 * - Pinhole.hpp: Pinhole model, without distortion
 * - UCM.hpp: Unified camera model
 */

#include "BrownConrady4.hpp"
#include "BrownConrady5.hpp"
#include "CameraGeometry.hpp"
#include "CameraModel.hpp"
#include "DoubleSphere.hpp"
#include "EUCM.hpp"
#include "KannalaBrandt4.hpp"
#include "KannalaBrandt5.hpp"
#include "Mei4.hpp"
#include "Mei5.hpp"
#include "Pinhole.hpp"
#include "UCM.hpp"
