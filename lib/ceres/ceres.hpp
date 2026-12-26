#pragma once

/**
 * All the ceres headers. Include the headers you use instead, this header is
 * for the code that uses most of them.
 *
 * Contents:
 *
 * - CeresBlock.hpp: Factor added to a Ceres problem
 * - CeresCovariance.hpp: Covariance of the parameters of a problem
 * - CeresFactor.hpp: Ceres cost function of a factor
 * - PoseManifold.hpp: Manifold of the poses
 * - SolverSummary.hpp: Summary of a solve, uncertainty of the parameters
 * - TiltManifold.hpp: Manifold of the tilt of a pose
 */

#include "CeresBlock.hpp"
#include "CeresCovariance.hpp"
#include "CeresFactor.hpp"
#include "PoseManifold.hpp"
#include "SolverSummary.hpp"
#include "TiltManifold.hpp"
