#pragma once

/**
 * All the core headers. Include the headers you use instead, this header is
 * for the code that uses most of them. Each header starts with a docstring
 * with its contents and examples, or documents its class if it has only one.
 *
 * Contents:
 *
 * - Algebra.hpp: signs, float comparison, binomial coefficients, ranges
 * - Colormap.hpp: RGB colors of values in [0, 1]
 * - Data.hpp: binary parsing, CSV files, containers, saving and loading poses
 * - DataType.hpp: vector, matrix, quaternion and timestamp types
 * - Filesystem.hpp: opening, counting the lines of and copying files
 * - Geometry.hpp: angles, 2D lines and circles, latitudes and longitudes
 * - Interpolation.hpp: values, quaternions, poses and timestamps
 * - LinearAlgebra.hpp: creating, converting and decomposing matrices
 * - Logger.hpp: logging to the rerun viewer
 * - Macros.hpp: logging, fatal errors and terminal colors
 * - NelderMead.hpp: minimizing a function without its derivatives
 * - OpenCv.hpp: images and keypoints, and tracking keypoints
 * - Plane.hpp: planes, and fitting them to point clouds
 * - SE3.hpp: the Lie group of the poses
 * - SO3.hpp: the Lie group of the rotations, and the hand-eye rotation
 * - Statistics.hpp: random numbers, statistics, aligning trajectories
 * - Status.hpp: errors at runtime, returned instead of thrown
 * - StatusOr.hpp: a value, or the error of an operation that failed
 * - Time.hpp: timestamps, timers and a profiler
 * - Transform.hpp: transforms, rotations, euler angles and quaternions
 * - TransformChain.hpp: transforms between frames along chains of frames
 * - YamlConfig.hpp: parsing settings from YAML files
 */

#include "Algebra.hpp"
#include "Colormap.hpp"
#include "Data.hpp"
#include "DataType.hpp"
#include "Filesystem.hpp"
#include "Geometry.hpp"
#include "Interpolation.hpp"
#include "LinearAlgebra.hpp"
#include "Logger.hpp"
#include "Macros.hpp"
#include "NelderMead.hpp"
#include "OpenCv.hpp"
#include "Plane.hpp"
#include "SE3.hpp"
#include "SO3.hpp"
#include "Statistics.hpp"
#include "Status.hpp"
#include "StatusOr.hpp"
#include "Time.hpp"
#include "Transform.hpp"
#include "TransformChain.hpp"
#include "YamlConfig.hpp"
