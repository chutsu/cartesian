#pragma once

/**
 * Statistics: random numbers, statistics of values and vectors, and aligning
 * trajectories.
 *
 * Contents:
 *
 * - Random numbers:
 *   - `randi`: Random integer
 *   - `randf`: Random number, uniform between two bounds
 *   - `mvn`: Sample of a normal distribution in 3D
 *   - `gauss_normal`: Sample of the standard normal distribution
 *
 * - Statistics:
 *   - `sum`: Sum
 *   - `median`: Median
 *   - `max`: Maximum
 *   - `mean`: Mean, also per coordinate of vectors
 *   - `var`: Sample variance, also per coordinate
 *   - `stddev`: Sample standard deviation, also per coordinate
 *   - `rmse`: Root mean square, also per coordinate
 *
 * - Trajectories:
 *   - `align_trajectory`: Rigid transform of a trajectory to the ground truth
 *   - `trajectory_rmse`: Position RMSE after aligning a trajectory
 *
 * Examples:
 *
 *     randf(1.0, -1.0);                // Uniform in [-1, 1], upper bound first
 *     mean(x);                         // Also median(), var(), stddev()
 *     rmse(residuals);
 *     mean(points);                    // Per coordinate of Vec2s and Vec3s
 *
 *     // Rigid transform of the estimate to the ground truth, by timestamp
 *     const Mat4 T = align_trajectory(est, gnd);
 *     const double error = trajectory_rmse(est, gnd);
 *
 *     std::default_random_engine engine{42};
 *     const Vec3 noise = mvn(engine, Vec3::Zero(), Vec3{0.1, 0.1, 0.1});
 */

#include <map>
#include <random>
#include <vector>

#include "DataType.hpp"

namespace cartesian {

/*******************************************************************************
 * RANDOM NUMBERS
 ******************************************************************************/

/**
 * Create random integer
 *
 * @param[in] ub Upper bound
 * @param[in] lb Lower bound
 * @return Random integer
 */
int randi(const int ub, const int lb);

/**
 * Create random double
 *
 * @param[in] ub Upper bound
 * @param[in] lb Lower bound
 * @return Random floating point
 */
double randf(const double ub, const double lb);

/**
 * Multivariate normal.
 */
Vec3 mvn(std::default_random_engine &engine,
         const Vec3 &mu = Vec3{0.0, 0.0, 0.0},
         const Vec3 &stdev = Vec3{1.0, 1.0, 1.0});

/**
 * Gassian normal.
 * http://c-faq.com/lib/gaussian.html
 */
double gauss_normal();

/*******************************************************************************
 * STATISTICS
 ******************************************************************************/

/**
 * Sum values in vector.
 *
 * @param[in] x Array of numbers
 * @return Sum of vector
 */
double sum(const std::vector<double> &x);

/** Calculate median given an array of numbers */
double median(const std::vector<double> &v);

/** Max */
double max(const std::vector<double> &x);

/** Mean */
double mean(const std::vector<double> &x);

/** Mean */
Vec2 mean(const Vec2s &x);

/** Mean */
Vec3 mean(const Vec3s &x);

/** Variance */
double var(const std::vector<double> &x);

/** Variance */
Vec2 var(const Vec2s &vecs);

/** Variance */
Vec3 var(const Vec3s &vecs);

/** Standard Deviation */
double stddev(const std::vector<double> &x);

/** Standard Deviation */
Vec2 stddev(const Vec2s &x);

/** Standard Deviation */
Vec3 stddev(const Vec3s &x);

/** Root Mean Squared Error.  */
double rmse(const std::vector<double> &x);

/** Root Mean Squared Error.  */
Vec2 rmse(const Vec2s &vecs);

/** Root Mean Squared Error.  */
Vec3 rmse(const Vec3s &vecs);

/*******************************************************************************
 * TRAJECTORIES
 ******************************************************************************/

/**
 * Rigid transform T that aligns the estimated positions `est` to the ground
 * truth `gnd`, so that `T * p_est` is close to `p_gnd`. Only the timestamps
 * that are in both are used, and there is no scale, the estimate is metric.
 */
Mat4 align_trajectory(const std::map<timestamp_t, Vec3> &est,
                      const std::map<timestamp_t, Vec3> &gnd);

/**
 * Position error [m], root mean squared, of the estimated positions `est`
 * after they are rigidly aligned to the ground truth `gnd`. Only the
 * timestamps that are in both are used.
 */
double trajectory_rmse(const std::map<timestamp_t, Vec3> &est,
                       const std::map<timestamp_t, Vec3> &gnd);

} // namespace cartesian
