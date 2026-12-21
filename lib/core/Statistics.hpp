#pragma once

#include <map>
#include <random>
#include <vector>

#include "DataType.hpp"

namespace cartesian {

/******************************************************************************
 *                                STATISTICS
 *****************************************************************************/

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

} // namespace cartesian
