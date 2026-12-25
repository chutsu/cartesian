#pragma once

/**
 * Interpolation: values, quaternions, poses and timestamps.
 *
 * Contents:
 *
 * - Values and rotations:
 *   - `lerp`: Linear interpolation
 *   - `slerp`: Spherical linear interpolation of quaternions
 *
 * - Poses:
 *   - `interp_pose`: Pose between two poses
 *   - `interp_poses`: Poses at timestamps, interpolated
 *   - `closest_poses`: Poses closest to timestamps
 *   - `lerp_pose`: Pose at a timestamp between two timestamped poses
 *
 * - Timestamps and data:
 *   - `lerp_timestamps`: Timestamps of one signal within the range of another
 *   - `lerp_data`: Data interpolated at timestamps
 *
 * Examples:
 *
 *     lerp(a, b, 0.25);                // a + 0.25 * (b - a)
 *     slerp(q0, q1, 0.5);              // Rotation half way from q0 to q1
 *     interp_pose(T0, T1, 0.5);        // Translation lerp, rotation slerp
 *
 *     // The pose at `ts`, between the pose T0 at t0 and T1 at t1
 *     const Mat4 T = lerp_pose(t0, T0, t1, T1, ts);
 */

#include <deque>

#include "DataType.hpp"

namespace cartesian {

/*******************************************************************************
 * VALUES AND ROTATIONS
 ******************************************************************************/

/**
 * Linear interpolation between two points.
 *
 * @param[in] a First point
 * @param[in] b Second point
 * @param[in] t Unit number
 * @returns Linear interpolation
 */
template <typename T>
T lerp(const T &a, const T &b, const double t) {
  return a * (1.0 - t) + b * t;
}

/**
 * Slerp
 */
Quat slerp(const Quat &q_start, const Quat &q_end, const double alpha);

/*******************************************************************************
 * POSES
 ******************************************************************************/

/**
 * Interpolate between two poses `p0` and `p1` with parameter `alpha`.
 */
Mat4 interp_pose(const Mat4 &p0, const Mat4 &p1, const double alpha);

/**
 * Interpolate `poses` where each pose has a timestamp in `timestamps` and the
 * interpolation points in time are in `interp_ts`. The results are recorded
 * in `interp_poses`.
 * @returns 0 for success, -1 for failure
 */
void interp_poses(const timestamps_t &timestamps,
                  const Mat4s &poses,
                  const timestamps_t &interp_ts,
                  Mat4s &interped_poses,
                  const double threshold = 0.001);

/**
 * Get the closest pose in `poses` where each pose has a timestamp in
 * `timestamps` and the target points in time are in `target_ts`. The results
 * are recorded in `result`.
 * @returns 0 for success, -1 for failure
 */
void closest_poses(const timestamps_t &timestamps,
                   const Mat4s &poses,
                   const timestamps_t &interp_ts,
                   Mat4s &result);

/** Lerp pose */
Mat4 lerp_pose(const timestamp_t &t0,
               const Mat4 &pose0,
               const timestamp_t &t1,
               const Mat4 &pose1,
               const timestamp_t &t_lerp);

/*******************************************************************************
 * TIMESTAMPS AND DATA
 ******************************************************************************/

/**
 * Let `t0` and `t1` be timestamps from two signals. If one of them is measured
 * at a higher rate, the goal is to interpolate the lower rate signal so that
 * it aligns with the higher rate one.
 *
 * This function will determine which timestamp deque will become the reference
 * signal and the other will become the target signal. Based on this the
 * interpolation points will be based on the reference signal.
 *
 * Additionally, this function ensures the interpolation timestamps are
 * achievable by:
 *
 * - interp start > target start
 * - interp end < target end
 *
 * **Note**: This function will not include timestamps from the target
 * (lower-rate) signal. The returned interpolation timestamps only returns
 * **interpolation points** to match the reference signal (higher-rate).
 *
 * @returns Interpolation timestamps from two timestamp deques `t0` and `t1`.
 */
std::deque<timestamp_t> lerp_timestamps(const std::deque<timestamp_t> &t0,
                                        const std::deque<timestamp_t> &t1);

/**
 * Given the interpolation timestamps `lerp_ts`, target timestamps
 * `target_ts` and target data `target_data`. This function will:
 *
 * 1: Interpolate the `target_data` at the interpolation points defined by
 *    `target_ts`.
 * 2: Disgard data that are not in the target timestamp
 */
void lerp_data(const std::deque<timestamp_t> &lerp_ts,
               std::deque<timestamp_t> &target_ts,
               std::deque<Vec3> &target_data,
               const bool keep_old = false);

/**
 * Given two data signals with timestamps `ts0`, `vs0`, `ts1`, and `vs1`, this
 * function determines which data signal is at a lower rate and performs linear
 * interpolation inorder to synchronize against the higher rate data signal.
 *
 * The outcome of this function is that both data signals will have:
 *
 * - Same number of timestamps.
 * - Lower-rate data will be interpolated against the higher rate data.
 *
 * **Note**: This function will drop values from the start and end of both
 * signals inorder to synchronize them.
 */
void lerp_data(std::deque<timestamp_t> &ts0,
               std::deque<Vec3> &vs0,
               std::deque<timestamp_t> &ts1,
               std::deque<Vec3> &vs1);

} // namespace cartesian
