#pragma once
#include <map>
#include <vector>

#include "../camera/CameraGeometry.hpp"
#include "../core/DataType.hpp"

#include "SimTarget.hpp"

namespace cartesian {

/**
 * Random camera poses around a calibration board, T_TC in the frame of the
 * board, within a distance and a tilt of the board, optionally with the board
 * seen anywhere in the image, or only where it is seen whole.
 *
 *     SimPoseSampling sampling;
 *     sampling.seed = 42;
 *     sampling.num_poses = 50;
 *     sampling.min_dist = 0.5;  // [m]
 *     sampling.max_dist = 1.5;  // [m]
 *     sampling.max_tilt = 40.0; // [deg]
 *     const double theta = 85.0; // Max angle off the optical axis [deg]
 *     const auto poses =
 *         sampling.sample_poses_full_board(target, camera, theta);
 */
struct SimPoseSampling {
  /** A sampled camera pose */
  struct CameraPose {
    Mat4 T_TC; // Camera pose in the target frame
    double dist = 0.0;
    double tilt = 0.0; // [deg]
    double roll = 0.0; // [deg]
  };

  unsigned int seed = 0;
  int num_poses = 0;
  double min_dist = 0.0; // Distance to board center [m]
  double max_dist = 0.0;
  double max_tilt = 0.0; // Angle between board normal and camera position [deg]

  /** Sample camera poses T_TC looking at the board center from the front */
  std::vector<CameraPose> sample_poses(const double width,
                                       const double height) const;

  /**
   * Sample camera poses T_TC with the board center placed at a random image
   * location, so that the board is observed across the entire image. Image
   * locations further than `max_theta` [deg] off the optical axis are avoided.
   */
  std::vector<CameraPose> sample_poses_spread(const double width,
                                              const double height,
                                              const CameraGeometry &camera,
                                              const double max_theta) const;

  /** Check the whole board is seen by the camera, and within `max_theta` */
  static bool board_is_visible(const std::map<int, Vec3> &points,
                               const CameraPose &pose,
                               const CameraGeometry &camera,
                               const double max_theta);

  /** Sample poses, keeping only those where the whole board is visible */
  std::vector<CameraPose>
  sample_poses_full_board(const double width,
                          const double height,
                          const std::map<int, Vec3> &points,
                          const CameraGeometry &camera,
                          const double max_theta) const;

  /** Sample poses, keeping only those where the whole `target` is visible */
  std::vector<CameraPose> sample_poses_full_board(const SimTarget &target,
                                                  const CameraGeometry &camera,
                                                  const double max_theta) const;
};

} // namespace cartesian
