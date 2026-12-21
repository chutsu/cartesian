#include <gtest/gtest.h>

#include "core/DataType.hpp"
#include "core/Logger.hpp"
#include "core/Transform.hpp"
#include "sim/SimCalib.hpp"

namespace cartesian {

TEST(SimCalib, construct) {
  // Camera rate [Hz], sampling range, z offset and number of samples
  const double rate = 10.0;
  const double sx = 1.0;
  const double sy = 1.0;
  const double sz = 0.3;
  const double sz_offset = 1.0;
  const int nx = 2;
  const int ny = 2;
  const int nz = 1;

  SimCalib sim;
  sim.sim_camera_calib(rate, sx, sy, sz, sz_offset, nx, ny, nz);

  bool debug = false;
  if (debug) {
    std::vector<Vec3> pose_points;
    std::vector<Vec3> pose_colors;
    std::vector<double> pose_radii;
    for (const auto &[ts, pose] : sim.camera_poses) {
      pose_points.push_back(tf_trans(pose));
      pose_colors.emplace_back(255.0, 0.0, 0.0);
      pose_radii.emplace_back(0.01);
    }

    Logger log;
    log.log_poses("/world/camera_poses", sim.camera_poses, 0.1);
    log.log_trajectory("/world/camera_trajectory", sim.camera_poses);
    const auto &target = sim.target_configs.at(0);
    log.log_target("/world/calib_target", target, sim.target_poses.at(0));

    // log.log_points("/world/candidate_camera_poses",
    //                pose_points,
    //                pose_colors,
    //                pose_radii);
    sim.save("/tmp/sim_calib_camera");
  }
}

} // namespace cartesian
