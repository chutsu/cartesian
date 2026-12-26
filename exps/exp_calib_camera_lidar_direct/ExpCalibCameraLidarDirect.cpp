/**
 * Camera-LiDAR calibration without a target, on real data
 *
 * Calibrates the extrinsic T_CL of a LiDAR with `CalibCameraLidarDirect`,
 * from a config of the camera `cam0`, the guess `lidar0.extrinsic`, and the
 * views in `<data_path>/cam0/data/<ts>.png` and `lidar0/data/<ts>.pcd`. Prints
 * the progress, the result and its change from the guess.
 *
 * With --jackknife, calibrates again without each view, for the spread of
 * the extrinsic, its standard deviation. With --search, searches the
 * rotation of the guess first, only its translation is used.
 *
 * Usage: exp_calib_camera_lidar_direct <config.yaml> [--jackknife] [--search]
 */
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "calib/CalibCameraLidarDirect.hpp"
#include "core/Geometry.hpp"
#include "core/LinearAlgebra.hpp"
#include "core/Transform.hpp"

using namespace cartesian;

/** The tangent of T about T_ref, [dr, dalpha] [m, rad] */
static Vec6 tangent(const Mat4 &T_ref, const Mat4 &T) {
  const Mat3 dC = tf_rot(T_ref).transpose() * tf_rot(T);
  const Eigen::AngleAxisd aa{dC};
  Vec6 d;
  d << tf_trans(T) - tf_trans(T_ref), aa.angle() * aa.axis();
  return d;
}

/** Calibrate without each view of `calib`, the spread of the extrinsic */
static int jackknife(const CalibCameraLidarDirect &calib, const Mat4 &T_CL) {
  const int n = calib.views.size();
  std::vector<Vec6> deltas;
  printf("\n# view left out, dr [mm], dalpha [deg]\n");
  for (int k = 0; k < n; k++) {
    CalibCameraLidarDirect without = calib;
    without.verbose = false;
    without.views.erase(without.views.begin() + k);
    const Status solved = without.solve();
    if (solved.ok() == false) {
      printf("%d: %s\n", k, solved.error.c_str());
      continue;
    }
    const Vec6 d = tangent(T_CL, tf(without.extrinsic));
    deltas.push_back(d);
    const std::string dr = vec2str(Vec3{1000.0 * d.head<3>()}, false);
    const std::string da = vec2str(rad2deg(Vec3{d.tail<3>()}), false);
    printf("%d: %s %s\n", k, dr.c_str(), da.c_str());
  }

  // The jackknife standard deviation, sqrt((m - 1) / m * sum (d - mean)^2)
  const int m = deltas.size();
  Vec6 mean = Vec6::Zero();
  for (const auto &d : deltas) {
    mean += d / m;
  }
  Vec6 var = Vec6::Zero();
  for (const auto &d : deltas) {
    var += (d - mean).cwiseProduct(d - mean) * (m - 1.0) / m;
  }
  const Vec6 std = var.cwiseSqrt();
  const std::string r = vec2str(Vec3{1000.0 * std.head<3>()});
  const std::string alpha = vec2str(rad2deg(Vec3{std.tail<3>()}));
  printf("jackknife std: r [mm] %s, ", r.c_str());
  printf("alpha [deg] %s\n", alpha.c_str());
  return 0;
}

int main(int argc, char *argv[]) {
  bool jack = false;
  bool search = false;
  bool ok = (argc >= 2);
  for (int i = 2; i < argc; i++) {
    const std::string arg = argv[i];
    jack |= (arg == "--jackknife");
    search |= (arg == "--search");
    ok &= (arg == "--jackknife" || arg == "--search");
  }
  if (ok == false) {
    printf("Usage: %s <config.yaml> [--jackknife] [--search]\n", argv[0]);
    return -1;
  }

  CalibCameraLidarDirect calib;
  calib.verbose = true;
  calib.init_search = search;
  const Status loaded = calib.load(argv[1]);
  if (loaded.ok() == false) {
    printf("%s\n", loaded.error.c_str());
    return -1;
  }
  printf("views: %zu\n", calib.views.size());

  const Vec7 guess = calib.extrinsic;
  const Status solved = calib.solve();
  if (solved.ok() == false) {
    printf("%s\n", solved.error.c_str());
    return -1;
  }

  // The result, its change from the guess, and T_LC
  const Mat4 T_CL = tf(calib.extrinsic);
  const Mat4 dT = tf_inv(tf(guess)) * T_CL;
  const double dr = tf_trans(dT).norm();
  const double dalpha = rad2deg(Eigen::AngleAxisd(tf_rot(dT)).angle());
  printf("nid: %.5f -> %.5f\n", calib.initial_nid, calib.final_nid);
  printf("T_CL: %s\n", vec2str(calib.extrinsic).c_str());
  printf("T_LC: %s\n", vec2str(tf_vec(tf_inv(T_CL))).c_str());
  printf("from the guess: %.4f m, %.3f deg\n", dr, dalpha);
  if (jack) {
    CalibCameraLidarDirect from_guess = calib;
    from_guess.extrinsic = guess;
    return jackknife(from_guess, T_CL);
  }
  return 0;
}
