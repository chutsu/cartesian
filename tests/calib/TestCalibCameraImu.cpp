#include <cmath>

#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "calib/CalibCameraImu.hpp"
#include "core/DataType.hpp"
#include "core/SO3.hpp"
#include "core/Transform.hpp"
#include "sim/SimCalib.hpp"
#include "timeline/timeline.hpp"

namespace cartesian {

// -----------------------------------------------------------------------
// Time delay test
// -----------------------------------------------------------------------

struct ExpResult {
  double estimated_delay;
  double abs_error;
  double final_cost;
  int num_iterations;
};

static ExpResult run_calibration(const double gt_time_delay,
                                 const bool estimate_time_delay = true,
                                 const double duration = 4.0) {
  SimCalib sim;
  sim.sim_camimu_calib(10.0, "fig8-horiz", 0.5, duration, gt_time_delay);

  CalibCameraImu calib;
  calib.verbose = false;
  calib.estimate_time_delay = estimate_time_delay;

  calib.add_target(sim.target_configs[0], sim.targets.at(0).extrinsic);
  for (auto &[camera_id, camera] : sim.cameras) {
    const auto &c = camera;
    const auto model = c.camera_model->type();
    const auto &res = c.resolution;
    const auto &ext = c.extrinsic;
    EXPECT_OK(calib.add_camera(c.camera_id, model, res, c.intrinsic, ext));
  }
  for (auto &[imu_id, imu] : sim.imus) {
    calib.add_imu(imu_id, imu.imu_params, imu.extrinsic);
  }

  auto timeline = sim.get_timeline();
  for (const auto &ts : timeline.timestamps) {
    for (const auto &event : timeline.getEvents(ts)) {
      if (auto target_event = dynamic_cast<CalibTargetEvent *>(event)) {
        const int cam_id = target_event->camera_id;
        calib.add_measurement(ts, cam_id, target_event->calib_target);
      }
      if (auto imu_event = dynamic_cast<ImuEvent *>(event)) {
        calib.add_measurement(ts, imu_event->acc, imu_event->gyr);
      }
    }
  }

  // clang-format off
  Mat4 T_C0S;
  T_C0S << 0.0, 1.0, 0.0, 0.1,
           1.0, 0.0, 0.0, 0.2,
           0.0, 0.0, 1.0, 0.3,
           0.0, 0.0, 0.0, 1.0;
  // clang-format on
  Vec7 imu_extrinsic = tf_vec(T_C0S);
  double *imu0_ext = calib.imu_geometries.at(0)->extrinsic.data();
  for (int i = 0; i < 7; i++) {
    imu0_ext[i] = imu_extrinsic[i];
  }
  calib.solve();

  // Form result
  ExpResult result;
  result.estimated_delay = calib.time_delay;
  result.abs_error = std::abs(calib.time_delay - gt_time_delay);
  result.final_cost = calib.final_cost;
  result.num_iterations = calib.num_iters;

  return result;
}

TEST(CalibCameraImu, test_time_delay_sim) {
  printf("\n");
  printf("  Estimated time delay\n");
  printf("  %s\n", std::string(44, '=').c_str());
  printf("  %-7s  %-10s  %-10s  %9s\n", "gt[ms]", "est[ms]", "err[ms]", "iter");
  printf("  %s\n", std::string(44, '-').c_str());

  const std::vector<double> delays = {0.002, 0.020};
  for (const double delay : delays) {
    const auto r = run_calibration(delay);
    const double gt_ms = delay * 1000;
    const double est_ms = r.estimated_delay * 1000.0;
    const double err_ms = r.abs_error * 1000.0;
    const int iters = r.num_iterations;
    printf("  %7.2f  %10.3f  %10.3f  %9d\n", gt_ms, est_ms, err_ms, iters);

    EXPECT_LT(r.abs_error, 0.005);
  }

  printf("  %s", std::string(44, '=').c_str());
  printf("\n\n");
}

TEST(CalibCameraImu, test_time_delay_not_estimated) {
  // Without the estimation the time delay stays where it started
  const auto r = run_calibration(0.020, false, 2.0);
  ASSERT_EQ(r.estimated_delay, 0.0);
}

} // namespace cartesian
