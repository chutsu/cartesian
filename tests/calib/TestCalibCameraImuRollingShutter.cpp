#include <cmath>
#include <fstream>

#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "calib/CalibCameraImu.hpp"
#include "calib/LissajousTrajectory.hpp"
#include "core/DataType.hpp"
#include "core/Time.hpp"
#include "core/Transform.hpp"
#include "sim/SimCalib.hpp"
#include "timeline/timeline.hpp"

namespace cartesian {

/**
 * Camera views of camera 0 with a rolling shutter, a point on the row `v` is
 * captured `readout * v / height` after the first row, which is at the image
 * timestamp. The row of a point depends on the pose it is captured at, so the
 * row is found by iterating.
 */
static void simulate_rolling_shutter_views(const SimCalib &sim,
                                           const double duration,
                                           const double readout,
                                           Timeline &timeline) {
  const auto target_config = sim.target_configs.at(0);
  const Mat4 T_WT0 = sim.target_poses.at(0);
  const Mat4 T_TO = target_config.get_center_relative_pose();
  const double w = target_config.get_width_height().x();
  const double h = target_config.get_width_height().y();
  const double R = 0.5;
  const double T = duration;
  const LissajousTrajectory traj{"fig8-horiz", 0, T_WT0, T_TO, w, h, R, T};

  const auto &camera = sim.cameras.at(0);
  const double height = camera.resolution.y();
  const Mat4 T_C0C0 = tf(camera.extrinsic);

  for (const auto &[ts, _] : sim.camera_poses) {
    // The trajectory is only defined for [0, duration], the last rows of the
    // last frames would be captured after it
    if (ts + sec2ts(readout) > sec2ts(duration)) {
      continue;
    }

    auto target = std::make_shared<AprilGrid>(ts, 0, target_config);

    for (int tag_id = 0; tag_id < target_config.get_num_tags(); ++tag_id) {
      for (int corner = 0; corner < 4; ++corner) {
        const Vec3 p_Tj = target_config.get_object_point(tag_id, corner);

        // Row of the point and the pose at its capture time
        double row = 0.0;
        Vec2 z{0.0, 0.0};
        bool visible = true;
        for (int iter = 0; iter < 5; ++iter) {
          const timestamp_t ts_row = ts + sec2ts(readout * row / height);
          const Mat4 T_WS = traj.get_pose(ts_row);
          const Mat4 T_CiTj = T_C0C0.inverse() * T_WS.inverse() * T_WT0;
          const Vec3 p_Ci = tf_point(T_CiTj, p_Tj);
          const auto &model = camera.camera_model;
          const auto &res = camera.resolution;
          if (model->project(res, camera.intrinsic, p_Ci, z) != 0) {

            visible = false;
            break;
          }
          row = z.y();
        }

        if (visible) {
          target->add(tag_id, corner, z);
        }
      }
    }

    timeline.add(ts, 0, target);
  }
}

struct ReadoutResult {
  double readout_time;
  double time_delay;
  double final_cost;
};

static ReadoutResult run_calibration(const double gt_readout,
                                     const bool estimate_readout_time,
                                     const double duration = 4.0,
                                     const double initial_readout = 0.0) {
  SimCalib sim;
  sim.sim_camimu_calib(10.0, "fig8-horiz", 0.5, duration, 0.0);

  // Rolling shutter views of camera 0, and the imu of the simulation
  Timeline timeline;
  simulate_rolling_shutter_views(sim, duration, gt_readout, timeline);
  for (const auto &[ts, _] : sim.imu_acc) {
    timeline.add(ts, sim.imu_acc.at(ts), sim.imu_gyr.at(ts));
  }

  CalibCameraImu calib;
  calib.verbose = false;
  calib.estimate_time_delay = true;
  calib.estimate_readout_time = estimate_readout_time;
  calib.readout_time = initial_readout;

  calib.add_target(sim.target_configs[0], sim.targets.at(0).extrinsic);
  const auto &camera = sim.cameras.at(0);
  const auto &c = camera;
  const auto model = c.camera_model->type();
  const auto &res = c.resolution;
  const auto &ext = c.extrinsic;
  EXPECT_OK(calib.add_camera(c.camera_id, model, res, c.intrinsic, ext));
  for (auto &[imu_id, imu] : sim.imus) {
    calib.add_imu(imu_id, imu.imu_params, imu.extrinsic);
  }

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
  const Vec7 imu_extrinsic = tf_vec(T_C0S);
  double *imu0_ext = calib.imu_geometries.at(0)->extrinsic.data();
  for (int i = 0; i < 7; i++) {
    imu0_ext[i] = imu_extrinsic[i];
  }
  calib.solve();

  const double cost = calib.final_cost;
  return ReadoutResult{calib.readout_time, calib.time_delay, cost};
}

TEST(CalibCameraImu, readout_time_is_not_estimated_by_default) {
  const auto r = run_calibration(0.03, false, 2.0);
  ASSERT_EQ(r.readout_time, 0.0);
}

TEST(CalibCameraImu, readout_time_needs_the_time_delay) {
  CalibCameraImu calib;
  calib.verbose = false;
  calib.estimate_time_delay = false;
  calib.estimate_readout_time = true;

  SimCalib sim;
  sim.sim_camimu_calib(10.0, "fig8-horiz", 0.5, 2.0, 0.0);
  calib.add_target(sim.target_configs[0], sim.targets.at(0).extrinsic);
  const auto &camera = sim.cameras.at(0);
  const auto &c = camera;
  const auto model = c.camera_model->type();
  const auto &res = c.resolution;
  const auto &ext = c.extrinsic;
  ASSERT_OK(calib.add_camera(c.camera_id, model, res, c.intrinsic, ext));
  for (auto &[imu_id, imu] : sim.imus) {
    calib.add_imu(imu_id, imu.imu_params, imu.extrinsic);
  }

  Timeline timeline;
  simulate_rolling_shutter_views(sim, 2.0, 0.0, timeline);
  for (const auto &[ts, _] : sim.imu_acc) {
    timeline.add(ts, sim.imu_acc.at(ts), sim.imu_gyr.at(ts));
  }

  auto add_measurements = [&]() {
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
  };
  EXPECT_DEATH(add_measurements(), "estimate_time_delay");
}

TEST(CalibCameraImu, readout_time_sim) {
  printf("\n");
  printf("  Estimated readout time\n");
  printf("  %s\n", std::string(60, '=').c_str());
  const char *fmt = "  %-8s  %-10s  %-10s  %-10s  %-12s\n";
  printf(fmt, "gt[ms]", "est[ms]", "err[ms]", "td[ms]", "cost");
  printf("  %s\n", std::string(60, '-').c_str());

  const std::vector<double> readouts = {0.0, 0.03};
  for (const double gt : readouts) {
    const auto r = run_calibration(gt, true);
    const double gt_ms = gt * 1000.0;
    const double est_ms = r.readout_time * 1000.0;
    const double err_ms = std::abs(r.readout_time - gt) * 1000.0;
    const double td_ms = r.time_delay * 1000.0;
    const double cost = r.final_cost;
    const char *fmt = "  %8.2f  %10.3f  %10.3f  %10.3f  %12.4e\n";
    printf(fmt, gt_ms, est_ms, err_ms, td_ms, cost);
    EXPECT_NEAR(r.readout_time, gt, 0.005);
  }
  printf("  %s\n\n", std::string(60, '=').c_str());
}

TEST(CalibCameraImu, known_readout_time_is_held_constant) {
  // The readout time of the camera is known, it is used but not estimated
  const double gt = 0.03;
  const auto known = run_calibration(gt, false, 4.0, gt);
  const auto without = run_calibration(gt, false);
  const double known_cost = known.final_cost;
  const double without_cost = without.final_cost;
  const char *fmt = "\n  cost with known readout %.4e, without %.4e\n\n";
  printf(fmt, known_cost, without_cost);
  ASSERT_EQ(known.readout_time, gt);
  ASSERT_LT(known.final_cost, without.final_cost);
}

TEST(CalibCameraImu, readout_time_lowers_the_cost_of_a_rolling_shutter) {
  const double gt = 0.03;
  const auto with = run_calibration(gt, true);
  const auto without = run_calibration(gt, false);
  const double with_cost = with.final_cost;
  const double without_cost = without.final_cost;
  const char *fmt = "\n  cost with readout %.4e, without %.4e\n\n";
  printf(fmt, with_cost, without_cost);
  ASSERT_LT(with.final_cost, without.final_cost);
}

/** Write a config with a target only, so that no data is loaded */
static std::string write_config(const std::string &name,
                                const std::string &readout_time_line) {
  const fs::path dir = fs::temp_directory_path() / "cartesian_readout_config";
  fs::create_directories(dir);
  const fs::path path = dir / (name + ".yaml");

  std::ofstream config{path};
  config << "data_path: \"" << dir.string() << "\"\n";
  config << readout_time_line << "\n";
  config << "target0:\n";
  config << "  target_type: \"aprilgrid\"\n";
  config << "  tag_rows: 6\n";
  config << "  tag_cols: 6\n";
  config << "  tag_size: 0.088\n";
  config << "  tag_spacing: 0.3\n";
  return path.string();
}

TEST(CalibCameraImu, readout_time_from_config) {
  CalibCameraImu calib;
  ASSERT_OK(calib.load(write_config("with", "readout_time: 0.02")));
  ASSERT_TRUE(calib.estimate_readout_time);
  ASSERT_NEAR(calib.readout_time, 0.02, 1e-12);
}

TEST(CalibCameraImu, known_readout_time_from_config) {
  const char *lines = "readout_time: 0.02\nestimate_readout_time: false";
  CalibCameraImu calib;
  ASSERT_OK(calib.load(write_config("known", lines)));
  ASSERT_FALSE(calib.estimate_readout_time);
  ASSERT_NEAR(calib.readout_time, 0.02, 1e-12);
  ASSERT_TRUE(calib.use_readout_time());
}

TEST(CalibCameraImu, estimate_readout_time_from_config) {
  const char *lines = "readout_time: 0.02\nestimate_readout_time: true";
  CalibCameraImu estimated;
  ASSERT_OK(estimated.load(write_config("estimate", lines)));
  ASSERT_TRUE(estimated.estimate_readout_time);
  ASSERT_NEAR(estimated.readout_time, 0.02, 1e-12);

  // Without an initial value it starts at 0
  const char *line = "estimate_readout_time: true";
  CalibCameraImu from_zero;
  ASSERT_OK(from_zero.load(write_config("from_zero", line)));
  ASSERT_TRUE(from_zero.estimate_readout_time);
  ASSERT_EQ(from_zero.readout_time, 0.0);
}

TEST(CalibCameraImu, no_readout_time_in_config_is_a_global_shutter) {
  CalibCameraImu calib;
  ASSERT_OK(calib.load(write_config("without", "")));
  ASSERT_FALSE(calib.estimate_readout_time);
  ASSERT_EQ(calib.readout_time, 0.0);
  ASSERT_FALSE(calib.use_readout_time());
}

TEST(CalibCameraImu, invalid_readout_time_in_config) {
  const char *negative = "readout_time: -0.01";
  CalibCameraImu calib_negative;
  ASSERT_NOT_OK(calib_negative.load(write_config("negative", negative)));

  const char *large = "readout_time: 0.5";
  CalibCameraImu calib_large;
  ASSERT_NOT_OK(calib_large.load(write_config("large", large)));
}

} // namespace cartesian
