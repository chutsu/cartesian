#include <gtest/gtest.h>

#include "calib/CalibProblem.hpp"
#include "calib/CalibTargetGeometry.hpp"
#include "camera/CameraGeometry.hpp"
#include "camera/CameraModel.hpp"
#include "core/DataType.hpp"
#include "core/LinearAlgebra.hpp"
#include "core/Transform.hpp"
#include "factors/CalibCameraImuFactor.hpp"
#include "imu/ImuGeometry.hpp"
#include "imu/ImuParams.hpp"

namespace cartesian {

static Vec7 setup_sensor_pose() {
  // Imu pose in world frame: T_WS
  // clang-format off
  Mat4 T_WS;
  T_WS <<  1.0, 0.0, 0.0, 0.001,
           0.0, 1.0, 0.0, 0.002,
           0.0, 0.0, 1.0, 0.003,
           0.0, 0.0, 0.0, 1.0;
  T_WS = tf_perturb_rot(T_WS, 0.01, 1);
  auto sensor_pose = tf_vec(T_WS);
  // ^ Note: Due to numerical stability issues the translation component
  // cannot be 0 for checking jacobians
  // clang-format on

  return sensor_pose;
}

static Vec7 setup_target_pose() {
  // Target pose: T_WT0
  // clang-format off
  Mat4 T_WT0;
  T_WT0 << 0.0,  0.0, -1.0, 0.5,
          -1.0,  0.0,  0.0, 0.01,
           0.0,  1.0,  0.0, 0.01,
           0.0,  0.0,  0.0, 1.0;
  T_WT0 = tf_perturb_rot(T_WT0, 0.01, 2);
  auto target_pose = tf_vec(T_WT0);
  // clang-format on

  return target_pose;
}

static Vec7 setup_target_extrinsic() {
  // Target extrinsics: T_T0Tj
  // clang-format off
  Mat4 T_T0Tj;
  T_T0Tj << 1.0, 0.0, 0.0, 0.01,
            0.0, 1.0, 0.0, 0.02,
            0.0, 0.0, 1.0, 0.03,
            0.0, 0.0, 0.0, 1.0;
  T_T0Tj = tf_perturb_rot(T_T0Tj, 0.01, 1);
  auto extrinsic = tf_vec(T_T0Tj);
  // clang-format on

  return extrinsic;
}

static Vec7 setup_camera_extrinsic() {
  // Camera extrinsics: T_C0Ci
  // clang-format off
  Mat4 T_C0Ci;
  T_C0Ci << 1.0, 0.0, 0.0, -0.01,
           0.0, 1.0, 0.0, 0.0,
           0.0, 0.0, 1.0, 0.0,
           0.0, 0.0, 0.0, 1.0;
  T_C0Ci = tf_perturb_rot(T_C0Ci, 0.01, 2);
  auto camera_extrinsic = tf_vec(T_C0Ci);
  // clang-format on

  return camera_extrinsic;
}

static Vec7 setup_imu_extrinsic() {
  // Imu extrinsics: T_C0S
  // clang-format off
  Mat4 T_C0S;
  T_C0S <<  0.0, -1.0,  0.0, 0.01,
            0.0,  0.0, -1.0, 0.01,
            1.0,  0.0,  0.0, 0.01,
            0.0,  0.0,  0.0, 1.0;
  T_C0S = tf_perturb_rot(T_C0S, -0.01, 2);
  auto imu_extrinsic = tf_vec(T_C0S);
  // clang-format on

  return imu_extrinsic;
}

static ImuGeometry::Ptr setup_imu_geometry(const int imu_id,
                                           const Vec7 &extrinsic) {
  ImuParams imu_params;
  imu_params.acc_noise_density = 0.08;
  imu_params.gyr_noise_density = 0.004;
  imu_params.bias_walk_acc = 0.00004;
  imu_params.bias_walk_gyr = 2.0e-6;

  return std::make_shared<ImuGeometry>(imu_id, imu_params, extrinsic);
}

static CameraGeometry::Ptr setup_camera_geometry(const int camera_index,
                                                 const Vec7 &extrinsic) {
  const Vec2i resolution{752, 480};
  const std::string camera_model = "BrownConrady4";

  // Intrinsic
  const double fx = 458.654;
  const double fy = 457.296;
  const double cx = 367.215;
  const double cy = 248.375;
  const double k1 = -0.28340811;
  const double k2 = 0.07395907;
  const double p1 = 0.00019359;
  const double p2 = 1.76187114e-05;

  VecX intrinsic;
  intrinsic.resize(8);
  intrinsic << fx, fy, cx, cy, k1, k2, p1, p2;

  const int id = camera_index;
  const auto &model = camera_model;
  return *CameraGeometry::create(id, model, resolution, intrinsic, extrinsic);
}

static AprilGridConfig setup_aprilgrid_config() {
  AprilGridConfig config;
  config.target_id = 0;
  config.tag_rows = 10;
  config.tag_cols = 10;
  config.tag_size = 0.08;
  config.tag_spacing = 0.3;
  config.tag_id_offset = 0;
  return config;
}

static CalibTargetGeometry::Ptr
setup_target_geometry(const AprilGridConfig &config, const Vec7 &extrinsic) {
  return std::make_shared<CalibTargetGeometry>(config.target_id,
                                               extrinsic,
                                               config.get_object_points());
}

static void
simulate_camera_measurements(const AprilGridConfig &config,
                             const CalibTargetGeometry::Ptr &target_geometry,
                             const CameraGeometry::Ptr &camera_geometry,
                             const Vec7 sensor_pose,
                             const Vec7 target_pose,
                             const Vec7 imu_extrinsic,
                             std::vector<int> &point_ids,
                             Vec2s &keypoints,
                             Vec3s &object_points) {
  // Get camera parameters
  const auto res = camera_geometry->resolution;
  const auto camera = camera_geometry->camera_model;
  const auto params = camera_geometry->intrinsic;
  const Vec7 camera_extrinsic = camera_geometry->extrinsic;

  // Get target parameters
  const Vec7 target_extrinsic = target_geometry->extrinsic;
  const AprilGrid aprilgrid{0, 0, config};
  const int tag_rows = aprilgrid.get_tag_rows();
  const int tag_cols = aprilgrid.get_tag_cols();

  // Form fiducial target to camera pose T_CiF
  const Mat4 T_SW = tf(sensor_pose).inverse();
  const Mat4 T_WT0 = tf(target_pose);
  const Mat4 T_T0Tj = tf(target_extrinsic);
  const Mat4 T_C0S = tf(imu_extrinsic);
  const Mat4 T_CiC0 = tf(camera_extrinsic).inverse();
  const Mat4 T_CiTj = T_CiC0 * T_C0S * T_SW * T_WT0 * T_T0Tj;

  // Simulate camera measurements
  for (int tag_id = 0; tag_id < (tag_rows * tag_cols); ++tag_id) {
    for (int corner_index = 0; corner_index < 4; ++corner_index) {
      const Vec3 p_Tj = config.get_object_point(tag_id, corner_index);
      const Vec3 p_Ci = tf_point(T_CiTj, p_Tj);
      Vec2 z{0.0, 0.0};
      if (camera->project(res, params, p_Ci, z) != 0) {
        continue;
      }

      point_ids.push_back(tag_id * 4 + corner_index);
      object_points.push_back(p_Tj);
      keypoints.push_back(z);
    }
  }
}

/** Check the standard factor of the camera `camera_geometry` */
static void check_standard_factor(const CameraGeometry::Ptr &camera_geometry) {
  // Setup
  auto target_config = setup_aprilgrid_config();
  auto sensor_pose = setup_sensor_pose();
  auto target_pose = setup_target_pose();
  auto imu_extrinsic = setup_imu_extrinsic();
  auto imu_geometry = setup_imu_geometry(0, imu_extrinsic);
  auto target_extrinsic = setup_target_extrinsic();
  auto target_geometry = setup_target_geometry(target_config, target_extrinsic);

  // Simulate camera measurements
  std::vector<int> point_ids;
  Vec2s keypoints;
  Vec3s object_points;
  simulate_camera_measurements(target_config,
                               target_geometry,
                               camera_geometry,
                               sensor_pose,
                               target_pose,
                               imu_extrinsic,
                               point_ids,
                               keypoints,
                               object_points);

  // Create residual block
  Mat2 covar = eye(2);
  const CalibCameraImuFactor::Mode mode = CalibCameraImuFactor::STANDARD;
  const timestamp_t ts_km1 = 0;
  const timestamp_t ts_k = 1e9;
  double time_delay = 0.0; // Not used
  auto res = CalibCameraImuFactor::create(mode,
                                          ts_km1,
                                          ts_k,
                                          camera_geometry,
                                          imu_geometry,
                                          target_geometry,
                                          sensor_pose.data(), // T_WS at k-1
                                          sensor_pose.data(), // T_WS at k
                                          target_pose.data(), // T_WT0
                                          &time_delay,
                                          point_ids[0],
                                          keypoints[0], // z_k
                                          covar);

  // Check residual size and parameter block sizes
  auto block_sizes = res->get_param_sizes();
  ASSERT_EQ(res->num_residuals, 2);
  ASSERT_EQ(block_sizes[0], 7); // Sensor pose
  ASSERT_EQ(block_sizes[1], 7); // Target pose
  ASSERT_EQ(block_sizes[2], 3); // Target point
  ASSERT_EQ(block_sizes[3], 7); // Target extrinsic
  ASSERT_EQ(block_sizes[4], 7); // Imu extrinsic
  ASSERT_EQ(block_sizes[5], 7); // Camera extrinsic
  ASSERT_EQ(block_sizes[6], camera_geometry->intrinsic.size()); // Camera

  // Check param pointers
  auto param_ptrs = res->get_param_ptrs();
  ASSERT_EQ(param_ptrs[0], sensor_pose.data());
  ASSERT_EQ(param_ptrs[1], target_pose.data());
  ASSERT_EQ(param_ptrs[2], target_geometry->points[point_ids[0]].data());
  ASSERT_EQ(param_ptrs[3], target_geometry->extrinsic.data());
  ASSERT_EQ(param_ptrs[4], imu_geometry->extrinsic.data());
  ASSERT_EQ(param_ptrs[5], camera_geometry->extrinsic.data());
  ASSERT_EQ(param_ptrs[6], camera_geometry->intrinsic.data());

  // Check Jacobians
  const double h = 1e-8;
  const double tol = 1e-4;
  const bool verbose = false;
  EXPECT_TRUE(res->check_jacobian(0, "J_sensor_pose", h, tol, verbose));
  EXPECT_TRUE(res->check_jacobian(1, "J_target_pose", h, tol, verbose));
  EXPECT_TRUE(res->check_jacobian(2, "J_target_point", h, tol, verbose));
  EXPECT_TRUE(res->check_jacobian(3, "J_target_extrinsic", h, tol, verbose));
  EXPECT_TRUE(res->check_jacobian(4, "J_imu_extrinsic", h, tol, verbose));
  EXPECT_TRUE(res->check_jacobian(5, "J_camera_extrinsic", h, tol, verbose));
  EXPECT_TRUE(res->check_jacobian(6, "J_camera", h, tol, verbose));
}

TEST(CalibCameraImuFactor, evaluate) {
  const auto camera_extrinsic = setup_camera_extrinsic();
  check_standard_factor(setup_camera_geometry(0, camera_extrinsic));
}

TEST(CalibCameraImuFactor, every_camera_model) {
  // The intrinsic parameter block has the size of the camera model
  const Vec2i res{752, 480};
  const VecX ext = setup_camera_extrinsic();
  for (const auto &type : CameraModel::types()) {
    SCOPED_TRACE(type);
    check_standard_factor(*CameraGeometry::create(0, type, res, VecX{}, ext));
  }
}

TEST(CalibCameraImuFactor, evaluate_pose_interp) {
  // Setup
  auto target_config = setup_aprilgrid_config();
  auto sensor_pose = setup_sensor_pose();
  auto target_pose = setup_target_pose();
  auto imu_extrinsic = setup_imu_extrinsic();
  auto imu_geometry = setup_imu_geometry(0, imu_extrinsic);
  auto camera_extrinsic = setup_camera_extrinsic();
  auto camera_geometry = setup_camera_geometry(0, camera_extrinsic);
  auto target_extrinsic = setup_target_extrinsic();
  auto target_geometry = setup_target_geometry(target_config, target_extrinsic);

  // Simulate camera measurements
  std::vector<int> point_ids;
  Vec2s keypoints;
  Vec3s object_points;
  simulate_camera_measurements(target_config,
                               target_geometry,
                               camera_geometry,
                               sensor_pose,
                               target_pose,
                               imu_extrinsic,
                               point_ids,
                               keypoints,
                               object_points);

  // Sensor pose at k - 1: moved and rotated with respect to the pose at k
  const Mat4 T_WS_k = tf(sensor_pose);
  const Mat3 dC = euler321(Vec3{0.03, -0.02, 0.04});
  const Vec3 dr{0.05, -0.03, 0.02};
  const Mat4 T_WS_km1 = tf(tf_rot(T_WS_k) * dC, tf_trans(T_WS_k) + dr);
  VecX sensor_pose_km1 = tf_vec(T_WS_km1);

  // Residual block, with a time delay and a measurement that is off
  Mat2 covar = eye(2);
  const timestamp_t ts_km1 = 0;
  const timestamp_t ts_k = 1e8; // 0.1 s
  double time_delay = 0.012;
  const Vec2 z_k = keypoints[0] + Vec2{1.5, -0.8};
  auto res = CalibCameraImuFactor::create(CalibCameraImuFactor::POSE_INTERP,
                                          ts_km1,
                                          ts_k,
                                          camera_geometry,
                                          imu_geometry,
                                          target_geometry,
                                          sensor_pose_km1.data(), // T_WS at k-1
                                          sensor_pose.data(),     // T_WS at k
                                          target_pose.data(),     // T_WT0
                                          &time_delay,
                                          point_ids[0],
                                          z_k,
                                          covar);

  ASSERT_EQ(res->num_residuals, 2);
  ASSERT_EQ(res->get_num_params(), 9);

  // Check Jacobians of every parameter block
  const double h = 1e-8;
  const double tol = 1e-4;
  const bool verbose = false;
  EXPECT_TRUE(res->check_jacobian(0, "J_sensor_pose", h, tol, verbose));
  EXPECT_TRUE(res->check_jacobian(1, "J_target_pose", h, tol, verbose));
  EXPECT_TRUE(res->check_jacobian(2, "J_target_point", h, tol, verbose));
  EXPECT_TRUE(res->check_jacobian(3, "J_target_extrinsic", h, tol, verbose));
  EXPECT_TRUE(res->check_jacobian(4, "J_imu_extrinsic", h, tol, verbose));
  EXPECT_TRUE(res->check_jacobian(5, "J_camera_extrinsic", h, tol, verbose));
  EXPECT_TRUE(res->check_jacobian(6, "J_camera", h, tol, verbose));
  EXPECT_TRUE(res->check_jacobian(7, "J_time_delay", h, tol, verbose));
  EXPECT_TRUE(res->check_jacobian(8, "J_sensor_pose_km1", h, tol, verbose));
}

/** Evaluate with Jacobian buffers full of ones, true if all are zeroed */
static void eval_invalid(const CalibCameraImuFactor::Ptr &factor,
                         Vec2 &r,
                         double &jac_norm) {
  const auto ptrs = factor->get_param_ptrs();
  const auto &types = factor->get_param_types();
  std::vector<MatXRowMajor> J(ptrs.size());
  std::vector<double *> jacs(ptrs.size());
  for (size_t i = 0; i < ptrs.size(); i++) {
    J[i] = MatXRowMajor::Ones(2, ParamBlock::get_local_size(types[i]));
    jacs[i] = J[i].data();
  }

  r = Vec2::Ones();
  ASSERT_TRUE(factor->eval(ptrs.data(), r.data(), jacs.data()));
  jac_norm = 0.0;
  for (const auto &Ji : J) {
    jac_norm += Ji.norm();
  }
}

TEST(CalibCameraImuFactor, invalid_projection_has_zero_residual_and_jacobians) {
  // Setup
  auto target_config = setup_aprilgrid_config();
  auto sensor_pose = setup_sensor_pose();
  auto target_pose = setup_target_pose();
  auto imu_extrinsic = setup_imu_extrinsic();
  auto imu_geometry = setup_imu_geometry(0, imu_extrinsic);
  auto camera_geometry = setup_camera_geometry(0, setup_camera_extrinsic());
  const Vec7 target_extrinsic = setup_target_extrinsic();
  auto target_geometry = setup_target_geometry(target_config, target_extrinsic);

  std::vector<int> point_ids;
  Vec2s keypoints;
  Vec3s object_points;
  simulate_camera_measurements(target_config,
                               target_geometry,
                               camera_geometry,
                               sensor_pose,
                               target_pose,
                               imu_extrinsic,
                               point_ids,
                               keypoints,
                               object_points);

  const auto standard = CalibCameraImuFactor::STANDARD;
  const auto pose_interp = CalibCameraImuFactor::POSE_INTERP;
  const std::vector<CalibCameraImuFactor::Mode> modes{standard, pose_interp};
  for (const auto mode : modes) {
    Vec7 pose_km1 = sensor_pose;
    Vec7 pose_k = sensor_pose;
    double time_delay = 0.01;
    auto factor = CalibCameraImuFactor::create(mode,
                                               0,
                                               1e8,
                                               camera_geometry,
                                               imu_geometry,
                                               target_geometry,
                                               pose_km1.data(),
                                               pose_k.data(),
                                               target_pose.data(),
                                               &time_delay,
                                               point_ids[0],
                                               keypoints[0] + Vec2{2.0, 1.0},
                                               eye(2));

    // In front of the camera: valid, non-zero residual and Jacobians
    Vec2 r;
    double jac_norm = 0.0;
    eval_invalid(factor, r, jac_norm);
    ASSERT_TRUE(factor->valid);
    ASSERT_GT(r.norm(), 1e-3);
    ASSERT_GT(jac_norm, 1e-3);

    // Turn the sensor around, the point is behind the camera
    pose_k = tf_vec(tf(euler321(Vec3{0.0, M_PI, 0.0}), Vec3{0.0, 0.0, 0.0}));
    pose_km1 = pose_k;
    eval_invalid(factor, r, jac_norm);
    ASSERT_FALSE(factor->valid);
    ASSERT_NEAR(r.norm(), 0.0, 1e-12);
    ASSERT_NEAR(jac_norm, 0.0, 1e-12);

    // No Jacobians asked for is fine
    const auto ptrs = factor->get_param_ptrs();
    ASSERT_TRUE(factor->eval(ptrs.data(), r.data(), nullptr));
    ASSERT_FALSE(factor->valid);
  }
}

/** Setup of a factor with a motion between k-1 and k, for rolling shutter */
struct RollingShutterSetup {
  Vec7 sensor_pose = setup_sensor_pose();
  Vec7 target_pose = setup_target_pose();
  Vec7 sensor_pose_km1;
  ImuGeometry::Ptr imu_geometry;
  CameraGeometry::Ptr camera_geometry;
  CalibTargetGeometry::Ptr target_geometry;
  std::vector<int> point_ids;
  Vec2s keypoints;
  double time_delay = 0.012;
  double readout_time = 0.03;

  RollingShutterSetup() {
    const auto target_config = setup_aprilgrid_config();
    const auto imu_extrinsic = setup_imu_extrinsic();
    imu_geometry = setup_imu_geometry(0, imu_extrinsic);
    camera_geometry = setup_camera_geometry(0, setup_camera_extrinsic());
    const Vec7 target_extrinsic = setup_target_extrinsic();
    target_geometry = setup_target_geometry(target_config, target_extrinsic);

    Vec3s object_points;
    simulate_camera_measurements(target_config,
                                 target_geometry,
                                 camera_geometry,
                                 sensor_pose,
                                 target_pose,
                                 imu_extrinsic,
                                 point_ids,
                                 keypoints,
                                 object_points);

    const Mat4 T_WS_k = tf(sensor_pose);
    const Mat3 dC = euler321(Vec3{0.03, -0.02, 0.04});
    const Vec3 dr{0.05, -0.03, 0.02};
    sensor_pose_km1 = tf_vec(tf(tf_rot(T_WS_k) * dC, tf_trans(T_WS_k) + dr));
  }

  CalibCameraImuFactor::Ptr create(const int index,
                                   const double td,
                                   double *readout) {
    time_delay = td;
    return CalibCameraImuFactor::create(CalibCameraImuFactor::POSE_INTERP,
                                        0,
                                        1e8, // 0.1 s
                                        camera_geometry,
                                        imu_geometry,
                                        target_geometry,
                                        sensor_pose_km1.data(),
                                        sensor_pose.data(),
                                        target_pose.data(),
                                        &time_delay,
                                        point_ids[index],
                                        keypoints[index] + Vec2{1.5, -0.8},
                                        eye(2),
                                        readout);
  }
};

TEST(CalibCameraImuFactor, rolling_shutter_jacobians) {
  RollingShutterSetup setup;

  // A point that is not on the first row
  int index = 0;
  for (size_t i = 0; i < setup.keypoints.size(); ++i) {
    if (setup.keypoints[i].y() > 100.0) {
      index = i;
      break;
    }
  }
  ASSERT_GT(setup.keypoints[index].y(), 100.0);

  auto factor = setup.create(index, 0.012, &setup.readout_time);
  ASSERT_EQ(factor->get_num_params(), 10);
  ASSERT_EQ(factor->get_param_sizes()[9], 1);
  ASSERT_EQ(factor->get_param_ptrs()[9], &setup.readout_time);

  const double h = 1e-8;
  const double tol = 1e-4;
  const bool verbose = false;
  EXPECT_TRUE(factor->check_jacobian(0, "J_sensor_pose", h, tol, verbose));
  EXPECT_TRUE(factor->check_jacobian(1, "J_target_pose", h, tol, verbose));
  EXPECT_TRUE(factor->check_jacobian(2, "J_target_point", h, tol, verbose));
  EXPECT_TRUE(factor->check_jacobian(3, "J_target_extrinsic", h, tol, verbose));
  EXPECT_TRUE(factor->check_jacobian(4, "J_imu_extrinsic", h, tol, verbose));
  EXPECT_TRUE(factor->check_jacobian(5, "J_camera_extrinsic", h, tol, verbose));
  EXPECT_TRUE(factor->check_jacobian(6, "J_camera", h, tol, verbose));
  EXPECT_TRUE(factor->check_jacobian(7, "J_time_delay", h, tol, verbose));
  EXPECT_TRUE(factor->check_jacobian(8, "J_sensor_pose_km1", h, tol, verbose));
  EXPECT_TRUE(factor->check_jacobian(9, "J_readout_time", h, tol, verbose));
}

TEST(CalibCameraImuFactor, rolling_shutter_is_a_row_dependent_time_delay) {
  RollingShutterSetup setup;
  const int index = setup.keypoints.size() / 2;

  // readout * v / height as a plain time delay gives the same residual
  const double height = setup.camera_geometry->resolution.y();
  const double v = setup.keypoints[index].y() - 0.8; // z_k of `create`
  const double expected_delay = 0.005 + setup.readout_time * v / height;

  double readout = setup.readout_time;
  auto with_readout = setup.create(index, 0.005, &readout);
  Vec2 r_rs;
  const auto ptrs_rs = with_readout->get_param_ptrs();
  ASSERT_TRUE(with_readout->eval(ptrs_rs.data(), r_rs.data(), nullptr));

  RollingShutterSetup other;
  auto plain = other.create(index, expected_delay, nullptr);
  ASSERT_EQ(plain->get_num_params(), 9);
  Vec2 r_plain;
  const auto ptrs_plain = plain->get_param_ptrs();
  ASSERT_TRUE(plain->eval(ptrs_plain.data(), r_plain.data(), nullptr));

  ASSERT_NEAR((r_rs - r_plain).norm(), 0.0, 1e-9);
}

TEST(CalibCameraImuFactor, zero_readout_time_is_a_global_shutter) {
  RollingShutterSetup setup;
  const int index = 0;

  double readout = 0.0;
  auto with_readout = setup.create(index, 0.012, &readout);
  Vec2 r_rs;
  const auto ptrs_rs = with_readout->get_param_ptrs();
  ASSERT_TRUE(with_readout->eval(ptrs_rs.data(), r_rs.data(), nullptr));

  RollingShutterSetup other;
  auto plain = other.create(index, 0.012, nullptr);
  Vec2 r_plain;
  const auto ptrs_plain = plain->get_param_ptrs();
  ASSERT_TRUE(plain->eval(ptrs_plain.data(), r_plain.data(), nullptr));

  ASSERT_NEAR((r_rs - r_plain).norm(), 0.0, 1e-12);
}

TEST(CalibCameraImuFactor, readout_time_needs_pose_interp) {
  RollingShutterSetup setup;
  double readout = 0.03;
  double td = 0.0;
  const auto mode = CalibCameraImuFactor::STANDARD;
  EXPECT_DEATH(CalibCameraImuFactor::create(mode,
                                            0,
                                            1e8,
                                            setup.camera_geometry,
                                            setup.imu_geometry,
                                            setup.target_geometry,
                                            setup.sensor_pose.data(),
                                            setup.sensor_pose.data(),
                                            setup.target_pose.data(),
                                            &td,
                                            setup.point_ids[0],
                                            setup.keypoints[0],
                                            eye(2),
                                            &readout),
               "POSE_INTERP");
}

} // namespace cartesian
