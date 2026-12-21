#include <array>
#include <iostream>

#include <gtest/gtest.h>

#include "ceres/CeresBlock.hpp"
#include "ceres/CeresFactor.hpp"
#include "ceres/PoseManifold.hpp"
#include "core/DataType.hpp"
#include "core/LinearAlgebra.hpp"
#include "core/Logger.hpp"
#include "core/Time.hpp"
#include "core/Transform.hpp"
#include "factors/ImuFactor.hpp"
#include "imu/ImuBiases.hpp"
#include "sim/SimCircle.hpp"
#include "sim/SimImu.hpp"

namespace cartesian {

/** Pose, velocity and imu biases of a node, as ImuFactor expects */
struct TestState {
  using Ptr = std::shared_ptr<TestState>;

  VecX pose;
  Vec3 velocity;
  ImuBiases biases;

  TestState(const VecX &pose_, const Vec3 &vel) : pose{pose_}, velocity{vel} {}

  static TestState::Ptr create(const timestamp_t,
                               const VecX &pose,
                               const Vec3 &vel) {
    return std::make_shared<TestState>(pose, vel);
  }

  double *pose_ptr() { return pose.data(); }
  double *vel_ptr() { return velocity.data(); }
  double *ba_ptr() { return biases.bias_acc.data(); }
  double *bg_ptr() { return biases.bias_gyr.data(); }
};

TEST(ImuFactor, evaluate) {
  // Setup sim data
  SimCircle circle;
  SimImu sim(circle);

  // Setup imu parameters
  ImuParams imu_params;
  imu_params.acc_noise_density = 0.08;
  imu_params.gyr_noise_density = 0.004;
  imu_params.bias_walk_acc = 0.00004;
  imu_params.bias_walk_gyr = 2.0e-6;

  // Setup imu buffer
  const int start_index = 0;
  const int end_index = 20;
  const ImuBuffer imu_buffer = sim.form_imu_buffer(start_index, end_index);
  // imu_buffer.print();

  // Pose i
  const timestamp_t ts_i = sim.timestamps[start_index];
  const Mat4 T_WS_i = sim.poses[ts_i];
  VecX pose_i = tf_vec(T_WS_i);

  // Pose j
  const timestamp_t ts_j = sim.timestamps[end_index - 1];
  const Mat4 T_WS_j = sim.poses[ts_j];
  VecX pose_j = tf_vec(T_WS_j);

  // Velocity and biases i
  Vec3 vel_i = sim.vel[ts_i];
  ImuBiases bias_i{Vec3::Zero(), Vec3::Zero()};

  // Velocity and biases j
  Vec3 vel_j = sim.vel[ts_j];
  ImuBiases bias_j{Vec3::Zero(), Vec3::Zero()};

  // Form Imu Error
  auto residual_block = ImuFactor::create(imu_params,
                                          imu_buffer,
                                          pose_i.data(),
                                          vel_i.data(),
                                          bias_i.bias_acc.data(),
                                          bias_i.bias_gyr.data(),
                                          pose_j.data(),
                                          vel_j.data(),
                                          bias_j.bias_acc.data(),
                                          bias_j.bias_gyr.data());

  // Check residual size and parameter block sizes
  auto block_sizes = residual_block->get_param_sizes();
  ASSERT_EQ(residual_block->num_residuals, 15);
  ASSERT_EQ(residual_block->get_num_params(), 8);
  ASSERT_EQ(block_sizes[0], 7);
  ASSERT_EQ(block_sizes[1], 3);
  ASSERT_EQ(block_sizes[2], 3);
  ASSERT_EQ(block_sizes[3], 3);
  ASSERT_EQ(block_sizes[4], 7);
  ASSERT_EQ(block_sizes[5], 3);
  ASSERT_EQ(block_sizes[6], 3);
  ASSERT_EQ(block_sizes[7], 3);

  // Check param pointers
  auto param_ptrs = residual_block->get_param_ptrs();
  ASSERT_EQ(param_ptrs[0], pose_i.data());
  ASSERT_EQ(param_ptrs[1], vel_i.data());
  ASSERT_EQ(param_ptrs[2], bias_i.bias_acc.data());
  ASSERT_EQ(param_ptrs[3], bias_i.bias_gyr.data());
  ASSERT_EQ(param_ptrs[4], pose_j.data());
  ASSERT_EQ(param_ptrs[5], vel_j.data());
  ASSERT_EQ(param_ptrs[6], bias_j.bias_acc.data());
  ASSERT_EQ(param_ptrs[7], bias_j.bias_gyr.data());

  Eigen::Vector<double, 15> r;
  residual_block->eval(param_ptrs.data(), r.data(), nullptr);

  // Check Jacobians
  const double h = 1e-8;
  const double tol = 1e-4;
  const bool verbose = false;
  residual_block->set_sqrt_info(eye(15));
  ASSERT_TRUE(residual_block->check_jacobian(0, "J_pose_i", h, tol, verbose));
  ASSERT_TRUE(residual_block->check_jacobian(1, "J_vel_i", h, tol, verbose));
  ASSERT_TRUE(residual_block->check_jacobian(2, "J_ba_i", h, tol, verbose));
  ASSERT_TRUE(residual_block->check_jacobian(3, "J_bg_i", h, tol, verbose));
  ASSERT_TRUE(residual_block->check_jacobian(4, "J_pose_j", h, tol, verbose));
  ASSERT_TRUE(residual_block->check_jacobian(5, "J_vel_j", h, tol, verbose));
  ASSERT_TRUE(residual_block->check_jacobian(6, "J_ba_j", h, tol, verbose));
  ASSERT_TRUE(residual_block->check_jacobian(7, "J_bg_j", h, tol, verbose));
}

TEST(ImuFactor, propagation) {
  // Setup sim
  SimCircle circle;
  SimImu sim(circle);

  // Setup imu parameters
  ImuParams imu_params;
  imu_params.acc_noise_density = 0.08;
  imu_params.gyr_noise_density = 0.004;
  imu_params.bias_walk_acc = 0.00004;
  imu_params.bias_walk_gyr = 2.0e-6;

  // Form IMU buffer
  const int start_index = 0;
  const int end_index = 20;
  const ImuBuffer imu_buffer = sim.form_imu_buffer(start_index, end_index);

  // State at timestamp i
  const timestamp_t ts_i = sim.timestamps[start_index];
  const VecX pose_i_gnd = tf_vec(sim.poses[ts_i]);
  const Vec3 vel_i_gnd = sim.vel[ts_i];
  auto state_i = TestState::create(ts_i, pose_i_gnd, vel_i_gnd);

  // State at timestamp j
  const timestamp_t ts_j = sim.timestamps[end_index - 1];
  const VecX pose_j_gnd = tf_vec(sim.poses[ts_j]);
  const Vec3 vel_j_gnd = sim.vel[ts_j];
  auto state_j = TestState::create(ts_j, pose_j_gnd, vel_j_gnd);

  // Form residual block
  double *pose_i = state_i->pose_ptr();
  double *vel_i = state_i->vel_ptr();
  double *ba_i = state_i->ba_ptr();
  double *bg_i = state_i->bg_ptr();
  double *pose_j = state_j->pose_ptr();
  double *vel_j = state_j->vel_ptr();
  double *ba_j = state_j->ba_ptr();
  double *bg_j = state_j->bg_ptr();
  auto resblock = ImuFactor::create(imu_params,
                                    imu_buffer,
                                    pose_i,
                                    vel_i,
                                    ba_i,
                                    bg_i,
                                    pose_j,
                                    vel_j,
                                    ba_j,
                                    bg_j);

  // Evaluate residual block
  auto param_ptrs = resblock->get_param_ptrs();
  VecX r = zeros(15, 1);
  resblock->eval(param_ptrs.data(), r.data(), nullptr);
  ASSERT_TRUE(r.norm() < 1.0);
}

TEST(ImuFactor, solve) {
  // Setup imu simulation  data
  SimCircle circle;
  SimImu sim(circle);

  // Setup imu parameters
  ImuParams imu_params;
  imu_params.acc_noise_density = 1e-6;
  imu_params.gyr_noise_density = 1e-6;
  imu_params.bias_walk_acc = 1e-7;
  imu_params.bias_walk_gyr = 1e-7;

  // Setup problem
  std::vector<timestamp_t> state_timestamps;
  std::map<timestamp_t, TestState::Ptr> states_gnd;
  std::map<timestamp_t, TestState::Ptr> states_init;
  std::map<timestamp_t, TestState::Ptr> states_est;
  std::vector<Factor::Ptr> resblocks;

  ceres::Problem::Options prob_options;
  prob_options.manifold_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  prob_options.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  prob_options.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  ceres::Problem problem{prob_options};
  std::vector<CeresFactor::Ptr> costs; // Kept alive for ceres
  PoseManifold pose_plus;

  const int N = sim.get_num_measurements();
  int step_size = 20;
  int start_index = 0;
  int end_index = step_size;
  const double dr = 1.0;
  const double drot = 0.1;

  // Pose and velocity at timestamp i
  const timestamp_t ts_init = sim.timestamps[start_index];
  const VecX pose_i_gnd = tf_vec(sim.poses[ts_init]);
  const VecX pose_i_est = tf_vec(tf_perturb(sim.poses[ts_init], dr, drot));
  const Vec3 vel_i = sim.vel[ts_init];
  if (states_gnd.count(ts_init) == 0) {
    state_timestamps.push_back(ts_init);
    states_gnd[ts_init] = TestState::create(ts_init, pose_i_gnd, vel_i);
    states_init[ts_init] = TestState::create(ts_init, pose_i_est, vel_i);
    states_est[ts_init] = TestState::create(ts_init, pose_i_est, vel_i);
  }

  int count = 0;
  while (end_index < N) {
    // Form IMU buffer
    const timestamp_t ts_i = sim.timestamps[start_index];
    const timestamp_t ts_j = sim.timestamps[end_index];
    const ImuBuffer imu_buffer = sim.form_imu_buffer(start_index, end_index);

    // Pose and velocity at timestamp j
    const VecX pose_j_gnd = tf_vec(sim.poses[ts_j]);
    const VecX pose_j_est = tf_vec(tf_perturb(sim.poses[ts_j], dr, drot));
    const Vec3 v_j = sim.vel[ts_j];
    if (states_gnd.count(ts_j) == 0) {
      state_timestamps.push_back(ts_j);
      states_gnd[ts_j] = TestState::create(ts_j, pose_j_gnd, v_j);
      states_init[ts_j] = TestState::create(ts_j, pose_j_est, v_j);
      states_est[ts_j] = TestState::create(ts_j, pose_j_est, v_j);
    }

    // Form Imu Error
    double *pose_i = states_est[ts_i]->pose_ptr();
    double *vel_i = states_est[ts_i]->vel_ptr();
    double *ba_i = states_est[ts_i]->ba_ptr();
    double *bg_i = states_est[ts_i]->bg_ptr();
    double *pose_j = states_est[ts_j]->pose_ptr();
    double *vel_j = states_est[ts_j]->vel_ptr();
    double *ba_j = states_est[ts_j]->ba_ptr();
    double *bg_j = states_est[ts_j]->bg_ptr();
    auto resblock = ImuFactor::create(imu_params,
                                      imu_buffer,
                                      pose_i,
                                      vel_i,
                                      ba_i,
                                      bg_i,
                                      pose_j,
                                      vel_j,
                                      ba_j,
                                      bg_j);
    resblocks.push_back(resblock);

    // Add to problem
    problem.AddParameterBlock(pose_i, 7);
    problem.AddParameterBlock(pose_j, 7);
    problem.AddParameterBlock(vel_i, 3);
    problem.AddParameterBlock(ba_i, 3);
    problem.AddParameterBlock(bg_i, 3);
    problem.AddParameterBlock(vel_j, 3);
    problem.AddParameterBlock(ba_j, 3);
    problem.AddParameterBlock(bg_j, 3);
    problem.SetManifold(pose_i, &pose_plus);
    problem.SetManifold(pose_j, &pose_plus);
    costs.push_back(add_factor(problem, resblock).cost);

    // Update indicies
    start_index = end_index;
    end_index += step_size;
    count++;
  }

  // Solver options
  bool verbose = false;
  ceres::Solver::Options options;
  options.minimizer_progress_to_stdout = verbose;

  // Solve
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  if (verbose) {
    std::cout << summary.FullReport() << std::endl << std::endl;
  }

  // Log
  bool debug = false;
  if (debug) {
    Logger log;
    std::map<timestamp_t, Mat4> traj_gnd;
    std::map<timestamp_t, Mat4> traj_init;
    std::map<timestamp_t, Mat4> traj_est;
    for (size_t k = 0; k < states_gnd.size(); k++) {
      const timestamp_t ts = state_timestamps[k];
      const Mat4 &pose_gnd = tf(states_gnd[ts]->pose);
      const Mat4 &pose_init = tf(states_init[ts]->pose);
      const Mat4 &pose_est = tf(states_est[ts]->pose);

      traj_gnd[ts] = pose_gnd;
      traj_init[ts] = pose_init;
      traj_est[ts] = pose_est;

      log.log_pose("gnd", ts, pose_gnd, 0.1);
      log.log_pose("init", ts, pose_init, 0.1);
      log.log_pose("est", ts, pose_est, 0.1);
    }
    log.log_trajectory("traj_gnd", traj_gnd, Vec3i{255.0, 0.0, 0.0});
    log.log_trajectory("traj_init", traj_init, Vec3i{0.0, 0.0, 255.0});
    log.log_trajectory("traj_est", traj_est, Vec3i{0.0, 255.0, 0.0});
  }
}

TEST(ImuFactor, sqrt_info_matches_residual_order) {
  // Synthetic imu data: gravity and a constant rotation, 200 Hz for 0.1 s
  ImuParams imu_params;
  imu_params.acc_noise_density = 0.08;
  imu_params.gyr_noise_density = 0.004;
  imu_params.bias_walk_acc = 0.00004;
  imu_params.bias_walk_gyr = 2.0e-6;
  ImuBuffer imu_buffer;
  for (int k = 0; k < 21; ++k) {
    const Vec3 acc{0.1, 0.2, 9.81};
    const Vec3 gyr{0.3, 0.1, 0.2};
    imu_buffer.add(sec2ts(k * 0.005), acc, gyr);
  }

  VecX pose = VecX::Zero(7);
  pose(6) = 1.0; // Identity quaternion (x, y, z, w)
  Vec3 vel = Vec3::Zero();
  ImuBiases bias;
  VecX pose_j = pose;
  pose_j(0) = 0.01; // Residuals that are not zero
  pose_j(1) = -0.02;
  pose_j(3) = 0.01;
  Vec3 vel_j = vel;
  vel_j(0) = 0.05;
  ImuBiases bias_j = bias;

  auto block = ImuFactor::create(imu_params,
                                 imu_buffer,
                                 pose.data(),
                                 vel.data(),
                                 bias.bias_acc.data(),
                                 bias.bias_gyr.data(),
                                 pose_j.data(),
                                 vel_j.data(),
                                 bias_j.bias_acc.data(),
                                 bias_j.bias_gyr.data());

  // The covariance is ordered (r, theta, v, ba, bg), the residual (r, v, theta,
  // ba, bg). Swap the blocks of the covariance to the order of the residual
  const MatX P = block->get_matrix_p();
  std::array<int, 5> order{0, 2, 1, 3, 4};
  MatX P_res = zeros(15, 15);
  for (int i = 0; i < 5; ++i) {
    for (int j = 0; j < 5; ++j) {
      const int oi = 3 * order[i];
      const int oj = 3 * order[j];
      P_res.block<3, 3>(3 * i, 3 * j) = P.block<3, 3>(oi, oj);
    }
  }

  // sqrt_info' * sqrt_info is the inverse of the covariance of the residual
  const MatX U = block->sqrt_info;
  const MatX should_be_identity = P_res * (U.transpose() * U);
  ASSERT_LT((should_be_identity - eye(15)).norm(), 1e-6);

  // The velocity and rotation variances differ by two orders of magnitude, so
  // using the covariance in the wrong order is not a small difference
  const MatX wrong_order = P * (U.transpose() * U);
  ASSERT_GT((wrong_order - eye(15)).norm(), 1.0);

  // The residual is the raw residual, whitened
  auto param_ptrs = block->get_param_ptrs();
  Eigen::Vector<double, 15> r_whitened;
  block->eval(param_ptrs.data(), r_whitened.data(), nullptr);

  block->set_sqrt_info(eye(15));
  Eigen::Vector<double, 15> r_raw;
  block->eval(param_ptrs.data(), r_raw.data(), nullptr);
  ASSERT_GT(r_raw.norm(), 1e-3);
  ASSERT_LT((r_whitened - U * r_raw).norm() / r_whitened.norm(), 1e-9);
}

TEST(ImuFactor, covariance_does_not_depend_on_imu_rate) {
  // The noise parameters are densities, so the same physical noise over the
  // same time gives the same covariance at any imu rate
  ImuParams imu_params;
  imu_params.acc_noise_density = 0.08;
  imu_params.gyr_noise_density = 0.004;
  imu_params.bias_walk_acc = 0.00004;
  imu_params.bias_walk_gyr = 2.0e-6;

  auto covariance = [&](const double rate) {
    ImuBuffer imu_buffer;
    const int n = static_cast<int>(rate * 0.2) + 1; // 0.2 s
    for (int k = 0; k < n; ++k) {
      const Vec3 acc{0.1, 0.2, 9.81};
      const Vec3 gyr{0.1, 0.05, 0.02};
      imu_buffer.add(sec2ts(k / rate), acc, gyr);
    }
    VecX pose = VecX::Zero(7);
    pose(6) = 1.0;
    Vec3 vel = Vec3::Zero();
    ImuBiases bias;
    auto block = ImuFactor::create(imu_params,
                                   imu_buffer,
                                   pose.data(),
                                   vel.data(),
                                   bias.bias_acc.data(),
                                   bias.bias_gyr.data(),
                                   pose.data(),
                                   vel.data(),
                                   bias.bias_acc.data(),
                                   bias.bias_gyr.data());
    return block->get_matrix_p();
  };

  const MatX P_200 = covariance(200.0);
  const MatX P_1000 = covariance(1000.0);
  for (int i = 0; i < 15; ++i) {
    const double ratio = P_1000(i, i) / P_200(i, i);
    ASSERT_GT(ratio, 0.7) << i;
    ASSERT_LT(ratio, 1.3) << i;
  }
}

TEST(ImuFactor, relative_rotation_stays_normalized) {
  // A constant rotation of 5.7 rad/s for 1 s (200 Hz) is a rotation of 5.7 rad
  ImuParams imu_params;
  imu_params.acc_noise_density = 0.08;
  imu_params.gyr_noise_density = 0.004;
  imu_params.bias_walk_acc = 0.00004;
  imu_params.bias_walk_gyr = 2.0e-6;
  const Vec3 w{5.0, 2.5, 1.0};
  ImuBuffer imu_buffer;
  for (int k = 0; k <= 200; ++k) {
    imu_buffer.add(sec2ts(k * 0.005), Vec3{0.0, 0.0, 9.81}, w);
  }

  VecX pose = VecX::Zero(7);
  pose(6) = 1.0;
  Vec3 vel = Vec3::Zero();
  ImuBiases bias;
  auto block = ImuFactor::create(imu_params,
                                 imu_buffer,
                                 pose.data(),
                                 vel.data(),
                                 bias.bias_acc.data(),
                                 bias.bias_gyr.data(),
                                 pose.data(),
                                 vel.data(),
                                 bias.bias_acc.data(),
                                 bias.bias_gyr.data());

  const Quat dq = block->get_relative_rotation();
  ASSERT_NEAR(dq.norm(), 1.0, 1e-12);

  // Same rotation as the exact one
  const Quat expected = quat_delta(w * 1.0);
  ASSERT_LT((dq.toRotationMatrix() - expected.toRotationMatrix()).norm(), 1e-9);
}

} // namespace cartesian
