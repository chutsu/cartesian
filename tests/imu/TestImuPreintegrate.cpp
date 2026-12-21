#include <gtest/gtest.h>

#include "core/DataType.hpp"
#include "core/LinearAlgebra.hpp"
#include "core/Time.hpp"
#include "core/Transform.hpp"
#include "factors/ImuFactor.hpp"
#include "imu/ImuPreintegrate.hpp"

namespace cartesian {

static ImuParams test_params() {
  ImuParams imu_params;
  imu_params.acc_noise_density = 0.08;
  imu_params.gyr_noise_density = 0.004;
  imu_params.bias_walk_acc = 0.00004;
  imu_params.bias_walk_gyr = 2.0e-6;
  return imu_params;
}

static ImuBuffer test_buffer(const double rate,
                             const double duration,
                             const Vec3 &w) {
  ImuBuffer imu_buffer;
  const int n = static_cast<int>(rate * duration) + 1;
  for (int k = 0; k < n; ++k) {
    imu_buffer.add(sec2ts(k / rate), Vec3{0.1, 0.2, 9.81}, w);
  }
  return imu_buffer;
}

TEST(ImuPreintegrate, relative_rotation_stays_normalized) {
  // A constant rotation of 5.7 rad/s for 1 s (200 Hz) is a rotation of 5.7 rad
  const Vec3 w{5.0, 2.5, 1.0};
  const ImuPreintegrate pint{test_params(), test_buffer(200.0, 1.0, w)};
  ASSERT_NEAR(pint.dq.norm(), 1.0, 1e-12);

  const Quat expected = quat_delta(w * 1.0);
  const Mat3 C = pint.dq.toRotationMatrix();
  ASSERT_LT((C - expected.toRotationMatrix()).norm(), 1e-9);
}

TEST(ImuPreintegrate, covariance_does_not_depend_on_imu_rate) {
  const Vec3 w{0.1, 0.05, 0.02};
  const ImuPreintegrate pint_200{test_params(), test_buffer(200.0, 0.2, w)};
  const ImuPreintegrate pint_1000{test_params(), test_buffer(1000.0, 0.2, w)};
  for (int i = 0; i < 15; ++i) {
    const double ratio = pint_1000.state_P(i, i) / pint_200.state_P(i, i);
    ASSERT_GT(ratio, 0.7) << i;
    ASSERT_LT(ratio, 1.3) << i;
  }
}

TEST(ImuPreintegrate, agrees_with_imu_error) {
  // Both preintegrate the same way: same relative motion and covariance
  const auto imu_params = test_params();
  const auto imu_buffer = test_buffer(200.0, 0.5, Vec3{1.0, 0.5, 0.2});
  const ImuPreintegrate pint{imu_params, imu_buffer};

  VecX pose = VecX::Zero(7);
  pose(6) = 1.0;
  Vec3 vel = Vec3::Zero();
  ImuBiases bias;
  const auto block = ImuFactor::create(imu_params,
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
  ASSERT_LT((pint.dq.coeffs() - dq.coeffs()).norm(), 1e-12);
  ASSERT_LT((pint.dr - block->get_relative_position()).norm(), 1e-12);
  ASSERT_LT((pint.dv - block->get_relative_velocity()).norm(), 1e-12);
  const MatX P = block->get_matrix_p();
  ASSERT_LT((pint.state_P - P).norm() / P.norm(), 1e-9);
}

TEST(ImuPreintegrate, correct_at_linearization_point_is_unchanged) {
  const Vec3 ba{0.01, -0.02, 0.03};
  const Vec3 bg{0.001, 0.002, -0.001};
  const auto imu_buffer = test_buffer(200.0, 0.5, Vec3{1.0, 0.5, 0.2});
  const ImuPreintegrate pint{test_params(), imu_buffer, ba, bg};

  Quat dq_c;
  Vec3 dr_c;
  Vec3 dv_c;
  pint.correct(ba, bg, dq_c, dr_c, dv_c);
  ASSERT_LT((dq_c.coeffs() - pint.dq.coeffs()).norm(), 1e-15);
  ASSERT_LT((dr_c - pint.dr).norm(), 1e-15);
  ASSERT_LT((dv_c - pint.dv).norm(), 1e-15);
}

TEST(ImuPreintegrate, correct_approximates_reintegration) {
  // Correcting for a small bias change is close to re-integrating with it
  const auto imu_params = test_params();
  const auto imu_buffer = test_buffer(200.0, 0.5, Vec3{1.0, 0.5, 0.2});
  const Vec3 ba{0.02, -0.01, 0.03};
  const Vec3 bg{0.002, -0.003, 0.001};
  const ImuPreintegrate pint{imu_params, imu_buffer};
  const ImuPreintegrate pint_b{imu_params, imu_buffer, ba, bg};

  Quat dq_c;
  Vec3 dr_c;
  Vec3 dv_c;
  pint.correct(ba, bg, dq_c, dr_c, dv_c);

  // The correction removes most of the error of ignoring the bias change
  const Mat3 C_b = pint_b.dq.toRotationMatrix();
  const Mat3 C_c = dq_c.normalized().toRotationMatrix();
  const double rot_err = (C_c - C_b).norm();
  const double rot_err0 = (pint.dq.toRotationMatrix() - C_b).norm();

  ASSERT_LT(rot_err, 0.01 * rot_err0);
  ASSERT_LT((dr_c - pint_b.dr).norm(), 0.01 * (pint.dr - pint_b.dr).norm());
  ASSERT_LT((dv_c - pint_b.dv).norm(), 0.01 * (pint.dv - pint_b.dv).norm());
}

TEST(ImuPreintegrate, predict_zeroes_imu_error) {
  // The predicted state at j has zero imu residual
  const auto imu_params = test_params();
  const auto imu_buffer = test_buffer(200.0, 0.5, Vec3{1.0, 0.5, 0.2});
  const Vec3 ba{0.02, -0.01, 0.03};
  const Vec3 bg{0.002, -0.003, 0.001};
  const ImuPreintegrate pint{imu_params, imu_buffer, ba, bg};

  const Mat4 T_i = tf(euler321(Vec3{0.1, -0.2, 0.3}), Vec3{1.0, 2.0, 3.0});
  const Vec3 v_i{0.5, -0.3, 0.1};
  Mat4 T_j;
  Vec3 v_j;
  pint.predict(T_i, v_i, ba, bg, T_j, v_j);

  VecX pose_i = tf_vec(T_i);
  VecX pose_j = tf_vec(T_j);
  Vec3 vel_i = v_i;
  Vec3 vel_j = v_j;
  ImuBiases bias_i{ba, bg};
  ImuBiases bias_j{ba, bg};
  const auto block = ImuFactor::create(imu_params,
                                       imu_buffer,
                                       pose_i.data(),
                                       vel_i.data(),
                                       bias_i.bias_acc.data(),
                                       bias_i.bias_gyr.data(),
                                       pose_j.data(),
                                       vel_j.data(),
                                       bias_j.bias_acc.data(),
                                       bias_j.bias_gyr.data());

  // Without whitening, the residual is the error of the prediction
  block->set_sqrt_info(eye(15));
  Eigen::Vector<double, 15> r;
  const auto params = block->get_param_ptrs();
  ASSERT_TRUE(block->eval(params.data(), r.data(), nullptr));
  ASSERT_LT(r.norm(), 1e-9);
}

} // namespace cartesian
