#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "core/Geometry.hpp"
#include "core/Transform.hpp"

namespace cartesian {

/** Rotation of the ZYX euler angles, roll, pitch and yaw */
static Mat3 ypr(const Vec3 &euler) {
  const Eigen::AngleAxisd roll{euler.x(), Vec3::UnitX()};
  const Eigen::AngleAxisd pitch{euler.y(), Vec3::UnitY()};
  const Eigen::AngleAxisd yaw{euler.z(), Vec3::UnitZ()};
  return (yaw * pitch * roll).toRotationMatrix();
}

TEST(Transform, tf) {
  const Mat3 C = rotz(0.3);
  const Vec3 r{1.0, 2.0, 3.0};
  const Mat4 T = tf(C, r);
  ASSERT_NEAR((tf_rot(T) - C).norm(), 0.0, 1e-12);
  ASSERT_NEAR((tf_trans(T) - r).norm(), 0.0, 1e-12);
  ASSERT_NEAR((tf(Quat{C}, r) - T).norm(), 0.0, 1e-12);

  // From the parameters, x y z qx qy qz qw
  const VecX params = tf_vec(T);
  ASSERT_EQ(params.size(), 7);
  ASSERT_NEAR((tf(params) - T).norm(), 0.0, 1e-12);
  ASSERT_NEAR((tf(params.data()) - T).norm(), 0.0, 1e-12);
  const Quat q = tf_quat(T);
  ASSERT_DOUBLE_EQ(params(6), q.w());

  // Quaternion vector, w x y z
  const Vec4 q_vec = tf_quat_vec(T);
  ASSERT_DOUBLE_EQ(q_vec(0), q.w());
  ASSERT_DOUBLE_EQ(q_vec(3), q.z());
}

TEST(Transform, tf_inv_and_point) {
  const Mat4 T = tf(euler321(Vec3{0.1, -0.4, 1.2}), Vec3{1.0, -2.0, 0.5});
  ASSERT_NEAR((tf_inv(T) * T - Mat4::Identity()).norm(), 0.0, 1e-12);

  const Vec3 p{0.3, 0.2, -1.0};
  const Vec3 expected = tf_rot(T) * p + tf_trans(T);
  ASSERT_NEAR((tf_point(T, p) - expected).norm(), 0.0, 1e-12);
  ASSERT_NEAR((tf_point(tf_inv(T), tf_point(T, p)) - p).norm(), 0.0, 1e-12);
}

TEST(Transform, rotations) {
  // rotx, roty and rotz rotate the frame, they are the transpose of the
  // counter-clockwise rotation of a vector
  const double t = 0.7;
  const Mat3 Rx = ypr(Vec3{t, 0.0, 0.0});
  const Mat3 Ry = ypr(Vec3{0.0, t, 0.0});
  const Mat3 Rz = ypr(Vec3{0.0, 0.0, t});
  ASSERT_NEAR((rotx(t) - Rx.transpose()).norm(), 0.0, 1e-12);
  ASSERT_NEAR((roty(t) - Ry.transpose()).norm(), 0.0, 1e-12);
  ASSERT_NEAR((rotz(t) - Rz.transpose()).norm(), 0.0, 1e-12);
}

TEST(Transform, euler) {
  // euler321 is yaw, then pitch, then roll, R = Rz * Ry * Rx
  const Vec3 euler{0.1, -0.2, 0.3};
  ASSERT_NEAR((euler321(euler) - ypr(euler)).norm(), 0.0, 1e-12);

  // The quaternion of the same rotation, and back
  const Quat q = euler2quat(euler);
  ASSERT_NEAR((quat2rot(q) - ypr(euler)).norm(), 0.0, 1e-12);
  ASSERT_NEAR((quat2euler(q) - euler).norm(), 0.0, 1e-12);

  // euler123 is the transpose, the rotation from world to body
  const Mat3 C = euler123(euler);
  ASSERT_NEAR((C - ypr(euler).transpose()).norm(), 0.0, 1e-12);
}

TEST(Transform, rvec2rot) {
  const Vec3 axis = Vec3{1.0, 2.0, -1.0}.normalized();
  const double angle = 0.8;
  const Mat3 expected = Eigen::AngleAxisd{angle, axis}.toRotationMatrix();
  ASSERT_NEAR((rvec2rot(angle * axis) - expected).norm(), 0.0, 1e-9);

  // A small rotation is the first order approximation
  const Vec3 small{1e-7, 0.0, 0.0};
  ASSERT_NEAR((rvec2rot(small) - Mat3::Identity()).norm(), 0.0, 1e-6);
}

TEST(Transform, vecs2rot) {
  // The rotation that takes the measured gravity `a` to the gravity `g`
  const Vec3 a = Vec3{0.3, -0.2, 9.7};
  const Vec3 g{0.0, 0.0, 9.81};
  const Mat3 C = vecs2rot(a, g);
  ASSERT_NEAR((C * a.normalized() - g.normalized()).norm(), 0.0, 1e-9);
  ASSERT_NEAR(C.determinant(), 1.0, 1e-9);
}

TEST(Transform, quat_delta) {
  const Vec3 dalpha{0.01, -0.02, 0.03};
  const Quat dq = quat_delta(dalpha);
  ASSERT_NEAR(dq.norm(), 1.0, 1e-12);
  const Mat3 expected = rvec2rot(dalpha);
  ASSERT_NEAR((dq.toRotationMatrix() - expected).norm(), 0.0, 1e-9);
}

TEST(Transform, quat_left_right) {
  // q0 * q1 as left and right multiplication matrices, vectors are w x y z
  const Quat q0 = euler2quat(Vec3{0.1, 0.2, 0.3});
  const Quat q1 = euler2quat(Vec3{-0.3, 0.5, 0.1});
  const Quat q = q0 * q1;
  const Vec4 v0{q0.w(), q0.x(), q0.y(), q0.z()};
  const Vec4 v1{q1.w(), q1.x(), q1.y(), q1.z()};
  const Vec4 v{q.w(), q.x(), q.y(), q.z()};
  ASSERT_NEAR((quat_left(q0) * v1 - v).norm(), 0.0, 1e-12);
  ASSERT_NEAR((quat_right(q1) * v0 - v).norm(), 0.0, 1e-12);
}

TEST(Transform, quat_average) {
  const Quat q0 = euler2quat(Vec3{0.0, 0.0, 0.1});
  const Quat q1 = euler2quat(Vec3{0.0, 0.0, 0.3});
  const Quat q = quat_average({q0, q1});
  const Quat expected = euler2quat(Vec3{0.0, 0.0, 0.2});
  ASSERT_NEAR(q.angularDistance(expected), 0.0, 1e-6);

  // q and -q are the same rotation
  const Quat q1_neg{-q1.w(), -q1.x(), -q1.y(), -q1.z()};
  const Quat q_neg = quat_average({q0, q1_neg});
  ASSERT_NEAR(q_neg.angularDistance(expected), 0.0, 1e-6);

  // No quaternions is a bug
  EXPECT_DEATH(quat_average({}), "empty");
}

TEST(Transform, tf_perturb) {
  const Mat4 T = tf(rotz(0.2), Vec3{1.0, 2.0, 3.0});
  const Mat4 T_trans = tf_perturb_trans(T, 0.5, 1);
  ASSERT_NEAR((tf_trans(T_trans) - Vec3{1.0, 2.5, 3.0}).norm(), 0.0, 1e-12);
  ASSERT_NEAR((tf_rot(T_trans) - tf_rot(T)).norm(), 0.0, 1e-12);

  const Mat4 T_rot = tf_perturb_rot(T, 0.1, 2);
  const Mat3 expected = rvec2rot(Vec3{0.0, 0.0, 0.1}) * tf_rot(T);
  ASSERT_NEAR((tf_rot(T_rot) - expected).norm(), 0.0, 1e-9);
  ASSERT_NEAR((tf_trans(T_rot) - tf_trans(T)).norm(), 0.0, 1e-12);
}

TEST(Transform, pose_diff_translation) {
  const VecX pose0 = tf_vec(tf(rotz(0.0), Vec3{0.0, 0.0, 0.0}));
  const VecX pose1 = tf_vec(tf(rotz(0.0), Vec3{3.0, 4.0, 0.0}));
  double dr = 0.0;
  double drot = 0.0;
  pose_diff(pose0.data(), pose1.data(), &dr, &drot);
  ASSERT_NEAR(dr, 5.0, 1e-12);
  ASSERT_NEAR(drot, 0.0, 1e-12);
}

TEST(Transform, pose_diff_rotation) {
  const VecX pose0 = tf_vec(tf(rotz(0.0), Vec3{0.0, 0.0, 0.0}));
  const VecX pose1 = tf_vec(tf(rotz(0.01), Vec3{0.0, 0.0, 0.0}));
  double dr = 0.0;
  double drot = 0.0;
  pose_diff(pose0.data(), pose1.data(), &dr, &drot);
  ASSERT_NEAR(drot, 0.01, 1e-6);
}

} // namespace cartesian
