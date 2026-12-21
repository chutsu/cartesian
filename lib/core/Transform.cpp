#include "Transform.hpp"

#include <stdexcept>

#include <Eigen/Dense>

#include "Geometry.hpp"
#include "Statistics.hpp"

namespace cartesian {

/*****************************************************************************
 *                               TRANSFORM
 *****************************************************************************/

Mat4 tf(const double *params) {
  const Vec3 r{params[0], params[1], params[2]};
  const Quat q{params[6], params[3], params[4], params[5]};
  return tf(q, r);
}

Mat4 tf(const VecX &params) {
  assert(params.size() == 7);
  const Vec3 r{params[0], params[1], params[2]};
  const Quat q{params[6], params[3], params[4], params[5]};
  return tf(q, r);
}

Mat4 tf(const Mat3 &C, const Vec3 &r) {
  Mat4 T = eye(4);
  T.block(0, 0, 3, 3) = C;
  T.block(0, 3, 3, 1) = r;
  return T;
}

Mat4 tf(const Quat &q, const Vec3 &r) { return tf(q.toRotationMatrix(), r); }

Mat4 tf_inv(const Mat4 &T) {
  const Vec3 r = tf_trans(T);
  const Mat3 C = tf_rot(T);
  return tf(C.transpose(), -C.transpose() * r);
}

VecX tf_vec(const Mat4 &T) {
  const Vec3 r = tf_trans(T);
  const Quat q = tf_quat(T);
  VecX vec;
  vec.resize(7);
  vec << r.x(), r.y(), r.z(), q.x(), q.y(), q.z(), q.w();
  return vec;
}

Mat3 tf_rot(const Mat4 &tf) { return tf.block<3, 3>(0, 0); }

Quat tf_quat(const Mat4 &tf) { return Quat{tf.block<3, 3>(0, 0)}; }

Vec4 tf_quat_vec(const Mat4 &tf) {
  const Quat q = tf_quat(tf);
  return Vec4{q.w(), q.x(), q.y(), q.z()};
}

Vec3 tf_trans(const Mat4 &tf) { return tf.block<3, 1>(0, 3); }

Mat4 tf_perturb_rot(const Mat4 &T, double step_size, const int i) {
  const Mat3 C = tf_rot(T);
  const Vec3 r = tf_trans(T);

  Mat3 C_diff;
  if (i == -1) {
    C_diff = rvec2rot(ones(3, 1) * step_size, 1e-8) * C;
  } else {
    const Mat3 drvec = eye(3) * step_size;
    C_diff = rvec2rot(drvec.col(i), 1e-8) * C;
  }
  return tf(C_diff, r);
}

Mat4 tf_perturb_trans(const Mat4 &T, const double step_size, const int i) {
  const Mat3 C = tf_rot(T);
  const Vec3 r = tf_trans(T);

  Vec3 r_diff;
  if (i == -1) {
    r_diff = r + ones(3, 1) * step_size;
  } else {
    const Mat3 dr = eye(3) * step_size;
    r_diff = r + dr.col(i);
  }
  return tf(C, r_diff);
}

Mat4 tf_perturb(const Mat4 &T, const double dr, const double drot) {
  const double dx = randf(dr, -dr);
  const double dy = randf(dr, -dr);
  const double dz = randf(dr, -dr);
  const double drotx = randf(drot, -drot);
  const double droty = randf(drot, -drot);
  const double drotz = randf(drot, -drot);

  auto T_perturbed = tf_perturb_trans(T, dx, 0);
  T_perturbed = tf_perturb_trans(T_perturbed, dy, 1);
  T_perturbed = tf_perturb_trans(T_perturbed, dz, 2);

  T_perturbed = tf_perturb_rot(T_perturbed, drotx, 0);
  T_perturbed = tf_perturb_rot(T_perturbed, droty, 1);
  T_perturbed = tf_perturb_rot(T_perturbed, drotz, 2);

  return T_perturbed;
}

Vec3 tf_point(const Mat4 &T, const Vec3 &p) {
  return (T * p.homogeneous()).head(3);
}

/**
 * Inverse Quaternion `q`.
 */
static void quat_inv(const double q[4], double q_inv[4]) {
  q_inv[0] = q[0];
  q_inv[1] = -q[1];
  q_inv[2] = -q[2];
  q_inv[3] = -q[3];
}

/**
 * Quaternion left-multiply `p` with `q`, results are outputted to `r`.
 */
static void quat_lmul(const double p[4], const double q[4], double r[4]) {
  assert(p != NULL);
  assert(q != NULL);
  assert(r != NULL);

  const double pw = p[0];
  const double px = p[1];
  const double py = p[2];
  const double pz = p[3];

  r[0] = pw * q[0] - px * q[1] - py * q[2] - pz * q[3];
  r[1] = px * q[0] + pw * q[1] - pz * q[2] + py * q[3];
  r[2] = py * q[0] + pz * q[1] + pw * q[2] - px * q[3];
  r[3] = pz * q[0] - py * q[1] + px * q[2] + pw * q[3];
}

/**
 * Quaternion multiply `p` with `q`, results are outputted to `r`.
 */
static void quat_mul(const double p[4], const double q[4], double r[4]) {
  assert(p != NULL);
  assert(q != NULL);
  assert(r != NULL);
  quat_lmul(p, q, r);
}

void pose_diff(const double pose0[7],
               const double pose1[7],
               double *dr,
               double *drot) {
  assert(pose0 != NULL);
  assert(pose1 != NULL);

  // dr
  Eigen::Vector3d dpos;
  dpos(0) = pose0[0] - pose1[0];
  dpos(1) = pose0[1] - pose1[1];
  dpos(2) = pose0[2] - pose1[2];
  *dr = dpos.norm();

  // dq = quat_mul(quat_inv(q_meas), q_est);
  const double *q0 = pose0 + 3;
  const double *q1 = pose1 + 3;
  double q0_inv[4] = {0};
  double dq[4] = {0};
  quat_inv(q0, q0_inv);
  quat_mul(q0_inv, q1, dq);

  // dtheta = 2 * dq;
  Eigen::Vector3d dtheta;
  dtheta(0) = 2.0 * dq[1];
  dtheta(1) = 2.0 * dq[2];
  dtheta(2) = 2.0 * dq[3];
  *drot = dtheta.norm();
}

Mat3 rotx(const double theta) {
  Mat3 R;

  // clang-format off
  R << 1.0, 0.0, 0.0,
       0.0, cos(theta), sin(theta),
       0.0, -sin(theta), cos(theta);
  // clang-format on

  return R;
}

Mat3 roty(const double theta) {
  Mat3 R;

  // clang-format off
  R << cos(theta), 0.0, -sin(theta),
       0.0, 1.0, 0.0,
       sin(theta), 0.0, cos(theta);
  // clang-format on

  return R;
}

Mat3 rotz(const double theta) {
  Mat3 R;

  // clang-format off
  R << cos(theta), sin(theta), 0.0,
       -sin(theta), cos(theta), 0.0,
       0.0, 0.0, 1.0;
  // clang-format on

  return R;
}

Mat3 euler123(const Vec3 &euler) {
  // i.e. XYZ rotation sequence (body to world)
  const double phi = euler(0);
  const double theta = euler(1);
  const double psi = euler(2);

  const double R11 = cos(psi) * cos(theta);
  const double R21 = cos(psi) * sin(theta) * sin(phi) - sin(psi) * cos(phi);
  const double R31 = cos(psi) * sin(theta) * cos(phi) + sin(psi) * sin(phi);

  const double R12 = sin(psi) * cos(theta);
  const double R22 = sin(psi) * sin(theta) * sin(phi) + cos(psi) * cos(phi);
  const double R32 = sin(psi) * sin(theta) * cos(phi) - cos(psi) * sin(phi);

  const double R13 = -sin(theta);
  const double R23 = cos(theta) * sin(phi);
  const double R33 = cos(theta) * cos(phi);

  Mat3 R;
  // clang-format off
  R << R11, R12, R13,
       R21, R22, R23,
       R31, R32, R33;
  // clang-format on

  return R;
}

Mat3 euler321(const Vec3 &euler) {
  // i.e. ZYX rotation sequence (world to body)
  const double phi = euler.x();
  const double theta = euler.y();
  const double psi = euler.z();

  const double R11 = cos(psi) * cos(theta);
  const double R21 = sin(psi) * cos(theta);
  const double R31 = -sin(theta);

  const double R12 = cos(psi) * sin(theta) * sin(phi) - sin(psi) * cos(phi);
  const double R22 = sin(psi) * sin(theta) * sin(phi) + cos(psi) * cos(phi);
  const double R32 = cos(theta) * sin(phi);

  const double R13 = cos(psi) * sin(theta) * cos(phi) + sin(psi) * sin(phi);
  const double R23 = sin(psi) * sin(theta) * cos(phi) - cos(psi) * sin(phi);
  const double R33 = cos(theta) * cos(phi);

  Mat3 R;
  // clang-format off
  R << R11, R12, R13,
       R21, R22, R23,
       R31, R32, R33;
  // clang-format on

  return R;
}

Quat euler2quat(const Vec3 &euler) {
  const double phi = euler.x();
  const double theta = euler.y();
  const double psi = euler.z();

  const double c_phi = cos(phi / 2.0);
  const double c_theta = cos(theta / 2.0);
  const double c_psi = cos(psi / 2.0);
  const double s_phi = sin(phi / 2.0);
  const double s_theta = sin(theta / 2.0);
  const double s_psi = sin(psi / 2.0);

  const double qx = s_phi * c_theta * c_psi - c_phi * s_theta * s_psi;
  const double qy = c_phi * s_theta * c_psi + s_phi * c_theta * s_psi;
  const double qz = c_phi * c_theta * s_psi - s_phi * s_theta * c_psi;
  const double qw = c_phi * c_theta * c_psi + s_phi * s_theta * s_psi;

  const double mag = sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
  return Quat{qw / mag, qx / mag, qy / mag, qz / mag};
}

Mat3 vecs2rot(const Vec3 &a_B, const Vec3 &g) {
  // Create Quaternion from two vectors
  const double cos_theta = a_B.normalized().transpose() * g.normalized();
  const double half_cos = sqrt(0.5 * (1.0 + cos_theta));
  const double half_sin = sqrt(0.5 * (1.0 - cos_theta));
  const Vec3 w = a_B.cross(g).normalized();

  const double qw = half_cos;
  const double qx = half_sin * w(0);
  const double qy = half_sin * w(1);
  const double qz = half_sin * w(2);

  // Convert Quaternion to rotation matrix
  const double qx2 = qx * qx;
  const double qy2 = qy * qy;
  const double qz2 = qz * qz;
  const double qw2 = qw * qw;

  const double R11 = qw2 + qx2 - qy2 - qz2;
  const double R12 = 2 * (qx * qy - qw * qz);
  const double R13 = 2 * (qx * qz + qw * qy);

  const double R21 = 2 * (qx * qy + qw * qz);
  const double R22 = qw2 - qx2 + qy2 - qz2;
  const double R23 = 2 * (qy * qz - qw * qx);

  const double R31 = 2 * (qx * qz - qw * qy);
  const double R32 = 2 * (qy * qz + qw * qx);
  const double R33 = qw2 - qx2 - qy2 + qz2;

  Mat3 R;
  R << R11, R12, R13, R21, R22, R23, R31, R32, R33;
  return R;
}

Mat3 rvec2rot(const Vec3 &rvec, const double eps) {
  // Magnitude of rvec
  const double theta = sqrt(rvec.transpose() * rvec);
  // ^ basically norm(rvec), but faster

  // Check if rotation is too small
  if (theta < eps) {
    // clang-format off
    Mat3 R;
    R << 1.0, -rvec.z(), rvec.y(),
         rvec.z(), 1.0, -rvec.x(),
         -rvec.y(), rvec.x(), 1.0;
    return R;
    // clang-format on
  }

  // Convert rvec to rotation matrix
  const Vec3 rvec_normalized = rvec / theta;
  const double x = rvec_normalized(0);
  const double y = rvec_normalized(1);
  const double z = rvec_normalized(2);

  const double c = cos(theta);
  const double s = sin(theta);
  const double C = 1.0 - c;

  const double xs = x * s;
  const double ys = y * s;
  const double zs = z * s;

  const double xC = x * C;
  const double yC = y * C;
  const double zC = z * C;

  const double xyC = x * yC;
  const double yzC = y * zC;
  const double zxC = z * xC;

  // clang-format off
  Mat3 R;
  R << x * xC + c, xyC - zs, zxC + ys,
       xyC + zs, y * yC + c, yzC - xs,
       zxC - ys, yzC + xs, z * zC + c;
  return R;
  // clang-format on
}

Vec3 quat2euler(const Quat &q) {
  const double qw = q.w();
  const double qx = q.x();
  const double qy = q.y();
  const double qz = q.z();

  const double qw2 = qw * qw;
  const double qx2 = qx * qx;
  const double qy2 = qy * qy;
  const double qz2 = qz * qz;

  const double t1 = atan2(2 * (qx * qw + qz * qy), (qw2 - qx2 - qy2 + qz2));
  const double t2 = asin(2 * (qy * qw - qx * qz));
  const double t3 = atan2(2 * (qx * qy + qz * qw), (qw2 + qx2 - qy2 - qz2));

  return Vec3{t1, t2, t3};
}

Mat3 quat2rot(const Quat &q) {
  const double qw = q.w();
  const double qx = q.x();
  const double qy = q.y();
  const double qz = q.z();

  const double qx2 = qx * qx;
  const double qy2 = qy * qy;
  const double qz2 = qz * qz;
  const double qw2 = qw * qw;

  // Homogeneous form
  Mat3 C;
  // -- 1st row
  C(0, 0) = qw2 + qx2 - qy2 - qz2;
  C(0, 1) = 2 * (qx * qy - qw * qz);
  C(0, 2) = 2 * (qx * qz + qw * qy);
  // -- 2nd row
  C(1, 0) = 2 * (qx * qy + qw * qz);
  C(1, 1) = qw2 - qx2 + qy2 - qz2;
  C(1, 2) = 2 * (qy * qz - qw * qx);
  // -- 3rd row
  C(2, 0) = 2 * (qx * qz - qw * qy);
  C(2, 1) = 2 * (qy * qz + qw * qx);
  C(2, 2) = qw2 - qx2 - qy2 + qz2;

  return C;
}

Quat quat_delta(const Vec3 &dalpha) {
  const double half_norm = 0.5 * dalpha.norm();
  const Vec3 vector = sinc(half_norm) * 0.5 * dalpha;
  const double scalar = cos(half_norm);
  return Quat{scalar, vector(0), vector(1), vector(2)};
}

Mat4 quat_left(const Quat &q) {
  // clang-format off
  Mat4 Q_left;
  Q_left <<
    q.w(), -q.x(), -q.y(), -q.z(),
    q.x(), q.w(), -q.z(), q.y(),
    q.y(), q.z(), q.w(), -q.x(),
    q.z(), -q.y(), q.x(), q.w();
  // clang-format on

  return Q_left;
}

Mat4 quat_right(const Quat &q) {
  // clang-format off
  Mat4 Q_right;
  Q_right <<
    q.w(), -q.x(), -q.y(), -q.z(),
    q.x(), q.w(), q.z(), -q.y(),
    q.y(), -q.z(), q.w(), q.x(),
    q.z(), q.y(), -q.x(), q.w();
  // clang-format on

  return Q_right;
}

Mat4 quat_lmul(const Quat &q) {
  const double qw = q.w();
  const double qx = q.x();
  const double qy = q.y();
  const double qz = q.z();
  Mat4 lmul;
  // clang-format off
  lmul << qw, -qx, -qy, -qz,
          qx,  qw, -qz,  qy,
          qy,  qz,  qw, -qx,
          qz, -qy,  qx,  qw;
  // clang-format on
  return lmul;
}

Mat3 quat_lmul_xyz(const Quat &q) {
  Mat4 Q = quat_lmul(q);
  return Q.bottomRightCorner<3, 3>();
}

Mat4 quat_rmul(const Quat &q) {
  const double qw = q.w();
  const double qx = q.x();
  const double qy = q.y();
  const double qz = q.z();
  Mat4 lmul;
  // clang-format off
  lmul << qw, -qx, -qy, -qz,
          qx,  qw,  qz, -qy,
          qy, -qz,  qw,  qx,
          qz,  qy, -qx,  qw;
  // clang-format on
  return lmul;
}

Mat3 quat_rmul_xyz(const Quat &q) {
  Mat4 Q = quat_rmul(q);
  return Q.bottomRightCorner<3, 3>();
}

Mat3 quat_mat_xyz(const Mat4 &Q) { return Q.bottomRightCorner<3, 3>(); }

Eigen::Quaterniond
quat_average(const std::vector<Eigen::Quaterniond> &quaternions) {
  if (quaternions.empty()) {
    throw std::invalid_argument("Quaternion list is empty!");
  }

  // Accumulate the outer products of each quaternion
  Eigen::Matrix4d A = Eigen::Matrix4d::Zero();
  for (const auto &q : quaternions) {
    Eigen::Vector4d q_vec(q.w(), q.x(), q.y(), q.z());
    A += q_vec * q_vec.transpose();
  }

  // Normalize the matrix
  A /= static_cast<double>(quaternions.size());

  // Perform the Eigen decomposition of the covariance matrix
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eigenSolver(A);
  if (eigenSolver.info() != Eigen::Success) {
    throw std::runtime_error("Eigen decomposition failed");
  }

  // Extract the eigenvector corresponding to the largest eigenvalue
  Eigen::Vector4d average_quat_vec = eigenSolver.eigenvectors().col(3);
  // ^The last column corresponds to the largest eigenvalue

  // Convert the eigenvector to a quaternion
  const Eigen::Vector4d &q = average_quat_vec;
  Eigen::Quaterniond average_quaternion(q(0), q(1), q(2), q(3));

  // Normalize the resulting quaternion
  return average_quaternion.normalized();
}

Mat3 add_noise(const Mat3 &rot, const double n) {
  const Vec3 rpy_n{randf(-n, n), randf(-n, n), randf(-n, n)};
  const Vec3 rpy = quat2euler(Quat{rot}) + deg2rad(rpy_n);
  return euler321(rpy);
}

Vec3 add_noise(const Vec3 &pos, const double n) {
  const Vec3 pos_n{randf(-n, n), randf(-n, n), randf(-n, n)};
  return pos + pos_n;
}

Mat4 add_noise(const Mat4 &pose, const double pos_n, const double rot_n) {
  Vec3 pos = add_noise(tf_trans(pose), pos_n);
  Mat3 rot = add_noise(tf_rot(pose), rot_n);
  return tf(rot, pos);
}

void imu_init_attitude(const Vec3s w_m,
                       const Vec3s a_m,
                       Mat3 &C_WS,
                       const size_t buffer_size) {
  // Sample IMU measurements
  Vec3 sum_angular_vel = Vec3::Zero();
  Vec3 sum_linear_acc = Vec3::Zero();
  for (size_t i = 0; i < buffer_size; i++) {
    sum_angular_vel += w_m[i];
    sum_linear_acc += a_m[i];
  }

  // Initialize the initial orientation, so that the estimation
  // is consistent with the inertial frame.
  const Vec3 mean_accel = sum_linear_acc / buffer_size;
  const Vec3 gravity{0.0, 0.0, -9.81};
  C_WS = vecs2rot(mean_accel, -gravity);

  // Extract roll, pitch and set yaw to 0
  const Quat q_WS = Quat(C_WS);
  const Vec3 rpy = quat2euler(q_WS);
  const double roll = rpy(0);
  const double pitch = rpy(1);
  const double yaw = 0.0;
  C_WS = euler321(Vec3{roll, pitch, yaw});
}

} // namespace cartesian
