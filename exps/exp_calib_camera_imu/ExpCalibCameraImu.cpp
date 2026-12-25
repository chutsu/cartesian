/**
 * Camera-IMU calibration benchmark: the time delay
 *
 * Simulates a camera-IMU calibration dataset (a camera moving in front of an
 * AprilGrid, with the IMU measurements it would make) where the IMU time stamps
 * are late by a known time delay, and puts it through `CalibCameraImu` with
 * each of the time delay methods, to see how well the time delay and the
 * camera-IMU extrinsic are recovered, and how that depends on the delay and on
 * the noise of the pixels and of the IMU.
 *
 * Settings are read from a YAML file, see config.yaml.
 *
 * Usage: exp_calib_camera_imu <config.yaml>
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <iterator>
#include <map>
#include <random>

#include "calib/aprilgrid/AprilGrid.hpp"
#include "calib/CalibCameraImu.hpp"
#include "calib/CalibInit.hpp"
#include "calib/CalibTargetGeometry.hpp"
#include "camera/CameraGeometry.hpp"
#include "core/DataType.hpp"
#include "core/Filesystem.hpp"
#include "core/Geometry.hpp"
#include "core/LinearAlgebra.hpp"
#include "core/Macros.hpp"
#include "core/SO3.hpp"
#include "core/Time.hpp"
#include "core/Transform.hpp"
#include "core/YamlConfig.hpp"
#include "factors/Factor.hpp"
#include "imu/ImuBuffer.hpp"
#include "imu/ImuGeometry.hpp"
#include "imu/ImuParams.hpp"
#include "imu/ImuPreintegrate.hpp"
#include "sim/SimCalib.hpp"
#include "timeline/timeline.hpp"

using namespace cartesian;

/** Fatal with the error of `status`, for the errors the experiment stops on */
static void check(const Status &status) {
  if (status.ok() == false) {
    FATAL("%s", status.error.c_str());
  }
}

/******************************************************************************
 * SETTINGS
 *****************************************************************************/

/** Noise of the simulated measurements */
struct NoiseLevel {
  std::string name;
  double pixel; // Std of the noise of the corners [px]
  double imu;   // Noise of the IMU, as a fraction of its noise density
  bool clean() const { return pixel == 0.0 && imu == 0.0; }
};

struct Settings {
  fs::path output_dir;
  unsigned int seed;
  int num_seeds;
  double camera_rate;
  std::string trajectory;
  double radius;
  double duration;
  int max_iters;
  double tolerance_ms;
  Vec3 init_position;
  Vec3 init_rotation_deg;
  std::vector<std::string> td_methods;
  std::vector<double> true_delays_ms;
  std::vector<NoiseLevel> noise_levels;

  // EuRoC time delay sweep (optional, runs if `euroc.data_dir` is set)
  fs::path euroc_dir;
  std::vector<double> euroc_delays_ms;
  int euroc_max_iters = 60;
  double euroc_tolerance_ms = 2.0;                // Error of delays up to 15 ms
  double euroc_tolerance_large_ms = 6.0;          // Error of delays above 15 ms
  Vec3 euroc_ref_position{0.065, -0.021, -0.009}; // Published camera-imu [m]
  double euroc_position_tolerance_m = 0.03;
  double euroc_baseline_td_tolerance_ms = 5.0;

  /** Load the settings of the config file `config_file` */
  Status load(const std::string &config_file) {
    ASSIGN_OR_RETURN(const YamlConfig config, YamlConfig::load(config_file));
    RETURN_IF_ERROR(parse(config, "output_dir", output_dir));
    RETURN_IF_ERROR(parse(config, "seed", seed));
    RETURN_IF_ERROR(parse(config, "num_seeds", num_seeds));
    RETURN_IF_ERROR(parse(config, "camera_rate", camera_rate));
    RETURN_IF_ERROR(parse(config, "trajectory.type", trajectory));
    RETURN_IF_ERROR(parse(config, "trajectory.radius", radius));
    RETURN_IF_ERROR(parse(config, "trajectory.duration", duration));
    RETURN_IF_ERROR(parse(config, "max_iters", max_iters));
    RETURN_IF_ERROR(parse(config, "tolerance_ms", tolerance_ms));
    RETURN_IF_ERROR(parse(config, "init_extrinsic.position", init_position));
    const auto rotation_key = "init_extrinsic.rotation_deg";
    RETURN_IF_ERROR(parse(config, rotation_key, init_rotation_deg));
    RETURN_IF_ERROR(parse(config, "td_methods", td_methods));
    RETURN_IF_ERROR(parse(config, "true_delays_ms", true_delays_ms));

    if (config.root["euroc"]) {
      RETURN_IF_ERROR(parse(config, "euroc.data_dir", euroc_dir));
      RETURN_IF_ERROR(parse(config, "euroc.delays_ms", euroc_delays_ms));
      auto get = [&](const char *name, auto &value) {
        return parse(config, std::string{"euroc."} + name, value);
      };
      RETURN_IF_ERROR(get("max_iters", euroc_max_iters));
      RETURN_IF_ERROR(get("tolerance_ms", euroc_tolerance_ms));
      RETURN_IF_ERROR(get("tolerance_large_ms", euroc_tolerance_large_ms));
      RETURN_IF_ERROR(get("ref_position", euroc_ref_position));
      RETURN_IF_ERROR(get("position_tolerance_m", euroc_position_tolerance_m));
      auto &td_tol = euroc_baseline_td_tolerance_ms;
      RETURN_IF_ERROR(get("baseline_td_tolerance_ms", td_tol));
    }

    for (const auto &node : config.root["noise_levels"]) {
      NoiseLevel level;
      level.name = node.first.as<std::string>();
      level.pixel = node.second["pixel"].as<double>();
      level.imu = node.second["imu"].as<double>();
      noise_levels.push_back(level);
    }

    return {};
  }
};

/******************************************************************************
 * CAMERA ERROR WITH THE PIXEL VELOCITY
 *****************************************************************************/

// Forward declaration
struct CalibCameraImuFactorPixelVelocity;

/**
 * Camera error with the pixel velocity
 *
 * The reprojection error of a target point measured at `z_k` in the view at
 * `ts_k`, with the measurement corrected for the time delay `td` [s] between
 * the camera and the imu by the velocity of the pixel, the difference between
 * its measurement in this view and in the previous one at `ts_km1`:
 *
 *   z_corrected = z_k - td * (z_k - z_km1) / (ts_k - ts_km1)
 *
 * Parameter blocks: sensor pose at k, target pose, target point, target
 * extrinsic, imu extrinsic, camera extrinsic, camera intrinsics and the time
 * delay.
 */
struct CalibCameraImuFactorPixelVelocity : Factor {
  using Ptr = std::shared_ptr<CalibCameraImuFactorPixelVelocity>;

  CameraGeometry::Ptr camera_geometry;
  Vec2 z_k;
  Vec2 v_k; // Pixel velocity [px / s]
  Mat2 covar;
  Mat2 info;
  Mat2 sqrt_info;
  mutable bool valid = true;
  mutable Vec2 residuals;

  CalibCameraImuFactorPixelVelocity(
      const CameraGeometry::Ptr &camera_geometry,
      const std::vector<double *> &param_ptrs,
      const std::vector<ParamBlock::Type> &param_types,
      const Vec2 &z_k,
      const Vec2 &v_k,
      const Mat2 &covar);

  /**
   * Create residual block of the point `point_id`, seen at `z_km1` at `ts_km1`
   */
  static CalibCameraImuFactorPixelVelocity::Ptr
  create(const timestamp_t ts_km1,
         const timestamp_t ts_k,
         const CameraGeometry::Ptr &camera,
         const ImuGeometry::Ptr &imu,
         const CalibTargetGeometry::Ptr &target,
         double *sensor_pose_k,
         double *target_pose,
         double *time_delay,
         const int point_id,
         const Vec2 &z_km1,
         const Vec2 &z_k,
         const Mat2 &covar = eye(2));

  bool get_residuals(Vec2 &r) const;

  bool eval(double const *const *params,
            double *res,
            double **jacs) const override;
};

CalibCameraImuFactorPixelVelocity::CalibCameraImuFactorPixelVelocity(
    const CameraGeometry::Ptr &camera_geometry,
    const std::vector<double *> &param_ptrs,
    const std::vector<ParamBlock::Type> &param_types,
    const Vec2 &z_k,
    const Vec2 &v_k,
    const Mat2 &covar)
    : Factor{"CalibCameraImuFactorPixelVelocity", param_ptrs, param_types, 2},
      camera_geometry{camera_geometry}, z_k{z_k}, v_k{v_k}, covar{covar},
      info{covar.inverse()}, sqrt_info{info.llt().matrixU()} {}

CalibCameraImuFactorPixelVelocity::Ptr
CalibCameraImuFactorPixelVelocity::create(
    const timestamp_t ts_km1,
    const timestamp_t ts_k,
    const CameraGeometry::Ptr &camera,
    const ImuGeometry::Ptr &imu,
    const CalibTargetGeometry::Ptr &target,
    double *sensor_pose_k,
    double *target_pose,
    double *time_delay,
    const int point_id,
    const Vec2 &z_km1,
    const Vec2 &z_k,
    const Mat2 &covar) {
  std::vector<double *> ptrs;
  ptrs.push_back(sensor_pose_k);                   // Sensor pose T_WS at k
  ptrs.push_back(target_pose);                     // Target pose T_WT0
  ptrs.push_back(target->points[point_id].data()); // Target point p_Tj
  ptrs.push_back(target->extrinsic.data());        // Target extrinsic T_T0Tj
  ptrs.push_back(imu->extrinsic.data());           // Imu extrinsic T_C0S
  ptrs.push_back(camera->extrinsic.data());        // Camera extrinsic T_C0Ci
  ptrs.push_back(camera->intrinsic.data());        // Camera intrinsic
  ptrs.push_back(time_delay);                      // Time-delay

  std::vector<ParamBlock::Type> types;
  types.push_back(ParamBlock::POSE);      // Sensor pose T_WS at k
  types.push_back(ParamBlock::POSE);      // Target pose T_WT0
  types.push_back(ParamBlock::POINT);     // Target point p_Tj
  types.push_back(ParamBlock::EXTRINSIC); // Target extrinsic T_T0Tj
  types.push_back(ParamBlock::EXTRINSIC); // Imu extrinsic T_C0S
  types.push_back(ParamBlock::EXTRINSIC); // Camera extrinsic T_C0Ci
  const int intrinsic_size = camera->intrinsic.size();
  types.push_back(ParamBlock::intrinsic_type(intrinsic_size));
  types.push_back(ParamBlock::TIME_DELAY); // Time-delay

  const Vec2 v_k = (z_k - z_km1) / ts2sec(ts_k - ts_km1);
  using PixelVelocity = CalibCameraImuFactorPixelVelocity;
  return std::make_shared<PixelVelocity>(camera, ptrs, types, z_k, v_k, covar);
}

bool CalibCameraImuFactorPixelVelocity::get_residuals(Vec2 &r) const {
  r = residuals;
  return valid;
}

bool CalibCameraImuFactorPixelVelocity::eval(double const *const *params,
                                             double *res,
                                             double **jacs) const {
  // Map shared parameters
  const Mat4 T_WS_k = tf(params[0]);               // Sensor pose
  const Mat4 T_WT0 = tf(params[1]);                // Target pose
  const Eigen::Map<const Vec3> p_Tj(params[2], 3); // Target point
  const Mat4 T_T0Tj = tf(params[3]);               // Target extrinsic
  const Mat4 T_C0S = tf(params[4]);                // Imu extrinsic
  const Mat4 T_C0Ci = tf(params[5]);               // Camera extrinsic
  const int intrinsic_size = camera_geometry->intrinsic.size();
  Eigen::Map<const VecX> intrinsic(params[6], intrinsic_size);
  const double time_delay = params[7][0]; // Time delay

  // Transform and project point to image plane
  valid = true;
  const Mat4 T_CiC0 = tf_inv(T_C0Ci);
  const Mat4 T_SW_k = tf_inv(T_WS_k);
  const Mat4 T_CiTj = T_CiC0 * T_C0S * T_SW_k * T_WT0 * T_T0Tj;
  const Vec3 p_Ci = tf_point(T_CiTj, p_Tj);
  const auto camera_model = camera_geometry->camera_model;
  const Vec2i resolution = camera_geometry->resolution;
  Vec2 z_hat;
  if (camera_model->project(resolution, intrinsic, p_Ci, z_hat) != 0) {
    valid = false;
    Eigen::Map<Vec2> r(res);
    r.setZero();
    residuals.setZero();
    return true;
  }

  // Residuals
  const Vec2 z_corrected = z_k - (time_delay * v_k);
  Eigen::Map<Vec2> r(res);
  r = sqrt_info * (z_corrected - z_hat);
  residuals = z_corrected - z_hat;

  // Jacobians
  const MatX Jh = camera_model->project_jacobian(intrinsic, p_Ci);
  const MatX Jhw = -1.0 * sqrt_info * Jh;
  if (jacs == nullptr || !valid) {
    return true;
  }

  // -- Jacobians w.r.t imu pose T_WS
  if (jacs[0]) {
    const Vec3 r_WS = tf_trans(T_WS_k);
    const Mat3 C_WS = tf_rot(T_WS_k);
    const Mat4 T_CiS = T_CiC0 * T_C0S;
    const Mat4 T_CiW = T_CiS * T_SW_k;
    const Mat3 C_CiW = tf_rot(T_CiW);
    const Vec3 p_W = tf_point(T_WT0 * T_T0Tj, p_Tj);

    Eigen::Map<Mat<2, 6, Eigen::RowMajor>> J(jacs[0]);
    J.setZero();
    if (valid) {
      J.block<2, 3>(0, 0) = Jhw * -C_CiW;
      J.block<2, 3>(0, 3) = Jhw * -C_CiW * skew(p_W - r_WS) * -C_WS;
    }
  }

  // -- Jacobians w.r.t target pose T_WT0
  if (jacs[1]) {
    const Mat4 T_CiS = T_CiC0 * T_C0S;
    const Mat3 C_CiW = tf_rot(T_CiS * T_SW_k);
    const Mat3 C_WT0 = tf_rot(T_WT0);
    const Vec3 p_T0 = tf_point(T_T0Tj, p_Tj);

    Eigen::Map<Mat<2, 6, Eigen::RowMajor>> J(jacs[1]);
    J.setZero();
    if (valid) {
      J.block<2, 3>(0, 0) = Jhw * C_CiW;
      J.block<2, 3>(0, 3) = Jhw * C_CiW * -C_WT0 * skew(p_T0);
    }
  }

  // -- Jacobians w.r.t target point p_Tj
  if (jacs[2]) {
    Eigen::Map<Mat<2, 3, Eigen::RowMajor>> J(jacs[2]);
    J.setZero();

    if (valid) {
      const Mat3 C_CiTj = tf_rot(T_CiTj);
      J = Jhw * C_CiTj;
    }
  }

  // -- Jacobians w.r.t target extrinsic T_T0Tj
  if (jacs[3]) {
    const Mat4 T_CiT0 = T_CiC0 * T_C0S * T_SW_k * T_WT0;
    const Mat3 C_CiT0 = tf_rot(T_CiT0);
    const Mat3 C_T0Tj = tf_rot(T_T0Tj);

    Eigen::Map<Mat<2, 6, Eigen::RowMajor>> J(jacs[3]);
    J.setZero();
    if (valid) {
      J.block<2, 3>(0, 0) = Jhw * C_CiT0;
      J.block<2, 3>(0, 3) = Jhw * C_CiT0 * -C_T0Tj * skew(p_Tj);
    }
  }

  // -- Jacobians w.r.t imu extrinsic T_C0S
  if (jacs[4]) {
    const Vec3 p_S = tf_point(T_WS_k.inverse() * T_WT0 * T_T0Tj, p_Tj);
    const Mat3 C_C0S = tf_rot(T_C0S);
    const Mat3 C_CiC0 = tf_rot(T_CiC0);

    Eigen::Map<Mat<2, 6, Eigen::RowMajor>> J(jacs[4]);
    J.setZero();
    if (valid) {
      J.block<2, 3>(0, 0) = Jhw * C_CiC0;
      J.block<2, 3>(0, 3) = Jhw * C_CiC0 * -C_C0S * skew(p_S);
    }
  }

  // -- Jacobians w.r.t camera extrinsic T_C0Ci
  if (jacs[5]) {
    const Vec3 p_C0 = tf_point(T_C0S * T_WS_k.inverse() * T_WT0 * T_T0Tj, p_Tj);
    const Vec3 r_C0Ci = tf_trans(T_C0Ci);
    const Mat3 C_CiC0 = tf_rot(T_CiC0);
    const Mat3 C_C0Ci = C_CiC0.transpose();

    Eigen::Map<Mat<2, 6, Eigen::RowMajor>> J(jacs[5]);
    J.setZero();
    if (valid) {
      J.block<2, 3>(0, 0) = Jhw * -C_CiC0;
      J.block<2, 3>(0, 3) = Jhw * -C_CiC0 * skew(p_C0 - r_C0Ci) * -C_C0Ci;
    }
  }

  // -- Jacobians w.r.t intrinsic
  if (jacs[6]) {
    Eigen::Map<MatXRowMajor> J(jacs[6], 2, intrinsic_size);
    J.setZero();
    if (valid) {
      J = -1.0 * sqrt_info * camera_model->params_jacobian(intrinsic, p_Ci);
    }
  }

  // -- Time-delay Jacobian (mode-specific)
  if (jacs[7]) {
    Eigen::Map<Vec2> J(jacs[7]);
    J.setZero();
    J = -sqrt_info * v_k;
  }

  return true;
}

/******************************************************************************
 * IMU ERROR WITH A TIME DELAY
 *****************************************************************************/

/**
 * Imu error with a time delay
 *
 * Same as `ImuFactor`, with a 5th parameter block: the time delay `td` [s]
 * between the imu and the poses. The time stamp of an imu measurement is the
 * physical time + `td`, so the measurements that belong to the poses `ts_i` and
 * `ts_j` are the ones in the window [ts_i + td, ts_j + td].
 *
 * `imu_buffer` has to have measurements before `ts_i` and after `ts_j`, as much
 * as the largest time delay (the ends are held when it does not). On every
 * evaluation the measurements of the shifted window are pre-integrated, so the
 * noise of the measurements in the window is the noise the covariance expects.
 * The covariance, and the jacobians with respect to the biases, are the ones of
 * the window without the shift.
 *
 * Parameter blocks: pose i, velocity i, biases i, pose j, velocity j, biases j,
 * time delay. Residuals: position, velocity, rotation, accelerometer bias and
 * gyroscope bias.
 */
struct ImuFactorTimeDelay : Factor {
  using Ptr = std::shared_ptr<ImuFactorTimeDelay>;

  // Imu parameters and data
  const ImuParams imu_params;
  const ImuBuffer imu_buffer;
  const timestamp_t ts_i;
  const timestamp_t ts_j;

  // Pre-integration of the window without the shift, at the biases of state i
  Quat dq{1.0, 0.0, 0.0, 0.0};  // Relative rotation
  Vec3 dr{0.0, 0.0, 0.0};       // Relative position
  Vec3 dv{0.0, 0.0, 0.0};       // Relative velocity
  Vec3 ba{0.0, 0.0, 0.0};       // Accelerometer bias
  Vec3 bg{0.0, 0.0, 0.0};       // Gyroscope bias
  double Dt = 0.0;              // Duration of the window [s]
  MatX state_F = eye(15);       // State jacobian (r, theta, v, ba, bg)
  MatX state_P = zeros(15, 15); // State covariance (r, theta, v, ba, bg)
  // Square root information (r, v, theta, ba, bg)
  MatX sqrt_info = eye(15, 15);

  ImuFactorTimeDelay(const std::vector<double *> &param_ptrs,
                     const std::vector<ParamBlock::Type> &param_types,
                     const ImuParams &imu_params,
                     const ImuBuffer &imu_buffer,
                     const timestamp_t ts_i,
                     const timestamp_t ts_j);

  /** Create residual block */
  static ImuFactorTimeDelay::Ptr create(const ImuParams &imu_params,
                                        const ImuBuffer &imu_buffer,
                                        const timestamp_t ts_i,
                                        const timestamp_t ts_j,
                                        double *pose_i,
                                        double *vel_i,
                                        double *ba_i,
                                        double *bg_i,
                                        double *pose_j,
                                        double *vel_j,
                                        double *ba_j,
                                        double *bg_j,
                                        double *time_delay);

  /** Manually set square root information */
  void set_sqrt_info(const MatX &sqrt_info);

  /**
   * Pre-integrate the window shifted by the time delay `td` [s], at the biases
   * the error was linearized at: the relative rotation, position and velocity,
   * and the angular velocity and acceleration (biases removed) at the start
   * and the end of the window.
   */
  void shifted_preintegration(const double td,
                              Quat &dq,
                              Vec3 &dr,
                              Vec3 &dv,
                              Vec3 &w_start,
                              Vec3 &a_start,
                              Vec3 &w_end,
                              Vec3 &a_end) const;

  /** Evaluate with minimial Jacobians */
  bool eval(double const *const *params,
            double *res,
            double **jacs) const override;

  /** Pre-integrate the window without the shift */
  void propagate();
};

namespace {

/** Imu measurements at times [s] relative to a time stamp */
struct Window {
  std::vector<double> t;
  std::vector<Vec3> acc;
  std::vector<Vec3> gyr;
};

/**
 * Imu measurements between `t_start` and `t_end` [s after `ts_ref`]: the ones
 * of the buffer in between, and the interpolated ones at the two ends. The
 * measurements are held constant beyond the first and last of the buffer.
 *
 * Times are relative and in double precision, so the window can be moved by
 * less than a nanosecond.
 */
Window make_window(const ImuBuffer &buffer,
                   const timestamp_t ts_ref,
                   const double t_start,
                   const double t_end) {
  const int n = buffer.size();
  assert(n > 0);
  assert(t_end > t_start);

  std::vector<double> times(n);
  for (int k = 0; k < n; ++k) {
    times[k] = ts2sec(buffer.getTimestamp(k) - ts_ref);
  }

  auto value_at = [&](const double t, Vec3 &acc, Vec3 &gyr) {
    if (t <= times.front()) {
      acc = buffer.getAcc(0);
      gyr = buffer.getGyr(0);
      return;
    }
    if (t >= times.back()) {
      acc = buffer.getAcc(n - 1);
      gyr = buffer.getGyr(n - 1);
      return;
    }
    int k = 0;
    while (times[k + 1] <= t) {
      ++k;
    }
    const double alpha = (t - times[k]) / (times[k + 1] - times[k]);
    acc = (1.0 - alpha) * buffer.getAcc(k) + alpha * buffer.getAcc(k + 1);
    gyr = (1.0 - alpha) * buffer.getGyr(k) + alpha * buffer.getGyr(k + 1);
  };

  Window w;
  Vec3 acc;
  Vec3 gyr;
  value_at(t_start, acc, gyr);
  w.t.push_back(t_start);
  w.acc.push_back(acc);
  w.gyr.push_back(gyr);
  for (int k = 0; k < n; ++k) {
    if (times[k] > t_start && times[k] < t_end) {
      w.t.push_back(times[k]);
      w.acc.push_back(buffer.getAcc(k));
      w.gyr.push_back(buffer.getGyr(k));
    }
  }
  value_at(t_end, acc, gyr);
  w.t.push_back(t_end);
  w.acc.push_back(acc);
  w.gyr.push_back(gyr);
  return w;
}

/**
 * One mid-point step of `dt` [s] of the relative rotation, position and
 * velocity. The same scheme as `ImuPreintegrate`, which the covariance and the
 * jacobians with respect to the biases come from.
 */
void step(const Quat &dq_i,
          const Vec3 &dr_i,
          const Vec3 &dv_i,
          const Vec3 &ba,
          const Vec3 &bg,
          const Vec3 &w_k,
          const Vec3 &w_kp1,
          const Vec3 &a_k,
          const Vec3 &a_kp1,
          const double dt,
          Quat &dq_j,
          Vec3 &dr_j,
          Vec3 &dv_j) {
  const Vec3 w = 0.5 * (w_k + w_kp1) - bg;
  dq_j = dq_i * quat_delta(w * dt);

  const Vec3 acc_i = dq_i * (a_k - ba);
  const Vec3 acc_j = dq_j * (a_kp1 - ba);
  const Vec3 a = 0.5 * (acc_i + acc_j);
  dr_j = dr_i + dv_i * dt + 0.5 * a * dt * dt;
  dv_j = dv_i + a * dt;
}

} // namespace

ImuFactorTimeDelay::ImuFactorTimeDelay(
    const std::vector<double *> &param_ptrs,
    const std::vector<ParamBlock::Type> &param_types,
    const ImuParams &imu_params_,
    const ImuBuffer &imu_buffer_,
    const timestamp_t ts_i,
    const timestamp_t ts_j)
    : Factor{"ImuFactorTimeDelay", param_ptrs, param_types, 15},
      imu_params{imu_params_}, imu_buffer{imu_buffer_}, ts_i{ts_i}, ts_j{ts_j} {
  assert(param_ptrs.size() == 5);
  assert(imu_params.acc_noise_density > 0);
  assert(imu_params.gyr_noise_density > 0);
  assert(imu_params.bias_walk_acc > 0);
  assert(imu_params.bias_walk_gyr > 0);
  assert(imu_params.g.norm() > 0);
  propagate();
}

ImuFactorTimeDelay::Ptr ImuFactorTimeDelay::create(const ImuParams &imu_params,
                                                   const ImuBuffer &imu_buffer,
                                                   const timestamp_t ts_i,
                                                   const timestamp_t ts_j,
                                                   double *pose_i,
                                                   double *vel_i,
                                                   double *ba_i,
                                                   double *bg_i,
                                                   double *pose_j,
                                                   double *vel_j,
                                                   double *ba_j,
                                                   double *bg_j,
                                                   double *time_delay) {
  std::vector<double *> param_ptrs{pose_i, vel_i, ba_i, bg_i};
  param_ptrs.insert(param_ptrs.end(), {pose_j, vel_j, ba_j, bg_j, time_delay});

  const auto pose = ParamBlock::POSE;
  const auto vel = ParamBlock::VELOCITY;
  const auto ba = ParamBlock::BIAS_ACC;
  const auto bg = ParamBlock::BIAS_GYR;
  const auto td = ParamBlock::TIME_DELAY;
  std::vector<ParamBlock::Type> param_types{pose, vel, ba, bg};
  param_types.insert(param_types.end(), {pose, vel, ba, bg, td});
  return std::make_shared<ImuFactorTimeDelay>(param_ptrs,
                                              param_types,
                                              imu_params,
                                              imu_buffer,
                                              ts_i,
                                              ts_j);
}

void ImuFactorTimeDelay::set_sqrt_info(const MatX &sqrt_info) {
  this->sqrt_info = sqrt_info;
}

void ImuFactorTimeDelay::propagate() {
  // Pre-integrate around the biases of the first state, with the measurements
  // of the window of the poses
  const Vec3 ba_i = Eigen::Map<const Vec3>(param_ptrs[2]);
  const Vec3 bg_i = Eigen::Map<const Vec3>(param_ptrs[3]);

  const Window w = make_window(imu_buffer, ts_i, 0.0, ts2sec(ts_j - ts_i));
  ImuBuffer window_buffer;
  for (size_t k = 0; k < w.t.size(); ++k) {
    window_buffer.add(ts_i + sec2ts(w.t[k]), w.acc[k], w.gyr[k]);
  }
  const ImuPreintegrate pint{imu_params, window_buffer, ba_i, bg_i};

  dq = pint.dq;
  dr = pint.dr;
  dv = pint.dv;
  ba = pint.ba;
  bg = pint.bg;
  Dt = pint.Dt;
  state_F = pint.state_F;
  state_P = pint.state_P;

  // The covariance is ordered like F and G (position, rotation, velocity,
  // accel bias, gyro bias), but the residual is ordered (position, velocity,
  // rotation, accel bias, gyro bias). Swap the rotation and velocity blocks
  // before inverting, so the square root information whitens the residual.
  MatX P = state_P;
  P.block<3, 15>(3, 0).swap(P.block<3, 15>(6, 0)); // Swap rows
  P.block<15, 3>(0, 3).swap(P.block<15, 3>(0, 6)); // Swap columns
  sqrt_info = P.inverse().llt().matrixU();
}

void ImuFactorTimeDelay::shifted_preintegration(const double td,
                                                Quat &dq,
                                                Vec3 &dr,
                                                Vec3 &dv,
                                                Vec3 &w_start,
                                                Vec3 &a_start,
                                                Vec3 &w_end,
                                                Vec3 &a_end) const {
  const Window w = make_window(imu_buffer, ts_i, td, td + Dt);

  dq = Quat{1.0, 0.0, 0.0, 0.0};
  dr = Vec3::Zero();
  dv = Vec3::Zero();
  for (size_t k = 0; k + 1 < w.t.size(); ++k) {
    Quat dq_j;
    Vec3 dr_j;
    Vec3 dv_j;
    step(dq,
         dr,
         dv,
         ba,
         bg,
         w.gyr[k],
         w.gyr[k + 1],
         w.acc[k],
         w.acc[k + 1],
         w.t[k + 1] - w.t[k],
         dq_j,
         dr_j,
         dv_j);
    dq = dq_j;
    dr = dr_j;
    dv = dv_j;
  }

  w_start = w.gyr.front() - bg;
  a_start = w.acc.front() - ba;
  w_end = w.gyr.back() - bg;
  a_end = w.acc.back() - ba;
}

bool ImuFactorTimeDelay::eval(double const *const *params,
                              double *res,
                              double **jacs) const {
  // Map parameters out
  const Mat4 T_i = tf(params[0]);
  Eigen::Map<const Vec3> v_i(params[1]);
  Eigen::Map<const Vec3> ba_i(params[2]);
  Eigen::Map<const Vec3> bg_i(params[3]);
  const Mat4 T_j = tf(params[4]);
  Eigen::Map<const Vec3> v_j(params[5]);
  Eigen::Map<const Vec3> ba_j(params[6]);
  Eigen::Map<const Vec3> bg_j(params[7]);

  const Quat &q_i = tf_quat(T_i);
  const Mat3 &C_i = tf_rot(T_i);
  const Vec3 &r_i = tf_trans(T_i);

  const Quat &q_j = tf_quat(T_j);
  const Mat3 &C_j = tf_rot(T_j);
  const Vec3 &r_j = tf_trans(T_j);

  // Relative rotation, position and velocity of the window, shifted by the time
  // delay
  const double td = params[8][0];
  Quat dq_u;
  Vec3 dr_u;
  Vec3 dv_u;
  Vec3 w_start;
  Vec3 a_start;
  Vec3 w_end;
  Vec3 a_end;
  shifted_preintegration(td, dq_u, dr_u, dv_u, w_start, a_start, w_end, a_end);

  // Correct for the biases to first order, with the jacobians of the
  // pre-integration
  const Mat3 dr_dba = state_F.block<3, 3>(0, 9);
  const Mat3 dr_dbg = state_F.block<3, 3>(0, 12);
  const Mat3 dq_dbg = state_F.block<3, 3>(3, 12);
  const Mat3 dv_dba = state_F.block<3, 3>(6, 9);
  const Mat3 dv_dbg = state_F.block<3, 3>(6, 12);
  const Vec3 dba = ba_i - ba;
  const Vec3 dbg = bg_i - bg;
  const Vec3 dhtheta = 0.5 * (dq_dbg * dbg);
  const Quat dq_theta{1.0, dhtheta.x(), dhtheta.y(), dhtheta.z()};
  const Quat dq = dq_u * dq_theta;
  const Vec3 dr = dr_u + dr_dba * dba + dr_dbg * dbg;
  const Vec3 dv = dv_u + dv_dba * dba + dv_dbg * dbg;

  // Form residuals
  const double Dt_sq = Dt * Dt;
  const Vec3 &g = imu_params.g;
  const Mat3 &C_iT = C_i.transpose();
  const Quat &dq_inv = dq.inverse();
  const Quat &qi_inv = q_i.inverse();

  const Vec3 &dr_est = C_iT * ((r_j - r_i) - (v_i * Dt) + (0.5 * g * Dt_sq));
  const Vec3 &dv_est = C_iT * ((v_j - v_i) + (g * Dt));
  const Quat &dq_est = qi_inv * q_j;

  const Vec3 &err_pos = dr_est - dr;
  const Vec3 &err_vel = dv_est - dv;
  const Vec3 &err_rot = 2.0 * (dq_inv * dq_est).vec();
  const Vec3 &err_ba = ba_j - ba_i;
  const Vec3 &err_bg = bg_j - bg_i;

  Eigen::Map<VecX> r(res, 15);
  r.segment(0, 3) = err_pos;
  r.segment(3, 3) = err_vel;
  r.segment(6, 3) = err_rot;
  r.segment(9, 3) = err_ba;
  r.segment(12, 3) = err_bg;
  r = sqrt_info * r;

  // Form Jacobians
  if (jacs == nullptr) {
    return true;
  }

  // Jacobian w.r.t pose i
  if (jacs[0]) {
    const Quat q_ji{C_j.transpose() * C_i};
    const Mat4 q_left_dq_right = quat_left(q_ji) * quat_right(dq);
    const Mat3 dtheta_dCi = -(q_left_dq_right).block<3, 3>(1, 1);

    Eigen::Map<Mat<15, 6, Eigen::RowMajor>> J(jacs[0]);
    J.setZero();
    J.block<3, 3>(0, 0) = -C_iT;        // dr w.r.t r_i
    J.block<3, 3>(0, 3) = skew(dr_est); // dr w.r.t C_i
    J.block<3, 3>(3, 3) = skew(dv_est); // dv w.r.t C_i
    J.block<3, 3>(6, 3) = dtheta_dCi;   // dtheta w.r.t C_i
    J = sqrt_info * J;
  }

  // Jacobian w.r.t velocity i
  if (jacs[1]) {
    Eigen::Map<Mat<15, 3, Eigen::RowMajor>> J(jacs[1]);
    J.setZero();
    J.block<3, 3>(0, 0) = -C_i.transpose() * Dt; // dr w.r.t v_i
    J.block<3, 3>(3, 0) = -C_i.transpose();      // dv w.r.t v_i
    J = sqrt_info * J;
  }

  // Jacobian w.r.t accelerometer bias i
  if (jacs[2]) {
    Eigen::Map<Mat<15, 3, Eigen::RowMajor>> J(jacs[2]);
    J.setZero();
    J.block<3, 3>(0, 0) = -dr_dba; // dr w.r.t ba
    J.block<3, 3>(3, 0) = -dv_dba; // dv w.r.t ba
    J.block<3, 3>(9, 0) = -eye(3);
    J = sqrt_info * J;
  }

  // Jacobian w.r.t gyroscope bias i
  if (jacs[3]) {
    const Quat dq_ji{C_j.transpose() * C_i * dq.toRotationMatrix()};
    const Mat3 dQ_left_xyz = quat_left(dq_ji).block<3, 3>(1, 1);

    Eigen::Map<Mat<15, 3, Eigen::RowMajor>> J(jacs[3]);
    J.setZero();
    J.block<3, 3>(0, 0) = -dr_dbg;               // dr w.r.t bg
    J.block<3, 3>(3, 0) = -dv_dbg;               // dv w.r.t bg
    J.block<3, 3>(6, 0) = -dQ_left_xyz * dq_dbg; // dtheta w.r.t bg
    J.block<3, 3>(12, 0) = -eye(3);
    J = sqrt_info * J;
  }

  // Jacobian w.r.t. pose j
  if (jacs[4]) {
    const Quat error_rot = dq.inverse() * (q_i.inverse() * q_j);
    const Mat3 dtheta_dCj = quat_left(error_rot).block<3, 3>(1, 1);

    Eigen::Map<Mat<15, 6, Eigen::RowMajor>> J(jacs[4]);
    J.setZero();
    J.block<3, 3>(0, 0) = C_i.transpose(); // dr w.r.t r_j
    J.block<3, 3>(6, 3) = dtheta_dCj;      // dtheta w.r.t C_j
    J = sqrt_info * J;
  }

  // Jacobian w.r.t. velocity j
  if (jacs[5]) {
    Eigen::Map<Mat<15, 3, Eigen::RowMajor>> J(jacs[5]);
    J.setZero();
    J.block<3, 3>(3, 0) = C_i.transpose(); // dv w.r.t v_j
    J = sqrt_info * J;
  }

  // Jacobian w.r.t. accelerometer bias j
  if (jacs[6]) {
    Eigen::Map<Mat<15, 3, Eigen::RowMajor>> J(jacs[6]);
    J.setZero();
    J.block<3, 3>(9, 0) = eye(3);
    J = sqrt_info * J;
  }

  // Jacobian w.r.t. gyroscope bias j
  if (jacs[7]) {
    Eigen::Map<Mat<15, 3, Eigen::RowMajor>> J(jacs[7]);
    J.setZero();
    J.block<3, 3>(12, 0) = eye(3);
    J = sqrt_info * J;
  }

  // Jacobian w.r.t. time delay
  //
  // Moving the window by h moves its start and end, which removes the first
  // measurement and adds the last one, and rotates the frame of the relative
  // motion by w_start h, so
  //
  //   dq(td + h) = Exp(-w_start h) dq(td) Exp(w_end h)
  //   dv(td + h) = Exp(-w_start h) (dv(td) + h (dC a_end - a_start))
  //   dr(td + h) = Exp(-w_start h) (dr(td) + h (dv(td) - a_start Dt))
  if (jacs[8]) {
    const Mat3 dC = dq_u.toRotationMatrix();
    const Vec3 dr_td = dv_u - a_start * Dt - w_start.cross(dr_u);
    const Vec3 dv_td = dC * a_end - a_start - w_start.cross(dv_u);

    // dq' = dq Exp(eps), error = 2 vec(dq'^-1 dq_est) = 2 vec(Exp(-eps) q_e)
    const Mat3 C_dq = dq.toRotationMatrix();
    const Mat3 C_th = dq_theta.toRotationMatrix();
    const Vec3 eps = -C_dq.transpose() * w_start + C_th.transpose() * w_end;
    const Quat q_e = dq.inverse() * (q_i.inverse() * q_j);
    const Mat3 derr_deps = -quat_right(q_e).block<3, 3>(1, 1);

    Eigen::Map<Mat<15, 1>> J(jacs[8]);
    J.setZero();
    J.segment<3>(0) = -dr_td;          // dr w.r.t time delay
    J.segment<3>(3) = -dv_td;          // dv w.r.t time delay
    J.segment<3>(6) = derr_deps * eps; // dtheta w.r.t time delay
    J = sqrt_info * J;
  }

  return true;
}

/******************************************************************************
 * CALIBRATION
 *****************************************************************************/

/**
 * `CalibCameraImu` with the time delay methods of the benchmark:
 *
 * - POSE_INTERP: `CalibCameraImu` as it is
 * - PIXEL_VELOCITY: the camera errors are `CalibCameraImuFactorPixelVelocity`
 * - IMU: the camera errors do not use the time delay, and the imu error of the
 *   window between two views is an `ImuFactorTimeDelay`. It needs imu
 *   measurements after the window, so it is added once they have arrived: feed
 *   the imu measurements with `add_imu_measurement()`, and the rest is added by
 *   `solve()`.
 */
struct ExpCalibCameraImu : CalibCameraImu {
  enum class Method { POSE_INTERP, PIXEL_VELOCITY, IMU };
  Method method = Method::POSE_INTERP;

  /**
   * With `IMU`: imu measurements [s] kept before and after the window between
   * two views, the largest time delay that can be estimated
   */
  double imu_margin = 0.05;

  /** Window between two views, waiting for the imu measurements after it */
  struct Pending {
    timestamp_t ts_km1;
    timestamp_t ts_k;
    double *pose_km1;
    double *vel_km1;
    double *ba_km1;
    double *bg_km1;
    double *pose_k;
    double *vel_k;
    double *ba_k;
    double *bg_k;
  };
  std::deque<Pending> pending;
  ImuBuffer imu_history; // Measurements the windows are made of

  /** Set the time delay method */
  void set_method(const Method m) {
    method = m;
    estimate_time_delay = (m == Method::POSE_INTERP);
  }

  /** Add imu measurement */
  void add_imu_measurement(const timestamp_t ts,
                           const Vec3 &acc,
                           const Vec3 &gyr) {
    if (method == Method::IMU) {
      imu_history.add(ts, acc, gyr);
    }
    add_measurement(ts, acc, gyr);
    if (method == Method::IMU) {
      add_pending(false);
    }
  }

  /** Make the camera error of a point */
  Factor::Ptr create_camera_error(const timestamp_t ts_km1,
                                  const timestamp_t ts_k,
                                  const CameraGeometry::Ptr &camera,
                                  const ImuGeometry::Ptr &imu,
                                  const CalibTargetGeometry::Ptr &target,
                                  double *pose_km1,
                                  double *pose_k,
                                  double *target_pose,
                                  double *time_delay,
                                  const int point_id,
                                  const Vec2 &z_km1,
                                  const Vec2 &z_k) override {
    if (method != Method::PIXEL_VELOCITY) {
      return CalibCameraImu::create_camera_error(ts_km1,
                                                 ts_k,
                                                 camera,
                                                 imu,
                                                 target,
                                                 pose_km1,
                                                 pose_k,
                                                 target_pose,
                                                 time_delay,
                                                 point_id,
                                                 z_km1,
                                                 z_k);
    }
    return CalibCameraImuFactorPixelVelocity::create(ts_km1,
                                                     ts_k,
                                                     camera,
                                                     imu,
                                                     target,
                                                     pose_k,
                                                     target_pose,
                                                     time_delay,
                                                     point_id,
                                                     z_km1,
                                                     z_k);
  }

  /** Add the imu error between two views */
  void add_imu_error(const timestamp_t ts_km1,
                     const timestamp_t ts_k) override {
    if (method != Method::IMU) {
      CalibCameraImu::add_imu_error(ts_km1, ts_k);
      return;
    }

    // Needs the measurements after ts_k, which are not there yet
    Pending p;
    p.ts_km1 = ts_km1;
    p.ts_k = ts_k;
    p.pose_km1 = get_pose_ptr(ts_km1);
    p.vel_km1 = get_velocity_ptr(ts_km1);
    p.ba_km1 = get_bias_acc_ptr(ts_km1);
    p.bg_km1 = get_bias_gyr_ptr(ts_km1);
    p.pose_k = get_pose_ptr(ts_k);
    p.vel_k = get_velocity_ptr(ts_k);
    p.ba_k = get_bias_acc_ptr(ts_k);
    p.bg_k = get_bias_gyr_ptr(ts_k);
    pending.push_back(p);
  }

  /**
   * Add the imu errors of the windows that have the imu measurements after
   * them, or all of them with `all`, with the measurements there are
   */
  void add_pending(const bool all) {
    const int imu_id = 0;
    const auto &imu_params = get_imu_geometry(imu_id)->imu_params;
    const timestamp_t margin = sec2ts(imu_margin);

    while (pending.empty() == false) {
      const auto p = pending.front();

      // Wait for the imu measurements after the window
      if (all == false && imu_history.timestamps.back() < p.ts_k + margin) {
        break;
      }

      // Measurements around the window, as far as there are
      const auto &hist = imu_history.timestamps;
      const timestamp_t ts_start = std::max(p.ts_km1 - margin, hist.front());
      const timestamp_t ts_end = std::min(p.ts_k + margin, hist.back());

      const auto imu_data = imu_history.extract(ts_start, ts_end);

      auto resblock = ImuFactorTimeDelay::create(imu_params,
                                                 imu_data,
                                                 p.ts_km1,
                                                 p.ts_k,
                                                 p.pose_km1,
                                                 p.vel_km1,
                                                 p.ba_km1,
                                                 p.bg_km1,
                                                 p.pose_k,
                                                 p.vel_k,
                                                 p.ba_k,
                                                 p.bg_k,
                                                 get_time_delay_ptr());
      imu_errors.push_back(resblock);
      add_residual_block(resblock);

      // Keep the measurements the next window needs
      imu_history.trim(p.ts_k - margin);
      pending.pop_front();
    }
  }

  /** Solve */
  void solve() {
    if (method == Method::IMU) {
      add_pending(true);
    }
    CalibCameraImu::solve();
  }

  std::vector<ImuFactorTimeDelay::Ptr> imu_errors;
};

static ExpCalibCameraImu::Method parse_method(const std::string &name) {
  if (name == "pixel_velocity") {
    return ExpCalibCameraImu::Method::PIXEL_VELOCITY;
  } else if (name == "pose_interp") {
    return ExpCalibCameraImu::Method::POSE_INTERP;
  } else if (name == "imu") {
    return ExpCalibCameraImu::Method::IMU;
  }
  FATAL("Unknown td_method [%s]!", name.c_str());
}

/******************************************************************************
 * RUN
 *****************************************************************************/

struct Result {
  std::string method;
  std::string noise;
  double true_delay_ms;
  int seed;
  double delay_ms;    // Estimated time delay
  double ext_pos_mm;  // Error of the camera-IMU extrinsic: position
  double ext_rot_deg; // Error of the camera-IMU extrinsic: rotation
  int iterations;
  double cost;
  double solve_s;
};

/** Simulate and calibrate one dataset */
static Result run(const Settings &s,
                  const std::string &method,
                  const NoiseLevel &noise,
                  const double true_delay_ms,
                  const int seed) {
  // Simulated data. The IMU time stamps are the physical time + time delay.
  SimCalib sim;
  const double td = true_delay_ms * 1e-3;
  sim.sim_camimu_calib(s.camera_rate, s.trajectory, s.radius, s.duration, td);
  const double imu_rate = [&]() {
    const auto first = sim.imu_acc.begin();
    return 1.0 / ts2sec(std::next(first)->first - first->first);
  }();

  // The IMU parameters of the calibration are the noise of the data, or the
  // parameters of the simulation if the data has none
  ImuParams imu_params = sim.imus.at(0).imu_params;
  const double imu_scale = (noise.imu > 0.0) ? noise.imu : 1.0;
  imu_params.acc_noise_density *= imu_scale;
  imu_params.gyr_noise_density *= imu_scale;
  imu_params.bias_walk_acc *= imu_scale;
  imu_params.bias_walk_gyr *= imu_scale;

  ExpCalibCameraImu calib;
  calib.verbose = false;
  calib.max_iters = s.max_iters;
  calib.set_method(parse_method(method));
  calib.add_target(sim.target_configs[0], sim.targets.at(0).extrinsic);
  for (auto &[camera_id, camera] : sim.cameras) {
    const auto &c = camera;
    const auto model = c.camera_model->type();
    const auto &res = c.resolution;
    check(calib.add_camera(c.camera_id, model, res, c.intrinsic, c.extrinsic));
  }
  calib.add_imu(0, imu_params, sim.imus.at(0).extrinsic);

  // Measurements, with noise
  std::mt19937 gen{s.seed + static_cast<unsigned int>(seed)};
  std::normal_distribution<double> normal{0.0, 1.0};
  const auto timeline = sim.get_timeline();
  for (const auto &ts : timeline.timestamps) {
    for (const auto &event : timeline.getEvents(ts)) {
      if (auto target_event = dynamic_cast<CalibTargetEvent *>(event)) {
        auto target = target_event->calib_target;
        if (noise.pixel > 0.0) {
          const auto src = std::dynamic_pointer_cast<AprilGrid>(target);
          std::vector<int> point_ids;
          Vec2s keypoints;
          Vec3s object_points;
          src->get_measurements(point_ids, keypoints, object_points);
          const int cam_id = target_event->camera_id;
          const auto &config = sim.target_configs[0];
          auto noisy = std::make_shared<AprilGrid>(ts, cam_id, config);
          for (size_t i = 0; i < point_ids.size(); ++i) {
            const Vec2 n{normal(gen), normal(gen)};
            const int tag_id = src->get_tag_id(point_ids[i]);
            const int corner = src->get_corner_index(point_ids[i]);
            noisy->add(tag_id, corner, keypoints[i] + noise.pixel * n);
          }
          target = noisy;
        }
        calib.add_measurement(ts, target_event->camera_id, target);
      }

      if (auto imu_event = dynamic_cast<ImuEvent *>(event)) {
        // Noise density to the noise of a sample
        const double sqrt_rate = std::sqrt(imu_rate);
        const double acc_std = imu_params.acc_noise_density * sqrt_rate;
        const double gyr_std = imu_params.gyr_noise_density * sqrt_rate;
        Vec3 acc = imu_event->acc;
        Vec3 gyr = imu_event->gyr;
        if (noise.imu > 0.0) {
          acc += acc_std * Vec3{normal(gen), normal(gen), normal(gen)};
          gyr += gyr_std * Vec3{normal(gen), normal(gen), normal(gen)};
        }
        calib.add_imu_measurement(ts, acc, gyr);
      }
    }
  }

  // Initial IMU extrinsic: the ground truth, moved and rotated
  const Vec7 gt_extrinsic = sim.imus.at(0).extrinsic;
  const Mat4 T_gt = tf(gt_extrinsic);
  const Vec3 rpy = deg2rad(s.init_rotation_deg);
  const Mat3 C_init = tf_rot(T_gt) * euler321(rpy);
  const Mat4 T_init = tf(C_init, tf_trans(T_gt) + s.init_position);
  const Vec7 init = tf_vec(T_init);
  double *extrinsic = calib.imu_geometries.at(0)->extrinsic.data();
  for (int i = 0; i < 7; ++i) {
    extrinsic[i] = init[i];
  }

  // Calibrate
  const auto t0 = std::chrono::steady_clock::now();
  calib.solve();
  const auto t1 = std::chrono::steady_clock::now();
  const double solve_s = std::chrono::duration<double>(t1 - t0).count();

  // Results
  const Mat4 T_est = tf(calib.imu_geometries.at(0)->extrinsic);
  const Mat3 dC = tf_rot(T_gt).transpose() * tf_rot(T_est);
  const double cos_dC = 0.5 * (dC.trace() - 1.0);
  const double cos_angle = std::min(1.0, std::max(-1.0, cos_dC));

  Result r;
  r.method = method;
  r.noise = noise.name;
  r.true_delay_ms = true_delay_ms;
  r.seed = seed;
  r.delay_ms = calib.time_delay * 1e3;
  r.ext_pos_mm = (tf_trans(T_est) - tf_trans(T_gt)).norm() * 1e3;
  r.ext_rot_deg = rad2deg(std::acos(cos_angle));
  r.iterations = calib.num_iters;
  r.cost = calib.final_cost;
  r.solve_s = solve_s;
  return r;
}

static void save_results(const fs::path &path,
                         const std::vector<Result> &results) {
  std::ofstream f{path};
  f << "method,noise,true_delay_ms,seed,delay_ms,error_ms,ext_pos_mm,"
       "ext_rot_deg,iterations,cost,solve_s\n";
  for (const auto &r : results) {
    f << r.method << "," << r.noise << "," << r.true_delay_ms << "," << r.seed;
    f << "," << r.delay_ms << "," << r.delay_ms - r.true_delay_ms;
    f << "," << r.ext_pos_mm << "," << r.ext_rot_deg << "," << r.iterations;
    f << "," << r.cost << "," << r.solve_s << "\n";
  }
}

/******************************************************************************
 * EUROC HELPERS
 *****************************************************************************/

static Timeline form_timeline(const fs::path &euroc_dir,
                              const timestamp_t camera_time_delay = 0) {
  const fs::path imu_path = euroc_dir / "mav0/imu0/data.csv";
  Timeline timeline;

  // -- Load imu data (original timestamps)
  {
    FILE *imu_csv = fopen(imu_path.c_str(), "r");
    if (imu_csv == nullptr) {
      FATAL("IMU data not found [%s]!", imu_path.c_str());
    }
    check(skip_line(imu_csv));

    const char *scan_format = "%ld,%lf,%lf,%lf,%lf,%lf,%lf";
    const int num_rows = file_rows(imu_path) - 1;
    for (int i = 0; i < num_rows; i++) {
      timestamp_t ts;
      Vec3 imu_acc;
      Vec3 imu_gyr;
      double *w = imu_gyr.data();
      double *a = imu_acc.data();
      const char *fmt = scan_format;
      FILE *fp = imu_csv;
      const int n = fscanf(fp, fmt, &ts, w, w + 1, w + 2, a, a + 1, a + 2);
      if (n != 7) {
        FATAL("Failed to parse data line %d in [%s]\n", i, imu_path.c_str());
      }
      timeline.add(ts, imu_acc, imu_gyr);
    }
  }

  // -- Load camera data (timestamps shifted forward by camera_time_delay)
  // Shifting camera timestamps forward simulates the camera capturing
  // camera_time_delay after its reported timestamp, creating a real
  // inconsistency between the visual pose interval and the IMU integration
  // interval that the time delay parameter must resolve.  We also update
  // the target's internal timestamp to match the shifted timeline timestamp
  // so that CalibCameraImu::add_measurement's ts-check assertion passes.
  auto load_targets = [&](const int camera_id, const fs::path data_dir) {
    for (const auto &target_csv : fs::directory_iterator(data_dir)) {
      const std::string ts_str = target_csv.path().stem();
      const timestamp_t ts = std::stoull(ts_str);
      const timestamp_t ts_shifted = ts + camera_time_delay;

      auto calib_target = *AprilGrid::load(target_csv);
      calib_target->ts = ts_shifted;
      timeline.add(ts_shifted, camera_id, calib_target);
    }
  };
  load_targets(0, euroc_dir / "mav0/target0/cam0");
  load_targets(1, euroc_dir / "mav0/target0/cam1");

  return timeline;
}

static AprilGridConfig euroc_target_config() {
  AprilGridConfig target_config;
  target_config.target_id = 0;
  target_config.tag_rows = 6;
  target_config.tag_cols = 6;
  target_config.tag_size = 0.088;
  target_config.tag_spacing = 0.3;
  target_config.tag_id_offset = 0;
  return target_config;
}

static CalibCameraImu euroc_calibrator(const AprilGridConfig &target_config,
                                       const Timeline &timeline) {
  // Calibrate
  CalibCameraImu calib;

  // -- Add target
  calib.add_target(target_config, tf_vec());

  // -- Add cam0
  {
    // Intrinsics
    const int cam0_id = 0;
    const std::string camera_model = "BrownConrady4";
    const Vec2i resolution{752, 480};
    Vec8 cam0_intrinsic;
    cam0_intrinsic[0] = 458.654;        // fx
    cam0_intrinsic[1] = 457.296;        // fy
    cam0_intrinsic[2] = 367.215;        // cx
    cam0_intrinsic[3] = 248.375;        // cy
    cam0_intrinsic[4] = -0.28340811;    // k1
    cam0_intrinsic[5] = 0.07395907;     // k2
    cam0_intrinsic[6] = 0.00019359;     // p1
    cam0_intrinsic[7] = 1.76187114e-05; // p2

    // Extrinsics
    Vec7 cam0_extrinsic;
    cam0_extrinsic[0] = 0.0;
    cam0_extrinsic[1] = 0.0;
    cam0_extrinsic[2] = 0.0;
    cam0_extrinsic[3] = 0.0;
    cam0_extrinsic[4] = 0.0;
    cam0_extrinsic[5] = 0.0;
    cam0_extrinsic[6] = 1.0;

    // Add camera
    const auto &model = camera_model;
    const auto &res = resolution;
    check(
        calib.add_camera(cam0_id, model, res, cam0_intrinsic, cam0_extrinsic));
  }

  // -- Add cam1
  {
    // Intrinsics
    const int cam1_id = 1;
    const std::string camera_model = "BrownConrady4";
    const Vec2i resolution{752, 480};
    Vec8 cam1_intrinsic;
    cam1_intrinsic[0] = 457.587;         // fx
    cam1_intrinsic[1] = 456.134;         // fy
    cam1_intrinsic[2] = 379.999;         // cx
    cam1_intrinsic[3] = 255.238;         // cy
    cam1_intrinsic[4] = -0.28368365;     // k1
    cam1_intrinsic[5] = 0.07451284;      // k2
    cam1_intrinsic[6] = -0.00010473;     // p1
    cam1_intrinsic[7] = -3.55590700e-05; // p2

    // Extrinsics
    Vec7 cam1_extrinsic = zeros(7, 1);
    cam1_extrinsic[0] = 0.109935;
    cam1_extrinsic[1] = -0.000336639;
    cam1_extrinsic[2] = 0.000643293;
    cam1_extrinsic[3] = 0.00728166;
    cam1_extrinsic[4] = -0.00287444;
    cam1_extrinsic[5] = 0.00119855;
    cam1_extrinsic[6] = 0.999969;

    // Add camera
    const auto &model = camera_model;
    const auto &res = resolution;
    check(
        calib.add_camera(cam1_id, model, res, cam1_intrinsic, cam1_extrinsic));
  }

  // -- Add Imu
  {
    ImuParams imu_params;
    imu_params.imu_id = 0;
    imu_params.acc_noise_density = 0.08;
    imu_params.gyr_noise_density = 0.004;
    imu_params.bias_walk_acc = 0.00004;
    imu_params.bias_walk_gyr = 2.0e-6;

    const auto &tl = timeline;
    const auto &geoms = calib.camera_geometries;
    const auto &p = imu_params;
    const Mat4 T_C0S = CalibInit::initialize_camera_imu_extrinsic(tl, geoms, p);

    calib.add_imu(imu_params.imu_id, imu_params, tf_vec(T_C0S));
  }

  // Add to calibration problem
  for (const auto &ts : timeline.timestamps) {
    for (const auto &event : timeline.getEvents(ts)) {
      if (auto target_event = dynamic_cast<CalibTargetEvent *>(event)) {
        const auto &cam_id = target_event->camera_id;
        const auto &calib_target = target_event->calib_target;
        calib.add_measurement(ts, cam_id, calib_target);
      }

      if (auto imu_event = dynamic_cast<ImuEvent *>(event)) {
        calib.add_measurement(ts, imu_event->acc, imu_event->gyr);
      }
    }
  }

  return calib;
}

/******************************************************************************
 * EUROC TIME DELAY SWEEP
 *****************************************************************************/

/** Calibrate the EuRoC data with the camera stamps shifted by -`td_ms` */
static CalibCameraImu solve_euroc(const Settings &s, const double td_ms) {
  const timestamp_t delay_ns = static_cast<timestamp_t>(td_ms * 1e6);
  const auto timeline = form_timeline(s.euroc_dir, -delay_ns);
  CalibCameraImu calib = euroc_calibrator(euroc_target_config(), timeline);
  calib.verbose = false;
  calib.max_iters = s.euroc_max_iters;
  calib.solve();
  return calib;
}

/**
 * Calibrate the unmodified EuRoC data, and check the time delay is ~0 and the
 * camera-imu translation is close to the published one.
 */
static CalibCameraImu run_euroc_baseline(const Settings &s) {
  const CalibCameraImu calib = solve_euroc(s, 0.0);
  const Vec3 r_C0S = calib.imu_geometries.at(0)->extrinsic.head<3>();
  const double td_ms = calib.time_delay * 1000.0;
  const double pos_err = (r_C0S - s.euroc_ref_position).norm();
  const bool td_ok = std::abs(td_ms) < s.euroc_baseline_td_tolerance_ms;
  const bool ok = td_ok && pos_err < s.euroc_position_tolerance_m;

  const int iters = calib.num_iters;
  const double cost = calib.final_cost;
  printf("\nEuRoC baseline (%d iterations, cost %.3e)\n", iters, cost);
  printf("  time delay:      %8.3f ms\n", td_ms);
  const Vec3 &r_ref = s.euroc_ref_position;
  printf("  camera-imu pos:  ");
  printf("[%.3f, %.3f, %.3f] m ", r_C0S.x(), r_C0S.y(), r_C0S.z());
  printf("(published [%.3f, %.3f, %.3f], ", r_ref.x(), r_ref.y(), r_ref.z());
  printf("error %.3f m)\n", pos_err);
  printf("  %s\n", ok ? "OK" : "FAILED");
  return calib;
}

/**
 * Inject a known time delay into real EuRoC data and see how well
 * `CalibCameraImu` recovers it. The EuRoC data has its own camera-imu time
 * offset, so the delay is estimated relative to the estimate on the unmodified
 * data.
 *
 * Time delay convention: shifting the camera stamps by -td introduces a delay
 * of +td.
 */
static void run_euroc_sweep(const Settings &s) {
  const CalibCameraImu baseline = run_euroc_baseline(s);

  const double baseline_ms = baseline.time_delay * 1000.0;
  printf("\nEuRoC time delay sweep (baseline td: %.3f ms)\n", baseline_ms);
  const char *header = "%-8s  %-10s  %-10s  %-10s  %5s\n";
  printf(header, "gt[ms]", "td[ms]", "est[ms]", "err[ms]", "iter");

  std::ofstream f{s.output_dir / "euroc_results.csv"};
  f << "true_delay_ms,delay_ms,estimate_ms,error_ms,iterations,failed\n";
  int failed = 0;
  for (const double td_ms : s.euroc_delays_ms) {
    const auto calib = solve_euroc(s, td_ms);
    const double est_ms = (calib.time_delay - baseline.time_delay) * 1000.0;
    const double err_ms = std::abs(est_ms - td_ms);

    // The delay is not observable to better than a couple of ms on real data,
    // the largest delays are the least accurate
    double tol_ms = s.euroc_tolerance_ms;
    if (std::abs(td_ms) > 15.0) {
      tol_ms = s.euroc_tolerance_large_ms;
    }
    const bool fail = err_ms > tol_ms;
    failed += fail;
    const double delay_ms = calib.time_delay * 1000.0;
    const int iters = calib.num_iters;
    const char *status = fail ? "  FAILED" : "";
    const char *fmt = "%8.2f  %10.3f  %10.3f  %10.3f  %5d%s\n";
    printf(fmt, td_ms, delay_ms, est_ms, err_ms, iters, status);
    f << td_ms << "," << delay_ms << "," << est_ms << ",";
    f << err_ms << "," << iters << "," << fail << "\n";
  }
  printf("failed: %d/%zu\n", failed, s.euroc_delays_ms.size());
}

/******************************************************************************
 * MAIN
 *****************************************************************************/

int main(int argc, char *argv[]) {
  if (argc != 2) {
    printf("Usage: %s <config.yaml>\n", argv[0]);
    return -1;
  }
  Settings s;
  const Status status = s.load(argv[1]);
  if (status.ok() == false) {
    LOG_ERROR("%s", status.error.c_str());
    return -1;
  }
  fs::create_directories(s.output_dir);

  if (!s.euroc_dir.empty()) {
    run_euroc_sweep(s);
  }

  std::vector<Result> results;
  for (const auto &noise : s.noise_levels) {
    // Without noise every seed is the same data
    const int num_seeds = noise.clean() ? 1 : s.num_seeds;
    for (const double true_delay_ms : s.true_delays_ms) {
      for (const auto &method : s.td_methods) {
        for (int seed = 0; seed < num_seeds; ++seed) {
          const auto r = run(s, method, noise, true_delay_ms, seed);
          results.push_back(r);
          const char *noise_name = noise.name.c_str();
          const double err_ms = r.delay_ms - true_delay_ms;
          printf("%-10s %-15s ", noise_name, method.c_str());
          printf("true %+6.1f ms  seed %d  ", true_delay_ms, seed);
          printf("estimate %+7.2f ms  error %+7.2f ms  ", r.delay_ms, err_ms);
          printf("(%d iterations, %.1f s)\n", r.iterations, r.solve_s);
          fflush(stdout);
          save_results(s.output_dir / "results.csv", results);
        }
      }
    }
  }

  // Summary
  printf("\n%-10s %-15s ", "noise", "method");
  printf("%10s %10s %10s %8s\n", "rms [ms]", "mean [ms]", "max [ms]", "failed");
  for (const auto &noise : s.noise_levels) {
    for (const auto &method : s.td_methods) {
      double sum_sq = 0.0;
      double sum = 0.0;
      double max_abs = 0.0;
      int n = 0;
      int failed = 0;
      for (const auto &r : results) {
        if (r.noise != noise.name || r.method != method) {
          continue;
        }
        const double e = r.delay_ms - r.true_delay_ms;
        sum_sq += e * e;
        sum += e;
        max_abs = std::max(max_abs, std::abs(e));
        failed += (std::abs(e) > s.tolerance_ms);
        ++n;
      }
      const char *noise_name = noise.name.c_str();
      const double rms = std::sqrt(sum_sq / n);
      const double mean = sum / n;
      printf("%-10s %-15s ", noise_name, method.c_str());
      printf("%10.2f %+10.2f %10.2f %5d/%d\n", rms, mean, max_abs, failed, n);
    }
  }
  return 0;
}
