#include "SimPoseSampling.hpp"

#include <random>

#include "../camera/CameraGeometry.hpp"
#include "../core/Geometry.hpp"
#include "../core/Transform.hpp"

#include "SimTarget.hpp"

namespace cartesian {

static Mat3 look_at(const Vec3 &z) {
  const Vec3 x = Vec3{0.0, -1.0, 0.0}.cross(z).normalized();
  const Vec3 y = z.cross(x);
  Mat3 C;
  C << x, y, z;
  return C;
}

std::vector<SimPoseSampling::CameraPose>
SimPoseSampling::sample_poses(const double width, const double height) const {
  std::mt19937 gen{seed};
  std::uniform_real_distribution<double> uni{0.0, 1.0};
  auto uniform = [&](const double a, const double b) {
    return a + (b - a) * uni(gen);
  };

  const Vec3 center{width / 2.0, height / 2.0, 0.0};
  std::vector<CameraPose> poses;
  for (int i = 0; i < num_poses; ++i) {
    // Position on a sphere around the board center
    const double dist = uniform(min_dist, max_dist);
    const double tilt = deg2rad(uniform(0.0, max_tilt));
    const double azimuth = uniform(0.0, 2.0 * M_PI);
    const double s = sin(tilt);
    const Vec3 dir{s * cos(azimuth), s * sin(azimuth), cos(tilt)};
    const Vec3 r_TC = center + dist * dir;

    // Look at a point near the board center
    // Random offset from the center, x is drawn before y
    const double dx = uniform(-0.1, 0.1) * width;
    const double dy = uniform(-0.1, 0.1) * height;
    const Vec3 aim = center + Vec3{dx, dy, 0.0};
    Mat3 C_TC = look_at((aim - r_TC).normalized());

    // Roll about the optical axis
    const double roll = deg2rad(uniform(-180.0, 180.0));
    C_TC = C_TC * rotz(roll);

    poses.push_back({tf(C_TC, r_TC), dist, rad2deg(tilt), rad2deg(roll)});
  }

  return poses;
}

std::vector<SimPoseSampling::CameraPose>
SimPoseSampling::sample_poses_spread(const double width,
                                     const double height,
                                     const CameraGeometry &camera,
                                     const double max_theta) const {
  std::mt19937 gen{seed};
  std::uniform_real_distribution<double> uni{0.0, 1.0};
  auto uniform = [&](const double a, const double b) {
    return a + (b - a) * uni(gen);
  };

  const Vec3 center{width / 2.0, height / 2.0, 0.0};
  const Vec3 e_z{0.0, 0.0, 1.0};
  std::vector<CameraPose> poses;
  for (int i = 0; i < num_poses; ++i) {
    // Position on a sphere around the board center
    const double dist = uniform(min_dist, max_dist);
    const double tilt = deg2rad(uniform(0.0, max_tilt));
    const double azimuth = uniform(0.0, 2.0 * M_PI);
    const double s = sin(tilt);
    const Vec3 dir{s * cos(azimuth), s * sin(azimuth), cos(tilt)};
    const Vec3 r_TC = center + dist * dir;

    // Pick the image location of the board center
    Vec3 ray;
    do {
      const double u = uniform(0.0, camera.resolution.x() - 1.0);
      const double v = uniform(0.0, camera.resolution.y() - 1.0);
      const Vec2 z{u, v};
      ray = camera.unit_ray(z);
    } while (rad2deg(acos(ray.z())) > max_theta);

    // Orient the camera such that the board center lies along `ray`:
    // C_TC * ray = direction to the board center (in the target frame)
    const Mat3 C_look = look_at((center - r_TC).normalized());
    const auto q = Eigen::Quaterniond::FromTwoVectors(ray, e_z);
    const Mat3 Q = q.toRotationMatrix();
    const double roll = deg2rad(uniform(-180.0, 180.0));
    const Mat3 C_TC = C_look * rotz(roll) * Q;

    poses.push_back({tf(C_TC, r_TC), dist, rad2deg(tilt), rad2deg(roll)});
  }

  return poses;
}

bool SimPoseSampling::board_is_visible(const std::map<int, Vec3> &points,
                                       const CameraPose &pose,
                                       const CameraGeometry &camera,
                                       const double max_theta) {
  const Mat4 T_CT = pose.T_TC.inverse();
  const double border = 5.0;
  for (const auto &[id, p_T] : points) {
    const Vec3 p_C = tf_point(T_CT, p_T);
    if (p_C.z() <= 0.0 || rad2deg(acos(p_C.z() / p_C.norm())) > max_theta) {
      return false;
    }
    Vec2 z;
    camera.project(p_C, z);
    const double x_max = camera.resolution.x() - border;
    const double y_max = camera.resolution.y() - border;
    const bool x_out = z.x() < border || z.x() > x_max;
    const bool y_out = z.y() < border || z.y() > y_max;
    if (x_out || y_out) {
      return false;
    }
  }
  return true;
}

std::vector<SimPoseSampling::CameraPose>
SimPoseSampling::sample_poses_full_board(const double width,
                                         const double height,
                                         const std::map<int, Vec3> &points,
                                         const CameraGeometry &camera,
                                         const double max_theta) const {
  SimPoseSampling pool_sampling = *this;
  pool_sampling.num_poses = 100 * num_poses;
  const double w = width;
  const double h = height;
  const auto pool = pool_sampling.sample_poses_spread(w, h, camera, max_theta);

  std::vector<CameraPose> poses;
  for (const auto &pose : pool) {
    if (board_is_visible(points, pose, camera, max_theta)) {
      poses.push_back(pose);
    }
    if (static_cast<int>(poses.size()) == num_poses) {
      break;
    }
  }
  return poses;
}

std::vector<SimPoseSampling::CameraPose>
SimPoseSampling::sample_poses_full_board(const SimTarget &target,
                                         const CameraGeometry &camera,
                                         const double max_theta) const {
  return sample_poses_full_board(target.width,
                                 target.height,
                                 target.corners,
                                 camera,
                                 max_theta);
}

} // namespace cartesian
