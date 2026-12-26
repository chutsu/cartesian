#include "ParamBlock.hpp"

#include "../core/DataType.hpp"
#include "../core/Macros.hpp"
#include "../core/SO3.hpp"
#include "../core/Transform.hpp"

namespace cartesian {

int ParamBlock::get_param_size(const ParamBlock::Type type) {
  switch (type) {
    // Poses
    case POSE: return 7;
    case POSE_TILT: return 7;
    case EXTRINSIC: return 7;
    case FIDUCIAL: return 7;
    // Vectors
    case POINT: return 3;
    case VELOCITY: return 3;
    case BIAS_ACC: return 3;
    case BIAS_GYR: return 3;
    case LEVER_ARM: return 3;
    case BASELINE: return 3;
    // Scalars
    case TIME_DELAY: return 1;
    case SCALE: return 1;
    // Camera intrinsics
    case INTRINSIC4: return 4;
    case INTRINSIC5: return 5;
    case INTRINSIC6: return 6;
    case INTRINSIC8: return 8;
    case INTRINSIC9: return 9;
    case INTRINSIC10: return 10;
    default: FATAL("Invalid Parameter BlockType!");
  }
}

ParamBlock::Type ParamBlock::intrinsic_type(const int size) {
  switch (size) {
    case 4: return INTRINSIC4;
    case 5: return INTRINSIC5;
    case 6: return INTRINSIC6;
    case 8: return INTRINSIC8;
    case 9: return INTRINSIC9;
    case 10: return INTRINSIC10;
    default: FATAL("Unsupported number of camera intrinsics [%d]!", size);
  }
}

int ParamBlock::get_local_size(const ParamBlock::Type type) {
  switch (type) {
    // Poses
    case POSE: return 6;
    case EXTRINSIC: return 6;
    case FIDUCIAL: return 6;
    case POSE_TILT: return 2;
    // Vectors
    case POINT: return 3;
    case VELOCITY: return 3;
    case BIAS_ACC: return 3;
    case BIAS_GYR: return 3;
    case LEVER_ARM: return 3;
    case BASELINE: return 3;
    // Scalars
    case TIME_DELAY: return 1;
    case SCALE: return 1;
    // Camera intrinsics
    case INTRINSIC4: return 4;
    case INTRINSIC5: return 5;
    case INTRINSIC6: return 6;
    case INTRINSIC8: return 8;
    case INTRINSIC9: return 9;
    case INTRINSIC10: return 10;
    default: FATAL("Invalid Parameter BlockType!");
  }
}

static bool is_pose(const ParamBlock::Type type) {
  return type == ParamBlock::POSE || type == ParamBlock::EXTRINSIC ||
         type == ParamBlock::FIDUCIAL;
}

void ParamBlock::plus(const ParamBlock::Type type,
                      const double *x,
                      const double *delta,
                      double *x_plus) {
  if (type == POSE_TILT) {
    // Rotate about the world x and y axes only, the inputs are read first as
    // `x_plus` may be `x`
    Quat q{x[6], x[3], x[4], x[5]};
    q = quat_delta(Vec3{delta[0], delta[1], 0.0}) * q;
    q.normalize();

    x_plus[0] = x[0];
    x_plus[1] = x[1];
    x_plus[2] = x[2];
    x_plus[3] = q.x();
    x_plus[4] = q.y();
    x_plus[5] = q.z();
    x_plus[6] = q.w();
    return;
  }

  if (is_pose(type) == false) {
    const int size = get_param_size(type);
    for (int i = 0; i < size; i++) {
      x_plus[i] = x[i] + delta[i];
    }
    return;
  }

  // Pose [r, q] with the quaternion stored as [x, y, z, w]. The inputs are
  // read first, `x_plus` may be `x`
  const Vec3 r{x[0] + delta[0], x[1] + delta[1], x[2] + delta[2]};
  Quat q{x[6], x[3], x[4], x[5]};
  q = q * quat_delta(Vec3{delta[3], delta[4], delta[5]});
  q.normalize();

  x_plus[0] = r.x();
  x_plus[1] = r.y();
  x_plus[2] = r.z();
  x_plus[3] = q.x();
  x_plus[4] = q.y();
  x_plus[5] = q.z();
  x_plus[6] = q.w();
}

void ParamBlock::minus(const ParamBlock::Type type,
                       const double *y,
                       const double *x,
                       double *y_minus_x) {
  if (type == POSE_TILT) {
    // World frame rotation from x to y, its x and y components are the tilt
    const Quat qx{x[6], x[3], x[4], x[5]};
    const Quat qy{y[6], y[3], y[4], y[5]};
    const Vec3 dalpha = SO3::log(qy * qx.conjugate());
    y_minus_x[0] = dalpha.x();
    y_minus_x[1] = dalpha.y();
    return;
  }

  if (is_pose(type) == false) {
    const int size = get_param_size(type);
    for (int i = 0; i < size; i++) {
      y_minus_x[i] = y[i] - x[i];
    }
    return;
  }

  // Translation
  const Vec3 dr{y[0] - x[0], y[1] - x[1], y[2] - x[2]};

  // Rotation, dalpha = Log(q_x^-1 * q_y), the shortest one (w >= 0)
  const Quat qx{x[6], x[3], x[4], x[5]};
  const Quat qy{y[6], y[3], y[4], y[5]};
  const Vec3 dalpha = SO3::log(qx.conjugate() * qy);

  y_minus_x[0] = dr.x();
  y_minus_x[1] = dr.y();
  y_minus_x[2] = dr.z();
  y_minus_x[3] = dalpha.x();
  y_minus_x[4] = dalpha.y();
  y_minus_x[5] = dalpha.z();
}

void ParamBlock::perturb(const ParamBlock::Type type,
                         const int i,
                         const double step,
                         double *ptr) {
  VecX delta = VecX::Zero(get_local_size(type));
  delta(i) = step;
  plus(type, ptr, delta.data(), ptr);
}

} // namespace cartesian
