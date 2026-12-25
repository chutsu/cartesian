#pragma once

/**
 * CameraGeometry: a camera, its model, resolution, intrinsics and extrinsic,
 * and the difference of two cameras.
 *
 * Contents:
 *
 * - Camera:
 *   - `CameraGeometry`: Camera model, resolution, intrinsics and extrinsic
 *
 * - Evaluation:
 *   - `model_error`: Projection difference of two cameras [px]
 *
 * Examples:
 *
 *     const VecX intrinsic; // Empty for the default parameters of the model
 *     ASSIGN_OR_RETURN(const auto camera,
 *                      CameraGeometry::create(0, "Mei4", res, intrinsic));
 *
 *     // The projection difference of an estimate and the ground truth
 *     double rmse = 0.0;
 *     double max_err = 0.0;
 *     model_error(gt, *camera, 85.0, rmse, max_err); // Within 85 deg
 */

#include <memory>

#include "../core/DataType.hpp"
#include "../core/StatusOr.hpp"
#include "../core/Transform.hpp"

#include "CameraModel.hpp"

namespace cartesian {

/*******************************************************************************
 * CAMERA
 ******************************************************************************/

/**
 * A camera: its id, its projection model, the image resolution, the parameters
 * of the model and the extrinsic, the pose T_C0Ci of the camera in the frame of
 * camera 0.
 *
 *     const VecX intrinsic; // Empty for the default parameters of the model
 *     ASSIGN_OR_RETURN(const auto camera,
 *                      CameraGeometry::create(0, "Mei4", res, intrinsic));
 *     Vec2 z;
 *     if (camera->project(p_C, z) == 0) {
 *       const Vec3 ray = camera->unit_ray(z);
 *     }
 */
struct CameraGeometry {
  using Ptr = std::shared_ptr<CameraGeometry>;

  int camera_id;                 // Camera id
  CameraModel::Ptr camera_model; // Projection and distortion
  Vec2i resolution;              // Image size [px]
  VecX intrinsic;                // Parameters of the model
  VecX extrinsic;                // Pose T_C0Ci (x y z qx qy qz qw)

  /**
   * Camera `camera_id` of `model`, e.g. "KannalaBrandt4", see
   * `CameraModel::types()`. An empty `intrinsic` takes the default parameters
   * of the model, see `CameraModel::default_params()`. Fatal if there is no
   * such model or `intrinsic` has the wrong size, `create` checks them.
   */
  CameraGeometry(const int camera_id,
                 const std::string &model,
                 const Vec2i &resolution,
                 const VecX &intrinsic,
                 const VecX &extrinsic = tf_vec());

  /**
   * Create camera geometry, an error if there is no such `model` or
   * `intrinsic` has the wrong size
   */
  static StatusOr<CameraGeometry::Ptr> create(const int camera_id,
                                              const std::string &model,
                                              const Vec2i &resolution,
                                              const VecX &intrinsic,
                                              const VecX &extrinsic = tf_vec());

  /** Set Extrinsic */
  void set_extrinsic(const Mat4 &transform);

  /** Project */
  int project(const Vec3 &p_C, Vec2 &z_hat) const;

  /** Project Jacobian */
  MatX project_jacobian(const Vec3 &p_C) const;

  /** Parameters Jacobian */
  MatX params_jacobian(const Vec3 &p_C) const;

  /** Back project pixel `x` to a ray of unit length */
  void back_project(const Vec2 &x, Vec3 &ray) const;

  /** Unit ray through pixel `x`, same as `back_project` */
  Vec3 unit_ray(const Vec2 &x) const;

  /** Undistort */
  Vec2 undistort(const Vec2 &z) const;
};

/*******************************************************************************
 * EVALUATION
 ******************************************************************************/

/**
 * Difference between the estimated and ground truth projections [px], over the
 * image pixels within `max_theta` [deg] of the optical axis
 */
void model_error(const CameraGeometry &gt,
                 const CameraGeometry &est,
                 const double max_theta,
                 double &rmse,
                 double &max_err);

} // namespace cartesian
