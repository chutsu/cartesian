#pragma once

/**
 * SimCamera: ground truth cameras of any model that see a given field of view,
 * for the simulations.
 *
 * Contents:
 *
 * - Edge radius:
 *   - `pinhole_edge_radius`: Image plane radius of a pinhole field of view
 *   - `mei_edge_radius`: Image plane radius of a Mei4 field of view
 *
 * - Checks:
 *   - `camera_is_monotonic`: Check a projection does not fold over
 *
 * - Camera:
 *   - `SimCamera`: Image size, field of view and principal point
 *
 * Examples:
 *
 *     SimCamera sim_camera;
 *     sim_camera.fov = 120.0; // Horizontal field of view [deg]
 *
 *     // The parameters after fx, fy, cx and cy: k1, k2, p1, p2
 *     VecX dist(4);
 *     dist << -0.2, 0.05, 0.0, 0.0;
 *     ASSIGN_OR_RETURN(const CameraGeometry camera,
 *                      sim_camera.make_camera("BrownConrady4", dist));
 *     if (camera_is_monotonic(camera) == false) {
 *       // The distortion folds the image over
 *     }
 */

#include "../camera/CameraGeometry.hpp"
#include "../core/DataType.hpp"
#include "../core/StatusOr.hpp"

namespace cartesian {

/*******************************************************************************
 * EDGE RADIUS
 ******************************************************************************/

/** Radius of the undistorted pinhole image plane at the horizontal edge */
double pinhole_edge_radius(const double fov);

/**
 * Radius of the undistorted Mei4 normalized image plane at the horizontal edge
 */
double mei_edge_radius(const double fov, const double xi);

/*******************************************************************************
 * CHECKS
 ******************************************************************************/

/** Check the projection is monotonic out to the image corners (no fold over) */
bool camera_is_monotonic(const CameraGeometry &camera);

/*******************************************************************************
 * CAMERA
 ******************************************************************************/

/**
 * Simulated camera: image size, field of view and principal point, from which
 * a ground truth CameraGeometry can be made.
 *
 * The cameras are made such that the horizontal image edge, through the
 * principal point, sees exactly `fov` degrees (distortion included).
 *
 *     SimCamera sim_camera;
 *     sim_camera.fov = 120.0; // [deg]
 *     const CameraGeometry camera = sim_camera.make_kannala_brandt4();
 */
struct SimCamera {
  Vec2i resolution{752, 480}; // Image size [px]
  double fov = 90.0;          // Horizontal field of view [deg]
  double cx_offset = 0.0;     // Principal point offset from image center [px]
  double cy_offset = 0.0;     // Principal point offset from image center [px]
  double fy_ratio = 1.0;      // fy / fx

  /** Make a BrownConrady4 camera, `dist` is k1, k2, p1, p2 */
  CameraGeometry make_brown_conrady4(const Vec4 &dist = Vec4::Zero()) const;

  /** Make a KannalaBrandt4 camera, `dist` is k1..k4 */
  CameraGeometry make_kannala_brandt4(const Vec4 &dist = Vec4::Zero()) const;

  /**
   * Make a camera of `model`, see `CameraModel::types()`. `tail` are the
   * parameters after fx, fy, cx and cy, e.g. xi and alpha of a DoubleSphere
   * camera. All the distortion is included at the edge. An error if there is
   * no such model or the camera cannot see half the field of view.
   */
  StatusOr<CameraGeometry> make_camera(const std::string &model,
                                       const VecX &tail) const;

  /** Make a Mei4 camera, `dist` is k1, k2, p1, p2 */
  CameraGeometry make_mei4(const double xi,
                           const Vec4 &dist = Vec4::Zero()) const;
};

} // namespace cartesian
