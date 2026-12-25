#pragma once

/**
 * CalibTarget: the base of the calibration targets detected in an image,
 * AprilGrids, checkerboards and ChArUco boards, and the maps of the detections.
 *
 * Contents:
 *
 * - Calibration target:
 *   - `CalibTarget`: Points of a target detected in an image
 *
 * - Detections:
 *   - `CalibTargetMap`: Detections by target id
 *   - `CalibTargetData`: Detections by timestamp and target id
 *
 * Examples:
 *
 *     // The detections of a camera, by timestamp and target id
 *     CalibTargetData camera_data;
 *     for (const auto &target : detector.detect(ts, camera_id, image)) {
 *       camera_data[ts][target->target_id] = target;
 *     }
 */

#include <map>
#include <memory>
#include <string>

#include "../core/DataType.hpp"
#include "../core/Status.hpp"

namespace cartesian {

/*******************************************************************************
 * CALIBRATION TARGET
 ******************************************************************************/

/**
 * Calibration Target
 *
 * A set of points, e.g. the corners of a checkerboard, a ChArUco board or the
 * tags of an AprilGrid. Every point has an id and a known position in the
 * target frame. The measurements are the points that were detected in an
 * image.
 *
 *     for (const CalibTarget::Ptr &target : detector.detect(ts, 0, image)) {
 *       if (target->detected()) {
 *         std::vector<int> point_ids;
 *         Vec2s keypoints;
 *         Vec3s object_points;
 *         target->get_measurements(point_ids, keypoints, object_points);
 *       }
 *     }
 */
struct CalibTarget {
  using Ptr = std::shared_ptr<CalibTarget>;

  std::string target_type;
  timestamp_t ts = 0;
  int camera_id = 0;
  int target_id = 0;
  std::map<int, Vec3> points;    // All target points (id -> p_T)
  std::map<int, Vec2> keypoints; // Detected points (id -> pixel)

  CalibTarget(const std::string &target_type,
              const timestamp_t &timestamp,
              const int camera_id,
              const int target_id,
              const std::map<int, Vec3> &points);
  virtual ~CalibTarget() = default;

  /** Check if detected */
  bool detected() const;

  /** Get number detected */
  int get_num_detected() const;

  /** Get measurements: ids, pixels and target frame positions of the points */
  void get_measurements(std::vector<int> &point_ids,
                        Vec2s &keypoints,
                        Vec3s &object_points) const;

  /** Check if point `id` was detected */
  bool has(const int id) const;

  /** Add measurement of point `id` */
  void add(const int id, const Vec2 &kp);

  /** Remove measurement of point `id` */
  void remove(const int id);

  /** Save target */
  virtual int save(const fs::path &save_path) const = 0;

  /**
   * Save target to file, `config` are the lines (without the trailing newline)
   * describing the target configuration, e.g. "rows 8"
   */
  int save_corners(const fs::path &save_path,
                   const std::vector<std::string> &config) const;

  /**
   * Load target file. The target configuration lines are returned as
   * key -> value strings in `config`, and the detected corners in `corners`.
   */
  static Status load(const fs::path &data_path,
                     timestamp_t &ts,
                     int &camera_id,
                     std::string &target_type,
                     int &target_id,
                     std::map<std::string, std::string> &config,
                     std::map<int, Vec2> &corners);

  /** Value of `key` of the target configuration `config` of `load` */
  static Status get_field(const std::map<std::string, std::string> &config,
                          const std::string &key,
                          std::string &value);

  /** Integer of `key` of the target configuration `config` of `load` */
  static Status get_field(const std::map<std::string, std::string> &config,
                          const std::string &key,
                          int &value);

  /** Number of `key` of the target configuration `config` of `load` */
  static Status get_field(const std::map<std::string, std::string> &config,
                          const std::string &key,
                          double &value);
};

/*******************************************************************************
 * DETECTIONS
 ******************************************************************************/

using CalibTargetMap = std::map<int, CalibTarget::Ptr>;
using CalibTargetData = std::map<timestamp_t, CalibTargetMap>;

} // namespace cartesian
