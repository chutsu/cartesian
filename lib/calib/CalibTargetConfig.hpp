#pragma once
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "../core/DataType.hpp"
#include "../core/StatusOr.hpp"
#include "../core/YamlConfig.hpp"

#include "CalibTarget.hpp"
#include "CalibTargetDetector.hpp"

namespace cartesian {

/**
 * Calibration target config
 *
 * The configuration of a calibration target type (AprilGrid, Checkerboard,
 * ChArUco), which knows the target points, how to detect the target, how to
 * load a saved detection and how to print and parse itself. `CalibProblem` only
 * uses this interface, so a new target type is a new subclass.
 *
 *     // The target0 of a calibration config, its type is target0.target_type
 *     ASSIGN_OR_RETURN(const auto config,
 *                      CalibTargetConfig::parse(yaml, "target0", 0));
 *     const std::map<int, Vec3> points = config->get_object_points();
 *     ASSIGN_OR_RETURN(const auto target, config->load(csv_path));
 */
struct CalibTargetConfig {
  using Ptr = std::shared_ptr<CalibTargetConfig>;

  int target_id = 0;

  /**
   * Refine the detected corners to sub-pixel accuracy, set with
   * `refine_corners.<type>` in the config file. It reduces the error of the
   * checkerboard and ChArUco corners, and increases the error of the AprilGrid
   * corners, so that is the only type that does not refine by default.
   */
  bool refine_corners = true;

  virtual ~CalibTargetConfig() = default;

  /** Type of the target, as in the config file: aprilgrid, checkerboard, ... */
  virtual std::string type() const = 0;

  /** Get the target points (point id -> p_T) */
  virtual std::map<int, Vec3> get_object_points() const = 0;

  /** Copy of the config */
  virtual CalibTargetConfig::Ptr clone() const = 0;

  /** Print the config in the format of the config file */
  virtual void print(FILE *fp) const = 0;

  /** Parse the fields of the config at `prefix` of the config file */
  virtual Status parse(const YamlConfig &config, const std::string &prefix) = 0;

  /** Load a detection of the target saved by `CalibTarget::save` */
  virtual StatusOr<CalibTarget::Ptr> load(const fs::path &csv_path) const = 0;

  /**
   * Create the detectors of `configs`, which are all the configs of this type.
   * Most types need one detector per target, the AprilGrid detector handles all
   * the AprilGrids in an image at once.
   */
  virtual std::vector<CalibTargetDetector::Ptr> create_detectors(
      const std::vector<const CalibTargetConfig *> &configs) const = 0;

  /**
   * Parse the target config at `prefix` of the config file, its type is
   * `<prefix>.target_type`. An error if the type is not supported.
   */
  static StatusOr<CalibTargetConfig::Ptr> parse(const YamlConfig &config,
                                                const std::string &prefix,
                                                const int target_id);
};

} // namespace cartesian
