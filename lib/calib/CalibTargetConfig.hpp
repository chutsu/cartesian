#pragma once
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "../core/Core.hpp"
#include "CalibTarget.hpp"
#include "CalibTargetDetector.hpp"

namespace cartesian {

// Forward declaration
struct CalibTargetConfig;
using CalibTargetConfigPtr = std::shared_ptr<CalibTargetConfig>;

/**
 * Calibration target config
 *
 * The configuration of a calibration target type (AprilGrid, Checkerboard,
 * ChArUco), which knows the target points, how to detect the target, how to
 * load a saved detection and how to print and parse itself. `CalibProblem`
 * only uses this interface, so a new target type is a new subclass.
 */
struct CalibTargetConfig {
  int target_id = 0;

  /**
   * Refine the detected corners to sub-pixel accuracy, set with
   * `refine_corners.<type>` in the config file. It reduces the error of the
   * checkerboard and ChArUco corners, and increases the error of the AprilGrid
   * corners, so that is the only type that does not refine by default.
   */
  bool refine_corners = true;

  CalibTargetConfig() = default;
  virtual ~CalibTargetConfig() = default;

  /** Type of the target, as in the config file: aprilgrid, checkerboard, ... */
  virtual std::string type() const = 0;

  /** Get the target points (point id -> p_T) */
  virtual std::map<int, Vec3> get_object_points() const = 0;

  /** Copy of the config */
  virtual CalibTargetConfigPtr clone() const = 0;

  /** Print the config in the format of the config file */
  virtual void print(FILE *fp) const = 0;

  /** Parse the fields of the config at `prefix` of the config file */
  virtual void parse(const config_t &config, const std::string &prefix) = 0;

  /** Load a detection of the target saved by `CalibTarget::save` */
  virtual CalibTargetPtr load(const fs::path &csv_path) const = 0;

  /**
   * Create the detectors of `configs`, which are all the configs of this type.
   * Most types need one detector per target, the AprilGrid detector handles
   * all the AprilGrids in an image at once.
   */
  virtual std::vector<std::unique_ptr<CalibTargetDetector>> create_detectors(
      const std::vector<const CalibTargetConfig *> &configs) const = 0;

  /**
   * Parse the target config at `prefix` of the config file, its type is
   * `<prefix>.target_type`. Fatal if the type is not supported.
   */
  static CalibTargetConfigPtr parse(const config_t &config,
                                    const std::string &prefix,
                                    const int target_id);
};

} // namespace cartesian
