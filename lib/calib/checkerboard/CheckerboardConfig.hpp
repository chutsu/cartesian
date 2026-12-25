#pragma once
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "../../core/DataType.hpp"
#include "../../core/YamlConfig.hpp"
#include "../CalibTargetConfig.hpp"

namespace cartesian {

/**
 * Checkerboard config, `rows` x `cols` squares, one odd and one even
 *
 *     CheckerboardConfig config;
 *     config.rows = 8;
 *     config.cols = 9;
 *     config.square_size = 0.05;              // [m]
 *     const int n = config.get_num_corners(); // The 7 x 8 inner corners
 */
struct CheckerboardConfig : CalibTargetConfig {
  int rows = 0;             // Number of squares in the vertical direction
  int cols = 0;             // Number of squares in the horizontal direction
  double square_size = 0.0; // Side length of the squares [m]

  //////////////////////////////////////////////////////////////////////////////
  // BOARD GEOMETRY                                                           //
  //////////////////////////////////////////////////////////////////////////////

  /** Get number of inner corners in the horizontal direction, cols - 1 */
  int get_inner_cols() const;

  /** Get number of inner corners in the vertical direction, rows - 1 */
  int get_inner_rows() const;

  /** Get number of inner corners, (rows - 1) x (cols - 1) */
  int get_num_corners() const;

  /** Get board width [m] */
  double get_width() const;

  /** Get board height [m] */
  double get_height() const;

  /** Get the inner corners (corner id -> p_B) in the board frame, y up */
  std::map<int, Vec3> get_board_points() const;

  //////////////////////////////////////////////////////////////////////////////
  // CALIB TARGET                                                             //
  //////////////////////////////////////////////////////////////////////////////

  /** Get object points (corner id -> p_T), origin at the first corner, z = 0 */
  std::map<int, Vec3> get_object_points() const override;

  /** Type of the target, "checkerboard" */
  std::string type() const override;

  /** Copy of the config */
  CalibTargetConfig::Ptr clone() const override;

  /** Print the config in the format of the config file */
  void print(FILE *fp) const override;

  /** Parse `rows`, `cols` and `square_size` at `prefix` of the config file */
  Status parse(const YamlConfig &config, const std::string &prefix) override;

  /** Load a checkerboard detection saved by `Checkerboard::save` */
  StatusOr<CalibTarget::Ptr> load(const fs::path &csv_path) const override;

  /** Create one `CheckerboardDetector` per board in `configs` */
  std::vector<CalibTargetDetector::Ptr> create_detectors(
      const std::vector<const CalibTargetConfig *> &configs) const override;
};

} // namespace cartesian
