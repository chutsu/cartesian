#pragma once

/**
 * CharucoConfig: the config of a ChArUco board, and its OpenCV board.
 *
 * Contents:
 *
 * - Config:
 *   - `CharucoConfig`: Squares, markers and dictionary of a board
 *
 * - Board:
 *   - `charuco_board`: OpenCV CharucoBoard of a config
 *
 * Examples:
 *
 *     CharucoConfig config;
 *     config.rows = 8;
 *     config.cols = 9;
 *     config.square_size = 0.07;  // [m]
 *     config.marker_size = 0.056; // [m]
 *     const cv::aruco::CharucoBoard board = charuco_board(config);
 */

#include <map>
#include <string>

#include <opencv2/objdetect.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>

#include "../../core/DataType.hpp"
#include "../../core/YamlConfig.hpp"
#include "../CalibTargetConfig.hpp"

namespace cartesian {

/*******************************************************************************
 * CONFIG
 ******************************************************************************/

/**
 * ChArUco board config, `rows` x `cols` squares with ArUco markers
 *
 *     CharucoConfig config;
 *     config.rows = 8;
 *     config.cols = 9;
 *     config.square_size = 0.07;  // [m]
 *     config.marker_size = 0.056; // [m]
 *     RETURN_IF_ERROR(config.check_dictionary());
 */
struct CharucoConfig : CalibTargetConfig {
  int rows = 0;             // Number of squares in the vertical direction
  int cols = 0;             // Number of squares in the horizontal direction
  double square_size = 0.0; // Side length of the squares [m]
  double marker_size = 0.0; // Side length of the ArUco markers [m]
  std::string dictionary = "DICT_5X5_250"; // OpenCV ArUco dictionary name

  //////////////////////////////////////////////////////////////////////////////
  // BOARD GEOMETRY                                                           //
  //////////////////////////////////////////////////////////////////////////////

  /** Get number of inner corners, (rows - 1) x (cols - 1) */
  int get_num_corners() const;

  /** Get board width [m] */
  double get_width() const;

  /** Get board height [m] */
  double get_height() const;

  /** Get the inner corners (corner id -> p_B) in the board frame, y up */
  std::map<int, Vec3> get_board_points() const;

  /** Check that `dictionary` is an OpenCV ArUco dictionary */
  Status check_dictionary() const;

  //////////////////////////////////////////////////////////////////////////////
  // CALIB TARGET                                                             //
  //////////////////////////////////////////////////////////////////////////////

  /** Get object points (corner id -> p_T), as OpenCV's CharucoBoard */
  std::map<int, Vec3> get_object_points() const override;

  /** Type of the target, "charuco" */
  std::string type() const override;

  /** Copy of the config */
  CalibTargetConfig::Ptr clone() const override;

  /** Print the config in the format of the config file */
  void print(FILE *fp) const override;

  /** Parse the fields at `prefix`, the dictionary is optional */
  Status parse(const YamlConfig &config, const std::string &prefix) override;

  /** Load a ChArUco detection saved by `Charuco::save` */
  StatusOr<CalibTarget::Ptr> load(const fs::path &csv_path) const override;

  /** Create one `CharucoDetector` per board in `configs` */
  std::vector<CalibTargetDetector::Ptr> create_detectors(
      const std::vector<const CalibTargetConfig *> &configs) const override;
};

/*******************************************************************************
 * BOARD
 ******************************************************************************/

/** Get the OpenCV ChArUco board of a config, fatal if dictionary is unknown */
cv::aruco::CharucoBoard charuco_board(const CharucoConfig &config);

} // namespace cartesian
