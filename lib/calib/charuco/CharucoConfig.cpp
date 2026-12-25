#include "CharucoConfig.hpp"

#include <opencv2/objdetect.hpp>
#include <opencv2/objdetect/aruco_dictionary.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>

#include "../../core/Macros.hpp"

#include "Charuco.hpp"
#include "CharucoDetector.hpp"

namespace cartesian {

using DictType = cv::aruco::PredefinedDictionaryType;

/** OpenCV ArUco dictionaries by name */
static const std::map<std::string, DictType> dictionaries{
    {"DICT_4X4_50", cv::aruco::DICT_4X4_50},
    {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
    {"DICT_4X4_250", cv::aruco::DICT_4X4_250},
    {"DICT_4X4_1000", cv::aruco::DICT_4X4_1000},
    {"DICT_5X5_50", cv::aruco::DICT_5X5_50},
    {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
    {"DICT_5X5_250", cv::aruco::DICT_5X5_250},
    {"DICT_5X5_1000", cv::aruco::DICT_5X5_1000},
    {"DICT_6X6_50", cv::aruco::DICT_6X6_50},
    {"DICT_6X6_100", cv::aruco::DICT_6X6_100},
    {"DICT_6X6_250", cv::aruco::DICT_6X6_250},
    {"DICT_6X6_1000", cv::aruco::DICT_6X6_1000},
    {"DICT_7X7_50", cv::aruco::DICT_7X7_50},
    {"DICT_7X7_100", cv::aruco::DICT_7X7_100},
    {"DICT_7X7_250", cv::aruco::DICT_7X7_250},
    {"DICT_7X7_1000", cv::aruco::DICT_7X7_1000},
    {"DICT_ARUCO_ORIGINAL", cv::aruco::DICT_ARUCO_ORIGINAL},
    {"DICT_APRILTAG_16h5", cv::aruco::DICT_APRILTAG_16h5},
    {"DICT_APRILTAG_25h9", cv::aruco::DICT_APRILTAG_25h9},
    {"DICT_APRILTAG_36h10", cv::aruco::DICT_APRILTAG_36h10},
    {"DICT_APRILTAG_36h11", cv::aruco::DICT_APRILTAG_36h11},
};

/*******************************************************************************
 * CONFIG
 ******************************************************************************/

////////////////////////////////////////////////////////////////////////////////
// BOARD GEOMETRY                                                             //
////////////////////////////////////////////////////////////////////////////////

int CharucoConfig::get_num_corners() const { return (rows - 1) * (cols - 1); }

double CharucoConfig::get_width() const { return cols * square_size; }

double CharucoConfig::get_height() const { return rows * square_size; }

Status CharucoConfig::check_dictionary() const {
  if (dictionaries.count(dictionary) == 0) {
    const char *d = dictionary.c_str();
    return STATUS_ERROR(INVALID_ARGUMENT, "Unknown dictionary [%s]!", d);
  }
  return {};
}

std::map<int, Vec3> CharucoConfig::get_board_points() const {
  std::map<int, Vec3> points;
  for (int r = 0; r < rows - 1; ++r) {
    for (int c = 0; c < cols - 1; ++c) {
      const double x = (c + 1) * square_size;
      const double y = get_height() - (r + 1) * square_size;
      points[r * (cols - 1) + c] = Vec3{x, y, 0.0};
    }
  }
  return points;
}

////////////////////////////////////////////////////////////////////////////////
// CALIB TARGET                                                               //
////////////////////////////////////////////////////////////////////////////////

std::map<int, Vec3> CharucoConfig::get_object_points() const {
  const auto board = charuco_board(*this);
  const auto corners = board.getChessboardCorners();

  std::map<int, Vec3> points;
  for (size_t id = 0; id < corners.size(); ++id) {
    points[id] = Vec3{corners[id].x, corners[id].y, corners[id].z};
  }
  return points;
}

std::string CharucoConfig::type() const { return "charuco"; }

CalibTargetConfig::Ptr CharucoConfig::clone() const {
  return std::make_shared<CharucoConfig>(*this);
}

void CharucoConfig::print(FILE *fp) const {
  fprintf(fp, "target%d:\n", target_id);
  fprintf(fp, "  target_type:  \"%s\"\n", type().c_str());
  fprintf(fp, "  rows:         %d\n", rows);
  fprintf(fp, "  cols:         %d\n", cols);
  fprintf(fp, "  square_size:  %f\n", square_size);
  fprintf(fp, "  marker_size:  %f\n", marker_size);
  fprintf(fp, "  dictionary:   \"%s\"\n", dictionary.c_str());
  fprintf(fp, "\n");
}

Status CharucoConfig::parse(const YamlConfig &config,
                            const std::string &prefix) {
  auto get = [&](const char *name, auto &value, const bool optional = false) {
    return ::cartesian::parse(config, prefix + "." + name, value, optional);
  };
  RETURN_IF_ERROR(get("rows", rows));
  RETURN_IF_ERROR(get("cols", cols));
  RETURN_IF_ERROR(get("square_size", square_size));
  RETURN_IF_ERROR(get("marker_size", marker_size));
  RETURN_IF_ERROR(get("dictionary", dictionary, true));
  return check_dictionary();
}

StatusOr<CalibTarget::Ptr> CharucoConfig::load(const fs::path &csv_path) const {
  ASSIGN_OR_RETURN(const auto target, Charuco::load(csv_path));
  return target;
}

std::vector<CalibTargetDetector::Ptr> CharucoConfig::create_detectors(
    const std::vector<const CalibTargetConfig *> &configs) const {
  // One detector per ChArUco board
  std::vector<CalibTargetDetector::Ptr> detectors;
  for (const auto config : configs) {
    const auto &cfg = static_cast<const CharucoConfig &>(*config);
    detectors.push_back(std::make_shared<CharucoDetector>(cfg));
  }
  return detectors;
}

/*******************************************************************************
 * BOARD
 ******************************************************************************/

cv::aruco::CharucoBoard charuco_board(const CharucoConfig &config) {
  const Status status = config.check_dictionary();
  if (status.ok() == false) {
    FATAL("%s", status.error.c_str());
  }

  const DictType dict_type = dictionaries.at(config.dictionary);
  const auto dict = cv::aruco::getPredefinedDictionary(dict_type);
  const cv::Size size{config.cols, config.rows};
  const auto square_size = static_cast<float>(config.square_size);
  const auto marker_size = static_cast<float>(config.marker_size);
  return cv::aruco::CharucoBoard{size, square_size, marker_size, dict};
}

} // namespace cartesian
