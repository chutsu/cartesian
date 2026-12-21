#include "CheckerboardConfig.hpp"

#include "Checkerboard.hpp"
#include "CheckerboardDetector.hpp"

namespace cartesian {

// BOARD GEOMETRY //////////////////////////////////////////////////////////////

int CheckerboardConfig::get_inner_cols() const { return cols - 1; }

int CheckerboardConfig::get_inner_rows() const { return rows - 1; }

int CheckerboardConfig::get_num_corners() const {
  return get_inner_cols() * get_inner_rows();
}

double CheckerboardConfig::get_width() const { return cols * square_size; }

double CheckerboardConfig::get_height() const { return rows * square_size; }

std::map<int, Vec3> CheckerboardConfig::get_board_points() const {
  std::map<int, Vec3> points;
  for (int r = 0; r < get_inner_rows(); ++r) {
    for (int c = 0; c < get_inner_cols(); ++c) {
      const double x = get_width() - (c + 1) * square_size;
      const double y = (r + 1) * square_size;
      points[r * get_inner_cols() + c] = Vec3{x, y, 0.0};
    }
  }
  return points;
}

// CALIB TARGET ////////////////////////////////////////////////////////////////

std::map<int, Vec3> CheckerboardConfig::get_object_points() const {
  std::map<int, Vec3> points;
  for (int r = 0; r < get_inner_rows(); ++r) {
    for (int c = 0; c < get_inner_cols(); ++c) {
      const int id = r * get_inner_cols() + c;
      points[id] = Vec3{c * square_size, r * square_size, 0.0};
    }
  }
  return points;
}

std::string CheckerboardConfig::type() const { return "checkerboard"; }

CalibTargetConfig::Ptr CheckerboardConfig::clone() const {
  return std::make_shared<CheckerboardConfig>(*this);
}

void CheckerboardConfig::print(FILE *fp) const {
  fprintf(fp, "target%d:\n", target_id);
  fprintf(fp, "  target_type:  \"%s\"\n", type().c_str());
  fprintf(fp, "  rows:         %d\n", rows);
  fprintf(fp, "  cols:         %d\n", cols);
  fprintf(fp, "  square_size:  %f\n", square_size);
  fprintf(fp, "\n");
}

void CheckerboardConfig::parse(const config_t &config,
                               const std::string &prefix) {
  ::cartesian::parse(config, prefix + ".rows", rows);
  ::cartesian::parse(config, prefix + ".cols", cols);
  ::cartesian::parse(config, prefix + ".square_size", square_size);
}

CalibTarget::Ptr CheckerboardConfig::load(const fs::path &csv_path) const {
  return Checkerboard::load(csv_path);
}

std::vector<CalibTargetDetector::Ptr> CheckerboardConfig::create_detectors(
    const std::vector<const CalibTargetConfig *> &configs) const {
  // One detector per checkerboard
  std::vector<CalibTargetDetector::Ptr> detectors;
  for (const auto config : configs) {
    const auto &cfg = static_cast<const CheckerboardConfig &>(*config);
    const bool refine = config->refine_corners;
    detectors.push_back(std::make_shared<CheckerboardDetector>(cfg, refine));
  }
  return detectors;
}

} // namespace cartesian
