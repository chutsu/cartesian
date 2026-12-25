#include "AprilGridConfig.hpp"

#include <utility>

#include "../../core/LinearAlgebra.hpp"
#include "../../core/Macros.hpp"
#include "../../core/Transform.hpp"

#include "AprilGrid.hpp"
#include "AprilGridDetector.hpp"

namespace cartesian {

////////////////////////////////////////////////////////////////////////////////
// CONSTRUCTORS                                                               //
////////////////////////////////////////////////////////////////////////////////

AprilGridConfig::AprilGridConfig() {
  // Refining the corners increases the error of the AprilGrid corners
  refine_corners = false;
}

AprilGridConfig::AprilGridConfig(const int target_id_,
                                 const int tag_rows_,
                                 const int tag_cols_,
                                 const double tag_size_,
                                 const double tag_spacing_,
                                 const int tag_id_offset_)
    : tag_rows{tag_rows_}, tag_cols{tag_cols_}, tag_size{tag_size_},
      tag_spacing{tag_spacing_}, tag_id_offset{tag_id_offset_} {
  target_id = target_id_;
  refine_corners = false;
}

std::string AprilGridConfig::type() const { return "aprilgrid"; }

CalibTargetConfig::Ptr AprilGridConfig::clone() const {
  return std::make_shared<AprilGridConfig>(*this);
}

void AprilGridConfig::print(FILE *fp) const {
  fprintf(fp, "target%d:\n", target_id);
  fprintf(fp, "  target_type:  \"%s\"\n", type().c_str());
  fprintf(fp, "  tag_rows:       %d\n", tag_rows);
  fprintf(fp, "  tag_cols:       %d\n", tag_cols);
  fprintf(fp, "  tag_size:       %f\n", tag_size);
  fprintf(fp, "  tag_spacing:    %f\n", tag_spacing);
  fprintf(fp, "  tag_id_offset:  %d\n", tag_id_offset);
  fprintf(fp, "\n");
}

Status AprilGridConfig::parse(const YamlConfig &config,
                              const std::string &prefix) {
  auto get = [&](const char *name, auto &value, const bool optional = false) {
    return ::cartesian::parse(config, prefix + "." + name, value, optional);
  };
  RETURN_IF_ERROR(get("tag_rows", tag_rows));
  RETURN_IF_ERROR(get("tag_cols", tag_cols));
  RETURN_IF_ERROR(get("tag_size", tag_size));
  RETURN_IF_ERROR(get("tag_spacing", tag_spacing));
  RETURN_IF_ERROR(get("tag_id_offset", tag_id_offset, true));
  return {};
}

StatusOr<CalibTarget::Ptr>
AprilGridConfig::load(const fs::path &csv_path) const {
  ASSIGN_OR_RETURN(const auto target, AprilGrid::load(csv_path));
  return target;
}

std::vector<CalibTargetDetector::Ptr> AprilGridConfig::create_detectors(
    const std::vector<const CalibTargetConfig *> &configs) const {
  // One detector for all the AprilGrids, the tags are found once per image
  std::map<int, AprilGridConfig> aprilgrids;
  for (const auto config : configs) {
    const auto &aprilgrid = static_cast<const AprilGridConfig &>(*config);
    aprilgrids[aprilgrid.target_id] = aprilgrid;
  }
  auto detector = std::make_shared<AprilGridDetector>(aprilgrids);

  std::vector<CalibTargetDetector::Ptr> detectors;
  detectors.push_back(std::move(detector));
  return detectors;
}

////////////////////////////////////////////////////////////////////////////////
// GRID GEOMETRY                                                              //
////////////////////////////////////////////////////////////////////////////////

double AprilGridConfig::get_width() const {
  auto w = (tag_cols * tag_size) + ((tag_cols - 1) * tag_size * tag_spacing);
  return w;
}

double AprilGridConfig::get_height() const {
  auto h = (tag_rows * tag_size) + ((tag_rows - 1) * tag_size * tag_spacing);
  return h;
}

Vec2 AprilGridConfig::get_width_height() const {
  return Vec2{get_width(), get_height()};
}

Vec2 AprilGridConfig::get_center() const { return get_width_height() / 2.0; }

Mat4 AprilGridConfig::get_center_relative_pose() const {
  const double calib_width = get_width();
  const double calib_height = get_height();
  const Mat3 C_TO = eye(3);
  const Vec3 r_TO{calib_width / 2.0, calib_height / 2.0, 1.0};
  const Mat4 T_TO = tf(C_TO, r_TO);
  return T_TO;
}

int AprilGridConfig::get_num_tags() const { return tag_rows * tag_cols; }

void AprilGridConfig::get_grid_index(const int tag_id, int &i, int &j) const {
  if ((tag_id - tag_id_offset) > (tag_rows * tag_cols)) {
    FATAL("tag_id > (tag_rows * tag_cols)!");
  } else if (tag_id < 0) {
    FATAL("tag_id < 0!");
  }

  i = int((tag_id - tag_id_offset) / tag_cols);
  j = int((tag_id - tag_id_offset) % tag_cols);
}

////////////////////////////////////////////////////////////////////////////////
// CALIB TARGET                                                               //
////////////////////////////////////////////////////////////////////////////////

Vec3 AprilGridConfig::get_object_point(const int tag_id,
                                       const int corner_index) const {
  // Calculate the AprilGrid index using tag id
  int i = 0;
  int j = 0;
  get_grid_index(tag_id, i, j);

  // Calculate the x and y of the tag origin (bottom left corner of tag)
  // relative to grid origin (bottom left corner of entire grid)
  const double x = j * (tag_size + tag_size * tag_spacing);
  const double y = i * (tag_size + tag_size * tag_spacing);

  // Calculate the x and y of each corner
  Vec3 object_point;
  switch (corner_index) {
    case 0: // Bottom left
      object_point = Vec3(x, y, 0);
      break;
    case 1: // Bottom right
      object_point = Vec3(x + tag_size, y, 0);
      break;
    case 2: // Top right
      object_point = Vec3(x + tag_size, y + tag_size, 0);
      break;
    case 3: // Top left
      object_point = Vec3(x, y + tag_size, 0);
      break;
    default: FATAL("Incorrect corner id [%d]!", corner_index); break;
  }

  return object_point;
}

std::map<int, Vec3> AprilGridConfig::get_object_points() const {
  std::map<int, Vec3> object_points;

  // Point ids start at 0, tag ids at the tag id offset
  for (int i = 0; i < (tag_rows * tag_cols); ++i) {
    for (int corner_index = 0; corner_index < 4; ++corner_index) {
      const int point_id = i * 4 + corner_index;
      const int tag_id = i + tag_id_offset;
      object_points[point_id] = get_object_point(tag_id, corner_index);
    }
  }

  return object_points;
}

} // namespace cartesian
