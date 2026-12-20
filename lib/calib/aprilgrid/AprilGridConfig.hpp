#pragma once
#include "../../core/Core.hpp"
#include "../CalibTargetConfig.hpp"

namespace cartesian {

/** AprilGridConfig **/
struct AprilGridConfig : CalibTargetConfig {
  int tag_rows = 0;
  int tag_cols = 0;
  double tag_size = 0.0;
  double tag_spacing = 0.0;
  int tag_id_offset = 0;

  AprilGridConfig();
  AprilGridConfig(const int target_id,
                  const int tag_rows,
                  const int tag_cols,
                  const double tag_size,
                  const double tag_spacing,
                  const int tag_id_offset = 0);

  /** Get width */
  double get_width() const;

  /** Get height */
  double get_height() const;

  /** Get width and height */
  Vec2 get_width_height() const;

  /** Get center */
  Vec2 get_center() const;

  /** Get center relative pose T_target_center */
  Mat4 get_center_relative_pose() const;

  /** Get number of tags */
  int get_num_tags() const;

  /** Get grid index */
  void get_grid_index(const int tag_id, int &i, int &j) const;

  /** Get object point */
  Vec3 get_object_point(const int tag_id, const int corner_index) const;

  /** Get object points */
  std::map<int, Vec3> get_object_points() const override;

  std::string type() const override;
  CalibTargetConfigPtr clone() const override;
  void print(FILE *fp) const override;
  void parse(const config_t &config, const std::string &prefix) override;
  CalibTargetPtr load(const fs::path &csv_path) const override;
  std::vector<std::unique_ptr<CalibTargetDetector>> create_detectors(
      const std::vector<const CalibTargetConfig *> &configs) const override;
};

} // namespace cartesian
