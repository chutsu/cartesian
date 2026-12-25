#pragma once
#include "../../core/DataType.hpp"
#include "../../core/YamlConfig.hpp"
#include "../CalibTargetConfig.hpp"

namespace cartesian {

/**
 * AprilGrid config, `tag_rows` x `tag_cols` tags, `tag_spacing` * size
 *
 *     // Target 0, 6 x 6 tags of 8.8 cm, the gaps are 30% of a tag
 *     const AprilGridConfig config{0, 6, 6, 0.088, 0.3};
 *     const std::map<int, Vec3> points = config.get_object_points();
 */
struct AprilGridConfig : CalibTargetConfig {
  int tag_rows = 0;         // Number of tags in the vertical direction
  int tag_cols = 0;         // Number of tags in the horizontal direction
  double tag_size = 0.0;    // Side length of the tags [m]
  double tag_spacing = 0.0; // Space between the tags, as a ratio of `tag_size`
  int tag_id_offset = 0;    // Id of the first tag

  //////////////////////////////////////////////////////////////////////////////
  // CONSTRUCTORS                                                             //
  //////////////////////////////////////////////////////////////////////////////

  /** Constructor, a grid without tags that does not refine its corners */
  AprilGridConfig();

  /** Constructor, a grid of `tag_rows` x `tag_cols` tags */
  AprilGridConfig(const int target_id,
                  const int tag_rows,
                  const int tag_cols,
                  const double tag_size,
                  const double tag_spacing,
                  const int tag_id_offset = 0);

  //////////////////////////////////////////////////////////////////////////////
  // GRID GEOMETRY                                                            //
  //////////////////////////////////////////////////////////////////////////////

  /** Get grid width [m] */
  double get_width() const;

  /** Get grid height [m] */
  double get_height() const;

  /** Get grid width and height [m] */
  Vec2 get_width_height() const;

  /** Get center of the grid [m] */
  Vec2 get_center() const;

  /** Get the pose of the center of the grid relative to the target */
  Mat4 get_center_relative_pose() const;

  /** Get number of tags, tag_rows * tag_cols */
  int get_num_tags() const;

  /** Get grid row `i` and column `j` of tag `tag_id` */
  void get_grid_index(const int tag_id, int &i, int &j) const;

  /** Get the point of corner `corner_index` of tag `tag_id` (p_T) */
  Vec3 get_object_point(const int tag_id, const int corner_index) const;

  //////////////////////////////////////////////////////////////////////////////
  // CALIB TARGET                                                             //
  //////////////////////////////////////////////////////////////////////////////

  /** Get object points (point id -> p_T), the 4 corners of every tag */
  std::map<int, Vec3> get_object_points() const override;

  /** Type of the target, "aprilgrid" */
  std::string type() const override;

  /** Copy of the config */
  CalibTargetConfig::Ptr clone() const override;

  /** Print the config in the format of the config file */
  void print(FILE *fp) const override;

  /** Parse the tag fields at `prefix` of the config file */
  Status parse(const YamlConfig &config, const std::string &prefix) override;

  /** Load an AprilGrid detection saved by `AprilGrid::save` */
  StatusOr<CalibTarget::Ptr> load(const fs::path &csv_path) const override;

  /** Create one `AprilGridDetector` for all the AprilGrids in `configs` */
  std::vector<CalibTargetDetector::Ptr> create_detectors(
      const std::vector<const CalibTargetConfig *> &configs) const override;
};

} // namespace cartesian
