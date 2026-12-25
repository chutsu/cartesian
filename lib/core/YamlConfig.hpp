#pragma once

/**
 * YamlConfig: parse settings from a YAML file. The keys of nested settings
 * are separated by dots.
 *
 * Contents:
 *
 * - Config:
 *   - `YamlConfig`: YAML file and its root node
 *   - `yaml_get_node`: Node of a key
 *   - `yaml_has_key`: Check the config has a key
 *
 * - Parsing:
 *   - `parse`: Value of a key: scalars, strings, paths, std::vectors, Eigen and
 *     cv::Mat
 *
 * Examples:
 *
 *     ASSIGN_OR_RETURN(const YamlConfig config, YamlConfig::load(path));
 *
 *     int num_views = 0;
 *     Vec2i resolution;
 *     std::string model;
 *     RETURN_IF_ERROR(parse(config, "num_views", num_views));
 *     RETURN_IF_ERROR(parse(config, "cam0.resolution", resolution));
 *     RETURN_IF_ERROR(parse(config, "cam0.camera_model", model));
 *
 *     // A missing optional key is ok, the value keeps its default
 *     double scale = 1.0;
 *     RETURN_IF_ERROR(parse(config, "scale", scale, true));
 *
 *     // Matrices have "rows", "cols" and "data", the values in row-major
 *     // order, e.g. T_BS: {rows: 4, cols: 4, data: [...]}
 *     Mat4 T_BS;
 *     RETURN_IF_ERROR(parse(config, "T_BS", T_BS));
 */

#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <yaml-cpp/yaml.h>

#include "DataType.hpp"
#include "StatusOr.hpp"

namespace cartesian {

/*******************************************************************************
 * CONFIG
 ******************************************************************************/

/**
 * YAML configuration file, loaded with `load`. Read its settings with `parse`,
 * by key, the levels of nested settings separated by dots:
 *
 *     # config.yaml
 *     data_path: "/data/calib"
 *     cam0:
 *       resolution: [752, 480]
 *
 *     ASSIGN_OR_RETURN(const YamlConfig config, YamlConfig::load(path));
 *     Vec2i resolution;
 *     RETURN_IF_ERROR(parse(config, "cam0.resolution", resolution));
 *
 * `root` is the parsed file, for the settings `parse` does not handle, e.g.
 * maps with keys that are not known in advance:
 *
 *     for (const auto &node : config.root["models"]) {
 *       const std::string model = node.first.as<std::string>();
 *     }
 *
 * The `as` of yaml-cpp throws on a value that does not convert, `parse`
 * returns an error instead.
 */
struct YamlConfig {
  std::string file_path; ///< Path of the YAML file
  YAML::Node root;       ///< Root node of the parsed file

  /** Load the YAML file `file_path`, an error if it is missing or invalid */
  static StatusOr<YamlConfig> load(const std::string &file_path);
};

/**
 * Get the YAML node of `key`, its levels separated by dots, e.g. "cam0.model".
 * A missing key is an error, or an undefined node if it is `optional`.
 */
StatusOr<YAML::Node> yaml_get_node(const YamlConfig &config,
                                   const std::string &key,
                                   const bool optional);

/** Check if the config has `key`, returns 1 if it does, 0 if not */
int yaml_has_key(const YamlConfig &config, const std::string &key);

/*******************************************************************************
 * PARSING
 ******************************************************************************/

/**
 * Parse the value of `key` into `out`. A missing `key` is an error, unless it
 * is `optional`, then `out` is unchanged. So is a value that does not convert.
 */
template <typename T>
Status parse(const YamlConfig &config,
             const std::string &key,
             T &out,
             const bool optional = false);

template <typename T>
Status parse(const YamlConfig &config,
             const std::string &key,
             std::vector<T> &out,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             fs::path &path,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec2 &vec,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec3 &vec,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec4 &vec,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec5 &vec,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec6 &vec,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec7 &vec,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             VecX &vec,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec2i &vec,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec3i &vec,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec4i &vec,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             VecXi &vec,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             Mat2 &mat,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             Mat3 &mat,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             Mat4 &mat,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             MatX &mat,
             const bool optional = false);

Status parse(const YamlConfig &config,
             const std::string &key,
             cv::Mat &mat,
             const bool optional = false);

////////// CONFIG IMPLEMENTATION

template <typename T>
Status parse(const YamlConfig &config,
             const std::string &key,
             T &out,
             const bool optional) {
  ASSIGN_OR_RETURN(const YAML::Node node, yaml_get_node(config, key, optional));
  if (node.IsDefined() == false) {
    return {};
  }

  try {
    out = node.as<T>();
  } catch (const YAML::Exception &e) {
    const char *k = key.c_str();
    return STATUS_ERROR(PARSE_ERROR, "Bad [%s]: %s", k, e.what());
  }

  return {};
}

template <typename T>
Status parse(const YamlConfig &config,
             const std::string &key,
             std::vector<T> &out,
             const bool optional) {
  ASSIGN_OR_RETURN(const YAML::Node node, yaml_get_node(config, key, optional));
  if (node.IsDefined() == false) {
    return {};
  }

  try {
    std::vector<T> values;
    for (const auto &n : node) {
      values.push_back(n.as<T>());
    }
    out = values;
  } catch (const YAML::Exception &e) {
    const char *k = key.c_str();
    return STATUS_ERROR(PARSE_ERROR, "Bad [%s]: %s", k, e.what());
  }

  return {};
}

} // namespace cartesian
