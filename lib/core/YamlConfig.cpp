#include "YamlConfig.hpp"

#include <sstream>

namespace cartesian {

/*******************************************************************************
 * CONFIG
 ******************************************************************************/

StatusOr<YamlConfig> YamlConfig::load(const std::string &file_path) {
  if (fs::exists(file_path) == false) {
    return STATUS_ERROR(NOT_FOUND, "File not found [%s]!", file_path.c_str());
  }

  YamlConfig config;
  config.file_path = file_path;
  try {
    config.root = YAML::LoadFile(file_path);
  } catch (const YAML::Exception &e) {
    const char *path = file_path.c_str();
    return STATUS_ERROR(PARSE_ERROR, "Failed to load [%s]: %s", path, e.what());
  }

  return config;
}

/** Node of `key`, its levels separated by dots, undefined if it is missing */
static YAML::Node yaml_find_node(const YamlConfig &config,
                                 const std::string &key) {
  // YAML::Node is mutable, `node = node["some_level_deeper"]` would change the
  // parsed tree, so the visited nodes are kept in a vector
  std::vector<YAML::Node> traversal;
  traversal.push_back(config.root);

  std::istringstream iss(key);
  std::string element;
  while (std::getline(iss, element, '.')) {
    traversal.push_back(traversal.back()[element]);
  }

  return traversal.back();
}

StatusOr<YAML::Node> yaml_get_node(const YamlConfig &config,
                                   const std::string &key,
                                   const bool optional) {
  const YAML::Node node = yaml_find_node(config, key);
  if (node.IsDefined() == false && optional == false) {
    const char *k = key.c_str();
    const char *path = config.file_path.c_str();
    return STATUS_ERROR(NOT_FOUND, "Key [%s] is missing in [%s]!", k, path);
  }

  return node;
}

int yaml_has_key(const YamlConfig &config, const std::string &key) {
  return yaml_find_node(config, key).IsDefined() ? 1 : 0;
}

/*******************************************************************************
 * PARSING
 ******************************************************************************/

/**
 * Parse the vector of `key` into the Eigen vector `vec`, which has a fixed
 * size or takes the size of the vector in the config
 */
template <typename T>
static Status parse_vector(const YamlConfig &config,
                           const std::string &key,
                           T &vec,
                           const bool optional) {
  ASSIGN_OR_RETURN(const YAML::Node node, yaml_get_node(config, key, optional));
  if (node.IsDefined() == false) {
    return {};
  }

  // Check size
  const int n = T::RowsAtCompileTime;
  const int size = node.size();
  const char *k = key.c_str();
  if (node.IsSequence() == false) {
    return STATUS_ERROR(PARSE_ERROR, "[%s] is not a vector!", k);
  }
  if (n != Eigen::Dynamic && size != n) {
    return STATUS_ERROR(INVALID_ARGUMENT, "[%s]: not %d values!", k, n);
  }

  // Parse
  try {
    T values;
    values.resize(size);
    for (int i = 0; i < size; i++) {
      values(i) = node[i].as<typename T::Scalar>();
    }
    vec = values;
  } catch (const YAML::Exception &e) {
    const char *k = key.c_str();
    return STATUS_ERROR(PARSE_ERROR, "Bad [%s]: %s", k, e.what());
  }

  return {};
}

/**
 * Get the "rows", "cols" and "data" of the matrix of `key`, "data" has the
 * values in row-major order
 */
static Status get_matrix(const YamlConfig &config,
                         const std::string &key,
                         const bool optional,
                         YAML::Node &node,
                         int &rows,
                         int &cols) {
  ASSIGN_OR_RETURN(node, yaml_get_node(config, key, optional));
  if (node.IsDefined() == false) {
    return {};
  }

  // Check fields
  for (const auto field : {"rows", "cols", "data"}) {
    if (!node[field]) {
      const char *k = key.c_str();
      return STATUS_ERROR(PARSE_ERROR, "Matrix [%s] has no [%s]!", k, field);
    }
  }

  // Check size
  try {
    rows = node["rows"].as<int>();
    cols = node["cols"].as<int>();
  } catch (const YAML::Exception &e) {
    const char *k = key.c_str();
    return STATUS_ERROR(PARSE_ERROR, "Bad [%s]: %s", k, e.what());
  }
  if (rows < 0 || cols < 0 || (int) node["data"].size() != rows * cols) {
    const char *k = key.c_str();
    return STATUS_ERROR(INVALID_ARGUMENT, "Matrix [%s] is not rows x cols!", k);
  }

  return {};
}

/** Parse the matrix of `key` into the Eigen matrix `mat` */
template <typename T>
static Status parse_matrix(const YamlConfig &config,
                           const std::string &key,
                           T &mat,
                           const bool optional) {
  YAML::Node node;
  int rows = 0;
  int cols = 0;
  RETURN_IF_ERROR(get_matrix(config, key, optional, node, rows, cols));
  if (node.IsDefined() == false) {
    return {};
  }

  // Check size
  const int r = T::RowsAtCompileTime;
  const int c = T::ColsAtCompileTime;
  if ((r != Eigen::Dynamic && rows != r) ||
      (c != Eigen::Dynamic && cols != c)) {
    const char *k = key.c_str();
    return STATUS_ERROR(INVALID_ARGUMENT, "Matrix [%s] is not %dx%d!", k, r, c);
  }

  // Parse
  try {
    T values;
    values.resize(rows, cols);
    for (int i = 0; i < rows; i++) {
      for (int j = 0; j < cols; j++) {
        values(i, j) = node["data"][i * cols + j].as<double>();
      }
    }
    mat = values;
  } catch (const YAML::Exception &e) {
    const char *k = key.c_str();
    return STATUS_ERROR(PARSE_ERROR, "Bad [%s]: %s", k, e.what());
  }

  return {};
}

Status parse(const YamlConfig &config,
             const std::string &key,
             fs::path &path,
             const bool optional) {
  std::string value = path.string();
  RETURN_IF_ERROR(parse(config, key, value, optional));
  path = fs::path{value};
  return {};
}

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec2 &vec,
             const bool optional) {
  return parse_vector(config, key, vec, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec3 &vec,
             const bool optional) {
  return parse_vector(config, key, vec, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec4 &vec,
             const bool optional) {
  return parse_vector(config, key, vec, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec5 &vec,
             const bool optional) {
  return parse_vector(config, key, vec, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec6 &vec,
             const bool optional) {
  return parse_vector(config, key, vec, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec7 &vec,
             const bool optional) {
  return parse_vector(config, key, vec, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             VecX &vec,
             const bool optional) {
  return parse_vector(config, key, vec, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec2i &vec,
             const bool optional) {
  return parse_vector(config, key, vec, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec3i &vec,
             const bool optional) {
  return parse_vector(config, key, vec, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             Vec4i &vec,
             const bool optional) {
  return parse_vector(config, key, vec, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             VecXi &vec,
             const bool optional) {
  return parse_vector(config, key, vec, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             Mat2 &mat,
             const bool optional) {
  return parse_matrix(config, key, mat, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             Mat3 &mat,
             const bool optional) {
  return parse_matrix(config, key, mat, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             Mat4 &mat,
             const bool optional) {
  return parse_matrix(config, key, mat, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             MatX &mat,
             const bool optional) {
  return parse_matrix(config, key, mat, optional);
}

Status parse(const YamlConfig &config,
             const std::string &key,
             cv::Mat &mat,
             const bool optional) {
  if (optional && yaml_has_key(config, key) == 0) {
    return {};
  }
  MatX values;
  RETURN_IF_ERROR(parse_matrix(config, key, values, optional));

  mat = cv::Mat(values.rows(), values.cols(), CV_64F);
  for (int i = 0; i < values.rows(); i++) {
    for (int j = 0; j < values.cols(); j++) {
      mat.at<double>(i, j) = values(i, j);
    }
  }

  return {};
}

} // namespace cartesian
