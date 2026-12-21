#pragma once

#include <exception>
#include <string>
#include <type_traits>
#include <vector>

#include <opencv2/core.hpp>
#include <yaml-cpp/yaml.h>

#include "DataType.hpp"
#include "Macros.hpp"

namespace cartesian {

/*****************************************************************************
 *                               CONFIG
 *****************************************************************************/

/** Configuration **/
struct config_t {
  std::string file_path;
  YAML::Node root;
  bool ok = false;

  config_t() = default;
  config_t(const std::string &file_path_);
  ~config_t() = default;
};

/**
 * Load YAML file.
 * @returns 0 for success or -1 for failure.
 */
int yaml_load_file(const std::string file_path, YAML::Node &root);

/**
 * Get YAML node containing the parameter value.
 * @returns 0 for success or -1 for failure.
 */
int yaml_get_node(const config_t &config,
                  const std::string &key,
                  const bool optional,
                  YAML::Node &node);

/**
 * Check if yaml file has `key`.
 * @returns 0 for success or -1 for failure.
 */
int yaml_has_key(const config_t &config, const std::string &key);

/**
 * Check if yaml file has `key`.
 * @returns 0 for success or -1 for failure.
 */
int yaml_has_key(const std::string &file_path, const std::string &key);

/**
 * Check size of vector in config file and returns the size.
 */
template <typename T>
size_t yaml_check_vector(const YAML::Node &node,
                         const std::string &key,
                         const bool optional);

/**
 * Check matrix fields.
 */
void yaml_check_matrix_fields(const YAML::Node &node,
                              const std::string &key,
                              size_t &rows,
                              size_t &cols);

/**
 * Check matrix to make sure that the parameter has the data field "rows",
 * "cols" and "data". It also checks to make sure the number of values is the
 * same size as the matrix.
 */
template <typename T>
void yaml_check_matrix(const YAML::Node &node,
                       const std::string &key,
                       const bool optional,
                       size_t &rows,
                       size_t &cols);

template <typename T>
void yaml_check_matrix(const YAML::Node &node,
                       const std::string &key,
                       const bool optional);

template <typename T>
int parse(const config_t &config,
          const std::string &key,
          T &out,
          const bool optional = false);

template <typename T>
int parse(const config_t &config,
          const std::string &key,
          std::vector<T> &out,
          const bool optional);

int parse(const config_t &config,
          const std::string &key,
          fs::path &path,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          Vec2 &vec,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          Vec3 &vec,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          Vec4 &vec,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          Vec5 &vec,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          Vec6 &vec,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          Vec7 &vec,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          VecX &vec,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          Vec2i &vec,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          Vec3i &vec,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          Vec4i &vec,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          VecXi &vec,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          Mat2 &mat,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          Mat3 &mat,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          Mat4 &mat,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          MatX &mat,
          const bool optional = false);

int parse(const config_t &config,
          const std::string &key,
          cv::Mat &mat,
          const bool optional = false);

template <typename T>
int parse(const config_t &config,
          const std::string &key,
          const int rows,
          const int cols,
          T &mat,
          const bool optional = false);

////////// CONFIG IMPLEMENTATION

template <typename T>
size_t yaml_check_vector(const YAML::Node &node,
                         const std::string &key,
                         const bool optional) {
  UNUSED(optional);
  assert(node);

  // Get expected vector size
  size_t vector_size = 0;
  if (std::is_same<T, Vec2>::value) {
    vector_size = 2;
  } else if (std::is_same<T, Vec3>::value) {
    vector_size = 3;
  } else if (std::is_same<T, Vec4>::value) {
    vector_size = 4;
  } else if (std::is_same<T, Vec5>::value) {
    vector_size = 5;
  } else if (std::is_same<T, VecX>::value) {
    vector_size = node.size();
    return vector_size; // Don't bother, it could be anything
  } else if (std::is_same<T, Vec2i>::value) {
    vector_size = 2;
  } else if (std::is_same<T, Vec3i>::value) {
    vector_size = 3;
  } else if (std::is_same<T, Vec4i>::value) {
    vector_size = 4;
  } else if (std::is_same<T, Vec5i>::value) {
    vector_size = 5;
  } else if (std::is_same<T, VecXi>::value) {
    vector_size = node.size();
    return vector_size; // Don't bother, it could be anything
  } else {
    LOG_ERROR("Failed to check vector [%s]!", key.c_str());
    FATAL("Unsupported vector type!");
  }

  // Check number of values in the param
  if (node.size() == 0 && node.size() != vector_size) {
    const char *k = key.c_str();
    const int n = static_cast<int>(vector_size);
    const int m = static_cast<int>(node.size());
    FATAL("Vector [%s] should have %d values but config has %d!", k, n, m);
  }

  return vector_size;
}

template <typename T>
void yaml_check_matrix(const YAML::Node &node,
                       const std::string &key,
                       const bool optional,
                       size_t &rows,
                       size_t &cols) {
  UNUSED(optional);
  assert(node);
  yaml_check_matrix_fields(node, key, rows, cols);

  // Check number of elements
  size_t nb_elements = 0;
  if (std::is_same<T, Mat2>::value) {
    nb_elements = 4;
  } else if (std::is_same<T, Mat3>::value) {
    nb_elements = 9;
  } else if (std::is_same<T, Mat4>::value) {
    nb_elements = 16;
  } else if (std::is_same<T, MatX>::value) {
    nb_elements = node["data"].size();

  } else if (std::is_same<T, cv::Mat>::value) {
    nb_elements = node["data"].size();
  } else {
    FATAL("Unsportted matrix type!");
  }
  if (node["data"].size() != nb_elements) {
    const char *k = key.c_str();
    FATAL("Matrix [%s] rows and cols do not match number of values!", k);
  }
}

template <typename T>
void yaml_check_matrix(const YAML::Node &node,
                       const std::string &key,
                       const bool optional) {
  size_t rows;
  size_t cols;
  yaml_check_matrix<T>(node, key, optional, rows, cols);
}

template <typename T>
int parse(const config_t &config,
          const std::string &key,
          T &out,
          const bool optional) {
  try {
    // Get node
    YAML::Node node;
    if (yaml_get_node(config, key, optional, node) != 0) {
      return -1;
    }

    // Parse
    out = node.as<T>();
  } catch (const std::exception &e) {
    FATAL("Failed to parse [%s]: %s", key.c_str(), e.what());
  }

  return 0;
}

template <typename T>
int parse(const config_t &config,
          const std::string &key,
          std::vector<T> &out,
          const bool optional) {
  // Get node
  try {
    YAML::Node node;
    if (yaml_get_node(config, key, optional, node) != 0) {
      return -1;
    }

    // Parse
    std::vector<T> array;
    for (auto n : node) {
      out.push_back(n.as<T>());
    }
  } catch (const std::exception &e) {
    FATAL("Failed to parse [%s]: %s", key.c_str(), e.what());
  }

  return 0;
}

} // namespace cartesian
