#pragma once

/**
 * Data: binary parsing, CSV files, container helpers and saving / loading
 * poses and measurements.
 *
 * Contents:
 *
 * - Binary parsing:
 *   - `int8`: Signed 8 bit integer at an offset of a buffer
 *   - `uint8`: Unsigned 8 bit integer at an offset of a buffer
 *   - `int16`: Signed 16 bit little endian integer
 *   - `uint16`: Unsigned 16 bit little endian integer
 *   - `int32`: Signed 32 bit little endian integer
 *   - `uint32`: Unsigned 32 bit little endian integer
 *
 * - Strings:
 *   - `malloc_string`: Copy of a C string, to free
 *   - `replace`: Replace the matches of a regex in a string
 *
 * - CSV files:
 *   - `csv_rows`: Number of rows of a CSV file
 *   - `csv_cols`: Number of columns of a CSV file
 *   - `csv_fields`: Field names of the header of a CSV file
 *   - `csv_data`: Values of a CSV file as a 2D array
 *   - `load_iarrays`: Integer arrays of a CSV file
 *   - `load_darrays`: Double arrays of a CSV file
 *   - `csv2mat`: Load a CSV file into a matrix
 *   - `csv2vec`: Load a CSV file of one column into a vector
 *   - `mat2csv`: Save a matrix to a CSV file
 *   - `vec2csv`: Save 3D vectors to a CSV file
 *   - `ts2csv`: Save timestamps to a CSV file
 *
 * - Progress:
 *   - `print_progress`: Print a progress bar
 *
 * - Containers:
 *   - `all_true`: Check that all the values are true
 *   - `pop_front`: Remove the first element of a vector
 *   - `extend`: Append a vector to another
 *   - `slice`: Elements m to n of a vector, n included
 *   - `lookup`: Pointer to the value of a key in a map, or nullptr
 *   - `set_union`: Union of two sets
 *   - `set_diff`: Difference of two sets
 *   - `set_symmetric_diff`: Symmetric difference of two sets
 *   - `intersection`: Elements found in all the vectors
 *   - `ordered_set_t`: Set that keeps the order of insertion
 *
 * - Saving and loading:
 *   - `save_data`: Save timestamped 3D vectors or quaternions
 *   - `save_features`: Save 3D points
 *   - `save_poses`: Save timestamped poses
 *   - `save_extrinsics`: Save an extrinsic pose
 *   - `save_imu_data`: Save timestamped IMU measurements
 *   - `load_pose`: Load the first pose of a poses file
 *   - `load_poses`: Load timestamped poses
 *
 * Examples:
 *
 *     // Little endian values of a byte buffer
 *     const uint16_t x = uint16(buf, 0);
 *
 *     // CSV files to and from matrices
 *     MatX A;
 *     if (csv2mat("data.csv", true, A) != 0) { ... } // true: skip the header
 *     mat2csv("out.csv", A);
 *
 *     // Containers
 *     pop_front(vec);                  // Keeps the order
 *     const V *v = lookup(map, key);   // nullptr if the key is missing
 *     set_diff(a, b);                  // Of sets or sorted vectors
 *
 *     // Poses, "ts,rx,ry,rz,qx,qy,qz,qw" lines after a header
 *     RETURN_IF_ERROR(save_poses("poses.csv", timestamps, poses));
 *     RETURN_IF_ERROR(load_poses("poses.csv", timestamps, poses));
 *     ASSIGN_OR_RETURN(const Mat4 T, load_pose("pose.csv"));
 */

#include <algorithm>
#include <deque>
#include <iterator>
#include <list>
#include <map>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "DataType.hpp"
#include "StatusOr.hpp"

namespace cartesian {

/*******************************************************************************
 * BINARY PARSING
 ******************************************************************************/

/**
 * Convert bytes to signed 8bit number
 */
int8_t int8(const uint8_t *data, const size_t offset);

/**
 * Convert bytes to unsigned 8bit number
 */
uint8_t uint8(const uint8_t *data, const size_t offset);

/**
 * Convert bytes to signed 16bit number
 */
int16_t int16(const uint8_t *data, const size_t offset);

/**
 * Convert bytes to unsigned 16bit number
 */
uint16_t uint16(const uint8_t *data, const size_t offset);

/**
 * Convert bytes to signed 32bit number
 */
int32_t int32(const uint8_t *data, const size_t offset);

/**
 * Convert bytes to unsigned 32bit number
 */
uint32_t uint32(const uint8_t *data, const size_t offset);

/*******************************************************************************
 * STRINGS
 ******************************************************************************/

/**
 * Allocate memory for a C-style string
 */
char *malloc_string(const char *s);

/**
 * Search and replace substring
 */
std::string replace(const std::string &in,
                    const std::string &from,
                    const std::string &to);

/*******************************************************************************
 * CSV FILES
 ******************************************************************************/

/**
 * Get number of rows in CSV file.
 * @returns Number of rows in CSV file else -1 for failure.
 */
int csv_rows(const char *fp);

/**
 * Get number of cols in CSV file.
 * @returns Number of cols in CSV file else -1 for failure.
 */
int csv_cols(const char *fp);

/**
 * Return csv fields as strings and number of fields in csv file.
 */
char **csv_fields(const char *fp, int *nb_fields);

/**
 * Load data in csv file `fp`. Assumming the data are doubles. Also returns
 * number of rows and cols in `nb_rows` and `nb_cols` respectively.
 */
double **csv_data(const char *fp, int *nb_rows, int *nb_cols);

/**
 * Load integer arrays in csv file located at `csv_path`. The number of arrays
 * is returned in `nb_arrays`.
 */
int **load_iarrays(const char *csv_path, int *nb_arrays);

/**
 * Load double arrays in csv file located at `csv_path`. The number of arrays
 * is returned in `nb_arrays`.
 */
double **load_darrays(const char *csv_path, int *nb_arrays);

/**
 * Get number of rows in CSV file.
 * @returns Number of rows in CSV file else -1 for failure.
 */
int csv_rows(const std::string &file_path);

/**
 * Get number of columns in CSV file.
 * @returns Number of columns in CSV file else -1 for failure.
 */
int csv_cols(const std::string &file_path);

/**
 * Convert CSV file to matrix.
 * @returns 0 for success, -1 for failure
 */
int csv2mat(const std::string &file_path, const bool header, MatX &data);

/**
 * Convert CSV file to vector.
 * @returns 0 for success, -1 for failure
 */
int csv2vec(const std::string &file_path, const bool header, VecX &data);

/**
 * Convert matrix to csv file.
 * @returns 0 for success, -1 for failure
 */
int mat2csv(const std::string &file_path, const MatX &data);

/**
 * Convert vector to csv file.
 * @returns 0 for success, -1 for failure
 */
int vec2csv(const std::string &file_path, const std::deque<Vec3> &data);

/**
 * Convert timestamps to csv file.
 * @returns 0 for success, -1 for failure
 */
int ts2csv(const std::string &file_path, const std::deque<timestamp_t> &data);

/*******************************************************************************
 * PROGRESS
 ******************************************************************************/

/**
 * Print progress to screen
 */
void print_progress(const double percentage, const std::string &prefix = "");

/*******************************************************************************
 * CONTAINERS
 ******************************************************************************/

/**
 * Check if vector `x` is all true.
 */
bool all_true(const std::vector<bool> x);

/**
 * Pop front of an `std::vector`, the other elements keep their order.
 */
template <typename T>
void pop_front(std::vector<T> &vec) {
  assert(!vec.empty());
  vec.erase(vec.begin());
}

/**
 * Pop front of an `std::vector`, the other elements keep their order.
 */
template <typename T1, typename T2>
void pop_front(std::vector<T1, T2> &vec) {
  assert(!vec.empty());
  vec.erase(vec.begin());
}

/**
 * Extend `std::vector`.
 */
template <typename T>
void extend(std::vector<T> &x, const std::vector<T> &add) {
  x.reserve(x.size() + add.size());
  x.insert(x.end(), add.begin(), add.end());
}

/**
 * Extend `std::vector`.
 */
template <typename T1, typename T2>
void extend(std::vector<T1, T2> &x, std::vector<T1, T2> &add) {
  x.reserve(x.size() + add.size());
  x.insert(x.end(), add.begin(), add.end());
}

/**
 * Slice `std::vector`.
 */
template <typename T>
std::vector<T> slice(std::vector<T> const &v, int m, int n) {
  auto first = v.cbegin() + m;
  auto last = v.cbegin() + n + 1;

  std::vector<T> vec(first, last);
  return vec;
}

/**
 * Slice `std::vector`.
 */
template <typename T1, typename T2>
std::vector<T1, T2> slice(std::vector<T1, T2> const &v, int m, int n) {
  auto first = v.cbegin() + m;
  auto last = v.cbegin() + n + 1;

  std::vector<T1, T2> vec(first, last);
  return vec;
}

/**
 * Get raw pointer of a value in a `std::map`.
 */
template <typename K, typename V>
const V *lookup(const std::map<K, V> &map, K key) {
  typename std::map<K, V>::const_iterator iter = map.find(key);
  if (iter != map.end()) {
    return &iter->second;
  } else {
    return nullptr;
  }
}

/**
 * Get raw pointer of a value in a `std::map`.
 */
template <typename K, typename V>
V *lookup(std::map<K, V> &map, K key) {
  return const_cast<V *>(lookup(const_cast<const std::map<K, V> &>(map), key));
}

/**
 * Get raw pointer of a value in a `std::map`.
 */
template <typename K, typename V>
const V *lookup(const std::unordered_map<K, V> &map, K key) {
  typename std::unordered_map<K, V>::const_iterator iter = map.find(key);
  if (iter != map.end()) {
    return &iter->second;
  } else {
    return nullptr;
  }
}

/**
 * Get raw pointer of a value in a `std::map`.
 */
template <typename K, typename V>
V *lookup(std::unordered_map<K, V> &map, K key) {
  const std::unordered_map<K, V> &const_map = map;
  return const_cast<V *>(lookup(const_map, key));
}

/**
 * Union between set `a` and set `b`.
 */
template <typename T>
T set_union(const T &s1, const T &s2) {
  T result = s1;
  result.insert(s2.begin(), s2.end());
  return result;
}

/**
 * Difference between `a` and set `b`.
 */
template <typename T>
T set_diff(const T &a, const T &b) {
  T results;
  auto out = std::inserter(results, results.end());
  std::set_difference(a.begin(), a.end(), b.begin(), b.end(), out);
  return results;
}

/**
 * Symmetric difference between `a` and `b`.
 */
template <typename T>
T set_symmetric_diff(const T &a, const T &b) {
  T results;
  auto out = std::inserter(results, results.end());
  std::set_symmetric_difference(a.begin(), a.end(), b.begin(), b.end(), out);

  return results;
}

/**
 * Intersection between std::vectors `vecs`.
 * @returns Number of common elements
 */
template <typename T>
std::set<T> intersection(const std::list<std::vector<T>> &vecs) {
  // Obtain element count across all vectors
  std::unordered_map<T, size_t> counter;
  for (const auto &vec : vecs) { // Loop over all vectors
    for (const auto &p : vec) {  // Loop over elements in vector
      counter[p] += 1;
    }
  }

  // Build intersection result
  std::set<T> retval;
  for (const auto &el : counter) {
    if (el.second == vecs.size()) {
      retval.insert(el.first);
    }
  }

  return retval;
}

/**
 * Set that keeps the order of insertion: a std::set to check if an item is in
 * it, and a std::vector of the items in the order they were inserted.
 *
 *     ordered_set_t<int> ids;
 *     ids.insert(3);
 *     ids.insert(1);
 *     ids.insert(3); // Already in the set, not inserted again
 *     for (const int id : ids) {
 *       ... // 3, then 1
 *     }
 */
template <class T>
struct ordered_set_t {
  using iterator = typename std::vector<T>::iterator;
  using const_iterator = typename std::vector<T>::const_iterator;

  iterator begin() { return vector.begin(); }
  iterator end() { return vector.end(); }
  const_iterator begin() const { return vector.begin(); }
  const_iterator end() const { return vector.end(); }
  const T &at(const size_t i) const { return vector.at(i); }
  const T &front() const { return vector.front(); }
  const T &back() const { return vector.back(); }
  void insert(const T &item) {
    if (set.insert(item).second)
      vector.push_back(item);
  }
  size_t count(const T &item) const { return set.count(item); }
  bool empty() const { return set.empty(); }
  size_t size() const { return set.size(); }
  void clear() {
    vector.clear();
    set.clear();
  }

  std::vector<T> vector;
  std::set<T> set;
};

/*******************************************************************************
 * SAVING AND LOADING
 ******************************************************************************/

/* Save vector of size 3 `y` with timestamps `ts` to `save_path`. */
Status save_data(const std::string &save_path,
                 const timestamps_t &ts,
                 const Vec3s &y);

/* Save quaternions with timestamps `ts` to `save_path`. */
Status save_data(const std::string &save_path,
                 const timestamps_t &ts,
                 const Quats &y);

/**
 * Save 3D features to csv file defined in `path`.
 */
Status save_features(const std::string &path, const Vec3s &features);

/**
 * Save poses to csv file in `path`.
 */
Status save_poses(const std::string &path,
                  const timestamps_t &timestamps,
                  const Mat4s &poses);

/**
 * Save extrinsics to csv file in `path`.
 */
Status save_extrinsics(const std::string &path, const Mat4 &ext);

/**
 * Save IMU measurements
 */
Status save_imu_data(const std::string &path,
                     const timestamps_t &imu_ts,
                     const Vec3s &imu_acc,
                     const Vec3s &imu_gyr);

/** Load the first pose of the poses file `fpath`, see `load_poses` */
StatusOr<Mat4> load_pose(const std::string &fpath);

/** Load poses */
Status load_poses(const std::string &fpath,
                  timestamps_t &timestamps,
                  Mat4s &poses);

} // namespace cartesian
