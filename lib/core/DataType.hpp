#pragma once

/**
 * DataType: the types of the project, Eigen vectors and matrices of doubles,
 * their std::vectors, timestamps in nanoseconds and the filesystem alias.
 *
 * Contents:
 *
 * - Timestamps:
 *   - `timestamp_t`: Timestamp [ns]
 *   - `timestamps_t`: Timestamps
 *
 * - Vectors:
 *   - `Vec2` ... `Vec9`, `VecX`, `Vec<N>`: Vectors of doubles
 *   - `Vec2i` ... `Vec9i`, `VecXi`: Vectors of integers
 *   - `Vec2s` ... `VecXs`: std::vectors of vectors
 *
 * - Matrices:
 *   - `Mat2`, `Mat3`, `Mat4`, `Mat6`, `Mat34`, `MatX`, `Mat<R, C>`: Matrices
 *   - `MatXRowMajor`: Matrix in row major order
 *   - `Mat2s` ... `MatXs`: std::vectors of matrices
 *
 * - Rotations:
 *   - `Quat`: Quaternion, w x y z
 *   - `Quats`: Quaternions
 *   - `AngleAxis`: Rotation of an angle around an axis
 *
 * - Other:
 *   - `ArrayX`: Array of doubles
 *   - `fs`: std::filesystem
 *
 * Examples:
 *
 *     const Vec3 p{1.0, 2.0, 3.0};     // Vec2 ... Vec9, VecX, Vec2i ...
 *     const Mat4 T = Mat4::Identity(); // Mat2, Mat3, Mat4, Mat6, MatX
 *     Vec3s points{p};                 // std::vector<Vec3>
 *     const Quat q{1.0, 0.0, 0.0, 0.0}; // w x y z
 *     const timestamp_t ts = 1403636579763555584; // [ns]
 *     const fs::path dir = fs::temp_directory_path();
 */

#include <cstdint>
#include <filesystem>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace cartesian {

/*******************************************************************************
 * TIMESTAMPS
 ******************************************************************************/

typedef int64_t timestamp_t;
typedef std::vector<timestamp_t> timestamps_t;

/*******************************************************************************
 * VECTORS
 ******************************************************************************/

using Vec2i = Eigen::Matrix<int, 2, 1>;
using Vec3i = Eigen::Matrix<int, 3, 1>;
using Vec4i = Eigen::Matrix<int, 4, 1>;
using Vec5i = Eigen::Matrix<int, 5, 1>;
using Vec6i = Eigen::Matrix<int, 6, 1>;
using Vec7i = Eigen::Matrix<int, 7, 1>;
using Vec8i = Eigen::Matrix<int, 8, 1>;
using Vec9i = Eigen::Matrix<int, 9, 1>;
using VecXi = Eigen::Matrix<int, Eigen::Dynamic, 1>;

using Vec2 = Eigen::Matrix<double, 2, 1>;
using Vec3 = Eigen::Matrix<double, 3, 1>;
using Vec4 = Eigen::Matrix<double, 4, 1>;
using Vec5 = Eigen::Matrix<double, 5, 1>;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Vec7 = Eigen::Matrix<double, 7, 1>;
using Vec8 = Eigen::Matrix<double, 8, 1>;
using Vec9 = Eigen::Matrix<double, 9, 1>;
using VecX = Eigen::Matrix<double, Eigen::Dynamic, 1>;

using Vec2s = std::vector<Vec2>;
using Vec3s = std::vector<Vec3>;
using Vec4s = std::vector<Vec4>;
using Vec5s = std::vector<Vec5>;
using Vec6s = std::vector<Vec6>;
using Vec7s = std::vector<Vec7>;
using Vec8s = std::vector<Vec8>;
using Vec9s = std::vector<Vec9>;
using VecXs = std::vector<VecX>;

template <int LENGTH, Eigen::StorageOptions STRIDE_TYPE = Eigen::ColMajor>
using Vec = Eigen::Matrix<double, LENGTH, 1, STRIDE_TYPE>;

/*******************************************************************************
 * MATRICES
 ******************************************************************************/

using Mat2 = Eigen::Matrix<double, 2, 2>;
using Mat3 = Eigen::Matrix<double, 3, 3>;
using Mat4 = Eigen::Matrix<double, 4, 4>;
using Mat6 = Eigen::Matrix<double, 6, 6>;
using MatX = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>;
using MatXRowMajor =
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
using Mat34 = Eigen::Matrix<double, 3, 4>;

using Mat2s = std::vector<Mat2>;
using Mat3s = std::vector<Mat3>;
using Mat4s = std::vector<Mat4>;
using MatXs = std::vector<MatX>;
using MatXsRowMajor = std::vector<MatXRowMajor>;

template <int ROWS,
          int COLS,
          Eigen::StorageOptions STRIDE_TYPE = Eigen::ColMajor>
using Mat = Eigen::Matrix<double, ROWS, COLS, STRIDE_TYPE>;

/*******************************************************************************
 * ROTATIONS
 ******************************************************************************/

using Quat = Eigen::Quaternion<double>;
using Quats = std::vector<Quat>;
using AngleAxis = Eigen::AngleAxis<double>;

/*******************************************************************************
 * OTHER
 ******************************************************************************/

using ArrayX = Eigen::Array<double, Eigen::Dynamic, 1>;
namespace fs = std::filesystem;

} // namespace cartesian
