#pragma once

#include <cstdint>
#include <filesystem>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace cartesian {

namespace fs = std::filesystem;

/******************************************************************************
 *                                DATA TYPE
 *****************************************************************************/

// -- TIMESTAMP ----------------------------------------------------------------

typedef int64_t timestamp_t;
typedef std::vector<timestamp_t> timestamps_t;

// -- VECTOR ------------------------------------------------------------------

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

// -- MATRIX -------------------------------------------------------------------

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

// -- GEOMETRY -----------------------------------------------------------------

using Quat = Eigen::Quaternion<double>;
using Quats = std::vector<Quat>;
using AngleAxis = Eigen::AngleAxis<double>;
using ArrayX = Eigen::Array<double, Eigen::Dynamic, 1>;

} // namespace cartesian
