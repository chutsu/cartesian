cmake_minimum_required(VERSION 3.16)

# The compilers have to be set before project(), which detects them
set(CMAKE_C_COMPILER "clang")
set(CMAKE_CXX_COMPILER "clang++")
project(cartesian)

###############################################################################
# COMPILATION SETTINGS
###############################################################################
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(USE_ADDRESS_SANITIZER OFF)
add_compile_options(-Wall -Wextra -Werror)

# Address Sanitizer
if (USE_ADDRESS_SANITIZER)
  message(AUTHOR_WARNING "Building with ASAN - Executables will be slower!")
  add_compile_options(-fsanitize=address -fno-omit-frame-pointer)
  # link_libraries(-fsanitize=address -static-libasan) # g++
  link_libraries(-fsanitize=address -static-libsan) # clang
endif()

###############################################################################
# DEPENDENCIES
###############################################################################

# Clang emits __kmpc_* symbols with -fopenmp; link libomp to resolve them
find_package(OpenMP REQUIRED)
find_library(OMP_LIB omp PATHS /usr/lib/llvm-14/lib /usr/lib/x86_64-linux-gnu)

find_package(Eigen3 REQUIRED)
find_package(Ceres REQUIRED)
find_package(OpenCV 5 REQUIRED)
find_package(apriltag REQUIRED)
find_package(PCL REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(GTest REQUIRED)
find_package(rerun_sdk REQUIRED)

set(DEPS
    yaml-cpp::yaml-cpp
    rerun_sdk
    Eigen3::Eigen
    ${OpenCV_LIBS}
    apriltag::apriltag
    ethz_apriltag
    Ceres::ceres
    ${PCL_LIBRARIES}
    ${OMP_LIB})

###############################################################################
# BUILD LIBRARY
###############################################################################

link_directories(${CMAKE_PREFIX_PATH}/lib)
include_directories(lib)
add_library(
  ${PROJECT_NAME}
  STATIC
  # calib
  lib/calib/aprilgrid/AprilGrid.cpp
  lib/calib/aprilgrid/AprilGridConfig.cpp
  lib/calib/aprilgrid/AprilGridDetector.cpp
  lib/calib/CalibCamera.cpp
  lib/calib/CalibCameraImu.cpp
  lib/calib/CalibCameraLidar.cpp
  lib/calib/CalibCameraLidarDirect.cpp
  lib/calib/CalibInit.cpp
  lib/calib/CalibProblem.cpp
  lib/calib/CalibTarget.cpp
  lib/calib/CalibTargetChain.cpp
  lib/calib/CalibTargetConfig.cpp
  lib/calib/CalibTargetGeometry.cpp
  lib/calib/CameraChain.cpp
  lib/calib/charuco/Charuco.cpp
  lib/calib/charuco/CharucoConfig.cpp
  lib/calib/charuco/CharucoDetector.cpp
  lib/calib/checkerboard/Checkerboard.cpp
  lib/calib/checkerboard/CheckerboardConfig.cpp
  lib/calib/checkerboard/CheckerboardDetector.cpp
  lib/calib/CalibTargetDetector.cpp
  lib/calib/LissajousTrajectory.cpp
  lib/calib/SolvePnp.cpp
  # camera
  lib/camera/BrownConrady4.cpp
  lib/camera/BrownConrady5.cpp
  lib/camera/CameraGeometry.cpp
  lib/camera/CameraModel.cpp
  lib/camera/DoubleSphere.cpp
  lib/camera/EUCM.cpp
  lib/camera/KannalaBrandt4.cpp
  lib/camera/KannalaBrandt5.cpp
  lib/camera/Mei4.cpp
  lib/camera/Mei5.cpp
  lib/camera/Pinhole.cpp
  lib/camera/UCM.cpp
  # factors
  lib/factors/BetweenFactor.cpp
  lib/factors/CalibCameraFactor.cpp
  lib/factors/CalibCameraImuFactor.cpp
  lib/factors/CameraFactor.cpp
  lib/factors/Factor.cpp
  lib/factors/GnssFactor.cpp
  lib/factors/ImuFactor.cpp
  lib/factors/LidarPlaneFactor.cpp
  lib/factors/MarginalizationFactor.cpp
  lib/factors/ParamBlock.cpp
  # ceres
  lib/ceres/CeresBlock.cpp
  lib/ceres/CeresCovariance.cpp
  lib/ceres/CeresFactor.cpp
  lib/ceres/PoseManifold.cpp
  lib/ceres/SolverSummary.cpp
  lib/ceres/TiltManifold.cpp
  # core
  lib/core/Algebra.cpp
  lib/core/Colormap.cpp
  lib/core/Data.cpp
  lib/core/Filesystem.cpp
  lib/core/Geometry.cpp
  lib/core/Interpolation.cpp
  lib/core/LinearAlgebra.cpp
  lib/core/Logger.cpp
  lib/core/NelderMead.cpp
  lib/core/OpenCv.cpp
  lib/core/Plane.cpp
  lib/core/SE3.cpp
  lib/core/SO3.cpp
  lib/core/Statistics.cpp
  lib/core/Status.cpp
  lib/core/Time.cpp
  lib/core/Transform.cpp
  lib/core/TransformChain.cpp
  lib/core/YamlConfig.cpp
  # cv
  lib/cv/FeatureGrid.cpp
  lib/cv/GridDetector.cpp
  lib/cv/Ransac.cpp
  lib/cv/Swf.cpp
  lib/cv/FeatureTrack.cpp
  lib/cv/FeatureTracker.cpp
  # dataset
  lib/dataset/Euroc.cpp
  lib/dataset/Kitti.cpp
  # imu
  lib/imu/ImuBuffer.cpp
  lib/imu/ImuGeometry.cpp
  lib/imu/ImuPreintegrate.cpp
  # lidar
  lib/lidar/LidarGeometry.cpp
  lib/lidar/LidarScan.cpp
  lib/lidar/LidarTarget.cpp
  # sim
  lib/sim/SimPoseSampling.cpp
  lib/sim/SimRenderer.cpp
  lib/sim/SimCamera.cpp
  lib/sim/SimCalib.cpp
  lib/sim/SimCircle.cpp
  lib/sim/SimImu.cpp
  lib/sim/SimTarget.cpp
  # lib/sim/SimVio.cpp
  # timeline
  lib/timeline/CalibTargetEvent.cpp
  lib/timeline/CameraEvent.cpp
  lib/timeline/ImuEvent.cpp
  lib/timeline/LidarEvent.cpp
  lib/timeline/Timeline.cpp
  lib/timeline/TimelineEvent.cpp
)
target_link_libraries(${PROJECT_NAME} ${DEPS} OpenMP::OpenMP_CXX)

# Parse the heavy third party headers once for the whole library. Only the
# OpenCV headers the library includes, the precompiled header is included in
# every source and would hide a missing include of the others. A build with
# -DCMAKE_DISABLE_PRECOMPILE_HEADERS=ON checks that every file includes what
# it uses.
target_precompile_headers(
  ${PROJECT_NAME}
  PRIVATE
  <Eigen/Core>
  <Eigen/Dense>
  <Eigen/Geometry>
  <ceres/ceres.h>
  <opencv2/core.hpp>
  <opencv2/core/eigen.hpp>
  <opencv2/features.hpp>
  <opencv2/geometry.hpp>
  <opencv2/highgui.hpp>
  <opencv2/imgcodecs.hpp>
  <opencv2/imgproc.hpp>
  <opencv2/objdetect.hpp>
  <opencv2/video/tracking.hpp>
  <yaml-cpp/yaml.h>)

###############################################################################
# BUILD UNIT-TESTS
###############################################################################

set(TEST_DEPS GTest::gtest_main ${PROJECT_NAME} ${DEPS})
set(TEST_DATA ${CMAKE_CURRENT_LIST_DIR}/tests/test_data)

add_executable(unittests
  # calib
  tests/calib/TestAprilGrid.cpp
  tests/calib/TestAprilGridDetector.cpp
  tests/calib/TestCalibCamera.cpp
  tests/calib/TestCalibCameraImu.cpp
  tests/calib/TestCalibCameraImuRollingShutter.cpp
  tests/calib/TestCalibCameraLidar.cpp
  tests/calib/TestCalibCameraLidarDirect.cpp
  tests/calib/TestCalibInit.cpp
  tests/calib/TestCalibProblem.cpp
  tests/calib/TestCameraChain.cpp
  tests/calib/TestCharuco.cpp
  tests/calib/TestCheckerboard.cpp
  tests/calib/TestCornerRefinement.cpp
  tests/calib/TestLissajousTrajectory.cpp
  tests/calib/TestSolvePnp.cpp
  # camera
  tests/camera/TestBrownConrady4.cpp
  tests/camera/TestBrownConrady5.cpp
  tests/camera/TestCameraModel.cpp
  tests/camera/TestDoubleSphere.cpp
  tests/camera/TestEUCM.cpp
  tests/camera/TestKannalaBrandt4.cpp
  tests/camera/TestKannalaBrandt5.cpp
  tests/camera/TestMei4.cpp
  tests/camera/TestMei5.cpp
  tests/camera/TestPinhole.cpp
  tests/camera/TestUCM.cpp
  # cv
  tests/cv/TestFeatureGrid.cpp
  tests/cv/TestGridDetector.cpp
  tests/cv/TestSwf.cpp
  # dataset
  tests/dataset/TestEuroc.cpp
  tests/dataset/TestKitti.cpp
  # imu
  tests/imu/TestImuBuffer.cpp
  tests/imu/TestImuPreintegrate.cpp
  # lidar
  tests/lidar/TestLidarGeometry.cpp
  tests/lidar/TestLidarScan.cpp
  tests/lidar/TestLidarTarget.cpp
  # factors
  tests/factors/TestBetweenFactor.cpp
  tests/factors/TestCalibCameraFactor.cpp
  tests/factors/TestCalibCameraImuFactor.cpp
  tests/factors/TestCameraFactor.cpp
  tests/factors/TestGnssFactor.cpp
  tests/factors/TestImuFactor.cpp
  tests/factors/TestLidarPlaneFactor.cpp
  tests/factors/TestMarginalizationFactor.cpp
  tests/factors/TestParamBlock.cpp
  # ceres
  tests/ceres/TestCeresBlock.cpp
  tests/ceres/TestCeresCovariance.cpp
  tests/ceres/TestCeresFactor.cpp
  tests/ceres/TestPoseManifold.cpp
  tests/ceres/TestSolverSummary.cpp
  tests/ceres/TestTiltManifold.cpp
  # core
  tests/core/TestAlgebra.cpp
  tests/core/TestColormap.cpp
  tests/core/TestData.cpp
  tests/core/TestFilesystem.cpp
  tests/core/TestGeometry.cpp
  tests/core/TestInterpolation.cpp
  tests/core/TestLinearAlgebra.cpp
  tests/core/TestLogger.cpp
  tests/core/TestNelderMead.cpp
  tests/core/TestPlane.cpp
  tests/core/TestSE3.cpp
  tests/core/TestSO3.cpp
  tests/core/TestStatistics.cpp
  tests/core/TestStatus.cpp
  tests/core/TestTime.cpp
  tests/core/TestTransform.cpp
  tests/core/TestTransformChain.cpp
  tests/core/TestYamlConfig.cpp
  # sim
  tests/sim/TestSimPoseSampling.cpp
  tests/sim/TestSimCamera.cpp
  tests/sim/TestSimCalib.cpp
  tests/sim/TestSimCircle.cpp
  tests/sim/TestSimImu.cpp
  tests/sim/TestSimVio.cpp
  # timeline
  tests/timeline/TestTimeline.cpp
)
add_compile_definitions(unittests PRIVATE TEST_DATA="${TEST_DATA}")
target_link_libraries(unittests ${TEST_DEPS})

###############################################################################
# BUILD EXPERIMENTS
###############################################################################

# Detector experiment
add_executable(exp_detector exps/exp_detector/ExpDetector.cpp)
target_link_libraries(exp_detector ${PROJECT_NAME} ${DEPS})

# Camera calibration experiment
add_executable(exp_calib_camera exps/exp_calib_camera/ExpCalibCamera.cpp)
target_link_libraries(exp_calib_camera ${PROJECT_NAME} ${DEPS})

# Camera-IMU calibration benchmark
add_executable(exp_calib_camera_imu exps/exp_calib_camera_imu/ExpCalibCameraImu.cpp)
target_link_libraries(exp_calib_camera_imu ${PROJECT_NAME} ${DEPS})

# SolvePnp experiment, OpenCV against Ceres and Eigen
add_executable(exp_solve_pnp exps/exp_solve_pnp/exp_solve_pnp.cpp)
target_link_libraries(exp_solve_pnp ${PROJECT_NAME} ${DEPS})

# Camera-LiDAR calibration on real data
add_executable(exp_calib_camera_lidar exps/exp_calib_camera_lidar/ExpCalibCameraLidar.cpp)
target_link_libraries(exp_calib_camera_lidar ${PROJECT_NAME} ${DEPS})

# Camera-LiDAR calibration without a target, on real data
add_executable(exp_calib_camera_lidar_direct exps/exp_calib_camera_lidar_direct/ExpCalibCameraLidarDirect.cpp)
target_link_libraries(exp_calib_camera_lidar_direct ${PROJECT_NAME} ${DEPS})

###############################################################################
# BUILD TOOLS
###############################################################################

# Detect the calibration targets in a dataset
add_executable(detect_targets tools/detect_targets/DetectTargets.cpp)
target_link_libraries(detect_targets ${PROJECT_NAME} ${DEPS})
