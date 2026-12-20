#!/bin/bash
set -e
TARGET="dev"
DEBUG="gdb -ex=run -ex=bt -ex=quit --args"
PROFILE_RECORD="perf record -g --call-graph=dwarf"
PROFILE_ANNOTATE="perf annotate --stdio > profile.txt"

run_gdb() {
  gdb \
    -ex=run \
    -ex=bt \
    -ex="set confirm off" \
    -ex=quit \
    --args "$1" "$2" "$3"
}

run_memcheck() {
  valgrind --leak-check=full $1 $2 $3
}

# CMD="./build/unittests"
# // calib
# CMD="./build/unittests --gtest_filter=AprilGrid.*"
# CMD="./build/unittests --gtest_filter=AprilGridDetector.*"
# CMD="./build/unittests --gtest_filter=CalibCamera.*"
# CMD="./build/unittests --gtest_filter=CalibCameraImu.*"
# CMD="./build/unittests --gtest_filter=CalibCameraLidar.*"
# CMD="./build/unittests --gtest_filter=CalibProblem.*"
# CMD="./build/unittests --gtest_filter=CameraChain.*"
# CMD="./build/unittests --gtest_filter=LissajousTrajectory.*"
# CMD="./build/unittests --gtest_filter=Swf.*"
# CMD="./build/unittests --gtest_filter=Swf.euroc_vio"
# CMD="./build/unittests --gtest_filter=Swf.euroc_vio_sliding_window"
CMD="SWF_DUMP=/tmp/swf_v101.csv ./build/unittests --gtest_filter=Swf.euroc_v1_01"
# // camera
# CMD="./build/unittests --gtest_filter=BrownConrady4.*"
# CMD="./build/unittests --gtest_filter=KannalaBrandt4.*"
# CMD="./build/unittests --gtest_filter=Pinhole.*"
# // dataset
# CMD="./build/unittests --gtest_filter=Euroc.*"
# CMD="${DEBUG} ./build/unittests --gtest_filter=Kitti.*"
# // imu
# CMD="./build/unittests --gtest_filter=ImuBuffer.*"
# // ceres
# CMD="./build/unittests --gtest_filter=CalibCameraFactor.*"
# CMD="./build/unittests --gtest_filter=CalibCameraImuFactor.*"
# CMD="./build/unittests --gtest_filter=ImuFactor.*"
# CMD="./build/unittests --gtest_filter=CameraFactor.*"
# // core
# CMD="./build/unittests --gtest_filter=Logger.*"
# CMD="./build/unittests --gtest_filter=Plane.*"
# // sim
# CMD="./build/unittests --gtest_filter=SimCalib.*"
# CMD="./build/unittests --gtest_filter=SimImu.*"
# CMD="./build/unittests --gtest_filter=SimVio.*"
# // timeline
# CMD="./build/unittests --gtest_filter=Timeline.*"

tmux send-keys -t ${TARGET} -R C-l C-m
tmux send-keys -t ${TARGET} -R "\
cd $HOME/code/cartesian \
  && time make release -j \
  && ${CMD}
" C-m C-m

# python3 scripts/make_aprilgrid.py
