#include <string>

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>

#include "cv/GridDetector.hpp"

namespace cartesian {

static cv::Mat load_image() {
  const std::string img_path = TEST_DATA "/core/test_image.jpg";
  const auto img = cv::imread(img_path, cv::IMREAD_GRAYSCALE);
  assert(!img.empty());
  return img;
}

/** Count the keypoints in the grid cell at (`row`, `col`) */
static int count_in_cell(const std::vector<cv::KeyPoint> &kps,
                         const cv::Mat &img,
                         const GridDetector &detector,
                         const int row,
                         const int col) {
  const int dx = std::ceil(float(img.cols) / detector.grid_cols);
  const int dy = std::ceil(float(img.rows) / detector.grid_rows);
  int count = 0;
  for (const auto &kp : kps) {
    count += (int(kp.pt.x) / dx == col && int(kp.pt.y) / dy == row);
  }
  return count;
}

/** The detectors the grid detector is tested with */
static std::vector<std::pair<std::string, cv::Ptr<cv::Feature2D>>> detectors() {
  std::vector<std::pair<std::string, cv::Ptr<cv::Feature2D>>> dets;
  dets.emplace_back("gftt", GridDetector::gftt());
  dets.emplace_back("fast", cv::FastFeatureDetector::create());
  dets.emplace_back("orb", cv::ORB::create(2000));
  return dets;
}

TEST(GridDetector, test) {
  const auto img = load_image();

  std::vector<cv::KeyPoint> kps_prev;
  std::vector<cv::KeyPoint> kps_new;
  GridDetector detector;
  detector.detect(img, kps_new, kps_prev);
  ASSERT_GT(kps_new.size(), 0u);
  ASSERT_LE(kps_new.size(), size_t(detector.max_keypoints));

  // const auto image_debug = detector.debug(image, kps_new, kps_prev);
  // cv::waitKey(0);
}

TEST(GridDetector, full_cell_is_skipped) {
  const auto img = load_image();

  for (const auto &[name, feature_detector] : detectors()) {
    SCOPED_TRACE(name);
    ASSERT_FALSE(feature_detector.empty());

    // Fill the first cell (row 0, col 0) with the keypoints of the previous
    // frame
    GridDetector detector{feature_detector};
    const int max_per_cell = detector.max_keypoints / 12;
    std::vector<cv::KeyPoint> kps_prev;
    for (int i = 0; i < max_per_cell; i++) {
      kps_prev.emplace_back(10.0f + 20.0f * i, 20.0f, 1.0f);
    }

    // The first cell is full so it gets no new keypoints, the others still do.
    // The cells after the full one used to read the count of the wrong cell
    std::vector<cv::KeyPoint> kps_new;
    detector.detect(img, kps_new, kps_prev);
    ASSERT_EQ(count_in_cell(kps_new, img, detector, 0, 0), 0);
    for (int row = 0; row < detector.grid_rows; row++) {
      for (int col = 0; col < detector.grid_cols; col++) {
        if (row != 0 || col != 0) {
          ASSERT_GT(count_in_cell(kps_new, img, detector, row, col), 0);
        }
      }
    }
  }
}

TEST(GridDetector, grid_size) {
  const auto img = load_image();

  // The keypoints per cell are limited for a grid other than the default, for
  // every detector, even if the detector has no limit of its own
  for (const auto &[name, feature_detector] : detectors()) {
    SCOPED_TRACE(name);
    GridDetector detector{feature_detector};
    detector.grid_rows = 2;
    detector.grid_cols = 2;
    std::vector<cv::KeyPoint> kps_new;
    detector.detect(img, kps_new);
    ASSERT_GT(kps_new.size(), 0u);
    for (int row = 0; row < 2; row++) {
      for (int col = 0; col < 2; col++) {
        const int count = count_in_cell(kps_new, img, detector, row, col);
        ASSERT_LE(count, detector.max_keypoints / 4);
      }
    }
  }
}

TEST(GridDetector, new_keypoints_are_replaced) {
  const auto img = load_image();

  GridDetector detector;
  std::vector<cv::KeyPoint> kps_new;
  detector.detect(img, kps_new);
  const auto num_keypoints = kps_new.size();
  detector.detect(img, kps_new);
  ASSERT_EQ(kps_new.size(), num_keypoints);
}

} // namespace cartesian
