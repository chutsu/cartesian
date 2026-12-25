#pragma once
#include <random>
#include <vector>

#include <opencv2/core.hpp>

#include "../camera/CameraGeometry.hpp"
#include "../core/DataType.hpp"

namespace cartesian {

/**
 * Renders a planar target texture as seen by a camera
 *
 *     const SimRenderer renderer{SimRenderer::RenderParams{}, camera};
 *     std::mt19937 gen{42};
 *     const cv::Mat texture = target.render(0.1, 1000.0); // Margin [m], ppm
 *     const cv::Mat image = renderer.render(texture, T_TC, gen);
 */
struct SimRenderer {
  struct RenderParams {
    int supersample = 2;      // Anti-aliasing
    double margin = 0.1;      // White margin around board [m]
    double blur_sigma = 0.8;  // Gaussian blur [px]
    double noise_sigma = 2.0; // Gaussian noise [intensity levels]
    double ppm = 1000.0;      // Texture resolution [pixels per meter]
  };

  RenderParams params;
  Vec2i resolution;
  std::vector<Vec3> rays; // Unit ray of every (super sampled) pixel
  int rays_w = 0;
  int rays_h = 0;

  SimRenderer(const RenderParams &params, const CameraGeometry &camera);

  cv::Mat render(const cv::Mat &texture,
                 const Mat4 &T_TC,
                 std::mt19937 &gen) const;
};

} // namespace cartesian
