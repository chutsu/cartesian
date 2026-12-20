#include "CalibTargetChain.hpp"
#include "SolvePnp.hpp"

namespace cartesian {

CalibTargetChain::CalibTargetChain(
    const std::map<int, CameraGeometryPtr> &camera_geometries,
    const std::map<int, CalibTargetData> &camera_measurements) {
  // Lambda function - Get all camera timestamps
  auto get_timestamps =
      [](const std::map<int, CalibTargetData> &camera_measurements) {
        std::set<timestamp_t> timestamps;
        for (const auto &[_, camera_data] : camera_measurements) {
          for (const auto &[ts, _] : camera_data) {
            timestamps.insert(ts);
          }
        }
        return timestamps;
      };

  // Lamda function - Form (camera, targets) map
  auto get_data = [](const timestamp_t ts,
                     const std::map<int, CalibTargetData> &camera_measurements) {
    std::map<int, std::vector<CalibTargetPtr>> data;
    for (const auto &[camera_id, camera_data] : camera_measurements) {
      if (camera_data.count(ts) == 0) {
        continue;
      }
      for (const auto &[target_id, target] : camera_data.at(ts)) {
        if (target->get_num_detected() > 5) {
          data[camera_id].push_back(target);
        }
      }
    }
    return data;
  };

  // Form target-target extrinsic adjacency matrix
  // Note: From the common observations estimate target-target extrinsics. Here
  // we loop through different cameras observing different calibration targets
  // and form the adjacency matrix.
  for (const auto ts : get_timestamps(camera_measurements)) {
    for (auto &[camera_id, targets] : get_data(ts, camera_measurements)) {
      // Skip if camera has than 2 targets observed
      if (targets.size() < 2) {
        continue;
      }

      // Estimate relative pose T_CTi
      const auto camera = camera_geometries.at(camera_id);
      Mat4 T_CTi;
      Mat4 T_TiC;
      if (SolvePnp::estimate(camera, targets[0], T_CTi) != 0) {
        continue;
      }
      T_TiC = T_CTi.inverse();

      // Estimate relative pose T_CTj
      for (size_t j = 1; j < targets.size(); j++) {
        Mat4 T_CTj;
        if (SolvePnp::estimate(camera, targets[j], T_CTj) != 0) {
          continue;
        }

        // Insert into adjacency list
        const int target_i = targets[0]->target_id;
        const int target_j = targets[j]->target_id;
        insert(target_i, target_j, T_TiC * T_CTj);
      }
    }
  }
}

} // namespace cartesian
