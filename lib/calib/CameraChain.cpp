#include "CameraChain.hpp"

#include <set>

#include "../core/DataType.hpp"

#include "SolvePnp.hpp"

namespace cartesian {

CameraChain::CameraChain(const std::map<int, CameraGeometry::Ptr> &camera_geoms,
                         const std::map<int, CalibTarget::Data> &camera_data) {
  using CameraData = std::map<int, CalibTarget::Data>;

  // Lambda function - Get all camera timestamps
  auto get_timestamps = [](const CameraData &camera_data) {
    std::set<timestamp_t> timestamps;
    for (const auto &[_, camera_data] : camera_data) {
      for (const auto &[ts, _] : camera_data) {
        timestamps.insert(ts);
      }
    }
    return timestamps;
  };

  // Lamda function - Form (target, camera ids) map
  auto get_data = [](const timestamp_t ts, const CameraData &camera_data) {
    std::map<int, std::vector<int>> data;
    for (const auto &[camera_id, camera_data] : camera_data) {
      if (camera_data.count(ts) == 0) {
        continue;
      }
      for (const auto &[target_id, target] : camera_data.at(ts)) {
        if (target->get_num_detected() > 5) {
          data[target_id].push_back(camera_id);
        }
      }
    }
    return data;
  };

  // Form camera-camera extrinsic adjacency matrix
  // Note: From the common observations estimate camera-camera extrinsics. Here
  // we loop through different calibration targets observed by different
  // cameras and form the adjacency matrix.
  for (const auto ts : get_timestamps(camera_data)) {
    for (auto &[target_id, camera_ids] : get_data(ts, camera_data)) {
      // Skip if target was observed by fewer than 2 cameras
      if (camera_ids.size() < 2) {
        continue;
      }

      // Get calibration targets
      std::map<int, CalibTarget::Ptr> targets;
      for (auto camera_id : camera_ids) {
        const auto &camera_targets = camera_data.at(camera_id);
        targets[camera_id] = camera_targets.at(ts).at(target_id);
      }

      // Estimate relative pose T_CiT
      const int index_i = camera_ids[0];
      const auto &target_i = targets[index_i];
      const auto camera_i = camera_geoms.at(index_i);
      Mat4 T_CiT;
      if (SolvePnp::estimate(camera_i, target_i, T_CiT) != 0) {
        continue;
      }

      // Estimate relative pose T_CjT
      for (size_t j = 1; j < camera_ids.size(); j++) {
        const int index_j = camera_ids[j];
        const auto &target_j = targets[index_j];
        const auto camera_j = camera_geoms.at(index_j);

        // Solvepnp T_CjT
        Mat4 T_CjT;
        if (SolvePnp::estimate(camera_j, target_j, T_CjT) != 0) {
          continue;
        }

        // Insert into adjacency list
        insert(index_i, index_j, T_CiT * T_CjT.inverse());
      }
    }
  }
}

} // namespace cartesian
