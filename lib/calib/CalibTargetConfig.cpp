#include "CalibTargetConfig.hpp"

#include "../core/Macros.hpp"

#include "aprilgrid/AprilGridConfig.hpp"
#include "charuco/CharucoConfig.hpp"
#include "checkerboard/CheckerboardConfig.hpp"
#include "CalibTarget.hpp"
#include "CalibTargetDetector.hpp"

namespace cartesian {

CalibTargetConfig::Ptr CalibTargetConfig::parse(const config_t &config,
                                                const std::string &prefix,
                                                const int target_id) {
  std::string target_type;
  ::cartesian::parse(config, prefix + ".target_type", target_type);

  CalibTargetConfig::Ptr target_config;
  if (target_type == "aprilgrid") {
    target_config = std::make_shared<AprilGridConfig>();
  } else if (target_type == "checkerboard") {
    target_config = std::make_shared<CheckerboardConfig>();
  } else if (target_type == "charuco") {
    target_config = std::make_shared<CharucoConfig>();
  } else {
    FATAL("Unsupported target type [%s], must be one of [aprilgrid, "
          "checkerboard, charuco]!",
          target_type.c_str());
  }

  target_config->target_id = target_id;
  target_config->parse(config, prefix);
  const std::string key = "refine_corners." + target_type;
  ::cartesian::parse(config, key, target_config->refine_corners, true);

  return target_config;
}

} // namespace cartesian
