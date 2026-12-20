#include "CalibTargetConfig.hpp"

#include "aprilgrid/AprilGridConfig.hpp"
#include "charuco/CharucoConfig.hpp"
#include "checkerboard/CheckerboardConfig.hpp"

namespace cartesian {

CalibTargetConfigPtr CalibTargetConfig::parse(const config_t &config,
                                              const std::string &prefix,
                                              const int target_id) {
  std::string target_type;
  ::cartesian::parse(config, prefix + ".target_type", target_type);

  CalibTargetConfigPtr target_config;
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
  ::cartesian::parse(config,
                     "refine_corners." + target_type,
                     target_config->refine_corners,
                     true);
  return target_config;
}

} // namespace cartesian
