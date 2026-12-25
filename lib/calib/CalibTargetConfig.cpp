#include "CalibTargetConfig.hpp"

#include "aprilgrid/AprilGridConfig.hpp"
#include "charuco/CharucoConfig.hpp"
#include "checkerboard/CheckerboardConfig.hpp"
#include "CalibTarget.hpp"
#include "CalibTargetDetector.hpp"

namespace cartesian {

StatusOr<CalibTargetConfig::Ptr>
CalibTargetConfig::parse(const YamlConfig &config,
                         const std::string &prefix,
                         const int target_id) {
  std::string target_type;
  const std::string type_key = prefix + ".target_type";
  RETURN_IF_ERROR(::cartesian::parse(config, type_key, target_type));

  CalibTargetConfig::Ptr target_config;
  if (target_type == "aprilgrid") {
    target_config = std::make_shared<AprilGridConfig>();
  } else if (target_type == "checkerboard") {
    target_config = std::make_shared<CheckerboardConfig>();
  } else if (target_type == "charuco") {
    target_config = std::make_shared<CharucoConfig>();
  } else {
    return STATUS_ERROR("Unsupported target type [%s], must be one of "
                        "[aprilgrid, checkerboard, charuco]!",
                        target_type.c_str());
  }

  target_config->target_id = target_id;
  RETURN_IF_ERROR(target_config->parse(config, prefix));
  const std::string key = "refine_corners." + target_type;
  auto &refine = target_config->refine_corners;
  RETURN_IF_ERROR(::cartesian::parse(config, key, refine, true));

  return target_config;
}

} // namespace cartesian
