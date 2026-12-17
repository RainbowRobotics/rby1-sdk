#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "rby1-sdk/export.h"
#include "rby1-sdk/robot_info.h"

namespace rb::upc {

/// @brief Folder under models/ of the original leader arm wrist.
const char* const kLeaderArmModelName = "leader_arm";

/// @brief Folder under models/ of the leader arm with the YPR wrist (parallelogram <mimic> joints).
const char* const kLeaderArmYprModelName = "leader_arm_ypr";

/// @brief Requested model that lets the robot-reported model and version decide.
const char* const kLeaderArmModelAuto = "auto";

/// @brief Leader arm model chosen for a robot, with the reason so callers can log it.
///
/// The resolver never prints: the caller owns the output channel (stderr in C++, logging in Python).
struct RBY1_SDK_API LeaderArmModelSelection {
  /// Folder name under models/, e.g. "leader_arm_ypr"; the URDF is <models>/<model>/model.urdf.
  std::string model;

  /// Why this model was chosen, e.g. "explicit", "auto: M v1.3", "auto: no robot info".
  std::string reason;

  /// True when "auto" could not decide from the robot and fell back to kLeaderArmModelName.
  bool fallback{false};
};

/// @brief Maps a robot-reported model and version to the leader arm model it ships with.
///
/// Rules (matching is case-insensitive and ignores surrounding whitespace):
/// - The name must be A, M or UB.
/// - The version must match ^v?(\d+)\.(\d+)(\.\d+)?([-+].*)?$ and is compared as integers ("V1.03" == "v1.3").
/// - Version v1.3 or v1.4 of any robot model (A, M, UB) -> kLeaderArmYprModelName; every other valid pair ->
///   kLeaderArmModelName.
/// - Falls back to kLeaderArmModelName (fallback = true) for an unknown name, an empty or malformed version, and
///   M v1.0, which a core built without a model version also reports.
///
/// Allocates; call it when connecting, never in a control loop.
RBY1_SDK_API LeaderArmModelSelection ResolveLeaderArmModel(std::string_view robot_model_name,
                                                           std::string_view robot_model_version);

/// @brief Same as ResolveLeaderArmModel(robot_info.robot_model_name, robot_info.robot_model_version).
RBY1_SDK_API LeaderArmModelSelection ResolveLeaderArmModel(const RobotInfo& robot_info);

/// @brief Applies the selection priority: explicit known model > "auto" with robot info > original model.
///
/// @param requested kLeaderArmModelName, kLeaderArmYprModelName or kLeaderArmModelAuto. An explicit model is
///                  returned as is (reason "explicit") on any robot and does not need robot_info.
/// @param robot_info Robot information for "auto"; nullptr makes "auto" fall back to kLeaderArmModelName.
/// @throws std::invalid_argument if requested is none of the names above.
RBY1_SDK_API LeaderArmModelSelection SelectLeaderArmModel(std::string_view requested, const RobotInfo* robot_info);

/// @brief Leader arm model folder names, in a stable order: {kLeaderArmModelName, kLeaderArmYprModelName}.
RBY1_SDK_API std::vector<std::string> GetLeaderArmModelNames();

}  // namespace rb::upc
