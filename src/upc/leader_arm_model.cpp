#include "rby1-sdk/upc/leader_arm_model.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <optional>
#include <regex>
#include <stdexcept>

namespace {

using rb::upc::LeaderArmModelSelection;

// Table-driven rule set (open/closed): shipping the YPR leader arm with another robot version is one new row, not a
// new branch. Exact (major, minor) rows instead of a range (">= 1.3") so a future version never picks a leader arm
// silently. The rows hold for every robot model (A, M, UB): the leader arm follows the robot version, not the model.
struct LeaderArmModelRule {
  int major;
  int minor;
  std::string_view leader_arm_model;
};

const std::array kLeaderArmModelRules{
    LeaderArmModelRule{1, 3, rb::upc::kLeaderArmYprModelName},
    LeaderArmModelRule{1, 4, rb::upc::kLeaderArmYprModelName},
};

// Names the core reports in RobotInfo::robot_model_name (y1_model::*::kModelName).
constexpr std::array<std::string_view, 3> kKnownRobotModelNames{"A", "M", "UB"};

struct RobotModelVersion {
  int major;
  int minor;
};

std::string_view Trim(std::string_view v) {
  const auto is_space = [](char c) { return std::isspace(static_cast<unsigned char>(c)) != 0; };
  while (!v.empty() && is_space(v.front())) {
    v.remove_prefix(1);
  }
  while (!v.empty() && is_space(v.back())) {
    v.remove_suffix(1);
  }
  return v;
}

std::string ToUpper(std::string_view v) {
  std::string out(v);
  std::transform(out.begin(), out.end(), out.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  return out;
}

std::string ToLower(std::string_view v) {
  std::string out(v);
  std::transform(out.begin(), out.end(), out.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return out;
}

std::optional<int> ParseInt(const std::string& digits) {
  int value = 0;
  const auto [end, ec] = std::from_chars(digits.data(), digits.data() + digits.size(), value);
  if (ec != std::errc() || end != digits.data() + digits.size()) {
    return std::nullopt;  // out of range
  }
  return value;
}

// The core sends "v" + ROBOT_MODEL_VERSION in lower case ("v1.3"); the web backend and older tools pass "1.3" or
// upper case. Numbers are compared as integers so "v1.03" and "v1.3.0" mean v1.3.
std::optional<RobotModelVersion> ParseRobotModelVersion(std::string_view raw) {
  static const std::regex kVersionPattern(R"(^v?(\d+)\.(\d+)(\.\d+)?([-+].*)?$)");
  const std::string version = ToLower(Trim(raw));
  std::smatch match;
  if (!std::regex_match(version, match, kVersionPattern)) {
    return std::nullopt;
  }
  const auto major = ParseInt(match[1].str());
  const auto minor = ParseInt(match[2].str());
  if (!major || !minor) {
    return std::nullopt;
  }
  return RobotModelVersion{*major, *minor};
}

LeaderArmModelSelection Fallback(std::string reason) {
  return {rb::upc::kLeaderArmModelName, std::move(reason), true};
}

}  // namespace

namespace rb::upc {

LeaderArmModelSelection ResolveLeaderArmModel(std::string_view robot_model_name,
                                              std::string_view robot_model_version) {
  const std::string name = ToUpper(Trim(robot_model_name));
  if (std::find(kKnownRobotModelNames.begin(), kKnownRobotModelNames.end(), name) == kKnownRobotModelNames.end()) {
    return Fallback("auto: unknown robot model name '" + std::string(robot_model_name) + "'");
  }

  if (Trim(robot_model_version).empty()) {
    // Cores older than the robot_model_version field (2025-06) send an empty string.
    return Fallback("auto: robot reports no model version");
  }
  const auto version = ParseRobotModelVersion(robot_model_version);
  if (!version) {
    return Fallback("auto: malformed robot model version '" + std::string(robot_model_version) + "'");
  }

  const std::string label = name + " v" + std::to_string(version->major) + "." + std::to_string(version->minor);
  for (const auto& rule : kLeaderArmModelRules) {
    if (rule.major == version->major && rule.minor == version->minor) {
      return {std::string(rule.leader_arm_model), "auto: " + label, false};
    }
  }

  // A core built without ROBOT_MODEL_VERSION reports "v1.0" (core-deploy and sim images do by default), so on M it
  // may be a v1.3/v1.4 robot. A and UB v1.0 stay quiet: no v1.3/v1.4 core exists for them yet, and UB always reports
  // v1.0, so a warning there would fire on every healthy robot.
  if (name == "M" && version->major == 1 && version->minor == 0) {
    return Fallback("auto: " + label + " may be an unversioned build");
  }

  return {kLeaderArmModelName, "auto: " + label, false};
}

LeaderArmModelSelection ResolveLeaderArmModel(const RobotInfo& robot_info) {
  return ResolveLeaderArmModel(robot_info.robot_model_name, robot_info.robot_model_version);
}

LeaderArmModelSelection SelectLeaderArmModel(std::string_view requested, const RobotInfo* robot_info) {
  // An explicit model wins on any robot: a leader arm can be swapped or lent, and only the user knows that.
  if (requested == kLeaderArmModelName || requested == kLeaderArmYprModelName) {
    return {std::string(requested), "explicit", false};
  }
  if (requested != kLeaderArmModelAuto) {
    throw std::invalid_argument("Unknown leader arm model '" + std::string(requested) + "' (expected '" +
                                kLeaderArmModelAuto + "', '" + kLeaderArmModelName + "' or '" +
                                kLeaderArmYprModelName + "')");
  }
  if (robot_info == nullptr) {
    return Fallback("auto: no robot info");
  }
  return ResolveLeaderArmModel(*robot_info);
}

std::vector<std::string> GetLeaderArmModelNames() {
  return {kLeaderArmModelName, kLeaderArmYprModelName};
}

}  // namespace rb::upc
