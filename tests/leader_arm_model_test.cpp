// Checks the leader arm model resolver (robot model/version -> models/<folder>) through the public API only.

#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "rby1-sdk/upc/leader_arm_model.h"

using namespace rb;

namespace {

int g_failures = 0;

#define EXPECT(cond, msg)                                                             \
  do {                                                                                \
    if (!(cond)) {                                                                    \
      ++g_failures;                                                                   \
      std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << " " << msg << std::endl; \
    }                                                                                 \
  } while (0)

struct ResolveCase {
  std::string name;
  std::string version;
  std::string model;
  bool fallback;
  std::string reason;
};

void TestResolveTable() {
  const std::string ypr = upc::kLeaderArmYprModelName;
  const std::string legacy = upc::kLeaderArmModelName;
  const std::vector<ResolveCase> cases{
      // YPR leader arm ships with every v1.3 / v1.4 robot; normalisation must not lose them.
      {"M", "v1.3", ypr, false, "auto: M v1.3"},
      {"m", "1.3", ypr, false, "auto: M v1.3"},
      {"M", "V1.4", ypr, false, "auto: M v1.4"},
      {" M ", " v1.3 ", ypr, false, "auto: M v1.3"},
      {"M", "v1.3.0", ypr, false, "auto: M v1.3"},
      {"M", "V1.03", ypr, false, "auto: M v1.3"},
      {"M", "v1.3-rc1", ypr, false, "auto: M v1.3"},
      {"M", "1.4+build5", ypr, false, "auto: M v1.4"},
      // The rule follows the version, not the model: A and UB v1.3 / v1.4 get the YPR leader arm too.
      {"A", "v1.3", ypr, false, "auto: A v1.3"},
      {"a", "1.4", ypr, false, "auto: A v1.4"},
      {"UB", "v1.4", ypr, false, "auto: UB v1.4"},
      {"ub", "v1.3", ypr, false, "auto: UB v1.3"},
      // Everything else that is well formed gets the original leader arm, quietly.
      {"M", "v1.2", legacy, false, "auto: M v1.2"},
      {"M", "v1.1", legacy, false, "auto: M v1.1"},
      {"M", "v1.5", legacy, false, "auto: M v1.5"},
      {"M", "v2.3", legacy, false, "auto: M v2.3"},
      {"A", "v1.0", legacy, false, "auto: A v1.0"},
      {"A", "v1.2", legacy, false, "auto: A v1.2"},
      {"UB", "v1.5", legacy, false, "auto: UB v1.5"},
      {"UB", "v1.0", legacy, false, "auto: UB v1.0"},
      // Fallbacks: auto cannot decide.
      {"M", "v1.0", legacy, true, "auto: M v1.0 may be an unversioned build"},
      {"M", "1.0", legacy, true, "auto: M v1.0 may be an unversioned build"},
      {"M", "", legacy, true, "auto: robot reports no model version"},
      {"M", "   ", legacy, true, "auto: robot reports no model version"},
      {"M", "vv1.3", legacy, true, "auto: malformed robot model version 'vv1.3'"},
      {"M", "abc", legacy, true, "auto: malformed robot model version 'abc'"},
      {"M", "1", legacy, true, "auto: malformed robot model version '1'"},
      {"M", "v1.3x", legacy, true, "auto: malformed robot model version 'v1.3x'"},
      {"M", "v99999999999.3", legacy, true, "auto: malformed robot model version 'v99999999999.3'"},
      {"X", "v1.3", legacy, true, "auto: unknown robot model name 'X'"},
      {"rby1m", "v1.3", legacy, true, "auto: unknown robot model name 'rby1m'"},
      {"", "v1.3", legacy, true, "auto: unknown robot model name ''"},
  };

  for (const auto& c : cases) {
    const auto s = upc::ResolveLeaderArmModel(c.name, c.version);
    const std::string label = "('" + c.name + "', '" + c.version + "')";
    EXPECT(s.model == c.model, label << ": model " << s.model << ", expected " << c.model);
    EXPECT(s.fallback == c.fallback, label << ": fallback " << s.fallback << ", expected " << c.fallback);
    EXPECT(s.reason == c.reason, label << ": reason '" << s.reason << "', expected '" << c.reason << "'");
  }
}

void TestResolveFromRobotInfo() {
  RobotInfo info;
  info.robot_model_name = "M";
  info.robot_model_version = "v1.3";
  const auto s = upc::ResolveLeaderArmModel(info);
  EXPECT(s.model == upc::kLeaderArmYprModelName && !s.fallback, "RobotInfo M v1.3: " << s.model);
}

void TestSelectPriority() {
  RobotInfo a_v10;
  a_v10.robot_model_name = "A";
  a_v10.robot_model_version = "v1.0";
  RobotInfo m_v13;
  m_v13.robot_model_name = "M";
  m_v13.robot_model_version = "v1.3";

  // Explicit beats the table on any robot, Model A included (a YPR leader arm may be fitted by hand).
  auto s = upc::SelectLeaderArmModel(upc::kLeaderArmYprModelName, &a_v10);
  EXPECT(s.model == upc::kLeaderArmYprModelName && !s.fallback && s.reason == "explicit",
         "explicit ypr on A v1.0: " << s.model << " / " << s.reason);
  s = upc::SelectLeaderArmModel(upc::kLeaderArmModelName, &m_v13);
  EXPECT(s.model == upc::kLeaderArmModelName && !s.fallback && s.reason == "explicit",
         "explicit leader_arm on M v1.3: " << s.model << " / " << s.reason);
  // Explicit needs no robot info.
  s = upc::SelectLeaderArmModel(upc::kLeaderArmYprModelName, nullptr);
  EXPECT(s.model == upc::kLeaderArmYprModelName && !s.fallback, "explicit ypr without info: " << s.model);

  s = upc::SelectLeaderArmModel(upc::kLeaderArmModelAuto, &m_v13);
  EXPECT(s.model == upc::kLeaderArmYprModelName && !s.fallback && s.reason == "auto: M v1.3",
         "auto on M v1.3: " << s.model << " / " << s.reason);
  s = upc::SelectLeaderArmModel(upc::kLeaderArmModelAuto, &a_v10);
  EXPECT(s.model == upc::kLeaderArmModelName && !s.fallback, "auto on A v1.0: " << s.model);
  s = upc::SelectLeaderArmModel(upc::kLeaderArmModelAuto, nullptr);
  EXPECT(s.model == upc::kLeaderArmModelName && s.fallback && s.reason == "auto: no robot info",
         "auto without info: " << s.model << " / " << s.reason);

  for (const std::string bad : {"foo", "", "AUTO", "leader_arm_YPR", " leader_arm"}) {
    bool threw = false;
    try {
      upc::SelectLeaderArmModel(bad, &m_v13);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    EXPECT(threw, "requested '" << bad << "' must throw std::invalid_argument");
  }
}

void TestModelNames() {
  const auto names = upc::GetLeaderArmModelNames();
  EXPECT((names == std::vector<std::string>{"leader_arm", "leader_arm_ypr"}), "model names");
}

}  // namespace

int main() {
  TestResolveTable();
  TestResolveFromRobotInfo();
  TestSelectPriority();
  TestModelNames();
  if (g_failures) {
    std::cerr << g_failures << " check(s) failed" << std::endl;
    return 1;
  }
  std::cout << "all checks passed" << std::endl;
  return 0;
}
