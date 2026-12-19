// Checks models/leader_arm_ypr/model.urdf through the public API only.
//
// The SDK loader does not read <mimic>, so the model relies on in_model_type="fixed" on its passive parallelogram
// joints to load with 14 DOF. A CAD re-export without the attribute would load with 20 DOF and break
// rb::upc::LeaderArm, so the attribute, the DOF and the gravity error of the weld are all checked here.
//
// Gravity reference: the same URDF with the passive joints as revolute DOF, set to their <mimic> angles. Its gravity,
// mapped to the actuated joints with the mimic Jacobian (tau_a = tau_actuated + sum_k multiplier_k * tau_passive_k),
// is the exact closed-chain gravity.

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <random>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

#include "rby1-sdk/dynamics/robot.h"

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

constexpr int kLeaderArmDof = 14;
constexpr int kPassiveJointCount = 6;
// Measured 12.54 mN m (wrist pitch) over the joint limits; README.md states "below 13 mN m".
constexpr double kMaxGravityError = 0.013;  // N m

struct MimicJoint {
  std::string name;
  std::string master;
  double multiplier;
  double offset;
  bool fixed_in_model;
};

std::string ReadFile(const std::string& path) {
  std::ifstream in(path);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

// Returns the joints that have <mimic>. When passive_type is not empty, also rewrites their in_model_type to it.
std::vector<MimicJoint> MimicJoints(const std::string& urdf, const std::string& passive_type = "",
                                    std::string* rewritten = nullptr) {
  static const std::regex joint_re(R"re(<joint\s+name="([^"]+)"([^>]*)>([\s\S]*?)</joint>)re");
  static const std::regex mimic_re(
      R"re(<mimic\s+joint="([^"]+)"(?:\s+multiplier="([^"]+)")?(?:\s+offset="([^"]+)")?)re");
  static const std::regex in_model_type_re(R"re(\s+in_model_type="([^"]*)")re");
  std::vector<MimicJoint> mimics;
  std::string out;
  std::size_t last = 0;
  for (auto it = std::sregex_iterator(urdf.begin(), urdf.end(), joint_re); it != std::sregex_iterator(); ++it) {
    const auto& m = *it;
    const std::string attributes = m[2].str();
    const std::string body = m[3].str();
    out += urdf.substr(last, m.position(0) - last);
    last = m.position(0) + m.length(0);
    std::smatch mm;
    if (!std::regex_search(body, mm, mimic_re)) {
      out += m[0].str();
      continue;
    }
    std::smatch tm;
    const bool has_type = std::regex_search(attributes, tm, in_model_type_re);
    mimics.push_back({m[1].str(), mm[1].str(), mm[2].matched ? std::stod(mm[2].str()) : 1.,
                      mm[3].matched ? std::stod(mm[3].str()) : 0., has_type && tm[1].str() == "fixed"});
    out += "<joint name=\"" + m[1].str() + "\"" + std::regex_replace(attributes, in_model_type_re, "") +
           " in_model_type=\"" + passive_type + "\">" + body + "</joint>";
  }
  if (rewritten) {
    *rewritten = out + urdf.substr(last);
  }
  return mimics;
}

struct Model {
  std::shared_ptr<dyn::Robot<-1>> robot;
  std::shared_ptr<dyn::State<-1>> state;
};

Model Make(const std::string& urdf, const std::vector<std::string>& joint_names) {
  Model model;
  model.robot = std::make_shared<dyn::Robot<-1>>(dyn::LoadRobotFromURDFData(urdf, "Base"));
  model.state = model.robot->MakeState(
      model.robot->GetLinkNames(), joint_names.empty() ? model.robot->GetJointNames() : joint_names);
  model.state->SetGravity({0, 0, 0, 0, 0, -9.81});
  return model;
}

Eigen::VectorXd Gravity(Model& model, const Eigen::VectorXd& q) {
  model.state->SetQ(q);
  model.robot->ComputeForwardKinematics(model.state);
  return model.robot->ComputeGravityTerm(model.state);
}

void CheckYprModel() {
  const std::string urdf = ReadFile(MODELS_PATH "/leader_arm_ypr/model.urdf");
  EXPECT(!urdf.empty(), "cannot read " MODELS_PATH "/leader_arm_ypr/model.urdf");
  if (urdf.empty()) {
    return;
  }

  std::string closed_chain_urdf;
  const auto mimics = MimicJoints(urdf, "revolute", &closed_chain_urdf);
  EXPECT((int)mimics.size() == kPassiveJointCount, mimics.size() << " <mimic> joints, expected " << kPassiveJointCount);
  for (const auto& m : mimics) {
    EXPECT(m.fixed_in_model, m.name << " has <mimic> but not in_model_type=\"fixed\": rby1-sdk would load it as a DOF");
  }

  Model model = Make(urdf, {});
  EXPECT(model.robot->GetDOF() == kLeaderArmDof, "DOF " << model.robot->GetDOF() << " != " << kLeaderArmDof);
  if (model.robot->GetDOF() != kLeaderArmDof) {
    return;
  }
  const auto actuated = model.robot->GetJointNames();
  std::map<std::string, int> actuated_index;
  for (int i = 0; i < (int)actuated.size(); ++i) {
    actuated_index[actuated[i]] = i;
  }
  for (const auto& m : mimics) {
    EXPECT(!actuated_index.count(m.name), "passive joint " << m.name << " is a DOF");
    EXPECT(actuated_index.count(m.master), "master joint " << m.master << " of " << m.name << " is not a DOF");
    if (!actuated_index.count(m.master)) {
      return;
    }
  }

  std::vector<std::string> closed_chain_names = actuated;
  for (const auto& m : mimics) {
    closed_chain_names.push_back(m.name);
  }
  Model closed_chain = Make(closed_chain_urdf, closed_chain_names);
  EXPECT(closed_chain.robot->GetDOF() == kLeaderArmDof + kPassiveJointCount, "closed-chain reference DOF");
  if (closed_chain.robot->GetDOF() != kLeaderArmDof + kPassiveJointCount) {
    return;
  }

  const Eigen::VectorXd lower = model.robot->GetLimitQLower(model.state);
  const Eigen::VectorXd upper = model.robot->GetLimitQUpper(model.state);
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> unit(0., 1.);
  double max_error = 0.;
  for (int k = 0; k < 2000; ++k) {
    Eigen::VectorXd q(kLeaderArmDof);
    for (int i = 0; i < kLeaderArmDof; ++i) {
      q(i) = k == 0 ? 0. : lower(i) + unit(rng) * (upper(i) - lower(i));
    }
    Eigen::VectorXd q_closed(kLeaderArmDof + kPassiveJointCount);
    q_closed.head(kLeaderArmDof) = q;
    for (int i = 0; i < kPassiveJointCount; ++i) {
      q_closed(kLeaderArmDof + i) = mimics[i].multiplier * q(actuated_index.at(mimics[i].master)) + mimics[i].offset;
    }
    const Eigen::VectorXd g_closed = Gravity(closed_chain, q_closed);
    Eigen::VectorXd reference = g_closed.head(kLeaderArmDof);
    for (int i = 0; i < kPassiveJointCount; ++i) {
      reference(actuated_index.at(mimics[i].master)) += mimics[i].multiplier * g_closed(kLeaderArmDof + i);
    }
    const double error = (Gravity(model, q) - reference).cwiseAbs().maxCoeff();
    if (k == 0) {
      // At the zero pose the passive links sit where they are welded, so the model is exact there.
      EXPECT(error < 1e-9, "gravity error at the zero pose " << error << " N m");
    }
    max_error = std::max(max_error, error);
  }
  EXPECT(max_error < kMaxGravityError,
         "gravity error " << max_error << " N m exceeds " << kMaxGravityError << " N m (update README.md if it grew)");
  std::cout << "leader_arm_ypr: DOF " << model.robot->GetDOF() << ", " << mimics.size()
            << " passive joints fixed, max gravity error " << max_error * 1e3 << " mN m" << std::endl;
}

// The original leader arm has no passive joints and must keep loading as before.
void CheckOriginalModel() {
  const std::string urdf = ReadFile(MODELS_PATH "/leader_arm/model.urdf");
  EXPECT(MimicJoints(urdf).empty(), "leader_arm has <mimic> joints");
  EXPECT(Make(urdf, {}).robot->GetDOF() == kLeaderArmDof, "leader_arm DOF != " << kLeaderArmDof);
}

}  // namespace

int main() {
  CheckYprModel();
  CheckOriginalModel();
  if (g_failures) {
    std::cerr << g_failures << " check(s) failed" << std::endl;
    return 1;
  }
  std::cout << "OK" << std::endl;
  return 0;
}
