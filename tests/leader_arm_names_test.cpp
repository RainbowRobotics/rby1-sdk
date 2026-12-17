// Checks that every shipped leader arm model provides the frames and joints rb::upc::LeaderArm::StartControl hard-codes
// (LeaderArm::kLinkNames / kJointNames), so a renamed link or joint in a new URDF fails here instead of on hardware.

#include <algorithm>
#include <cmath>
#include <iostream>
#include <set>
#include <string>
#include <vector>

#include "rby1-sdk/dynamics/robot.h"
#include "rby1-sdk/upc/leader_arm.h"
#include "rby1-sdk/upc/leader_arm_model.h"

using namespace rb;
using upc::LeaderArm;

namespace {

int g_failures = 0;

#define EXPECT(cond, msg)                                                             \
  do {                                                                                \
    if (!(cond)) {                                                                    \
      ++g_failures;                                                                   \
      std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << " " << msg << std::endl; \
    }                                                                                 \
  } while (0)

template <typename Matrix>
bool AllFinite(const Matrix& m) {
  return m.array().isFinite().all();
}

void TestModel(const std::string& model) {
  const std::string path = std::string(MODELS_PATH) + "/" + model + "/model.urdf";
  const std::vector<std::string> link_names(LeaderArm::kLinkNames.begin(), LeaderArm::kLinkNames.end());
  const std::vector<std::string> joint_names(LeaderArm::kJointNames.begin(), LeaderArm::kJointNames.end());

  std::shared_ptr<dyn::Robot<LeaderArm::kDOF>> robot;
  try {
    // Same construction as StartControl: a fixed-size robot throws when the model has another DOF.
    robot = std::make_shared<dyn::Robot<LeaderArm::kDOF>>(dyn::LoadRobotFromURDF(path, "Base"));
  } catch (const std::exception& e) {
    EXPECT(false, model << ": cannot build Robot<" << LeaderArm::kDOF << ">: " << e.what());
    return;
  }

  const auto model_joints = robot->GetJointNames();
  EXPECT(std::set<std::string>(model_joints.begin(), model_joints.end()) ==
             std::set<std::string>(joint_names.begin(), joint_names.end()),
         model << ": actuated joints differ from LeaderArm::kJointNames");
  const auto model_links = robot->GetLinkNames();
  for (const auto& link : link_names) {
    EXPECT(std::find(model_links.begin(), model_links.end(), link) != model_links.end(),
           model << ": link " << link << " missing");
  }

  std::shared_ptr<dyn::State<LeaderArm::kDOF>> state;
  try {
    state = robot->MakeState(link_names, joint_names);
  } catch (const std::exception& e) {
    EXPECT(false, model << ": MakeState failed: " << e.what());
    return;
  }
  state->SetGravity({0, 0, 0, 0, 0, -9.81});

  // Poses spread over the URDF range: gravity and the tool frames StartControl reports must stay finite.
  const auto q_lower = robot->GetLimitQLower(state);
  const auto q_upper = robot->GetLimitQUpper(state);
  for (const double s : {0.5, 0.1, 0.9}) {
    const Eigen::Vector<double, LeaderArm::kDOF> q = q_lower + s * (q_upper - q_lower);
    state->SetQ(q);
    robot->ComputeForwardKinematics(state);
    const auto gravity = robot->ComputeGravityTerm(state);
    EXPECT(AllFinite(gravity) && gravity.norm() > 1e-3,
           model << ": gravity at s=" << s << " is " << gravity.transpose());
    for (const int link : {LeaderArm::kRightLinkIndex, LeaderArm::kLeftLinkIndex}) {
      const auto T = robot->ComputeTransformation(state, LeaderArm::kBaseLinkIndex, link);
      EXPECT(AllFinite(T), model << ": transform to " << link_names[link] << " is not finite");
      const Eigen::Matrix3d R = T.template block<3, 3>(0, 0);
      EXPECT((R.transpose() * R - Eigen::Matrix3d::Identity()).norm() < 1e-9,
             model << ": transform to " << link_names[link] << " is not a rotation");
    }
  }
}

}  // namespace

int main() {
  EXPECT(std::string(LeaderArm::kLinkNames[LeaderArm::kRightLinkIndex]) == "Link_6R", "right tool link index");
  EXPECT(std::string(LeaderArm::kLinkNames[LeaderArm::kLeftLinkIndex]) == "Link_6L", "left tool link index");

  // Every model the resolver can select must work with LeaderArm.
  for (const auto& model : upc::GetLeaderArmModelNames()) {
    TestModel(model);
  }

  if (g_failures) {
    std::cerr << g_failures << " failure(s)" << std::endl;
    return 1;
  }
  std::cout << "leader arm names: OK" << std::endl;
  return 0;
}
