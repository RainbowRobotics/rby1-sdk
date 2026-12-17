#pragma once

#include <array>
#include <functional>

#include "Eigen/Core"

#include "rby1-sdk/base/dynamixel_bus.h"
#include "rby1-sdk/base/event_loop.h"
#include "rby1-sdk/base/thread.h"
#include "rby1-sdk/dynamics/robot.h"
#include "rby1-sdk/dynamics/state.h"
#include "rby1-sdk/export.h"
#include "rby1-sdk/upc/device.h"

namespace rb::upc {

class RBY1_SDK_API LeaderArm {
 public:
  static constexpr int kDOF = 14;
  static constexpr int kDeviceCount = kDOF + 2;
  /// @deprecated Use kDeviceCount instead.
  static constexpr int kDeivceCount = kDeviceCount;
  static constexpr double kTorqueScaling = 0.5;
  static constexpr double kMaximumTorque = 4.;  // 3.0 Nm

  static constexpr int kRightToolId = 0x80;
  static constexpr int kLeftToolId = 0x81;

  // Frames and actuated joints every leader arm model (models/leader_arm*/model.urdf) must provide: StartControl builds
  // its dynamics state from them, and T_right / T_left are kLinkNames[kRightLinkIndex / kLeftLinkIndex] in "Base".
  static constexpr std::array<const char*, kDOF + 1> kLinkNames{"Base",    "Link_0R", "Link_1R", "Link_2R", "Link_3R",
                                                                "Link_4R", "Link_5R", "Link_6R", "Link_0L", "Link_1L",
                                                                "Link_2L", "Link_3L", "Link_4L", "Link_5L", "Link_6L"};
  static constexpr std::array<const char*, kDOF> kJointNames{
      "J0_Shoulder_Pitch_R", "J1_Shoulder_Roll_R", "J2_Shoulder_Yaw_R",   "J3_Elbow_R",         "J4_Wrist_Yaw1_R",
      "J5_Wrist_Pitch_R",    "J6_Wrist_Yaw2_R",    "J7_Shoulder_Pitch_L", "J8_Shoulder_Roll_L", "J9_Shoulder_Yaw_L",
      "J10_Elbow_L",         "J11_Wrist_Yaw1_L",   "J12_Wrist_Pitch_L",   "J13_Wrist_Yaw2_L"};
  static constexpr int kBaseLinkIndex = 0;
  static constexpr int kRightLinkIndex = 7;
  static constexpr int kLeftLinkIndex = 14;

  struct State {
    Eigen::Vector<double, kDOF> q_joint;
    Eigen::Vector<double, kDOF> qvel_joint;
    Eigen::Vector<double, kDOF> torque_joint;
    Eigen::Vector<double, kDOF> gravity_term;

    Eigen::Vector<int, kDOF> operating_mode;
    Eigen::Vector<double, kDOF> target_position; // Last target position

    DynamixelBus::ButtonState button_right;
    DynamixelBus::ButtonState button_left;

    math::SE3::MatrixType T_right;  // 4 x 4 matrix
    math::SE3::MatrixType T_left;   // 4 x 4 matrix
  };

  struct ControlInput {
    Eigen::Vector<int, kDOF> target_operating_mode;
    Eigen::Vector<double, kDOF> target_position;
    Eigen::Vector<double, kDOF> target_torque;
  };

  explicit LeaderArm(const std::string& dev_name = "");

  ~LeaderArm();

  void SetControlPeriod(double control_period);

  void SetModelPath(const std::string& model_path);

  void SetTorqueConstant(const std::array<double, kDOF>& torque_constant);

  std::vector<int> Initialize(bool verbose = false);

  bool StartControl(const std::function<ControlInput(const State& state)>& control = nullptr);

  bool StopControl(bool torque_disable = false);

  bool EnableTorque();

  bool DisableTorque();

 private:
  bool initialized_{false};

  EventLoop ev_;
  double control_period_;  // (sec)
  std::array<double, kDOF> torque_constant_;

  EventLoop ctrl_ev_;
  std::atomic<bool> ctrl_running_{false};

  std::shared_ptr<DynamixelBus> handler_;
  std::shared_ptr<dyn::Robot<kDOF>> dyn_robot_;
  std::shared_ptr<dyn::State<kDOF>> dyn_state_;

  std::string model_path_;

  std::atomic<bool> is_running_{false};
  std::vector<int> active_ids_;
  bool state_updated_;
  State state_;
  bool operating_mode_init_{false};

  std::function<ControlInput(const State& state)> control_;
};

/// @deprecated Use LeaderArm instead.
using MasterArm = LeaderArm;

}  // namespace rb::upc