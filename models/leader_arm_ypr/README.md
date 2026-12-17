# Leader arm with the YPR wrist

`model.urdf` describes the RB-Y1 leader arm with the YPR wrist. All leader arm generations with this wrist share it.
The original leader arm is in `../leader_arm/model.urdf`.

## Joints

The arm has 14 actuated joints, `J0_Shoulder_Pitch_R` … `J13_Wrist_Yaw2_L`, with the same names and order as the
original leader arm.

The wrist pitch (`J5_Wrist_Pitch_R`, `J12_Wrist_Pitch_L`) moves through a parallelogram linkage:

```
        Link_4R
   ●──────◎──────●     Link_5_Input_R (crank, ±15 mm), ◎ = input pivot 71 mm above the pitch axis
   │             │
   │ Side_Upper  │ Side_Lower   (bars, 71 mm, always parallel to Link_4R)
   │             │
   ●──────◉──────●     pins on Link_5R (±15 mm), ◉ = J5_Wrist_Pitch_R axis
```

Each wrist has three passive joints with no motor. Their angles follow the wrist pitch through `<mimic>`:

| Passive joint | Angle |
| --- | --- |
| `J5_Wrist_Pitch_R_Input`, `J12_Wrist_Pitch_L_Input` | `+q` of the wrist pitch |
| `J5_Side_Upper_R`, `J5_Side_Lower_R`, `J12_Side_Upper_L`, `J12_Side_Lower_L` | `-q` of the wrist pitch, relative to `Link_5` |

## Using the model

### rby1-sdk

`rb::dyn::LoadRobotFromURDF` / `rby1_sdk.dynamics.load_robot_from_urdf` do not read `<mimic>`. The six passive joints
therefore also carry `in_model_type="fixed"`, an attribute that only rby1-sdk reads (the robot URDFs use it for the
gripper fingers). The SDK welds each passive link to its parent at the zero pose, so the model has the 14 DOF that
`rb::upc::LeaderArm` needs, on every rby1-sdk release:

- Total mass is exact.
- Gravity is approximate, because the crank (10 g) and the two bars (18 g each) of a wrist do not move in the model.
  Over the joint limits the error stays below 13 mN·m on every joint; it is largest on the wrist pitch, whose gravity
  torque reaches 350 mN·m.

Without the attribute the SDK loads the six passive joints as extra DOF (20 in total), and `rb::upc::LeaderArm` fails
with `DOF does not match the number of joints`. When you replace `model.urdf` with a new CAD export, add
`in_model_type="fixed"` to every joint that has `<mimic>`.

```python
import rby1_sdk as rby

robot = rby.dynamics.Robot(rby.dynamics.load_robot_from_urdf("models/leader_arm_ypr/model.urdf", "Base"))
assert robot.get_dof() == 14
```

### Selecting the model

RB-Y1 Model M v1.3 and v1.4 ship with this leader arm; every other robot ships with the original one. The SDK picks the
model from the robot's `RobotInfo` (`robot_model_name`, `robot_model_version`):

```python
import rby1_sdk as rby

selection = rby.upc.select_leader_arm_model("auto", robot.get_robot_info())
print(f"Leader arm model: {selection.model} ({selection.reason})")  # e.g. leader_arm_ypr (auto: M v1.3)
leader_arm.set_model_path(str(rby.upc.leader_arm_model_path(selection.model)))
```

- `"leader_arm"` / `"leader_arm_ypr"` instead of `"auto"` force a model on any robot, for example after swapping leader
  arms.
- `"auto"` falls back to `leader_arm` with `selection.fallback == True` when the robot does not tell its version: no
  robot info, an empty or malformed version, or M v1.0 (a core built without a model version also reports v1.0).
- `leader_arm_model_path` finds the URDF in the installed wheel (`rby1_sdk/models/<model>/model.urdf`) or in a source
  checkout. C++: `rb::upc::SelectLeaderArmModel` in `rby1-sdk/upc/leader_arm_model.h` returns the folder name.

The leader arm examples (`examples/python/20_*`, `35_*` and `examples/cpp/20_*`, `35_*`) use `--leader-arm-model auto`
by default and print the chosen model; pass `--leader-arm-model leader_arm_ypr` or `leader_arm` to override it.
`examples/python/35_*` does not support `leader_arm_ypr` yet: its ready pose puts `right_arm_5` / `left_arm_5` at 70°,
beyond the YPR wrist pitch stop (±50°), so it exits before power-on when `leader_arm_ypr` is selected (also by `auto` on
M v1.3 / v1.4). Use `examples/cpp/35_*` with the YPR leader arm until a YPR ready pose is chosen.

### Other tools

Tools that support `<mimic>` compute the passive joints themselves and ignore `in_model_type`:

- **ROS 2:** `robot_state_publisher` publishes the passive link frames.
- **Pinocchio ≥ 3.5:** load with `buildModelFromUrdf(path, mimic=True)` to get the closed-chain model.
- **MuJoCo ≥ 3.13:** the URDF compiler turns each `<mimic>` into a joint equality constraint.

## Meshes

The visuals reference `meshes/MA_*.stl` (scale 0.001). The meshes are not part of this repository; without them, only
the visuals are missing. `MA_Base.stl` is missing from the current mesh set.

## Known issues

- `J4_Wrist_Yaw1_R` / `J11_Wrist_Yaw1_L` allow ±155°, but the parts touch at about ±153° in CAD.
- The elbow offset is 31 mm here and 32 mm in the meshes; which one is right is not confirmed yet.
