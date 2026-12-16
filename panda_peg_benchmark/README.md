# panda_peg_benchmark — additive, explicit-world implementation

Two new packages only: `panda_arm_control` (C++ MoveGroupInterface services) and this package (editable worlds and Python scenario scripts). All original `taskspace/src` files remain untouched. No peg is added to the robot URDF or to the robot MJCF body hierarchy. The peg is a separate rigid body resting on a small pickup pedestal at the original startup pose. The blue fixture is mounted away from the pickup location. Orange = peg, blue = hole, grey = mounting/pickup stands.

## Install

Copy both package directories into the existing workspace `src/`. If the older generated `panda_peg_benchmark` package exists, move it outside the workspace first. Do not merge the two versions. From workspace root, with the original dependencies installed:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_arm_control panda_peg_benchmark
source install/setup.bash
```

If using a fresh workspace, build the existing packages first or use `--packages-up-to panda_peg_benchmark`. If an old benchmark install exists in an isolated colcon install, remove its old build/install directories or use a clean build/install base. Original Gazebo/MuJoCo dependencies are still required.

## First presentation setup

Terminal 1:

```bash
ros2 launch panda_peg_benchmark benchmark.launch.py simulator:=gazebo scenario:=s01 case:=t1
```

Wait for `Panda control services ready`; check `ros2 control list_controllers` and confirm all three original controllers are active. Inspect the orange peg and confirm it is aligned at the gripper and attached before moving. Terminal 2 (source the same workspace):

```bash
ros2 run panda_peg_benchmark s01 --case t1
```

This lifts the peg, moves to a pre-approach pose and then stops 10 mm before the entrance. It **does not insert** by default. Restart the simulation before running the script again. Use `rviz:=true` to additionally show RViz; `control:=false` starts only the simulator/world (no MoveIt or scenario control). Do not run both simulators simultaneously with the default ROS names.

Equivalent MuJoCo:

```bash
ros2 launch panda_peg_benchmark benchmark.launch.py simulator:=mujoco scenario:=s01 case:=t1
# separate terminal after startup
ros2 run panda_peg_benchmark s01 --case t1
```

Optional later insertion demonstration (restart world first): `ros2 run panda_peg_benchmark s01 --case t1 --insert`. This is a commanded 30 mm motion including the 10 mm initial gap. It has no force abort or independent success/penetration measurement, and is not a validated benchmark trial. Only use in simulation, after inspecting geometry and grasp/attachment. Stop on unexpected contact. The scenario script refuses incomplete Cartesian paths via the arm control node.

## Cases (19 total)

| Scenario | T1 | T2 | T3 |
|---|---|---|---|
| S01 circular, downward | 1 mm clearance | 0.1 mm clearance | exact fit |
| S02 misalignment | 0.15 mm lateral | 0.5° tilt | 0.075 mm lateral + 0.5° tilt |
| S03 interference | -0.05 mm | -0.25 mm | — |
| S04 square | aligned | 0.5° yaw | 2° yaw |
| S05 horizontal | aligned | 0.15 mm lateral | — |
| S06 upward | aligned | 0.15 mm lateral | — |
| S07 chamfer (1 mm × 45°) | aligned | 0.5 mm lateral | — |
| S08 physical grasp | aligned | 0.15 mm lateral | — |

Unspecified radial/per-side clearance = 0.1 mm. All lengths are SI internally. Peg: 10 mm diameter/width, 40 mm length, 20 g. Fixture depth: 25 mm; requested insertion: 20 mm. Nominal physics step: 1 ms. The hole walls form a 128-sided circumscribed circular bore when circular geometry is used; for radius 5 mm the maximum radial excess is approximately 1.5 µm. Square fixtures use four boxes. Bore meshes are shared across the simulators; collision back ends may treat the shapes differently.

For every case, use the same matching scenario/case in the launch and run commands (e.g. launch `scenario:=s05 case:=t2`, then run `s05 --case t2`). The program does not validate the launched case identity or automatically reset the simulation. The attachment and initial alignment must be visually checked.

## Where to edit

* `worlds/gazebo/sXX_tY.sdf`: explicit SDF ground, stand, hole, independent peg.
* `worlds/mujoco/sXX_tY.xml`: explicit MJCF scene including the original robot, fixture, peg, and optional weld.
* `worlds/meshes`: shared, pre-authored convex wedge STL meshes for circular and chamfered fixtures.
* `config/cases.yaml`: editable pose targets, direction, clearance metadata, and insertion motion settings for each case.
* `config/scenarios.yaml`: original experimental design reference; not a runtime generator. Changing this reference does not change the explicit worlds. Changing clearance/shape requires matching changes to both native world files and, if relevant, collision meshes.
* `panda_peg_benchmark/scenarios/`: one script entry point per scenario; common movement sequence in `run_scenario.py`, reusable client in `robot_client.py`.
* `panda_peg_benchmark/gazebo_bringup.py`, `mujoco_bringup.py`: local adapters derived from the existing bringup launch files, with no modification to those packages.
* `worlds.py`: only stages files and resolves mesh paths; for MuJoCo it appends the free peg's pose to a temporary copy of the original keyframe and sets the timestep. No generated robot links, world geometry or custom IK at launch.

Each SDF/MJCF file can be edited directly. The launch resolves package mesh references and the original MJCF include at runtime. Running the raw file by itself outside the package requires equivalent mesh paths and the original robot include.

## Attachment and known limitations

S01–S07: Gazebo uses Harmonic's DetachableJoint system plugin in the temporary spawn description, connecting the original last revolute link (`fer_link7`) to the separate peg model. MuJoCo uses an explicit weld equality between `hand` and the separate free peg body, at a relative centre position 0.11 m along local +Z. This is a solver constraint, not an identical ideal rigid weld. Startup ordering and actual alignment must be checked live; the two mechanisms can exhibit different compliance. The original robot link geometry is untouched.

S08: no attachment plugin/weld. Close the physical fingers, then lift. Default commanded total opening is 9.5 mm; for the existing MuJoCo finger pad geometry, try `--grip-width 0.0068` if necessary. Position-controlled grasping is experimental: the controller can abort if blocked by contact or the peg can slip. No grasp force controller is added.

MoveIt sees the original robot, not the native simulator fixture/stand or attached peg. Consequently, it checks robot self-collision but does not guarantee free-space clearance around the experimental objects. Watch the robot and stop on unintended collisions. This deliberate simplification also permits the negative-clearance experiment to reach the simulator physics instead of being rejected by MoveIt. The supplied poses pass offline kinematic reachability only, not swept-volume collision checks. There are no force limits, calibrated compliance, metrics, automated sweeps or valid-insertion verdicts. The two original simulator robot models have different inertias/contact/controller implementations, so the benchmark is not yet a controlled engine-only comparison.

## Verification

```bash
cd src/panda_peg_benchmark
python3 test/check_assets.py
```

This checks the static file pairs and mesh references; it does not run either simulator. See `OFFLINE_CHECKS.txt` for authoring checks. ROS 2/MoveIt/Gazebo/MuJoCo are not installed in the authoring container. C++ compilation, simulator model compilation, actual grasp/constraint behavior and trajectory execution have **not** been verified there.
