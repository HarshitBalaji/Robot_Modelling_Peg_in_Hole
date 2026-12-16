# Add these two packages to your existing taskspace/src

This archive contains only new packages; no original package is replaced. If you copied the earlier benchmark package, move that old package OUT of src before extracting this one. Read `panda_peg_benchmark/README.md` for launch/run commands and limitations; `panda_arm_control/README.md` for standalone robot control.

Start with `ros2 launch panda_peg_benchmark benchmark.launch.py simulator:=gazebo scenario:=s01 case:=t1` after building the two packages. Do not run the experiment script until the peg and controllers have been inspected. `ros2 run panda_peg_benchmark s01 --case t1` moves to the approach pose only.

Offline checks passed; no ROS/Gazebo/MuJoCo runtime or C++ compile was available. All original robot and bringup sources are unchanged.
