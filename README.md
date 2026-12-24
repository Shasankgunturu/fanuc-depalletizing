# FANUC carton depalletizing

Native ROS 2 Jazzy + Gazebo Harmonic workspace for a FANUC CRX-10iA/L.
The workcell supports camera inspection and simulated contact-triggered suction.
Autonomous motion and MoveIt payload updates are not implemented.

## Structure

```text
src/
├── depalletize_bringup/       launch/workcell.launch.py
├── depalletize_description/   urdf, models, worlds, config, rviz
├── depalletize_control/
│   ├── depalletize_control/
│   │   ├── main.py
│   │   └── libs/
│   │       ├── scene.py
│   │       ├── camera.py
│   │       ├── perception.py
│       ├── roboflow.py
│       └── vacuum.py
│   ├── config/
│   ├── resource/
│   ├── package.xml
│   ├── setup.py
│   └── setup.cfg
└── fanuc_description/        upstream robot dependency
```

There are three project packages and one upstream FANUC package. `main.py`
contains two entry points: camera inspection and scene loading. `libs/scene.py`
reads YAML and assembles the world, `camera.py` receives RGB-D, `perception.py`
contains the simple upright-carton baseline, and `roboflow.py` is an untested
hosted-inference adapter. The structure follows `main.py` + `libs/`, as in the
user's `ur5e_pose_commander` project.

`resource/depalletize_control` is the required empty ROS package-index marker.
It is package metadata, together with `setup.py`, `setup.cfg`, `package.xml`
and the empty `__init__.py` files.

## Robot and scene

`depalletize_description/urdf/workcell.urdf.xacro` assembles the official FANUC
arm, pedestal, vacuum tool with a contact sensor, TCP frame and ros2_control interfaces.
The [official FANUC description](https://github.com/FANUC-CORPORATION/fanuc_description)
supplies the arm's meshes, joints, limits and inertias. Keep that dependency
and its original license notices.

`depalletize_description/config/scene.yaml` defines five 200 × 300 × 400 mm,
5 kg cartons, arrangements A and B, two pallets, walls and an overhead RGB-D
camera. `models/` and `worlds/` contain SDF templates; launch assembles the world
into a temporary directory. The camera is an added generic Gazebo RGB-D sensor,
not a sensor built into the FANUC model. Its depth is simulated, not ML-estimated.

MoveIt configuration remains in `config/moveit/` for the existing RViz setup.
Standard ROS controllers remain configured. There are no application motion
clients, pick-and-place sequences or demo/test executables.

## Build and run

The native ROS/Gazebo dependencies are already installed on this laptop. On a
fresh machine, fetch the pinned robot with `vcs import src < dependencies.repos`
and resolve dependencies with
`rosdep install --from-paths src --ignore-src --rosdistro jazzy -y`.

Build from the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build
```

In another terminal:

```bash
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch depalletize_bringup workcell.launch.py simulation:=gazebo
```

RViz includes RGB and depth image panels. Use `arrangement:=b` for the second
scene, `gui:=false` to hide Gazebo, or `rviz:=false` to hide RViz. The default
`simulation:=mock` has no camera stream. Stop a launch fully before starting
another in the same ROS domain. Use the same domain in all cooperating terminals.

## Vacuum (Gazebo only)

With the workcell running, source `install/setup.bash` and use the same ROS domain.
Move the cup onto a carton first (for example via RViz). Hold the arm still until
`/suction/set` responds. A failed grasp is not a command to keep trying automatically.

```bash
ros2 service call /suction/set std_srvs/srv/SetBool '{data: true}'
# After supporting the carton at its destination:
ros2 service call /suction/set std_srvs/srv/SetBool '{data: false}'
```

`libs/vacuum.py` accepts recent `/suction/contact` feedback from exactly one
configured carton. It loads Gazebo Harmonic's `DetachableJoint` on first grip,
reuses it on later grips and checks the simulated joint before reporting success.
If confirmation fails, stop and request release; restart the simulation if release
cannot be confirmed. Restart the whole workcell rather than the vacuum node alone.
The joint models an ideal grip, not seal quality, slip or a real 5 kg load rating.
MoveIt does not yet account for a carried box; this service alone is not a safe transfer planner.

Adapted from [Sourav Das's vacuum sorting cell](https://github.com/Das2905/vacuum-sorting-cell)
(`task/suction_node.py` and `task/gzcli.py`, MIT notice in `libs/vacuum.py`).
Uses the Jazzy Gazebo vendor Python bindings, not a custom C++ plugin.

## Camera inspection

With Gazebo running, use another terminal:

```bash
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 run depalletize_control inspect_camera --ros-args -p use_sim_time:=true
```

Add `-p output:=/tmp/cartons` to save RGB, annotation, depth/calibration and
pose JSON. There is no default output/artifacts directory in the repository.
The launch runs `load_scene` to populate MoveIt's collision scene. Configured
carton poses are bootstrap data, not perception; `include_cartons:=false`
disables those carton collision objects.

The depth backend uses connected horizontal regions and known carton dimensions.
Its 95th-percentile Z / 15 mm height filter is not RANSAC plane fitting or a
general 6D pose model. The hosted Roboflow adapter and SAM 3 workflow template
remain scaffolding; no cloud models or credentials have been configured or tested.
