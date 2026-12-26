![Static Badge](https://img.shields.io/badge/status-experimental-critical)![Static Badge](https://img.shields.io/badge/Written_in-C%2B%2B17-blue)![Static Badge](https://img.shields.io/badge/ROS_2-Jazzy-blue)![Static Badge](https://img.shields.io/badge/MuJoCo-4.2-orange)[![cpp-interface-mujoco](https://img.shields.io/badge/dynamic/regex?url=https%3A%2F%2Fraw.githubusercontent.com%2FMarinhoLab%2Fsas_robot_driver_mujoco%2Fmain%2FCMakeLists.txt&search=find_package%5C%28dqrobotics-interface-mujoco%20%28%5B0-9.%5D%2B%29&replace=%241&label=cpp-interface-mujoco&color=blue)](https://github.com/juanjqo/cpp-interface-mujoco)

![The UR3e moving in the window of the driver, with the trails of two reference frames](docs/images/ur3e_gui.gif)

# sas_robot_driver_mujoco

A [SAS](https://smartarmstack.github.io/) robot driver for robots in [MuJoCo](https://mujoco.org) scenes, based on
[cpp-interface-mujoco](https://github.com/juanjqo/cpp-interface-mujoco). The simulation runs inside the driver, in real
time, so a robot in a MuJoCo scene has the same ROS 2 interface as a real robot with a SAS driver
(`get/joint_states`, `set/target_joint_positions`, ...).

The scene is yours: a MuJoCo model (MJCF) with your robots, objects, materials and lights, which can be drawn with
[realistic images](#realistic-images-the-umirobot-in-a-laboratory).

![The UMIRobot on a table, in a laboratory, drawn with Filament](docs/images/umirobot_laboratory.jpg)

> [!WARNING]
> This project is under active development.



## Docker

[`docker/compose.yaml`](docker/compose.yaml) builds the image of [`docker/Dockerfile`](docker/Dockerfile)
(cpp-interface-mujoco, its robot models, and this package) and runs an example.

Without a GPU (the window is drawn in software):

```shell
cd docker
xhost +local:root   # if the X server refuses the connection
docker compose up --build ur3e   # or z1, umirobot or scene
```

With an NVIDIA GPU and the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/):

```shell
cd docker
xhost +local:root   # if the X server refuses the connection
SIMULATOR_RUNTIME=nvidia docker compose up --build ur3e   # or z1, umirobot or scene
```

With the GPU, `umirobot` is [in a laboratory](#realistic-images-the-umirobot-in-a-laboratory), with realistic images.

The `scene` service runs a scene of the host, set in [`docker/.env`](docker/.env) or in the shell, e.g.,
`SCENE_DIR=~/my_scenes SCENE_FILE=ur3e_on_a_table.xml ROBOT_NAME=ur3e docker compose up scene`. Ctrl+C (or
`docker compose down`) stops the driver cleanly.

The screenshots and videos taken from the GUI are saved in `docker/captures` of this repository.

To see the joints of the robot from its running container (in another terminal, also in the folder `docker`):

```shell
docker compose exec ur3e bash -c "ros2 topic echo /ur3e/get/joint_states"
```

For the other services: `z1` with `/z1/get/joint_states`, `umirobot` with `/umirobot/get/joint_states`, and `scene` with
`/<ROBOT_NAME>/get/joint_states`.

The `client` service moves the robot with a SAS client in Python (see [below](#a-client-in-python)):

```shell
docker compose up --build ur3e client   # with SIMULATOR_RUNTIME=nvidia before it for the GPU, as above
```

`CLIENT_ROBOT_NAME` chooses another robot, e.g., `CLIENT_ROBOT_NAME=z1 docker compose up z1 client`, or
`CLIENT_ROBOT_NAME=umirobot docker compose up umirobot client`. The client can also be started and stopped on its own while
the driver runs (`docker compose up client`).

### macOS (Apple silicon)

With Docker Desktop, use [`docker/compose.macos.yaml`](docker/compose.macos.yaml), which has the same services:

```shell
cd docker
docker compose -f compose.macos.yaml up --build ur3e   # or z1, or scene, and client to move it
```

and open the window at <http://localhost:6080/vnc.html?autoconnect=true&resize=scale>. XQuartz is not needed. The window is
drawn in software, as Docker has no access to the GPU of the Mac. The topics are visible from the containers of the
project, but not from ROS 2 nodes that run on macOS:

```shell
docker compose -f compose.macos.yaml exec ur3e bash -c "ros2 topic echo /ur3e/get/joint_states"
```

## How it works

`sas::RobotDriverMujoco` is a `sas::RobotDriver` run by `sas::RobotDriverROS`:

| RobotDriver | MuJoCo |
|---|---|
| `connect()` | Loads the scene (`model_path`), opens its window (unless `headless`; with the GUI if `gui`), and adds the assets and the reference frames |
| `initialize()` | Resets the scene (to `home_keyframe`, if given) and starts the simulation in real time |
| `get_joint_positions()`, `get_joint_velocities()`, `get_joint_torques()` | The state of the joints `robot_joint_names` |
| `set_target_joint_positions()`, `set_target_joint_velocities()`, `set_target_joint_torques()` | The commands of the actuators of those joints, which must be of the kind of the command (position actuators, velocity actuators, motors) |
| `deinitialize()` | Stops the simulation |
| `disconnect()` | Closes the scene |

Shutdown uses `sas::ShutdownSignaler` (`sas_core/sas_shutdown_signaler.hpp`): a SIGINT stops the driver, and so does
closing the window of the scene. The window is checked in the control loop callback of `sas::RobotDriver`, which
`RobotDriverROS` runs at each iteration, in the thread that spins the node; the reference frames are updated there too.

The **Messages** panel of the GUI shows the notice of SAS and the states of the driver (connecting, connected, initialized,
paused or resumed by a simulator client, and deinitialized), with the warnings of MuJoCo, e.g., that the simulation is
unstable.

## Parameters

| Parameter | | |
|---|---|---|
| `model_path` | required | The MJCF file of the scene |
| `robot_joint_names` | required | The joints of the robot, in the order of `q` |
| `joint_limits_min`, `joint_limits_max` | required | Joint limits, in degrees |
| `thread_sampling_time_sec` | required | Period of the control loop of `RobotDriverROS` |
| `home_keyframe` | optional (`""`) | Keyframe to start from (`""`: the initial state of the model) |
| `headless` | optional (`false`) | Run without a window |
| `gui` | optional (`true`) | Show the GUI of the window |
| `renderer` | optional (`"classic"`) | The renderer of the window: `"classic"` (the one of MuJoCo), or `"filament"`, for realistic images, which needs a GPU to be fast. If [Filament](https://github.com/juanjqo/cpp-interface-mujoco/blob/main/docs/installation.md#realistic-images-filament) is not available, the classic one is used, and the *Messages* panel says so |
| `shadows`, `reflections` | optional (`false`) | Draw them in the window (faster without them if there is no GPU) |
| `window_width`, `window_height` | optional (`1280`, `920`) | Size of the window, in screen coordinates |
| `asset_names` | optional (none) | Assets added to the scene (see below) |
| `reference_frame_names` | optional (none) | The reference frames (see below) |
| `reference_frames_publish_period` | optional (`0.01`) | Period of the `get/pose` topics of the reference frames, in seconds |

The node name is the prefix of the topics (e.g., `/ur3e/get/joint_states`).

## The scene

`model_path` is any MuJoCo model ([MJCF](https://mujoco.readthedocs.io/en/stable/XMLreference.html)), with everything that the
simulation needs: the robots, the objects, the materials, the lights, the environment and the point of view of the window. The
driver only needs the names of the joints of the robot (`robot_joint_names`), with an actuator each, and, optionally, of a
keyframe (`home_keyframe`).

[`scenes/umirobot_laboratory/scene.xml`](scenes/umirobot_laboratory/scene.xml) is a basic example, with comments, to copy and
change: a robot in its own file, two objects, their materials, and the point of view.

A scene can also be made in the [editor](https://github.com/juanjqo/cpp-interface-mujoco/blob/main/docs/gui.md) of
cpp-interface-mujoco, which saves it with its files.

### Assets of cpp-interface-mujoco

The [assets](https://github.com/juanjqo/cpp-interface-mujoco/blob/main/docs/scene_builder.md#assets) of
cpp-interface-mujoco (furniture, floors and complete environments) can be added to the scene in the parameters:

```yaml
asset_names: ["laboratory", "chair"]  # their names in the scene
assets:
  laboratory:
    asset: "environment_laboratory"  # the name of the asset (default: the name in the scene)
    pose: [0.6, -0.3, -0.74, 1.0, 0.0, 0.0, 0.0]  # x, y, z, qw, qx, qy, qz of the center of its base (default: the origin)
  chair:
    pose: [-0.2, 0.72, -0.74, 1.0, 0.0, 0.0, 0.0]
```

An environment has its own floor and lights, so the model should not have them.

## Reference frames

Reference frames are drawn in the scene, without physics (e.g., to show a desired pose), and each has a
[`sas::ObjectServer`](https://github.com/SmartArmStack/sas_common), as an object in a real setup would have:

- `/<node name>/<frame>/get/pose` (`geometry_msgs/PoseStamped`): the pose of the frame in the world, published every
  `reference_frames_publish_period`.
- `/<node name>/<frame>/set/pose` (`geometry_msgs/PoseStamped`): moves the frame (a `sas::ObjectClient`, or any
  publisher). The quaternion must be unit.

They are listed in the parameters, each with optional settings:

```yaml
reference_frame_names: ["x_desired", "x"]
reference_frames:
  x_desired:
    initial_pose: [0.2985, 0.131, 0.3033, 0.0, 0.7071, 0.7071, 0.0]  # x, y, z, qw, qx, qy, qz (default: the origin)
    axis_length: 0.1   # meters (default 0.1)
    axis_width: 0.005  # meters (default 0.005)
    opacity: 0.5       # from 0 to 1 (default 1)
    show_label: true   # (default true)
    draggable: true    # an orange handle (a kinematic body that does not collide) to drag it in the GUI (default false)
  x:
    initial_pose: [0.2985, 0.131, 0.3033, 0.0, 0.7071, 0.7071, 0.0]
    draggable: false   # moved only by its set/pose topic
    trail: true        # draw the line that the frame leaves as it moves (default false)
    trail_length: 1.0  # meters: the last part of the motion (default 1.0)
    trail_color: [0.0, 0.8, 1.0, 1.0]  # red, green, blue, opacity, from 0.0 to 1.0 (default [1.0, 0.5, 0.0, 1.0], orange)
    trail_width: 3.0   # pixels (default 3.0)
```

Write the numbers with decimals (`1.0`, not `1`), as ROS 2 distinguishes integers. A trail starts at the first pose that
the frame receives, or at the initial one if it is dragged first, and it is cleared when the simulation is reset. In the
GUI, *Trajectories* hides or clears it (its name is `<frame>_trail`).

To have no reference frames, leave out `reference_frame_names` (ROS 2 cannot read an empty list from a YAML file).

```shell
ros2 topic echo /ur3e/x_desired/get/pose
ros2 topic pub --once /ur3e/x_desired/set/pose geometry_msgs/msg/PoseStamped "{pose: {position: {x: 0.1, y: 0.2, z: 0.5}, orientation: {w: 1.0}}}"
```

## Simulator server

A [`sas::SimulatorServer`](https://github.com/SmartArmStack/sas_common) at the node's name pauses and resumes the
simulation, without resetting it, as a simulator in a real setup would (e.g., with a `sas::SimulatorClient`):

```shell
ros2 service call /ur3e/stop_simulation std_srvs/srv/Trigger
ros2 service call /ur3e/start_simulation std_srvs/srv/Trigger
```

## Build

Prerequisites: ROS 2 Jazzy, SAS, [DQ Robotics](https://github.com/dqrobotics/cpp), and
[cpp-interface-mujoco](https://github.com/juanjqo/cpp-interface-mujoco) 1.14.1 (installed; it is not a ROS package). If
cpp-interface-mujoco is not installed in a system path, add its prefix to `CMAKE_PREFIX_PATH` and `LD_LIBRARY_PATH`.

```shell
cd ~/ros2_ws/src
git clone https://github.com/MarinhoLab/sas_robot_driver_mujoco
cd ~/ros2_ws
colcon build --packages-select sas_robot_driver_mujoco && source install/setup.bash
```

| [UR3e](#example-a-ur3e) | [Unitree Z1](#example-a-unitree-z1) | [UMIRobot](#example-the-umirobot) |
|:---:|:---:|:---:|
| ![The UR3e in the window of the driver](docs/images/ur3e.png) | ![The Unitree Z1 in the window of the driver](docs/images/z1.png) | ![The UMIRobot in the window of the driver](docs/images/umirobot.png) |

The three examples in the window of the driver, at their home configuration, with the reference frames `x` (at the end
effector) and `x_desired` (moved through its `set/pose` topic).

## Example: a UR3e

With the UR3e of [cpp-interface-mujoco-robots](https://github.com/juanjqo/cpp-interface-mujoco-robots) (parameters in
[`config/ur3e.yaml`](config/ur3e.yaml), with two reference frames, `x_desired` and `x`, at the flange at home):

```shell
ros2 launch sas_robot_driver_mujoco robot_launch.py model_path:=<cpp-interface-mujoco-robots>/models/universal_robots_ur3e/scene.xml
```

```shell
ros2 topic echo /ur3e/get/joint_states
ros2 topic pub --once /ur3e/set/target_joint_positions std_msgs/msg/Float64MultiArray "data: [0.5, -1.2, 1.0, -0.6, -1.0, 1.0]"
```

## Example: a Unitree Z1

With the Z1 (without its gripper) of [cpp-interface-mujoco-robots](https://github.com/juanjqo/cpp-interface-mujoco-robots)
(parameters in [`config/z1.yaml`](config/z1.yaml), chosen by `name:=z1`, with two reference frames, `x_desired` and `x`,
at the flange at home):

```shell
ros2 launch sas_robot_driver_mujoco robot_launch.py name:=z1 model_path:=<cpp-interface-mujoco-robots>/models/unitree_z1/scene.xml
```

```shell
ros2 topic pub --once /z1/set/target_joint_positions std_msgs/msg/Float64MultiArray "data: [0.5, 1.2, -0.8, 0.6, 0.7, 1.0]"
ros2 topic echo /z1/get/joint_states
```

## Example: the UMIRobot

The [UMIRobot](https://mmmarinho.github.io/UMIRobot/) of Murilo M. Marinho is in
[cpp-interface-mujoco](https://github.com/juanjqo/cpp-interface-mujoco/tree/main/robots/models/umirobot), and is installed
with it (in `/usr/share` instead of `/usr/local/share` with its Debian package). Its parameters are in
[`config/umirobot.yaml`](config/umirobot.yaml), chosen by `name:=umirobot`:

```shell
ros2 launch sas_robot_driver_mujoco robot_launch.py name:=umirobot model_path:=/usr/local/share/dqrobotics-interface-mujoco/models/umirobot/scene.xml
```

```shell
ros2 topic pub --once /umirobot/set/target_joint_positions std_msgs/msg/Float64MultiArray "data: [0.5, 0.6, -0.6, 0.8, 1.0]"
```

Its joints follow the DH parameters of the UMIRobot (see its [README](https://github.com/juanjqo/cpp-interface-mujoco/blob/main/robots/models/umirobot/README.md)), so the kinematics
used with the real robot apply to the simulation.

### Realistic images: the UMIRobot in a laboratory

[`config/umirobot_laboratory.yaml`](config/umirobot_laboratory.yaml) draws the window with Filament (`renderer: "filament"`),
and adds to the [example scene](#the-scene) two assets of cpp-interface-mujoco, a laboratory and a table of oak:

```shell
SHARE=$(ros2 pkg prefix --share sas_robot_driver_mujoco)
ros2 launch sas_robot_driver_mujoco robot_launch.py name:=umirobot \
    config_file:=$SHARE/config/umirobot_laboratory.yaml model_path:=$SHARE/scenes/umirobot_laboratory/scene.xml
```

The robot is at the origin, on the table, so its kinematics and the poses of its reference frames are the same as in the other
scene. In the installed folder, `umirobot`, next to the scene, is a link to the model of the robot in cpp-interface-mujoco.

## A client in Python

[`scripts/joint_interface_example.py`](scripts/joint_interface_example.py) moves all the joints of a robot around the
positions where it finds them, with a `RobotDriverClient` of SAS. The same code works with a real robot that has a SAS
driver, so try it here first. With the driver running:

```shell
ros2 run sas_robot_driver_mujoco joint_interface_example.py --ros-args -p robot_name:=ur3e
```

| Parameter | Default | |
|---|---|---|
| `robot_name` | `ur3e` | The name of the node of the driver, which is the prefix of its topics |
| `amplitude` | `15.0` | Amplitude of the motion of each joint, in degrees (within its limits) |
| `period` | `6.0` | Period of the motion, in seconds |

It needs the Python bindings of SAS (`pip install marinholab-sas-core`), which the Docker image has. It is based on the
[example](https://github.com/MarinhoLab/sas_ur_control_template/blob/main/scripts/joint_interface_example.py) of
sas_ur_control_template, by Murilo M. Marinho.

## Launch arguments

| Argument | Default | |
|---|---|---|
| `model_path` | required | The MJCF file of the scene |
| `name` | `ur3e` | The name of the node, which is also the prefix of its topics |
| `config_file` | `config/<name>.yaml` of this package | The parameters of the robot (e.g., `config/ur3e.yaml`, `config/z1.yaml`) |
| `headless` | `false` | Run without a window |
| `gui` | `true` | Show the GUI of the window |
| `renderer` | that of `config_file` | The renderer of the window: `classic` or `filament` |
| `shadows`, `reflections` | those of `config_file` | Draw them in the window |

## License

[LGPL-3.0-or-later](LICENSE), which supplements the [GPL-3.0](COPYING).
