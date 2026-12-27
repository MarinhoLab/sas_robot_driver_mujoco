![Static Badge](https://img.shields.io/badge/status-experimental-critical)![Static Badge](https://img.shields.io/badge/Written_in-C%2B%2B17-blue)![Static Badge](https://img.shields.io/badge/ROS_2-Jazzy-blue)![Static Badge](https://img.shields.io/badge/MuJoCo-4.2-orange)[![mujoco_stage](https://img.shields.io/badge/dynamic/regex?url=https%3A%2F%2Fraw.githubusercontent.com%2FMarinhoLab%2Fsas_robot_driver_mujoco%2Fmain%2FCMakeLists.txt&search=find_package%5C%28mujoco_stage%20%28%5B0-9.%5D%2B%29&replace=%241&label=mujoco_stage&color=blue)](https://github.com/juanjqo/mujoco_stage)

# sas_robot_driver_mujoco

A [SAS](https://smartarmstack.github.io/) robot driver for robots in [MuJoCo](https://mujoco.org) scenes, based on
[mujoco_stage](https://github.com/juanjqo/mujoco_stage). The simulation runs inside the driver, in real time,
so a simulated robot has the same ROS 2 interface as a real robot with a SAS driver.

![The UMIRobot in a laboratory, moved by a client in Python](docs/images/umirobot_client.gif)

> [!WARNING]
> This project is under active development.

- [Quick start: the UMIRobot in Docker](#quick-start-the-umirobot-in-docker)
- [More about Docker](#more-about-docker): other robots, your own scene, macOS
- [Installation without Docker](#installation-without-docker)
- [Running the driver](#running-the-driver): examples, launch arguments, topics
- [A client in Python](#a-client-in-python)
- [Your own scene](#your-own-scene)
- [Parameters](#parameters)
- [Reference frames](#reference-frames)
- [Simulator server](#simulator-server)
- [How it works](#how-it-works)

## Quick start: the UMIRobot in Docker

You need Linux with a screen, and [Docker](https://docs.docker.com/engine/install/) with Docker Compose (on a Mac, see
[macOS](#macos-apple-silicon)).

**1.** Get this repository, and let the containers open windows:

```shell
git clone https://github.com/MarinhoLab/sas_robot_driver_mujoco
cd sas_robot_driver_mujoco/docker
xhost +local:root
```

**2.** Start the [UMIRobot](https://mmmarinho.github.io/UMIRobot/). `CLIENT=true` also starts a client that moves it. The first
time, the image is built, which takes several minutes.

With an NVIDIA GPU and the
[NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html), the robot is in a
laboratory, with realistic images:

```shell
CLIENT=true SIMULATOR_RUNTIME=nvidia docker compose up --build umirobot
```

Without a GPU, the robot is in a simple scene, which is drawn in software:

```shell
CLIENT=true docker compose up --build umirobot
```

**3.** To stop it, press Ctrl+C or close the window.

The same commands start a UR3e or a Unitree Z1, with `ur3e` or `z1` in place of `umirobot`. With the GPU, they are in these
scenes:

| `ur3e` | `z1` |
|:---:|:---:|
| ![The UR3e on a workbench, in a warehouse, moved by a client in Python](docs/images/ur3e_warehouse.gif) | ![The Unitree Z1 on a table, in a laboratory, moved by a client in Python](docs/images/z1_laboratory.gif) |

To move the robot yourself, start it without `CLIENT=true`, and send it the positions of its joints, in radians, from another
terminal (in the same folder):

```shell
docker compose exec umirobot bash -c "ros2 topic pub --once /umirobot/set/target_joint_positions std_msgs/msg/Float64MultiArray '{data: [0.5, 0.6, -0.6, 0.8, 1.0]}'"
```

```shell
docker compose exec umirobot bash -c "ros2 topic echo /umirobot/get/joint_states"
```

## More about Docker

[`docker/compose.yaml`](docker/compose.yaml) has these services, to be used in place of `umirobot` in the commands above:

| Service | |
|---|---|
| `umirobot` | The UMIRobot. With the GPU, in a laboratory, with realistic images |
| `ur3e` | A UR3e. With the GPU, in a warehouse, with realistic images |
| `z1` | A Unitree Z1, without its gripper. With the GPU, in a laboratory, with realistic images |
| `scene` | Your own scene (see below) |
| `client` | Only the client, to start it and stop it while a robot is running |

and these variables, which are written before the command, or exported in the shell:

| Variable | Default | |
|---|---|---|
| `CLIENT` | `false` | `true` starts, with the robot, the [client](#a-client-in-python) that moves it |
| `SIMULATOR_RUNTIME` | `runc` | `nvidia` draws the window with the NVIDIA GPU, with shadows and reflections |
| `CLIENT_ROBOT_NAME` | `ur3e` | The robot that the service `client` moves, e.g., `CLIENT_ROBOT_NAME=umirobot docker compose up client` |
| `SCENE_DIR`, `SCENE_FILE`, `ROBOT_NAME`, `CONFIG_FILE` | those of [`docker/.env`](docker/.env) | The scene of the service `scene` |

The service `scene` runs an MJCF file of your computer. `ROBOT_NAME` is the prefix of the topics, and chooses the parameters of
the package (`ur3e`, `z1` or `umirobot`). For another robot, `CONFIG_FILE` is a file with its [parameters](#parameters), in the
folder of the scene:

```shell
SCENE_DIR=~/my_scenes SCENE_FILE=scene.xml ROBOT_NAME=my_robot CONFIG_FILE=my_robot.yaml docker compose up --build scene
```

The containers use the network of the host, so ROS 2 nodes of the host see the topics too. The screenshots and videos taken in the
window are saved in `docker/captures`.

### macOS (Apple silicon)

With Docker Desktop, [`docker/compose.macos.yaml`](docker/compose.macos.yaml) has the same services. Neither `xhost` nor XQuartz is
needed:

```shell
git clone https://github.com/MarinhoLab/sas_robot_driver_mujoco
cd sas_robot_driver_mujoco/docker
CLIENT=true docker compose -f compose.macos.yaml up --build umirobot
```

Open the window in the browser, at <http://localhost:6080/vnc.html?autoconnect=true&resize=scale>. It is drawn in software, as
Docker has no access to the GPU of the Mac. The topics are visible from the containers, but not from ROS 2 nodes that run on macOS:

```shell
docker compose -f compose.macos.yaml exec umirobot bash -c "ros2 topic echo /umirobot/get/joint_states"
```

> [!NOTE]
> mujoco_stage was called cpp-interface-mujoco. If you have it installed, with a version older than 2.0, install mujoco_stage
> before building this package. The model of the UMIRobot is now in `share/mujoco_stage/models/umirobot`: update your
> `model_path` if it has the previous folder.

## Installation without Docker

Install first:

- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html)
- [SAS](https://smartarmstack.github.io/)
- [DQ Robotics](https://github.com/dqrobotics/cpp)
- [mujoco_stage](https://github.com/juanjqo/mujoco_stage/blob/main/docs/installation.md) 2.1.1 or newer. It is not
  a ROS package. If it is not in a system path, add its prefix to `CMAKE_PREFIX_PATH` and `LD_LIBRARY_PATH`.

Then, build this package in your workspace:

```shell
cd ~/ros2_ws/src
git clone https://github.com/MarinhoLab/sas_robot_driver_mujoco
cd ~/ros2_ws
colcon build --packages-select sas_robot_driver_mujoco
source install/setup.bash
```

[`docker/Dockerfile`](docker/Dockerfile) has all the steps, from the image of SAS.

With the [SmartArmStack](https://github.com/SmartArmStack/smart_arm_stack_ROS2) apt repository, mujoco_stage is the
package `libmujoco-stage` (with MuJoCo), which `rosdep` installs from the `package.xml`; this driver is the package
`ros-jazzy-sas-robot-driver-mujoco`. In a headless container, the cameras render with EGL and Mesa: `libegl-mesa0` and
`libgl1-mesa-dri`.

## Running the driver

`name` is the name of the robot. It is the prefix of the topics, and chooses the parameters (`config/<name>.yaml`).

| UMIRobot | UR3e | Unitree Z1 |
|:---:|:---:|:---:|
| ![The UMIRobot in the window of the driver](docs/images/umirobot.png) | ![The UR3e in the window of the driver](docs/images/ur3e.png) | ![The Unitree Z1 in the window of the driver](docs/images/z1.png) |
| [`config/umirobot.yaml`](config/umirobot.yaml) | [`config/ur3e.yaml`](config/ur3e.yaml) | [`config/z1.yaml`](config/z1.yaml) |

**UMIRobot.** Its [model](https://github.com/juanjqo/mujoco_stage/blob/main/robots/models/umirobot/README.md) is installed
with mujoco_stage (in `/usr/share`, instead of `/usr/local/share`, with its Debian package):

```shell
ros2 launch sas_robot_driver_mujoco robot_launch.py name:=umirobot model_path:=/usr/local/share/mujoco_stage/models/umirobot/scene.xml
```

**UMIRobot in a laboratory**, with realistic images ([`config/umirobot_laboratory.yaml`](config/umirobot_laboratory.yaml)). It needs a
GPU to be fast:

```shell
SHARE=$(ros2 pkg prefix --share sas_robot_driver_mujoco)
ros2 launch sas_robot_driver_mujoco robot_launch.py name:=umirobot config_file:=$SHARE/config/umirobot_laboratory.yaml model_path:=$SHARE/scenes/umirobot_laboratory/scene.xml
```

**UR3e and Unitree Z1.** Their models are in [mujoco_stage_robots](https://github.com/juanjqo/mujoco_stage_robots),
here cloned in the home folder:

```shell
ros2 launch sas_robot_driver_mujoco robot_launch.py name:=ur3e model_path:=$HOME/mujoco_stage_robots/models/universal_robots_ur3e/scene.xml
```

```shell
ros2 launch sas_robot_driver_mujoco robot_launch.py name:=z1 model_path:=$HOME/mujoco_stage_robots/models/unitree_z1/scene.xml
```

**UR3e in a warehouse, and Z1 in a laboratory**, with realistic images
([`config/ur3e_warehouse.yaml`](config/ur3e_warehouse.yaml) and [`config/z1_laboratory.yaml`](config/z1_laboratory.yaml)). When this package is built, `MUJOCO_ROBOTS_MODELS` must be the folder of the models of mujoco_stage_robots:

```shell
export MUJOCO_ROBOTS_MODELS=$HOME/mujoco_stage_robots/models
colcon build --packages-select sas_robot_driver_mujoco --cmake-force-configure
source install/setup.bash
```

```shell
SHARE=$(ros2 pkg prefix --share sas_robot_driver_mujoco)
ros2 launch sas_robot_driver_mujoco robot_launch.py name:=ur3e config_file:=$SHARE/config/ur3e_warehouse.yaml model_path:=$SHARE/scenes/ur3e_warehouse/scene.xml
```

```shell
SHARE=$(ros2 pkg prefix --share sas_robot_driver_mujoco)
ros2 launch sas_robot_driver_mujoco robot_launch.py name:=z1 config_file:=$SHARE/config/z1_laboratory.yaml model_path:=$SHARE/scenes/z1_laboratory/scene.xml
```

### Launch arguments

| Argument | Default | |
|---|---|---|
| `model_path` | required | The MJCF file of the scene |
| `name` | `ur3e` | The name of the node, which is also the prefix of its topics |
| `config_file` | `config/<name>.yaml` of this package | The [parameters](#parameters) of the robot |
| `client` | `false` | Also start the [client](#a-client-in-python) that moves the robot |
| `headless` | `false` | Run without a window |
| `gui` | `true` | Show the GUI of the window |
| `renderer` | that of `config_file` | The renderer of the window: `classic` or `filament` |
| `shadows`, `reflections` | those of `config_file` | Draw them in the window |

### Topics

They are those of any SAS driver, with the angles in radians. The main ones:

| Topic | |
|---|---|
| `/<name>/get/joint_states` | The positions, velocities and torques of the joints |
| `/<name>/set/target_joint_positions` | The target positions of the joints |

```shell
ros2 topic echo /umirobot/get/joint_states
```

```shell
ros2 topic pub --once /umirobot/set/target_joint_positions std_msgs/msg/Float64MultiArray "data: [0.5, 0.6, -0.6, 0.8, 1.0]"
```

## A client in Python

[`scripts/joint_interface_example.py`](scripts/joint_interface_example.py) moves all the joints of a robot around the positions where
it finds them, with a `RobotDriverClient` of SAS. It is a starting point for your own controller: the same code works with a real
robot that has a SAS driver, so try it here first.

It needs the Python bindings of SAS (`pip install marinholab-sas-core`), which the Docker image has. The launch argument
`client:=true` starts it with the driver. To start it on its own, with the driver running:

```shell
ros2 run sas_robot_driver_mujoco joint_interface_example.py --ros-args -p robot_name:=umirobot
```

| Parameter | Default | |
|---|---|---|
| `robot_name` | `ur3e` | The name of the node of the driver, which is the prefix of its topics |
| `amplitude` | `15.0` | Amplitude of the motion of each joint, in degrees (within its limits) |
| `period` | `6.0` | Period of the motion, in seconds |

It is based on the
[example](https://github.com/MarinhoLab/sas_ur_control_template/blob/main/scripts/joint_interface_example.py) of
sas_ur_control_template, by Murilo M. Marinho.

## Your own scene

`model_path` is any MuJoCo model ([MJCF](https://mujoco.readthedocs.io/en/stable/XMLreference.html)), with everything that the
simulation needs: the robots, the objects, the materials, the lights and the point of view of the window. To use yours:

1. Write the scene, or make it in the [editor](https://github.com/juanjqo/mujoco_stage/blob/main/docs/gui.md) of
   mujoco_stage. Each joint of the robot needs an actuator.
   [`scenes/umirobot_laboratory/scene.xml`](scenes/umirobot_laboratory/scene.xml) is a basic example, with comments, to copy and
   change. In it, `umirobot/umirobot.xml` is the model of the robot: when this package is built, `umirobot` is made a link to its folder in
   mujoco_stage. In your own folder, write the path of your robot.
2. Copy a file of [`config`](config), and write in it the names and the limits of the joints of your robot.
3. Give both files to the driver:

```shell
ros2 launch sas_robot_driver_mujoco robot_launch.py name:=my_robot model_path:=<scene.xml> config_file:=<my_robot.yaml>
```

`renderer: "filament"`, in the parameters, draws the scene with realistic images. `robot_material` and `robot_color` change the look of
the robot without changing its model, e.g., the Z1 of [`config/z1_laboratory.yaml`](config/z1_laboratory.yaml), of brushed metal.

![The UMIRobot on a table, in a laboratory, drawn with Filament](docs/images/umirobot_laboratory.jpg)

### Assets of mujoco_stage

The [assets](https://github.com/juanjqo/mujoco_stage/blob/main/docs/scene_builder.md#assets) of
mujoco_stage (furniture, floors and complete environments) can be added to the scene in the parameters:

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

## Parameters

They are in the file given by `config_file`. `model_path`, `headless` and `gui` are always those of the launch arguments.

| Parameter | | |
|---|---|---|
| `model_path` | required | The MJCF file of the scene |
| `robot_joint_names` | required | The joints of the robot, in the order of `q` |
| `joint_limits_min`, `joint_limits_max` | required | Joint limits, in degrees |
| `thread_sampling_time_sec` | required | Period of the control loop of `RobotDriverROS` |
| `home_keyframe` | optional (`""`) | Keyframe to start from (`""`: the initial state of the model) |
| `headless` | optional (`false`) | Run without a window |
| `gui` | optional (`true`) | Show the GUI of the window |
| `renderer` | optional (`"classic"`) | The renderer of the window: `"classic"` (the one of MuJoCo), or `"filament"`, for realistic images, which needs a GPU to be fast. If [Filament](https://github.com/juanjqo/mujoco_stage/blob/main/docs/installation.md#realistic-images-filament) is not available, the classic one is used, and the *Messages* panel says so |
| `robot_material` | optional (`""`: those of the model) | What the robot looks made of, with the renderer `"filament"`: `"polished_metal"`, `"brushed_metal"`, `"metallic_paint"`, `"glossy_plastic"`, `"matte_plastic"`, `"rubber"` or `"crystal"` (transparent). It is for all its links, which keep their colors |
| `robot_color` | optional (those of the model) | `[red, green, blue, opacity]`, from `0.0` to `1.0`: one color for all the links of the robot |
| `shadows`, `reflections` | optional (`false`) | Draw them in the window (faster without them if there is no GPU) |
| `window_width`, `window_height` | optional (`1280`, `920`) | Size of the window, in screen coordinates |
| `asset_names` | optional (none) | [Assets](#assets-of-mujoco_stage) added to the scene |
| `reference_frame_names` | optional (none) | The [reference frames](#reference-frames) |
| `reference_frames_publish_period` | optional (`0.01`) | Period of the `get/pose` topics of the reference frames, in seconds |

## Reference frames

Reference frames are drawn in the scene, without physics (e.g., to show a desired pose), and each has a
[`sas::ObjectServer`](https://github.com/SmartArmStack/sas_common), as an object in a real setup would have:

- `/<node name>/<frame>/get/pose` (`geometry_msgs/PoseStamped`): the pose of the frame in the world, published every
  `reference_frames_publish_period`.
- `/<node name>/<frame>/set/pose` (`geometry_msgs/PoseStamped`): moves the frame (a `sas::ObjectClient`, or any
  publisher). The quaternion must be unit.

![The UR3e, with the trails of two reference frames](docs/images/ur3e_gui.gif)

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

## License

[LGPL-3.0-or-later](LICENSE), which supplements the [GPL-3.0](COPYING).
