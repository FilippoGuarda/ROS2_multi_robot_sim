# ROS2_multi_robot_sim

Targets **ROS 2 Lyrical** (Ubuntu 26.04) with **Gazebo** (the `ros_gz` stack; Gazebo Classic is no longer used).

# Warning!!
Everything here is still a big work in progress, the project originally started from a fork of Victoria Tuck's [Multi Robot Task Allocation Stack](https://github.com/victoria-tuck/multi-robot-task-allocation-stack)! made specifically for WSL2 on windows.
But now it is being reworked from the ground up since the use case is different and not completely compatible with the original project.
If you want to use wsl, it takes as a given that the WSL2 environment is set up and that `nvidia-smi` is posting on the command line.
The SMRTA allocation is just vestigial as in the finished project the allocation will be executes as the first step of a modified SPADES algorithm.


## Hardware requirements
- NVIDIA discrete GPU (for gazbeo)
- Diplay should use NVIDA and not integrated graphics
- Docker installed (docker and nvidia-docker)
- https://docs.docker.com/engine/install/ubuntu/
- https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html

## Installation
This documentation is for the `main` branch of `ROS2_multi_robot_sim` repository.

To setup the Multi robot costmap plugin, first add the submodules by running
```bash

git submodule init
git submodule update --recursive
```

Then, from the `docker` folder, build and start the container. The service builds
`wsl.dockerfile`; on native Linux set `dockerfile: docker/ubuntu.dockerfile` in `docker-compose.yml`.
``` bash
docker compose up -d --build
docker exec -it fleet_simulator bash
```

Inside the container, build the workspace and source it:
``` bash
cd /home/workspace
colcon build --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release --symlink-install
source ~/.bashrc
```

Finally, to give the container permission to use the graphics of the host machine, run the following **on the host**:
``` bash
xhost +
```

### SMrTa (optional)

Only the SMT task assignment node (disabled in the launch files) needs SMrTa. Inside the container:
``` bash
cd /home/workspace/src/SMrTa
pip install --break-system-packages -r requirements.txt .
cd bitwuzla
pip install --break-system-packages .
```

## Running the Code

Gazebo and the navigation stack can also be started together:
```
ros2 launch multi_robot_sim unified_sim_launch.py
```
Add `headless:=true use_rviz:=false` to run without any window.
Then run the code in the following sequence. 

1. To launch the gazebo environment with the robots inside it

```
rgazebo
```
Alternatively, you can launch a specific input file with 
```
ros2 launch aws_robomaker_hospital_world hospital.launch.py input_file:=<input_file_path>
```


Note: After this step, the Gazebo environment should the robots (which are in the middle of blue circles). Upon start-up, the robot installation will occasionally fail. If this occurs, exit and rerun the above command.

2. To start the costmap fusion node

```
gcostmap
```

The global costmap can also be launched straight from 

```
ros2 launch multi_robot_costmap_plugin
multi_robot_costmap_launch.py
```

3. To launch the ROS2 navigation stack (to use its planners)

```
rsmrta
```
Example:
```
 ros2 launch multi_robot_sim test_multi_robot_launch.py input_file:=<input_file_path>
```

