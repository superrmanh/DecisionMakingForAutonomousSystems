# SSY236 Final Project: bin picking with TIAGo

**Authors:** Manh Vu Duong, Cristian Alejandro Garcia Mendoza

**Videos:**

- Good: 5 of 7 parts delivered (seed 4): https://youtu.be/2FqguImu_Ng
- Good: 6 of 7 parts delivered, recovering from failed grasps (seed 0): https://youtu.be/HEg8ptCmmgo
- Bad: no reachable grasp, nothing delivered (seed 12): https://youtu.be/bLYJdKEexd8
- Bad: robot stuck on the bin, run aborted (seed 0, second run): https://youtu.be/pISVl8Lyu9o

`videos/evaluation_results.csv` lists the 140 simulated picks of the evaluation: 103 succeeded (74 %).

TIAGo explores a room, infers which bin is full and which one is empty, and moves the parts to the empty
bin. Prolog rules and a decision tree learned from its own picks decide which part goes next.

## 1. Build

Copy the content of this folder into the `src` folder of a ROS 2 Humble workspace that already has
`BehaviorTree.ROS2`, `ssy236-dependencies` and `gazebo_models`. If anything is missing, see section 4.

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
MAKEFLAGS=-j4 colcon build --executor sequential --packages-up-to tiago_bin_picking gazebo_bbox_plugin
```

## 2. Run

In every new terminal:

```bash
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
source ~/ros2_ws/install/setup.bash
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:$HOME/ros2_ws/src/gazebo_models
```

Start MongoDB once:

```bash
pgrep -x mongod || mongod --dbpath /data/db --fork --logpath /tmp/mongod.log
```

**Everything with one command** (the task starts by itself after 60 s):

```bash
ros2 launch tiago_bin_picking bin_picking.launch.py start_tree:=true
```

**Without RViz:**

```bash
ros2 launch tiago_bin_picking bin_picking.launch.py start_tree:=true rviz:=False
```

**Start the task by hand:** launch without `start_tree:=true`, wait about 60 s until the arm is tucked, and
call the action server of the behaviour tree from a second terminal:

```bash
ros2 action send_goal /behaviour_tree_server btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: BinPicking}"
```

**Please wait after the launch:** with `start_tree:=true` the robot starts to move after 60 to 90 s, or later on a
slow computer. If it has still not moved after 3 minutes, send the command above by hand.

Other arguments: `part_seed:=4` (pose of the parts, random by default), `part_count:=7`, `gzclient:=False`,
`monitor:=False`, and `tree_delay:=120.0` for a slow computer.

## 3. Evaluate the decision tree

Prints the cross-validated accuracy, precision, recall, f1 and confusion matrix; no simulation is needed:

```bash
ros2 run bin_picking_reasoning train_part_selector
```

## 4. Install everything

If the workspace already runs the course assignments, this is enough:

```bash
sudo apt update && sudo apt install -y ros-humble-tiago-navigation ros-humble-nav2-bringup ros-humble-slam-toolbox \
  swi-prolog-nox python3-scipy python3-sklearn python3-tk
pip3 install pyswip==0.2.10
```

Everything from the start, for Ubuntu 22.04 with ROS 2 Humble in `/opt/ros/humble`:

```bash
# ROS, Gazebo, Prolog and Python packages
sudo apt update && sudo apt install -y git curl gnupg build-essential python3-colcon-common-extensions python3-pip \
  ros-humble-tiago-gazebo ros-humble-tiago-navigation ros-humble-tiago-2dnav ros-humble-tiago-moveit-config \
  ros-humble-tiago-description ros-humble-launch-pal ros-humble-pal-gazebo-worlds \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-dev ros-humble-gazebo-msgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-moveit-ros-move-group ros-humble-moveit-planners-ompl ros-humble-moveit-ros-visualization \
  ros-humble-behaviortree-cpp ros-humble-vision-msgs ros-humble-rviz2 ros-humble-xacro \
  libfmt-dev swi-prolog-nox python3-numpy python3-scipy python3-sklearn python3-yaml python3-tk
pip3 install pyswip==0.2.10 pymongo

# MongoDB 7
curl -fsSL https://www.mongodb.org/static/pgp/server-7.0.asc | sudo gpg --dearmor -o /usr/share/keyrings/mongodb-server-7.0.gpg
echo "deb [ arch=amd64,arm64 signed-by=/usr/share/keyrings/mongodb-server-7.0.gpg ] https://repo.mongodb.org/apt/ubuntu jammy/mongodb-org/7.0 multiverse" | sudo tee /etc/apt/sources.list.d/mongodb-org-7.0.list
sudo apt update && sudo apt install -y mongodb-org
sudo mkdir -p /data/db && sudo chown $USER /data/db

# Packages and models next to this project (ssy236-dependencies is the repository of the course)
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/BehaviorTree/BehaviorTree.ROS2.git
git clone https://github.com/alex-mitrevski/ssy236-dependencies.git
git clone --depth 1 https://github.com/osrf/gazebo_models.git && touch gazebo_models/COLCON_IGNORE
```

## Use of AI tools

We used Claude (Anthropic) extensively as a coding assistant: to write and debug code, run the simulation tests,
and draft this README.

The direction of the project was ours. We chose bin picking as the task and defined its scope: one type of cast
part, two bins, and a behaviour tree that explores, perceives, reasons, picks and places. We decided to build on an
existing perception pipeline, to plan the arm motions with MoveIt, and to combine Prolog rules with a decision tree
learned from the robot's own picks. We also set how strict a simulated grasp must be, kept the decision tree small
so that its rules stay readable, and asked for an evaluation over many simulated picks. We reviewed the results
throughout, asked for corrections when the behaviour was not convincing, and chose to report the failure cases
together with the successful runs.

AI assistance was crucial to this project. Most of the code was written with it: the Prolog rules, the Python nodes,
the decision tree and its training, and the simulation. It helped us meet all the coding goals of the project.
