# SSY236 Final Project: bin picking with TIAGo

TIAGo explores a room, finds two bins, infers which one is full and which one is empty, and moves the
parts of the full bin to the empty one. It decides which part to pick with Prolog rules and a decision
tree learned from its own picks.

**Authors:** Manh Vu Duong, Cristian Alejandro Garcia Mendoza

**Video:** _add the YouTube link here_

All commands below are for bash on **Ubuntu 22.04** (native, WSL2 or Docker) with **ROS 2 Humble**.
Run them in order; each section ends with a check. With Docker, run everything inside the container and
omit `sudo` when you are root.

## 1. Install the dependencies

ROS 2 Humble must already be installed in `/opt/ros/humble`
([instructions](https://docs.ros.org/en/humble/Installation.html)).

### 1.1 ROS and system packages

```bash
sudo apt update
sudo apt install -y git curl gnupg build-essential python3-colcon-common-extensions python3-pip \
  ros-humble-tiago-gazebo ros-humble-tiago-navigation ros-humble-tiago-2dnav ros-humble-tiago-moveit-config \
  ros-humble-tiago-description ros-humble-launch-pal ros-humble-pal-gazebo-worlds \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-dev ros-humble-gazebo-msgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-moveit-ros-move-group ros-humble-moveit-planners-ompl ros-humble-moveit-ros-visualization \
  ros-humble-behaviortree-cpp ros-humble-vision-msgs ros-humble-rviz2 ros-humble-xacro \
  libfmt-dev swi-prolog-nox python3-numpy python3-scipy python3-sklearn python3-yaml python3-tk
```

### 1.2 Python packages

```bash
pip3 install pyswip==0.2.10 pymongo
```

### 1.3 MongoDB 7 (knowledge base)

```bash
curl -fsSL https://www.mongodb.org/static/pgp/server-7.0.asc | sudo gpg --dearmor -o /usr/share/keyrings/mongodb-server-7.0.gpg
echo "deb [ arch=amd64,arm64 signed-by=/usr/share/keyrings/mongodb-server-7.0.gpg ] https://repo.mongodb.org/apt/ubuntu jammy/mongodb-org/7.0 multiverse" | sudo tee /etc/apt/sources.list.d/mongodb-org-7.0.list
sudo apt update && sudo apt install -y mongodb-org
sudo mkdir -p /data/db && sudo chown $USER /data/db
```

**Check:** `swipl --version` prints 8.4 or newer, `mongosh --version` prints a version, and
`python3 -c "import pyswip, pymongo, sklearn"` prints nothing.

## 2. Get the workspace

The repository is the `src` folder of the workspace and contains the course packages
(`ssy236-dependencies`). `BehaviorTree.ROS2` and `gazebo_models` are submodules.

```bash
mkdir -p ~/ros2_ws
git clone https://github.com/superrmanh/DecisionMakingForAutonomousSystems.git ~/ros2_ws/src
cd ~/ros2_ws/src
git submodule update --init BehaviorTree.ROS2
git submodule update --init --depth 1 gazebo_models
touch gazebo_models/COLCON_IGNORE
```

If you only have the zip file of the project, clone the repository as above and replace
`~/ros2_ws/src/Project_pkg` with the content of the zip file.

**Check:** `ls ~/ros2_ws/src/BehaviorTree.ROS2 ~/ros2_ws/src/gazebo_models` shows files in both folders.

## 3. Build

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
MAKEFLAGS=-j4 colcon build --executor sequential --packages-up-to tiago_bin_picking gazebo_bbox_plugin
```

`-j4` keeps the compiler from running out of memory (about 1 GB per job); use `-j2` with less than 8 GB.

**Check:** the summary reports no failed packages, and after `source install/setup.bash` the command
`ros2 pkg list | grep -c bin_picking` prints 5.

## 4. Run

### 4.1 Environment (in every new terminal)

```bash
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:$HOME/ros2_ws/src/gazebo_models
source ~/ros2_ws/install/setup.bash
```

### 4.2 Start MongoDB (once)

```bash
pgrep -x mongod || mongod --dbpath /data/db --fork --logpath /tmp/mongod.log
```

### 4.3 Start the task

```bash
ros2 launch tiago_bin_picking bin_picking.launch.py start_tree:=true
```

The main launch defaults to `omni_base`. It loads PAL's `omni_base_2dnav` public simulation profile
with front and rear costmap scans and a rectangular footprint. SLAM uses the front scan. The local
planner and velocity smoother allow lateral motion up to 0.25 m/s. Docking can strafe to correct
small offsets. Pass `base_type:=pmb2` to use the differential base and the local `nav2_params.yaml`.

The command starts Gazebo, Nav2 with SLAM, MoveIt, RViz, the knowledge base, all nodes of the project and the
monitor window; the task begins after 60 s. The decision tree is trained from the dataset of the package
the first time, so there is nothing else to prepare.

To start the task by hand, leave out `start_tree:=true` and run this in a second terminal once the robot
has tucked its arm (about 60 s):

```bash
ros2 action send_goal /behaviour_tree_server btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: BinPicking}"
```

| Argument | Default | Meaning |
|---|---|---|
| `base_type` | `omni_base` | omnidirectional TIAGo, or `pmb2` for the differential base |
| `start_tree` | `false` | start the task automatically |
| `part_count` | `7` | parts dropped into the source bin |
| `part_seed` | `-1` | seed of the part poses (negative: different in every run) |
| `gzclient`, `rviz`, `monitor` | `True` | show Gazebo, RViz and the monitor; set all three to `False` without a display |
| `reset_kb` | `true` | empty the knowledge base before starting |

On a slow computer, raise `task_delay` (25) and `tree_delay` (60), both in seconds.

**Check:** `ros2 service list | grep bin_picking` lists `/bin_picking/reason`, `/bin_picking/select_part`,
`/bin_picking/learn` and `/bin_picking/inspect_bin`.

Stop with Ctrl+C. If a process of an earlier run is left: `pkill -9 gzserver; pkill -9 gzclient`.

## 5. Where each task is solved

### T01: inference node with Prolog and an ontology

| Subtask | File |
|---|---|
| Ontology (PhysicalObject > Container > Bin > MediumBin, ...) | `bin_picking_reasoning/knowledge/bin_picking.owl` |
| Prolog predicates (`instance_of/2`, `is_target_bin/1`, `blocked/1`, `in_contact/2`, `graspable/1`, `pick_candidate/1`, ...) | `bin_picking_reasoning/knowledge/bin_picking_rules.pl` |
| Inference at runtime from perception, stored in the knowledge base | `bin_picking_reasoning/bin_picking_reasoning/reasoner_node.py` |

While the system runs:

```bash
ros2 service call /bin_picking/reason std_srvs/srv/Trigger
mongosh --quiet bin_picking_store --eval 'db.knowledge_base.find()'
```

### T02: learning node (decision tree)

**Problem:** predict from the state of a part whether picking it will succeed.
**Observations:** 17 features of the part (tilt, contacts with other parts, position in the bin, ...).
**Decision:** which part is picked next.

`bin_picking_reasoning/bin_picking_reasoning/part_selector_node.py` stores the result of every pick and
trains the tree; `train_part_selector.py` has the training and its evaluation: 5-fold cross-validated
accuracy, precision, recall, f1 and confusion matrix. The dataset
(`bin_picking_reasoning/data/pick_dataset.csv`) has 661 picks made in the simulation.

Evaluate the tree without running the simulation:

```bash
ros2 run bin_picking_reasoning train_part_selector
```

Train it again with the picks recorded since, while the system runs:

```bash
ros2 service call /bin_picking/learn std_srvs/srv/Trigger
```

**Connection with T01 (optional):** the tree is translated to Prolog clauses of `learned_pickable/1`
(`tree_export.py`), which the rule `pick_candidate/1` uses. The learned files are in `~/.ros/bin_picking`;
delete that folder to go back to the dataset of the package.

### T03: perception-action loop with grasping

| Subtask | File |
|---|---|
| Behaviour tree of the task | `tiago_bin_picking/behaviour_trees/bin_picking_tree.xml` |
| Perception of bins and parts with the head RGB-D camera | `bin_picking_perception/bin_picking_perception/bin_inspector_node.py` |
| Manipulation: arm motions, pick and place with MoveIt | `bin_picking_manipulation/bin_picking_manipulation/manipulation_node.py` |
| Grasping (optional) | `grasp_planner.py` and `sim_grasp_node.py` in the same folder |

## 6. Packages

| Package | Content |
|---|---|
| `tiago_bin_picking` | behaviour tree, its nodes, simulation world, models and launch files |
| `bin_picking_perception` | detection and tracking of the parts in a bin |
| `bin_picking_reasoning` | ontology, Prolog rules, learning node and dataset |
| `bin_picking_manipulation` | grasp planning, pick and place |
| `bin_picking_interfaces` | messages, services and actions |
