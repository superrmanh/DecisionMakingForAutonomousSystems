# tiago_the_explorer : Exploration and Patrolling


## Authors
Manh Vu Duong

Cristian Alejandro Garcia Mendoza

##  youtube video link

**For task 1-5**

https://youtu.be/qJRZoSwDNDI

**Bonus Question 1:**
https://youtu.be/DKeO-5U3hGE

**Bonus Question 2:**
https://youtu.be/mhjcQz-QKnE


## How to run
Make sure MongoDB is running. In every new terminal, first run: `source ~/ros2_ws/install/setup.bash`

**sepreate terminal code for container for Manh**
```bash
~/Chalmers/ssy236_local/humble.sh

docker run -d --name ssy236-mongo -p 27017:27017 mongo:7

docker start ssy236-mongo

cd ~/ros2_ws && colcon build --symlink-install --packages-select gazebo_bbox_plugin && source install/setup.bash

cd ~/ros2_ws && colcon build --symlink-install --packages-select tiago_the_explorer && source install/setup.bash
```


**Before testing: clear the knowledge base**
```bash
python3 ~/ros2_ws/src/ssy236-dependencies/kb_interface/test/clear_kb.py
```

**Terminal 1: simulation (with navigation and SLAM)**
```bash
ros2 launch tiago_the_explorer tiago_gazebo.launch.py is_public_sim:=True base_type:=omni_base world_name:=custom_world navigation:=True slam:=True
```

**Terminal 2: knowledge base interface**
```bash
ros2 launch kb_interface kb_interface.launch.py
```

**Terminal 3: knowledge base state debugger**
```bash
python3 ~/ros2_ws/src/ssy236-dependencies/kb_interface/test/kb_state_debugger.py
```

**Terminal 4: behaviour tree executor**
```bash
ros2 launch tiago_the_explorer tree_executor.launch.xml
```

**Terminal 5: keyboard teleoperation**
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --remap cmd_vel:=/mobile_base_controller/cmd_vel_unstamped
```

**Terminal 6: start the behaviour tree**
```bash
ros2 action send_goal /behaviour_tree_server btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: Exploration}"
```

**GOAL:**

Then drive the robot around with the keyboard.

Once all objects are found

Stop sending keyboard commands, then the robot switches to patrolling on its own.


## Bonus 1: Own controller (no nav2 for patrolling)

Same steps as above (terminals 1–5). Only the last command changes:

```bash
ros2 action send_goal /behaviour_tree_server btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: ExplorationOwnController}"
```

Files: `src/behaviours/drive_to_object.cpp`, `include/tiago_the_explorer/behaviours/drive_to_object.hpp`, `behaviour_trees/exploration_tree_bonus.xml`.


## Bonus 2:Frontier

Same steps as above (terminals 1–4) skip terminal 5, run this command below 

```bash
ros2 action send_goal /behaviour_tree_server btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: ExplorationAutonomous}"
```

## AI use case:

Claude was used as a tutor and a reviewer to double check whether the assignment requirements were fulfilled or not.

Most of the tasks and implementations were written by myself, whereas Claude was used to refine the inconsistencies and go over the mistake and help to correct the errors if there were any, it was also used as a reference to help with how to do certain implementation when I got stuck, but only as a guide.

Claude was also used to help find similar work online and references.

Claude also helped with transcripts of the video.


