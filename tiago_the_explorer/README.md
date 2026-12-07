# Authors
Manh Vu Duong
Alejandro


## How to run
Make sure MongoDB is running. In every new terminal, first run: `source ~/ros2_ws/install/setup.bash`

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

**GOAL**
Then drive the robot around with the keyboard.
Once all objects are found,
Stop sending keyboard commands, then the robot switches to patrolling on its own.