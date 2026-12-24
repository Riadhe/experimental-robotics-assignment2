# Planned Treasure Hunt — ROS 2 + PlanSys2
 
A mobile robot looks for a treasure in a world with four ArUco markers. Each marker gives a **clue**: where other clues are, where the key is, where the treasure is. The robot does not know the hunt in advance: it **plans with PDDL (PlanSys2)** using only what it knows, executes the plan, updates its knowledge with the new clues, and **replans** until it can reach the treasure with the key.
 
Navigation uses **Nav2** on a map made with slam_toolbox. Markers are detected with OpenCV (detector reused from Assignment 1).
 
Experimental Robotics Laboratory, Assignment 2. University of Genova.
 
## Demo
 
![Simulation demo](docs/simulation_demo.gif)
 
[Full simulation video (2× speed)](docs/simulation_2x.mp4)
 
## The Hunt
 
| Location | Waypoint (x, y) | Marker |
|---|---|---|
| start | (0, −2) | – |
| A | (−6, −6) | 1 |
| B | (6, 6) | 2 |
| C | (6, −6) | 3 |
| D | (−6, 6) | 4 |
 
At the beginning the robot only knows that there is a clue in **A**. The clues are given by an **oracle** node (service `/get_clue`) from `clues.yaml`. They are **never hard-coded**: the same code solves any other `clues.yaml`.
 
## Architecture
 
```mermaid
flowchart TB
    MC["mission_controller<br/>(replanning loop)"]
    subgraph PS2["PlanSys2"]
        DE["Domain Expert<br/>treasure_domain.pddl"]
        PE["Problem Expert<br/>(knowledge base)"]
        PL["Planner<br/>(KAIROS)"]
        EX["Executor<br/>(plan → behaviour tree)"]
    end
    subgraph ACT["Action performers"]
        MV["move_to"]
        SM["search_marker"]
        RC["read_clue"]
        PK["pick_key"]
        CT["claim_treasure"]
    end
    NAV["Nav2 + AMCL<br/>(our map)"]
    DET["aruco_detector"]
    OR["oracle /get_clue"]
    SIM["Gazebo: erl1 robot<br/>in treasure_world"]
 
    MC --> PE
    MC --> PL
    MC --> EX
    EX --> ACT
    MV -- navigate_to_pose --> NAV
    NAV -- cmd_vel --> SIM
    SIM -- camera --> DET
    DET -- /aruco/detections --> SM
    SM -- cmd_vel --> SIM
    SM -- which location is this marker? --> OR
    RC -- clue --> OR
    RC -- new facts --> PE
    PK -- key here? --> OR
    CT -- treasure here? --> OR
```
 
| Node | Role |
|---|---|
| `mission_controller` | Fills the knowledge base with the initial state, then runs the replanning loop (below) with the PlanSys2 clients. |
| `move_to_action` | Sends the waypoint of the destination (`locations.yaml`) to Nav2 `navigate_to_pose`. Progress = 1 − remaining distance / initial distance. |
| `search_marker_action` | Rotates in place. For each new marker seen, asks the oracle which location it belongs to: if it is the marker of this location, centers it in the image and publishes its ID on `/hunt/marker_id`; otherwise ignores it and keeps searching. |
| `read_clue_action` | Asks the oracle for the clue of the detected marker and adds the new facts to the knowledge base. |
| `oracle_check_action` | Runs twice, as `pick_key` and `claim_treasure`: checks with the oracle that the key / the treasure is really here. |
| `aruco_detector` | ArUco detection (C++, OpenCV), from Assignment 1. |
 
All action performers are `plansys2::ActionExecutorClient` lifecycle nodes, written in C++.
 
## PDDL Domain
 
The reference domain `treasure_domain.pddl` of the `treasure_hunt` package is used **without changes**: durative actions, types `robot` and `location`.
 
| Action | Conditions | Effects |
|---|---|---|
| `move_to ?r ?from ?to` | `robot_free`, `robot_at ?from` | `robot_at ?to` |
| `search_marker ?r ?l` | `robot_free`, `target ?l`, `robot_at ?l` | `marker_in_view ?r ?l` |
| `read_clue ?r ?l` | `robot_at ?l`, `marker_in_view ?r ?l` | `clue_read ?l` |
| `pick_key ?r ?l` | `key_at ?l`, `robot_at ?l`, `marker_in_view ?r ?l` | `has_key ?r` |
| `claim_treasure ?r ?l` | `treasure_at ?l`, `has_key ?r`, `robot_at ?l`, `marker_in_view ?r ?l` | `treasure_found` |
 
`robot_free` makes the robot do one action at a time.
 
## Knowledge Base
 
**Initial state**, written by the mission controller. The locations are read from `locations.yaml`, so nothing is hard-coded:
 
```
instances: rosbot - robot;  start a b c d - location
facts:     (robot_at rosbot start) (robot_free rosbot) (target a)
```
 
**Updates while the robot works:**
 
- The **executor** applies the effects of each action, for example `(robot_at rosbot c)` and `(clue_read c)`.
- **`read_clue`** translates the answer of the oracle into new facts. Locations are written in lower case.
 
| Oracle answer | Facts added |
|---|---|
| `clue_locations = [C]` (also `"B,D"`) | `(target c)` |
| `key_location = B` | `(key_at b) (target b)` |
| `treasure_location = D` | `(treasure_at d) (target d)` |
 
## Mission Controller
 
```mermaid
flowchart TB
    A["goal: (treasure_found)"] --> B{plan?}
    B -- yes --> C["execute"] --> D(["treasure found"])
    B -- no --> E["unread = target ∧ ¬clue_read"]
    E --> F{empty?}
    F -- yes --> G(["fail: the hunt cannot be completed"])
    F -- no --> H["goal: ∧ (clue_read l)<br/>plan + execute"]
    H -- read_clue added new facts --> A
```
 
The real goal is always `(treasure_found)`. If the planner cannot reach it yet, the robot does not know enough. It then explores: it reads **all** the known clues that it has not read yet, in one plan, and tries the real goal again.
 
If a plan fails, for example because a marker is not found, the failed action leaves its "at start" effects without its "at end" ones. The controller puts `(robot_free)` and `(robot_at)` back to the last known location and replans, up to 3 times.
 
## Example Plans
 
### Default hunt (`clues.yaml`): about 2 min 50 s
 
| Step | KB before | `(treasure_found)` plannable? | Plan |
|---|---|---|---|
| 1 | `(target a)` | no → explore `a` | `move_to start a` · `search_marker a` · `read_clue a` |
| 2 | + `(clue_read a) (target c)` | no → explore `c` | `move_to a c` · `search_marker c` · `read_clue c` |
| 3 | + `(clue_read c) (key_at b) (target b) (treasure_at d) (target d)` | **yes** | `move_to c b` · `search_marker b` · `pick_key b` · `move_to b d` · `search_marker d` · `claim_treasure d` |
 
The order "B before D" was not written by hand: the planner found that `claim_treasure` needs `has_key`, and only `pick_key b` gives it.
 
### Another hunt (`config/clues_variant.yaml`): 5 min 50 s
 
A → clues in **B and D**; B → treasure in **C**; D → the key is here.
 
| Step | New facts | Plan |
|---|---|---|
| 1 | `(target a)` | `move_to start a` · `search_marker a` · `read_clue a` |
| 2 | `(target b) (target d)` | **one plan for both clues**: `move_to a b` · `search_marker b` · `read_clue b` · `move_to b d` · `search_marker d` · `read_clue d` |
| 3 | `(treasure_at c) (key_at d)` | `pick_key d` · `move_to d c` · `search_marker c` · `claim_treasure c` |
 
In step 3 the robot takes the key **without moving or searching**: it is still at D with the marker in view. The planner uses what it already knows.
 
## Design Choices and Changes to the Given Packages
 
| Problem | Solution |
|---|---|
| No `/scan` topic: the lidar bridge is commented out in `spawn_assignment2.launch.py` | Our launch file starts a `ros_gz_bridge` for `/scan`; the professor's file is not modified |
| The map in `ros2_navigation` is of last year's world | New map of `treasure_world` with slam_toolbox (`maps/treasure_map`) |
| slam_toolbox puts the origin of `map` where the robot starts (world (0, −2)), while `locations.yaml` uses world coordinates | Map origin shifted by −2 m in y (`origin: [-9.894, -9.891, 0]`), AMCL initial pose (0, −2): map frame = world frame |
| In `treasure_world.sdf` all boxes have yaw −0.709: some markers face the wall | Yaw changed in `erl1/worlds/treasure_world.sdf` (table below) |
| Which marker is at which location? | Not hard-coded: `search_marker` asks the oracle the location of each marker it sees |
| Nav2 too slow for the demo (0.22 m/s) | `max_vel_x` 0.45 m/s, `max_vel_theta` 1.0 rad/s (robot limits 0.5 / 1.0); search rotation 0.7 rad/s |
| POPF crashes (signal 11) in this PlanSys2 version (Jazzy) | KAIROS, the default temporal solver of PlanSys2, same domain (`config/plansys2_params.yaml`) |
| New PlanSys2 API: clients need a node (`PlannerClient(node)`); the lecture example `plansys_interface` does not compile | Clients created with `shared_from_this()` |
 
**Marker boxes** (`treasure_world.sdf`, yaw in rad):
 
| Box | Location | Original yaw | New yaw |
|---|---|---|---|
| `aruco_box_1` | A | −0.70923 | −2.3679 |
| `aruco_box_2` | B | −0.70923 | 0.70923 |
| `aruco_box_3` | C | −0.70923 | −0.70923 (unchanged) |
| `aruco_box_4` | D | −0.70923 | 2.3679 |
 
## Real Robot (ROSbot)
 
The same nodes and PDDL domain were also run on the real ROSbot (`rosbot_3`) in the lab, and the full mission completed (A → C → B with the key → treasure in D). Only configuration changes:
 
| Problem on the real robot | Solution |
|---|---|
| Laptop and robot clocks differ (Nav2 rejects TF older than 0.5 s) | Laptop clock aligned to the robot until `ros2 topic delay /rosbot_3/scan` ≈ 0.02 s |
| Frames prefixed (`rosbot_3/odom`, `rosbot_3/base_link`), topics namespaced | `config/rosbot/` copies of the slam_toolbox, AMCL and Nav2 configs |
| slam_toolbox dropped every scan (odometry TF only at 5 Hz over WiFi) | `scan_queue_size: 20` |
| Raw camera images blocked the lidar and TF over WiFi | Detector on `compressed` images |
| ~30 nodes starting at once delayed the robot's TF | Nav2 started first, then `hunt_rosbot.launch.py nav2:=false` |
| No path out of the start pose in a small arena | `inflation_radius` 0.3, `robot_radius` 0.18, slow speeds (0.12 m/s) |
| Camera delay: the robot turned past the marker while centering | `search_marker` turns back towards the side where the marker was last seen |
 
Lab map in `maps/lab_map`, waypoints in `config/rosbot/locations_lab.yaml` (measured with `tf2_echo map rosbot_3/base_link`).
 
```bash
# T1, T2: AMCL and Nav2 (config/rosbot), then
ros2 launch erl2_treasure_hunt hunt_rosbot.launch.py nav2:=false start_delay:=15.0
```
 
## Repository Structure
 
```
src/
├── erl1/                       # Simulation (course): robot, treasure_world (marker yaw fixed)
├── treasure_hunt_assignment2/  # Course: oracle, GetClue.srv, clues.yaml, locations.yaml, PDDL domain
├── ros2_navigation/            # Course: slam_toolbox / AMCL / Nav2 configs (used for mapping)
├── erl1_interfaces/            # Detection messages (Assignment 1)
├── erl1_perception/            # ArUco detector (Assignment 1)
└── erl2_treasure_hunt/         # This assignment
    ├── src/                    # 4 action executables + mission_controller (C++)
    ├── launch/                 # hunt.launch.py (simulation), hunt_rosbot.launch.py, actions.launch.py
    ├── config/                 # amcl, Nav2, PlanSys2 params, clues_variant.yaml
    │   └── rosbot/             # real-robot configs and lab waypoints
    └── maps/                   # treasure_map (simulation), lab_map (lab)
docs/                           # demo GIF and video
```
 
## Requirements
 
- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic
 
```bash
sudo apt install 'ros-jazzy-plansys2-*' 'ros-jazzy-nav2*' ros-jazzy-slam-toolbox \
  ros-jazzy-ros-gz ros-jazzy-robot-localization ros-jazzy-xacro \
  ros-jazzy-cv-bridge ros-jazzy-image-transport libopencv-contrib-dev libyaml-cpp-dev
```
 
If Nav2 fails with `symbol lookup error`, upgrade all `ros-jazzy-*` packages (partial upgrade).
 
## Build
 
```bash
mkdir -p ~/erl2_ws && cd ~/erl2_ws
git clone https://github.com/Riadhe/experimental-robotics-assignment2.git .
colcon build
source install/setup.bash
```
 
## Run
 
Everything in one launch: simulation, Nav2, PlanSys2, oracle, detector, actions. The mission starts after 20 s:
 
```bash
ros2 launch erl2_treasure_hunt hunt.launch.py
```
 
With another hunt:
 
```bash
ros2 launch erl2_treasure_hunt hunt.launch.py clues:=/path/to/clues.yaml
# e.g. clues:=$HOME/erl2_ws/src/erl2_treasure_hunt/config/clues_variant.yaml
```
 
Options: `rviz:=false`, `start_delay:=30.0`.
 
To follow the hunt:
 
```bash
ros2 run rqt_image_view rqt_image_view     # /marker_image: marker found
ros2 run plansys2_terminal plansys2_terminal
> get problem predicates                     # current knowledge base
```
 
### Remaking the map
 
```bash
ros2 launch erl1 spawn_assignment2.launch.py
ros2 run ros_gz_bridge parameter_bridge /scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan --ros-args -p use_sim_time:=true
ros2 launch ros2_navigation mapping.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run nav2_map_server map_saver_cli -f treasure_map --ros-args -p use_sim_time:=true
```
 
Then shift the origin y of the yaml by −2 (start pose of the robot).
 
## Author
 
**Riadh Bahri**, MSc Robotics Engineering, University of Genova
 