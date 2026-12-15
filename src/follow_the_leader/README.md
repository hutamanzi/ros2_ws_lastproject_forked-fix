# Follow the Leader — ROS 2 Jazzy (Gazebo Harmonic & Real TurtleBot3)

Autonomes LiDAR-basiertes Folgesystem für zwei TurtleBot3-Burger-Roboter in ROS 2 Jazzy.

## Architektur

- **Leader (`tb3_1`)**: manuelle Steuerung via `teleop_twist_keyboard` auf `/tb3_1/cmd_vel`.
- **Follower (`tb3_2`)**: abonniert ausschließlich seinen eigenen 2D-LiDAR (`/tb3_2/scan`), transformiert die Messpunkte per TF2 (`tb3_2/base_scan` → `tb3_2/base_link`), führt Clusterbildung, Ego-Motion-kompensiertes Tracking und eine geometrische Mittelpunktkorrektur (`leader_radius`) durch und regelt `/tb3_2/cmd_vel` per P-Regler.
- **Kein Cheating**: Die Leader-Odometrie oder Leader-TF2-Frames werden nicht für die Regelung verwendet.

## Build

```bash
colcon build --packages-select follow_the_leader
source install/setup.bash
```

## 1. Start in Gazebo Harmonic

### Basisaufgabe (direktes Folgen)

```bash
ros2 launch follow_the_leader follow_simulation.launch.py
```

### Erweiterung (Entenzug / Wegpunkt-Trajektorie aus LiDAR-Beobachtungen)

```bash
ros2 launch follow_the_leader follow_simulation.launch.py follow_mode:=duck_train
```

### Leader steuern (zweites Terminal)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/tb3_1/cmd_vel
```

### Follower manuell stoppen / starten (Not-Stopp-Service)

```bash
ros2 service call /follower_controller/enable std_srvs/srv/SetBool "{data: false}"
ros2 service call /follower_controller/enable std_srvs/srv/SetBool "{data: true}"
```

### Sollabstand live anpassen

```bash
ros2 param set /follower_controller desired_distance 0.80
```

## 2. Praxistest mit realen TurtleBot3-Robotern

Auf dem Follower-Roboter startet `follow.launch.py` aus Sicherheitsgründen standardmäßig deaktiviert (`start_enabled:=false`) und mit `use_twist_stamped:=true` (ROS 2 Jazzy `turtlebot3_node`):

```bash
ros2 launch follow_the_leader follow.launch.py \
  scan_topic:=/scan \
  cmd_vel_topic:=/cmd_vel \
  base_frame:=base_link \
  odom_frame:=odom \
  use_twist_stamped:=true \
  start_enabled:=false
```

Vor dem Aktivieren prüfen:
1. `ros2 topic echo /scan --once` (LiDAR liefert Daten?)
2. `ros2 run tf2_ros tf2_echo base_link base_scan` (TF2-Transformation vorhanden?)
3. Freie Fläche sicherstellen und Follower freigeben:

```bash
ros2 service call /follower_controller/enable std_srvs/srv/SetBool "{data: true}"
```

## Unit-Tests (ohne Gazebo ausführbar)

```bash
python3 -m unittest discover -s src/follow_the_leader/test -v
```
