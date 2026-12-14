# Depot · Three autonomous warehouse robots

Three MiR100 mobile robots share a conveyor in a Gazebo warehouse. When a carton reaches the stop, the nearest idle robot collects it, heads straight toward its assigned rack when the route is clear, unloads, and returns home. Three moving carts cross the routes. Each robot uses its own live laser scans and SLAM map to steer around them.

**ROS 2 Jazzy · Gazebo Harmonic · SLAM Toolbox · RViz2 · Ubuntu 24.04**

![Gazebo view of the conveyor, three mobile robots and three receiving racks](depot-preview.png)

[Run the demo](#run-the-demo) · [Read the RViz view](#read-the-rviz-view) · [Carton transfer](#carton-transfer) · [Coordinates](#coordinates) · [Navigation](#navigation) · [Interfaces and ports](#interfaces-and-ports) · [Verification](#verification) · [Limitations](#limitations)

## Run the demo

Use Ubuntu 24.04 with a graphical desktop or WSL2 with WSLg. Follow the [ROS 2 Jazzy installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) to configure the ROS package repository. From the project root, run

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-slam-toolbox \
    ros-jazzy-sensor-msgs-py python3-numpy python3-yaml mesa-utils
source /opt/ros/jazzy/setup.bash
python3 run.py --rviz
```

On Windows, [Start Depot.cmd](Start%20Depot.cmd) runs the same command in a WSL distribution named `Ubuntu-24.04`. Install the packages inside that distribution first. Use system Python. No colcon build is needed.

The first launch downloads about 88 MB of versioned [Fuel models](#gazebo-fuel-credits) and checks their SHA-256 hashes. Keep `.cache/` locally for offline runs. The launcher generates the world there and starts Gazebo, the ROS bridge, three mappers, three controllers and the conveyor station. Allow time for the first scans and maps. A batch contains six cartons. Each launch prints a new random cart seed. To repeat a layout, pass its seed to the launcher. Timing and robot paths can still vary. Close Gazebo or press Ctrl+C to stop. Relaunch to reset both Gazebo and the ROS controllers.

| Command | View |
| --- | --- |
| `python3 run.py --rviz` | Gazebo and RViz together |
| `python3 run.py` | Gazebo only, with all sensors and mapping active |
| `python3 run.py --headless --rviz` | RViz only, useful for investigating routes |
| `python3 run.py --headless --rate 1.5` | No windows, target 1.5× real time. GPU lidar still needs a working renderer |
| `python3 run.py --rviz --seed 617` | Replay the cart motion shown in the screenshots |
| `python3 run.py --camera` | Adds Gazebo Transport cameras on `/overview` (1 Hz), `/pickup` and `/handoff` (4 Hz) |

## Read the RViz view

The fixed frame is `depot`. One grid square is one metre. Cyan, orange and green identify AMRs 1, 2 and 3. Each arrow shows body heading. Loaded robots drive in reverse, so the arrow can point back toward the belt.

| Display | What to look for |
| --- | --- |
| **Plan** | Bright line from the current estimate through the next steering target to the destination. A bend shows a local detour. The segment beyond the steering target is intent, not a reserved route. |
| **Trail** | Fainter trace of the last 90 estimated positions sampled at least 15 cm apart |
| **Laser** | Live color-coded range returns |
| **SLAM** | Occupied cells from that robot’s own map. AMR 1 is enabled initially. Enable the other layers individually to compare estimates. |
| **Vehicles and docks** | Robot state, carton number, pickup, racks and home markers |

Use the mouse wheel to zoom and **Measure** to check distances. Select **Publish Point** on the grid and run `ros2 topic echo /clicked_point` in a second terminal configured as below to inspect any coordinate. Clicking publishes a point for inspection only.

To watch a detour, try seed 617 and follow the green trail from pickup toward Rack C. The bright laser returns move with the cart. A SLAM grid can retain old positions while the agent updates its local obstacles from fresh rays.

## Carton transfer

| Pickup | Centered turn | Delivery |
| --- | --- | --- |
| ![Roller extension at pickup](docs/pickup.png) | ![Carton turning under the scanner](docs/turn.png) | ![Carton crossing onto Rack A](docs/handoff.png) |

[Watch the Gazebo close-ups](docs/transfer.mp4) from the same run. The clip cuts from the pickup camera to the receiving station.

The robot stops and aligns. A roller plate extends from the belt, the carton crosses at a constant height of 0.505 m and a centered turntable rotates the carton through 360° in four simulated seconds. The LiDAR sits above the load with supports on both sides. The carton’s swept diameter is about 49 cm inside a 51 cm opening. At the rack the plate extends again and the carton rolls to its assigned slot. The robot waits for retraction before departing.

## Coordinates

The open working floor spans **29.6 × 14.4 m**. Its origin is near the center of the original Depot. Positive x runs from the belt toward the racks and positive y points north. Values below are robot center targets in metres.

![First three loaded paths for seed 617, with moving cart corridors outlined in amber](docs/routes.svg)

| Target | x | y | Use |
| --- | ---: | ---: | --- |
| Pickup | −10.40 | 0.00 | All six cartons |
| Rack A | 8.20 | 5.05 | Cartons 1 and 4 |
| Rack B | 8.90 | −5.10 | Cartons 2 and 5 |
| Rack C | 11.95 | 0.20 | Cartons 3 and 6 |
| H1 | −6.60 | −4.90 | Cyan robot |
| H2 | −4.20 | 5.35 | Orange robot |
| H3 | 1.80 | −5.50 | Green robot |

Dots show moving positions sampled once per simulated second from Gazebo. The amber rectangles cover each cart’s entire travel. A path can cross one while the cart is at the other end. On the first trip to Rack C, the green robot reached (5.93, −1.91) m while passing the eastern cart, then turned back toward the rack.

The belt stop is 0.90 m west of pickup. Each rack receives its first carton 1.45 m east of its docking point and the second 0.90 m east. Change `HOMES`, `PICK` and `BAYS` in [fleet.py](fleet.py) to relocate the equipment and goals together. Keep the belt centered at y = 0 and provide clearance for the rack bodies. Changing the batch size also requires changing the belt capacity and rack slots.

## Navigation

1. **Sense and localize.** Each [Gazebo robot](world.py) has a 360° virtual lidar with 540 beams at 8 Hz, wheel odometry at 40 Hz and an IMU at 50 Hz. [tracking.py](tracking.py) projects wheel travel along IMU heading. It matches scan returns against the known perimeter to control drift and applies bounded corrections from the robot’s SLAM transform. Each [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) instance builds a separate 7.5 cm occupancy grid online. The known start pose anchors it in the common frame.
2. **Assign work.** The [station](station.py) announces a waiting carton. Each [agent](agent.py) broadcasts its state and distance bid. Busy robots abstain. Each peer selects the same lowest eligible bid with robot ID as the tie-breaker. A 1.5-second bidding window repeats if everyone is busy. There is no central route dispatcher.
3. **Steer and avoid conflicts.** Controllers run at 25 Hz. [The local obstacle layer](obstacles.py) clears stale cells along free laser rays and adds current returns at 8 Hz. It favors direct travel and rejects paths approaching within 93 cm of occupied points, allowing movement away if a cart enters that margin. Controllers check predicted pairwise separation over 2.8 seconds. [fleet.py](fleet.py) branches on either robot changing its velocity and searches by increasing cost. Loaded trips get preference. This adapts the branching idea from [Conflict-Based Search](https://cdn.aaai.org/ojs/8140/8140-13-11667-1-2-20201228.pdf) to local steering. It does not guarantee a globally optimal multi-agent schedule.
4. **Deliver and return.** The differential drive can turn on the spot, follow arcs and reverse. After loading, the robot can depart without a 180° spin. It aligns its reversible deck at the rack and returns home after the station confirms unloading. Each robot advances independently. A vehicle slows for close peers and laser returns, and stops on stale required inputs.

[The simulator](scenario.py) randomizes the three carts’ positions, travel amplitudes, speeds and phases within separate aisles. They have solid collision bodies and move laterally at up to 0.30 m/s. The station drives these obstacles independently of the robots. Controllers receive neither the seed nor the carts’ positions. They react to observed occupancy and exchange peer positions for fleet coordination.

## Interfaces and ports

In a second terminal, run

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
ros2 topic list
ros2 topic echo /belt --once
ros2 topic echo /fleet/peers --once --full-length
ros2 topic hz /amr1/scan
ros2 topic echo /amr1/map --once --field info
ros2 topic echo /amr1/plan --once
ros2 run tf2_ros tf2_echo depot amr1/base
```

The launcher defaults to ROS domain 42. If you override it, use the same value in every terminal. Substitute `amr2` or `amr3` for `amr1`. Each TF chain runs from `depot` through `amr1/map`, `amr1/odom`, `amr1/base` and `amr1/laser`.

| ROS interface | Type | Purpose |
| --- | --- | --- |
| `/amr1/scan`, `/amr1/imu` | LaserScan, Imu | Virtual sensors |
| `/amr1/wheel`, `/amr1/fix` | Odometry | Wheel estimate for navigation, simulator pose for the transfer station only |
| `/amr1/map`, `/amr1/pose` | OccupancyGrid, PoseWithCovarianceStamped | Mapper output |
| `/amr1/occupied` | PointCloud2 | Occupied cells rendered in RViz without the indexed map shader |
| `/amr1/plan`, `/amr1/trail` | Path | Intended route and recent position history |
| `/amr1/cmd_vel` | Twist | Differential drive command |
| `/fleet/markers` | MarkerArray | Vehicle and station labels |
| `/fleet/peers` | String with JSON | ID, timestamp, position, mode, job, bidding window and bid |
| `/belt`, `/transfer` | String with JSON | Station state and transfer requests |
| `/world/depot/set_pose` | SetEntityPose service | Move simulated cartons, roller plates and carts |
| `/clock`, `/tf`, `/tf_static` | Clock, TFMessage | Simulation time and coordinate transforms |

JSON IDs start at zero. The UI starts at one. A `ready` value of −1 means no carton is available. The `docked` list identifies robots held during a transfer. A finished batch has six IDs in `done` and no entries in `carried`.

| Network layer | Ports and scope |
| --- | --- |
| ROS 2 DDS, default domain 42 | Standard UDP multicast ports 17900 and 17901. Participant p uses unicast ports 17910 + 2p and 17911 + 2p under the [standard DDS port convention](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Domain-ID.html). Middleware settings can change these. |
| Gazebo Transport | UDP discovery ports 10317 and 10318 were observed. Other endpoints are allocated dynamically. The launcher isolates each run with `GZ_PARTITION`. |
| Fuel | Outbound HTTPS on TCP 443 for uncached models. No web server or browser dashboard is required. |

To inspect Gazebo from a second shell, set `export GZ_PARTITION=depot_demo` in **both** terminals before launching. Use `gz topic -e -n 1 -t /stats` for real-time factor, `gz topic -e -n 1 -t /world/depot/dynamic_pose/info` for ground truth, and `ss -lunp` to inspect local UDP sockets. Run one instance per project folder and ROS domain.

## Verification

Tested with ROS 2 Jazzy, Gazebo Harmonic and SLAM Toolbox on Ubuntu 24.04 under WSL2 in server-only mode. The screenshots came from Gazebo cameras. These accelerated headless tests explicitly enabled D3D12. Gazebo sometimes hung or crashed during shutdown after the batch completed. The regular headless command leaves the default graphics driver in place. Each batch below ended with all three controllers reporting `COMPLETE`. Distances are minimum observed center-to-center separations from the Gazebo pose stream.

| Cart seed | Correct slots | Robots home | AMR to AMR | AMR to cart |
| ---: | ---: | ---: | ---: | ---: |
| 42 | 6/6 | 3/3 | 1.65 m | 1.43 m |
| 617 | 6/6 | 3/3 | 1.57 m | 1.35 m |
| 2026 | 6/6 | 3/3 | 1.67 m | 1.36 m |

To measure another batch, source ROS in both terminals and set the same `GZ_PARTITION` before launching. Start the read-only [checker](verify.py) first. It uses Harmonic Python bindings (`python3-gz-transport13` and `python3-gz-msgs10` on the test system).

```bash
# Terminal 1
GZ_PARTITION=depot_check python3 verify.py

# Terminal 2
GZ_PARTITION=depot_check python3 run.py --rviz --seed 617
```

The checker watches for six cartons within 2 cm of their intended slots, all three robots within 8 cm of home, motion from all carts and cartons staying at deck height. It checks sampled center distances against conservative footprint bounds of 1.10 m between robots and 1.13 m between a robot and a cart. It reports a result by 240 simulated seconds with a 15-minute wall-clock timeout. Sampling can miss events between updates. It leaves Gazebo running for inspection.

For unit tests and world validation, run

```bash
python3 -m unittest -v
python3 world.py
gz sdf -k .cache/warehouse.sdf
```

The eight unit tests cover bidding, straight routes, conflicts, stationary peers, blocked headings, live obstacle clearing, seeded motion and carton transfers. Harmonic can warn about the `gz_frame_id` extension when validating the SDF. Verify that scans carry `amrN/laser` and that each controller reports a live map.

## Performance and troubleshooting

* **Slow graphics on WSLg.** The original OpenGL probe reported CPU rendering through llvmpipe. [run.py](run.py) tests Mesa D3D12 locally and selects it only on a successful accelerated probe. On the test laptop the renderer identified an RTX 4060 and Gazebo reported a real-time factor of 0.999 during a GUI sample. That measures simulation speed, not display FPS. The launcher leaves system graphics settings unchanged.
* **Headless rendering.** Keep the extra cameras off unless you need it. The launcher skips the D3D12 override in server-only mode because Gazebo Sim 8.15 crashed during D3D12 teardown in a WSL test. This can make headless runs slower than the GUI on WSL. On a system without a display, Gazebo needs an EGL-capable renderer. Set `GALLIUM_DRIVER=llvmpipe` before launch to explicitly test software rendering.
* **No movement.** Check `/clock`, the three scans, each map and `/fleet/peers`. The agents wait for initial maps and peer reports. If a required process fails, restart the whole demo. Use simulation time consistently in additional ROS nodes.
* **Blank map layer.** Verify `/amr1/map`, enable the matching SLAM display and set the fixed frame to `depot`. Only the first map layer is enabled by default. Each laser layer can be toggled independently.

## Limitations

This is a simulation of a known warehouse with online mapping. The starts, perimeter, belt and delivery targets are surveyed. The agents do not explore an unknown building or recognize arbitrary loose cartons. Their maps remain independent. The simulated pose feed is excluded from driving, but the station uses it to check docking and animate the packages. Cartons, plates and moving carts follow kinematic pose commands. The robots use simulated wheel drives. The deck does not simulate contact forces or forklift lifting.

The local planner can stall in a blocked aisle or with missing peers. The raised lidar sees only one horizontal plane, so peer messages are important for low robots. No physical safety or collision-free guarantee is implied. This project uses [Gazebo DiffDrive](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1DiffDrive.html) and the [ROS bridge](https://gazebosim.org/docs/harmonic/ros2_integration/) with a custom controller. Related work includes the [Open-RMF demos](https://github.com/open-rmf/rmf_demos) and the community [SIH26123 Edge Fleet prototype](https://github.com/Adnan9-63/sih26123-edge-fleet).

## Gazebo Fuel credits

All models below use [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) except the [CC0](https://creativecommons.org/publicdomain/zero/1.0/) carton. Original model metadata is retained in the cache.

| Model and version | Credits and adaptation |
| --- | --- |
| [Depot v6](https://app.gazebosim.org/OpenRobotics/fuel/models/Depot) | Rafi Abdullah and Louise Poubel, OpenRobotics. Made the building static. Removed the roof, fans, pillar assemblies, stairs and decorative stacks for a clear work area. Added shutters, perimeter strips and collision geometry. |
| [MiR100 v2](https://app.gazebosim.org/OpenRobotics/fuel/models/MiR100) | Roselle Carmen, OpenRobotics. Textured body and wheel meshes with custom simulated drive, inertias, sensors and color trim. |
| [DeliveryRobotWithConveyor v2](https://app.gazebosim.org/Open-RMF/fuel/models/DeliveryRobotWithConveyor) and [conveyor_block v4](https://app.gazebosim.org/Open-RMF/fuel/models/conveyor_block) | Cole Biesemeyer, Open-RMF. Rescaled deck assemblies and repeated conveyor segments. |
| [Pallet_Rack v1](https://app.gazebosim.org/OpenRobotics/fuel/models/Pallet_Rack) | Cole Biesemeyer, OpenRobotics. Added shelves and receiving lanes. |
| [Cardboard box v4](https://app.gazebosim.org/OpenRobotics/fuel/models/Cardboard%20box) | Nate Koenig and Cole Biesemeyer, OpenRobotics. Scaled the mesh for the roller deck. |
