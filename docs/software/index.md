# Software

This section describes the software of the campus shuttle. The baseline is variant A, which uses the [Rule-based Planning](https://autowarefoundation.github.io/autoware-documentation/main/reference-design/software-stacks/#rule-based-planning) stack. The next step is [variant B](#variant-b-hybrid), which adds a learned planner to it. For the list of all stacks, see [Reference software stacks](https://autowarefoundation.github.io/autoware-documentation/main/reference-design/software-stacks/).

The [NTU golf cart](#reference-implementation-ntu-golf-cart) is a campus vehicle that runs this stack. This page uses it as an example of the integration choices.

## Reference software stack

The Rule-based Planning stack is the modular stack of Autoware Core and Autoware Universe. It is the default stack of Autoware 2.0.0.

| Field         | Value                                                                                                   |
| ------------- | ------------------------------------------------------------------------------------------------------- |
| Stack         | Rule-based Planning                                                                                     |
| Autoware      | 2.0.0                                                                                                   |
| ROS 2         | Humble on Ubuntu 22.04, or Jazzy on Ubuntu 24.04                                                        |
| Launch file   | `autoware.launch.xml` of `autoware_launch`                                                              |
| Planning      | `planning_setting:=rule_based` (the default)                                                            |
| Module preset | The `default` presets of `autoware_planning_config` and `autoware_control_config`, with the changes in [Changes from the defaults](#changes-from-the-defaults) |

## Components

{{ diagram("images/rule-based-stack.svg", "The components of variant A and the data between them.") }}

| Component    | Modules                                                                                                    | Launch setting                                         |
| ------------ | ---------------------------------------------------------------------------------------------------------- | ------------------------------------------------------ |
| Map          | Lanelet2 map and point cloud map of the campus                                                             | `map_path`                                             |
| Localization | [NDT scan matcher](https://autowarefoundation.github.io/autoware_core/main/localization/autoware_ndt_scan_matcher/) for the pose, and the GNSS pose for the initial position | `pose_source:=ndt` and `gnss_enabled:=true` (the defaults) |
| Perception   | CenterPoint LiDAR detection, the occupancy grid map, and traffic light recognition                         | `lidar_detection_model:=centerpoint` and `use_traffic_light_recognition:=true` (the defaults) |
| Planning     | Mission planner, behavior path planner, behavior velocity planner, motion velocity planner, velocity smoother, and planning validator | `planning_setting:=rule_based` (the default)           |
| Control      | [MPC lateral controller](https://autowarefoundation.github.io/autoware_universe/main/control/autoware_mpc_lateral_controller/), PID longitudinal controller, and [autonomous emergency braking](https://autowarefoundation.github.io/autoware_universe/main/control/autoware_autonomous_emergency_braking/) | `lateral_controller_mode:=mpc` and `launch_autonomous_emergency_braking:=true` (the defaults) |
| System       | The [MRM handler](https://autowarefoundation.github.io/autoware_universe/main/system/autoware_mrm_handler/) selects the emergency stop or the comfortable stop | —                                                      |

For the launch arguments of each component, see [Launch Autoware](https://autowarefoundation.github.io/autoware-documentation/main/tutorials/integrating-autoware/launch-autoware/).

### With a safety island

With a [safety island](../platform/safety-island.md), some of these modules also run on the island, as ports of the same Autoware packages: the control command gate, the MRM handler, the MRM operators, the control validator, the trajectory follower (MPC and PID), the pure pursuit controller, the AEB, and the collision detector. The island version is the one that commands the vehicle. Autoware on the HPC sends its trajectory to the island, and needs these additions:

| Node on the HPC                 | Purpose                                                       |
| ------------------------------- | ------------------------------------------------------------- |
| `si_bridge_hpc`                 | The only HPC sender to the island, with E2E protection        |
| `hpc_heartbeat`                 | A heartbeat of 100 Hz                                         |
| `hpc_capability_reporter`       | What the HPC can do now, for example whether it can plan      |
| `hpc_trajectory_conditioner`    | A bounded trajectory of 250 points or less                    |
| `hpc_refuge_publisher`          | A legal place at the roadside for a pull over (B3)            |
| `hpc_corridor_publisher`, `hpc_odd_reporter`, `hpc_island_state_client` | The corridor of the map, the declared domain, and the state of the island in the AD API |

The vehicle interface of Autoware is then not connected to the vehicle. The island has its own vehicle interface over CAN FD.

## Planning modules for the campus scenarios

The table shows the planning module for each group of [campus scenarios](../operating-domain/scenarios/index.md). "Default" is the state of the module in the `default` preset. For each module, see the [planning component](https://autowarefoundation.github.io/autoware-documentation/main/design/autoware-architecture-v1/components/planning/).

| Scenarios                                   | Function                                   | Module                                                           | Default |
| ------------------------------------------- | ------------------------------------------ | ---------------------------------------------------------------- | ------- |
| LSA-CAM-0001                                | Drive along the lane                       | Behavior path planner (lane following)                           | On      |
| LSA-CAM-0002 to 0005                        | Follow a vehicle, cut-in and cut-out       | Obstacle cruise and obstacle stop                                | On      |
| LSA-CAM-0006, 0007                          | Crosswalk                                  | Crosswalk                                                        | On      |
| LSA-CAM-0008                                | Speed bump                                 | Speed bump                                                       | **Off** |
| LSA-CAM-0009                                | Stop line                                  | Stop line                                                        | On      |
| LSA-CAM-0010                                | Traffic light                              | Traffic light, with traffic light recognition                    | On      |
| LSA-CAM-0011 to 0013, 0045, 0046            | Animals and pedestrians that run out or stand on the road | Run out, obstacle stop, and dynamic obstacle stop  | On      |
| LSA-CAM-0014 to 0017, 0043, 0044, 0048 to 0051 | Pass parked vehicles and static objects | Static obstacle avoidance and path optimizer                     | On      |
| LSA-CAM-0018 to 0020                        | Occluded areas                             | Occlusion spot                                                   | **Off** |
| LSA-CAM-0021 to 0023                        | Blind spot at a turn                       | Blind spot                                                       | On      |
| LSA-CAM-0027 to 0030                        | Oncoming vehicle in the same lane          | Obstacle stop and dynamic obstacle stop. Bidirectional traffic for bidirectional lanes | On |
| LSA-CAM-0034 to 0042, 0075                  | T-junctions, intersections, and merges     | Intersection                                                     | On      |
| LSA-CAM-0052, 0053                          | Vehicles and cyclists in the shoulder or bicycle lane | Obstacle cruise                                       | On      |
| LSA-CAM-0054 to 0062                        | Pull out                                   | Start planner                                                    | On      |
| LSA-CAM-0063 to 0072                        | Pull over                                  | Goal planner                                                     | On      |
| LSA-CAM-0073, 0074                          | Narrow road                                | Path optimizer                                                   | On      |
| LSA-CAM-0077 to 0081                        | Parking                                    | Freespace planner and costmap generator (`launch_parking_module`) | —      |
| LSA-CAM-0082                                | Gate                                       | Virtual traffic light, with an interface to the gate             | On      |

A module acts only where the Lanelet2 map has its element. For example, the crosswalk module needs crosswalk lanelets, and the speed bump module needs speed bump regulatory elements. Some scenarios have no module of their own. See [Scenarios without a specific module](#scenarios-without-a-specific-module).

## Changes from the defaults

### Modules

| Setting                         | Value   | Reason                                                       |
| ------------------------------- | ------- | ------------------------------------------------------------ |
| `launch_speed_bump_module`      | `true`  | LSA-CAM-0008 needs the shuttle to slow down at speed bumps.  |
| `launch_occlusion_spot_module`  | `true`  | LSA-CAM-0018 to 0020 need the shuttle to slow down near occluded areas. The module needs the occupancy grid map. |

### Parameters

A module preset can only turn modules on and off. To change a parameter, use a copy of the parameter file of `autoware_planning_config` or `autoware_control_config`, and mark each changed value with a comment. The NTU golf cart keeps such copies in its own launch package, and a test compares every other value with upstream.

| Parameter                                  | Default            | Campus shuttle                    | Reason                                                       |
| ------------------------------------------ | ------------------ | --------------------------------- | ------------------------------------------------------------ |
| `max_vel` in `common.param.yaml`           | 4.17 m/s (15 km/h) | Keep, or lower it to the top speed of the vehicle interface | The default is already the target of the [operating domain](../operating-domain/index.md). If the vehicle interface clamps a higher command, the controller tracks a speed that the vehicle does not follow. |
| `stop_margin` of the obstacle stop module  | 5.0 m              | Derive it from the braking distance of the vehicle | The NTU golf cart uses 3.5 m at 2.0 m/s: 2.0 m to stop at -1.0 m/s², and 1.5 m for the latency of the detection and of the brake of the vehicle. |
| Backward paths of the goal planner and the start planner, and freespace parking | Enabled | Disable them if the vehicle has no rear obstacle detection | A planned reverse maneuver needs sensing behind the vehicle. |

### Speed at the first drives

Start a new route with a low velocity limit, and raise it after localization is stable. The NTU golf cart starts a new campus route at 1.5 m/s (5.4 km/h) and raises the limit from RViz. The AD API and the planning modules give their velocity limits to the [external velocity limit selector](https://autowarefoundation.github.io/autoware_universe/main/planning/autoware_external_velocity_limit_selector/), which uses the lowest one.

### Launch command

You can give the module arguments on the command line, for example:

```bash
ros2 launch autoware_launch autoware.launch.xml \
  map_path:=<path to the campus map> \
  vehicle_model:=<vehicle model of the shuttle> \
  sensor_model:=<sensor kit of the shuttle> \
  planning_setting:=rule_based \
  launch_speed_bump_module:=true \
  launch_occlusion_spot_module:=true
```

The vehicle model and the sensor kit are packages for your shuttle. To make them, see [Integrating Autoware](https://autowarefoundation.github.io/autoware-documentation/main/tutorials/integrating-autoware/). Keep one argument file for each site or route, with its map, its initial pose method, and its velocity limit.

## Reference implementation: NTU golf cart

NEWSLab at National Taiwan University develops [autonomous driving for an electric golf cart](https://github.com/NEWSLabNTU/2026-ntu-lsa) with this stack. A driver is always on board, and the runs are supervised.

| Field          | Value                                                                                          |
| -------------- | ---------------------------------------------------------------------------------------------- |
| Autoware       | 1.5.0, on ROS 2 Humble                                                                         |
| Compute        | Two NVIDIA Jetson AGX Orin computers on one LAN. An Advantech AFE-R750 runs Autoware. A Jetson AGX Orin developer kit runs the stereo camera and the CAN vehicle interface. |
| Sensors        | Velodyne VLP-32C and Seyond Falcon LiDARs, u-blox ZED-F9P GNSS, three TIER IV GMSL cameras, and a ZED X stereo camera whose IMU is used |
| Vehicle        | A Turing Drive vehicle control unit (VCU) over CAN at 500 kbit/s. For the hardware, see [Platform](../platform/ntu-golf-cart.md). |
| Localization   | NDT with a CUDA scan matcher, and the GNSS pose for the initial position. Indoors, a reflective board gives the initial pose. |
| Perception     | Off by default, so the driver detects the obstacles. When it is on, it uses LiDAR mode, with CenterPoint and a clustering detector. |
| Planning       | A reduced preset on its current routes, indoors and outdoors. These routes have no crosswalks, traffic lights, or intersections. The default preset is used in the simulation. |
| Middleware     | Cyclone DDS, with one ROS domain for each computer and a bridge between them                    |

Its lessons for the campus shuttle:

- **Vehicle interface limits.** The VCU moves the cart at 0.8 m/s or more, and at 2.5 m/s or less. Its steering report is wrong for left turns, and the right steering stops at about 22 degrees. Find such limits before you tune the controllers, and set `max_vel` and the controller parameters to match them.
- **A preset for each route.** On a route without crosswalks, traffic lights, intersections, or adjacent lanes, the cart turns off static obstacle avoidance, lane change, and the modules for these map elements. It stops for obstacles and does not steer around them. A campus shuttle that carries passengers needs the default preset on routes that have these elements.
- **Perception and supervision.** The cart drives with perception off, and the driver on board stops it for obstacles. A campus shuttle without a driver needs perception on and the [campus scenarios](../operating-domain/scenarios/index.md) evaluated.
- **Composable nodes on an embedded ECU.** When each composable node ran in its own process, the stack had 149 DDS participants on the Jetson. DDS discovery used about 76% of the CPU time, and Autoware used less than 10%. Load the composable nodes into their containers.
- **Localization diagnostics and MRM.** With the default thresholds of the localization error monitor (1.5 m in position and 0.3 m laterally), the cart stopped with an emergency stop during good localization on the campus map. Check these thresholds against the accuracy of your map and LiDAR before the first drive.
- **Engage.** The driver puts the cart in the autonomous mode on the dashboard. Then the operator engages Autoware with `/api/operation_mode/change_to_autonomous`. Nothing over CAN can change the mode of the VCU.

## Variant B: Hybrid

Variant B is the next step after variant A. It adds a learned planner to the rule-based stack, in the [generator-selector architecture](https://autowarefoundation.github.io/autoware-documentation/main/design/autoware-architecture-v2/) of Autoware 2.0. The learned planner and the rule-based planner both make candidate trajectories. A selector checks the candidates with rule-based safety checks, and picks one. So the learned planner can make the driving smoother, and the rule-based checks keep the safety of variant A.

{{ diagram("images/hybrid-stack.svg", "In variant B, the rule-based planner and the Diffusion Planner make candidate trajectories. The selector removes unsafe candidates and picks one.") }}

| Part                | Variant B                                                                                                                         |
| ------------------- | --------------------------------------------------------------------------------------------------------------------------------- |
| Learned generator   | The [Diffusion Planner](https://github.com/autowarefoundation/autoware_universe/tree/0.53.1/planning/autoware_diffusion_planner), with the `v5.0` model of Autoware 2.0.0                                   |
| Rule-based generator | The rule-based planning of variant A, with the same module settings. [`autoware_minimum_rule_based_planner`](https://github.com/autowarefoundation/autoware_universe/tree/0.53.1/planning/autoware_minimum_rule_based_planner) is a simpler backup: it follows the centerline of the lane. |
| Selector            | [`autoware_trajectory_selector`](https://github.com/autowarefoundation/autoware_universe/tree/0.53.1/planning/autoware_trajectory_selector). Its safety gate, [`autoware_trajectory_validator`](https://github.com/autowarefoundation/autoware_universe/tree/0.53.1/planning/autoware_trajectory_validator), removes the candidates that break the vehicle limits, cross uncrossable map boundaries, or break the traffic light and crosswalk rules. Its ranker scores the others. |
| Checks after the selector | The planning validator, the control validator, and the AEB, as in variant A                                                 |
| Perception and localization | The same as variant A. The LiDAR perception stays rule-based, so the obstacle stop and the AEB do not depend on the learned planner. |
| Platform            | The same as variant A. The Diffusion Planner also runs on the GPU. See [Resources of each variant](../integration/index.md#resources-of-each-variant). |

### Status in Autoware 2.0.0

Autoware 2.0.0 runs only one generator at a time, and does not launch the selector. The [development roadmap](https://autowarefoundation.github.io/autoware-documentation/main/design/autoware-architecture-v2/roadmap/development-roadmap/) tracks the launch of the selector in [`autoware_launch_v2`](https://github.com/autowarefoundation/autoware_launch_v2). Until then, use variant B in two steps:

1. **Learned planner alone, in the simulation.** Run `planning_setting:=diffusion_planner`. The planning validator still checks the trajectory, but no rule-based planner is a fallback. Use this step only in the simulation and in the replay of recorded data, to compare the Diffusion Planner with variant A on the campus scenarios.
2. **Generators and selector, on the vehicle.** Run both generators and the selector, with the launch of `autoware_launch_v2` or with your own launch file. Drive the vehicle only in this step.

### Conditions to start variant B

- Variant A passed the [evaluation](../evaluation/index.md) on the same routes.
- Variant B passes the same campus scenarios as variant A.
- When the safety gate rejects all the candidates of the Diffusion Planner, the selector picks the candidate of the rule-based planner. Test this with fault injection, for example with a model that makes bad trajectories.

Other learned generators, for example [METEOR](https://github.com/tier4/METEOR), can replace the Diffusion Planner in variant B later. They must pass the same conditions.

## Middleware

Autoware uses ROS 2. For the campus shuttle, you can choose the RMW implementation:

| Scenario               | Recommendation | Rationale              |
| ---------------------- | -------------- | ---------------------- |
| Wireless operation     | Zenoh          | Better packet handling |
| Wired, lowest latency  | Cyclone DDS    | Minimal overhead       |
| Enterprise integration | RTI Connext    | Commercial support     |

The NTU golf cart uses Cyclone DDS on its two computers. It is evaluating Zenoh, but has no measurements yet. All computers of one vehicle must use the same RMW implementation, because two implementations cannot talk to each other.

For the setup, see [Middleware](middleware/index.md).

## Scenarios without a specific module

Some campus scenarios have no module of their own. Variant A handles them as follows:

| Scenarios                  | Decision                                                                                                                                                                  |
| -------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| LSA-CAM-0016 (pothole)     | The default perception does not detect potholes. The operating domain assumes that the campus operator repairs the roads. A known damaged area can be removed from the drivable area of the map until it is repaired. |
| LSA-CAM-0024 to 0026 (slopes) | The longitudinal controller compensates the slope with the pitch from the localization. Keep the slope compensation of the PID longitudinal controller on, and evaluate the stop and the start on the steepest slope of the route with the full payload. |
| LSA-CAM-0031 to 0033 (U-turns) | Draw each U-turn as a lanelet in the Lanelet2 map. The behavior path planner follows it like another lane. The turning radius of the shuttle must fit the road. If it does not fit, plan the route around a block instead. |
| LSA-CAM-0047 (driving backward) | Only the parking module and the backward paths of the goal planner and the start planner drive backward. Use them only with the rear near-range LiDAR of the [reference platform](../platform/index.md#reference-platform), at 5 km/h or less. |
| LSA-CAM-0076 (re-routing)  | The mission planner does not detect a closed road. The remote operator changes the route with `/api/routing/change_route` of the AD API. If the shuttle meets a blocked road, it stops, and the remote operator gives a new route. |

## Manifest

A variant is valid only for a fixed set of software. Record it for each tested configuration. For variant B, also record the version of the Diffusion Planner model and the configuration of the selector.

| Item              | Variant A                                                                                                                         |
| ----------------- | --------------------------------------------------------------------------------------------------------------------------------- |
| Source            | The `autoware.repos` file of the Autoware 2.0.0 release, with `autoware_launch` 0.53.0 and `autoware_universe` 0.53.1              |
| Vehicle packages  | The vehicle model, the sensor kit, and the vehicle interface packages of the shuttle, each with a tag                              |
| Models            | The artifacts that the `artifacts` role of the Autoware Ansible playbook downloads for 2.0.0, for example CenterPoint and the traffic light models |
| Parameters        | The copied parameter files, each with its changes marked, and the launch arguments of each route                                   |
| Maps              | The version of the Lanelet2 map and the point cloud map of each route                                                              |
| Middleware        | The RMW implementation and its configuration file                                                                                  |
| Safety island     | The commit or tag of [L4SafetyIsland_Implementation](https://github.com/autowarefoundation/L4SafetyIsland_Implementation), the design version (V1.0), the branch profile, and the parameters of the island |

The NTU golf cart runs Autoware 1.5.0. Its changes to the parameters also apply to 2.0.0, but check the names of the parameters when you copy them, because some names change between versions.
