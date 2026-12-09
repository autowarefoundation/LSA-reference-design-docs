# Safety island

A safety island is a separate safety controller between Autoware and the vehicle. Autoware runs on the main ECU, which the safety island calls the High-Performance Computer (HPC). The safety island checks the commands of the HPC. When the HPC fails or leaves its limits, the safety island takes the control and brings the shuttle to a minimal risk condition.

The campus shuttle uses the [L4 Safety Island for Autoware](https://github.com/autowarefoundation/L4SafetyIsland_Implementation). The Autoware Foundation develops it from the software design [RFC_L4_SafetyIslandDesign](https://github.com/autowarefoundation/RFC_L4_SafetyIslandDesign), Release V1.0. Its first vehicle is the [NTU golf cart](../software/index.md#reference-implementation-ntu-golf-cart), the same vehicle as the reference implementation of this guideline.

| Field            | Value                                                                                            |
| ---------------- | ------------------------------------------------------------------------------------------------ |
| Design           | L4 Safety Island for Autoware, Software Design, Release V1.0                                     |
| Implementation   | [L4SafetyIsland_Implementation](https://github.com/autowarefoundation/L4SafetyIsland_Implementation), on [nano-ros](https://github.com/NEWSLabNTU/nano-ros) |
| Platform         | NXP S32Z2 (S32Z280-400EVB), FreeRTOS, the Least-Cost branch of the design                        |
| Status           | In development. The Autoware nodes are being ported to the S32Z2.                                |

## Why the campus shuttle needs it

Autoware is not developed to ISO 26262, so it cannot meet the ASIL of the [safety goals](../operating-domain/risk-assessment/ASIL/index.md) alone. In stages 1 and 2 of the [automation target](../purpose/index.md#automation-target), the safety operator on board is the fallback. In stage 3, no one is on board, so the shuttle needs a fallback that does not depend on the HPC:

| Stage | Fallback                                                       | Safety island  |
| ----- | -------------------------------------------------------------- | -------------- |
| 1, 2  | The safety operator, the emergency stop button, and the drive-by-wire limits | Recommended    |
| 3     | The safety island, the emergency stop button, and the drive-by-wire limits    | Required       |

## Architecture

{{ diagram("images/safety-island.svg", "The safety island sits between Autoware on the HPC and the vehicle. It checks the commands of the HPC, and it takes the control when the HPC fails.") }}

The safety island has its own sensors. So it can stop the shuttle even when the HPC and its sensors fail. The HPC sends its trajectory, a heartbeat, and its capabilities to the safety island over an Ethernet link with end-to-end (E2E) protection. Only the safety island sends commands to the vehicle interface.

The software of the safety island has partitions with different priorities:

| Partition | Role                                                                                         | Examples of nodes                                                  |
| --------- | -------------------------------------------------------------------------------------------- | ------------------------------------------------------------------ |
| P0        | Authority: selects the command source, handles the MRM, and talks to the vehicle             | `control_command_gate`, `mrm_handler`, the vehicle interface, the state machine, the fault manager |
| P1        | Guardian and fallback control: checks the HPC and controls the shuttle in an MRM             | `control_validator`, `pure_pursuit`, the corridor monitor, the MRM planner |
| P2        | Island sensing: detects obstacles and the loss of visibility                                 | `autonomous_emergency_braking`, `collision_detector`, the vision guard, the ODD monitor |
| P3        | Nominal control: follows the trajectory of the HPC                                           | The MPC lateral controller and the PID longitudinal controller     |
| P4        | Records and options                                                                          | The event recorder                                                 |

The nodes that come from Autoware (`I*` in the design) are ports of Autoware Universe packages. The new nodes of the safety island (`N*`) are written in Rust. Autoware on the HPC needs new nodes (`H*`), for example a bridge, a heartbeat of 100 Hz, and a reporter of its capabilities.

## Behaviors

The design defines six fallback behaviors. They extend the [minimal risk condition](../purpose/index.md#minimal-risk-condition) of the campus shuttle:

| Behavior | Name                     | When                                                                 | What the shuttle does                                         |
| -------- | ------------------------ | -------------------------------------------------------------------- | ------------------------------------------------------------- |
| B1       | ODD degradation          | The island detects worse conditions, for example a loss of visibility | Asks the HPC to slow down or change its domain, then overrides it |
| B2       | Lane hold after HPC loss | The HPC fails, and the lane ahead is clear                           | Keeps the shuttle in its lane at a held speed, inside the corridor of the map |
| B3       | Pull over                | The HPC fails, and a safe place at the roadside is found             | Leaves the lane and stops at the roadside                     |
| B4       | Emergency stop           | The island cannot see, or the actuators do not respond               | Stops in the lane on a bounded ramp, with the hazard lights on, and parks |
| B5       | Teleoperation            | A remote operator takes the control                                  | Sends the camera stream, and follows the remote commands. The link to the remote control center is a stub in V1.0. |
| B6       | Local control            | An attendant connects a wired joystick                               | Follows the joystick, and stops when the enabling switch is released |

B4 uses no exteroceptive sensor, so it works even when all sensors fail. The implementation builds the behaviors in this order: B4, B3, B1, B6 and B5, then B2.

## Platform for the campus shuttle

The design has two branches. They have the same software, and differ in the sensors and the processor:

| Item              | Least-Cost branch (campus shuttle)                                  | Maximum-Safety branch                                |
| ----------------- | ------------------------------------------------------------------- | ---------------------------------------------------- |
| Processor         | NXP S32Z2: 8 Arm Cortex-R52 cores, in lockstep or split mode         | Renesas R-Car X5H: Cortex-R52 lockstep and Cortex-A720AE cores |
| Forward camera    | 1, low resolution                                                    | 1, higher resolution                                 |
| Radar             | None                                                                 | 4                                                    |
| LiDAR             | 1, optional. It only confirms what the camera sees.                  | None                                                 |
| Ultrasonic sensors | 5: three at the front and two at the curb side                      | 5                                                    |
| IMU and GNSS      | 1                                                                     | 1                                                    |
| Island ODD        | City roads at about 30 km/h, in fair weather                          | Highways and cities, with weather                    |

The Least-Cost branch covers the [operating domain](../operating-domain/index.md) of the campus shuttle: 15 km/h or less, in daylight and dry weather. So the campus shuttle uses the Least-Cost branch.

Add these parts to the [reference platform](index.md#reference-platform):

- the safety island board, between the HPC and the drive-by-wire system
- the island sensors: a forward camera, five ultrasonic sensors, and an IMU and GNSS. The island can also use one LiDAR, which only confirms what the camera sees.
- CAN FD between the safety island and the drive-by-wire system, and Ethernet between the HPC and the safety island

## Timing

| Item                                 | Value          |
| ------------------------------------ | -------------- |
| Heartbeat of the HPC                 | 100 Hz         |
| Detection of a hung HPC              | 30 ms or less  |
| Reaction of the safety island        | 70 ms or less  |
| Trajectory from the HPC              | 250 points or less |

The default timeout of the MRM handler of Autoware is 500 ms, which is too long for this budget. The safety island uses a shorter timeout.

## Open items of the design

The implementation lists open decisions, for example the camera (classical computer vision or a certified smart camera) and the sensor positions on the golf cart. See the [implementation plan](https://github.com/autowarefoundation/L4SafetyIsland_Implementation/blob/main/docs/PLAN-S32Z2.md) and the [milestones](https://github.com/autowarefoundation/L4SafetyIsland_Implementation/milestones).
