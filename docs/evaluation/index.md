# Evaluation

This section describes how to evaluate the campus shuttle, and records the results. A result is valid only for the configuration that was tested.

## Method

Evaluate each variant in four steps. A step starts only when the previous step passes.

<div class="aw-pipeline" markdown>

- <i class="fas fa-laptop-code"></i> <span>**Scenario simulation**</span>
- <i class="fas fa-database"></i> <span>**Replay of recorded data**</span>
- <i class="fas fa-flag-checkered"></i> <span>**Closed course**</span>
- <i class="fas fa-route"></i> <span>**Supervised drives**</span>

</div>

| Step | Environment                       | Tool                                                                                             | Pass criteria                                                       |
| ---- | --------------------------------- | ------------------------------------------------------------------------------------------------ | ------------------------------------------------------------------- |
| 1    | Scenario simulation               | [scenario_simulator_v2](https://tier4.github.io/scenario_simulator_v2-docs/), with the campus scenarios in OpenSCENARIO and the campus map | All scenarios pass for all their parameter values.     |
| 2    | Replay of recorded data           | [Rosbag replay simulation](https://autowarefoundation.github.io/autoware-documentation/main/simulation/rosbag-replay-simulation/) on data from the campus | Localization and perception meet their targets on all routes. |
| 3    | Closed course                     | The shuttle with dummy pedestrians and obstacles                                                 | The safety-critical scenarios pass: LSA-CAM-0003, 0006, 0011 to 0013, and 0045, 0046. |
| 4    | Supervised drives on the campus   | The shuttle with a safety operator, in stages 1 and 2 of the [automation target](../purpose/index.md#automation-target) | No collision. Each takeover is analyzed and has a measure.          |

In step 4, record the distance, the number of takeovers, the number of MRMs, and the cause of each.

For [variant B](../software/index.md#variant-b-hybrid), run the same steps on the same routes, and compare the results with variant A. Also record which generator the selector picked, and why the safety gate rejected a candidate.

### Safety island

The [safety island](../platform/safety-island.md) has its own test levels, from unit tests to hardware in the loop on the S32Z2 board and drives of the NTU golf cart on a closed course. Before driverless service, run its fault-injection tests on the campus shuttle. These faults are the most important for the campus:

| Fault                                   | Expected response                                                   |
| --------------------------------------- | ------------------------------------------------------------------- |
| Autoware hangs, or the HPC loses power  | The island detects it in 30 ms or less, takes the control, and stops or pulls over |
| A stale or corrupted trajectory         | The island rejects it, and follows the last valid trajectory with a bounded stop |
| The actuators do not respond            | Emergency stop (B4)                                                 |
| The island camera is lost               | Emergency stop (B4) from any state                                  |
| Visibility gets worse, for example a dirty lens | The island asks the HPC to slow down (B1)                   |
| The joystick cable is pulled            | Immediate stop                                                      |

For the full matrix, see the [implementation plan](https://github.com/autowarefoundation/L4SafetyIsland_Implementation/blob/main/docs/PLAN-S32Z2.md).

## Criteria

The [campus scenarios](../operating-domain/scenarios/index.md) define the success and the failure conditions. A variant passes a scenario when it meets the success condition and does not meet any failure condition.

The reference platform has these performance targets:

| Metric             | Target  |
| ------------------ | ------- |
| LiDAR detection    | 10 Hz   |
| Camera detection   | 15 Hz   |
| Planning           | 10 Hz   |
| Control            | 30 Hz   |
| End-to-end latency | Less than 200 ms |
| ECU power          | Less than 50 W   |

## Expected performance of the ECUs

These values are estimates. They are not results of a tested configuration. The control of Autoware runs at 30 Hz by default.

### ARM ECUs

| Component        | AGX Orin | Xavier | Orin Nano |
| ---------------- | -------- | ------ | --------- |
| LiDAR detection  | 10 Hz    | 8 Hz   | 5 Hz      |
| Camera detection | 20 Hz    | 15 Hz  | 10 Hz     |
| Planning         | 10 Hz    | 10 Hz  | 8 Hz      |
| Control          | 30 Hz    | 30 Hz  | 30 Hz     |
| Power            | 40 W     | 25 W   | 12 W      |

### x86-64 ECUs

| Component        | Target rate | CPU usage | GPU usage | Latency          |
| ---------------- | ----------- | --------- | --------- | ---------------- |
| LiDAR detection  | 10 Hz       | 20 to 30% | 40 to 60% | Less than 100 ms |
| Camera detection | 15 Hz       | 15 to 25% | 50 to 70% | Less than 80 ms  |
| Planning         | 10 Hz       | 30 to 40% | N/A       | Less than 50 ms  |
| Control          | 30 Hz       | 10 to 15% | N/A       | Less than 20 ms  |

## Measured results

### Advantech x86-64 ECU

The test used a 3D LiDAR and a USB camera with a resolution of 1280 × 720. No GPU was used.

| Component        | Rate  | CPU usage | Latency          |
| ---------------- | ----- | --------- | ---------------- |
| LiDAR detection  | 10 Hz | 15 to 25% | Less than 150 ms |
| Camera detection | 10 Hz | 5 to 10%  | Less than 80 ms  |
| Planning         | 10 Hz | 30 to 45% | Less than 75 ms  |
| Control          | 20 Hz | 10 to 25% | Less than 40 ms  |

The test date, the Autoware version, and the variant are not recorded.

## Known limitations of variant A

- Potholes and damage of the road surface are not detected.
- A closed road is not detected. The remote operator changes the route.
- Driving backward needs the rear near-range LiDAR.
- Traffic light recognition can fail in low sun. An unknown state is treated as red.
- The default thresholds of the localization diagnostics can cause false emergency stops.
- Without a safety island, the fallback depends on Autoware and the safety operator. Variant A is not ready for driverless service until the safety island passes its tests.

For the analysis of these limitations, see the [SOTIF assessment](../operating-domain/risk-assessment/SOTIF/index.md).

## Record of a result

Record each result with:

- the date and the place
- the variant and its [manifest](../software/index.md#manifest)
- the ECU and the sensors
- the step of the method and the scenarios
- the results, and the known limitations that the test found

No variant has a recorded result yet.
