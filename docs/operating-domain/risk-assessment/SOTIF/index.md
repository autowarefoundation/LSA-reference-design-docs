# SOTIF assessment

This page gives a preliminary SOTIF assessment of the campus shuttle, with ISO 21448. It lists the limits of the intended function that can cause a hazard on a campus, and the measures for them.

## Terms

These terms come from ISO 21448:

- Functional insufficiency: a limit of the specification or of the performance of a function, for example a detector that does not detect small animals.
- Triggering condition: a condition of a scenario that causes a functional insufficiency to lead to a hazardous behavior, for example low sun in front of a camera.
- Hazardous behavior: a behavior of the shuttle that can cause harm, for example no stop for a pedestrian.
- Known and unknown hazardous scenarios: SOTIF aims to make the known hazardous scenarios safe, and to find and reduce the unknown hazardous scenarios.

## Process

1. Start from the [campus scenarios](../../scenarios/index.md) and the [operating domain](../../index.md).
2. For each function of the [software](../../../software/index.md), list its functional insufficiencies.
3. For each insufficiency, find the triggering conditions in the operating domain.
4. Decide a measure: a change of the function, a restriction of the operating domain, or a task of the operators.
5. Evaluate the measures in the simulation and on the campus. Add each new hazardous scenario from the drives to the campus scenarios.

## Triggering conditions

| Function                   | Functional insufficiency                                             | Triggering condition on a campus                                     | Scenarios                | Measure                                                                                                   |
| -------------------------- | -------------------------------------------------------------------- | -------------------------------------------------------------------- | ------------------------ | --------------------------------------------------------------------------------------------------------- |
| Object detection           | Small or low objects are not detected                                | Small animals, children sitting on the road, and fallen objects      | LSA-CAM-0011 to 0013     | Use the occupancy grid map and the point cloud for the obstacle stop, not only the detected objects.      |
| Object detection           | Occluded road users are detected late                                | Parked vehicles, buildings, and hedges at the roadside               | LSA-CAM-0018 to 0023     | Turn on the occlusion spot module, and limit the speed near blind spots in the map.                       |
| Object detection           | Potholes and damage of the road surface are not detected             | Damaged roads                                                        | LSA-CAM-0016             | Restrict the operating domain: the campus operator repairs the roads.                                     |
| Traffic light recognition  | The color of the light is wrong or unknown                           | Low sun behind the traffic light, and lights hidden by trees         | LSA-CAM-0010             | Treat an unknown state as red. Use a V2I signal for the traffic lights on the route if the campus has one. |
| Localization               | The NDT pose is wrong or uncertain                                   | Open areas with few features, parked vehicles that change, and seasonal changes of trees | All              | Monitor the NDT score and the localization error. Update the point cloud map after large changes.         |
| Localization               | The GNSS pose is wrong                                               | Multipath near tall buildings, and no reception under roofs          | All                      | Use GNSS only for the initial pose. Check the initial pose with the NDT score before the start.           |
| Planning                   | The shuttle cannot pass a blocked lane                               | Parked vehicles, delivery vehicles, and construction                 | LSA-CAM-0014 to 0017     | Avoid static obstacles inside the lane. If it cannot, the shuttle stops and asks the remote operator.     |
| Planning                   | The shuttle cannot predict a road user                               | Cyclists and pedestrians that cross outside crosswalks               | LSA-CAM-0011 to 0013, 0045, 0046 | Keep the speed at 15 km/h or less, and keep the run out and the dynamic obstacle stop modules on. |
| Control                    | The tracking error grows                                             | Slopes, wet leaves, and a loaded shuttle                              | LSA-CAM-0024 to 0026     | Use the slope compensation of the longitudinal controller, and evaluate the control at full payload.     |

## Acceptance criteria

The shuttle passes the SOTIF assessment when:

- every campus scenario passes in the simulation and on a closed course, for each variant
- no collision and no near miss happens in the supervised drives of stages 1 and 2
- each takeover by the safety operator is analyzed, and its cause has a measure

For the evaluation, see [Evaluation](../../../evaluation/index.md).
