# Operating domain

The operating domain, or Operational Design Domain (ODD), defines the conditions in which the campus shuttle must work. This guideline uses the terms of [ISO 34503](https://www.iso.org/standard/78952.html) and [ASAM OpenODD](https://publications.pages.asam.net/standards/ASAM_OpenODD/ASAM_OpenODD/latest/specification/index.html).

## Conditions

| Attribute       | Target                                                                 |
| --------------- | ---------------------------------------------------------------------- |
| Road types      | Paved private campus roads with up to two lanes, intersections, crosswalks, road shoulders, bicycle lanes, and parking areas |
| Speed           | 15 km/h or less                                                        |
| Weather         | Dry                                                                    |
| Lighting        | Daylight                                                               |
| Localization    | A point cloud map of the routes is available. GNSS reception gives the initial position. |
| Road users      | Pedestrians, cyclists, animals, and other vehicles                     |

## Assumptions

- The campus has a Lanelet2 map and a point cloud map of the routes, and the maps match the roads.
- The shuttle localizes with NDT on the point cloud map. GNSS gives only the initial position.
- The campus operator repairs potholes and other damage to the road surface, and tells the remote operator about closed roads.
- Other vehicles on the campus follow the campus speed limits.

## Exclusions

- Public roads outside the campus.
- Rain, snow, fog, and night.
- Indoor areas without GNSS reception.

## Scenarios

The [campus scenarios](scenarios/index.md) list the test scenarios, from LSA-CAM-0001 to LSA-CAM-0082. Each scenario has the initial condition, the action, the success condition, the failure condition, and the parameters.

## Risk assessment

The [risk assessment](risk-assessment/index.md) uses the HARA process for the ASIL assessment and for the SOTIF assessment.

## Boundaries

The shuttle checks the boundaries of the operating domain before and during each run. When a condition is not met, it does not start, or it goes to the [minimal risk condition](../purpose/index.md#minimal-risk-condition).

| Boundary              | How the shuttle checks it                                                                                         | Response                                     |
| --------------------- | ----------------------------------------------------------------------------------------------------------------- | -------------------------------------------- |
| Route area            | The mission planner accepts only a route on the Lanelet2 map. The map contains only the roads of the operating domain. | The route is rejected, and the shuttle does not start. |
| Speed                 | `max_vel` of the planning and the speed limits of the lanelets keep the speed at 15 km/h or less.                 | —                                            |
| Localization          | The diagnostics of the NDT scan matcher and the localization error monitor.                                       | Emergency stop                               |
| Sensors and compute   | The diagnostics of the sensors, the topic rates, and the ECU.                                                     | Comfortable stop or emergency stop, by the diagnostic level |
| Weather and lighting  | The remote operator checks the forecast and the conditions. The service runs only on a schedule in daylight.      | The remote operator stops the service, and each shuttle drives to its stop and parks. |
| Road closures         | The campus operator tells the remote operator, who changes the routes with the AD API.                            | A route change, or a comfortable stop        |

The default thresholds of the localization diagnostics can cause false stops. Set them from the accuracy of the map and the LiDAR on the campus. See [Software](../software/index.md#reference-implementation-ntu-golf-cart).
