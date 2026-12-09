# Purpose

This section describes what the campus shuttle does and who is responsible for what.

## Use case

The campus shuttle carries passengers on fixed routes inside a campus, for example a university, a business park, or a hospital site. The routes are on paved roads that the campus owns or controls. Pedestrians, cyclists, and other vehicles share these roads.

## Driving functions

The [campus scenarios](../operating-domain/scenarios/index.md) define the driving functions. The shuttle:

- drives along its lane to the destination, and follows a vehicle in front at a safe distance
- stops at stop lines and follows traffic lights
- yields to pedestrians and cyclists, for example at crosswalks and in blind spots
- avoids static objects, for example parked vehicles and garbage cans, and stops if it cannot pass in its lane
- turns at T-junctions and intersections, and makes U-turns
- drives on slopes and over speed bumps
- pulls out of and pulls over to a road shoulder or a bicycle lane
- takes a new route from the remote operator when a road is closed
- parks, and waits at gates and barriers

## Automation target

The campus shuttle is a Low-Speed Automated Driving (LSAD) system on predefined routes, as [ISO 22737](https://www.iso.org/standard/73767.html) defines it. Inside its [operating domain](../operating-domain/index.md), it drives without a driver, at SAE Level 4. Outside the operating domain, it does not drive automatically.

A deployment reaches Level 4 in three stages. Each stage starts only when the [evaluation](../evaluation/index.md) of the previous stage passes.

<div class="aw-pipeline" markdown>

- <i class="fas fa-user-check"></i> <span>**Stage 1:** supervised driving, without passengers</span>
- <i class="fas fa-users"></i> <span>**Stage 2:** supervised service, with passengers</span>
- <i class="fas fa-satellite-dish"></i> <span>**Stage 3:** driverless service, with remote operation</span>

</div>

| Stage | Operation                               | People                                                          |
| ----- | --------------------------------------- | --------------------------------------------------------------- |
| 1     | Supervised driving, without passengers  | A safety operator on board, in the driver seat                  |
| 2     | Supervised service, with passengers     | A safety operator on board, and a remote operator               |
| 3     | Driverless service                      | A remote operator for several shuttles, and an attendant on call |

## Human responsibilities

| Role             | Responsibilities                                                                                                                                                 |
| ---------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Safety operator  | Checks the shuttle before each run. Engages the automatic mode. Watches the road, and takes over with the brake pedal, the steering wheel, or the emergency stop button. Reports each takeover. |
| Remote operator  | Watches the shuttles and their diagnostics. Sets and changes the routes. Allows a shuttle to restart after a stop that Autoware cannot resolve, for example a blocked lane. Calls the attendant. |
| Attendant        | Goes to a stopped shuttle, helps the passengers, and drives the shuttle manually if needed, for example with the wired joystick of the [safety island](../platform/safety-island.md#behaviors). |
| Campus operator  | Keeps the roads, the road markings, and the map up to date. Tells the remote operator about closed roads, events, and construction.                              |

The safety operator and the remote operator use the [Autoware AD API](https://autowarefoundation.github.io/autoware-documentation/main/design/autoware-architecture-v1/interfaces/ad-api/): the operation mode (`/api/operation_mode/*`), the route (`/api/routing/*`), the MRM state (`/api/fail_safe/mrm_state`), and the diagnostics.

## Minimal risk condition

When the shuttle cannot continue safely, it goes to a minimal risk condition: it stops in its lane, turns on the hazard lights, and tells the remote operator. The [MRM handler](https://autowarefoundation.github.io/autoware_universe/main/system/autoware_mrm_handler/) of Autoware selects the maneuver:

- A comfortable stop, when the shuttle can still plan, for example when it reaches the boundary of the operating domain or when the weather gets worse.
- An emergency stop, when it cannot plan or localize, for example after a sensor fault or a localization error.

{{ diagram("images/minimal-risk-condition.svg", "The shuttle goes to the minimal risk condition with a comfortable stop or an emergency stop.") }}

Autoware alone stops the shuttle in its lane. It does not pull over for an MRM. At 15 km/h or less, it stops in about 3 m at -3 m/s². The shuttle stays stopped until the remote operator or the safety operator allows it to move again.

The [safety island](../platform/safety-island.md) adds fallback behaviors that work even when Autoware fails: an emergency stop without any sensor (B4), a pull over to the roadside (B3), a lane hold (B2), and a degradation when the conditions get worse (B1). Driverless service in stage 3 needs the safety island.
