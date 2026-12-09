# ASIL assessment

This page gives a preliminary Hazard Analysis and Risk Assessment (HARA) of the campus shuttle, with ISO 26262. A deployment must review it for its vehicle and its campus.

For the difference between the ASIL assessment and the SOTIF assessment, see [Risk assessment](../index.md).

## Item

The item is the automated driving system of the campus shuttle: Autoware on the ECU, the sensors, the vehicle interface, and the drive-by-wire system. It drives on the routes of the [operating domain](../../index.md) at 15 km/h or less.

## Classification

These ratings apply:

- Severity: a collision with a pedestrian or a cyclist at 15 km/h or less can cause severe injuries, so it is S2. A fall of a passenger in the shuttle is S1.
- Exposure: the shuttle drives near pedestrians most of the time, so most situations are E4.
- Controllability: in stage 3, no driver is on board, so a hazard is C3. In stages 1 and 2, a safety operator can control some hazards, but the assessment does not count on the operator.

## Hazards and safety goals

| ID   | Hazardous event                                                                 | S  | E  | C  | ASIL | Safety goal                                                              |
| ---- | ------------------------------------------------------------------------------- | -- | -- | -- | ---- | ------------------------------------------------------------------------ |
| H-01 | The shuttle does not stop for a pedestrian or an obstacle in its path           | S2 | E4 | C3 | C    | SG-01: Stop before a detected obstacle in the path.                      |
| H-02 | The shuttle accelerates when no acceleration is commanded                       | S2 | E4 | C3 | C    | SG-02: Prevent acceleration above the command.                           |
| H-03 | The shuttle steers out of its lane, for example toward a sidewalk               | S2 | E4 | C3 | C    | SG-03: Keep the shuttle in its lane.                                     |
| H-04 | The shuttle moves while passengers get on or off                                | S1 | E4 | C3 | B    | SG-04: Keep the shuttle at standstill while a door is open.              |
| H-05 | The shuttle brakes hard with no reason, and a standing passenger falls          | S1 | E4 | C2 | A    | SG-05: Prevent a deceleration above the limit when no hazard is present. |
| H-06 | A door opens while the shuttle moves                                            | S2 | E2 | C3 | A    | SG-06: Keep the doors closed while the shuttle moves.                    |

C2 for H-05 assumes that the passengers hold a handle, as the shuttle tells them to.

## Allocation of the safety goals

Autoware is not developed to ISO 26262. Its functions reduce the risk, but they cannot meet an ASIL alone. So the safety goals with an ASIL go to two other parts:

- The [safety island](../../../platform/safety-island.md): a separate controller on lockstep cores. It runs ports of the safety-related Autoware nodes, and it is the only sender of commands to the vehicle.
- The vehicle platform: the drive-by-wire limits, the emergency stop button, and the interlocks.

Autoware on the HPC adds a layer of protection.

| Safety goal  | Safety island                                                                  | Vehicle platform                                                                 | Autoware on the HPC                                                       |
| ------------ | ------------------------------------------------------------------------------ | -------------------------------------------------------------------------------- | ------------------------------------------------------------------------- |
| SG-01        | AEB and collision detector on the island sensors. B4 stop when the island cannot see. | An emergency stop button, and a brake that works without the ECUs       | Obstacle stop, AEB, and the MRM                                           |
| SG-02        | Command gate and control validator. Envelope monitor.                          | A speed limiter in the drive-by-wire system                                      | The velocity smoother and the planning validator                         |
| SG-03        | Corridor monitor and control validator. Fallback lateral control.              | A limit of the steering angle and the steering rate                              | The lane departure checker and the planning validator                    |
| SG-04, SG-06 | Gear park at standstill, by the stop mode operator                             | An interlock between the doors and the drive                                     | Door commands only at standstill, through the AD API (`/api/vehicle/doors/command`) |
| SG-05        | Bounded deceleration ramps of the MRM planner                                  | A limit of the deceleration, except for the emergency stop button                | The deceleration limits of the velocity smoother, and thresholds of the AEB and the MRM that avoid false stops |

The safety island detects a hung HPC in 30 ms or less, and reacts in 70 ms or less. The drive-by-wire system must also go to a safe stop when it gets no command for a set time, for example 0.5 s. Part 4 of the safety island design allocates the ASIL to its partitions.

## Next steps

- Make the fault tree analysis (FTA) for each safety goal.
- Make the failure mode and effects analysis (FMEA) for the sensors, the ECU, the network, and the vehicle interface.
- Use the fault-injection matrix of the [safety island plan](https://github.com/autowarefoundation/L4SafetyIsland_Implementation/blob/main/docs/PLAN-S32Z2.md) as evidence for the safety case.
- Derive the functional safety requirements and the technical safety requirements.
