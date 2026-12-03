# Lite 6 Trajectory Collector

A Python-based experimental platform for collecting timestamped robot execution traces from a UFACTORY Lite 6 during a duck pick-and-place task. The collected trajectories support subsequent discrete-event abstraction, behavioral analysis, and temporal logic specification learning.

## Overview

The robot executes a predefined pick-and-place sequence using its standard Lite 6 electric gripper. A background recorder samples SDK-reported Cartesian poses, joint angles, controller state, execution phases, and gripper commands at a nominal 10 Hz. Every run produces a new CSV file.

This is a **fixed-sequence execution recorder**, not a human decision-policy collector, collision planner, or LTLf learning implementation. Command completion does not establish successful physical grasp or placement.

## Experimental setup

<p align="center">
  <img src="robot-trajectory.svg" width="700" alt="Conceptual Lite 6 duck pick-and-place trajectory showing pickup, lift, transfer, placement, and retraction">
</p>
<p align="center">
  <em>Figure 1. Conceptual representation of the programmed pick-and-place trajectory. The diagram is not a validated workspace model.</em>
</p>

## Repository structure

```text
lite6-trajectory-collector/
├── README.md
├── lite6_trajectory.py
├── robot-trajectory.svg
├── requirements.txt
├── .gitignore
└── demonstrations/       # Generated at runtime
    └── duck_demo_*.csv
```

## Requirements

- Python 3.10 or later (recommended)
- UFACTORY Lite 6 and standard Lite 6 electric gripper
- Network access to the robot controller
- Compatible UFACTORY firmware and Python SDK
- Locally commissioned workspace, tool, payload, and motion paths

Install the SDK in a virtual environment:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

On Windows, activate using `.venv\Scripts\activate` instead.

## Experimental setup and safety

**This program commands real robot motion.** The coordinates below are specific to the original experimental setup; do not assume that they are safe or reachable in another workspace.

Before execution, a qualified lab operator must configure the tool/TCP, payload and controller settings, validate all complete motion segments in UFACTORY Studio (including both permitted starting poses), position the duck, clear the workspace, and ensure the physical emergency stop is accessible. Validate the entire arm's clearance, not just the end effector. Do not jog or run another controller program concurrently.

The script does not enable motors, clear controller faults, reset the robot, or automatically home it. It requires standby state (2), position-control mode (0), and no reported errors or warnings. Reposition manually to a reviewed elevated starting waypoint if needed. Do not bypass these checks to resolve a controller fault.

## Configured waypoints

The original Cartesian coordinates are preserved. Positions are in millimeters and orientations are roll/pitch/yaw in degrees.

| Waypoint | X | Y | Z | Roll | Pitch | Yaw |
|---|---:|---:|---:|---:|---:|---:|
| `PICK` | 129.7 | 288.7 | 17.0 | 174.8 | -0.4 | 22.1 |
| `ABOVE_PICK` | 129.7 | 288.7 | 109.1 | 174.8 | -0.4 | 22.1 |
| `PLACE` | -131.1 | 235.5 | 12.1 | 175.1 | -1.2 | 72.7 |
| `ABOVE_PLACE` | -131.1 | 235.5 | 76.7 | 175.1 | -1.2 | 72.7 |

The transfer between elevated waypoints changes both height and orientation. These are not guarantees of obstacle clearance. The original commanded speeds (10–15 mm/s) and acceleration (30 mm/s²) are retained. Waypoint verification uses a component-wise tolerance of 2 mm or 2 degrees, with angular wraparound.

## Running the experiment

After local commissioning, prepare the robot in Studio at either `ABOVE_PICK` or `ABOVE_PLACE`. Use your actual controller IP address:

```bash
python lite6_trajectory.py --robot-ip 192.168.1.181 --execute
```

The IP shown is an example from the original setup. The program requires an additional typed `YES` confirmation before connecting. To specify an alternative output directory:

```bash
python lite6_trajectory.py --robot-ip 192.168.1.181 --execute --output demonstrations
```

Each invocation records one execution. Reset the duck and robot under the lab procedure before starting another trial.

## Execution sequence

1. Verify controller status and starting pose.
2. Start trajectory logging.
3. Move to `ABOVE_PICK` if necessary.
4. Open the gripper and descend to `PICK`.
5. Close the gripper and lift to `ABOVE_PICK`.
6. Transfer to `ABOVE_PLACE` and descend to `PLACE`.
7. Open the gripper to release the duck.
8. Retract to `ABOVE_PLACE` and stop the gripper motor.
9. Record command completion and close the connection.

## Dataset format

Files are stored under `demonstrations/` by default, with unique run identifiers to prevent overwriting.

| Column(s) | Description |
|---|---|
| `run_id` | Unique execution identifier |
| `timestamp_local` | Local ISO 8601 timestamp with timezone offset |
| `elapsed_s` | Monotonic elapsed time in seconds since recorder initialization |
| `event_type` | Periodic sample or discrete execution event |
| `phase` | Current execution phase |
| `gripper_command` | Last acknowledged command: unknown, open, closed, stopped |
| `x_mm`, `y_mm`, `z_mm` | SDK-reported Cartesian position |
| `roll_deg`, `pitch_deg`, `yaw_deg` | SDK-reported orientation |
| `joint1_deg`–`joint6_deg` | SDK-reported joint angles |
| `robot_state` | SDK-reported controller state |
| `event_detail` | Target, command, completion, or error information |

### Event types

| Event | Meaning |
|---|---|
| `sample` | Background telemetry sample |
| `run_start` | Initial checks passed and experiment begins |
| `phase_start` | Motion or gripper phase begins |
| `phase_done` | Motion command completed and waypoint verified |
| `gripper_command_ok` | SDK acknowledged gripper command |
| `run_success` | All programmed commands completed; physical outcome unverified |
| `run_error` | Execution halted or setup check failed |

The sample interval is nominally 0.10 s; use `elapsed_s` for actual timing. Event rows add observations between periodic samples. SDK-reported values may be cached, repeated, asynchronous, or unavailable; blank fields are missing data, not zeros. Rows are not guaranteed to be synchronized controller snapshots. Gripper commands are not measured gripper positions.

## Research applications

Continuous execution traces can be transformed into symbolic traces through a separately defined labeling function mapping observations to atomic propositions, for example `at_pick`, `at_place`, and `gripper_closed_command`. Waypoint tolerances and missing-data handling must be specified during abstraction.

A finite-trace temporal property illustrating the ordering requirement is:

```text
F(at_place) & (!at_place U at_pick)
```

This expresses eventual arrival at the placement location, preceded by arrival at the pickup location under the intended labeling and initial conditions. It does not prove object transport or grasp success.

The resulting symbolic traces may be used for discrete-event modeling, temporal specification inference, or execution monitoring. This repository does not implement abstraction, MDP estimation, or robust LTLf optimization. Repeating a fixed routine alone does not identify a human decision policy or meaningful policy uncertainty; alternative decisions or policies require a separate experimental design.

## Error handling and limitations

On detected execution failure or Ctrl+C, the program attempts a software stop if motion has been authorized, records the error when possible, stops the recorder, and disconnects. It does not automatically recover or release a held object. A logging failure during a blocking SDK call may only be detected after the call returns. A software stop is not safety-rated and may fail if communication is lost; use the physical emergency stop when immediate stopping is necessary.

A successful SDK return code is not evidence of grasp, placement, or collision-free motion. Independently observe and record the physical outcome. Preserve aborted traces separately or retain their error labels during analysis. Do not treat interrupted or missing data as successful execution.

## Validation status

The revised Python implementation is intended for local commissioning. No physical hardware testing has been performed as part of this revision. Confirm SDK/firmware compatibility and validate the original waypoints and stop behavior on the actual installation before collecting research data.

## References

- [UFACTORY Python SDK](https://github.com/xArm-Developer/xArm-Python-SDK)
- [SDK API documentation](https://github.com/xArm-Developer/xArm-Python-SDK/blob/master/doc/api/xarm_api.md)
