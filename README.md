<h1 align="center">UR5e Pick-and-Place Application</h1>

<p align="center">
  <strong>Vision-Guided Robotics | ROS 2 | MoveIt 2 | Gazebo | MQTT | IODD</strong>
</p>

<p align="center">
  A containerized robotic application integrating simulated vision,
  UR5e motion planning, and IODD-based gripper communication.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/Python-3.12-blue?logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/ROS_2-Lyrical-22314E?logo=ros&logoColor=white" alt="ROS 2">
  <img src="https://img.shields.io/badge/MoveIt-2-orange" alt="MoveIt 2">
  <img src="https://img.shields.io/badge/Gazebo-Simulation-blue" alt="Gazebo">
  <img src="https://img.shields.io/badge/Docker-Containerized-2496ED?logo=docker&logoColor=white" alt="Docker">
  <img src="https://img.shields.io/badge/MQTT-Mosquitto-660066" alt="MQTT">
  <img src="https://img.shields.io/badge/Tests-17%20Passed-success" alt="Tests Passed">
</p>

---

## Project Overview

This project implements a ROS 2 Python-based pick-and-place application using a simulated Universal Robots UR5e.

The system integrates simulated object detection, camera-to-robot coordinate transformations, MoveIt-based motion planning, MQTT-based gripper communication, and dynamic IO-Link IODD parsing.

### Implementation Highlights

- Built the ROS 2 workspace successfully using `colcon`.
- Integrated UR5e simulation with Gazebo and MoveIt 2.
- Implemented simulated vision publishing and TF-based coordinate transformations.
- Implemented dynamic parsing of the TwoGrip TG-200 IODD XML.
- Integrated MQTT-based gripper commands, status feedback, and parameter operations.
- Implemented state-machine-based pick-and-place orchestration.
- Added grasp verification, missed-grasp detection, and retry handling.
- Successfully executed robot trajectories in the UR5e simulation.
- Verified successful workflow completion.
- Passed all 17 Python unit tests.

The TG-200 gripper is simulated independently through MQTT. Physical gripper attachment and collision-based object interaction with the UR5e are outside the current implementation scope.

## System Architecture

<p align="center">
  <img
    src="docs/architecture.svg"
    alt="UR5e Pick-and-Place System Architecture"
    width="100%"
  />
</p>

### Main Components

| Component             | Description                                                                      |
| --------------------- | -------------------------------------------------------------------------------- |
| `robotics_interfaces` | Custom ROS 2 interface definitions for object detections.                        |
| `robotics_vision`     | Simulated detection publisher, camera TF broadcaster, and detection transformer. |
| `robotics_pick_place` | Pick-and-place orchestration and UR5e motion integration.                        |
| `iodd`                | XML-based IODD parser.                                                           |
| `gripper`             | MQTT-facing gripper node, simulator, and parameter manager.                      |
| `mqtt`                | MQTT communication client.                                                       |
| `pick_place`          | Workflow, motion interfaces, and UR5e motion adapter.                            |

## Technology Stack

| Technology     | Purpose                                           |
| -------------- | ------------------------------------------------- |
| Python         | Application development                           |
| ROS 2 Lyrical  | Robot application framework                       |
| Gazebo         | UR5e simulation                                   |
| MoveIt 2       | Motion planning and trajectory execution          |
| ros2_control   | Robot controller integration                      |
| TF2            | Coordinate transformations                        |
| MQTT           | Gripper communication                             |
| Mosquitto      | MQTT broker                                       |
| IODD XML       | Device configuration and process data definitions |
| Docker         | Containerization                                  |
| Docker Compose | Service orchestration                             |
| unittest       | Unit testing                                      |

## Requirements

The project uses a Docker image based on `ros:lyrical-ros-base`.

The image installs:

- ROS 2 Lyrical
- MoveIt 2
- Gazebo and ROS-Gazebo integration
- Universal Robots simulation packages
- Universal Robots MoveIt configuration
- Mosquitto MQTT broker
- Python Paho MQTT client

### Host Requirements

- Docker Engine
- Docker Compose plugin
- Linux environment with Docker host-networking support
- Sufficient system resources to run Gazebo and MoveIt

A separate ROS 2 installation on the host is not required.

## Build and Run

### 1. Clone the Repository

```bash
git clone <YOUR_GITHUB_REPOSITORY_URL>
cd robotics-pick-place
```

Replace the placeholder with your actual GitHub repository URL.

### 2. Start the Application

From the project root:

```bash
cd docker
sudo docker compose up --build
```

The Compose configuration:

1. Builds the Docker image.
2. Starts the Mosquitto MQTT broker.
3. Sources the ROS 2 environment.
4. Builds the ROS 2 workspace using `colcon`.
5. Sources the workspace installation.
6. Launches the pick-and-place system.

Press `Ctrl+C` to stop the application.

To stop and remove the Compose container:

```bash
sudo docker compose down
```

## Launch Behavior

The launch file starts:

- UR5e Gazebo simulation.
- MoveIt motion-planning components.
- Camera TF broadcaster.
- Vision publisher.
- Detection transformer.
- MQTT gripper node.
- Pick-and-place orchestrator.

Some components use fixed launch delays of 8, 15, and 25 seconds to sequence startup. These delays are not explicit service-readiness checks.

Automatic pick-and-place execution is disabled by default through:

```yaml
auto_start: false
```

A valid detection can be received and logged without automatically starting robot motion.

Keep this safety setting enabled until the robot model, coordinate transformations, workspace limits, and target poses have been checked in simulation.

## Vision Pipeline

The vision pipeline consists of three main stages:

1. The simulated vision node publishes candidate object detections in `camera_frame`.
2. The camera TF broadcaster publishes the transform between `base_link` and `camera_frame`.
3. The detection transformer converts candidate poses into the `base_link` coordinate frame.

The orchestrator evaluates transformed detections before considering a pick operation.

### Detection Configuration

| Parameter                 |    Value |
| ------------------------- | -------: |
| Minimum confidence        |   `0.80` |
| Maximum reach             | `0.85 m` |
| Pre-grasp approach offset | `0.10 m` |

Detections that do not satisfy the configured validity, confidence, or reachability conditions are ignored.

## Gripper and IODD Integration

The application integrates a simulated TwoGrip TG-200 gripper through MQTT.

The gripper node loads the following IODD file:

```text
config/TwoGrip-TG200-IODD1.1.xml
```

The XML parser is implemented in:

```text
src/robotics_application/iodd/xml_parser.py
```

It extracts process data definitions and parameter metadata dynamically.

### Process Data

**ProcessDataIn**

- `TI_PartGripped`
- `TI_GripperOpen`
- `TI_GripperClosed`

**ProcessDataOut**

- `TI_CmdClose`
- `TI_CmdOpen`

The ProcessData fields are interpreted using bit offsets defined in the IODD rather than fixed offsets in the application.

### Device Parameters

| Parameter         | Index | Access     | Default / Meaning     |
| ----------------- | ----: | ---------- | --------------------- |
| `V_GrippingForce` |    64 | Read/Write | Default value: 50     |
| `V_CycleCounter`  |    65 | Read Only  | Gripper cycle counter |

Parameter access rights, defaults, bit lengths, and other metadata are obtained from the IODD.

## MQTT Communication

The gripper simulator communicates with the application through the Mosquitto MQTT broker.

All messages use JSON payloads with QoS 1.

### MQTT Topics

| Topic                         | Direction | Purpose                                                   |
| ----------------------------- | --------- | --------------------------------------------------------- |
| `gripper/commands`            | Subscribe | Receive gripper open/close commands and simulation input. |
| `gripper/parameters/read`     | Subscribe | Receive parameter read requests.                          |
| `gripper/parameters/write`    | Subscribe | Receive parameter write requests.                         |
| `gripper/parameters/response` | Publish   | Return parameter operation results.                       |
| `gripper/status`              | Publish   | Publish gripper state and feedback.                       |
| `gripper/process_data`        | Publish   | Publish encoded ProcessDataIn.                            |
| `gripper/error`               | Publish   | Report rejected or invalid requests.                      |

### Example Gripper Command

```json
{
  "close": true,
  "open": false,
  "object_present": true
}
```

The `object_present` field is a simulation input used to determine whether a close operation successfully grips a part.

It does not represent a physical force sensor or vision-based grasp sensor.

### Example Parameter Read Request

```json
{
  "index": 64
}
```

### Example Parameter Write Request

```json
{
  "index": 64,
  "value": 70
}
```

### Example Parameter Response

```json
{
  "index": 64,
  "value": 70,
  "operation": "write",
  "success": true
}
```

### Gripper Status

The simulator publishes status information at 10 Hz, including:

- `part_gripped`
- `gripper_open`
- `gripper_closed`
- `is_moving`
- `cycle_counter`

## Pick-and-Place Workflow

The orchestrator manages the application through a state-machine-based workflow.

The main stages are:

1. `HOME`
2. `PRE_GRASP`
3. `GRASP`
4. `CLOSE`
5. `VERIFY_GRIP`
6. `LIFT`
7. `PLACE`
8. `OPEN`
9. `RETREAT`
10. `COMPLETED`

The workflow also includes `RETRY_OPEN` for missed-grasp handling.

### Grasp Verification

The orchestrator checks gripper feedback before proceeding with the lift.

If the gripper reports:

```text
gripper_closed = true
part_gripped = false
```

The orchestrator identifies a missed grasp, reopens the gripper, and retries the operation.

The configured workflow supports a maximum of two grasp attempts.

## Error Handling

The gripper simulator implements several validation and error-handling behaviors.

### Conflicting Commands

Simultaneous open and close commands are rejected.

Example:

```json
{
  "close": true,
  "open": true
}
```

The request is rejected, an error is published, and the gripper state remains unchanged.

### Parameter Access Validation

Writing to a read-only parameter, such as `V_CycleCounter`, is rejected with a `PermissionError`.

Parameter writes must also satisfy the integer and bit-range constraints defined by the IODD.

### Actuator Settling

Gripper open and close operations take approximately one second.

During this period:

- `is_moving` remains true.
- Final status bits change after the operation completes.
- Additional commands during movement are rejected.

### Malformed MQTT Messages

Invalid JSON payloads and incorrect data types are rejected and reported through:

```text
gripper/error
```

## Testing

The project includes 17 Python unit tests covering the application components.

The tests cover:

- IODD XML parsing.
- Parameter access and validation.
- Gripper simulator behavior.
- ProcessData encoding.
- Conflicting commands.
- Missed-grasp handling.
- Vision simulator behavior.

### Run Unit Tests

From the repository root:

```bash
PYTHONPATH=src python3 -m unittest discover -s tests -v
```

**Verified result:** All 17 Python unit tests passed.

### Build the ROS 2 Workspace

The workspace can be built inside the running container:

```bash
source /opt/ros/lyrical/setup.bash
cd /workspace/ros2_ws
colcon build
source install/setup.bash
```

The Docker Compose startup command performs this build automatically.

## Testing MQTT Edge Cases

Start the application:

```bash
cd docker
sudo docker compose up -d
```

Open another terminal.

### Monitor Errors and Parameter Responses

```bash
docker exec robotics_ros2 python3 -c "import paho.mqtt.subscribe as s; s.callback(lambda c,u,m: print(m.topic, m.payload.decode()), ['gripper/error','gripper/parameters/response'], hostname='localhost')"
```

### Send a Conflicting Command

```bash
docker exec robotics_ros2 python3 -c "import paho.mqtt.publish as p; p.single('gripper/commands', '{\"close\": true, \"open\": true}', hostname='localhost')"
```

### Edge Case Test Scenarios

| Test                   | Input                                                                 | Expected Result                           |
| ---------------------- | --------------------------------------------------------------------- | ----------------------------------------- |
| Conflicting commands   | Close and open both true                                              | Request rejected with an error.           |
| Default gripping force | Read parameter index 64                                               | Returns value 50.                         |
| Read-only parameter    | Write parameter index 65                                              | Write rejected.                           |
| Valid parameter write  | Write index 64 with value 70                                          | Write succeeds.                           |
| Missed grasp           | Close with `object_present: false`                                    | Gripper closes without gripping a part.   |
| Full workflow retry    | Set `simulate_missed_grasps` to `1` in orchestrator launch parameters | Orchestrator detects failure and retries. |

For the full workflow retry test, the expected log messages include:

```text
Grasp failed. Preparing to retry.
Gripper reopened. Retrying grasp.
```

## Project Structure

```text
robotics-pick-place/
│
├── config/
│   └── TwoGrip-TG200-IODD1.1.xml    # Gripper device description (IODD)
│
├── docker/
│   ├── Dockerfile                   # Container image configuration
│   └── docker-compose.yml           # Multi-service container setup
│
├── docs/
│   ├── architecture.svg             # System architecture diagram
│   └── Robotics Application Developer.md  # Original assignment document
│
├── ros2_ws/
│   └── src/
│       ├── robotics_interfaces/     # Custom ROS 2 message definitions
│       ├── robotics_pick_place/     # Pick-and-place orchestration and launch
│       └── robotics_vision/         # ROS 2 vision and TF2 nodes
│
├── src/
│   └── robotics_application/
│       ├── gripper/                 # IODD gripper node and simulator
│       ├── iodd/                    # IODD XML parser
│       ├── mqtt/                    # MQTT communication client
│       ├── pick_place/              # Motion interface and workflow logic
│       └── vision/                  # Vision publisher and simulator
│
├── tests/                           # Unit tests for core components
│   ├── test_gripper_simulator.py
│   ├── test_iodd_parser.py
│   ├── test_parameter_manager.py
│   └── test_vision_simulator.py
│
├── execute_trajectory.py            # Standalone UR5e trajectory execution
├── planned_trajectory.json          # Sample planned robot trajectory
├── test.py                          # IODD parser verification script
├── test_moveit_planning.py          # MoveIt planning verification
├── git-history.txt                  # Git commit history
├── LICENSE                          # MIT License
└── README.md                        # Project documentation
```

## Additional Utilities

- `execute_trajectory.py` — standalone ROS 2 utility for executing a joint trajectory through the robot's joint trajectory controller.
- `planned_trajectory.json` — sample joint trajectory data consumed by the trajectory execution utility.
- `test.py` — standalone verification script.
- `test_moveit_planning.py` — standalone MoveIt motion-planning verification script.

These utilities are separate from the automatic Docker Compose launch workflow.

## Known Limitations

- The TG-200 gripper is simulated independently through MQTT and is not physically attached to the UR5e robot model.
- Collision-based gripper interaction and actual object transfer in Gazebo are not implemented.
- Camera transformations and simulated detections are configuration assumptions and require calibration for real-world deployment.
- Launch startup uses fixed delays rather than explicit readiness checks.
- The simulation runs in an empty Gazebo world.
- The application is not a validated production robot cell or a hardware-certified safety system.

## Future Improvements

- Integrate the gripper directly into the UR5e robot description.
- Add gripper geometry and collision models.
- Implement realistic object attachment and release in Gazebo.
- Replace simulated vision detections with a real camera pipeline.
- Introduce explicit node and service readiness checks.
- Validate physical object manipulation in simulation.

---

<p align="center">
  <strong>UR5e Pick-and-Place Application</strong><br>
  ROS 2 · MoveIt 2 · Gazebo · MQTT · TwoGrip TG-200 IODD
</p>

---

<h2 align="center">Author</h2>

<p align="center">
  <strong>Sanket Sadashiv Hajare</strong><br>
  Computer Engineering | Robotics & AI Enthusiast
</p>

<p align="center">
  Licensed under the <a href="LICENSE">MIT License</a>.
</p>
