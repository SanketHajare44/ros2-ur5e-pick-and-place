# Robotics Application Developer — Practical Assessment - GitHub

## Overview
Build a containerized **ROS 2 (Python)** pick-and-place application using a **Universal Robot (`ur5e`)** in simulation, driven by an **MQTT-bridged IODD Gripper Node** and a **simulated vision feed**.
The goal is not heavy math or massive codebases. The goal should be that it is clean system design, careful specification reading, and handling realistic edge cases.


## Provided Files
* `TwoGrip-TG200-IODD1.1.xml` — IO-Link Device Description (IODD v1.1) for the **TwoGrip TG-200** 2-finger parallel electric gripper.
* Any additional files should be declared and a proper reason shall be given on why it was needed.

## Architecture Expectations
Your solution should connect three main components inside a single container:
1. **Simulated Vision Node (`vision_publisher_node`)**: Publishes candidate object poses in a camera frame (with TF transform to the robot base frame) along with confidence/validity signals.
2. **IODD Gripper Node (`gripper_iodd_node`)**: Parses `TwoGrip-TG200-IODD1.1.xml` at startup and bridges the gripper's I/O bits and parameters over a local **MQTT** broker (`mosquitto`).
3. **UR Pick-and-Place Orchestrator (`pick_place_node`)**: Validates detections, moves the simulated `ur5e` arm through a pick-and-place sequence, coordinates gripper actions via MQTT, and handles failure/edge cases.

## Functional & Edge-Case Requirements

### 1. Dynamic IODD Parsing & MQTT Bridge
* Parse `TwoGrip-TG200-IODD1.1.xml` directly rather than hardcoding bit offsets, subindices, or parameter indexes.
* Expose cyclic process data (`ProcessDataOut` commands and `ProcessDataIn` status) and acyclic parameters (`GrippingForce` at Index `64`, `rw`, default `50`; `CycleCounter` at Index `65`, `ro`) over MQTT.
* Enforce access rights (`ro` parameters cannot be overwritten) and document your MQTT topic/payload format clearly in `README.md`.

### 2. Gripper Behavior & Edge Cases
* **Conflicting Commands:** Reject or safely handle simultaneous close and open commands (`CmdClose = 1` and `CmdOpen = 1`).
* **Actuator Settling:** Model realistic open/close travel delay before asserting final status bits rather than switching state instantaneously.
* **Missed Grasp Detection:** Handle cases where the gripper closes (`GripperClosed = 1`) without grasping an object (`PartGripped = 0`).

### 3. Vision Filtering & Pick-and-Place Flow
* Filter out low-confidence or out-of-reach detections and transform valid poses into the robot's reference frame before planning/executing motion.
* Execute an end-to-end pick-and-place cycle (**Home --> Pre-Grasp --> Grasp --> Close --> Verify Grip --> Lift --> Place --> Open --> Retreat**).
* On a missed grasp, do not carry an empty gripper to the drop location—abort lift, reopen, log the event, and retry (e.g., at least one retry attempt). This should work in any point and for any location.

### 4. One-Command Containerized Execution & Clean Exit
* Provide a `Dockerfile` (and optional `docker-compose.yml` or entrypoint script) that starts the broker, simulation, and ROS 2 nodes in one command.
* Ensure pressing `Ctrl+C` (or completing the demo run) shuts down child processes cleanly without hanging.

## Optional Bonus (Extra Credit will be given)
* **Web UI:** A lightweight React, Vue, or plain HTML/JS dashboard showing live gripper status bits, cycle counter, and pick-and-place state.

## Submission Guidelines
1. Push your project to a **public GitHub repository**.
2. Include a clear `README.md` covering:
   * Exact build & run command(s)
   * System/MQTT topic overview
   * How you tested edge cases and how to verify a successful run
3. Send the repository link before the deadline. Be prepared to walk through your code, IODD mapping choices, and failure handling during the technical interview.

## What I will do?
1. I will be cloning your repository. Hence, your repo should be easy to access. History of your gitpush shall be recorded in a .txt file. Links to your repo should be submitted to Eduplus or to the same email where received.
2. Your complete code should run in one single command and in a docker. Additionally, all the above data is completely dummy and has no relevance to any organisation. However, the data is ready to be used.
3. An extra credit will be given whose code is as small as possible in size when build is completed.
4. When using ROS2, Lyrical should be used in any case. If any other ROS2 version is used, a proper explanation shall be given with proof. If proof is not satisfactory, we will deduct a credit point.
5. Whatever is mentioned and used in this project will be asked (if selected into second round). Hence, prepare accordingly. ALL THE BEST!

