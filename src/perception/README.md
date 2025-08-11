# Perception Module

This module is responsible for processing sensor data to understand the environment around the vehicle.

## Components

- **Sensor Fusion**: Combines data from multiple sensors (cameras, LiDAR, radar, etc.)
- **Object Detection**: Identifies and classifies objects in the environment
- **Lane Detection**: Recognizes road markings and lane boundaries
- **Traffic Sign Recognition**: Detects and interprets traffic signs and signals
- **Obstacle Detection**: Identifies potential hazards and obstacles
- **Environment Modeling**: Creates a comprehensive representation of surroundings

### Planning Components

- **World Model Interface (WMI)**: The sole entry point for all external data required for planning. Subscribes to data from other systems like perception, localization, and HD maps. Aggregates, time-synchronizes, and validates input data, presenting a unified "world view" to the planning modules.

- **Behavioral Planner (BP)**: Makes high-level tactical decisions based on the world state from the WMI and a long-term route. Decides what the vehicle should do next, such as "follow the current lane," "prepare to change lanes left," "stop for the traffic light," or "initiate an emergency stop."

- **Path Generation Engine (PGE)**: The core algorithmic module that takes the tactical decision from the BP and the detailed world state to compute a kinematically plausible, collision-free path. Represented as a sequence of waypoints (x,y,theta,v) over a short time horizon. May contain algorithms like A*, lattice planners, or optimization-based planners.

- **Safety & Feasibility Validator (SFV)**: Acts as an independent check on the output of the PGE. Takes the candidate path and subjects it to a rigorous set of deterministic checks. Verifies that the path is not only collision-free but also comfortable and physically executable by the vehicle.

- **Trajectory Publisher (TP)**: Performs final formatting and publishes validated paths to the downstream vehicle control system. Includes mechanisms to ensure the integrity of the published message.

## Safety Features

- Sensor redundancy and cross-validation
- Confidence scoring for detections
- Degraded mode operation for sensor failures
- Detection quality monitoring
- Independent trajectory validation
- Formal verification of planning algorithms
- Runtime monitoring of plan feasibility