# FANET FSM Connectivity Planner

This project implements a Finite State Machine (FSM) trajectory planner for a mobile UAV in a Fanet (Flying Ad-hoc Network) environment. The goal is to navigate a drone from one corner of a 1000m x 1000m map to the opposite corner while maintaining connectivity through a network of static relay drones.

## Project Overview

### Scenario Configuration
- **Mobile Drone (ID 9)**: Starts at `(10, 10, 100)`, target is `(1000, 1000, 100)`. Speed is set to 50 m/s.
- **Static Relays (IDs 0-8)**: 9 drones generated randomly based on the seed, serving as standstill communication relays.
- **MAC Layer**: Uses **CSMA/CA** for channel access.
- **Physical Layer**: Standard 802.11b-like parameters with SINR-based reception.

### Implemented Files
1.  `mobility/fsm_connectivity_planner.py`: The core logic for the FSM and Dijkstra-based pathfinding.
2.  `mobility/static_mobility.py`: Standstill mobility model for the relay nodes.
3.  `entities/drone.py`: Modified to assign `StaticMobility` to drones 0-8 and `FsmConnectivityPlanner` to drone 9.
4.  `simulator/simulator.py`: Modified to set custom starting positions and speeds for the specific mission.

---

## FSM Logic Explanation

The mobile drone operates under a 4-state Finite State Machine:

1.  **PLANNING**: 
    - Triggered at simulation start.
    - Builds a weighted graph where nodes are the drone's start point, the goal, and all static relay positions.
    - Executes **Dijkstra's Algorithm** to find the path that minimizes the cost function:
      `Cost = (w_fast * distance) + (w_conn * connectivity_penalty)`
    - The connectivity penalty increases significantly for distances exceeding the communication range (300m).

2.  **NAVIGATING**:
    - The drone follows the sequence of waypoints generated during the planning phase.
    - In each step, it checks its current distance to the nearest relay.
    - If the distance exceeds `SENSING_RANGE` (750m by default), it detects an "Extreme Connectivity Loss" and transitions to recovery.

3.  **RECOVERY**:
    - Triggered upon total loss of signal.
    - The drone stops moving toward the goal and instead heads back toward the `last_connected_pos`.
    - Once it returns within a safe range (90% of `comm_range`), it transitions back to **NAVIGATING**.

4.  **GOAL_REACHED**:
    - Triggered when the drone is within 5m of the final destination.
    - The drone stops moving and awaits the end of the simulation.

---

## How to Change Planner Weights

The priority balance between "moving fast" and "staying connected" is controlled by two weights in the `FsmConnectivityPlanner` class.

**File Location:** `/home/zenith/Documents/UavNetSim-v1/mobility/fsm_connectivity_planner.py`

Around line 32, you will find:
```python
# Weights for fastest way vs connectivity
self.w_fast = 0.4  # Weight for path length (lower = favors shorter distance)
self.w_conn = 0.6  # Weight for connectivity (higher = stays closer to relays)
```

- **To prioritize speed (Fastest Way)**: Increase `w_fast` or decrease `w_conn`. The drone will ignore relays and head more directly to the goal.
- **To prioritize connectivity**: Increase `w_conn`. The drone will be willing to take a much longer path (zig-zagging) to stay within the range of static relays.

---

## Mission Metrics
At the end of the simulation, a mission summary is printed to the console:
- **Percentage of Time Connected**: Ratio of simulation steps where the drone was within 300m of a relay.
- **Average Distance to Nearest Relay**: Lower values indicate better connectivity maintenance.
- **FSM Recovery Count**: Number of times the drone had to turn back to find a signal.
- **Residual Energy**: Current battery level after the flight.
