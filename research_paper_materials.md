# Research Paper Material: SIGMA-Path Planner

## 1. Title
**SIGMA-Path: A Congestion-Aware "Spacer" Mobility Planner for Sparse UAV Ad-Hoc Networks**

## 2. Abstract
Unmanned Aerial Vehicle (UAV) networks, particularly Flying Ad-hoc Networks (FANETs), struggle with the "Connectivity vs. Efficiency" trade-off. Traditional "Greedy" planners prioritize speed but suffer from connectivity blackouts, while "Link-Hugging" planners maintain signal but induce massive CSMA/CA congestion by clustering drones. This paper proposes **SIGMA-Path (Signal-Informed Gradient Mobility Architecture)**, a novel decentralized planner that utilizes **Interference Field Optimization**. By implementing a macro-level "Congestion Tax" and micro-level "Repulsive Field Steering," SIGMA-Path guides UAVs into the "Goldilocks Zone" (110m)—an optimal spacing that minimizes interference while guaranteeing connectivity. Simulation results in diverse stochastic environments show that SIGMA-Path improves **Connectivity Service by 22.58%** and **Throughput by 5.2%** compared to greedy baselines, validating the "Valley of Silence" navigation strategy.

## 3. Introduction
*   **Context**: The rise of autonomous UAV missions (Search & Rescue, Surveillance) in signal-denied environments.
*   **Problem Statement**: 
    1.  Sparse networks lead to frequent disconnections (The Greedy Failure).
    2.  Simply seeking strong signals leads to "Swarm Saturation" and packet collisions (The Hugging Failure).
*   **Contribution**: 
    1.  **Congestion-Aware FSM**: A state machine that penalizes dense clusters.
    2.  **Repulsive Field Micro-Steering**: A local collision avoidance system that acts as an "Interference Shield."
    3.  **Geometric Stress Test**: Validating performance in highly fragmented, randomized environments.

## 4. Related Work
*   **Greedy Forwarding**: Pros/Cons (Fast but unreliable).
*   **SNR-Based Mobility**: Previous works that maximize signal strength but ignore network capacity (e.g., potential fields).
*   **Gap Summary**: Lack of planners that actively account for *mac-layer contention* (CSMA) in their mobility cost function.

## 5. System Model
### 5.1 Network Architecture
*   **Nodes**: 1 Mission Drone + $N$ Stochastic Relay Drones.
*   **Protocol Stack**: 
    *   Routing: Q-Learning Geographic (QGeo).
    *   MAC: 802.11b (CSMA/CA) with 120m SINR threshold.

### 5.2 The SIGMA-Path Planner
#### A. Macro-Planning (The Strategist)
*   **Objective**: Find a path that minimizes $Cost_{total}$.
*   **Cost Function**: $J(u, v) = W_{fast} \cdot Dist(u, v) + W_{conn} \cdot \Omega(u, v)$
*   **Congestion Tax ($\Omega$)**:
    *   $\Omega = ( \frac{|d - d_{opt}|}{k} )^2 \times (1 + \alpha \cdot N_{neighbors})$
    *   This penalizes nodes with $>2$ neighbors, forcing routes to the network edge.

#### B. Micro-Steering (The Pilot)
*   **Repulsive Field**: 
    *   $\vec{F}_{net} = \sum_{i \in Neighbors} \left( \frac{100 - d_i}{100} \cdot \vec{u}_{away} \right)$
*   **Behavior**: The drone "surfs" the repulsive waves of the swarm, naturally settling into the gaps between clusters.

## 6. Simulation & Methodology
### 6.1 Setup
*   **Simulator**: High-Fidelity Discrete Event Simulator (Python/SimPy).
*   **Scenarios**: 500x500m Map, Randomized Start/Goal (>200m separation).
*   **Traffic**: Poisson (5 packets/sec, 1KB payload).

### 6.2 Benchmarking
*   **Baseline**: Stochastic Greedy Planner.
*   **Metrics**: PDR, Throughput, Connectivity Service (Availability), Path Efficiency.

## 7. Results & Discussion
### 7.1 Connectivity vs. Path Length
*   **Availability**: SIGMA-Path maintained connection for **83.81%** of the mission vs. 61.22% for Greedy.
*   **The Cost**: This required a **43% increase in path length** (Detour Cost), essentially trading battery for reliable data.

### 7.2 The "Valley of Silence" Effect
*   **Throughput**: Despite the longer path (more hops), throughput *increased* by 26 Kbps. 
*   **Reasoning**: By avoiding the "Mosh Pit" of dense relays, SIGMA reduced the Bit Error Rate (BER) and contention window wait times, proving that "Longer but Cleaner" is better than "Shorter but Crowded."

## 8. Conclusion
SIGMA-Path demonstrates that **Interference Avoidance** is as critical as Signal Maintenance in FANETs. Future work will integrate **Energy-Awareness** into the cost function to dynamically balance the "Detour Cost" based on remaining battery life.
