import numpy as np
import math
import random
import os
from utils import config
from utils.util_function import euclidean_distance_3d
from simulator.log import logger

class FsmConnectivityPlanner:
    """
    FSM-based Trajectory Planner for a UAV in a FANET.
    States:
    - PLANNING: Calculate the best route using static drones as relays.
    - NAVIGATING: Following the planned route.
    - CONNECTIVITY_ADJUST: Adjusting position to maintain signal.
    - GOAL_REACHED: Drone has arrived at the destination.
    """

    def __init__(self, drone):
        self.model_identifier = 'FSMConnectivityPlanner'
        self.my_drone = drone
        self.env = drone.simulator.env
        
        # Scenario setup
        self.start_pos = list(drone.coords)
        self.goal_pos = list(map(float, config.MISSION_GOAL.split(',')))
        
        # Parameters
        self.position_update_interval = 2 * 1e5  # 0.2s
        self.speed = drone.speed
        
        print(f"SIGMA-Path Initialized. Target Goal: {self.goal_pos}")
        self.comm_range = 120.0  # Target communication range for connectivity
        
        # Weights for fastest way vs connectivity
        self.w_fast = config.PLANNER_W_FAST
        self.w_conn = config.PLANNER_W_CONN
        
        # FSM State
        self.state = "PLANNING"
        self.waypoints = []
        self.current_wp_idx = 0
        
        self.trajectory = []
        self.metrics_history = []
        self.my_drone.simulator.env.process(self.mobility_update())
        self.my_drone.simulator.env.process(self.report_metrics())
        
        # Start dynamic re-planning if in stochastic environment
        if config.STOCHASTIC_RELAYS:
            self.my_drone.simulator.env.process(self.dynamic_replanning_loop())

    def dynamic_replanning_loop(self):
        """
        Periodically re-calculate the best route to account for moving relays.
        """
        while self.state != "GOAL_REACHED":
            yield self.env.timeout(config.DYNAMIC_REPLANNING_INTERVAL)
            if self.state == "NAVIGATING":
                logger.info(f"At time: {self.env.now} (us) ---- UAV: {self.my_drone.identifier} Triggering DYNAMIC RE-PLANNING.")
                self.plan_route()

    def mobility_update(self):
        while True:
            if self.state == "PLANNING":
                self.plan_route()
                if self.waypoints:
                    self.state = "NAVIGATING"
                else:
                    # If no path found, try moving directly but it might be disconnected
                    self.waypoints = [self.goal_pos]
                    self.state = "NAVIGATING"
            
            elif self.state == "NAVIGATING":
                self.navigate_step()
                
            elif self.state == "RECOVERY":
                self.recovery_step()
                
            elif self.state == "GOAL_REACHED":
                pass

            # Update trajectory for visualization
            self.trajectory.append(list(self.my_drone.coords))
            
            # Record metrics
            dist_to_goal = euclidean_distance_3d(self.my_drone.coords, self.goal_pos)
            
            nearest_dist = float('inf')
            nearest_id = -1
            for d in self.my_drone.simulator.drones:
                if d.identifier != self.my_drone.identifier:
                    d_dist = euclidean_distance_3d(self.my_drone.coords, d.coords)
                    if d_dist < nearest_dist:
                        nearest_dist = d_dist
                        nearest_id = d.identifier
            
            is_connected = nearest_dist < self.comm_range
            
            self.metrics_history.append({
                'time': self.env.now / 1e6,
                'state': self.state,
                'pos': list(self.my_drone.coords),
                'dist_to_goal': dist_to_goal,
                'nearest_relay_dist': nearest_dist,
                'nearest_relay_id': nearest_id,
                'is_connected': is_connected
            })
            
            yield self.env.timeout(self.position_update_interval)
            
            # Energy consumption
            v = self.speed if self.state != "GOAL_REACHED" else 0
            energy_consumption = (self.position_update_interval / 1e6) * self.my_drone.energy_model.power_consumption(v)
            self.my_drone.residual_energy -= energy_consumption

    def report_metrics(self):
        """
        Periodically print drone status or print a final summary at the end.
        """
        # Wait for mission completion or a fallback timeout
        max_wait = config.SIM_TIME
        if config.USE_LIMITED_TIME > 0:
            max_wait = config.USE_LIMITED_TIME * 1e6
            
        yield self.env.any_of([self.my_drone.simulator.mission_end_event, self.env.timeout(max_wait - 1)])
        
        sim_duration = self.env.now / 1e6
        print("\n" + "="*60)
        print(f"MISSION SUMMARY: SIGMA-Path (UAV {self.my_drone.identifier})")
        print("-"*60)
        print(f"Setup: {'STOCHASTIC' if config.STOCHASTIC_RELAYS else 'DETERMINISTIC'} Environment")
        print(f"Map Size: {config.MAP_LENGTH}m x {config.MAP_WIDTH}m")
        print(f"Number of Drones: {config.NUMBER_OF_DRONES}")
        print(f"Target Comm Range: {self.comm_range}m")
        print(f"Weights: [Speed: {self.w_fast}, Connectivity: {self.w_conn}]")
        print(f"Seed: {self.my_drone.simulator.seed}")
        print(f"Simulation Time: {sim_duration:.2f} s")
        print("-"*60)
        
        if not self.metrics_history:
            print("No metrics recorded.")
            return

        final = self.metrics_history[-1]
        
        connection_loss_count = 0
        was_connected = True
        connected_steps = 0
        total_relay_dist = 0
        recovery_entries = 0
        was_recovery = False
        
        for m in self.metrics_history:
            if m['is_connected']:
                connected_steps += 1
            
            total_relay_dist += m['nearest_relay_dist']
            
            if not m['is_connected'] and was_connected:
                connection_loss_count += 1
            was_connected = m['is_connected']
            
            if m['state'] == "RECOVERY" and not was_recovery:
                recovery_entries += 1
            was_recovery = (m['state'] == "RECOVERY")

        total_steps = len(self.metrics_history)
        conn_ratio = (connected_steps / total_steps) * 100 if total_steps > 0 else 0
        avg_relay_dist = total_relay_dist / total_steps if total_steps > 0 else 0

        total_distance = sum(euclidean_distance_3d(self.metrics_history[i]['pos'], self.metrics_history[i-1]['pos']) 
                             for i in range(1, len(self.metrics_history)))

        # PDR calculation for this drone
        gen_pkts = self.my_drone.simulator.metrics.datapacket_generated_per_drone[self.my_drone.identifier]
        drone_9_arrived_ids = self.my_drone.simulator.metrics.datapacket_arrived_per_drone[self.my_drone.identifier]
        arr_pkts = len(drone_9_arrived_ids)
        pdr = (arr_pkts / gen_pkts * 100) if gen_pkts > 0 else 0

        # Latency and Throughput for Drone 9 only
        m_obj = self.my_drone.simulator.metrics
        drone_9_latencies = [m_obj.deliver_time_dict[pid] for pid in drone_9_arrived_ids if pid in m_obj.deliver_time_dict]
        drone_9_throughputs = [m_obj.throughput_dict[pid] for pid in drone_9_arrived_ids if pid in m_obj.throughput_dict]
        
        avg_latency = np.mean(drone_9_latencies) / 1e3 if drone_9_latencies else 0 # ms
        avg_throughput = np.mean(drone_9_throughputs) / 1e3 if drone_9_throughputs else 0 # Kbps

        # Path Efficiency (Direct Distance / (Traveled + Remaining))
        avg_speed = total_distance / sim_duration if sim_duration > 0 else 0
        direct_dist = euclidean_distance_3d(self.start_pos, self.goal_pos)
        
        # New formula: total expected path length vs direct distance
        traj_efficiency = (direct_dist / (total_distance + final['dist_to_goal'])) if (total_distance + final['dist_to_goal']) > 0 else 0

        print(f"Final Outcome: {self.state}")
        print(f"Packet Delivery Ratio (PDR): {pdr:.2f} % ({arr_pkts}/{gen_pkts})")
        print(f"Average E2E Latency: {avg_latency:.2f} ms")
        print(f"Average Throughput: {avg_throughput:.2f} Kbps")
        print(f"Connectivity Service (Connected/Total Steps): {connected_steps} / {total_steps}")
        print(f"Avg Relay Proximity: {avg_relay_dist:.2f} m")
        print(f"Path Efficiency (Direct/Projected): {traj_efficiency:.4f}")
        print(f"Average Flight Speed: {avg_speed:.2f} m/s")
        print(f"Total Distance Traveled: {total_distance:.2f} m")
        print(f"Final Distance to Goal: {final['dist_to_goal']:.2f} m")
        print(f"Connection Drops: {connection_loss_count}")
        print(f"FSM Recovery Triggered: {recovery_entries} times")
        print(f"Waypoints Visited: {self.current_wp_idx}/{len(self.waypoints)}")
        print(f"Energy Consumed: {(config.INITIAL_ENERGY - self.my_drone.residual_energy):.2f} J")
        print(f"Residual Energy: {self.my_drone.residual_energy:.2f} J")
        print("="*60 + "\n")
        
        # Write to log file
        summary_path = os.path.join(config.LOG_DIR, f"summary_drone_{self.my_drone.identifier}.txt")
        with open(summary_path, "w") as f:
            f.write("="*60 + "\n")
            f.write(f"MISSION SUMMARY: UAV {self.my_drone.identifier} (OBSERVED DRONE)\n")
            f.write("-" * 60 + "\n")
            f.write(f"Setup: {'STOCHASTIC' if config.STOCHASTIC_RELAYS else 'DETERMINISTIC'} Environment\n")
            f.write(f"Map Size: {config.MAP_LENGTH}m x {config.MAP_WIDTH}m\n")
            f.write(f"Number of Drones: {config.NUMBER_OF_DRONES}\n")
            f.write(f"Target Comm Range: {self.comm_range}m\n")
            f.write(f"Weights: [Speed: {self.w_fast}, Connectivity: {self.w_conn}]\n")
            f.write(f"Seed: {self.my_drone.simulator.seed}\n")
            f.write(f"Simulation Time: {sim_duration:.2f} s\n")
            f.write("-" * 60 + "\n")
            f.write(f"Final Outcome: {self.state}\n")
            f.write(f"Packet Delivery Ratio (PDR): {pdr:.2f} % ({arr_pkts}/{gen_pkts})\n")
            f.write(f"Average E2E Latency: {avg_latency:.2f} ms\n")
            f.write(f"Average Throughput: {avg_throughput:.2f} Kbps\n")
            f.write(f"Connectivity Service (Connected/Total Steps): {connected_steps} / {total_steps}\n")
            f.write(f"Avg Relay Proximity: {avg_relay_dist:.2f} m\n")
            f.write(f"Path Efficiency (Direct/Projected): {traj_efficiency:.4f}\n")
            f.write(f"Average Flight Speed: {avg_speed:.2f} m/s\n")
            f.write(f"Total Distance Traveled: {total_distance:.2f} m\n")
            f.write(f"Final Distance to Goal: {final['dist_to_goal']:.2f} m\n")
            f.write(f"Connection Drops: {connection_loss_count}\n")
            f.write(f"FSM Recovery Triggered: {recovery_entries} times\n")
            f.write(f"Waypoints Visited: {self.current_wp_idx}/{len(self.waypoints)}\n")
            f.write(f"Energy Consumed: {(config.INITIAL_ENERGY - self.my_drone.residual_energy):.2f} J\n")
            f.write(f"Residual Energy: {self.my_drone.residual_energy:.2f} J\n")
            f.write("="*60 + "\n")

        # Save waypoints history
        wp_path = os.path.join(config.LOG_DIR, f"waypoints_drone_{self.my_drone.identifier}.txt")
        with open(wp_path, "w") as f:
            f.write(f"Waypoints for UAV {self.my_drone.identifier} Path Plan:\n")
            for idx, wp in enumerate(self.waypoints):
                f.write(f"WP {idx}: {wp}\n")
            f.write("\nActual Trajectory (Recorded positions):\n")
            for step in self.metrics_history:
                f.write(f"T: {step['time']:.2f}s | Pos: {step['pos']} | RelayDist: {step['nearest_relay_dist']:.2f}m | State: {step['state']}\n")

    def plan_route(self):
        """
        Builds a connectivity graph and finds the best path using Dijkstra-like approach
        considering both distance and connectivity.
        """
        static_drones = [d for d in self.my_drone.simulator.drones if d.identifier != self.my_drone.identifier]
        nodes = [self.my_drone.coords] + [d.coords for d in static_drones] + [self.goal_pos]
        n = len(nodes)
        
        # Adjacency matrix for weighted graph
        # We need to scale these values so w_fast and w_conn can compete.
        # Max map diagonal is ~1414m.
        max_dist = config.MAP_LENGTH * 1.414
        
        adj = np.full((n, n), float('inf'))
        for i in range(n):
            for j in range(n):
                if i == j: continue
                dist = euclidean_distance_3d(nodes[i], nodes[j])
            
                # Elastic Cutoff: Instead of Infinity, we use a massive penalty.
                # This ensures the drone only takes 'Risky Jumps' if NO relay path exists.
                if self.w_conn > 0 and dist > self.comm_range * 1.8:
                    adj[i][j] = max_dist * 100
                    continue
            
                # --- Congestion-Aware Spacer Cost (Solution #4) ---
                # 1. Neighbor Density Check (Congestion Tax)
                # Count how many neighbors are within 150m of the target node 'j'
                neighbor_count = 0
                if j > 0 and j < n - 1: # If 'j' is a relay drone
                     relay_coords = nodes[j]
                     for k in range(1, n - 1): # Check against other relays
                         if k != j:
                             if euclidean_distance_3d(relay_coords, nodes[k]) < 150.0:
                                 neighbor_count += 1
                
                # Congestion Multiplier: 1.0 (Lonely) to 3.0 (Crowded)
                congestion_multiplier = 1.0 + (neighbor_count * 0.5)

                d_opt = 110.0 # Target 110m 
                
                # Parabolic Spacer Penalty
                spacer_penalty = ((abs(dist - d_opt) / 50.0) ** 2)
                
                # Cross-Layer Feedback (Q-Values)
                q_multiplier = 1.0
                if hasattr(self.my_drone.routing_protocol, 'q_table'):
                    drone_j_id = j - 1
                    if 0 <= drone_j_id < self.my_drone.simulator.n_drones:
                        q_val = self.my_drone.routing_protocol.q_table.q_table[drone_j_id].mean()
                        q_multiplier = 1.0 + abs(min(q_val, 0)) / 10.0

                # Final Connected Cost: Spacer + Congestion + Q-Value
                conn_penalty = spacer_penalty * congestion_multiplier * q_multiplier
                
                # Adjusted Macro Weight
                cost = (self.w_fast * dist) + (self.w_conn * conn_penalty * 200)
                
                adj[i][j] = cost

        # Simple Dijkstra
        dist_to = [float('inf')] * n
        parent = [-1] * n
        dist_to[0] = 0
        visited = [False] * n
        
        for _ in range(n):
            u = -1
            for i in range(n):
                if not visited[i] and (u == -1 or dist_to[i] < dist_to[u]):
                    u = i
            
            if dist_to[u] == float('inf'): break
            visited[u] = True
            
            for v in range(n):
                if adj[u][v] != float('inf'):
                    if dist_to[u] + adj[u][v] < dist_to[v]:
                        dist_to[v] = dist_to[u] + adj[u][v]
                        parent[v] = u
        
        # Reconstruct path
        path = []
        curr = n - 1
        curr_indices = []
        while curr != -1:
            path.append(nodes[curr])
            curr_indices.append(curr)
            curr = parent[curr]
        
        path.reverse()
        curr_indices.reverse()
        self.waypoints = path[1:] # Skip start pos
        self.current_wp_idx = 0
        
        # Log the plan for verification
        logger.info(f"At time: {self.env.now} (us) ---- UAV: {self.my_drone.identifier} "
                    f"PLANNED PATH: {len(self.waypoints)} waypoints. Node Indices: {curr_indices}")
        for idx, wp in enumerate(self.waypoints):
            logger.info(f"  Waypoint {idx+1}: {wp}")

    def navigate_step(self):
        cur_pos = np.array(self.my_drone.coords)
        dist_to_final_goal = euclidean_distance_3d(cur_pos, self.goal_pos)

        if self.current_wp_idx >= len(self.waypoints):
            # Only declare goal reached if we are actually at the destination
            if dist_to_final_goal < 15: 
                self.state = "GOAL_REACHED"
                if not self.my_drone.simulator.mission_end_event.triggered:
                    self.my_drone.simulator.mission_end_event.succeed()
            else:
                # We have no waypoints but aren't at the goal. 
                # This happens if plan_route failed to find a connected chain.
                if self.env.now % 5e6 == 0:
                    logger.warning(f"UAV {self.my_drone.identifier} is STUCK (No Path). Waiting for replan...")
            return

        target = self.waypoints[self.current_wp_idx]
        cur_pos = np.array(self.my_drone.coords)
        target_pos = np.array(target)
        
        dist = np.linalg.norm(target_pos - cur_pos)
        if dist < 5: # Waypoint reached
            self.current_wp_idx += 1
            return
            
        direction = (target_pos - cur_pos) / dist
        step_dist = self.speed * (self.position_update_interval / 1e6)
        
        # Precise arrival: If we are closer than one step, just land on the target
        if dist <= step_dist:
            self.my_drone.coords = target_pos.tolist()
            self.current_wp_idx += 1
            return

        step = direction * step_dist
        
        # --- Repulsive Field Steering (Solution #4) ---
        # Instead of just "Nearest Relay", we sum the vectors of ALL nearby drones
        # to create a "Pressure Field" that pushes us away from clusters.
        
        repulsive_force = np.array([0.0, 0.0, 0.0])
        attractive_force = np.array([0.0, 0.0, 0.0])
        min_relay_dist = float('inf') # Needed for recovery check
        
        d_opt = 110.0
        
        for d in self.my_drone.simulator.drones:
            if d.identifier != self.my_drone.identifier:
                d_coord = np.array(d.coords)
                d_dist = np.linalg.norm(d_coord - cur_pos)
                
                if d_dist < min_relay_dist:
                    min_relay_dist = d_dist
                
                # Case 1: Too Close (Interference) -> PUSH
                if d_dist < 100.0:
                    try:
                        push_dir = (cur_pos - d_coord) / d_dist
                    except RuntimeWarning:
                        push_dir = np.array([0.0,0.0,0.0])
                        
                    # Strength grows as we get closer
                    strength = (100.0 - d_dist) / 100.0 
                    repulsive_force += push_dir * strength
                
                # Case 2: In Range but drifting -> PULL (Only from the designated target if known, or nearest)
                # For micro-steering, we generally want to be pulled by the 'Structure' of the swarm
                elif d_dist < 150.0 and d_dist > 120.0:
                    pull_dir = (d_coord - cur_pos) / d_dist
                    attractive_force += pull_dir * 0.5 # Weak pull to keep in range

        # Combine Forces
        # We only apply steering if we are actually near drones
        total_steering = repulsive_force + attractive_force
        norm_steering = np.linalg.norm(total_steering)
        
        if norm_steering > 0.1 and self.w_conn > 0:
            steering_dir = total_steering / norm_steering
            
            # Blend with Mission (Mission is Dominant)
            w_mission = max(self.w_fast, 0.7)
            w_safety = min(self.w_conn, 0.3)
            
            combined_vector = (direction * w_mission) + (steering_dir * w_safety)
            final_norm = np.linalg.norm(combined_vector)
            
            if final_norm > 0:
                nudge_direction = combined_vector / final_norm
                # Forward Progress Check (Don't fly backward)
                if np.dot(nudge_direction, direction) > -0.2: 
                    step = nudge_direction * step_dist

        # IF connectivity is extremely poor (Disconnected)
        if min_relay_dist > self.comm_range * 1.5 and self.w_conn > 0.5:
             logger.info(f"At time: {self.env.now} (us) ---- UAV: {self.my_drone.identifier} EXTREME CONNECTIVITY LOSS. Entering RECOVERY.")
             self.state = "RECOVERY"
             self.last_connected_pos = cur_pos.tolist()
             return

        self.my_drone.coords = (cur_pos + step).tolist()
        
    def recovery_step(self):
        """
        Move back towards the last known connected position to regain signal.
        """
        if not hasattr(self, 'last_connected_pos'):
            self.state = "PLANNING"
            return
            
        cur_pos = np.array(self.my_drone.coords)
        target_pos = np.array(self.last_connected_pos)
        
        dist = np.linalg.norm(target_pos - cur_pos)
        if dist < 5: 
            # Re-plan or wait
            self.state = "PLANNING"
            return
            
        direction = (target_pos - cur_pos) / dist
        step = direction * (self.speed * 0.5) * (self.position_update_interval / 1e6) # Move slower in recovery
        self.my_drone.coords = (cur_pos + step).tolist()
        
        # Check if regained connectivity
        nearest_dist = float('inf')
        for d in self.my_drone.simulator.drones:
            if d.identifier != self.my_drone.identifier:
                d_dist = euclidean_distance_3d(self.my_drone.coords, d.coords)
                if d_dist < nearest_dist: nearest_dist = d_dist
        
        if nearest_dist < self.comm_range * 0.9: # Hysteresis
            logger.info(f"At time: {self.env.now} (us) ---- UAV: {self.my_drone.identifier} REGAINED CONNECTION.")
            self.state = "NAVIGATING"
