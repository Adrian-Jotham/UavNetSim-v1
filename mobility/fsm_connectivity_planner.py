import numpy as np
import math
import random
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
        self.start_pos = [0, 0, 100]
        self.goal_pos = [config.MAP_LENGTH, config.MAP_WIDTH, 100]
        
        # Parameters
        self.position_update_interval = 2 * 1e5  # 0.2s
        self.speed = drone.speed
        self.comm_range = 300  # Target communication range for connectivity
        
        # Weights for fastest way vs connectivity
        self.w_fast = 0.1
        self.w_conn = 0.9
        
        # FSM State
        self.state = "PLANNING"
        self.waypoints = []
        self.current_wp_idx = 0
        
        self.trajectory = []
        self.metrics_history = []
        self.my_drone.simulator.env.process(self.mobility_update())
        self.my_drone.simulator.env.process(self.report_metrics())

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
        yield self.env.timeout(config.SIM_TIME - 1)
        
        print("\n" + "="*50)
        print(f"MISSION SUMMARY FOR DRONE {self.my_drone.identifier}")
        print("="*50)
        
        if not self.metrics_history:
            print("No metrics recorded.")
            return

        final = self.metrics_history[-1]
        start = self.metrics_history[0]
        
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

        print(f"Final State: {final['state']}")
        print(f"Total Distance Traveled: {total_distance:.2f} m")
        print(f"Final Distance to Goal: {final['dist_to_goal']:.2f} m")
        print(f"Connection Status: {'CONNECTED' if final['is_connected'] else 'DISCONNECTED'}")
        print(f"Percentage of Time Connected: {conn_ratio:.2f} %")
        print(f"Average Distance to Nearest Relay: {avg_relay_dist:.2f} m")
        print(f"Connections Lost During Mission: {connection_loss_count}")
        print(f"FSM Recovery Count: {recovery_entries}")
        print(f"Waypoints Visited: {self.current_wp_idx}/{len(self.waypoints)}")
        print(f"Residual Energy: {self.my_drone.residual_energy:.2f} J")
        print("="*50 + "\n")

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
                
                # Connectivity check
                if dist < self.comm_range:
                    # Good connectivity: Penalty is low (0 to 1)
                    conn_penalty = (dist / self.comm_range)
                elif dist < config.SENSING_RANGE:
                    # Poor connectivity: Penalty increases
                    conn_penalty = (dist / self.comm_range) * 5
                else:
                    # Disconnected: Moderate penalty that w_fast can now overcome
                    conn_penalty = 50
                
                # Scale the connectivity penalty so it's comparable to the distance term
                # Max dist is ~1414. If conn_penalty is 50, its impact is ~500 with w_conn=0.9
                cost = (self.w_fast * dist) + (self.w_conn * conn_penalty * 10)
                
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
        if self.current_wp_idx >= len(self.waypoints):
            self.state = "GOAL_REACHED"
            return

        target = self.waypoints[self.current_wp_idx]
        cur_pos = np.array(self.my_drone.coords)
        target_pos = np.array(target)
        
        dist = np.linalg.norm(target_pos - cur_pos)
        if dist < 5: # Waypoint reached
            self.current_wp_idx += 1
            return
            
        direction = (target_pos - cur_pos) / dist
        step = direction * self.speed * (self.position_update_interval / 1e6)
        
        # Check if this step risks connectivity
        # Find nearest static drone
        nearest_dist = float('inf')
        for d in self.my_drone.simulator.drones:
            if d.identifier != self.my_drone.identifier:
                d_dist = euclidean_distance_3d(cur_pos + step, d.coords)
                if d_dist < nearest_dist:
                    nearest_dist = d_dist
        
        # IF connectivity is extremely poor (beyond sensing) or we are moving away from our planned relay
        # We only enter recovery if we were previously connected and now we're drifting into the void.
        # For now, let's stick to the plan unless we exceed SENSING_RANGE.
        if nearest_dist > config.SENSING_RANGE and self.w_conn > 0.5:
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
