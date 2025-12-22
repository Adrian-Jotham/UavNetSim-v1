import random
import numpy as np
import matplotlib.pyplot as plt
from phy.channel import Channel
from entities.drone import Drone
from entities.obstacle import SphericalObstacle, CubeObstacle
from simulator.metrics import Metrics
from mobility import start_coords
from path_planning.astar import astar
from utils import config
from utils.util_function import grid_map
from allocation.central_controller import CentralController
from visualization.static_drawing import scatter_plot, scatter_plot_with_obstacles


class Simulator:
    """
    Description: simulation environment

    Attributes:
        env: simpy environment
        total_simulation_time: discrete time steps, in nanosecond
        n_drones: number of the drones
        channel_states: a dictionary, used to describe the channel usage
        channel: wireless channel
        metrics: Metrics class, used to record the network performance
        drones: a list, contains all drone instances

    Author: Zihao Zhou, eezihaozhou@gmail.com
    Created at: 2024/1/11
    Updated at: 2025/7/8
    """

    def __init__(self,
                 seed,
                 env,
                 channel_states,
                 n_drones,
                 total_simulation_time=config.SIM_TIME):

        self.env = env
        self.seed = seed
        self.total_simulation_time = total_simulation_time  # total simulation time (ns)

        self.n_drones = n_drones  # total number of drones in the simulation
        self.channel_states = channel_states
        self.channel = Channel(self.env)

        self.metrics = Metrics(self)  # use to record the network performance
        self.mission_end_event = self.env.event()  # event to signal mission completion

        # NOTE: if distributed optimization is adopted, remember to comment this to speed up simulation
        # self.central_controller = CentralController(self)

        start_position = start_coords.get_random_start_point_3d(seed)
        # start_position = start_coords.get_customized_start_point_3d()

        self.drones = []
        print('Seed is: ', self.seed)
        for i in range(n_drones):
            if config.HETEROGENEOUS:
                speed = random.randint(5, 60)
            else:
                speed = 20 # Faster for the mission

            coords = list(start_position[i])
            if i == 9: # The moving drone
                coords = [10.0, 10.0, 100.0] # Start at edge
                speed = 10 
            else:
                speed = 0 # Static relays don't need speed, but energy model might use it
                coords = list(start_position[i])
            drone = Drone(env=env,
                          node_id=i,
                          coords=coords,
                          speed=speed,
                          inbox=self.channel.create_inbox_for_receiver(i),
                          simulator=self)

            self.drones.append(drone)

        # scatter_plot_with_spherical_obstacles(self)
        # scatter_plot(self)

        self.env.process(self.show_performance())
        self.env.process(self.show_time())

    def show_time(self):
        while not self.mission_end_event.triggered:
            drone_9 = self.drones[9]
            x, y, z = drone_9.coords
            print(f'At time: {self.env.now / 1e6:.1f} s. UAV 9 Position: [{x:.2f}, {y:.2f}, {z:.2f}]')

            # the simulation process is displayed every 0.5s
            yield self.env.timeout(0.5*1e6)
        print(f"At time: {self.env.now / 1e6:.1f} s. UAV 9 HAS ARRIVED AT GOAL.")

    def show_performance(self):
        max_wait = self.total_simulation_time
        if config.USE_LIMITED_TIME > 0:
            max_wait = config.USE_LIMITED_TIME * 1e6
        yield self.env.any_of([self.mission_end_event, self.env.timeout(max_wait - 1)])

        # scatter_plot(self)

        # self.metrics.print_metrics()
