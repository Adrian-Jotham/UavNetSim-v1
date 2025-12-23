import simpy
from utils import config
from simulator.simulator import Simulator
import datetime
import os
import matplotlib
matplotlib.use('Agg')
from visualization.visualizer import SimulationVisualizer

"""
  _   _                   _   _          _     ____    _             
 | | | |   __ _  __   __ | \ | |   ___  | |_  / ___|  (_)  _ __ ___  
 | | | |  / _` | \ \ / / |  \| |  / _ \ | __| \___ \  | | | '_ ` _ \ 
 | |_| | | (_| |  \ V /  | |\  | |  __/ | |_   ___) | | | | | | | | |
  \___/   \__,_|   \_/   |_| \_|  \___|  \__| |____/  |_| |_| |_| |_|
                                                                                                                                                                                                                                                                                            
"""

if __name__ == "__main__":
    # Generate timestamped RUN_ID
    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    # If RUN_ID is provided as env var (e.g. from bash script), use it, otherwise use timestamp
    if os.getenv('RUN_ID') is None:
        config.RUN_ID = f"run_{timestamp}"
        config.LOG_DIR = os.path.join('logs', config.RUN_ID)

    print(f"Starting simulation Run ID: {config.RUN_ID}")
    print(f"Logs will be saved in: {config.LOG_DIR}")
    
    # Configure logging to also save to file
    import logging
    os.makedirs(config.LOG_DIR, exist_ok=True)
    file_handler = logging.FileHandler(os.path.join(config.LOG_DIR, "simulation_log.txt"))
    file_handler.setLevel(config.LOGGING_LEVEL)
    formatter = logging.Formatter('%(message)s')
    file_handler.setFormatter(formatter)
    logging.getLogger().addHandler(file_handler)

    # Simulation setup
    env = simpy.Environment()
    channel_states = {i: simpy.Resource(env, capacity=1) for i in range(config.NUMBER_OF_DRONES)}
    sim = Simulator(seed=2002, env=env, channel_states=channel_states, n_drones=config.NUMBER_OF_DRONES)
    
    # Add the visualizer to the simulator - Use larger interval for faster processing
    # Interval of 2 seconds (2e6 us)
    visualizer = SimulationVisualizer(sim, output_dir=config.LOG_DIR, vis_frame_interval=2000000)
    visualizer.run_visualization()

    # Run simulation
    print("Simulating... this may take a moment depending on the scale.")
    if config.USE_LIMITED_TIME > 0:
        max_time_us = config.USE_LIMITED_TIME * 1e6
        # Run until mission is complete OR timeout is reached
        env.run(until=env.any_of([sim.mission_end_event, env.timeout(max_time_us)]))
    else:
        # Run until mission is complete (unlimited time)
        # Note: Added a safety timeout of 200s to prevent infinite loops
        env.run(until=env.any_of([sim.mission_end_event, env.timeout(200 * 1e6)]))
    
    # Small cooldown to let final processes (like report_metrics) finish
    env.run(until=env.now + 0.5 * 1e6)
    
    # Finalize visualization
    visualizer.finalize()
    print(f"Simulation {config.RUN_ID} complete.")