import math
import random
from utils import config


def get_random_start_point_3d(sim_seed):
    start_positions = []
    for i in range(config.NUMBER_OF_DRONES):
        if i == 9:
            # Drone 9 (Scout) starts in the Upper-Right Triangle (Playground)
            coords = list(map(float, config.MISSION_START.split(',')))
            start_positions.append(tuple(coords))
            continue
            
        random.seed(sim_seed + i)
        # FANET RELAYS: Randomly generated within Lower-Left Triangle (x + y <= 500)
        x = random.uniform(0, config.MAP_LENGTH)
        y = random.uniform(0, config.MAP_WIDTH - x)
        z = random.uniform(1, config.MAP_HEIGHT - 1)

        start_positions.append(tuple([x, y, z]))

    return start_positions

def get_customized_start_point_3d():
    start_positions = []
    for i in range(config.NUMBER_OF_DRONES):
        input_str = input('Please input the coordinates of drone, e.g., 10, 20, 1')
        position_x, position_y, position_z = map(float, input_str.split(','))

        start_positions.append(tuple([position_x, position_y, position_z]))

    return start_positions
