from utils import config

class StaticMobility:
    """
    Standstill mobility model. The drone stays at its initial position.
    """
    def __init__(self, drone):
        self.model_identifier = 'StaticMobility'
        self.my_drone = drone
        self.position_update_interval = 1 * 1e5  # 0.1s
        
        # Start a dummy process to keep the drone "alive" in the simulation logic if needed
        self.my_drone.simulator.env.process(self.mobility_update(self.my_drone))

    def mobility_update(self, drone):
        while True:
            # Do nothing but wait
            yield drone.simulator.env.timeout(self.position_update_interval)
            # Energy consumption for hovering
            energy_consumption = (self.position_update_interval / 1e6) * drone.energy_model.power_consumption(0)
            drone.residual_energy -= energy_consumption
