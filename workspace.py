# =============================================================================
# created by:   Samer Al-Magazachi
# created on:   06/04/2021 -- 13/04/2022
# version:      0.9
# status:       prototype
# =============================================================================
import yaml
from swarmy.experiment import Experiment

# Import your implementation of the controller, sensor, environment and agent
from controller.avoiding_controller import AvoidingController
from controller.wall_following_controller import WallFollowingController
from sensors.bumper_sensor import BumperSensor
from sensors.proximity_sensor import ProximitySensor
from environment.my_environment import MyEnvironment
from environment.grid_environment import GridEnvironment
from environment.grid_environment import GridEnvironment
from agent.my_agent import MyAgent

# load the configuration file, check the config.yaml file for more information and to change to your needs
with open('config.yaml', 'r') as file:
    config = yaml.load(file, Loader=yaml.FullLoader)

# add your controller, if you have more than one controller, add them to the list and set the share of robots for each controller with controller_ratios in the config.yaml file
controllers = [WallFollowingController]
# add your sensors, if you have more than one sensor, add them to the list, all sensors are added to each robot
sensors = [BumperSensor, ProximitySensor]

experiment = Experiment(config, controllers, sensors, GridEnvironment, MyAgent)

experiment.run(config['rendering'])
